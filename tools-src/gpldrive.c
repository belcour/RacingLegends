/* gpldrive: drive the player's car on a track, with the original simulation running in the
 * 32-bit gplsim process (shared-memory link, src/sim/simlink.h).
 *
 *   gpldrive [--root DIR] [--track daytona] [--car lotus --cartype 5] [--sim PATH]
 *            [--frames N --capture out.png] [--validation] [--demo (autopilot, for tests)]
 *
 * Keys: Up = throttle, Down = brake, Left/Right = steer, A = shift up, Z = shift down,
 *       Space = clutch, C = chase/cockpit/free camera, F = fog, P = screenshot, H = help,
 *       G = renderer debug view (G-buffer channels), L = lighting (ray-traced shadows),
 *       K = procedural / original sky,
 *       Esc = quit. The key list is shown in the top-left corner.
 *       Free camera: right mouse drag = look, WASD/QE = move.
 * Test variables: GPLSIM_START="dlong,dlat" (metres), GPLDRIVE_CAMERA=0|1|2,
 *                 GPLDRIVE_EYE="x,y,z,yaw,pitch" (free camera), GPL_TRACKDEBUG=1,
 *                 GPLDRIVE_VIEW=0..7 (debug view, see VkrFrame), GPLDRIVE_LIGHTING=0|1,
 *                 GPLDRIVE_SUN="azimuth,elevation" (degrees, azimuth from +x towards +y),
 *                 GPLDRIVE_CLOUDS=0..1 (cover), GPLDRIVE_SKY=0 (original sky objects),
 *                 GPLDRIVE_EXPOSURE (default: renderer's),
 *                 GPLDRIVE_ORBIT="yaw,pitch,distance" (chase camera fixed around the car,
 *                 degrees relative to its heading, metres).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

#include <SDL3/SDL.h>
#include <SDL3_ttf/SDL_ttf.h>

#include "core/fs.h"
#include "assets/bitmap.h"
#include "assets/library.h"
#include "scene/objdraw.h"
#include "scene/trackdraw.h"
#include "render/vkr.h"
#include "sim/simlink.h"

extern char **environ;

#define TEX_HASH 8192

typedef struct TexEntry {
    char name[48];
    uint32_t id;
    bool used;
} TexEntry;

typedef struct App {
    Library *lib;
    Vkr *vkr;
    TexEntry tex[TEX_HASH];
} App;

static uint32_t hash_name(const char *s)
{
    uint32_t h = 2166136261u;
    for (; *s; s++)
        h = (h ^ (uint32_t)tolower((unsigned char)*s)) * 16777619u;
    return h;
}

static uint32_t upload_mip(App *a, const char *name)
{
    size_t size;
    const uint8_t *data = lib_find(a->lib, name, &size);
    if (!data)
        return 0;
    Mip mip;
    if (!mip_parse(data, size, true, &mip))
        return 0;
    uint32_t w = mip.level[0].width, h = mip.level[0].height;
    int levels = 0;
    uint8_t *buf[MIP_MAX_LEVELS];
    for (int l = 0; l < mip.levels; l++) {
        uint32_t lw = w >> l ? w >> l : 1, lh = h >> l ? h >> l : 1;
        if (mip.level[l].width != lw || mip.level[l].height != lh)
            break;
        buf[l] = malloc((size_t)lw * lh * 4);
        if (!bitmap_to_rgba(&mip.level[l], buf[l])) {
            free(buf[l]);
            break;
        }
        levels++;
    }
    uint32_t id = 0;
    if (levels > 0)
        id = vkr_texture_create(a->vkr, w, h, (uint32_t)levels, (const uint8_t *const *)buf);
    for (int l = 0; l < levels; l++)
        free(buf[l]);
    return id;
}

static uint32_t resolve_texture(void *user, const char *name)
{
    App *a = user;
    uint32_t h = hash_name(name) & (TEX_HASH - 1);
    for (;;) {
        TexEntry *e = &a->tex[h];
        if (!e->used) {
            e->used = true;
            snprintf(e->name, sizeof e->name, "%s", name);
            e->id = upload_mip(a, name);
            return e->id;
        }
        if (strcasecmp(e->name, name) == 0)
            return e->id;
        h = (h + 1) & (TEX_HASH - 1);
    }
}

/* ---- simulation process ------------------------------------------------------------------ */

typedef struct Sim {
    SimLink *link;
    char path[128];
    pid_t pid;
} Sim;

static bool sim_spawn(Sim *s, const char *exe, const char *root, const char *track, int cartype)
{
    snprintf(s->path, sizeof s->path, "/dev/shm/gpldrive-%d", (int)getpid());
    int fd = open(s->path, O_RDWR | O_CREAT | O_TRUNC, 0600);
    if (fd < 0 || ftruncate(fd, sizeof(SimLink)) != 0) {
        perror(s->path);
        return false;
    }
    s->link = mmap(NULL, sizeof(SimLink), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (s->link == MAP_FAILED)
        return false;
    memset(s->link, 0, sizeof *s->link);
    s->link->magic = SIMLINK_MAGIC;
    s->link->version = SIMLINK_VERSION;
    char ct[16];
    snprintf(ct, sizeof ct, "%d", cartype);
    char *argv[] = {(char *)exe, "--root", (char *)root, "serve", (char *)track, ct, s->path, NULL};
    if (posix_spawn(&s->pid, exe, NULL, NULL, argv, environ) != 0) {
        perror(exe);
        return false;
    }
    return true;
}

static bool sim_alive(Sim *s)
{
    int status;
    return s->pid > 0 && waitpid(s->pid, &status, WNOHANG) == 0;
}

static void sim_stop(Sim *s)
{
    if (s->link && s->link != MAP_FAILED) {
        s->link->controls.quit = 1;
        for (int i = 0; i < 50 && sim_alive(s); i++)
            SDL_Delay(10);
        if (sim_alive(s))
            kill(s->pid, SIGTERM);
        munmap(s->link, sizeof(SimLink));
    }
    if (s->pid > 0)
        waitpid(s->pid, NULL, 0);
    unlink(s->path);
}

/* Consistent copy of the published state (seqlock). */
static bool sim_read(Sim *s, SimLinkState *out)
{
    for (int tries = 0; tries < 100; tries++) {
        uint32_t a = s->link->seq;
        if (a & 1)
            continue;
        __sync_synchronize();
        *out = s->link->state;
        __sync_synchronize();
        if (s->link->seq == a)
            return true;
    }
    return false;
}

/* ---- help box ---------------------------------------------------------------------------- */

static const char HELP_TEXT[] =
    "Up         throttle\n"
    "Down       brake\n"
    "Left/Right steer\n"
    "A / Z      shift up / down\n"
    "Space      clutch\n"
    "C          camera: chase / cockpit / free\n"
    "           (free: right drag + WASD/QE)\n"
    "F          fog\n"
    "G          debug view (G-buffer)\n"
    "L          lighting (ray-traced)\n"
    "K          sky: procedural / original\n"
    "P          screenshot\n"
    "H          hide this help\n"
    "Esc        quit";

typedef struct Help {
    uint32_t tex;
    int w, h;
} Help;

/* A monospace system font (fontconfig's choice, then common paths). */
static TTF_Font *open_font(float size)
{
    char path[1024] = "";
    FILE *p = popen("fc-match -f '%{file}' monospace 2>/dev/null", "r");
    if (p) {
        if (!fgets(path, sizeof path, p))
            path[0] = 0;
        pclose(p);
    }
    const char *fallback[] = {path, "/usr/share/fonts/TTF/DejaVuSansMono.ttf",
                              "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
                              "/usr/share/fonts/noto/NotoSansMono-Regular.ttf"};
    for (size_t i = 0; i < sizeof fallback / sizeof *fallback; i++) {
        if (!fallback[i][0])
            continue;
        TTF_Font *f = TTF_OpenFont(fallback[i], size);
        if (f)
            return f;
    }
    return NULL;
}

static Help help_create(Vkr *vkr)
{
    Help h = {0};
    if (!TTF_Init())
        return h;
    TTF_Font *font = open_font(17.0f);
    if (!font) {
        fprintf(stderr, "warning: no font for the help box\n");
        return h;
    }
    SDL_Color white = {255, 255, 255, 255};
    SDL_Surface *s = TTF_RenderText_Blended_Wrapped(font, HELP_TEXT, 0, white, 0);
    TTF_CloseFont(font);
    if (!s)
        return h;
    SDL_Surface *rgba = SDL_ConvertSurface(s, SDL_PIXELFORMAT_ABGR8888); /* bytes R G B A */
    SDL_DestroySurface(s);
    if (!rgba)
        return h;
    uint8_t *px = malloc((size_t)rgba->w * rgba->h * 4);
    for (int y = 0; y < rgba->h; y++)
        memcpy(px + (size_t)y * rgba->w * 4, (uint8_t *)rgba->pixels + (size_t)y * rgba->pitch, (size_t)rgba->w * 4);
    const uint8_t *levels[1] = {px};
    h.tex = vkr_texture_create(vkr, (uint32_t)rgba->w, (uint32_t)rgba->h, 1, levels);
    h.w = rgba->w;
    h.h = rgba->h;
    free(px);
    SDL_DestroySurface(rgba);
    return h;
}

/* Screen rectangle (pixels) as two triangles in normalised device coordinates. */
static void overlay_rect(DrawList *dl, int sw, int sh, float x0, float y0, float x1, float y1,
                         uint32_t color, uint32_t tex)
{
    if (dl->count + 6 > dl->cap) {
        dl->cap = dl->cap ? dl->cap * 2 : 4096;
        while (dl->cap < dl->count + 6)
            dl->cap *= 2;
        dl->v = realloc(dl->v, sizeof *dl->v * dl->cap);
    }
    float X0 = x0 / sw * 2 - 1, X1 = x1 / sw * 2 - 1, Y0 = y0 / sh * 2 - 1, Y1 = y1 / sh * 2 - 1;
    const float c[6][4] = {{X0, Y0, 0, 0}, {X1, Y0, 1, 0}, {X1, Y1, 1, 1},
                           {X0, Y0, 0, 0}, {X1, Y1, 1, 1}, {X0, Y1, 0, 1}};
    for (int i = 0; i < 6; i++) {
        DrawVertex *v = &dl->v[dl->count++];
        v->pos[0] = c[i][0];
        v->pos[1] = c[i][1];
        v->pos[2] = 0.5f;
        v->uv[0] = c[i][2];
        v->uv[1] = c[i][3];
        v->color = color;
        v->tex = tex;
        v->normal = 0;
    }
}

static void help_draw(const Help *h, DrawList *dl, int sw, int sh)
{
    if (!h->tex)
        return;
    const float m = 16, pad = 12;
    overlay_rect(dl, sw, sh, m, m, m + h->w + 2 * pad, m + h->h + 2 * pad, 0xb4141414u, 0);
    overlay_rect(dl, sw, sh, m + pad, m + pad, m + pad + h->w, m + pad + h->h, 0xffffffffu, h->tex);
}

/* ---- pose helpers ---------------------------------------------------------------------- */

static Xform pose_xform(const SimLinkState *s)
{
    Xform x;
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++)
            x.r[r][c] = s->rot[r * 3 + c];
    x.t = v3(s->pos[0], s->pos[1], s->pos[2]);
    return x;
}

/* Blend two poses (position lerp, rotation lerp + re-orthonormalisation). */
static Xform pose_blend(const Xform *a, const Xform *b, float t)
{
    Xform x;
    x.t = v3_add(a->t, v3_scale(v3_sub(b->t, a->t), t));
    Vec3 c0 = v3(a->r[0][0] + (b->r[0][0] - a->r[0][0]) * t, a->r[1][0] + (b->r[1][0] - a->r[1][0]) * t,
                 a->r[2][0] + (b->r[2][0] - a->r[2][0]) * t);
    Vec3 c2 = v3(a->r[0][2] + (b->r[0][2] - a->r[0][2]) * t, a->r[1][2] + (b->r[1][2] - a->r[1][2]) * t,
                 a->r[2][2] + (b->r[2][2] - a->r[2][2]) * t);
    c0 = v3_norm(c0);
    Vec3 c1 = v3_norm(v3_cross(c2, c0));
    c2 = v3_cross(c0, c1);
    Vec3 cols[3] = {c0, c1, c2};
    for (int c = 0; c < 3; c++) {
        x.r[0][c] = cols[c].x;
        x.r[1][c] = cols[c].y;
        x.r[2][c] = cols[c].z;
    }
    return x;
}

/* ---- car animation (0x46d490 / 0x46d850): wheels and hubs ----------------------------- */

typedef struct CarAnim {
    const Obj3D *obj;
    uint32_t wheel[4], hub[4];
    const Obj3D *tyre[4][3]; /* <car letter><lf|rf|lr|rr>tire<0..2>.3do */
    NodeOverride ov[8];
} CarAnim;

static void caranim_init(CarAnim *a, Library *lib, const Obj3D *obj, const char *car)
{
    static const char *wheel[4] = {"lfwheel", "rfwheel", "lrwheel", "rrwheel"};
    static const char *hub[4] = {"lfhubframe", "rfhubframe", "lrhubframe", "rrhubframe"};
    static const char *pos[4] = {"lf", "rf", "lr", "rr"};
    a->obj = obj;
    for (int w = 0; w < 4; w++) {
        a->wheel[w] = obj3d_handle(obj, wheel[w]);
        a->hub[w] = obj3d_handle(obj, hub[w]);
        for (int f = 0; f < 3; f++) {
            char name[64];
            snprintf(name, sizeof name, "%c%stire%d.3do", car[0], pos[w], f);
            a->tyre[w][f] = lib_object(lib, name);
        }
    }
}

/* Overrides for this frame; `blend` (0..1) advances the spin angles towards the next tick. */
static int caranim_update(CarAnim *a, const SimLinkState *s, float blend)
{
    int n = 0;
    for (int w = 0; w < 4; w++) {
        float rate = fabsf(s->wheel_rate[w]);
        int frame = rate < 20.0f ? 0 : rate < 60.0f ? 1 : 2; /* 0x46d290 */
        if (a->wheel[w] != UINT32_MAX) {
            NodeOverride *o = &a->ov[n++];
            memset(o, 0, sizeof *o);
            o->obj = a->obj;
            o->node = a->wheel[w];
            o->mask = 1u << 4; /* spin about the axle */
            o->param[4] = s->wheel_angle[w] + s->wheel_rate[w] * blend / 36.0f;
            o->child = a->tyre[w][frame];
        }
        if (a->hub[w] != UINT32_MAX) {
            NodeOverride *o = &a->ov[n++];
            memset(o, 0, sizeof *o);
            o->obj = a->obj;
            o->node = a->hub[w];
            o->mask = 1u << 2; /* suspension travel */
            o->param[2] = s->wheel_susp[w];
            if (w < 2) { /* steering */
                o->mask |= 1u << 3;
                o->param[3] = s->front_steer;
            }
        }
    }
    return n;
}

static float approach(float v, float target, float rate, float dt)
{
    if (v < target)
        return fminf(target, v + rate * dt);
    return fmaxf(target, v - rate * dt);
}

int main(int argc, char **argv)
{
    const char *root = ".", *track = "daytona", *car = "lotus", *carset = "cars67";
    const char *capture = NULL, *simexe = NULL;
    int cartype = 5, frames = 0;
    bool validation = false, demo = false;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--root") && i + 1 < argc) root = argv[++i];
        else if (!strcmp(argv[i], "--track") && i + 1 < argc) track = argv[++i];
        else if (!strcmp(argv[i], "--car") && i + 1 < argc) car = argv[++i];
        else if (!strcmp(argv[i], "--carset") && i + 1 < argc) carset = argv[++i];
        else if (!strcmp(argv[i], "--cartype") && i + 1 < argc) cartype = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--sim") && i + 1 < argc) simexe = argv[++i];
        else if (!strcmp(argv[i], "--capture") && i + 1 < argc) capture = argv[++i];
        else if (!strcmp(argv[i], "--frames") && i + 1 < argc) frames = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--validation")) validation = true;
        else if (!strcmp(argv[i], "--demo")) demo = true;
        else {
            fprintf(stderr, "usage: gpldrive [--root DIR] [--track NAME] [--car NAME --cartype N] "
                            "[--sim PATH] [--frames N --capture out.png]\n");
            return 2;
        }
    }
    fs_set_root(root);
    char simpath[4096];
    if (!simexe) {
        const char *base = SDL_GetBasePath();
        snprintf(simpath, sizeof simpath, "%ssim32/gplsim", base ? base : "./");
        simexe = simpath;
    }

    App app = {0};
    app.lib = lib_create();
    char path[512];
    snprintf(path, sizeof path, "tracks/%s/%s.dat", track, track);
    if (!lib_add_dat(app.lib, path))
        fprintf(stderr, "warning: cannot open %s\n", path);
    snprintf(path, sizeof path, "tracks/%s", track);
    lib_add_dir(app.lib, path);
    snprintf(path, sizeof path, "cars/%s/%s/%s.dat", carset, car, car);
    if (!lib_add_dat(app.lib, path))
        fprintf(stderr, "warning: cannot open %s\n", path);
    snprintf(path, sizeof path, "cars/%s/%s", carset, car);
    lib_add_dir(app.lib, path);
    snprintf(path, sizeof path, "cars/%s", carset);
    lib_add_dir(app.lib, path);
    lib_add_dat(app.lib, "objs/objs.dat");
    lib_add_dir(app.lib, "objs");

    char name[128];
    snprintf(name, sizeof name, "%s.3do", track);
    const Obj3D *trackobj = lib_object(app.lib, name);
    snprintf(name, sizeof name, "%s.3do", car);
    const Obj3D *carobj = lib_object(app.lib, name);
    const Obj3D *sky = lib_object(app.lib, "sky.3do");
    const Obj3D *horiz = lib_object(app.lib, "horiz.3do");
    if (!trackobj || !carobj) {
        fprintf(stderr, "cannot load the track or car model (is --root the GPL directory?)\n");
        return 1;
    }

    Sim sim = {0};
    if (!sim_spawn(&sim, simexe, root, track, cartype))
        return 1;

    if (!SDL_Init(SDL_INIT_VIDEO)) {
        fprintf(stderr, "SDL_Init: %s\n", SDL_GetError());
        sim_stop(&sim);
        return 1;
    }
    SDL_Window *win = SDL_CreateWindow("gpldrive", 1600, 900, SDL_WINDOW_VULKAN | SDL_WINDOW_RESIZABLE);
    if (!win || !(app.vkr = vkr_create(win, validation))) {
        fprintf(stderr, "window/renderer: %s\n", SDL_GetError());
        sim_stop(&sim);
        return 1;
    }

    DrawContext ctx = {0};
    ctx.lib = app.lib;
    ctx.resolve_texture = resolve_texture;
    ctx.resolve_user = &app;
    ctx.lod_scale = 1.0f;
    ctx.light_dir = v3_norm(v3(0.4f, -0.3f, 1.0f));
    DrawList dl = {0};
    DrawList hidden = {0}; /* parts facing away from the camera, for ray-traced shadows */
    CarAnim anim = {0};
    caranim_init(&anim, app.lib, carobj, car);

    /* wait for the car to be on track */
    printf("starting the simulation (%s)...\n", simexe);
    while (!sim.link->ready) {
        SDL_Event e;
        while (SDL_PollEvent(&e))
            if (e.type == SDL_EVENT_QUIT) {
                sim_stop(&sim);
                return 0;
            }
        if (!sim_alive(&sim)) {
            fprintf(stderr, "gplsim exited\n");
            return 1;
        }
        SDL_Delay(20);
    }

    SimLinkState prev, cur;
    sim_read(&sim, &cur);
    prev = cur;
    Uint64 freq = SDL_GetPerformanceFrequency(), last = SDL_GetPerformanceCounter();
    Uint64 cur_time = last, fps_t0 = last;
    int camera = getenv("GPLDRIVE_CAMERA") ? atoi(getenv("GPLDRIVE_CAMERA")) : 0;
    int fps = 0, frame_no = 0; /* camera: 0 chase, 1 cockpit, 2 free */
    bool running = true, fog = true, shot = false, mouselook = false, show_help = true;
    int debug_view = getenv("GPLDRIVE_VIEW") ? atoi(getenv("GPLDRIVE_VIEW")) : 0;
    bool lighting_on = !getenv("GPLDRIVE_LIGHTING") || atoi(getenv("GPLDRIVE_LIGHTING"));
    bool procedural_sky = !getenv("GPLDRIVE_SKY") || atoi(getenv("GPLDRIVE_SKY"));
    float sun_az = 140.0f, sun_el = 55.0f, clouds = 0.45f;
    if (getenv("GPLDRIVE_SUN"))
        sscanf(getenv("GPLDRIVE_SUN"), "%f,%f", &sun_az, &sun_el);
    if (getenv("GPLDRIVE_CLOUDS"))
        clouds = (float)atof(getenv("GPLDRIVE_CLOUDS"));
    Vec3 sun_dir = v3(cosf(sun_az * (float)M_PI / 180.0f) * cosf(sun_el * (float)M_PI / 180.0f),
                      sinf(sun_az * (float)M_PI / 180.0f) * cosf(sun_el * (float)M_PI / 180.0f),
                      sinf(sun_el * (float)M_PI / 180.0f));
    Help help = help_create(app.vkr);
    float steer = 0.0f, throttle = 0.0f, brake = 0.0f, clutch = 0.0f;
    Vec3 chase_eye = v3(cur.pos[0], cur.pos[1], cur.pos[2] + 3.0f);
    Vec3 free_cam = chase_eye;
    float yaw = 0.0f, pitch = -0.2f;
    if (getenv("GPLDRIVE_EYE")) { /* free camera start: "x,y,z,yaw,pitch" (degrees) */
        sscanf(getenv("GPLDRIVE_EYE"), "%f,%f,%f,%f,%f", &free_cam.x, &free_cam.y, &free_cam.z, &yaw, &pitch);
        yaw *= (float)M_PI / 180.0f;
        pitch *= (float)M_PI / 180.0f;
    }

    while (running) {
        SDL_Event e;
        while (SDL_PollEvent(&e)) {
            switch (e.type) {
            case SDL_EVENT_QUIT:
                running = false;
                break;
            case SDL_EVENT_KEY_DOWN:
                if (e.key.key == SDLK_ESCAPE) running = false;
                if (e.key.key == SDLK_C && !e.key.repeat) camera = (camera + 1) % 3;
                if (e.key.key == SDLK_F) fog = !fog;
                if (e.key.key == SDLK_P) shot = true;
                if (e.key.key == SDLK_H) show_help = !show_help;
                if (e.key.key == SDLK_G && !e.key.repeat) debug_view = (debug_view + 1) % 8;
                if (e.key.key == SDLK_L && !e.key.repeat) lighting_on = !lighting_on;
                if (e.key.key == SDLK_K && !e.key.repeat) procedural_sky = !procedural_sky;
                break;
            case SDL_EVENT_MOUSE_BUTTON_DOWN:
                if (e.button.button == SDL_BUTTON_RIGHT) {
                    mouselook = true;
                    SDL_SetWindowRelativeMouseMode(win, true);
                }
                break;
            case SDL_EVENT_MOUSE_BUTTON_UP:
                if (e.button.button == SDL_BUTTON_RIGHT) {
                    mouselook = false;
                    SDL_SetWindowRelativeMouseMode(win, false);
                }
                break;
            case SDL_EVENT_MOUSE_MOTION:
                if (mouselook) {
                    yaw -= e.motion.xrel * 0.003f;
                    pitch = fmaxf(-1.55f, fminf(1.55f, pitch - e.motion.yrel * 0.003f));
                }
                break;
            default:
                break;
            }
        }
        if (!sim_alive(&sim)) {
            fprintf(stderr, "gplsim exited\n");
            break;
        }
        Uint64 now = SDL_GetPerformanceCounter();
        float dt = (float)(now - last) / (float)freq;
        last = now;
        ctx.time += dt;

        /* controls: keyboard ramps (the simulation applies the game's own filters on top) */
        const bool *keys = SDL_GetKeyboardState(NULL);
        float steer_target = (keys[SDL_SCANCODE_RIGHT] ? 1.0f : 0.0f) - (keys[SDL_SCANCODE_LEFT] ? 1.0f : 0.0f);
        steer = approach(steer, steer_target, steer_target != 0.0f ? 2.0f : 4.0f, dt);
        throttle = approach(throttle, keys[SDL_SCANCODE_UP] ? 1.0f : 0.0f, 6.0f, dt);
        brake = approach(brake, keys[SDL_SCANCODE_DOWN] ? 1.0f : 0.0f, 8.0f, dt);
        clutch = approach(clutch, keys[SDL_SCANCODE_SPACE] ? 1.0f : 0.0f, 6.0f, dt);
        uint32_t demo_buttons = 0;
        if (demo) { /* autopilot for tests: first gear, throttle, shift up near the limiter */
            float t = cur.tick / 36.0f;
            static float shift_at = 0.0f;
            clutch = t < 1.5f ? 1.0f : t < 2.5f ? 1.0f - (t - 1.5f) : 0.0f;
            throttle = t < 1.5f ? 0.3f : 0.8f;
            if (t > 1.0f && t < 1.2f)
                demo_buttons = SIMLINK_SHIFT_UP;
            if (t > 3.0f && cur.rpm > 8800.0f && cur.gear < 4 && t - shift_at > 1.0f)
                shift_at = t;
            if (t - shift_at < 0.25f && shift_at > 0.0f) {
                demo_buttons = SIMLINK_SHIFT_UP;
                throttle = 0.2f;
            }
            steer = 0.0f;
        }
        SimLinkControls *c = &sim.link->controls;
        c->throttle = throttle;
        c->brake = brake;
        c->clutch = clutch;
        c->steer = steer;
        c->buttons = (keys[SDL_SCANCODE_A] ? SIMLINK_SHIFT_UP : 0) | (keys[SDL_SCANCODE_Z] ? SIMLINK_SHIFT_DOWN : 0) |
                     demo_buttons;

        /* newest snapshot; draw between the last two (one tick behind, smooth at any fps) */
        SimLinkState s;
        if (sim_read(&sim, &s) && s.tick != cur.tick) {
            prev = cur;
            cur = s;
            cur_time = now;
        }
        float alpha = fminf(1.0f, (float)(now - cur_time) / (float)freq * 36.0f);
        Xform pa = pose_xform(&prev), pb = pose_xform(&cur);
        Xform carx = pose_blend(&pa, &pb, alpha);

        /* camera */
        Vec3 fwd_car = v3(carx.r[0][0], carx.r[1][0], carx.r[2][0]);
        Vec3 flat = v3_norm(v3(fwd_car.x, fwd_car.y, 0.0f));
        Vec3 eye, target;
        const char *orbit = getenv("GPLDRIVE_ORBIT");
        if (camera == 0 && orbit) {
            float oy = 0, op = 30, od = 6;
            sscanf(orbit, "%f,%f,%f", &oy, &op, &od);
            float a = atan2f(flat.y, flat.x) + oy * (float)M_PI / 180.0f, e = op * (float)M_PI / 180.0f;
            target = v3_add(carx.t, v3(0, 0, 0.2f));
            eye = v3_add(target, v3_scale(v3(cosf(a) * cosf(e), sinf(a) * cosf(e), sinf(e)), od));
        } else if (camera == 0) {
            Vec3 want = v3_add(carx.t, v3_add(v3_scale(flat, -7.5f), v3(0, 0, 2.2f)));
            chase_eye = v3_add(chase_eye, v3_scale(v3_sub(want, chase_eye), fminf(1.0f, dt * 6.0f)));
            eye = chase_eye;
            target = v3_add(carx.t, v3_add(v3_scale(flat, 4.0f), v3(0, 0, 0.6f)));
        } else if (camera == 1) {
            eye = xf_apply(&carx, v3(-0.35f, 0.0f, 0.55f)); /* approx. driver's eyes */
            target = xf_apply(&carx, v3(10.0f, 0.0f, 0.35f));
        } else {
            Vec3 f = v3(cosf(yaw) * cosf(pitch), sinf(yaw) * cosf(pitch), sinf(pitch));
            Vec3 right = v3_norm(v3_cross(f, v3(0, 0, 1)));
            float sp = 20.0f * dt * (keys[SDL_SCANCODE_LSHIFT] ? 5.0f : 1.0f);
            if (keys[SDL_SCANCODE_W]) free_cam = v3_add(free_cam, v3_scale(f, sp));
            if (keys[SDL_SCANCODE_S]) free_cam = v3_sub(free_cam, v3_scale(f, sp));
            if (keys[SDL_SCANCODE_D]) free_cam = v3_add(free_cam, v3_scale(right, sp));
            if (keys[SDL_SCANCODE_Q]) free_cam.z -= sp;
            if (keys[SDL_SCANCODE_E]) free_cam.z += sp;
            eye = free_cam;
            target = v3_add(free_cam, f);
        }
        if (camera != 2) {
            free_cam = eye;
            Vec3 d = v3_norm(v3_sub(target, eye));
            yaw = atan2f(d.y, d.x);
            pitch = asinf(d.z);
        }

        ctx.camera = eye;
        ctx.unlit = lighting_on; /* base colours: the renderer lights them */
        sim.link->controls.camera[0] = eye.x;
        sim.link->controls.camera[1] = eye.y;
        sim.link->controls.camera[2] = eye.z;
        drawlist_reset(&dl);
        drawlist_reset(&hidden);
        ctx.hidden = NULL; /* the background never casts shadows */
        Xform bgx = xf_identity();
        bgx.t = eye;
        if (sky && !procedural_sky)
            obj_draw(&ctx, &dl, sky, &bgx);
        if (horiz && !procedural_sky)
            obj_draw(&ctx, &dl, horiz, &bgx);
        uint32_t background_count = dl.count;
        ctx.hidden = lighting_on ? &hidden : NULL;
        TrackView tv = {cur.cam_dlong, cur.track_length, 0.0f};
        {
            Vec3 look = v3_sub(target, eye);
            tv.look_angle = atan2f(look.y, look.x) - atan2f(cur.cam_track_dir[1], cur.cam_track_dir[0]);
        }
        track_draw(&ctx, &dl, trackobj, &tv);
        ctx.overrides = anim.ov;
        ctx.noverrides = caranim_update(&anim, &cur, alpha);
        /* The "shadow" entry point (a dark textured card fixed in the car frame) is not drawn:
         * it tilts with the body and cuts into the track; shadows come from the lighting. */
        obj_draw_node(&ctx, &dl, carobj, &carx, obj3d_handle(carobj, camera == 1 ? "cockpit" : "car"));
        ctx.noverrides = 0;
        ctx.hidden = NULL;
        uint32_t hidden_start = hidden.count ? dl.count : 0;
        drawlist_append(&dl, &hidden);

        int w, h;
        SDL_GetWindowSizeInPixels(win, &w, &h);
        VkrFrame fr = {0};
        Mat4 proj = m4_perspective_reverse_z((camera == 1 ? 70.0f : 60.0f) * (float)M_PI / 180.0f,
                                             (float)w / (float)(h ? h : 1), 0.1f);
        fr.viewproj = m4_mul(proj, m4_look_at(eye, target, v3(0, 0, 1)));
        fr.camera = eye;
        fr.clear[0] = 0.55f; fr.clear[1] = 0.70f; fr.clear[2] = 0.90f;
        /* Depth test for occlusion (the original draws without one), with each polygon a
         * hair closer than the ones before it so coplanar decals keep the painter's order. */
        fr.depth_test = true;
        fr.reverse_z = true;
        fr.order_bias = 1e-7f;
        fr.background_count = background_count;
        fr.debug_view = debug_view;
        fr.lighting = lighting_on;
        fr.procedural_sky = procedural_sky;
        fr.sun_dir = sun_dir;
        fr.cloud_cover = clouds;
        fr.sky_exposure = getenv("GPLDRIVE_EXPOSURE") ? (float)atof(getenv("GPLDRIVE_EXPOSURE")) : 0.0f;
        fr.time = ctx.time;
        fr.overlay_start = dl.count;
        fr.hidden_start = hidden_start;
        if (show_help)
            help_draw(&help, &dl, w, h);
        if (fr.overlay_start == dl.count)
            fr.overlay_start = 0;
        fr.fog = fog;
        fr.fog_color[0] = 0.75f; fr.fog_color[1] = 0.80f; fr.fog_color[2] = 0.85f;
        fr.fog_start = 300.0f;
        fr.fog_end = 2500.0f;
        frame_no++;
        if ((capture && frames && frame_no == frames) || shot) {
            fr.capture_path = shot ? "gpldrive.png" : capture;
            shot = false;
        }
        if (!vkr_draw(app.vkr, &fr, dl.v, dl.count))
            break;
        if (fr.capture_path)
            printf("saved %s\n", fr.capture_path);
        if (frames && frame_no >= frames)
            running = false;

        fps++;
        if (now - fps_t0 > freq / 4) {
            char title[256];
            snprintf(title, sizeof title,
                     "gpldrive - %5.1f km/h  %5.0f rpm  gear %s  thr %3.0f%%  brk %3.0f%%  steer %+4.2f  "
                     "clutch %3.0f%%  -  %d fps",
                     cur.speed * 3.6f, cur.rpm,
                     cur.gear < 0 ? "R" : cur.gear == 0 ? "N" : (char[2]){(char)('0' + cur.gear), 0},
                     cur.throttle * 100.0f, cur.brake * 100.0f, cur.steer, cur.clutch * 100.0f,
                     (int)(fps * freq / (now - fps_t0)));
            SDL_SetWindowTitle(win, title);
            fps = 0;
            fps_t0 = now;
        }
    }

    sim_stop(&sim);
    drawlist_free(&dl);
    drawlist_free(&hidden);
    vkr_destroy(app.vkr);
    SDL_DestroyWindow(win);
    SDL_Quit();
    lib_destroy(app.lib);
    return 0;
}
