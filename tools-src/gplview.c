/* gplview: free-camera viewer for GPL tracks and cars (Vulkan).
 *
 *   gplview [--root DIR] --track daytona
 *   gplview [--root DIR] --car lotus [--carset cars67]
 *   options: --pos X Y Z  --look YAW PITCH (degrees)  --frames N  --capture out.png
 *            --validation  --depth  --classic-sky (the track's sky/horizon objects)
 *            --sun AZIMUTH ELEVATION (degrees)  --clouds COVER (0..1)
 *            --lighting (ray-traced Lambertian lighting, implies the depth test)
 *            --view N (debug view)
 *
 * Controls: right mouse drag = look, WASD = move, Q/E = down/up, Shift = fast,
 *           Z = toggle depth buffer, F = fog, L = LOD on/off, C = car/cockpit model,
 *           K = procedural / classic sky, R = lighting, G = debug view, P = screenshot,
 *           Esc = quit.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>

#include <SDL3/SDL.h>

#include "core/fs.h"
#include "assets/bitmap.h"
#include "assets/library.h"
#include "scene/objdraw.h"
#include "render/vkr.h"

#define TEX_HASH 8192

typedef struct TexEntry {
    char name[48];
    uint32_t id;
    bool used;
} TexEntry;

typedef struct Viewer {
    Library *lib;
    Vkr *vkr;
    TexEntry tex[TEX_HASH];
    int ntex_loaded, ntex_missing;
} Viewer;

static uint32_t hash_name(const char *s)
{
    uint32_t h = 2166136261u;
    for (; *s; s++)
        h = (h ^ (uint32_t)tolower((unsigned char)*s)) * 16777619u;
    return h;
}

static uint32_t upload_mip(Viewer *v, const char *name)
{
    size_t size;
    const uint8_t *data = lib_find(v->lib, name, &size);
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
        id = vkr_texture_create(v->vkr, w, h, (uint32_t)levels, (const uint8_t *const *)buf);
    for (int l = 0; l < levels; l++)
        free(buf[l]);
    return id;
}

static uint32_t resolve_texture(void *user, const char *name)
{
    Viewer *v = user;
    uint32_t h = hash_name(name) & (TEX_HASH - 1);
    for (;;) {
        TexEntry *e = &v->tex[h];
        if (!e->used) {
            e->used = true;
            snprintf(e->name, sizeof e->name, "%s", name);
            e->id = upload_mip(v, name);
            if (e->id)
                v->ntex_loaded++;
            else
                v->ntex_missing++;
            return e->id;
        }
        if (strcasecmp(e->name, name) == 0)
            return e->id;
        h = (h + 1) & (TEX_HASH - 1);
    }
}

static void bounds(const Obj3D *o, Vec3 *lo, Vec3 *hi)
{
    *lo = v3(1e9f, 1e9f, 1e9f);
    *hi = v3(-1e9f, -1e9f, -1e9f);
    for (int i = 0; i < o->nverts; i++) {
        Vec3 p = o->verts[i];
        lo->x = fminf(lo->x, p.x); lo->y = fminf(lo->y, p.y); lo->z = fminf(lo->z, p.z);
        hi->x = fmaxf(hi->x, p.x); hi->y = fmaxf(hi->y, p.y); hi->z = fmaxf(hi->z, p.z);
    }
}

int main(int argc, char **argv)
{
    const char *root = ".", *track = NULL, *car = NULL, *carset = "cars67", *capture = NULL;
    bool validation = false, depth = false, have_pos = false, have_look = false;
    bool classic_sky = false, lighting = false;
    int debug_view = 0;
    float sun_az = 140.0f, sun_el = 55.0f, clouds = 0.45f;
    float pos[3] = {0}, look[2] = {0};
    int frames = 0;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--root") && i + 1 < argc) root = argv[++i];
        else if (!strcmp(argv[i], "--track") && i + 1 < argc) track = argv[++i];
        else if (!strcmp(argv[i], "--car") && i + 1 < argc) car = argv[++i];
        else if (!strcmp(argv[i], "--carset") && i + 1 < argc) carset = argv[++i];
        else if (!strcmp(argv[i], "--capture") && i + 1 < argc) capture = argv[++i];
        else if (!strcmp(argv[i], "--frames") && i + 1 < argc) frames = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--validation")) validation = true;
        else if (!strcmp(argv[i], "--depth")) depth = true;
        else if (!strcmp(argv[i], "--classic-sky")) classic_sky = true;
        else if (!strcmp(argv[i], "--lighting")) lighting = true;
        else if (!strcmp(argv[i], "--view") && i + 1 < argc) debug_view = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--clouds") && i + 1 < argc) clouds = (float)atof(argv[++i]);
        else if (!strcmp(argv[i], "--sun") && i + 2 < argc) {
            sun_az = (float)atof(argv[++i]);
            sun_el = (float)atof(argv[++i]);
        }
        else if (!strcmp(argv[i], "--pos") && i + 3 < argc) {
            for (int k = 0; k < 3; k++) pos[k] = (float)atof(argv[++i]);
            have_pos = true;
        } else if (!strcmp(argv[i], "--look") && i + 2 < argc) {
            for (int k = 0; k < 2; k++) look[k] = (float)atof(argv[++i]);
            have_look = true;
        } else {
            fprintf(stderr, "usage: gplview [--root DIR] --track NAME | --car NAME [--carset S]\n"
                            "       [--pos X Y Z] [--look YAW PITCH] [--frames N] [--capture F]\n"
                            "       [--depth] [--classic-sky] [--sun AZ EL] [--clouds C]\n"
                            "       [--lighting] [--view N] [--validation]\n");
            return 2;
        }
    }
    if (!track && !car)
        track = "daytona";
    fs_set_root(root);

    Viewer v = {0};
    v.lib = lib_create();
    char path[512], objname[128];
    if (track) {
        snprintf(path, sizeof path, "tracks/%s/%s.dat", track, track);
        if (!lib_add_dat(v.lib, path))
            fprintf(stderr, "warning: cannot open %s\n", path);
        snprintf(path, sizeof path, "tracks/%s", track);
        lib_add_dir(v.lib, path);
        snprintf(objname, sizeof objname, "%s.3do", track);
    } else {
        snprintf(path, sizeof path, "cars/%s/%s/%s.dat", carset, car, car);
        if (!lib_add_dat(v.lib, path))
            fprintf(stderr, "warning: cannot open %s\n", path);
        snprintf(path, sizeof path, "cars/%s/%s", carset, car);
        lib_add_dir(v.lib, path);
        snprintf(path, sizeof path, "cars/%s", carset);
        lib_add_dir(v.lib, path);
        snprintf(objname, sizeof objname, "%s.3do", car);
    }
    lib_add_dat(v.lib, "objs/objs.dat");
    lib_add_dir(v.lib, "objs");

    const Obj3D *obj = lib_object(v.lib, objname);
    const Obj3D *sky = NULL, *horiz = NULL;
    if (track) {
        sky = lib_object(v.lib, "sky.3do");
        horiz = lib_object(v.lib, "horiz.3do");
    }
    if (!obj) {
        fprintf(stderr, "cannot load %s (is --root the GPL directory?)\n", objname);
        return 1;
    }

    if (!SDL_Init(SDL_INIT_VIDEO)) {
        fprintf(stderr, "SDL_Init: %s\n", SDL_GetError());
        return 1;
    }
    SDL_Window *win = SDL_CreateWindow("gplview", 1600, 900,
                                       SDL_WINDOW_VULKAN | SDL_WINDOW_RESIZABLE);
    if (!win) {
        fprintf(stderr, "SDL_CreateWindow: %s\n", SDL_GetError());
        return 1;
    }
    v.vkr = vkr_create(win, validation);
    if (!v.vkr)
        return 1;
    printf("device: %s\n", vkr_device_name(v.vkr));

    Vec3 lo, hi;
    bounds(obj, &lo, &hi);
    Vec3 center = v3_scale(v3_add(lo, hi), 0.5f);
    float extent = fmaxf(hi.x - lo.x, hi.y - lo.y);
    Vec3 cam = have_pos ? v3(pos[0], pos[1], pos[2])
                        : v3_add(center, v3(0, -extent * 0.6f, extent * 0.35f));
    float yaw, pitch;
    if (have_look) {
        yaw = look[0] * (float)M_PI / 180.0f;
        pitch = look[1] * (float)M_PI / 180.0f;
    } else {
        Vec3 d = v3_norm(v3_sub(center, cam));
        yaw = atan2f(d.y, d.x);
        pitch = asinf(d.z);
    }
    float speed = fmaxf(extent * 0.15f, 5.0f);

    DrawContext ctx = {0};
    ctx.lib = v.lib;
    ctx.resolve_texture = resolve_texture;
    ctx.resolve_user = &v;
    ctx.lod_scale = 1.0f;
    ctx.light_dir = v3_norm(v3(0.4f, -0.3f, 1.0f));
    DrawList dl = {0};
    DrawList hidden = {0}; /* parts facing away from the camera, for ray-traced shadows */
    Xform id = xf_identity();
    bool fog = false, running = true, mouselook = false, lod = true, shot = false;
    bool cockpit = false;
    Uint64 last = SDL_GetPerformanceCounter(), fps_t0 = last;
    int fps_frames = 0, frame_no = 0;
    double build_time = 0.0;

    while (running) {
        SDL_Event e;
        while (SDL_PollEvent(&e)) {
            switch (e.type) {
            case SDL_EVENT_QUIT:
                running = false;
                break;
            case SDL_EVENT_KEY_DOWN:
                if (e.key.key == SDLK_ESCAPE) running = false;
                if (e.key.key == SDLK_Z) depth = !depth;
                if (e.key.key == SDLK_F) fog = !fog;
                if (e.key.key == SDLK_L) lod = !lod;
                if (e.key.key == SDLK_P) shot = true;
                if (e.key.key == SDLK_C) cockpit = !cockpit;
                if (e.key.key == SDLK_K) classic_sky = !classic_sky;
                if (e.key.key == SDLK_R) lighting = !lighting;
                if (e.key.key == SDLK_G) debug_view = (debug_view + 1) % 8;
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
                    pitch -= e.motion.yrel * 0.003f;
                    if (pitch > 1.55f) pitch = 1.55f;
                    if (pitch < -1.55f) pitch = -1.55f;
                }
                break;
            default:
                break;
            }
        }
        Uint64 now = SDL_GetPerformanceCounter();
        float dt = (float)(now - last) / (float)SDL_GetPerformanceFrequency();
        last = now;
        ctx.time += dt;

        Vec3 fwd = v3(cosf(yaw) * cosf(pitch), sinf(yaw) * cosf(pitch), sinf(pitch));
        Vec3 right = v3_norm(v3_cross(fwd, v3(0, 0, 1)));
        const bool *keys = SDL_GetKeyboardState(NULL);
        float s = speed * dt * (keys[SDL_SCANCODE_LSHIFT] ? 5.0f : 1.0f);
        if (keys[SDL_SCANCODE_W]) cam = v3_add(cam, v3_scale(fwd, s));
        if (keys[SDL_SCANCODE_S]) cam = v3_sub(cam, v3_scale(fwd, s));
        if (keys[SDL_SCANCODE_D]) cam = v3_add(cam, v3_scale(right, s));
        if (keys[SDL_SCANCODE_A]) cam = v3_sub(cam, v3_scale(right, s));
        if (keys[SDL_SCANCODE_E]) cam.z += s;
        if (keys[SDL_SCANCODE_Q]) cam.z -= s;

        Uint64 t_build = SDL_GetPerformanceCounter();
        ctx.camera = cam;
        ctx.lod_scale = lod ? 1.0f : 0.0f;
        ctx.unlit = lighting;
        drawlist_reset(&dl);
        drawlist_reset(&hidden);
        ctx.hidden = NULL; /* the background never casts shadows */
        if ((sky || horiz) && classic_sky) {
            /* Background objects follow the camera, drawn first (0 = painter's back). */
            Xform bgx = xf_identity();
            bgx.t = cam;
            if (sky)
                obj_draw(&ctx, &dl, sky, &bgx);
            if (horiz)
                obj_draw(&ctx, &dl, horiz, &bgx);
        }
        uint32_t background_count = dl.count;
        ctx.hidden = lighting ? &hidden : NULL;
        if (car) {
            /* Cars are drawn through their HAND entry points, as the game does. */
            /* not the "shadow" card: see gpldrive.c */
            obj_draw_node(&ctx, &dl, obj, &id, obj3d_handle(obj, cockpit ? "cockpit" : "car"));
        } else {
            obj_draw(&ctx, &dl, obj, &id);
        }
        ctx.hidden = NULL;
        uint32_t hidden_start = hidden.count ? dl.count : 0;
        drawlist_append(&dl, &hidden);

        build_time += (double)(SDL_GetPerformanceCounter() - t_build) /
                      (double)SDL_GetPerformanceFrequency();
        int w, h;
        SDL_GetWindowSizeInPixels(win, &w, &h);
        VkrFrame fr = {0};
        Mat4 proj = m4_perspective(60.0f * (float)M_PI / 180.0f, (float)w / (float)(h ? h : 1),
                                   0.25f, 120000.0f);
        Mat4 view = m4_look_at(cam, v3_add(cam, fwd), v3(0, 0, 1));
        fr.viewproj = m4_mul(proj, view);
        fr.camera = cam;
        fr.clear[0] = 0.55f; fr.clear[1] = 0.70f; fr.clear[2] = 0.90f;
        /* lighting needs the outermost surface per pixel: in painter's order an overdrawn
         * lower surface would be shadowed by the one it hides */
        fr.depth_test = depth || lighting;
        fr.background_count = background_count;
        fr.hidden_start = hidden_start;
        fr.fog = fog;
        fr.procedural_sky = track && !classic_sky;
        fr.lighting = lighting;
        fr.debug_view = debug_view;
        fr.cloud_cover = clouds;
        float az = sun_az * (float)M_PI / 180.0f, el = sun_el * (float)M_PI / 180.0f;
        fr.sun_dir = v3(cosf(az) * cosf(el), sinf(az) * cosf(el), sinf(el));
        fr.time = (float)frame_no / 60.0f;
        fr.fog_color[0] = 0.75f; fr.fog_color[1] = 0.80f; fr.fog_color[2] = 0.85f;
        fr.fog_start = 300.0f;
        fr.fog_end = 2500.0f;
        frame_no++;
        if ((capture && frames && frame_no == frames) || shot) {
            fr.capture_path = shot ? "gplview.png" : capture;
            shot = false;
        }
        if (!vkr_draw(v.vkr, &fr, dl.v, dl.count))
            break;
        if (fr.capture_path)
            printf("saved %s (%u polygons, %d textures, %d missing)\n", fr.capture_path, dl.polys,
                   v.ntex_loaded, v.ntex_missing);
        if (frames && frame_no >= frames)
            running = false;

        fps_frames++;
        if (now - fps_t0 > SDL_GetPerformanceFrequency()) {
            char title[256];
            snprintf(title, sizeof title,
                     "gplview - %s - %d fps - %u polys - pos %.1f %.1f %.1f - depth %s",
                     objname, fps_frames, dl.polys, cam.x, cam.y, cam.z, depth ? "on" : "off");
            SDL_SetWindowTitle(win, title);
            fps_frames = 0;
            fps_t0 = now;
        }
    }

    if (frame_no)
        printf("%d frames, scene build %.3f ms/frame average\n", frame_no,
               build_time * 1000.0 / frame_no);
    drawlist_free(&dl);
    drawlist_free(&hidden);
    vkr_destroy(v.vkr);
    SDL_DestroyWindow(win);
    SDL_Quit();
    lib_destroy(v.lib);
    return 0;
}
