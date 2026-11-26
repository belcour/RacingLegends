/* gplsim: headless 32-bit simulation host (dev-only bootstrap around the translated code).
 *
 *   gplsim --root GPLDIR trk daytona                  load the track model, print surface samples
 *   gplsim --root GPLDIR drive daytona 5 360          scripted run (GPLSIM_INPUT), prints state
 *   gplsim --root GPLDIR serve daytona 5 /dev/shm/x   real-time 36 Hz for a front end (simlink.h)
 *
 * Car type 5 = Lotus. Debug variables: GPLSIM_SEED, GPLSIM_INPUT, GPLSIM_NANTRACE, GPLSIM_VERBOSE.
 */
#include "ghidra.h"
#include "gmem.h"
#include "psys.h"
#include "core/fs.h"
#include "sim_gen.c.protos.h"
#include "simlink.h"
#include "diff/diff.h"

#include <fcntl.h>
#include <setjmp.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

/* Track model globals of the original (see docs/ARCHITECTURE.md, .trk). */
#define TRK_LENGTH (*(int32_t *)0x6b3884)
#define TRK_NSTRIPS (*(int32_t *)0x6b1c1c)
#define TRK_NSECTIONS (*(int32_t *)0x6afb08)
#define TRK_DLAT ((int32_t *)0x6b3760)

static int cmd_trk(const char *track) __attribute__((unused));
static int cmd_trk(const char *track)
{
    char dir[256], dat[256], trk[64];
    snprintf(dir, sizeof dir, "tracks/%s", track);
    snprintf(dat, sizeof dat, "tracks/%s/%s.dat", track, track);
    snprintf(trk, sizeof trk, "%s.trk", track);
    psys_set_dir(dir);
    if (!psys_add_library(dat))
        fprintf(stderr, "warning: cannot open %s\n", dat);
    if (!FUN_0045f5c0(trk)) {
        fprintf(stderr, "track load failed\n");
        return 1;
    }
    printf("length %d units (%.2f m), %d sections, %d lateral strips\n", TRK_LENGTH,
           TRK_LENGTH / 19685.039, TRK_NSECTIONS, TRK_NSTRIPS);
    printf("strip dlat bounds:");
    for (int i = 0; i <= TRK_NSTRIPS && i < 16; i++)
        printf(" %d", TRK_DLAT[i]);
    printf("\n");
    /* Sample the centre line: dlong in track units, dlat = 0. */
    int hint = 0;
    for (int k = 0; k < 40; k++) {
        int32_t out[6] = {0};
        int dlong = (int)((int64_t)TRK_LENGTH * k / 40);
        hint = FUN_0045fc70(hint, out, dlong, 0);
        printf("dlong %9d -> sec %2d  x %10d y %10d z %8d  heading %11d  [%d %d]\n", dlong, hint,
               out[0], out[1], out[2], out[3], out[4], out[5]);
    }
    /* Dump a grid of surface points (meters) for validation against the 3D track. */
    FILE *f = fopen("/tmp/opencode/trk_points.txt", "w");
    if (f) {
        for (int dl = 0; dl < TRK_LENGTH; dl += 19685 * 4) {
            for (int s = 0; s < TRK_NSTRIPS; s++) {
                int32_t out[6] = {0};
                int dlat = TRK_DLAT[s] + 1;
                hint = FUN_0045fc70(hint, out, dl, dlat);
                fprintf(f, "%d %d %f %f %f\n", dl, s, out[0] / 19685.039, out[1] / 19685.039,
                        out[2] / 19685.039);
            }
        }
        fclose(f);
    }
    return 0;
}

/* psys background/foreground task bridge: the simulation runs single-threaded, so foreground
 * requests execute immediately. */
int bgRequestFGAction(void *fn, void *a, void *b) { ((void (*)(void *, void *))GCALL(fn))(a, b); return 1; }

void FUN_004a4a20(undefined4 get_car, undefined4 next_car); /* src/sim/fix/tick_fix.c */

#define PLAYER_INDEX (*(int16_t *)0x5fcb5a)
#define GAME_STATE (*(int32_t *)0x5fca4c)    /* FUN_004510e0: 3 = driving */
#define SESSION_PHASE (*(int32_t *)0x5fca54) /* FUN_004511d0: 1 = brakes held */
#define VIEW 0x5fcc13u                       /* FUN_00451110: +0xc viewed car */
#define CTRL_VALUE 0x76b2d8u                 /* control channel values: float, stride 8 */
#define CTRL_ANALOG 0x76c798u                /* per channel: 1 = analog (stride 0x1d) */
#define CURRENT_GEAR (*(int32_t *)0x55d2ec)  /* 0 reverse, 1 neutral, 2.. forward */

/* Scripted controls: GPLSIM_INPUT="t:ch=v,ch=v;t:..." sets channel values from time t (s).
 * Channels: 4 clutch, 5 throttle, 6 brake, 7 steer left, 8 steer right, 0xb shift down,
 * 0xc shift up (buttons: 1 = pressed). */
static void apply_inputs(const char *script, double now)
{
    if (!script)
        return;
    for (const char *p = script; *p;) {
        double at = strtod(p, (char **)&p);
        if (*p != ':')
            return;
        p++;
        while (*p && *p != ';') {
            long ch = strtol(p, (char **)&p, 0);
            if (*p != '=')
                return;
            float v = strtof(p + 1, (char **)&p);
            if (at <= now)
                *(float *)(uintptr_t)(CTRL_VALUE + ch * 8) = v;
            if (*p == ',')
                p++;
        }
        if (*p == ';')
            p++;
    }
}
#define UNITS_PER_M 19685.039
#define BG_TRACKER 0x6bbc40u /* per-car pose trackers, 0x29c each; +0x4c pose, +0xe0 physics pose */

/* MSVC CRT start-up: run the C++ static constructors (_initterm over [0x545000, 0x545d54)) that
 * have translations; the others construct UI/sound objects the simulation does not use. */
static void run_static_ctors(void)
{
    int run = 0, skipped = 0;
    for (uint32_t a = 0x545000; a < 0x545d54; a += 4) {
        uint32_t fn = *(uint32_t *)a;
        if (!fn)
            continue;
        code *c = gcall_find(fn);
        if (c) {
            extern jmp_buf *gpl_stub_escape;
            extern int gpl_stub_quiet;
            jmp_buf env;
            gpl_stub_quiet = !getenv("GPLSIM_VERBOSE");
            gpl_stub_escape = &env;
            if (setjmp(env) == 0) {
                ((void (*)(void))c)();
                run++;
            } else {
                skipped++;
            }
            gpl_stub_escape = NULL;
        } else {
            skipped++;
        }
    }
    printf("static constructors: %d run, %d skipped\n", run, skipped);
}

void diff_boot(void)
{
    static int done;
    if (!done++)
        run_static_ctors();
}

/* Load a GPL setup file (PIFF 'STGP') into a setup object with the original parser
 * (FUN_004892c0, versions 2-3; later mod versions append fields, which are ignored). */
static bool load_setup(void *setup, const char *game_path)
{
    uint8_t *data;
    size_t size;
    if (!fs_read_all(game_path, &data, &size) || size < 12)
        return false;
    uint32_t tag = *(uint32_t *)data, version = *(uint32_t *)(data + 4), len = *(uint32_t *)(data + 8);
    bool ok = false;
    if (tag == 0x53544750u && len + 12 <= size) {
        uint8_t *blob = gmem_alloc(len + 16);
        memcpy(blob, data + 12, len);
        int v = version > 3 ? 3 : (int)version;
        int used = FUN_004892c0(setup, 0, v, (undefined4 *)blob);
        printf("setup %s: version %u, %u bytes, parsed %d\n", game_path, version, len, used);
        ok = used > 0;
    }
    free(data);
    return ok;
}

/* Texture reader hook (0x866dc0, installed by the renderer): the simulation needs no texels. */
static int skip_texture(void *texture, void *file)
{
    (void)texture;
    (void)file;
    return 1;
}

static int texture_size(void *texture)
{
    (void)texture;
    return 1;
}

static bool load_track(const char *track)
{
    /* renderer hooks used by the resource loader: textures/sprites are not loaded */
    *(uint32_t *)0x866dc0 = (uint32_t)(uintptr_t)skip_texture;
    *(uint32_t *)0x867630 = (uint32_t)(uintptr_t)skip_texture;
    *(uint32_t *)0x866dd0 = (uint32_t)(uintptr_t)texture_size;
    *(uint32_t *)0x86a098 = (uint32_t)(uintptr_t)texture_size;
    char dir[256], dat[256], trk[64];
    snprintf(dir, sizeof dir, "tracks/%s", track);
    snprintf(dat, sizeof dat, "tracks/%s/%s.dat", track, track);
    snprintf(trk, sizeof trk, "%s.trk", track);
    psys_set_dir(dir);
    psys_add_library(dat);
    if (!FUN_0045f5c0(trk))
        return false;
    /* FUN_004a5520: the track's 3D model, whose T<collision objects (walls, kerbs, ground
     * patches) feed the collision system's track index. */
    char model[64];
    snprintf(model, sizeof model, "%s.3do", track);
    if (!FUN_004c9990((undefined4 *)0x78aeb4, model)) {
        fprintf(stderr, "cannot load %s\n", model);
        return false;
    }
    FUN_004650d0((uint *)(uintptr_t)*(uint32_t *)(*(uint32_t *)0x78aeb4 + 0xe * 4));
    return true;
}

/* Bring the player car onto the track with its engine running, as the game does when the
 * player leaves the pits: static constructors, track (+ its 3D model for the collision index),
 * car type and setup, multibody model, placement at (dlong, dlat), collision system, controls.
 * Returns the car object (0x6bf080) or NULL. */
static void *sim_start(const char *track, int car_type, const char *setup_file, float dlong, float dlat)
{
    run_static_ctors();
    /* Program start seeds the papy RNG from a timer (FUN_0040b8f0); a fixed seed keeps runs
     * reproducible. A zero seed would make every rndUniform() 0 (multiplicative generator) and,
     * for one, fail the engine at once. */
    rndSeed(getenv("GPLSIM_SEED") ? atoi(getenv("GPLSIM_SEED")) : 0x2545f491);
    if (!load_track(track)) {
        fprintf(stderr, "track load failed\n");
        return NULL;
    }
    FUN_0046b6d0();                     /* car array: vtables */
    /* Driver roster slot 0 (normally filled from the player/season files): in use, human
     * (kind 3 selects the player physics tables, others use AI variants). */
    *(uint8_t *)0x6cb4f8 = 1;
    *(int32_t *)(0x6cb4fc + 0x70) = 3;
    *(int32_t *)(0x6cb4fc + 0x6c) = car_type;
    PLAYER_INDEX = 0;
    /* Session object (multiplayer role etc.); zeroed = single player. */
    *(uint32_t *)0x5fd4f0 = (uint32_t)(uintptr_t)gmem_alloc(256);
    void *car = FUN_0046b990(0);
    FUN_0046dc50(car, car_type, 0);     /* car type and parameter tables */
    /* Default setup for the car type (FUN_004514c0 without loading the player's setup file). */
    FUN_004889c0((void *)0x775408, gh_u2f((uint32_t)car_type), 3);
    FUN_004889c0((void *)0x775120, gh_u2f((uint32_t)car_type), 3);
    /* Optional setup file. Without one the game uses the car's default setup, as here. (The
     * setups/setups65 files belong to the 1965 mod and do not match the exe's 1967 car tables.) */
    if (setup_file && !load_setup((void *)0x775408, setup_file))
        fprintf(stderr, "warning: cannot load setup %s\n", setup_file);
    if (!FUN_004a12e0()) {              /* multibody: link body hierarchy, 45 DOF check */
        fprintf(stderr, "physics init failed\n");
        return NULL;
    }
    FUN_0046b9b0((int)car);             /* the "enter car" steps of FUN_004a15a0 */
    FUN_004a1ac0();
    FUN_004a1ae0();
    FUN_004a1be0();
    FUN_004a1c10(dlong, dlat);          /* place at (dlong, dlat) m; builds the multibody model */
    ((int32_t *)car)[0x119] = 0;        /* rest of FUN_004a15a0: ... and enable the controls */
    FUN_004a10e0(0);
    /* Session start (FUN_0045c190): the player's collision shapes (the tyre/road contacts
     * run through the collision system) and the collision system state. */
    *(int32_t *)(FUN_00456500(0) + 900) = car_type;
    for (int i = 0; i < 20; i++) { /* background pose trackers (simulation side) */
        FUN_00498ca0((void *)(uintptr_t)(BG_TRACKER + i * 0x29c));
        *(int32_t *)(BG_TRACKER + i * 0x29c + 0x1e8) = i;
    }
    if (!FUN_00407e50(0, car_type, BG_TRACKER + 0x4c))
        fprintf(stderr, "warning: no collision shapes for the player car\n");
    FUN_00472bb0((void *)0x6cc098);
    FUN_0046bc90((int)(uintptr_t)car);  /* running-order list (car+4/+8 links): car is on track */
    if (getenv("GPLSIM_TAPECALLS")) {
        void tape_dump_calls(void);
        tape_dump_calls();
    }
    /* Game state the control code checks (FUN_004a2c90): driving (state 3), session running
     * (phase 3: past the "brake held" phase 1), view on the player's car. */
    GAME_STATE = 3;
    SESSION_PHASE = 3;
    *(uint32_t *)(VIEW + 0xc) = (uint32_t)(uintptr_t)car;
    for (int ch = 0; ch < 0x30; ch++) /* analog control channels */
        *(int32_t *)(CTRL_ANALOG + ch * 0x1d) = 1;
    return car;
}

/* One 36 Hz tick of the player's car (the physics part of the game's per-tick update,
 * FUN_00452480). */
static void sim_tick(void)
{
    psys_tick();
    FUN_004a4a20((undefined4)(uintptr_t)FUN_0046b990, (undefined4)(uintptr_t)FUN_0046db90);
}

#define STATE ((float *)0x78ac80) /* multibody state: x, vx, y, vy, z, vz, quaternion, ... */

/* Daytona grid stall 0 (track.ini): dlong 4004.30 m, dlat 9.5 m. */
#define START_DLONG 4004.30f
#define START_DLAT 9.5f

/* Run `ticks` ticks with the scripted inputs of GPLSIM_INPUT, printing the car's state. */
static int cmd_drive(const char *track, int car_type, int ticks, const char *setup_file)
{
    float dl = START_DLONG, dt = START_DLAT;
    if (getenv("GPLSIM_START")) /* "dlong,dlat" in metres */
        sscanf(getenv("GPLSIM_START"), "%f,%f", &dl, &dt);
    void *car = sim_start(track, car_type, setup_file, dl, dt);
    if (!car)
        return 1;
    float *state = STATE;
    if (getenv("GPLSIM_PROFILE")) { /* track surface z along dlong at this dlat */
        for (float d = 0; d < TRK_LENGTH / UNITS_PER_M; d += 100) {
            float o[10] = {0};
            FUN_00462a50(&o[0], &o[1], &o[2], &o[3], &o[4], &o[5], &o[6], &o[7], &o[8], &o[9], d, dt, 0);
            printf("dlong %6.0f  xyz %8.2f %8.2f %6.2f  n %.3f %.3f %.3f\n", d, o[0], o[1], o[2], o[3], o[4], o[5]);
        }
    }
    const char *script = getenv("GPLSIM_INPUT");
    for (int t = 0; t < ticks; t++) {
        apply_inputs(script, t / 36.0);
        sim_tick();
        if (getenv("GPLSIM_QUAT") && t % 36 == 35) {
            float x = state[6], y = state[7], z = state[8], w = state[9];
            printf("q %g %g %g %g  col2 %.3f %.3f %.3f  row2 %.3f %.3f %.3f\n", x, y, z, w,
                   2 * x * z + 2 * w * y, 2 * y * z - 2 * w * x, 2 * z * z + 2 * w * w - 1,
                   2 * x * z - 2 * w * y, 2 * y * z + 2 * w * x, 2 * z * z + 2 * w * w - 1);
        }
        if (t % 9 == 0) {
            float speed = sqrtf(state[1] * state[1] + state[3] * state[3] + state[5] * state[5]);
            printf("t=%6.3f  pos %9.3f %9.3f %7.3f  vel %8.3f %8.3f %8.3f  %6.1f km/h  rpm %5.0f  gear %d"
                   "  thr %.2f brk %.2f str %+.2f\n",
                   t / 36.0, state[0], state[2], state[4], state[1], state[3], state[5], speed * 3.6f,
                   (double)(float)FUN_004a46e0(), CURRENT_GEAR - 1, *(float *)0x78ac28,
                   *(float *)0x78ae0c, *(float *)0x78ac78);
            if (getenv("GPLSIM_WHEELS")) {
                printf("     yaw %.1f  wheels(+0x40 +0x44 +0x48 +0x4c):", atan2f(2 * (state[9] * state[8] + state[6] * state[7]), 1 - 2 * (state[7] * state[7] + state[8] * state[8])) * 57.29578f);
                for (int w = 0; w < 4; w++) {
                    uint8_t *wr = (uint8_t *)(uintptr_t)(0x79b914 + w * 0x111);
                    printf("  %s %.2f %.2f %.2f %.2f", (const char *[]){"LF", "RF", "LR", "RR"}[w], *(float *)(wr + 0x40),
                           *(float *)(wr + 0x44), *(float *)(wr + 0x48), *(float *)(wr + 0x4c));
                }
                printf("\n");
            }
            if (getenv("GPLSIM_STEERDBG"))
                printf("     ae04 %g ac24 %g ac30 %g ac3c %g  wheel w %g %g %g %g ang %g\n", *(float *)0x78ae04, *(float *)0x78ac24,
                       *(float *)0x78ac30, *(float *)0x78ac3c, state[18], state[24], state[28], state[32], state[17]);
            if (getenv("GPLSIM_ENGINE"))
                printf("     engine in %.3f  power %.3f  fuelP %.2f oilP %.2f  oil %.2f water %.1f oilT %.1f  shift %d/%d override %.2f\n",
                       *(float *)0x78ac00, *(float *)((uint8_t *)car + 0x8c), *(float *)((uint8_t *)car + 0x64),
                       *(float *)((uint8_t *)car + 0x58), *(float *)((uint8_t *)car + 0x4c), *(float *)((uint8_t *)car + 0x50),
                       *(float *)((uint8_t *)car + 0x5c), *(int32_t *)0x78ac7c, *(int32_t *)0x78adfc, *(float *)0x55d2dc);
        }
    }
    return 0;
}

/* Track position of a world point (track units). FUN_00460b40 walks from a nearby section
 * (the game passes the object's previous one); for an arbitrary point, start from the section
 * that contains it with the smallest lateral offset. */
static uint32_t track_position(float x, float y, float z, uint32_t out[3])
{
    int ix = (int)(x * UNITS_PER_M), iy = (int)(y * UNITS_PER_M);
    uint32_t best = 0;
    long long best_lat = -1;
    for (int sec = 0; sec < TRK_NSECTIONS; sec++) {
        int dl = 0, lat = 0;
        if (FUN_004608d0(*(int **)(uintptr_t)(*(uint32_t *)0x6b7fd8 + sec * 4), ix, iy, &dl, &lat) != 0)
            continue;
        long long d = llabs((long long)lat - *(int32_t *)0x6b3760);
        if (best_lat < 0 || d < best_lat) {
            best_lat = d;
            best = (uint32_t)sec;
        }
    }
    return FUN_00460b40(best, out, ix, (uint)iy, (uint)(int)(z * UNITS_PER_M));
}

/* Publish the car's state to the link (seqlock). */
static void publish(SimLink *link, uint32_t tick)
{
    const float *st = STATE;
    SimLinkState s = {0};
    s.tick = tick;
    s.pos[0] = st[0];
    s.pos[1] = st[2];
    s.pos[2] = st[4];
    s.vel[0] = st[1];
    s.vel[1] = st[3];
    s.vel[2] = st[5];
    /* body -> world matrix from the quaternion (x, y, z, w), as FUN_004e48d0 */
    float x = st[6], y = st[7], z = st[8], w = st[9];
    s.rot[0] = 2 * x * x + 2 * w * w - 1;
    s.rot[1] = 2 * x * y - 2 * w * z;
    s.rot[2] = 2 * x * z + 2 * w * y;
    s.rot[3] = 2 * x * y + 2 * w * z;
    s.rot[4] = 2 * y * y + 2 * w * w - 1;
    s.rot[5] = 2 * y * z - 2 * w * x;
    s.rot[6] = 2 * x * z - 2 * w * y;
    s.rot[7] = 2 * y * z + 2 * w * x;
    s.rot[8] = 2 * z * z + 2 * w * w - 1;
    s.speed = sqrtf(st[1] * st[1] + st[3] * st[3] + st[5] * st[5]);
    s.rpm = (float)FUN_004a46e0();
    s.gear = CURRENT_GEAR - 1;
    s.throttle = *(float *)0x78ac28;
    s.brake = *(float *)0x78ae0c;
    s.clutch = 1.0f - *(float *)0x78ae10;
    s.steer = *(float *)0x78ac78;
    /* track positions (FUN_00460b40, as the scene renderer does for its camera) */
    uint32_t out[3];
    track_position(st[0], st[2], st[4], out);
    s.dlong = (int32_t)out[0] / (float)UNITS_PER_M;
    s.dlat = (int32_t)out[1] / (float)UNITS_PER_M;
    s.track_length = TRK_LENGTH;
    if (getenv("GPLSIM_DLDEBUG") && tick % 36 == 0)
        fprintf(stderr, "car dlong %.1f dlat %.1f at %.1f %.1f %.1f\n", s.dlong, s.dlat, st[0], st[2], st[4]);
    const float *cp = link->controls.camera;
    track_position(cp[0], cp[1], cp[2], out);
    s.cam_dlong = (int32_t)out[0];
    float a[10] = {0}, b[10] = {0};
    float d = (int32_t)out[0] / (float)UNITS_PER_M;
    FUN_00462a50(&a[0], &a[1], &a[2], &a[3], &a[4], &a[5], &a[6], &a[7], &a[8], &a[9], d, 0.0f, 0);
    FUN_00462a50(&b[0], &b[1], &b[2], &b[3], &b[4], &b[5], &b[6], &b[7], &b[8], &b[9], d + 2.0f, 0.0f, 0);
    float dx = b[0] - a[0], dy = b[1] - a[1], len = sqrtf(dx * dx + dy * dy);
    s.cam_track_dir[0] = len > 0 ? dx / len : 1.0f;
    s.cam_track_dir[1] = len > 0 ? dy / len : 0.0f;
    static const int wheel_state[4][3] = {{13, 17, 18}, {19, 23, 24}, {25, 27, 28}, {29, 31, 32}};
    for (int w = 0; w < 4; w++) { /* FUN_004a20d0 / FUN_004a2160 / FUN_004a2190 */
        float susp = st[wheel_state[w][0]];
        susp = susp > 0.2f ? 0.2f : susp < -0.2f ? -0.2f : susp;
        s.wheel_susp[w] = susp + (float)FUN_0049fc50(w);
        s.wheel_angle[w] = st[wheel_state[w][1]];
        s.wheel_rate[w] = st[wheel_state[w][2]];
    }
    s.front_steer = *(float *)0x78ac3c;
    link->seq++;
    __sync_synchronize();
    link->state = s;
    __sync_synchronize();
    link->seq++;
}

/* Controls -> the game's control channels (values the input layer would have written). */
static void apply_controls(const SimLinkControls *c)
{
    float *ch = (float *)CTRL_VALUE;
    ch[4 * 2] = c->clutch;
    ch[5 * 2] = c->throttle;
    ch[6 * 2] = c->brake;
    ch[7 * 2] = c->steer < 0 ? -c->steer : 0.0f; /* steer left */
    ch[8 * 2] = c->steer > 0 ? c->steer : 0.0f;  /* steer right */
    ch[0xc * 2] = (c->buttons & SIMLINK_SHIFT_UP) ? 1.0f : 0.0f;
    ch[0xb * 2] = (c->buttons & SIMLINK_SHIFT_DOWN) ? 1.0f : 0.0f;
}

/* Real-time simulation for a front end: map the link file, run 36 Hz ticks paced by the clock
 * until the front end sets `quit` (or disappears). */
static int cmd_serve(const char *track, int car_type, const char *link_path, const char *setup_file)
{
    int fd = open(link_path, O_RDWR);
    if (fd < 0) {
        perror(link_path);
        return 1;
    }
    SimLink *link = mmap(NULL, sizeof(SimLink), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (link == MAP_FAILED || link->magic != SIMLINK_MAGIC || link->version != SIMLINK_VERSION) {
        fprintf(stderr, "gplsim: bad link file %s\n", link_path);
        return 1;
    }
    float dl = START_DLONG, dt = START_DLAT;
    if (getenv("GPLSIM_START")) /* "dlong,dlat" in metres */
        sscanf(getenv("GPLSIM_START"), "%f,%f", &dl, &dt);
    if (!sim_start(track, car_type, setup_file, dl, dt))
        return 1;
    link->controls.camera[0] = STATE[0]; /* until the front end sends its camera */
    link->controls.camera[1] = STATE[2];
    link->controls.camera[2] = STATE[4];
    publish(link, 0);
    link->ready = 1;
    pid_t parent = getppid();
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    for (uint32_t tick = 1; !link->controls.quit; tick++) {
        SimLinkControls c = link->controls;
        apply_controls(&c);
        sim_tick();
        publish(link, tick);
        next.tv_nsec += 1000000000L / 36;
        if (next.tv_nsec >= 1000000000L) {
            next.tv_nsec -= 1000000000L;
            next.tv_sec++;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        if ((tick % 36) == 0 && getppid() != parent)
            break; /* front end gone */
    }
    munmap(link, sizeof(SimLink));
    return 0;
}

int main(int argc, char **argv)
{
    const char *root = ".";
    int i = 1;
    if (i + 1 < argc && !strcmp(argv[i], "--root")) {
        root = argv[i + 1];
        i += 2;
    }
    setvbuf(stdout, NULL, _IONBF, 0);
    fs_set_root(root);
    char exe[4096];
    if (!fs_resolve("gpl.exe", exe, sizeof exe) || !gmem_load(exe))
        return 1;
    if (i + 1 < argc && !strcmp(argv[i], "trk"))
        return cmd_trk(argv[i + 1]);
    if (i + 1 < argc && !strcmp(argv[i], "drive"))
        return cmd_drive(argv[i + 1], i + 2 < argc ? atoi(argv[i + 2]) : 5,
                         i + 3 < argc ? atoi(argv[i + 3]) : 72,
                         i + 4 < argc ? argv[i + 4] : NULL);
    if (i + 3 < argc && !strcmp(argv[i], "serve"))
        return cmd_serve(argv[i + 1], atoi(argv[i + 2]), argv[i + 3], i + 4 < argc ? argv[i + 4] : NULL);
    if (i + 1 < argc && !strcmp(argv[i], "diff")) {
#define DIFF_DISPATCH(name)                                  \
        if (!strcmp(argv[i + 1], #name))                     \
            return diff_##name(argc - i - 1, argv + i + 1);
        DIFF_TESTS(DIFF_DISPATCH)
#undef DIFF_DISPATCH
        fprintf(stderr, "unknown diff test %s\n", argv[i + 1]);
        return 2;
    }
    fprintf(stderr, "usage: gplsim [--root DIR] trk <track>\n"
                    "       gplsim [--root DIR] drive <track> <car type> <ticks> [setup file]\n"
                    "       gplsim [--root DIR] serve <track> <car type> <link file> [setup file]\n"
                    "       gplsim [--root DIR] diff <test> [args]   (tests: see diff/diff.h)\n");
    return 2;
}
