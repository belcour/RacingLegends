/* gplsim: headless 32-bit simulation host.
 *
 *   gplsim --root GPLDIR trk daytona          load the track model, print surface samples
 */
#include "ghidra.h"
#include "gmem.h"
#include "psys.h"
#include "core/fs.h"
#include "sim_gen.c.protos.h"

#include <setjmp.h>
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

/* Place the player car at (dlong, dlat) meters and run the physics for `ticks` 36 Hz ticks. */
static int cmd_drive(const char *track, int car_type, int ticks, const char *setup_file)
{
    run_static_ctors();
    /* Program start seeds the papy RNG from a timer (FUN_0040b8f0); a fixed seed keeps runs
     * reproducible. A zero seed would make every rndUniform() 0 (multiplicative generator) and,
     * for one, fail the engine at once. */
    rndSeed(getenv("GPLSIM_SEED") ? atoi(getenv("GPLSIM_SEED")) : 0x2545f491);
    if (!load_track(track)) {
        fprintf(stderr, "track load failed\n");
        return 1;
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
    if (getenv("GPLSIM_SETUPDUMP"))
        fprintf(stderr, "car %p +0x310 %d player %d wheel0 %#x mass %g\n", car, *(int *)((uint8_t *)car + 0x310),
                *(int *)0x5fcb5a, *(uint32_t *)0x79b918, *(uint32_t *)0x79b918 ? *(float *)GPTR(*(uint32_t *)0x79b918 + 0xc) : -1.0f);
    /* Default setup for the car type (FUN_004514c0 without loading the player's setup file). */
    FUN_004889c0((void *)0x775408, gh_u2f((uint32_t)car_type), 3);
    FUN_004889c0((void *)0x775120, gh_u2f((uint32_t)car_type), 3);
    /* Optional setup file. Without one the game uses the car's default setup, as here. (The
     * setups/setups65 files belong to the 1965 mod and do not match the exe's 1967 car tables.) */
    if (setup_file && !load_setup((void *)0x775408, setup_file))
        fprintf(stderr, "warning: cannot load setup %s\n", setup_file);
    if (getenv("GPLSIM_DTDIV")) { /* experiment: smaller integration step */
        float k = (float)atof(getenv("GPLSIM_DTDIV"));
        *(float *)0x559530 /= k;
        *(float *)0x559538 /= k;
    }
    if (!FUN_004a12e0()) {              /* multibody: link body hierarchy, 45 DOF check */
        fprintf(stderr, "physics init failed\n");
        return 1;
    }
    printf("physics bodies linked\n");

    /* Start position: Daytona grid stall 0 (track.ini) = dlong 4004.30 m, dlat 9.5 m. */
    int32_t out[6] = {0};
    FUN_0045fc70(0, out, (int)(4004.30 * UNITS_PER_M), (int)(9.5 * UNITS_PER_M));
    float x = (float)(out[0] / UNITS_PER_M), y = (float)(out[1] / UNITS_PER_M);
    printf("start at x %.2f y %.2f\n", x, y);

    for (float dl = 0; dl < 4100; dl += 500) {
        float o[10] = {0};
        int32_t io[6] = {0};
        FUN_00462a50(&o[0], &o[1], &o[2], &o[3], &o[4], &o[5], &o[6], &o[7], &o[8], &o[9], dl, 9.5f, 0);
        FUN_0045fc70(0, io, (int)(dl * UNITS_PER_M), (int)(9.5 * UNITS_PER_M));
        printf("dlong %6.0f  float-model %8.2f %8.2f %6.2f   int-model %8.2f %8.2f %6.2f\n", dl, o[0],
               o[1], o[2], io[0] / UNITS_PER_M, io[1] / UNITS_PER_M, io[2] / UNITS_PER_M);
    }
    {
        float *e = (float *)(*(uint32_t *)0x6aea1c + 5 * 0x5a0);
        float c = (1000.0f - e[1]) * e[3];
        long double a = (long double)e[0x10] * c + e[0xf];
        float r = e[0xd] - 9.5f;
        printf("manual sec5 @1000: frac %g angle %Lg -> %g %g\n", c, a, (float)(sinl(a) * r + e[9]),
               (float)(e[10] - cosl(a) * r));
    }
    for (int sec = 0; sec < 19; sec++) {
        int32_t *e = (int32_t *)(*(uint32_t *)0x6aea1c + sec * 0x5a0);
        int32_t *r = (int32_t *)((int32_t *)*(uint32_t *)0x6b7fd8)[sec];
        if (e[0] != 2)
            continue;
        printf("fsec %2d:", sec);
        for (int k = 1; k < 17; k++)
            printf(" %.4g", gh_u2f((uint32_t)e[k]));
        printf("\n   raw:");
        for (int k = 0; k < 13; k++)
            printf(" %d", r[k]);
        printf("\n");
    }
    {
        float o[10] = {0};
        FUN_00462a50(&o[0], &o[1], &o[2], &o[3], &o[4], &o[5], &o[6], &o[7], &o[8], &o[9], 4004.30f, 9.5f, 0);
        printf("track query at start:");
        for (int k = 0; k < 10; k++)
            printf(" %g", o[k]);
        printf("\n");
    }
    FUN_0046b9b0((int)car);             /* the "enter car" steps of FUN_004a15a0 */
    FUN_004a1ac0();
    FUN_004a1ae0();
    FUN_004a1be0();
    FUN_004a1c10(4004.30f, 9.5f);       /* place at (dlong, dlat) m; builds the multibody model */
    ((int32_t *)car)[0x119] = 0;        /* rest of FUN_004a15a0: ... and enable the controls */
    FUN_004a10e0(0);
    printf("car placed, model built\n");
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

    for (int b = 0; b < 12; b++) {
        uint8_t *body = (uint8_t *)(0x547b68 + b * 0x504);
        for (int off = 0x90; off < 0x504; off += 4) {
            uint32_t ptr = *(uint32_t *)(body + off);
            if (ptr >= 0x400000 && ptr < 0x980000 && (ptr & 3) == 0 && isnan(*(float *)ptr))
                printf("NaN: body %-10s +%#05x -> cell %#x\n", body, off, ptr);
        }
    }
    float *state = (float *)0x78ac80;
    if (getenv("GPLSIM_SETUPDUMP")) {
        uint8_t *su = (uint8_t *)0x775408;
        for (int o = 0x3d; o < 0x55; o += 4)
            fprintf(stderr, " %03x:%.4g/%d", o, *(float *)(su + o), *(int *)(su + o));
        for (int o = 0x156; o < 0x1d2; o += 4)
            fprintf(stderr, "%s%03x:%10.4g", (o - 0x156) % 32 ? " " : "\n", o, *(float *)(su + o));
        for (int o = 0x1d3; o < 0x2db; o += 4)
            fprintf(stderr, "%s%03x:%10.4g", (o - 0x1d3) % 32 ? " " : "\n", o, *(float *)(su + o));
        fprintf(stderr, "\n");
    }
    if (getenv("GPLSIM_SETUPDUMP"))
        for (int b = 0; b < 12; b++) {
            uint8_t *body = (uint8_t *)(0x547b68 + b * 0x504);
            fprintf(stderr, "body %-9s m %8.3f I %8.3f %8.3f %8.3f  r %7.3f %7.3f %7.3f  a %7.2f %7.2f %7.2f\n",
                    body, *(float *)(body + 0x5c), *(float *)(body + 0x60), *(float *)(body + 0x64),
                    *(float *)(body + 0x68), *(float *)(body + 0x44), *(float *)(body + 0x48),
                    *(float *)(body + 0x4c), *(float *)(body + 0x50), *(float *)(body + 0x54),
                    *(float *)(body + 0x58));
        }
    if (getenv("GPLSIM_TAPECALLS")) {
        void tape_dump_calls(void);
        tape_dump_calls();
    }
    printf("state after placement:");
    for (int k = 0; k < 45; k++)
        printf("%s%g", k % 9 ? " " : "\n  ", state[k]);
    printf("\n");
    /* Game state the control code checks (FUN_004a2c90): driving (state 3), session running
     * (phase 3: past the "brake held" phase 1), view on the player's car. */
    GAME_STATE = 3;
    SESSION_PHASE = 3;
    *(uint32_t *)(VIEW + 0xc) = (uint32_t)(uintptr_t)car;
    for (int ch = 0; ch < 0x30; ch++) /* analog control channels */
        *(int32_t *)(CTRL_ANALOG + ch * 0x1d) = 1;
    const char *script = getenv("GPLSIM_INPUT");
    for (int t = 0; t < ticks; t++) {
        apply_inputs(script, t / 36.0);
        psys_tick();
        FUN_004a4a20((undefined4)(uintptr_t)FUN_0046b990, (undefined4)(uintptr_t)FUN_0046db90);
        if (t % 9 == 0) {
            float speed = sqrtf(state[1] * state[1] + state[3] * state[3] + state[5] * state[5]);
            printf("t=%6.3f  pos %9.3f %9.3f %7.3f  vel %8.3f %8.3f %8.3f  %6.1f km/h  rpm %5.0f  gear %d"
                   "  thr %.2f brk %.2f str %+.2f\n",
                   t / 36.0, state[0], state[2], state[4], state[1], state[3], state[5], speed * 3.6f,
                   (double)(float)FUN_004a46e0(), CURRENT_GEAR - 1, *(float *)0x78ac28,
                   *(float *)0x78ae0c, *(float *)0x78ac78);
            if (getenv("GPLSIM_INPUTS9")) {
                printf("   in9:");
                for (int k = 0; k < 9; k++)
                    printf(" %g", ((float *)0x78abf8)[k]);
                printf("  eng %g clutch %g  car8c %g c115 %g c119 %g\n", state[34], *(float *)0x78ae10,
                       *(float *)((uint8_t *)car + 0x8c), ((float *)car)[0x115], ((float *)car)[0x119]);
            }
        }
    }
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
    fprintf(stderr, "usage: gplsim [--root DIR] trk <track>\n");
    return 2;
}
