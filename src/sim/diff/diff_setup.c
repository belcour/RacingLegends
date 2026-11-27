/* gplsim diff setup: race/setup + race/carspec against the translated original.
 *
 *   gplsim --root .. diff setup [random_cases] [seed]     (default 2000 random setups)
 *
 * Parts, all on the live setup object 0x775408:
 *  (a) default setup FUN_004889c0 for the 7 cars × levels 1–4 (after the ctor FUN_004887a0),
 *      with the engine defaults read from the original's engine object;
 *  (b) STGP decode FUN_004892c0 on every setup file under ../setups* (v3 as is; v4 files, which
 *      the original rejects, decoded as v3 payloads), plus the v3 encode bytes;
 *  (c) derived values FUN_00489f70 on (a), (b) and random garage setups;
 *  (d) spring / damper tables FUN_0049e590 / FUN_0049e5f0 with the original's derived inputs;
 *  (e) per-car body geometry FUN_0049e990 after a full model build (FUN_004a1de0), one forked
 *      child per car type: body template fields, cells, and the live suspension tables. */
#include "diff/diff.h"
#include "ghidra.h"
#include "gmem.h"
#include "psys.h"
#include "sim_gen.c.protos.h"
#include "core/fs.h"

#include "race/carspec.h"
#include "race/setup.h"

#include <dirent.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/wait.h>
#include <unistd.h>

#define SETUP_OBJ 0x775408u
#define PLAYER_INDEX (*(int16_t *)0x5fcb5a)

static float getf(uint32_t a) { float f; memcpy(&f, (void *)(uintptr_t)a, 4); return f; }
static int32_t geti(uint32_t a) { int32_t i; memcpy(&i, (void *)(uintptr_t)a, 4); return i; }
static void puti(uint32_t a, int32_t v) { memcpy((void *)(uintptr_t)a, &v, 4); }
/* a float cell behind a handle (pointer to the cell) */
static float cellf(uint32_t handle) { return getf((uint32_t)geti(handle)); }

static uint64_t rng_state = 0x9e3779b97f4a7c15ull;
static double urand(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return (double)(rng_state >> 11) * (1.0 / 9007199254740992.0);
}
static double steps(double lo, double hi, double step)
{
    int n = (int)((hi - lo) / step + 0.5);
    return lo + step * (int)(urand() * (n + 1));
}
static int irange(int lo, int hi) { return lo + (int)(urand() * (hi - lo + 1)); }

/* ---- stats ---- */
enum {
    S_DEF_RATIO, S_DEF_INDEX, S_DEF_OTHER,
    S_DEC_FIELDS, S_ENC_BYTES,
    S_JACK, S_SPRUNG, S_CORNER, S_REST, S_CAMBER, S_TRAVEL, S_BIAS, S_LSD,
    S_SPRING, S_DAMPER,
    S_COUNT
};
static DiffStat st[S_COUNT] = {
    {"default ratio", 0, 0, 1e-6},   {"default index", 0, 0, 0},     {"default other", 0, 0, 1e-4},
    {"decode fields", 0, 0, 0},      {"encode bytes", 0, 0, 0},
    {"jack mass kg", 0, 0, 1e-4},    {"sprung mass kg", 0, 0, 1e-3}, {"corner mass kg", 0, 0, 1e-3},
    {"rest offset m", 0, 0, 1e-6},   {"camber cell rad", 0, 0, 1e-6}, {"travel m", 0, 0, 1e-7},
    {"brake bias", 0, 0, 1e-7},      {"lsd factors", 0, 0, 1e-6},
    {"spring table N", 0, 0, 0.2},  {"damper table N", 0, 0, 0.01},
};

/* Compare every field of the original setup object with s. */
static void compare_setup_fields(int stat, long c, const Setup *s)
{
    const uint32_t o = SETUP_OBJ;
    for (int i = 0; i < 9; i++) {
        diff_stat_add(&st[stat], c, getf(o + 0x1d3 + 4 * i), s->ratio[i]);
        diff_stat_add(&st[stat], c, geti(o + 0x1f7 + 4 * i), s->ratio_index[i]);
    }
    for (int i = 0; i < 4; i++) {
        diff_stat_add(&st[stat], c, getf(o + 0x22f + 4 * i), s->pressure[i]);
        diff_stat_add(&st[stat], c, getf(o + 0x23f + 4 * i), s->wheel_rate[i]);
        diff_stat_add(&st[stat], c, geti(o + 0x24f + 4 * i), s->bump[i]);
        diff_stat_add(&st[stat], c, geti(o + 0x25f + 4 * i), s->rebound[i]);
        diff_stat_add(&st[stat], c, getf(o + 0x26f + 4 * i), s->camber[i]);
        diff_stat_add(&st[stat], c, getf(o + 0x27f + 4 * i), s->bump_rubber_force[i]);
        diff_stat_add(&st[stat], c, getf(o + 0x28f + 4 * i), s->travel[i]);
        diff_stat_add(&st[stat], c, getf(o + 0x29f + 4 * i), s->bump_rubber_len[i]);
    }
    for (int i = 0; i < 2; i++) {
        diff_stat_add(&st[stat], c, getf(o + 0x21b + 4 * i), s->diff_ramp[i]);
        diff_stat_add(&st[stat], c, getf(o + 0x2af + 4 * i), s->toe[i]);
        diff_stat_add(&st[stat], c, getf(o + 0x2b7 + 4 * i), s->arb[i]);
        diff_stat_add(&st[stat], c, getf(o + 0x2bf + 4 * i), s->ride[i]);
    }
    diff_stat_add(&st[stat], c, geti(o + 0x223), s->diff_plates);
    diff_stat_add(&st[stat], c, getf(o + 0x227), s->fuel);
    diff_stat_add(&st[stat], c, getf(o + 0x22b), s->steer_ratio);
    diff_stat_add(&st[stat], c, geti(o + 0x2cb), s->brake_bias);
    diff_stat_add(&st[stat], c, *(uint8_t *)(uintptr_t)(o + 0x1d2), s->flag);
}

/* ---- original car and setup ---- */
static void *g_car;

static void boot_car(void)
{
    diff_boot();
    rndSeed(0x2545f491);
    FUN_0046b6d0();
    *(uint8_t *)0x6cb4f8 = 1;          /* roster slot 0: in use, human (as main.c sim_start) */
    *(int32_t *)(0x6cb4fc + 0x70) = 3;
    PLAYER_INDEX = 0;
    *(uint32_t *)0x5fd4f0 = (uint32_t)(uintptr_t)gmem_alloc(256);
    g_car = FUN_0046b990(0);
}

static void select_car(int type)
{
    *(int32_t *)(0x6cb4fc + 0x6c) = type;
    FUN_0046dc50(g_car, type, 0);
}

static void engine_defaults(SetupGearDefaults *g)
{
    uint32_t e = (uint32_t)(uintptr_t)g_car + 0xc;
    g->forward_gears = geti(e + 0x94);
    for (int i = 0; i < 8; i++)
        g->ratio[i] = getf(e + 0x98 + 4 * i);
    g->final_drive = getf(e + 0xb8);
}

/* Load s into the original object through its own decoder (identical float values). */
static void load_original(const Setup *s)
{
    uint8_t *buf = gmem_alloc(256);
    setup_encode(s, buf);
    FUN_004892c0((void *)SETUP_OBJ, 0, 3, (undefined4 *)buf);
    puti(SETUP_OBJ + 0x4d, s->car_type);
}

/* (c) + (d) for one setup already loaded into both. */
static void compare_derived(long c, const Setup *s)
{
    const uint32_t o = SETUP_OBJ;
    CarDerived d;
    FUN_00489f70((void *)o);
    setup_derive(s, &d);
    for (int w = 0; w < 4; w++) {
        diff_stat_add(&st[S_JACK], c, getf(o + 0x1a2 + 4 * w), d.jack_mass[w]);
        diff_stat_add(&st[S_SPRUNG], c, getf(o + 0x1b2 + 4 * w), d.sprung_mass[w]);
        diff_stat_add(&st[S_CORNER], c, getf(o + 0x1c2 + 4 * w), d.corner_mass[w]);
        diff_stat_add(&st[S_REST], c, getf(o + 0x156 + 4 * w), d.rest_offset[w]);
        diff_stat_add(&st[S_CAMBER], c, getf(o + 0x166 + 4 * w), d.camber_cell[w]);
        diff_stat_add(&st[S_TRAVEL], c, getf(o + 0x176 + 4 * w), d.travel[w]);
    }
    diff_stat_add(&st[S_BIAS], c, getf(o + 0x186), d.brake_bias);
    for (int j = 0; j < 2; j++) {
        diff_stat_add(&st[S_LSD], c, getf(o + 0x18a + 4 * j), d.lsd_k[j]);
        diff_stat_add(&st[S_LSD], c, getf(o + 0x192 + 4 * j), d.lsd_cos[j]);
        diff_stat_add(&st[S_LSD], c, getf(o + 0x19a + 4 * j), d.lsd_plates);
    }

    /* (d) tables from the original's derived inputs (as 0x49e990 computes them) */
    static uint8_t *tab;
    if (!tab)
        tab = gmem_alloc(0x200);
    for (int w = 0; w < 4; w++) {
        SuspSpringParams p = {
            .k = (float)(-getf(o + 0x23f + 4 * w) * 175.0),
            .contact = (float)(getf(o + 0x156 + 4 * w) + 0.54 * getf(o + 0x176 + 4 * w)),
            .len = (float)(getf(o + 0x29f + 4 * w) * 0.02538),
            .kbr = -getf(o + 0x27f + 4 * w)};
        uint32_t t = (uint32_t)(uintptr_t)tab;
        FUN_0049e590((int)t, (float)p.k, (float)p.contact, (float)p.len, (float)p.kbr);
        SuspSpringTable mine;
        susp_spring_build(&mine, &p);
        for (int j = 0; j < SUSP_SPRING_POINTS; j++)
            diff_stat_add(&st[S_SPRING], c * 100 + w, getf(t + 0xc + 4 * j), mine.y[j]);
        SuspDamperParams q;
        susp_damper_params(s, w, &q);
        FUN_0049e5f0((int)t, (float)q.bump, (float)q.rebound);
        SuspDamperParams qf = {(float)q.bump, (float)q.rebound};
        SuspDamperTable md;
        susp_damper_build(&md, &qf);
        for (int j = 0; j < SUSP_DAMPER_POINTS; j++)
            diff_stat_add(&st[S_DAMPER], c * 100 + w, getf(t + 0xc + 4 * j), md.y[j]);
    }
}

/* ---- (b) setup files ---- */
static int setup_type_from_ext(const char *name)
{
    const char *dot = strrchr(name, '.');
    if (!dot || strlen(dot) != 4)
        return -1;
    for (int t = 0; t < CAR_TYPES; t++)
        if (!strncasecmp(dot + 1, car_setup_abbrev[t], 2))
            return t;
    return -1;
}

static long test_files(long c0, int *nfiles, int *nv4_rejected)
{
    char root[1024];
    long c = c0;
    if (!fs_resolve("setups", root, sizeof root)) {
        printf("  (no setups directory)\n");
        return c;
    }
    DIR *d0 = opendir(root);
    struct dirent *e0;
    while (d0 && (e0 = readdir(d0))) {
        if (e0->d_name[0] == '.')
            continue;
        char sub[1400];
        snprintf(sub, sizeof sub, "%s/%s", root, e0->d_name);
        DIR *d1 = opendir(sub);
        struct dirent *e1;
        while (d1 && (e1 = readdir(d1))) {
            char path[1700];
            snprintf(path, sizeof path, "%s/%s", sub, e1->d_name);
            FILE *f = fopen(path, "rb");
            if (!f)
                continue;
            uint8_t data[4096];
            size_t n = fread(data, 1, sizeof data, f);
            fclose(f);
            if (n < 12 + 249 || memcmp(data, "PGTS", 4))
                continue;
            int version = (int)(data[4] | data[5] << 8);
            uint8_t *blob = gmem_alloc(n);
            memcpy(blob, data + 12, n - 12);
            /* the original refuses v4 outright */
            int r4 = FUN_004892c0((void *)SETUP_OBJ, 0, version, (undefined4 *)blob);
            Setup s;
            setup_init(&s);
            if (version == 4) {
                size_t mine_used = setup_decode(&s, data + 12, n - 12, version);
                if (r4 == 0 && mine_used == 0)
                    (*nv4_rejected)++;
                setup_init(&s);
            }
            FUN_004887a0((void *)SETUP_OBJ);
            int used = FUN_004892c0((void *)SETUP_OBJ, 0, 3, (undefined4 *)blob);
            size_t mine = setup_decode(&s, data + 12, n - 12, 3);
            diff_stat_add(&st[S_DEC_FIELDS], c, used, (double)mine);
            compare_setup_fields(S_DEC_FIELDS, c, &s);
            /* encode: original write direction vs ours */
            uint8_t *out = gmem_alloc(256);
            uint8_t enc[256];
            FUN_004892c0((void *)SETUP_OBJ, 1, 3, (undefined4 *)out);
            setup_encode(&s, enc);
            for (int i = 0; i < 249; i++)
                diff_stat_add(&st[S_ENC_BYTES], c, out[i], enc[i]);
            int type = setup_type_from_ext(e1->d_name);
            if (type >= 0) {
                s.car_type = type;
                puti(SETUP_OBJ + 0x4d, type);
                compare_derived(c, &s);
            }
            (*nfiles)++;
            c++;
        }
        if (d1)
            closedir(d1);
    }
    if (d0)
        closedir(d0);
    return c;
}

/* ---- (e) body geometry, in a child process per car ---- */
enum { G_MASS, G_INERTIA, G_POS, G_ANGLE, G_CELLS, G_TABLES, G_COUNT };

static int body_child(int type)
{
    DiffStat g[G_COUNT] = {
        {"body mass kg", 0, 0, 1e-3},     {"body inertia", 0, 0, 1e-3},
        {"body origin m", 0, 0, 1e-6},    {"body euler deg", 0, 0, 1e-4},
        {"cells", 0, 0, 1e-3},            {"live susp tables N", 0, 0, 0.2},
    };
    select_car(type);
    FUN_004887a0((void *)SETUP_OBJ);
    FUN_004889c0((void *)SETUP_OBJ, gh_u2f((uint32_t)type), 3);
    if (!FUN_004a12e0()) {
        printf("  body %s: physics init failed\n", car_dir_names[type]);
        return 1;
    }
    FUN_0046b9b0((int)(uintptr_t)g_car);
    FUN_004a1ac0();
    FUN_004a1ae0();
    FUN_004a1be0();
    FUN_004a1de0(0, 0, 0, 0.0f, 0.0f, 0.0f);   /* derive (0x489f70) + model build (0x49e990) */

    Setup s;
    SetupGearDefaults gd;
    engine_defaults(&gd);
    setup_init(&s);
    setup_default(&s, type, 3, &gd);
    CarDerived d;
    CarGeometry geo;
    setup_derive(&s, &d);
    double torque = getf((uint32_t)(uintptr_t)g_car + 0x2ec);
    car_geometry(&s, &d, torque, &geo);

    static const char *const names[4] = {"lfhub", "rfhub", "lrwheel", "rrwheel"};
    uint32_t ch = (uint32_t)(uintptr_t)FUN_004aef80((byte *)"chassis");
    diff_stat_add(&g[G_MASS], 0, getf(ch + 0x5c), geo.chassis_mass);
    for (int i = 0; i < 3; i++)
        diff_stat_add(&g[G_INERTIA], 0, getf(ch + 0x60 + 4 * i), geo.chassis_inertia[i]);
    for (int w = 0; w < 4; w++) {
        uint32_t b = (uint32_t)(uintptr_t)FUN_004aef80((byte *)names[w]);
        diff_stat_add(&g[G_MASS], w + 1, getf(b + 0x5c), geo.wheel[w].mass);
        for (int i = 0; i < 3; i++) {
            diff_stat_add(&g[G_POS], w * 3 + i, getf(b + 0x44 + 4 * i), geo.wheel[w].origin[i]);
            double want = geo.wheel[w].euler_deg[i];
            /* the front hubs' yaw stays the template's (steering is prescribed) */
            if (!(w < 2 && i == 0))
                diff_stat_add(&g[G_ANGLE], w * 3 + i, getf(b + 0x50 + 4 * i), want);
        }
    }
    for (int w = 0; w < 2; w++) {
        uint32_t b = (uint32_t)(uintptr_t)FUN_004aef80((byte *)(w ? "rfwheel" : "lfwheel"));
        diff_stat_add(&g[G_ANGLE], 20 + w, getf(b + 0x58), geo.front_wheel_roll_deg[w]);
    }
    uint32_t fu = (uint32_t)(uintptr_t)FUN_004aef80((byte *)"fuel");
    for (int i = 0; i < 3; i++)
        diff_stat_add(&g[G_POS], 30 + i, getf(fu + 0x44 + 4 * i), geo.fuel_pos[i]);
    long k = 0;
    for (int w = 0; w < 4; w++) {
        diff_stat_add(&g[G_CELLS], k++, cellf(0x78a9b0 + 4 * w), geo.camber_cell[w]);
        diff_stat_add(&g[G_CELLS], k++, getf(0x78ab78 + 4 * w), geo.toe_half[w]);
        diff_stat_add(&g[G_CELLS], k++, cellf(0x78aa08 + 4 * w), geo.brake_torque[w]);
        diff_stat_add(&g[G_CELLS], k++, cellf(0x78a7d8 + 4 * w), geo.camber_gain[w]);
        diff_stat_add(&g[G_CELLS], k++, cellf(0x78aa18 + 4 * w), geo.bump_steer[w]);
        diff_stat_add(&g[G_CELLS], k++, getf(0x55c988 + 4 * w), geo.spring_k[w]);
        diff_stat_add(&g[G_CELLS], k++, getf(0x79b8d0 + 0x111 * w), geo.cold_pressure[w]);
        diff_stat_add(&g[G_CELLS], k++, cellf(0x78a8e8 + 4 * w), d.rest_offset[w]);
    }
    diff_stat_add(&g[G_CELLS], k++, cellf(0x55d110), geo.arb_k[0]);
    diff_stat_add(&g[G_CELLS], k++, cellf(0x55d114), geo.arb_k[1]);
    diff_stat_add(&g[G_CELLS], k++, cellf(0x78a874), geo.steer_camber);
    diff_stat_add(&g[G_CELLS], k++, getf(0x55c968), geo.aero_c);
    diff_stat_add(&g[G_CELLS], k++, cellf(0x78a9a8), geo.air_density);
    /* live tables built by 0x49e840 vs our full pipeline */
    for (int w = 0; w < 4; w++) {
        SuspSpringParams p;
        SuspDamperParams q;
        SuspSpringTable t;
        SuspDamperTable u;
        susp_spring_params(&s, &d, w, &p);
        susp_damper_params(&s, w, &q);
        susp_spring_build(&t, &p);
        susp_damper_build(&u, &q);
        uint32_t ts = (uint32_t)geti(0x55cb68 + 4 * w), td = (uint32_t)geti(0x55d088 + 4 * w);
        for (int j = 0; j < SUSP_SPRING_POINTS; j++)
            diff_stat_add(&g[G_TABLES], w * 100 + j, getf(ts + 0xc + 4 * j), t.y[j]);
        for (int j = 0; j < SUSP_DAMPER_POINTS; j++)
            diff_stat_add(&g[G_TABLES], 1000 + w * 100 + j, getf(td + 0xc + 4 * j), u.y[j]);
    }
    printf("  body %s:\n", car_dir_names[type]);
    fflush(stdout);
    int bad = diff_stat_report(g, G_COUNT);
    fflush(stdout);
    return bad;
}

int diff_setup(int argc, char **argv)
{
    long ncases = argc > 1 ? atol(argv[1]) : 2000;
    if (argc > 2)
        rng_state ^= (uint64_t)strtoull(argv[2], NULL, 0) * 0x2545f4914f6cdd1dull;
    boot_car();

    /* (a) defaults */
    long c = 0;
    for (int type = 0; type < CAR_TYPES; type++) {
        select_car(type);
        SetupGearDefaults gd;
        engine_defaults(&gd);
        for (int level = 1; level <= 4; level++, c++) {
            FUN_004887a0((void *)SETUP_OBJ);
            FUN_004889c0((void *)SETUP_OBJ, gh_u2f((uint32_t)type), level);
            Setup s;
            setup_init(&s);
            setup_default(&s, type, level, &gd);
            for (int i = 0; i < 9; i++) {
                diff_stat_add(&st[S_DEF_RATIO], c, getf(SETUP_OBJ + 0x1d3 + 4 * i), s.ratio[i]);
                diff_stat_add(&st[S_DEF_INDEX], c, geti(SETUP_OBJ + 0x1f7 + 4 * i),
                              s.ratio_index[i]);
            }
            compare_setup_fields(S_DEF_OTHER, c, &s);
            diff_stat_add(&st[S_DEF_OTHER], c, geti(SETUP_OBJ + 0x45), s.forward_gears);
            diff_stat_add(&st[S_DEF_OTHER], c, geti(SETUP_OBJ + 0x49), s.level);
            diff_stat_add(&st[S_DEF_OTHER], c, geti(SETUP_OBJ + 0x4d), s.car_type);
            diff_stat_add(&st[S_DEF_OTHER], c, getf(SETUP_OBJ + 0x3d), s.fuel_capacity);
            compare_derived(c, &s);
        }
    }
    printf("defaults: %ld cases (7 cars x 4 levels)\n", c);

    /* (b) files */
    int nfiles = 0, nv4 = 0;
    c = test_files(1000, &nfiles, &nv4);
    printf("setup files: %d decoded, %d v4 files rejected by both\n", nfiles, nv4);

    /* (c) random garage setups */
    for (long i = 0; i < ncases; i++, c++) {
        Setup s;
        setup_init(&s);
        s.car_type = irange(0, CAR_TYPES - 1);
        const CarSpec *spec = &car_specs[s.car_type];
        for (int w = 0; w < 4; w++) {
            s.pressure[w] = steps(16, 30, 1);
            s.wheel_rate[w] = w < 2 ? steps(50, 100, 5) : steps(70, 120, 5);
            s.bump[w] = irange(1, 5);
            s.rebound[w] = irange(1, 5);
            s.camber[w] = steps(-5, 2, 0.25);
            s.bump_rubber_len[w] = steps(1.0, 2.5, 0.25);
        }
        for (int a = 0; a < 2; a++) {
            s.toe[a] = steps(-0.5, 0.5, 0.025);
            s.arb[a] = urand() < 0.15 ? 0 : steps(40, 200, 10);
            s.ride[a] = steps(2.5, 5, 0.25);
            s.diff_ramp[a] = steps(30, 85, 5);
        }
        s.diff_plates = irange(1, 6);
        s.fuel = steps(1, spec->fuel_capacity * 0.3524, 0.5);
        s.steer_ratio = steps(7, 20, 1);
        s.brake_bias = irange(0, 100);
        load_original(&s);
        /* compare what the original actually holds (float values) */
        Setup back = s;
        uint8_t enc[256];
        setup_encode(&s, enc);
        setup_decode(&back, enc, 249, 3);
        back.car_type = s.car_type;
        compare_derived(c, &back);
    }
    printf("random setups: %ld\n", ncases);
    int bad = diff_stat_report(st, S_COUNT);

    /* (e) body geometry (fork: the model can be built once per process) */
    fflush(stdout);
    for (int type = 0; type < CAR_TYPES; type++) {
        pid_t pid = fork();
        if (pid == 0)
            _exit(body_child(type) ? 1 : 0);
        int status = 0;
        waitpid(pid, &status, 0);
        if (!WIFEXITED(status)) {
            printf("  body %s: child crashed (signal %d)\n", car_dir_names[type],
                   WIFSIGNALED(status) ? WTERMSIG(status) : 0);
            bad++;
        } else if (WEXITSTATUS(status)) {
            bad++;
        }
    }
    printf("diff setup: %s\n", bad ? "FAIL" : "ok");
    return bad ? 1 : 0;
}
