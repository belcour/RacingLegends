/* gplsim diff engine: race/rng, race/engine, race/driveline and race/controls against the
 * translated original.
 *
 *   gplsim --root .. diff engine [cases] [seed]     (default 20000 cases per part)
 *
 * Parts:
 *  (a) papy RNG: rndSeed/rndInt/rndUniform/rndNormal sequences and the final state;
 *  (b) engine init FUN_0049b750 for all 10 engines: BMEP cubic, gross/friction tables, fields;
 *  (c) torque FUN_0049b7f0 on random (rpm, throttle, pf) for all engines;
 *  (d) housekeeping FUN_0049b8e0 sequences on the player's engine (car 0 + 0xc) with a fake car
 *      object (vtable +0xc/+0x10 → damage record, +0x14 notify) and random damage/fuel/rpm,
 *      identical RNG seeds; the papy state must stay identical (decisions), fields are compared
 *      after every tick;
 *  (e) projection matrix FUN_0049f680 for every gear × clutch state and random inertias
 *      (fake bodies for 0x78a878/0x78aa00/0x78a8c4/0x78a9d0, matrix handles redirected);
 *  (f) Coulomb clamp FUN_004a0710 and LSD capacity FUN_004a0ba0 on random arguments;
 *  (g) controls: the original per-tick FUN_004a2770 (whole) and, per sub-step, the control part
 *      of FUN_004a38f0 — interpolation and steering compliance transcribed from the
 *      decompilation as glue, calling the original FUN_004a4500, FUN_004a3bc0 (shift machine and
 *      clutch limiter) and FUN_004a46e0 — against controls_tick/controls_substep on scripted
 *      random driving (pedals, keyboard, sequential/H-pattern/auto shifting, aids, starter, game
 *      state gates). FUN_004a38f0 itself also drives the multibody, so it cannot run here.
 *
 * Tolerances: the original computes in float/x87, the rewrite in double. */
#include "diff/diff.h"
#include "ghidra.h"
#include "gmem.h"
#include "psys.h"
#include "sim_gen.c.protos.h"

/* hand-corrected in fix/driveline_fix.c (not in the generated prototypes) */
void FUN_0049f680(int param_1);
void FUN_004a0ba0(undefined4 *param_1);

#include "race/controls.h"
#include "race/driveline.h"
#include "race/engine.h"
#include "race/rng.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static float getf(uint32_t a) { float f; memcpy(&f, (void *)(uintptr_t)a, 4); return f; }
static void putf(uint32_t a, double v) { float f = (float)v; memcpy((void *)(uintptr_t)a, &f, 4); }
static int32_t geti(uint32_t a) { int32_t i; memcpy(&i, (void *)(uintptr_t)a, 4); return i; }
static void puti(uint32_t a, int32_t v) { memcpy((void *)(uintptr_t)a, &v, 4); }
static void putb(uint32_t a, uint8_t v) { *(uint8_t *)(uintptr_t)a = v; }
static double getd(uint32_t a) { double d; memcpy(&d, (void *)(uintptr_t)a, 8); return d; }
static void putd(uint32_t a, double v) { memcpy((void *)(uintptr_t)a, &v, 8); }
static uint32_t addr(const void *p) { return (uint32_t)(uintptr_t)p; }
static double fl(double x) { return (double)(float)x; } /* round a test value to float */

static uint64_t xs = 0x9e3779b97f4a7c15ull;
static double urand(void)
{
    xs ^= xs << 13;
    xs ^= xs >> 7;
    xs ^= xs << 17;
    return (double)(xs >> 11) * (1.0 / 9007199254740992.0);
}
static double uni(double a, double b) { return a + (b - a) * urand(); }
static int irand(int n) { return (int)(urand() * n); }

#define RNG_STATE 0x949d78u

/* ------------------------------------------------------------------ (a) RNG */
static int part_rng(long cases)
{
    DiffStat st[] = {{"rng uniform", 0, 0, 0, 0, 0}, {"rng normal", 0, 0, 1e-12, 0, 0},
                     {"rng state mismatches", 0, 0, 0, 0, 0}};
    PapyRng r;
    for (long c = 0; c < 20; c++) {
        int32_t seed = (int32_t)(urand() * 4294967296.0);
        rndSeed(seed);
        rng_seed(&r, seed);
        for (long i = 0; i < cases; i++) {
            diff_stat_add(&st[0], c, rndUniform(), rng_uniform(&r));
            if (i % 8 == 0) {
                double ref = rndNormal(), mine = rng_normal(&r);
                if (isfinite(ref)) /* u = 0 gives ±inf/NaN in both */
                    diff_stat_add(&st[1], c, ref, mine);
            }
        }
        diff_stat_add(&st[2], c, 0, (uint32_t)geti(RNG_STATE) != r.state);
    }
    printf("(a) papy RNG\n");
    return diff_stat_report(st, 3);
}

/* ------------------------------------------------------------------ (b, c) engine tables, torque */
static int part_tables(long cases)
{
    DiffStat st[] = {
        {"bmep psi (by value)", 0, 0, 5e-3, 0, 0}, {"gross table N·m", 0, 0, 5e-3, 0, 0},
        {"friction table N·m", 0, 0, 2e-4, 0, 0}, {"init fields", 0, 0, 1e-4, 0, 0},
        {"torque out N·m", 0, 0, 5e-3, 0, 0}, {"gross torque +0x2c", 0, 0, 5e-3, 0, 0},
        {"friction torque +0x30", 0, 0, 2e-4, 0, 0},
    };
    uint8_t *obj = gmem_alloc(0x400);
    uint32_t E = addr(obj);
    for (int type = 0; type < ENGINE_COUNT; type++) {
        memset(obj, 0, 0x400);
        FUN_0049b750(obj, 0, type, gh_f2u(0.7f));
        Engine e;
        engine_init(&e, type, 0.7);
        /* compare the cubics by value: the original's float closed form cancels badly (Repco:
         * a = -9.9e-15 instead of 0, d = 30.0027 instead of 30) */
        for (int i = 0; i < ENGINE_TABLE_SAMPLES; i++) {
            double x = 200.0 * i, a[4];
            for (int k = 0; k < 4; k++)
                a[k] = getf(E + 4u * (uint32_t)k);
            diff_stat_add(&st[0], type * 100 + i, ((a[0] * x + a[1]) * x + a[2]) * x + a[3],
                          ((e.bmep[0] * x + e.bmep[1]) * x + e.bmep[2]) * x + e.bmep[3]);
        }
        for (int i = 0; i < ENGINE_TABLE_SAMPLES; i++) {
            diff_stat_add(&st[1], type * 100 + i, getf(E + 0xcc + 4u * (uint32_t)i), e.gross_y[i]);
            diff_stat_add(&st[2], type * 100 + i, getf(E + 0x1dc + 4u * (uint32_t)i), e.friction_y[i]);
        }
        const double fields[][2] = {
            {getf(E + 0x10), e.redline}, {getf(E + 0x1c), e.ambient}, {getf(E + 0x24), e.rpm},
            {getf(E + 0x3c), e.water}, {getf(E + 0x40), e.oil}, {getf(E + 0x44), e.oil_temp},
            {getf(E + 0x48), e.oil_cooling}, {getf(E + 0x50), e.water_temp},
            {getf(E + 0x54), e.water_cooling}, {getf(E + 0x80), e.power_fraction},
            {getf(E + 0x88), e.durability}, {geti(E + 0x94), e.forward_gears},
            {geti(E + 0x78), e.running}, {getf(E + 0xb8), e.final_drive},
            {getf(E + 0x98), e.ratios[0]}, {getf(E + 0xa0), e.ratios[2]},
            {getf(E + 0xb4), e.ratios[7]},
        };
        for (size_t k = 0; k < sizeof fields / sizeof fields[0]; k++)
            diff_stat_add(&st[3], type * 100 + (long)k, fields[k][0], fields[k][1]);
        for (long c = 0; c < cases / ENGINE_COUNT; c++) {
            double rpm = fl(uni(-800, 14000)), thr = fl(urand()), pf = fl(urand() < 0.3 ? 1.0 : urand());
            if (c % 7 == 0)
                rpm = fl(200.0 * irand(70)); /* exactly on samples */
            putf(E + 0x80, pf);
            e.power_fraction = pf;
            float out = 0;
            FUN_0049b7f0(obj, &out, gh_f2u((float)thr), (float)rpm);
            double mine = engine_torque(&e, rpm, thr);
            long id = type * 1000000L + c;
            diff_stat_add(&st[4], id, out, mine);
            diff_stat_add(&st[5], id, getf(E + 0x2c), e.gross_torque);
            diff_stat_add(&st[6], id, getf(E + 0x30), e.friction_torque);
        }
    }
    printf("(b, c) engine tables and torque (10 engines)\n");
    return diff_stat_report(st, 7);
}

/* ------------------------------------------------------------------ (d) housekeeping */
static uint8_t *g_damage;
static int g_notify;
static int vt_damage(int self) { (void)self; return (int)addr(g_damage); }
static int vt_notify(int self) { (void)self; g_notify++; return 0; }

static EngineDamage damage_from_record(void)
{
    uint32_t w4, wc;
    memcpy(&w4, g_damage + 4, 4);
    memcpy(&wc, g_damage + 0xc, 4);
    EngineDamage d = {0};
    d.engine = (double)(float)((wc & 0x3f) * (double)0.015873017f);
    d.engine2 = (double)(float)((wc >> 8 & 3) * (double)0.33333334f);
    d.oil_leak = (double)(float)((w4 >> 26 & 3) * (double)0.33333334f);
    d.water_leak = (double)(float)((w4 >> 28 & 3) * (double)0.33333334f);
    d.fuel_leak = (double)(float)((w4 >> 30) * (double)0.33333334f);
    d.hazard_flag = (wc >> 16) & 1;
    d.out_of_fuel = (wc >> 20) & 1;
    return d;
}

static int part_housekeeping(long cases)
{
    DiffStat st[] = {
        {"pf +0x80", 0, 0, 1e-5, 0, 0}, {"gross power W", 0, 0, 0.5, 0, 0},
        {"friction power W", 0, 0, 0.5, 0, 0}, {"fuel kg", 0, 0, 1e-4, 0, 0},
        {"fuel pressure", 0, 0, 1e-5, 0, 0}, {"oil pressure", 0, 0, 1e-5, 0, 0},
        {"oil temp C", 0, 0, 1e-3, 0, 0}, {"water temp C", 0, 0, 1e-3, 0, 0},
        {"oil qty", 0, 0, 1e-4, 0, 0}, {"water qty", 0, 0, 1e-4, 0, 0},
        {"failure time", 0, 0, 1e-6, 0, 0}, {"sound load", 0, 0, 1e-5, 0, 0},
        {"sound rpm", 0, 0, 1e-2, 0, 0}, {"damage record bits", 0, 0, 0, 0, 0},
        {"events (fuel/notify)", 0, 0, 0, 0, 0}, {"RNG divergence (ticks)", 0, 0, 0, 0, 0},
    };
    enum { NS = 16 };
    uint8_t *car = (uint8_t *)FUN_0046b990(0);
    uint8_t *obj = (uint8_t *)FUN_0049b200(); /* player engine: car 0 + 0xc */
    uint32_t E = addr(obj);
    uint8_t *fake = gmem_alloc(0x400);
    uint32_t *vt = gmem_alloc(0x40);
    g_damage = gmem_alloc(0x20);
    vt[3] = addr((void *)vt_damage);
    vt[4] = addr((void *)vt_damage);
    vt[5] = addr((void *)vt_notify);
    memcpy(fake, &(uint32_t){addr(vt)}, 4);
    PapyRng rng;
    long failures = 0, fuel_events = 0, rng_div = 0, nticks = 0;
    for (long c = 0; c < cases / 50 + 1; c++) {
        int type = irand(ENGINE_COUNT);
        double dur = fl(uni(0.5, 1.5));
        double scale = fl((double[]){0, 0.15, 0.6, 1.0}[irand(4)]);
        putf(0x5f8e88, scale);
        memset(obj, 0, 0x2e0);
        FUN_0049b750(obj, addr(fake), type, gh_f2u((float)dur));
        Engine e;
        engine_init(&e, type, dur);
        double fuel = urand() < 0.2 ? fl(uni(0, 0.05)) : fl(uni(0, 30));
        putd(E + 0x60, fuel);
        e.fuel = fuel;
        if (urand() < 0.2) { /* low oil */
            double oil = fl(uni(0.5, e.oil));
            putf(E + 0x40, oil);
            e.oil = oil;
        }
        uint32_t w4 = (uint32_t)irand(4) << 26 | (uint32_t)irand(4) << 28 | (uint32_t)irand(4) << 30;
        uint32_t wc = (uint32_t)(urand() < 0.5 ? 0 : irand(64)) | (uint32_t)irand(4) << 8 |
                      (urand() < 0.2 ? 1u << 16 : 0);
        if (urand() < 0.6)
            w4 = 0, wc &= ~0x300u;
        memset(g_damage, 0, 0x20);
        memcpy(g_damage + 4, &w4, 4);
        memcpy(g_damage + 0xc, &wc, 4);
        uint32_t my4 = w4, myc = wc;
        int32_t seed = (int32_t)(urand() * 4294967296.0) | 1;
        rndSeed(seed);
        rng_seed(&rng, seed);
        double rpm = fl(uni(800, 11000));
        for (int t = 0; t < 50; t++, nticks++) {
            rpm = fl(fmin(fmax(rpm + uni(-600, 600), -100), 12000));
            double thr = fl(urand()), speed = fl(uni(0, 80));
            float out = 0;
            FUN_0049b7f0(obj, &out, gh_f2u((float)thr), (float)rpm);
            engine_torque(&e, rpm, thr);
            putf(E + 0x20, speed);
            e.air_speed = speed;
            /* my damage values from my own copy of the record */
            uint32_t save4, savec;
            memcpy(&save4, g_damage + 4, 4);
            memcpy(&savec, g_damage + 0xc, 4);
            memcpy(g_damage + 4, &my4, 4);
            memcpy(g_damage + 0xc, &myc, 4);
            EngineTickIn in = {.dt = (double)(1.0f / 36.0f), .player = true, .failure_scale = scale,
                               .damage = damage_from_record()};
            memcpy(g_damage + 4, &save4, 4);
            memcpy(g_damage + 0xc, &savec, 4);
            int notify0 = g_notify;
            FUN_0049b8e0(obj, 1.0f / 36.0f);
            EngineTickOut o;
            engine_tick(&e, &in, &rng, &o);
            /* apply my events to my record copy as the original does */
            if (o.out_of_fuel_event) {
                myc |= 1u << 20;
                fuel_events++;
            }
            if (o.failed) {
                failures++;
                long long q = (long long)((float)o.new_engine_damage * 63.0L);
                myc = ((uint32_t)q ^ myc) & 0x3f ^ myc;
            }
            int my_notify = (int)o.out_of_fuel_event + (int)o.failed;
            if ((uint32_t)geti(RNG_STATE) != rng.state) {
                rng_div++;
                diff_stat_add(&st[15], c * 100 + t, 0, 1);
                break;
            }
            long id = c * 100 + t;
            diff_stat_add(&st[0], id, getf(E + 0x80), e.power_fraction);
            diff_stat_add(&st[1], id, getf(E + 0x34), e.gross_power);
            diff_stat_add(&st[2], id, getf(E + 0x38), e.friction_power);
            diff_stat_add(&st[3], id, getd(E + 0x60), e.fuel);
            diff_stat_add(&st[4], id, getf(E + 0x58), e.fuel_pressure);
            diff_stat_add(&st[5], id, getf(E + 0x4c), e.oil_pressure);
            diff_stat_add(&st[6], id, getf(E + 0x44), e.oil_temp);
            diff_stat_add(&st[7], id, getf(E + 0x50), e.water_temp);
            diff_stat_add(&st[8], id, getf(E + 0x40), e.oil);
            diff_stat_add(&st[9], id, getf(E + 0x3c), e.water);
            diff_stat_add(&st[10], id, getf(E + 0x84), e.failure_time);
            diff_stat_add(&st[11], id, getf(addr(car) + 0x45c), o.sound_load);
            diff_stat_add(&st[12], id, getf(addr(car) + 0x454), o.sound_rpm);
            uint32_t r4, rc;
            memcpy(&r4, g_damage + 4, 4);
            memcpy(&rc, g_damage + 0xc, 4);
            diff_stat_add(&st[13], id, 0, (r4 != my4) + (rc != myc));
            diff_stat_add(&st[14], id, g_notify - notify0, my_notify);
            if (r4 != my4 || rc != myc) { /* resync the record */
                my4 = r4;
                myc = rc;
            }
        }
        (void)NS;
    }
    printf("(d) housekeeping: %ld ticks, %ld failures, %ld out-of-fuel events, %ld RNG divergences\n",
           nticks, failures, fuel_events, rng_div);
    return diff_stat_report(st, 16);
}

/* ------------------------------------------------------------------ (e, f) driveline */
/* FUN_0049f680 transcribed from the decompilation with the clutch value (argument 0, left on
 * the x87 stack by the original and lost by decomp2c as "extraout_ST0") restored; writes the
 * 5×5 matrix to M. Used as the oracle because the translated function reads an uninitialised
 * value. */
typedef long double float10;
static void ref_projection(float c, float ratio, float fd, const float I[4], float M[5][5])
{
    float fVar1, fVar2, fVar3, fVar4, fVar5, fVar6, fVar7, fVar8, fVar9, fVar10, fVar11, fVar12,
        fVar13, fStack_20, fStack_c;
    fVar6 = fd;
  fVar1 = ratio;
  fVar13 = fd * fd;
  fStack_20 = I[0];
  fVar2 = I[1];
  fVar3 = I[2];
  fVar4 = I[3];
  if (fVar1 == 0.0) {
    if ((float10)0.9f <= (float10)c) {
      fVar1 = 1.0 / (fVar2 + fStack_20);
    }
    else {
      fVar1 = 0.0;
    }
    fVar5 = 1.0 / (fVar3 * fVar13 - fVar4 * -2.0);
    fVar3 = fVar5 * fVar3;
    fVar5 = fVar5 * fVar4;
    M[0][0] = -(fVar1 * fVar2);
    M[1][0] = fVar1 * fStack_20;
    M[2][0] = 0;
    M[3][0] = 0;
    M[4][0] = 0;
    M[0][1] = fVar1 * fVar2;
    fVar2 = fVar6 * fVar3;
    fVar6 = fVar6 * fVar5;
    M[1][1] = -(fVar1 * fStack_20);
    fVar1 = fVar13 * fVar3 * -0.5;
    M[2][1] = 0;
    M[3][1] = 0;
    M[4][1] = 0;
    M[0][2] = 0;
    M[1][2] = 0;
    M[2][2] = fVar5 * -2.0;
    M[3][2] = fVar2;
    M[4][2] = fVar2;
    M[0][3] = 0;
    M[1][3] = 0;
    M[2][3] = fVar6;
    M[3][3] = fVar1;
    M[4][3] = fVar1;
    M[0][4] = 0;
    M[1][4] = 0;
    M[2][4] = fVar6;
    M[3][4] = fVar1;
    M[4][4] = fVar1;
    return;
  }
  fVar5 = fVar1 * fVar1;
  fStack_c = 1.0;
  if ((float10)0.9f > (float10)c) {
    fStack_20 = 0.0;
    fStack_c = 0.0;
  }
  fVar7 = (fVar2 + fStack_20) * fVar5;
  fVar9 = fVar4 * -2.0;
  fVar8 = fVar3 + fVar7;
  fVar10 = 1.0 / (fVar13 * fVar8 - fVar9);
  fVar11 = fVar1 * fVar10 * fStack_20;
  M[0][0] = -(((fVar2 * fVar5 + fVar3) * fVar13 - fVar9) * fStack_c * fVar10);
  M[1][0] = fVar5 * fVar13 * fVar10 * fStack_20;
  M[2][0] = fVar13 * fVar11;
  fVar12 = fVar10 * fVar2 * fVar1;
  fVar11 = fVar6 * fVar11;
  M[3][0] = fVar11;
  fStack_c = fStack_c * fVar10;
  M[4][0] = fVar11;
  fVar11 = fVar6 * fVar12;
  M[0][1] = fVar2 * fVar5 * fVar13 * fStack_c;
  M[1][1] = -(((fStack_20 * fVar5 + fVar3) * fVar13 - fVar9) * fVar10);
  M[2][1] = fVar13 * fVar12;
  M[3][1] = fVar11;
  M[4][1] = fVar11;
  M[0][2] = fVar3 * fVar1 * fVar13 * fStack_c;
  M[1][2] = fVar1 * fVar13 * fVar10 * fVar3;
  M[2][2] = -((fVar13 * fVar7 - fVar9) * fVar10);
  fVar2 = fVar6 * fVar10 * fVar3;
  M[3][2] = fVar2;
  fStack_c = fVar4 * fVar1 * fVar6 * fStack_c;
  M[4][2] = fVar2;
  fVar2 = fVar1 * fVar6 * fVar10 * fVar4;
  fVar6 = fVar6 * fVar10 * fVar4;
  fVar1 = fVar10 * fVar13 * fVar8 * -0.5;
  M[0][3] = fStack_c;
  M[1][3] = fVar2;
  M[2][3] = fVar6;
  M[3][3] = fVar1;
  M[4][3] = fVar1;
  M[0][4] = fStack_c;
  M[1][4] = fVar2;
  M[2][4] = fVar6;
  M[3][4] = fVar1;
  M[4][4] = fVar1;
}

/* FUN_004a0ba0 with its x87 operands restored (disassembly 0x4a0ba0: x = (c < 0.9f ? τc :
 * τe + τc)·F·r); the translation multiplies two uninitialised "extraout_ST" values. */
static float ref_lsd(float tc, float te, float c, int gear)
{
    float10 t = c < 0.9f ? (float10)tc : (float10)te + tc;
    float10 x = (float10)getf(0x7755db + 4u * (uint32_t)gear) * getf(0x7755fb) * t;
    if (x < 0.0L)
        return (float)-(x * getf(0x775592));
    return (float)(x * getf(0x775596));
}

static int part_driveline(long cases)
{
    DiffStat st[] = {{"projection P[i][j]", 0, 0, 1e-5, 0, 0},
                     {"coulomb", 0, 0, 0, 0, 0},
                     {"lsd capacity N·m", 0, 0, 1e-3, 0, 0},
                     {"bootstrap 49f680 (fix/)", 0, 0, 1e-5, 0, 0},
                     {"bootstrap 4a0ba0 (fix/)", 0, 0, 1e-3, 0, 0}};
    /* fake bodies: +0x178 → Ixx cell, +0x194 → Iyy cell */
    uint8_t *bodies = gmem_alloc(4 * 0x200);
    float *cells = gmem_alloc(64 * 4);
    static const uint32_t body_ptr[4] = {0x78a878, 0x78aa00, 0x78a8c4, 0x78a9d0};
    for (int b = 0; b < 4; b++) {
        uint32_t ba = addr(bodies + b * 0x200);
        puti(body_ptr[b], (int32_t)ba);
        puti(ba + 0x178, (int32_t)addr(&cells[b]));
        puti(ba + 0x194, (int32_t)addr(&cells[b]));
    }
    float *pm = gmem_alloc(36 * 4);
    for (int i = 0; i < 5; i++)
        for (int j = 0; j < 5; j++)
            puti(0x55d1b8 + 0x18u * (uint32_t)i + 4u * (uint32_t)j, (int32_t)addr(&pm[i * 6 + j]));
    static const double clutch_vals[] = {0.0, 0.3, 0.8999, 0.9, 1.0};
    long n = 0;
    for (long c = 0; c < cases / 40 + 1; c++) {
        double I[DL_SHAFTS] = {fl(uni(0.01, 0.2)), fl(uni(0.01, 0.2)), fl(uni(0.01, 0.2)),
                               fl(uni(0.2, 2)), 0};
        if (c == 0) {
            I[0] = fl(0.05), I[1] = fl(0.03), I[2] = fl(0.04), I[3] = fl(0.68);
        }
        I[4] = I[3];
        for (int b = 0; b < 4; b++)
            cells[b] = (float)I[b];
        double ratios[8], fd = fl(uni(2.5, 5));
        for (int g = 0; g < 8; g++)
            ratios[g] = g == 0 ? fl(-uni(2, 3)) : g == 1 ? 0.0 : fl(uni(0.8, 3));
        for (int g = 0; g < 8; g++)
            putf(0x7755db + 4u * (uint32_t)g, ratios[g]);
        putf(0x7755fb, fd);
        for (int g = 0; g < 8; g++) {
            for (int k = 0; k < 5; k++) {
                float args[2] = {(float)clutch_vals[k], (float)g};
                puti(0x55d19c, -1);
                FUN_0049f680((int)addr(args));
                DrivelineProjection p;
                driveline_projection(&p, I, ratios[g], fd, (double)args[0] >= DL_CLUTCH_LOCK);
                float M[5][5], If[4] = {cells[0], cells[1], cells[2], cells[3]};
                ref_projection(args[0], (float)ratios[g], (float)fd, If, M);
                for (int i = 0; i < 5; i++)
                    for (int j = 0; j < 5; j++) {
                        diff_stat_add(&st[0], n * 100 + i * 10 + j, M[i][j], p.p[i][j]);
                        diff_stat_add(&st[3], n * 100 + i * 10 + j, M[i][j], pm[i * 6 + j]);
                    }
                n++;
            }
        }
    }
    for (long c = 0; c < cases; c++) {
        float out = 0;
        float cap = (float)(urand() < 0.05 ? -uni(0, 100) : uni(0, 1000));
        float req = (float)uni(-2000, 2000);
        uint32_t args[3] = {addr(&out), gh_f2u(cap), gh_f2u(req)};
        FUN_004a0710((undefined4 *)args);
        diff_stat_add(&st[1], c, out, driveline_coulomb(cap, req));
        /* LSD */
        double k1 = fl(uni(0, 0.4)), k2 = fl(uni(0, 0.4));
        putf(0x775592, k1);
        putf(0x775596, k2);
        int g = irand(8);
        float tc = (float)uni(-300, 300), te = (float)uni(-300, 300);
        float cl = (float)(urand() < 0.5 ? 1.0 : urand());
        uint32_t la[5] = {addr(&out), gh_f2u(tc), gh_f2u(te), gh_f2u(cl), gh_f2u((float)g)};
        FUN_004a0ba0((undefined4 *)la);
        double mine = driveline_lsd_capacity(tc, te, cl, getf(0x7755db + 4u * (uint32_t)g),
                                             getf(0x7755fb), k1, k2);
        diff_stat_add(&st[2], c, ref_lsd(tc, te, cl, g), mine);
        diff_stat_add(&st[4], c, ref_lsd(tc, te, cl, g), out);
    }
    printf("(e, f) driveline: %ld projection matrices (8 gears × 5 clutch values); oracle = the\n"
           "    decompilation with the lost x87 operands restored; the 'bootstrap' lines check the\n"
           "    hand-corrected versions in src/sim/fix/driveline_fix.c)\n", n);
    return diff_stat_report(st, 5);
}

/* ------------------------------------------------------------------ (g) controls */
#define CH_VALUE 0x76b2d8u
#define CH_ANALOG 0x76c798u
#define STATE_CELL(i) (0x78ac80u + 4u * (i))
#define TYRE(i) (0x79b8d0u + 0x111u * (i))

static void set_channel(int ch, double v) { putf(CH_VALUE + 8u * (uint32_t)ch, v); }
static void set_analog(int ch, bool analog) { puti(CH_ANALOG + 0x1du * (uint32_t)ch, analog ? 1 : 0); }

/* FUN_004a38f0 without the multibody calls (transcribed). */
static void orig_substep(void)
{
    float dt = getf(0x559530);
    putf(0x78ae58, getf(0x78ae58) + dt);
    putf(0x78ae00, getf(0x78ac2c) + getf(0x78ae00));
    putf(0x78ac70, getf(0x78adf0) + getf(0x78ac70));
    FUN_004a4500();
    float a378 = getf(0x55d378), a374 = getf(0x55d374);
    float ac70 = getf(0x78ac70), ae28 = getf(0x78ae28), ac1c, ac20;
    if (fabsf(ac70) <= a378 && fabsf(ae28) <= a374) {
        long double c6 = cosl((long double)ac70 * 3.1415927L / ((long double)a378 + a378));
        long double c5 = cosl((long double)ae28 * 3.1415927L / ((long double)a374 + a374));
        ac20 = (float)c5;
        ac1c = (float)(c6 * c6 * (long double)getf(0x55d37c));
        ac1c = ((getf(0x78ae00) * ac20 * ac20 * getf(0x55d2cc)) / a374) * ac1c;
    } else {
        ac1c = 0.0f;
    }
    ac20 = ac1c * getf(0x78ae24);
    if (a378 < fabsf(ac20))
        ac20 = ac20 < 0 ? -a378 : a378;
    float abc0 = 1.0f / (1.0f - ac1c * getf(0x55d370));
    float ac08 = getf(0x78adbc) + getf(0x78ad80);
    float ad70 = (ac20 - getf(0x78ae8c)) * getf(0x55d380);
    float f2 = (abc0 * ac70 - ac20) + ad70;
    putf(0x78ac04, getf(0x78abbc) + getf(0x78ac04));
    putf(0x78abf8, f2 - getf(0x78ab78));
    putf(0x78abfc, getf(0x78ab7c) + f2);
    putf(0x78ac00, getf(0x78ae00));
    putf(0x78ac08, ac08);
    putf(0x78ad80, ac08);
    putf(0x78ae8c, ac20);
    FUN_004a3bc0();
    putf(0x78ac0c, (float)geti(0x55d2ec));
    float rpm = (float)FUN_004a46e0();
    float red = getf(addr(FUN_0049b200()) + 0x10);
    if (red < rpm)
        putf(0x78ac00, (200.0f / ((rpm - -200.0f) - red)) * getf(0x78ac00));
}

static int part_controls(long cases)
{
    DiffStat st[] = {
        {"tick steer 0x78ac78", 0, 0, 1e-5, 0, 0}, {"tick throttle 0x78ac28", 0, 0, 1e-5, 0, 0},
        {"tick brake 0x78ae0c", 0, 0, 1e-5, 0, 0}, {"tick clutch 0x78ae10", 0, 0, 1e-6, 0, 0},
        {"steer target rad", 0, 0, 1e-6, 0, 0},
        {"in0 LF steer", 0, 0, 2e-6, 0, 0}, {"in1 RF steer", 0, 0, 2e-6, 0, 0},
        {"in2 throttle", 0, 0, 1e-5, 0, 0}, {"in3 brake", 0, 0, 1e-5, 0, 0},
        {"in4 clutch", 0, 0, 1e-5, 0, 0}, {"in5 gear", 0, 0, 0, 0, 0},
        {"shift phase/arm/timer", 0, 0, 0, 0, 0}, {"starter ticks", 0, 0, 0, 0, 0},
        {"lever", 0, 0, 0, 0, 0}, {"fb Mz (FFB) 0x78ae30", 0, 0, 1e-3, 0, 0},
    };
    diff_boot();
    /* game objects the control code reads */
    *(uint32_t *)0x5fd4f0 = addr(gmem_alloc(256)); /* session: single player */
    puti(0x5fcb5a, 0);                             /* player index (read as 32 bits) */
    putb(0x6cb4f8, 1);
    puti(0x6cb4fc + 0x70, 3);
    puti(0x6cb4fc + 0x6c, 5); /* Lotus */
    uint8_t *car = (uint8_t *)FUN_0046b990(0);
    puti(0x5fcc13 + 0xc, (int32_t)addr(car));
    uint8_t *eng = (uint8_t *)FUN_0049b200();
    FUN_0049b750(eng, 0, ENGINE_DFV, gh_f2u(0.7f));
    FUN_004889c0((void *)0x775408, gh_u2f(5u), 3); /* default Lotus setup */
    putb(0x78ad74, 1);                             /* physics active */
    puti(0x78adf8, 8);                             /* sub-steps per tick */
    for (int ch = 0; ch < 0x30; ch++)
        set_analog(ch, true), set_channel(ch, 0);

    /* rear tyre free radius through the car spec, as FUN_004a38a0 */
    uint32_t spec = (uint32_t)geti(0x546b58 + 4 * 5);
    double rr[2];
    for (int k = 0; k < 2; k++)
        rr[k] = getf((uint32_t)geti(0x54cd08 + 4u * (uint32_t)geti(spec + 0x50 + 4u * (uint32_t)k)));
    const float dt = getf(0x559530);
    long ticks_total = 0, shifts = 0;
    for (long c = 0; c < cases / 200 + 1; c++) {
        ControlsConfig cfg = {0};
        cfg.auto_shift = urand() < 0.3;
        cfg.h_pattern = urand() < 0.4;
        cfg.traction_aid = urand() < 0.4;
        cfg.brake_aid = urand() < 0.4;
        cfg.low_speed_steer = urand() < 0.7;
        cfg.steer_nonlinearity = urand() < 0.3 ? 0.0 : fl(urand());
        cfg.steer_ratio = fl(7 + irand(14));
        cfg.toe[0] = fl(uni(-0.01, 0.01));
        cfg.toe[1] = fl(uni(-0.01, 0.01));
        cfg.forward_gears = geti(addr(eng) + 0x94);
        cfg.redline = getf(addr(eng) + 0x10);
        for (int i = 0; i < 8; i++) {
            cfg.engine_ratios[i] = getf(addr(eng) + 0x98 + 4u * (uint32_t)i);
            cfg.setup_ratios[i] = getf(0x7755db + 4u * (uint32_t)i);
        }
        cfg.final_drive = getf(0x7755fb);
        cfg.rear_radius[0] = rr[0];
        cfg.rear_radius[1] = rr[1];
        puti(0x55d2e4, cfg.auto_shift ? 0 : 1);
        puti(0x78ae68, cfg.h_pattern);
        putb(0x78ae64, cfg.traction_aid);
        putb(0x78ae60, cfg.brake_aid);
        putb(0x55d318, cfg.low_speed_steer);
        putf(0x55d2d8, cfg.steer_nonlinearity);
        putf(0x775633, cfg.steer_ratio);
        putf(0x78ab78, cfg.toe[0]);
        putf(0x78ab7c, cfg.toe[1]);
        /* reset both */
        FUN_004a1650();
        putf(0x55d328, 1.0);
        putf(0x55d2cc, 1500.0);
        putf(0x78ad84, 0.0);
        putf(0x78adec, 0.0);
        putf(0x78ae8c, 0.0);
        putf(0x78ac78, 0), putf(0x78ac28, 0), putf(0x78ae0c, 0), putf(0x78ae10, 0);
        puti(0x78ae78, 0);
        for (uint32_t a = 0x78ae38; a < 0x78ae58; a += 4)
            putf(a, 0);
        puti(0x55d2d0, 0), puti(0x55d2d4, 0);
        Controls ctl;
        controls_init(&ctl);
        bool steer_dig = urand() < 0.3, thr_dig = urand() < 0.3, brk_dig = urand() < 0.3;
        double speed = fl(uni(0, 60)), w_e = fl(uni(100, 1000)), w_lf = fl(uni(0, 150));
        double thr = 0, brk = 0, clu = 0, steer = 0;
        int phase = 3, game = 3;
        for (int t = 0; t < 200; t++, ticks_total++) {
            /* scripted inputs */
            thr = fl(fmin(fmax(thr + uni(-0.3, 0.3), 0), 1));
            brk = fl(urand() < 0.7 ? 0 : fmin(fmax(brk + uni(-0.3, 0.4), 0), 1));
            clu = fl(urand() < 0.8 ? 0 : urand());
            steer = fl(fmin(fmax(steer + uni(-0.2, 0.2), -1), 1));
            if (steer_dig)
                steer = (double)(irand(3) - 1);
            ControlsInput in = {.clutch = clu, .throttle = thr, .brake = brk, .steer = steer,
                                .throttle_digital = thr_dig, .brake_digital = brk_dig,
                                .steer_digital = steer_dig, .h_gear = -1};
            if (thr_dig)
                in.throttle = thr = (double)(urand() < 0.6);
            if (brk_dig)
                in.brake = brk = (double)(urand() < 0.2);
            in.shift_up = urand() < 0.06;
            in.shift_down = urand() < 0.04;
            if (urand() < 0.08)
                in.h_gear = irand(8);
            in.starter = urand() < 0.01;
            if (urand() < 0.02)
                game = urand() < 0.5 ? 2 : 3;
            if (urand() < 0.02)
                phase = urand() < 0.3 ? 1 : 3;
            speed = fl(fmin(fmax(speed + uni(-2, 2), 0), 80));
            if (urand() < 0.02)
                speed = fl(urand() < 0.5 ? 0.05 : 5);
            w_e = fl(fmin(fmax(w_e + uni(-80, 80), 0), 1300));
            w_lf = fl(fmin(fmax(w_lf + uni(-10, 10), -5), 250));
            double pf = urand() < 0.03 ? 0.0 : 1.0;
            ControlsTickCar tc = {.speed = 0, .engine_omega = w_e, .lf_omega = w_lf, .power_fraction = pf};
            for (int k = 0; k < 2; k++)
                tc.rear_slip[k] = fl(uni(-1, 4));
            for (int k = 0; k < 4; k++)
                tc.brake_slip[k] = fl(uni(-1, 4));
            /* original side */
            set_channel(4, clu);
            set_channel(5, in.throttle);
            set_channel(6, in.brake);
            set_channel(7, steer < 0 ? -steer : 0);
            set_channel(8, steer > 0 ? steer : 0);
            set_analog(5, !thr_dig);
            set_analog(6, !brk_dig);
            set_analog(7, !steer_dig);
            set_analog(8, !steer_dig);
            set_channel(0xc, in.shift_up);
            set_channel(0xb, in.shift_down);
            for (int g = 0; g < 8; g++)
                set_channel(0xd + g, in.h_gear == g);
            set_channel(0x18, in.starter);
            puti(0x5fca4c, game);
            puti(0x5fca54, phase);
            putf(STATE_CELL(1), speed); /* speed = |(vx, vy, vz)| */
            putf(STATE_CELL(3), 0);
            putf(STATE_CELL(5), 0);
            puti(0x55d3a8, 0x7fffffff); /* invalidate the speed cache */
            putf(STATE_CELL(34), w_e);
            putf(STATE_CELL(18), w_lf);
            putf(addr(eng) + 0x80, pf);
            putf(TYRE(2) + 0x84, tc.rear_slip[0]);
            putf(TYRE(3) + 0x84, tc.rear_slip[1]);
            for (int k = 0; k < 4; k++)
                putf(TYRE(k) + 0x8c, tc.brake_slip[k]);
            psys_tick();
            FUN_004a2770();
            /* mine */
            tc.speed = getf(0x78ae90); /* the original's |v| (float sqrt) */
            ControlsGates gates = {.driving = game == 3, .game_running = game == 3,
                                   .brakes_held = phase == 1};
            controls_tick(&ctl, &cfg, &gates, &in, &tc, 8, 1.0 / 36.0);
            long id = c * 1000 + t;
            diff_stat_add(&st[0], id, getf(0x78ac78), ctl.steer);
            diff_stat_add(&st[1], id, getf(0x78ac28), ctl.throttle);
            diff_stat_add(&st[2], id, getf(0x78ae0c), ctl.brake);
            diff_stat_add(&st[3], id, getf(0x78ae10), ctl.clutch);
            diff_stat_add(&st[4], id, getf(0x78ac3c), ctl.steer_target);
            diff_stat_add(&st[12], id, geti(0x78ad78), ctl.starter_ticks);
            for (int k = 0; k < 8; k++) {
                /* front-tyre samples for the compliance (same for both) */
                ControlsSteerFeedback fb;
                memset(&fb, 0, sizeof fb);
                int ns = irand(3);
                for (int s = 0; s < ns; s++)
                    for (int wh = 0; wh < 2; wh++) {
                        float a = (float)uni(-0.05, 0.05), fz = (float)uni(0, 1200);
                        float fy = (float)uni(-900, 900), mz = (float)uni(-50, 50);
                        FUN_004a4640(wh, a, fz, fy, mz);
                        controls_feedback_add(&fb, wh, a, fz, fy, mz);
                    }
                double ws = fl(fmin(fmax(w_e + uni(-20, 20), 0), 1300));
                putf(STATE_CELL(34), ws);
                ControlsStepCar sc = {.engine_omega = ws, .lf_omega = w_lf};
                int g0 = geti(0x55d2ec);
                orig_substep();
                double out[CTL_INPUTS];
                controls_substep(&ctl, &cfg, &sc, &fb, dt, out);
                shifts += geti(0x55d2ec) != g0;
                long sid = id * 10 + k;
                for (int i = 0; i < 6; i++)
                    diff_stat_add(&st[5 + i], sid, getf(0x78abf8 + 4u * (uint32_t)i), out[i]);
                diff_stat_add(&st[11], sid, 0,
                              (geti(0x78ac7c) != ctl.shift_phase) + (geti(0x78adfc) != ctl.arm) +
                                  (geti(0x78adf4) != ctl.arm_timer));
                diff_stat_add(&st[13], sid, geti(0x55d2e8), ctl.lever);
                diff_stat_add(&st[14], sid, getf(0x78ae30), ctl.fb_mz);
                if (geti(0x55d2ec) != ctl.gear || geti(0x78ac7c) != ctl.shift_phase) {
                    /* resync the discrete state after a reported mismatch */
                    ctl.gear = geti(0x55d2ec);
                    ctl.shift_phase = geti(0x78ac7c);
                    ctl.arm = geti(0x78adfc);
                    ctl.arm_timer = geti(0x78adf4);
                }
            }
        }
    }
    printf("(g) controls: %ld ticks, %ld gear changes\n", ticks_total, shifts);
    return diff_stat_report(st, 15);
}

int diff_engine(int argc, char **argv)
{
    long cases = argc > 1 ? atol(argv[1]) : 20000;
    if (argc > 2)
        xs ^= (uint64_t)atoll(argv[2]) * 0x2545f4914f6cdd1dull;
    int bad = 0;
    bad += part_rng(cases);
    bad += part_tables(cases);
    bad += part_housekeeping(cases);
    bad += part_driveline(cases);
    bad += part_controls(cases);
    printf("diff engine: %s (%d stats above tolerance)\n", bad ? "FAIL" : "ok", bad);
    return bad ? 1 : 0;
}
