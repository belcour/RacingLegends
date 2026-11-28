/* gplsim diff damage: race/world's slipstream and race/damage's impact mappings against the
 * original.
 *
 *   gplsim --root .. diff damage [cases] [seed]     (default 200000 cases per part)
 *
 * Parts:
 *  (a) slipstream: the corrected FUN_004aadb0 (src/sim/fix/extraout_fix.c, calling the
 *      translated FUN_004aaf60 / FUN_004ab090) on rings of 2–8 fake car objects (links +4/+8,
 *      pose +0x30c with s/lat at +0x3c/+0x40, Vair +0x4f8; track length 0x6afb04), sorted or in
 *      random order, positions wrapping across the line; against world_slipstream. Outputs: the
 *      four scratch accumulators 0x79b898/8a4/8b0/8a0 and the new Vair.
 *  (b) corner damage: the translated FUN_004507e0 on fake car objects (0x6bf080 + i·0x608, pose
 *      rotation at +0x30c → +0x54, spec durability at +0x2f4 → +0x8c, player 0x5fcb5a, option
 *      0x5f8e88) with random levels, impacts, normals and RNG seeds; against
 *      damage_corner_impact. Outputs: return value, wheel/suspension levels, flag 17, RNG state.
 *  (c) body damage FUN_0044f630 (not in the translated selection): a float transcription of the
 *      disassembly (0x44f630–0x44fa5f, constants read from the image) using the translated
 *      getters FUN_0044ef00/ee90/f020/f080/ed30 and the corrected setter FUN_0044ed60, against
 *      damage_body_impact. Outputs: whole record, fire delay, RNG state.
 *  (d) suspension hook choice FUN_00450150 (not translated): transcription of the player branch
 *      against damage_suspension_hook (part, amount, toe sign draw, RNG state).
 * Tolerances: the original computes in float/x87; decisions near a threshold may flip, so (b)–(d)
 * report mismatch counts, which must stay below 1e-4 of the cases. */
#include "diff/diff.h"
#include "ghidra.h"
#include "gmem.h"
#include "psys.h"
#include "sim_gen.c.protos.h"

#include "race/damage.h"
#include "race/rng.h"
#include "race/world.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static float getf(uint32_t a) { float f; memcpy(&f, (void *)(uintptr_t)a, 4); return f; }
static void putf(uint32_t a, double v) { float f = (float)v; memcpy((void *)(uintptr_t)a, &f, 4); }
static int32_t geti(uint32_t a) { int32_t i; memcpy(&i, (void *)(uintptr_t)a, 4); return i; }
static void puti(uint32_t a, int32_t v) { memcpy((void *)(uintptr_t)a, &v, 4); }
static uint32_t addr(const void *p) { return (uint32_t)(uintptr_t)p; }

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
#define TRACK_LEN 0x6afb04u
#define OPT_DAMAGE 0x5f8e88u
#define PLAYER_IDX 0x5fcb5au
#define EVENT_COUNT 0x5fc834u
#define CAR_BASE 0x6bf080u
#define CAR_STRIDE 0x608u

/* ------------------------------------------------------------------ (a) slipstream */

#define MAXC 8
static uint8_t fake_car[MAXC][0x500] __attribute__((aligned(16)));
static uint8_t fake_pos[MAXC][0x60] __attribute__((aligned(16)));

static int part_slip(long cases)
{
    DiffStat st[] = {{"slip dv ahead (0x79b898)", 0, 0, 2e-4, 0, 0},
                     {"slip sum ahead (0x79b8a4)", 0, 0, 2e-6, 0, 0},
                     {"slip dv behind (0x79b8b0)", 0, 0, 2e-5, 0, 0},
                     {"slip sum behind (0x79b8a0)", 0, 0, 2e-7, 0, 0},
                     {"slip Vair (car +0x4f8)", 0, 0, 2e-4, 0, 0}};
    long active = 0;
    float saved_len = getf(TRACK_LEN);
    for (long c = 0; c < cases; c++) {
        int n = 2 + irand(MAXC - 1);
        float len = (float)uni(1500.0, 7000.0);
        putf(TRACK_LEN, len);
        SlipCar sc[MAXC];
        float base = (float)uni(0.0, len);
        for (int i = 0; i < n; i++) {
            float s = (float)fmod(base + uni(-70.0, 70.0) + len, len);
            if (urand() < 0.3)
                s = (float)fmod(base + uni(-8.0, 25.0) + len, len);
            sc[i].dlong = s;
            sc[i].dlat = (float)uni(-2.5, 2.5);
            sc[i].vair = (float)uni(0.0, 90.0);
        }
        /* ring: sorted by s (as the original keeps it) or, sometimes, random order */
        int ring[MAXC];
        for (int i = 0; i < n; i++)
            ring[i] = i;
        if (urand() < 0.8) {
            for (int i = 1; i < n; i++)
                for (int k = i; k > 0 && sc[ring[k - 1]].dlong > sc[ring[k]].dlong; k--) {
                    int t = ring[k];
                    ring[k] = ring[k - 1];
                    ring[k - 1] = t;
                }
        } else {
            for (int i = n - 1; i > 0; i--) {
                int k = irand(i + 1), t = ring[i];
                ring[i] = ring[k];
                ring[k] = t;
            }
        }
        memset(fake_car, 0, sizeof fake_car);
        memset(fake_pos, 0, sizeof fake_pos);
        for (int k = 0; k < n; k++) {
            int i = ring[k], nx = ring[(k + 1) % n], pv = ring[(k + n - 1) % n];
            uint32_t a = addr(fake_car[i]);
            puti(a + 4, (int32_t)(addr(fake_car[nx]) + 4));
            puti(a + 8, (int32_t)(addr(fake_car[pv]) + 4));
            puti(a + 0x30c, (int32_t)addr(fake_pos[i]));
            putf(addr(fake_pos[i]) + 0x3c, sc[i].dlong);
            putf(addr(fake_pos[i]) + 0x40, sc[i].dlat);
            putf(a + 0x4f8, sc[i].vair);
        }
        int self = irand(n);
        FUN_004aadb0((int)addr(fake_car[ring[self]]));
        SlipOut o;
        double dv = world_slipstream(sc, ring, n, self, len, &o);
        double vair = fmax(sc[ring[self]].vair - dv, 0.0);
        if (dv > 0.0)
            active++;
        diff_stat_add(&st[0], c, getf(0x79b898), o.dv_ahead);
        diff_stat_add(&st[1], c, getf(0x79b8a4), o.s_ahead);
        diff_stat_add(&st[2], c, getf(0x79b8b0), o.dv_behind);
        diff_stat_add(&st[3], c, getf(0x79b8a0), o.s_behind);
        diff_stat_add(&st[4], c, getf(addr(fake_car[ring[self]]) + 0x4f8), vair);
    }
    putf(TRACK_LEN, saved_len);
    printf("(a) slipstream: %ld cases, %ld with a tow\n", cases, active);
    return diff_stat_report(st, 5);
}

/* ------------------------------------------------------------------ (b) corner mapping */

static float fake_pose[0x60] __attribute__((aligned(16)));
static float fake_spec[0x40] __attribute__((aligned(16)));
static uint32_t orig_rec[4], impact_rec[16];

static void random_rotation(double m[9])
{
    double yaw = uni(-3.2, 3.2), pitch = uni(-0.4, 0.4), roll = uni(-0.4, 0.4);
    double cy = cos(yaw), sy = sin(yaw), cp = cos(pitch), sp = sin(pitch), cr = cos(roll),
           sr = sin(roll);
    /* row-major R = Rz(yaw)·Ry(pitch)·Rx(roll) (body → world) */
    m[0] = cy * cp; m[1] = cy * sp * sr - sy * cr; m[2] = cy * sp * cr + sy * sr;
    m[3] = sy * cp; m[4] = sy * sp * sr + cy * cr; m[5] = sy * sp * cr - cy * sr;
    m[6] = -sp;     m[7] = cp * sr;                m[8] = cp * cr;
}

static int part_corner(long cases)
{
    long bad_ret = 0, bad_lvl = 0, bad_flag = 0, bad_rng = 0, changed = 0, n_ok = 0;
    static const float levels[3] = {0.15f, 0.6f, 1.0f};
    for (long c = 0; c < cases; c++) {
        int idx = irand(20), corner = irand(4);
        uint32_t car = CAR_BASE + (uint32_t)idx * CAR_STRIDE;
        double m[9];
        random_rotation(m);
        for (int k = 0; k < 9; k++)
            fake_pose[0x15 + k] = (float)m[k];
        puti(car + 0x30c, (int32_t)addr(fake_pose));
        fake_spec[0x8c / 4] = (float)uni(0.3, 3.0);
        puti(car + 0x2f4, (int32_t)addr(fake_spec));
        bool player = urand() < 0.5;
        puti(PLAYER_IDX, player ? idx : (idx + 1) % 20);
        float level = levels[irand(3)];
        putf(OPT_DAMAGE, level);
        puti(EVENT_COUNT, 0);
        DamageRecord r;
        for (int k = 0; k < 4; k++)
            r.w[k] = (uint32_t)(urand() * 4294967296.0);
        if (urand() < 0.5) /* mostly healthy corners */
            r.w[2] &= 0x00ff00ffu;
        memcpy(orig_rec, r.w, sizeof orig_rec);
        double nx = uni(-1, 1), ny = uni(-1, 1), nz = uni(-1, 1);
        double nl = sqrt(nx * nx + ny * ny + nz * nz);
        float n[3] = {(float)(nx / nl), (float)(ny / nl), (float)(nz / nl)};
        float mag = (float)(urand() < 0.2 ? uni(0, 30000) : uni(20000, 160000));
        memset(impact_rec, 0, sizeof impact_rec);
        memcpy(&impact_rec[1], &mag, 4);
        memcpy(&impact_rec[10], n, 12);
        int32_t seed = (int32_t)(urand() * 4294967296.0) | 1;
        rndSeed(seed);
        int ro = FUN_004507e0(idx, (int)addr(orig_rec), (int)addr(impact_rec), (uint)corner) & 0xff;
        uint32_t rng_o = (uint32_t)geti(RNG_STATE);

        PapyRng rng;
        rng_seed(&rng, seed);
        DamageCar dc = {level, player, fake_spec[0x8c / 4]};
        DamageImpact di;
        di.magnitude = mag;
        /* car frame: Rᵀ·n (FUN_004e4830) with the stored float matrix */
        for (int k = 0; k < 9; k++)
            m[k] = fake_pose[0x15 + k];
        di.normal_car = rv3(m[0] * n[0] + m[3] * n[1] + m[6] * n[2],
                            m[1] * n[0] + m[4] * n[1] + m[7] * n[2],
                            m[2] * n[0] + m[5] * n[1] + m[8] * n[2]);
        int rc = damage_corner_impact(&r, &rng, &dc, &di, corner, NULL, NULL);
        changed += ro != 0;
        bool e_ret = (ro != 0) != (rc != 0);
        bool e_lvl = damage_wheel_level((DamageRecord *)orig_rec, corner) !=
                         damage_wheel_level(&r, corner) ||
                     damage_susp_level((DamageRecord *)orig_rec, corner) !=
                         damage_susp_level(&r, corner);
        bool e_flag = ((orig_rec[3] ^ r.w[3]) >> 17) & 1;
        bool e_rng = rng_o != rng.state;
        bad_ret += e_ret;
        bad_lvl += e_lvl;
        bad_flag += e_flag;
        bad_rng += e_rng;
        if (!e_ret && !e_lvl && !e_flag && !e_rng)
            n_ok++;
        else if (bad_ret + bad_lvl + bad_flag + bad_rng < 6)
            printf("  corner mismatch case %ld: corner %d mag %.1f lvl %.2f player %d: ret %d/%d "
                   "w2 %08x/%08x rng %08x/%08x\n", c, corner, mag, level, player, ro, rc,
                   orig_rec[2], r.w[2], rng_o, rng.state);
    }
    long bad = cases - n_ok;
    printf("(b) corner FUN_004507e0: %ld cases, %ld changed a level; mismatches: return %ld, "
           "levels %ld, flag %ld, rng %ld (any %ld, rate %.2e)\n", cases, changed, bad_ret,
           bad_lvl, bad_flag, bad_rng, bad, (double)bad / cases);
    return (double)bad / cases > 1e-4;
}

/* ------------------------------------------------------------------ (c) body mapping */

/* FUN_0044f630 transcribed from the disassembly (float where the original stores DWORDs). */
static float k(uint32_t a) { return getf(a); }

static int orig_body(uint32_t *rec, float magnitude, int panel, int rate, int *fire)
{
    int changed = 0;
    float c = magnitude * getf(OPT_DAMAGE);
    *fire = 0;
    if (c < 100000.0f)
        return 0;
    if (c > 250000.0f) {
        if (panel < 0)
            return 0;
        int old = (int)((rec[1] & 0x3ffffff) >> (2 * panel)) & 3; /* FUN_0044ee70 */
        float v = (c - 250000.0f) * 1e-06f;
        double s = (double)v * 0.5 + rndUniform() * (double)v * 0.75 + (double)old;
        if (s > 1.0)
            s = 1.0;
        int lv = s > 0.75 ? 3 : s > 0.5 ? 2 : s > 0.25 ? 1 : 0;
        uint32_t msk = (3u << (2 * panel)) & 0x3ffffff; /* FUN_0044ee30 */
        rec[1] = (rec[1] & ~msk) | (((uint32_t)lv << (2 * panel)) & msk);
        changed = 1;
    }
    float f = 0.0f;
    if (c > k(0x539398)) {
        f = (float)FUN_0044ef00((int)addr(rec));
        float p = (c - k(0x539398)) * k(0x53939c);
        if (!((long double)p < (long double)rndUniform())) {
            float nv = (p - k(0x5393a0)) + f;
            f = nv > 1.0f ? 1.0f : nv;
            rec[1] = (rec[1] & 0x3fffffffu) | ((uint32_t)(int)((long double)f * 3.0L) << 30);
            changed = 1;
        }
        if (c > k(0x5393a4) && FUN_0044ee90((int)addr(rec)) == 0.0L) {
            float q = (c - k(0x5393a4)) * k(0x5393a8);
            if (!(f > 0.0f))
                q = q * 0.5f;
            if (q > 0.75f)
                q = 0.75f;
            if ((long double)q > (long double)rndUniform()) {
                float u = (float)rndUniform();
                *fire = (int)((long double)u * u * (1.0f - q) * 12.0f * rate);
                rec[3] |= 1u << 16;                       /* FUN_0044eed0 */
                rec[1] = (rec[1] & 0x3fffffffu) | (3u << 30); /* FUN_0044ef30(1.0) */
                changed = 1;
            }
        }
    }
    if (rndUniform() < 0.5) {
        if (c > k(0x5393b8)) {
            float old = (float)FUN_0044f020((int)addr(rec));
            float p = (c - k(0x5393b8)) * k(0x53939c);
            if (!((long double)p < (long double)rndUniform())) {
                float nv = (p - k(0x5393a0)) + old;
                nv = nv > 1.0f ? 1.0f : nv;
                rec[1] = (((uint32_t)(int)((long double)nv * 3.0L) & 3) << 26) |
                         (rec[1] & 0xf3ffffffu);
                changed = 1;
            }
        }
    } else if (c > k(0x5393bc)) {
        float old = (float)FUN_0044f080((int)addr(rec));
        float p = (c - k(0x5393bc)) * k(0x5393c0);
        if (!((long double)p < (long double)rndUniform())) {
            float nv = (p - k(0x5393a0)) + old;
            nv = nv > 1.0f ? 1.0f : nv;
            rec[1] = (((uint32_t)(int)((long double)nv * 3.0L) & 3) << 28) |
                     (rec[1] & 0xcfffffffu);
            changed = 1;
        }
    }
    if (c > k(0x5393c4)) {
        float old = (float)FUN_0044ed30((int)addr(rec));
        float e = (c - k(0x5393c4)) * k(0x5393a8);
        long double d = (long double)rndUniform() * e * 0.75f + (long double)e * 0.5f + old;
        float dv = (float)d;
        if (d > 1.0L)
            dv = 1.0f;
        FUN_0044ed60(rec, dv);
        changed = 1;
    }
    if (changed)
        rec[3] |= 1u << 17;
    return changed;
}

static int part_body(long cases)
{
    long bad_rec = 0, bad_fire = 0, bad_rng = 0, bad_ret = 0, changed = 0, any = 0;
    static const float levels[3] = {0.15f, 0.6f, 1.0f};
    static uint32_t rec[4];
    for (long c = 0; c < cases; c++) {
        float level = levels[irand(3)];
        putf(OPT_DAMAGE, level);
        puti(0x5fc838, 0); /* engine-blown list FUN_0044fa60 */
        for (int i = 0; i < 4; i++)
            rec[i] = (uint32_t)(urand() * 4294967296.0);
        if (urand() < 0.6) {
            rec[1] = 0;
            rec[3] &= ~0x1003fu;
        }
        DamageRecord r;
        memcpy(r.w, rec, sizeof rec);
        float mag = (float)uni(50000.0, 1500000.0);
        int panel = urand() < 0.05 ? -1 : irand(DAMAGE_PANELS);
        int32_t seed = (int32_t)(urand() * 4294967296.0) | 1;
        rndSeed(seed);
        int fire_o;
        int ro = orig_body(rec, mag, panel, 36, &fire_o);
        uint32_t rng_o = (uint32_t)geti(RNG_STATE);
        PapyRng rng;
        rng_seed(&rng, seed);
        DamageBodyOut o;
        damage_body_impact(&r, &rng, level, mag, panel, 36, &o);
        changed += ro;
        long b0 = bad_rec + bad_fire + bad_rng + bad_ret;
        bad_rec += memcmp(rec, r.w, sizeof rec) != 0;
        bad_fire += fire_o != o.fire_delay_ticks;
        bad_rng += rng_o != rng.state;
        bad_ret += (ro != 0) != o.changed;
        if (bad_rec + bad_fire + bad_rng + bad_ret > b0) {
            any++;
            if (any < 6)
                printf("  body mismatch case %ld: mag %.0f lvl %.2f panel %d: rec %08x %08x / "
                       "%08x %08x fire %d/%d\n", c, mag, level, panel, rec[1], rec[3], r.w[1],
                       r.w[3], fire_o, o.fire_delay_ticks);
        }
    }
    printf("(c) body FUN_0044f630 (transcription): %ld cases, %ld changed; mismatches: record %ld, "
           "fire delay %ld, rng %ld, return %ld (any %ld, rate %.2e)\n", cases, changed, bad_rec,
           bad_fire, bad_rng, bad_ret, any, (double)any / cases);
    return (double)any / cases > 1e-4;
}

/* ------------------------------------------------------------------ (d) suspension hooks */

static int part_hook(long cases)
{
    long bad = 0;
    DiffStat st[] = {{"hook amount", 0, 0, 1e-6, 0, 0}};
    for (long c = 0; c < cases; c++) {
        int corner = irand(4), level = 1 + irand(3);
        int32_t seed = (int32_t)(urand() * 4294967296.0) | 1;
        /* FUN_00450150 player branch */
        rndSeed(seed);
        float d = (float)level * 0.33333334f;
        float s = (float)(d * 0.45f + (float)rndUniform() * d * 0.75f);
        float kk = s <= 0.5f ? 2.99f : 3.99f;
        int r = (int)((long double)rndUniform() * kk);
        int part;
        float amount = s;
        if (r == 0 && corner < 2) {
            part = DAMAGE_SUSP_TOE;
            rndUniform(); /* FUN_0049e6c0's sign draw */
        } else if (r == 0 || r == 1) {
            part = DAMAGE_SUSP_CAMBER;
        } else if (r == 3) {
            part = DAMAGE_SUSP_SPRING;
            amount = 1.0f;
        } else {
            part = DAMAGE_SUSP_DAMPER;
        }
        uint32_t rng_o = (uint32_t)geti(RNG_STATE);
        PapyRng rng;
        rng_seed(&rng, seed);
        DamageSuspHook h;
        damage_suspension_hook(&rng, corner, level, &h);
        bad += (int)h.part != part || rng.state != rng_o;
        diff_stat_add(&st[0], c, amount, h.amount);
    }
    printf("(d) suspension hook FUN_00450150 (transcription): %ld cases, part/rng mismatches %ld\n",
           cases, bad);
    return diff_stat_report(st, 1) + ((double)bad / cases > 1e-4);
}

int diff_damage(int argc, char **argv)
{
    long cases = argc > 1 ? atol(argv[1]) : 200000;
    if (argc > 2)
        xs ^= (uint64_t)atoll(argv[2]) * 0x9e3779b97f4a7c15ull;
    diff_boot();
    int fails = 0;
    fails += part_slip(cases);
    fails += part_corner(cases);
    fails += part_body(cases);
    fails += part_hook(cases);
    printf("diff damage: %s\n", fails ? "FAILED" : "ok");
    return fails ? 1 : 0;
}
