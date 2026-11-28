/* race/damage: damage record fields and impact → damage mappings (see damage.h). */
#include "race/damage.h"

#include <math.h>

#define THIRD ((double)0.33333334f)   /* the original's /3 (float constant) */
#define SIXTYTHIRD ((double)0.015873017f)

/* __ftol: truncation toward zero. */
static int ftol(double x) { return (int)x; }

static double clamp_hi(double x, double hi) { return x > hi ? hi : x; }

/* ---- record fields ------------------------------------------------------------------------- */

int damage_wheel_level(const DamageRecord *r, int c) { return (int)(r->w[2] >> (8 + 2 * c)) & 3; }

int damage_susp_level(const DamageRecord *r, int c) { return (int)(r->w[2] >> (24 + 2 * c)) & 3; }

void damage_set_wheel_level(DamageRecord *r, int c, int level)
{
    int s = 8 + 2 * c;
    r->w[2] = (r->w[2] & ~(3u << s)) | (((uint32_t)level & 3u) << s);
}

void damage_set_susp_level(DamageRecord *r, int c, int level)
{
    int s = 24 + 2 * c;
    r->w[2] = (r->w[2] & ~(3u << s)) | (((uint32_t)level & 3u) << s);
}

int damage_panel_level(const DamageRecord *r, int p)
{
    return (int)((r->w[1] & 0x3ffffffu) >> (2 * p)) & 3;
}

/* FUN_0044ee30 */
static void set_panel_level(DamageRecord *r, int p, int level)
{
    uint32_t m = (3u << (2 * p)) & 0x3ffffffu;
    r->w[1] = (r->w[1] & ~m) | (((uint32_t)level << (2 * p)) & m);
}

double damage_engine(const DamageRecord *r) { return (double)(r->w[3] & 0x3f) * SIXTYTHIRD; }

bool damage_set_engine(DamageRecord *r, double d)
{
    double old = damage_engine(r);
    r->w[3] = (r->w[3] & ~0x3fu) | ((uint32_t)ftol(d * 63.0) & 0x3fu);
    return d > (double)0.99f && d - old > (double)0.4f;
}

static double leak(const DamageRecord *r, int shift) { return (double)((r->w[1] >> shift) & 3) * THIRD; }

/* FUN_0044f050 / FUN_0044f0b0 / FUN_0044ef30: level := ftol(v·3) */
static void set_leak(DamageRecord *r, int shift, double v)
{
    r->w[1] = (r->w[1] & ~(3u << shift)) | (((uint32_t)ftol(v * 3.0) & 3u) << shift);
}

double damage_fuel_leak(const DamageRecord *r) { return leak(r, 30); }

bool damage_hazard(const DamageRecord *r) { return (r->w[3] >> 16) & 1; }

bool damage_out_of_fuel(const DamageRecord *r) { return (r->w[3] >> 20) & 1; }

void damage_set_out_of_fuel(DamageRecord *r, bool on)
{
    r->w[3] = (r->w[3] & ~(1u << 20)) | ((uint32_t)on << 20);
}

static void set_flag(DamageRecord *r, int bit) { r->w[3] |= 1u << bit; }

void damage_engine_inputs(const DamageRecord *r, EngineDamage *out)
{
    out->engine = damage_engine(r);
    out->engine2 = (double)((r->w[3] >> 8) & 3) * THIRD;
    out->oil_leak = leak(r, 26);
    out->water_leak = leak(r, 28);
    out->fuel_leak = leak(r, 30);
    out->hazard_flag = damage_hazard(r);
    out->out_of_fuel = damage_out_of_fuel(r);
}

/* ---- regions ------------------------------------------------------------------------------- */

/* 0x558440: {corner, panel} per hit region */
static const int region_table[DAMAGE_REGIONS][2] = {
    {0, 2}, {1, 3}, {2, 4}, {3, 5}, {-1, 6}, {-1, 1}, {-1, 0}, {0, 9}, {1, 8}, {-1, 12}};

int damage_region_corner(int region)
{
    return region >= 0 && region < DAMAGE_REGIONS ? region_table[region][0] : -1;
}

int damage_region_panel(int region)
{
    return region >= 0 && region < DAMAGE_REGIONS ? region_table[region][1] : -1;
}

int damage_region_fallback(RV3 p, double front_x, double rear_x)
{
    if (p.x > front_x)
        return p.y >= 0.0 ? 0 : 1;
    if (p.x < rear_x)
        return p.y >= 0.0 ? 2 : 3;
    return 4;
}

/* ---- FUN_004507e0 -------------------------------------------------------------------------- */

static const double corner_thr[4] = {25000.0, 25000.0, 35000.0, 35000.0};
static const double corner_scale[4] = {60000.0, 60000.0, 75000.0, 75000.0};

/* ftol((0.5x + 0.75·u·x)·3 + 0.5) with x = clamp((c − thr)/scale, 0.2, 1) */
static int roll_level(PapyRng *rng, double c, int corner)
{
    double x = (1.0 / corner_scale[corner]) * (c - corner_thr[corner]);
    if (x > 1.0)
        x = 1.0;
    if (x < 0.2)
        x = 0.2;
    double u = rng_uniform(rng);
    return ftol((x * 0.5 + u * x * 0.75) * 3.0 + 0.5);
}

bool damage_corner_impact(DamageRecord *r, PapyRng *rng, const DamageCar *car,
                          const DamageImpact *imp, int corner, int *old_wheel, int *old_susp)
{
    int a = damage_wheel_level(r, corner), b = damage_susp_level(r, corner);
    if (old_wheel)
        *old_wheel = a;
    if (old_susp)
        *old_susp = b;
    if (corner < 0 || corner >= DAMAGE_CORNERS)
        return false;
    double c = imp->magnitude * car->level;
    RV3 n = imp->normal_car;
    double ny = n.y * 0.5, nz = n.z * 0.4;
    double k = sqrt(nz * nz + ny * ny + n.x * n.x);
    c *= clamp_hi(k, 1.0);
    double thr = corner_thr[corner];

    int a2 = a, b2 = b;
    if (thr < c && a != 3) {
        a2 = roll_level(rng, c, corner);
        if (a2 > 3)
            a2 = 3;
        if (a2 > 2)
            b2 = 3;
        set_flag(r, 17);
    }
    if (b2 < 3 && a2 < 3) {
        if (thr < c) {
            b2 = roll_level(rng, c, corner); /* replaces b (may be lower) */
            set_flag(r, 17);
        }
        double thr2 = thr * 1.25;
        if (car->player && b2 < 3 && b2 == b && c > 1000.0) {
            double f = clamp_hi((1.0 / thr2) * (c - 1000.0), 1.0);
            double p = f * f * (double)0.10611111f + 0.005;
            if (rng_uniform(rng) * car->durability < p * car->level)
                b2++;
        }
        if (b2 > 3)
            b2 = 3;
    }
    if (a2 <= a && b2 <= b)
        return false;
    damage_set_susp_level(r, corner, b2);
    damage_set_wheel_level(r, corner, a2);
    return true;
}

/* ---- FUN_0044f630 -------------------------------------------------------------------------- */

void damage_body_impact(DamageRecord *r, PapyRng *rng, double level, double magnitude, int panel,
                        int tick_rate, DamageBodyOut *out)
{
    out->changed = false;
    out->fire_delay_ticks = 0;
    out->engine_blown = false;
    double c = magnitude * level;
    if (c < 100000.0)
        return;
    bool changed = false;
    if (c > 250000.0) {
        if (panel < 0)
            return;
        double v = (c - 250000.0) * 1e-06;
        double s = v * 0.5 + rng_uniform(rng) * v * 0.75 + damage_panel_level(r, panel);
        s = clamp_hi(s, 1.0);
        set_panel_level(r, panel, s > 0.75 ? 3 : s > 0.5 ? 2 : s > 0.25 ? 1 : 0);
        changed = true;
    }
    if (c > 220000.0) {
        double f = damage_fuel_leak(r);
        double p = (c - 220000.0) * (double)1.0526315e-06f;
        if (rng_uniform(rng) <= p) {
            f = clamp_hi(p + 0.25 + f, 1.0);
            set_leak(r, 30, f);
            changed = true;
        }
        /* FUN_0044ee90: the fuel leak counts only with the hazard flag set */
        double burning = damage_hazard(r) ? damage_fuel_leak(r) : 0.0;
        if (c > 420000.0 && burning == 0.0) {
            double q = (c - 420000.0) * (double)7.142857e-07f;
            if (f <= 0.0)
                q *= 0.5;
            q = clamp_hi(q, 0.75);
            if (rng_uniform(rng) < q) {
                double u = rng_uniform(rng);
                out->fire_delay_ticks = ftol((1.0 - q) * u * u * 12.0 * tick_rate);
                set_flag(r, 16);
                set_leak(r, 30, 1.0);
                changed = true;
            }
        }
    }
    bool leaked = false;
    if (rng_uniform(rng) < 0.5) {
        if (c > 450000.0) { /* oil */
            double old = leak(r, 26);
            double p = (c - 450000.0) * (double)1.0526315e-06f;
            if (rng_uniform(rng) <= p) {
                set_leak(r, 26, clamp_hi(p + 0.25 + old, 1.0));
                leaked = true;
            }
        }
    } else if (c > 200000.0) { /* water */
        double old = leak(r, 28);
        double p = (c - 200000.0) * (double)1.1111111e-06f;
        if (rng_uniform(rng) <= p) {
            set_leak(r, 28, clamp_hi(p + 0.25 + old, 1.0));
            leaked = true;
        }
    }
    changed |= leaked;
    if (c > 150000.0) {
        double old = damage_engine(r);
        double e = (c - 150000.0) * (double)7.142857e-07f;
        double d = clamp_hi(rng_uniform(rng) * e * 0.75 + e * 0.5 + old, 1.0);
        out->engine_blown = damage_set_engine(r, d);
        changed = true;
    }
    if (changed)
        set_flag(r, 17);
    out->changed = changed;
}

/* ---- FUN_00450150 -------------------------------------------------------------------------- */

void damage_suspension_hook(PapyRng *rng, int corner, int level, DamageSuspHook *out)
{
    double d = (double)(float)(level * THIRD);
    double s = d * 0.45 + rng_uniform(rng) * d * 0.75;
    double k = s <= 0.5 ? 2.99 : 3.99;
    int r = ftol(rng_uniform(rng) * k);
    out->amount = s;
    out->toe_rnd = 0.0;
    if (r == 0 && corner < 2) {
        out->part = DAMAGE_SUSP_TOE;
        out->toe_rnd = rng_uniform(rng);
    } else if (r == 0 || r == 1) {
        out->part = DAMAGE_SUSP_CAMBER;
    } else if (r == 3) {
        out->part = DAMAGE_SUSP_SPRING;
        out->amount = 1.0;
    } else {
        out->part = DAMAGE_SUSP_DAMPER;
    }
}
