#include "race/setup.h"

#include "core/bytes.h"
#include "race/rmath.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define RAD2DEG 57.295776       /* the original's constant in 0x49e990 */
#define STGP_V2_LEN 248
#define STGP_V3_LEN 249
#define STGP_V4_LEN 257

/* ---- constructor and default setup --------------------------------------------------------- */

/* Ratio of a tooth-pair index for a slot: R is negative, N is 0. */
static void set_ratio(Setup *s, int slot, int index)
{
    s->ratio_index[slot] = index;
    s->ratio[slot] = gear_pair_ratio(index);
}

/* 0x4887a0 */
void setup_init(Setup *s)
{
    static const int ctor_index[SETUP_GEAR_SLOTS] = {4, 0, 4, 17, 42, 54, 71, 83, 88};
    memset(s, 0, sizeof *s);
    s->car_type = 0;
    s->level = 1;
    s->forward_gears = 6;
    s->fuel_capacity = 1.0;
    s->fuel = 1.0;
    s->flag = 1;
    s->diff_plates = 5;
    s->steer_ratio = 18.0;
    s->brake_bias = 60;
    for (int i = 0; i < SETUP_GEAR_SLOTS; i++) {
        s->ratio_index[i] = ctor_index[i];
        if (i != 1)
            s->ratio[i] = gear_pair_ratio(ctor_index[i]);
    }
    s->ratio[0] = -s->ratio[0];
    s->ratio[1] = 0.0;
    for (int w = 0; w < 4; w++) {
        bool front = w < 2;
        s->bump_rubber_force[w] = 800.0;
        s->travel[w] = 7.0;
        s->bump_rubber_len[w] = 1.75;
        s->pressure[w] = front ? 17.0 : 21.0;
        s->camber[w] = front ? -1.0 : -0.75;
        s->wheel_rate[w] = front ? 70.0 : 85.0;
        s->bump[w] = front ? 2 : 1;
        s->rebound[w] = front ? 2 : 4;
    }
    s->toe[0] = 0.0;
    s->toe[1] = (double)0.175f;     /* 0x3e333333 */
    s->diff_ramp[0] = 85.0;
    s->diff_ramp[1] = 60.0;
    s->arb[0] = 120.0;
    s->arb[1] = 70.0;
    s->ride[0] = 3.0;
    s->ride[1] = 3.0;
}

/* 0x4889c0 */
void setup_default(Setup *s, int car_type, int level, const SetupGearDefaults *gears)
{
    const CarSpec *spec = carspec_get(car_type);
    if (!spec) {
        fprintf(stderr, "setup: bad car type %d\n", car_type);
        return;
    }
    s->level = level;
    s->car_type = car_type;
    s->fuel_capacity = spec->fuel_capacity * SETUP_GAL_PER_KG;
    s->fuel = spec->fuel_capacity * SETUP_GAL_PER_KG;
    s->forward_gears = gears->forward_gears;
    for (int i = 0; i < 8; i++)
        s->ratio[i] = gears->ratio[i];
    s->ratio[8] = gears->final_drive;
    for (int slot = 0; slot < SETUP_GEAR_SLOTS; slot++) {
        if (slot == 1)
            continue;
        /* nearest pair by |ratio|, compared in float; the first of equal distances wins */
        int best = gear_slot_lo[slot];
        float best_d = -1.0f;
        float want = fabsf((float)s->ratio[slot]);
        for (int k = gear_slot_lo[slot]; k <= gear_slot_hi[slot]; k++) {
            float d = fabsf(want - fabsf((float)gear_pair_ratio(k)));
            if (d < best_d || best_d < 0.0f) {
                best = k;
                best_d = d;
            }
        }
        set_ratio(s, slot, best);
    }
    s->ratio[1] = 0.0;
    s->ratio[0] = -s->ratio[0];
    if (level == 1)
        s->arb[1] = 0.0;
    else if (level == 2)
        s->arb[1] = 40.0;
    else if (level == 3)
        s->arb[1] = 60.0;
}

/* ---- STGP ----------------------------------------------------------------------------------- */

static void wr_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static void wr_f32(uint8_t *p, double v)
{
    float f = (float)v;
    uint32_t u;
    memcpy(&u, &f, 4);
    wr_u32(p, u);
}

/* One direction of 0x4892c0's field walk: floats/ints in file order. */
typedef struct Walk {
    uint8_t *w;                 /* write cursor (encode) */
    const uint8_t *r;           /* read cursor (decode) */
    size_t pos;
} Walk;

static void walk_f(Walk *k, double *v, int n)
{
    for (int i = 0; i < n; i++, k->pos += 4) {
        if (k->r)
            v[i] = rd_f32(k->r + k->pos);
        else
            wr_f32(k->w + k->pos, v[i]);
    }
}

static void walk_i(Walk *k, int *v, int n)
{
    for (int i = 0; i < n; i++, k->pos += 4) {
        if (k->r)
            v[i] = rd_s32(k->r + k->pos);
        else
            wr_u32(k->w + k->pos, (uint32_t)v[i]);
    }
}

/* 0x4892c0: version 2 or 3; reading clamps the ride heights after reading them. */
static size_t walk_setup(Setup *s, Walk *k, int version)
{
    walk_f(k, s->ratio, 9);
    walk_i(k, s->ratio_index, 9);
    walk_f(k, s->diff_ramp, 2);
    walk_f(k, s->pressure, 4);
    walk_f(k, s->wheel_rate, 4);
    walk_i(k, s->bump, 4);
    walk_i(k, s->rebound, 4);
    walk_f(k, s->camber, 4);
    walk_f(k, s->bump_rubber_force, 4);
    walk_f(k, s->travel, 4);
    walk_f(k, s->bump_rubber_len, 4);
    walk_f(k, s->toe, 2);
    walk_f(k, s->arb, 2);
    walk_f(k, s->ride, 2);
    if (k->r)
        for (int a = 0; a < 2; a++)
            s->ride[a] = r_clamp(s->ride[a], 2.5, 5.0);
    walk_i(k, &s->diff_plates, 1);
    walk_f(k, &s->fuel, 1);
    walk_f(k, &s->steer_ratio, 1);
    walk_i(k, &s->brake_bias, 1);
    if (version > 2) {
        if (k->r)
            s->flag = k->r[k->pos];
        else
            k->w[k->pos] = s->flag;
        k->pos++;
    } else if (k->r) {
        s->flag = 1;
    }
    return k->pos;
}

size_t setup_decode(Setup *s, const uint8_t *payload, size_t len, int version)
{
    if (version < 2 || version > 3)
        return 0;
    if (len < (version == 2 ? STGP_V2_LEN : STGP_V3_LEN))
        return 0;
    Walk k = {.r = payload};
    return walk_setup(s, &k, version);
}

size_t setup_encode(const Setup *s, uint8_t *out)
{
    Walk k = {.w = out};
    return walk_setup((Setup *)s, &k, 3);
}

/* 0x4895e0 */
bool setup_read_stgp(Setup *s, const uint8_t *data, size_t size, unsigned flags)
{
    if (size < 12 || rd_u32(data) != SETUP_STGP_TAG) {
        fprintf(stderr, "setup: not a STGP file\n");
        return false;
    }
    uint32_t version = rd_u32(data + 4), len = rd_u32(data + 8);
    if (len >= 0x1000 || len > size - 12) {
        fprintf(stderr, "setup: bad STGP chunk length %u\n", len);
        return false;
    }
    size_t want;
    int as = (int)version;
    if (version == 2)
        want = STGP_V2_LEN;
    else if (version == 3)
        want = STGP_V3_LEN;
    else if (version == 4 && (flags & SETUP_READ_ACCEPT_V4)) {
        want = STGP_V4_LEN;     /* v3 + two floats (ignored) */
        as = 3;
    } else {
        fprintf(stderr, "setup: unsupported STGP version %u\n", version);
        return false;
    }
    if (len != want) {
        fprintf(stderr, "setup: STGP v%u length %u, expected %zu\n", version, len, want);
        return false;
    }
    Setup tmp = *s;
    if (!setup_decode(&tmp, data + 12, len, as))
        return false;
    *s = tmp;
    return true;
}

/* 0x489510 (piffWriteChunk pads the chunk with spaces to 4 bytes) */
size_t setup_write_stgp(const Setup *s, uint8_t *out, size_t cap)
{
    size_t total = 12 + ((STGP_V3_LEN + 3) & ~(size_t)3);
    if (cap < total)
        return 0;
    wr_u32(out, SETUP_STGP_TAG);
    wr_u32(out + 4, 3);
    wr_u32(out + 8, STGP_V3_LEN);
    setup_encode(s, out + 12);
    memset(out + 12 + STGP_V3_LEN, ' ', total - 12 - STGP_V3_LEN);
    return total;
}

/* ---- accessors and readouts ----------------------------------------------------------------- */

double setup_fuel_kg(const Setup *s) { return 1.0 / SETUP_GAL_PER_KG * s->fuel; }
double setup_spring_k(const Setup *s, int wheel) { return -s->wheel_rate[wheel] * R_LBIN_NM; }
double setup_arb_k(const Setup *s, int axle) { return -s->arb[axle] * R_LBIN_NM; }
double setup_toe_rad(const Setup *s, int axle) { return s->toe[axle] * SETUP_TOE_RAD; }

double setup_hot_pressure(const Setup *s, int wheel, const double carcass_k[3])
{
    return (carcass_k[2] + carcass_k[1] + carcass_k[0]) * (double)0.33333334f / 295.0 *
           s->pressure[wheel];
}

double setup_start_weight_lb(const Setup *s)
{
    const CarSpec *spec = carspec_get(s->car_type);
    double car_lb = spec ? (spec->mass + CAR_DRIVER_MASS) * 2.205 : 0.0;
    return setup_fuel_kg(s) * 2.205 + car_lb;
}

/* ---- derived values (0x489f70) -------------------------------------------------------------- */

void setup_derive(const Setup *s, CarDerived *d)
{
    const CarSpec *spec = carspec_get(s->car_type);
    memset(d, 0, sizeof *d);
    if (!spec) {
        fprintf(stderr, "setup: bad car type %d\n", s->car_type);
        return;
    }
    double unsprung[2] = {carspec_unsprung_mass(spec, 0), carspec_unsprung_mass(spec, 1)};
    double total = spec->mass + CAR_DRIVER_MASS;
    double sprung_rear = spec->rear_weight * total - unsprung[1];
    double sprung = total - (unsprung[1] + unsprung[0]);
    /* fuel sits fuel_pos.x ahead of the sprung CG, which is wb·rear/sprung behind the front axle */
    double fuel_rear = (sprung_rear / sprung * spec->wheelbase - spec->fuel_pos[0]) /
                       spec->wheelbase;
    double fuel = setup_fuel_kg(s);
    double rear_mass = fuel * fuel_rear + sprung_rear;
    double mt = (1.0 - fuel_rear) * fuel + (sprung - sprung_rear) + rear_mass;
    double rear = rear_mass / mt;
    double left = (sprung * 0.5 + fuel * 0.5) / mt;
    double cw = s->cross_weight * 0.4536;
    d->sprung_mass[0] = (mt - cw) * left * (1.0 - rear);
    d->sprung_mass[1] = (cw + mt) * (1.0 - left) * (1.0 - rear);
    d->sprung_mass[2] = (cw + mt) * rear * left;
    d->sprung_mass[3] = (mt - cw) * rear * (1.0 - left);
    for (int w = 0; w < 4; w++)
        d->corner_mass[w] = d->sprung_mass[w] + unsprung[w >> 1] * 0.5;

    /* weight-jacking terms (setup +0x2cf/+0x2d3, lb; always 0 in the original) */
    double sum = d->corner_mass[3] + d->corner_mass[2] + d->corner_mass[1] + d->corner_mass[0];
    double fl = (d->corner_mass[2] + d->corner_mass[0]) / sum;
    double fr = (d->corner_mass[3] + d->corner_mass[2]) / sum;
    double ja = fl * s->jack[1], jb = (1.0 - fr) * s->jack[0];
    double jc = (1.0 - fl) * s->jack[1], jd = fr * s->jack[0];
    d->jack_mass[0] = (jb - ja) * 0.5 * 0.4536;
    d->jack_mass[1] = (jc + jb) * 0.4536 * -0.5;
    d->jack_mass[2] = (jd + ja) * 0.4536 * 0.5;
    d->jack_mass[3] = (jc - jd) * 0.5 * 0.4536;
    for (int w = 0; w < 4; w++) {
        d->sprung_mass[w] += d->jack_mass[w];
        d->corner_mass[w] += d->jack_mass[w];
    }

    /* static deflection per axle with the anti-roll bar coupling the two sides:
     * k0·x0 + a(x0 − x1) = W0, k1·x1 + a(x1 − x0) = W1 (k, a and so x negative) */
    double W[4];
    for (int w = 0; w < 4; w++)
        W[w] = SETUP_GRAVITY * d->sprung_mass[w];
    for (int axle = 0; axle < 2; axle++) {
        int l = axle * 2, r = l + 1;
        double a = setup_arb_k(s, axle);
        double kl = setup_spring_k(s, l), kr = setup_spring_k(s, r);
        double xr = (kl * W[r] + (W[l] + W[r]) * a) / (kr * kl + a * (kr + kl));
        d->static_defl[r] = xr;
        d->static_defl[l] = (a * xr + W[l]) / (kl + a);
    }

    for (int w = 0; w < 4; w++) {
        int axle = w >> 1;
        double ride = s->ride[axle] + ((w & 1) ? s->ride_offset_right : 0.0);
        double load = SETUP_GRAVITY * unsprung[axle] * 0.5 + W[w];
        /* 0x489f30: tyre deflection against the asphalt stiffness */
        d->tyre_defl[w] = load / ((0.25 + s->pressure[w] / 32.0) * SETUP_TYRE_K);
        d->rest_offset[w] = ride * R_IN_M - d->static_defl[w] + spec->ref_height[axle] -
                            (carspec_tyre_radius(spec, w) - d->tyre_defl[w]);
        d->camber_cell[w] = s->camber[w] * SETUP_DEG + spec->camber_gain[axle] * d->static_defl[w];
        d->travel[w] = s->travel[w] * R_IN_M;
    }
    d->brake_bias = s->brake_bias * 0.01;
    d->lsd_plates = (s->diff_plates + 1) * 0.05;
    for (int j = 0; j < 2; j++) {
        d->lsd_cos[j] = cos(s->diff_ramp[j] * SETUP_DEG);
        d->lsd_k[j] = d->lsd_cos[j] * d->lsd_plates;
    }
}

/* ---- chassis geometry (0x49e990) ------------------------------------------------------------ */

void car_geometry(const Setup *s, const CarDerived *d, double brake_torque_total,
                  CarGeometry *g)
{
    const CarSpec *spec = carspec_get(s->car_type);
    memset(g, 0, sizeof *g);
    if (!spec) {
        fprintf(stderr, "setup: bad car type %d\n", s->car_type);
        return;
    }
    double total = spec->mass + CAR_DRIVER_MASS;
    double mw[4];
    for (int w = 0; w < 4; w++)
        mw[w] = carspec_wheel_mass(spec, w);
    g->chassis_mass = total - mw[0] - mw[1] - mw[2] - mw[3] - spec->unsprung_extra[0] -
                      spec->unsprung_extra[1];
    for (int i = 0; i < 3; i++)
        g->chassis_inertia[i] = total * spec->inertia_k[i];
    g->a = (total * spec->rear_weight - mw[2] - mw[3] - spec->unsprung_extra[1]) *
           spec->wheelbase / g->chassis_mass;
    g->b = spec->wheelbase - g->a;

    double tf = spec->track[0] * 0.5, tr = spec->track[1] * 0.5;
    double pitch_f = atan2(spec->anti_dive * spec->cg_height, g->a) * RAD2DEG;
    double pitch_r = atan2(spec->anti_squat * spec->cg_height, g->b) * -RAD2DEG;
    double roll_f = atan2(spec->roll_centre[0], tf) * RAD2DEG;
    double roll_r = atan2(spec->roll_centre[1], tr);
    for (int w = 0; w < 4; w++) {
        CarWheelMount *m = &g->wheel[w];
        bool front = w < 2, left = !(w & 1);
        m->origin[0] = front ? g->a : -g->b;
        m->origin[1] = (front ? tf : tr) * (left ? 1.0 : -1.0);
        m->origin[2] = -d->rest_offset[w];
        m->mass = mw[w];
        m->euler_deg[1] = front ? pitch_f : pitch_r;
        g->camber_cell[w] = d->camber_cell[w];
        g->toe_half[w] = setup_toe_rad(s, w >> 1) * 0.5;
        g->cold_pressure[w] = s->pressure[w];
        g->spring_k[w] = setup_spring_k(s, w);
        g->camber_gain[w] = spec->camber_gain[w >> 1];
        g->bump_steer[w] = spec->bump_steer[w >> 1];
    }
    /* front sliders tilt inward about x towards the roll centre; the wheel counter-rotates */
    g->wheel[0].euler_deg[2] = -roll_f;
    g->front_wheel_roll_deg[0] = roll_f;
    g->wheel[1].euler_deg[2] = roll_f;
    g->front_wheel_roll_deg[1] = -roll_f;
    /* rear: the wheel itself is on the slider, so the tilt goes into its camber cell */
    g->wheel[2].euler_deg[2] = -roll_r * RAD2DEG;
    g->camber_cell[2] += -roll_r;
    g->wheel[3].euler_deg[2] = roll_r * RAD2DEG;
    g->camber_cell[3] -= roll_r;
    g->wheel[2].euler_deg[0] = g->toe_half[2] * -RAD2DEG;
    g->wheel[3].euler_deg[0] = g->toe_half[3] * RAD2DEG;

    for (int i = 0; i < 3; i++)
        g->fuel_pos[i] = spec->fuel_pos[i];
    g->fuel_inertia_k = spec->fuel_inertia_k;
    g->brake_torque[0] = g->brake_torque[1] = brake_torque_total * d->brake_bias;
    g->brake_torque[2] = g->brake_torque[3] = (1.0 - d->brake_bias) * brake_torque_total;
    g->steer_camber = spec->steer_camber;
    g->aero_c = spec->aero_c;
    g->air_density = (double)1.29f;     /* 0x3fa51eb8 */
    g->arb_k[0] = setup_arb_k(s, 0);
    g->arb_k[1] = setup_arb_k(s, 1);
}

/* ---- suspension tables ---------------------------------------------------------------------- */

static const double damper_base_y[25] = {0,    270,  400,  530,  700,  990,  1350, 1610, 1800,
                                         1920, 2000, 2080, 2130, 2180, 2230, 2280, 2330, 2390,
                                         2445, 2500, 2560, 2620, 2690, 2760, 2840};
static const double head_spring_y[11] = {900, 500, 300, 140, 70, 0, -70, -140, -300, -500, -900};
static const double head_damper_y[11] = {40, 20, 10, 5, 2.5, 0, -2.5, -5, -10, -20, -40};

/* 0x55cb78 */
const RTable susp_damper_base = {0.0, 100.0, 23, damper_base_y};
/* 0x55d128, 0x55d160 (x0 is the float −0.2) */
const RTable susp_head_spring = {(double)-0.2f, 25.0, 9, head_spring_y};
const RTable susp_head_damper = {(double)-0.2f, 25.0, 9, head_damper_y};

void susp_spring_params(const Setup *s, const CarDerived *d, int wheel, SuspSpringParams *p)
{
    p->k = setup_spring_k(s, wheel);
    p->contact = d->rest_offset[wheel] + 0.54 * d->travel[wheel];
    p->len = s->bump_rubber_len[wheel] * R_IN_M;
    p->kbr = -s->bump_rubber_force[wheel];
}

void susp_damper_params(const Setup *s, int wheel, SuspDamperParams *p)
{
    p->bump = (s->bump[wheel] * 20.0 + 37.5) * 0.004;
    p->rebound = (s->rebound[wheel] * 20.0 + 37.5) * 0.004;
}

/* 0x49e590 */
void susp_spring_build(SuspSpringTable *t, const SuspSpringParams *p)
{
    double qc = p->contact - p->len;
    for (int j = 0; j < SUSP_SPRING_POINTS; j++) {
        double q = j * 0.01;
        double f = q * p->k;
        if (qc < q) {
            double u = (q - qc) / p->len;
            f += u * u * u * p->kbr;
        }
        t->y[j] = f;
    }
}

/* 0x49e5f0. The sample speeds come from a float accumulator (−0.35 + 0.01 per step), as in the
 * original; the lookups use those slightly-off speeds. */
void susp_damper_build(SuspDamperTable *t, const SuspDamperParams *p)
{
    float v = -0.35f;
    int j = 0;
    for (; j < 35; j++) {
        t->y[j] = rtable_eval(&susp_damper_base, -(v * 0.7)) * p->rebound * 0.7;
        v = (float)(v + 0.01);
    }
    t->y[j++] = 0.0;
    for (; j < SUSP_DAMPER_POINTS; j++) {
        v = (float)(v + 0.01);
        t->y[j] = rtable_eval(&susp_damper_base, v * 0.7) * p->bump * -0.35;
    }
}

/* 0x49e740 */
void susp_spring_damage(SuspSpringTable *t, const SuspSpringParams *p, double damage)
{
    SuspSpringParams q = *p;
    q.k *= r_clamp(1.0 - damage, 0.0, 1.0);
    susp_spring_build(t, &q);
}

/* 0x49e7b0 */
void susp_damper_damage(SuspDamperTable *t, const SuspDamperParams *p, double damage)
{
    double f = r_clamp(1.0 - damage, 0.05, 1.0);
    SuspDamperParams q = {p->bump * f, p->rebound * f};
    susp_damper_build(t, &q);
}

RTable susp_spring_rtable(const SuspSpringTable *t)
{
    return (RTable){0.0, 100.0, SUSP_SPRING_POINTS - 2, t->y};
}

RTable susp_damper_rtable(const SuspDamperTable *t)
{
    return (RTable){(double)-0.35f, 100.0, SUSP_DAMPER_POINTS - 2, t->y};
}

/* 0x49e6c0 */
double susp_toe_damage(double toe_half, double damage, double rnd_uniform)
{
    if (rnd_uniform > 0.5)
        damage = -damage;
    return toe_half + damage * 0.16;
}

/* 0x49e700: 0.26179948 rad = 15° */
double susp_camber_damage(double camber_cell, double damage)
{
    if (camber_cell > 0.0)
        return damage * 0.26179948 + camber_cell;
    return camber_cell - damage * 0.26179948;
}
