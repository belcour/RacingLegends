/* gplsim diff car: the whole clean car (race/car) against the translated original player car.
 *
 *   gplsim --root GPLDIR diff car [ticks] [window start] [verbose]
 *
 * verbose N > 0: per-tick deviations every N ticks; −T: per-step detail of tick T (start forces,
 * tyre and engine state); −1000: the start forces at the placement.
 *
 * The original Lotus is set up at Daytona as `gplsim drive` does (default setup, grid stall 0)
 * and driven by a fixed script (first gear, throttle, upshifts with lifts, steering, braking).
 * Every tick of the original runs stage by stage as FUN_004a4a20 does. Recorded per stage:
 *   - every wheel/surface contact: the contact handler FUN_004708e0 (only reached through the
 *     collision shape vtable, slot 0x539ba4) is replaced by a native hook that records the
 *     wheel, the surface plane, its kind and the stiction anchor going in, then calls the
 *     original handler;
 *   - the pose object's force/torque (+0x158/+0x164) that FUN_004a0020 reads (collision wrench);
 *   - the multibody input cells 0x78abf8.. after FUN_004a38f0.
 * The clean cars do NOT query a road: their RaceSurface (query_multi) returns the original's
 * recorded planes of that wheel and stage (a wheel can have several contacts per stage, e.g. on a
 * strip seam; the original runs the wheel block once per contact) (the same road, independent of the small position differences), and their
 * collision hook returns the recorded pose wrench. Three clean cars are compared:
 *   1. one-tick: before every tick the original's state is imported (45 states, last input
 *      cells, tyre and engine state, contact anchors, RNG, fuel mass), one tick of 8 steps with the
 *      original's input cells, then the slow update; one-tick error per state index;
 *   2. physics-only run: imported once at the window start, then free running on the original's
 *      input cells (no controls) for the rest of the run: divergence growth;
 *   3. full run: from the original's placement state at tick 0, with its own controls on the
 *      same driver channels: divergence growth of the whole car.
 * The original computes in float (world positions ≈600 m: 6e-5 m resolution) with constant
 * folding; the clean car in double. car +0x4f8 (air speed, normally written by the car update the
 * bootstrap does not run) is set to |v| for both every tick, so aero drag is exercised. */
#include "diff/diff.h"
#include "ghidra.h"
#include "gmem.h"
#include "psys.h"
#include "sim_gen.c.protos.h"
#include "race/car.h"
#include "race/track.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define COLL ((void *)0x6cc098)
#define STATE ((float *)0x78ac80)
#define INPUT_CELLS 0x78abf8u
#define CTRL_VALUE 0x76b2d8u
#define CTRL_ANALOG 0x76c798u
#define BG_TRACKER 0x6bbc40u
#define POSE 0x6bbc8cu /* player pose object (tracker 0 + 0x4c) */
#define TYRE(i) (0x79b8d0u + 0x111u * (uint32_t)(i))
#define BODY(i) (0x547b68u + (uint32_t)(i) * 0x504u)
#define HANDLER_SLOT 0x539ba4u
#define RNG_STATE 0x949d78u
#define STEPS 8

static float getf(uint32_t a) { float f; memcpy(&f, (void *)(uintptr_t)a, 4); return f; }
static void putf(uint32_t a, double v) { float f = (float)v; memcpy((void *)(uintptr_t)a, &f, 4); }
static int32_t geti(uint32_t a) { int32_t i; memcpy(&i, (void *)(uintptr_t)a, 4); return i; }
static double getd(uint32_t a) { double d; memcpy(&d, (void *)(uintptr_t)a, 8); return d; }
static double hf(uint32_t b, uint32_t off) { return getf((uint32_t)geti(b + off)); }

/* ---- recording ------------------------------------------------------------------------------ */

#define MAX_CONTACTS 12

typedef struct Contact {
    int wheel, kind;
    double n[3], d, anchor[3];
} Contact;

typedef struct Stage {
    int ncontacts;
    Contact c[MAX_CONTACTS];
    double ext[6]; /* pose force (world), torque (world) */
} Stage;

/* One tick: stage 0 = the last stage of the previous tick (the start forces), then two per step */
typedef struct TickRec {
    Stage stage[1 + 2 * STEPS];
    double in[STEPS][CTL_INPUTS];
    double state[STEPS][CAR_STATES]; /* readout after each corrector */
    /* tyre blocks, engine object and fuel body mass/inertia before the tick's slow update (the
     * last stage's forces, i.e. the next tick's start forces, used these) */
    uint8_t tyre_pre[CAR_WHEELS][0x111];
    uint8_t engine_pre[0x300];
    double fuel_pre[4];
} TickRec;

static Stage *g_rec;       /* stage being recorded, NULL outside the contact stages */
static bool g_detail;
static long g_stray, g_parts, g_multi, g_dropped;

void FUN_004708e0(void *this, float param_1, int *param_2, undefined4 param_3, undefined4 param_4,
                  float *param_5);

/* Native replacement of vtable slot 0x539ba4 (same arguments as src/sim/fix/collision_fix.c). */
static void contact_hook(void *this, float param_1, int *param_2, undefined4 param_3,
                         undefined4 param_4, float *param_5)
{
    if ((param_2[1] & 0x40000000) == 0) {
        int wheel = *(int *)((int)this + 0x29);
        uint32_t pair = gh_f2u(param_1);
        int *plane = (int *)GH_TB(GCALL(*(code **)(*param_2 + 0xc))((int)(param_2),
                                                                    *(undefined4 *)GPTR(pair + 4)));
        if (!g_rec) {
            g_stray++;
        } else if (wheel < 0 || wheel >= CAR_WHEELS) {
            g_parts++;
        } else if (g_rec->ncontacts < MAX_CONTACTS) {
            Contact *c = &g_rec->c[g_rec->ncontacts++];
            c->wheel = wheel;
            c->kind = param_2[1] & 0x3fffffff;
            for (int k = 0; k < 3; k++) {
                c->n[k] = gh_u2f((uint32_t)plane[k]);
                c->anchor[k] = param_5[k];
            }
            c->d = gh_u2f((uint32_t)plane[3]);
        } else {
            g_dropped++;
        }
    }
    FUN_004708e0(this, param_1, param_2, param_3, param_4, param_5);
}

static void record_ext(Stage *s)
{
    for (int k = 0; k < 6; k++)
        s->ext[k] = getf(POSE + 0x158u + 4u * (uint32_t)k);
}

/* ---- the original (set-up as sim_start in main.c) ------------------------------------------- */

static int skip_texture(void *t, void *f) { (void)t; (void)f; return 1; }
static int texture_size(void *t) { (void)t; return 1; }

static void *orig_start(void)
{
    *(uint32_t *)0x866dc0 = (uint32_t)(uintptr_t)skip_texture;
    *(uint32_t *)0x867630 = (uint32_t)(uintptr_t)skip_texture;
    *(uint32_t *)0x866dd0 = (uint32_t)(uintptr_t)texture_size;
    *(uint32_t *)0x86a098 = (uint32_t)(uintptr_t)texture_size;
    diff_boot();
    rndSeed(0x2545f491);
    psys_set_dir("tracks/daytona");
    psys_add_library("tracks/daytona/daytona.dat");
    if (!FUN_0045f5c0("daytona.trk") || !FUN_004c9990((undefined4 *)0x78aeb4, "daytona.3do"))
        return NULL;
    FUN_004650d0((uint *)(uintptr_t)*(uint32_t *)(*(uint32_t *)0x78aeb4 + 0xe * 4));
    FUN_0046b6d0();
    *(uint8_t *)0x6cb4f8 = 1;
    *(int32_t *)(0x6cb4fc + 0x70) = 3;
    *(int32_t *)(0x6cb4fc + 0x6c) = 5;
    *(int16_t *)0x5fcb5a = 0;
    *(uint32_t *)0x5fd4f0 = (uint32_t)(uintptr_t)gmem_alloc(256);
    void *car = FUN_0046b990(0);
    FUN_0046dc50(car, 5, 0);
    FUN_004889c0((void *)0x775408, gh_u2f(5u), 3);
    FUN_004889c0((void *)0x775120, gh_u2f(5u), 3);
    if (!FUN_004a12e0())
        return NULL;
    FUN_0046b9b0((int)car);
    FUN_004a1ac0();
    FUN_004a1ae0();
    FUN_004a1be0();
    FUN_004a1c10(4004.30f, 9.5f);
    ((int32_t *)car)[0x119] = 0;
    FUN_004a10e0(0);
    *(int32_t *)(FUN_00456500(0) + 900) = 5;
    for (int i = 0; i < 20; i++) {
        FUN_00498ca0((void *)(uintptr_t)(BG_TRACKER + i * 0x29c));
        *(int32_t *)(BG_TRACKER + i * 0x29c + 0x1e8) = i;
    }
    FUN_00407e50(0, 5, BG_TRACKER + 0x4c);
    FUN_00472bb0(COLL);
    FUN_0046bc90((int)(uintptr_t)car);
    *(int32_t *)0x5fca4c = 3;
    *(int32_t *)0x5fca54 = 3;
    *(uint32_t *)(0x5fcc13u + 0xc) = (uint32_t)(uintptr_t)car;
    for (int ch = 0; ch < 0x30; ch++)
        *(int32_t *)(CTRL_ANALOG + ch * 0x1d) = 1;
    return car;
}

/* Driver script (channels): first gear, throttle, two upshifts with lifts, steering, braking. */
typedef struct Script {
    double clutch, throttle, brake, steer;
    bool up, down;
} Script;

static Script script(int tick)
{
    double t = tick / 36.0;
    Script s = {0};
    s.up = (t >= 0.3 && t < 0.36) || (t >= 3.05 && t < 3.11) || (t >= 6.05 && t < 6.11);
    if (t >= 0.5 && t < 3.0)
        s.throttle = 0.55;
    else if (t >= 3.3 && t < 6.0)
        s.throttle = 0.6;
    else if (t >= 6.3 && t < 9.0)
        s.throttle = 0.7;
    if (t >= 5.0 && t < 6.0)
        s.steer = 0.1;
    if (t >= 6.5 && t < 9.0)
        s.steer = -0.05;
    if (t >= 9.0)
        s.brake = 0.8;
    if (t >= 9.5)
        s.steer = 0.08;
    return s;
}

static void apply_channels(const Script *s)
{
    float *ch = (float *)CTRL_VALUE;
    ch[4 * 2] = (float)s->clutch;
    ch[5 * 2] = (float)s->throttle;
    ch[6 * 2] = (float)s->brake;
    ch[7 * 2] = s->steer < 0 ? (float)-s->steer : 0.0f;
    ch[8 * 2] = s->steer > 0 ? (float)s->steer : 0.0f;
    ch[0xc * 2] = s->up ? 1.0f : 0.0f;
    ch[0xb * 2] = s->down ? 1.0f : 0.0f;
}

static ControlsInput controls_input(const Script *s)
{
    ControlsInput in;
    memset(&in, 0, sizeof in);
    /* the same float values the original reads */
    in.clutch = (float)s->clutch;
    in.throttle = (float)s->throttle;
    in.brake = (float)s->brake;
    in.steer = (double)(s->steer > 0 ? (float)s->steer : 0.0f) -
               (double)(s->steer < 0 ? (float)-s->steer : 0.0f);
    in.shift_up = s->up;
    in.shift_down = s->down;
    in.h_gear = -1;
    return in;
}

/* One original tick, stage by stage (FUN_004a4a20), recording into r. */
static void orig_tick(TickRec *r)
{
    FUN_00472fd0(COLL, (undefined4)(uintptr_t)FUN_0046b990, (undefined4)(uintptr_t)FUN_0046db90);
    FUN_00473070(COLL);
    FUN_004735f0(COLL, (undefined *)0x004a4bd0);
    FUN_004a2770();
    int32_t *step = (int32_t *)0x78aeac;
    for (*step = 0; *step < (int)FUN_004a4910(); (*step)++) {
        int k = *step;
        *(int32_t *)0x78aea0 = 1;
        FUN_004735f0(COLL, (undefined *)0x004a4cd0);
        FUN_004a38f0();
        for (int i = 0; i < CTL_INPUTS; i++)
            r->in[k][i] = getf(INPUT_CELLS + 4u * (uint32_t)i);
        Stage *s = &r->stage[1 + 2 * k];
        s->ncontacts = 0;
        g_rec = s;
        FUN_00473570(COLL);
        g_rec = NULL;
        FUN_004735f0(COLL, (undefined *)0x004a4d50);
        record_ext(s);
        FUN_004a41e0();
        *(int32_t *)0x78aea0 = 0;
        FUN_004735f0(COLL, (undefined *)0x004a4cf0);
        FUN_004a41f0();
        for (int i = 0; i < CAR_STATES; i++)
            r->state[k][i] = STATE[i];
        s = &r->stage[2 + 2 * k];
        s->ncontacts = 0;
        g_rec = s;
        FUN_004735b0(COLL);
        g_rec = NULL;
        FUN_004735f0(COLL, (undefined *)0x004a4d50);
        record_ext(s);
        FUN_004a41e0();
        FUN_004735f0(COLL, (undefined *)0x004e3e30);
        FUN_004a4220();
    }
    FUN_004735f0(COLL, (undefined *)0x004a4ea0);
    memcpy(r->tyre_pre, (void *)(uintptr_t)TYRE(0), sizeof r->tyre_pre);
    memcpy(r->engine_pre, (void *)FUN_0049b200(), sizeof r->engine_pre);
    r->fuel_pre[0] = hf(BODY(1), 0x124);
    r->fuel_pre[1] = hf(BODY(1), 0x178);
    r->fuel_pre[2] = hf(BODY(1), 0x194);
    r->fuel_pre[3] = hf(BODY(1), 0x1b0);
    FUN_004a4230();
    FUN_004736b0(COLL, (undefined *)0x004a4bd0);
    for (*step = 0; *step < (int)FUN_004a4910(); (*step)++) {
        FUN_004736b0(COLL, (undefined *)0x004a4d10);
        FUN_00473630(COLL);
        FUN_004736b0(COLL, (undefined *)0x004a4d50);
        FUN_004736b0(COLL, (undefined *)0x004a4d30);
        FUN_00473670(COLL);
        FUN_004736b0(COLL, (undefined *)0x004a4d50);
        FUN_004736b0(COLL, (undefined *)0x004e3e30);
    }
    FUN_004736b0(COLL, (undefined *)0x004a4ea0);
}

/* ---- the clean cars' road and collision hook: replay of the recording ------------------------ */

typedef struct Replay {
    Car *car;
    const TickRec *rec;
    int eval;             /* force evaluation index into rec->stage */
    bool import_anchors;  /* set the anchor from the original's contact (one-tick mode) */
} Replay;

static int replay_query(void *user, RV3 p, int *hint, RacePlane *out, int max)
{
    (void)p;
    Replay *r = user;
    int w = (int)(hint - r->car->surface_hint);
    if (!r->rec || r->eval > 2 * STEPS || w < 0 || w >= CAR_WHEELS)
        return 0;
    const Stage *s = &r->rec->stage[r->eval];
    int n = 0;
    for (int i = 0; i < s->ncontacts; i++) {
        const Contact *c = &s->c[i];
        if (c->wheel != w)
            continue;
        if (n >= max) {
            g_dropped++;
            continue;
        }
        out[n].n = rv3(c->n[0], c->n[1], c->n[2]);
        out[n].d = c->d;
        out[n].kind = c->kind;
        if (r->import_anchors)
            r->car->anchor[w][n] = rv3(c->anchor[0], c->anchor[1], c->anchor[2]);
        n++;
    }
    if (n > 1)
        g_multi++;
    return n;
}

static void replay_external(void *user, const Car *car, RV3 *force, RV3 *torque)
{
    (void)car;
    Replay *r = user;
    if (r->rec && r->eval <= 2 * STEPS) {
        const double *e = r->rec->stage[r->eval].ext;
        *force = rv3(e[0], e[1], e[2]);
        *torque = rv3(e[3], e[4], e[5]);
    }
    r->eval++;
}

static Car *new_car(Replay *r)
{
    CarInit ci;
    memset(&ci, 0, sizeof ci);
    ci.type = 5;
    ci.level = 3;
    static RaceFlatGround flat = {0.0, 1};
    ci.surface = (RaceSurface){race_flat_query, &flat};
    ci.seed = 0x2545f491;
    ci.engine_failures = getf(0x5f8e88);
    Car *c = malloc(car_size());
    if (!car_init(c, &ci)) {
        free(c);
        return NULL;
    }
    r->car = c;
    c->surface = (RaceSurface){NULL, r, replay_query};
    c->external = replay_external;
    c->external_user = r;
    return c;
}

/* A fourth car with the same imported state and input cells, but road contact from the clean
 * track model (race/track) instead of the planes recorded from the original's collision system.
 * It still replays the pose wrench so the comparison isolates the road contact. */
static Car *new_track_car(Replay *r, const Track *t, TrackSurface *ts)
{
    CarInit ci;
    memset(&ci, 0, sizeof ci);
    ci.type = 5;
    ci.level = 3;
    ci.seed = 0x2545f491;
    ci.engine_failures = getf(0x5f8e88);
    RV3 pos;
    double yaw;
    if (!track_place(t, 4004.30, 9.5, &pos, &yaw))
        return NULL;
    ci.position = pos;
    ci.yaw = yaw;
    track_surface_init(ts, t);
    ci.surface = track_surface(ts);
    Car *c = malloc(car_size());
    if (!car_init(c, &ci)) {
        free(c);
        return NULL;
    }
    r->car = c;
    c->external = replay_external;
    c->external_user = r;
    return c;
}

/* ---- import of the original's state ------------------------------------------------------- */

static void import_tyres(Car *c, uint32_t base)
{
    for (int w = 0; w < CAR_WHEELS; w++) {
        TyreState *t = &c->tyre[w];
        uint32_t b = base + 0x111u * (uint32_t)w;
        t->cold_pressure = getf(b + 0x00);
        t->grip_scale = getf(b + 0x50);
        t->grip = getf(b + 0x54);
        t->mu_x = getf(b + 0x58);
        t->mu_y = getf(b + 0x5c);
        for (int k = 0; k < 3; k++) {
            t->t_tread[k] = getf(b + 0x60 + 4u * (uint32_t)k);
            t->t_carcass[k] = getf(b + 0x6c + 4u * (uint32_t)k);
        }
        t->pf = getf(b + 0x78);
        t->hot_pressure = getf(b + 0x7c);
        t->kz = getf(b + 0x80);
        t->slip_x_sum = getf(b + 0x84);
        t->slip_y_sum = getf(b + 0x88);
        t->slip_sum = getf(b + 0x8c);
        t->slip_count = geti(b + 0x90);
        t->sin_camber = getf(b + 0x94);
        t->kind = geti(b + 0x98);
        t->c_rr = getf(b + 0x9c);
        t->f_rr = getf(b + 0xa0);
        t->abs_wr = getf(b + 0xa4);
        t->p_slide = getf(b + 0xa8);
        t->p_roll = getf(b + 0xac);
        t->fx = getf(b + 0xb0);
        t->fy = getf(b + 0xb4);
        t->one_minus_g = getf(b + 0xb8);
        t->neg_vy = getf(b + 0xbc);
        t->slip_v = getf(b + 0xc0);
    }
}

static void import_engine(Car *c, uint32_t e)
{
    Engine *m = &c->engine;
    m->rpm = getf(e + 0x24);
    m->throttle = getf(e + 0x28);
    m->water = getf(e + 0x3c);
    m->oil = getf(e + 0x40);
    m->oil_temp = getf(e + 0x44);
    m->oil_pressure = getf(e + 0x4c);
    m->water_temp = getf(e + 0x50);
    m->fuel_pressure = getf(e + 0x58);
    m->fuel = getd(e + 0x60);
    m->power_fraction = getf(e + 0x80);
    m->failure_time = getf(e + 0x84);
    c->rng.state = (uint32_t)geti(RNG_STATE);
}

/* Everything one tick of the original depends on, at the tick start. */
static void import_all(Car *c, Replay *r, const TickRec *prev)
{
    /* start forces: the tyre/engine/fuel values the original's last stage used */
    import_tyres(c, (uint32_t)(uintptr_t)prev->tyre_pre);
    import_engine(c, (uint32_t)(uintptr_t)prev->engine_pre);
    mb_set_mass(&c->mb, CAR_B_FUEL, prev->fuel_pre[0], prev->fuel_pre[1], prev->fuel_pre[2],
                prev->fuel_pre[3]);
    for (int i = 0; i < CTL_INPUTS; i++)
        c->in[i] = getf(INPUT_CELLS + 4u * (uint32_t)i);
    c->proj_valid = false;
    double st[CAR_STATES];
    for (int k = 0; k < CAR_STATES; k++)
        st[k] = STATE[k];
    r->rec = prev;
    r->eval = 2 * STEPS; /* the previous tick's last stage */
    car_set_state(c, st);
    if (g_detail) {
        for (int i = 0; i < CAR_BODIES; i++) {
            printf("   body %2d f0", i);
            for (int k = 0; k < 6; k++)
                printf(" %9.3f/%9.3f", hf(BODY(i), 0x2b4 + 4u * (uint32_t)k), c->mb.body[i].f0[k]);
            printf("\n");
        }
    }
    /* then the state after the slow update, for this tick */
    import_tyres(c, TYRE(0));
    import_engine(c, (uint32_t)(uintptr_t)FUN_0049b200());
    mb_set_mass(&c->mb, CAR_B_FUEL, hf(BODY(1), 0x124), hf(BODY(1), 0x178), hf(BODY(1), 0x194),
                hf(BODY(1), 0x1b0));
}

/* ---- comparison ------------------------------------------------------------------------------ */

static const char *state_name(int k)
{
    static const char *n[CAR_STATES] = {
        "chassis x", "chassis vx", "chassis y", "chassis vy", "chassis z", "chassis vz",
        "quat x", "quat y", "quat z", "quat w", "omega x (body)", "omega y", "omega z",
        "LF travel", "LF travel rate", "LF steer", "LF steer rate", "LF spin angle", "LF spin rate",
        "RF travel", "RF travel rate", "RF steer", "RF steer rate", "RF spin angle", "RF spin rate",
        "LR travel", "LR travel rate", "LR spin angle", "LR spin rate",
        "RR travel", "RR travel rate", "RR spin angle", "RR spin rate",
        "engine angle", "engine speed", "clutch angle", "clutch speed", "outshaft angle",
        "outshaft speed", "head x", "head vx", "head y", "head vy", "head z", "head vz"};
    return n[k];
}

/* One-tick tolerances: float-rounding scale of each quantity (positions at ≈600 m world
 * coordinates; spin angles wrap at ±2π, compared modulo 2π). */
static double state_tol(int k)
{
    if (k == 0 || k == 2 || k == 4)
        return 3e-4;  /* float resolution at ≈600 m is 6e-5 */
    if (k >= 6 && k <= 9)
        return 2e-5;
    if (k == 17 || k == 23 || k == 27 || k == 31 || k == 33 || k == 35 || k == 37)
        return 1e-4;
    if (k == 34 || k == 36 || k == 38)
        return 0.01;  /* rel 1e-5 of ≈1000 rad/s */
    if (k == 18 || k == 24 || k == 28 || k == 32)
        return 5e-3;
    if (k == 13 || k == 19 || k == 25 || k == 29 || k == 15 || k == 21 || k == 39 || k == 41 ||
        k == 43)
        return 5e-5;
    return 5e-3;
}

static bool is_angle(int k)
{
    return k == 17 || k == 23 || k == 27 || k == 31 || k == 33 || k == 35 || k == 37;
}

static double state_diff(int k, double ref, double mine)
{
    double d = mine - ref;
    if (is_angle(k)) {
        d = fmod(d, 2 * R_PI);
        if (d > R_PI)
            d -= 2 * R_PI;
        if (d < -R_PI)
            d += 2 * R_PI;
    }
    return d;
}

static void add_states(DiffStat *st, const Car *c, long cs)
{
    for (int k = 0; k < CAR_STATES; k++) {
        double d = state_diff(k, STATE[k], c->readout[k]);
        diff_stat_add(&st[k], cs, 0.0, d);
    }
}

typedef struct Growth {
    int at;            /* ticks after the start */
    double pos, vel, rot, spin, eng;
} Growth;

static Growth growth_of(const Car *c, int at)
{
    Growth g = {at, 0, 0, 0, 0, 0};
    const double *m = c->readout;
    for (int k = 0; k < 6; k += 2)
        g.pos = fmax(g.pos, fabs(m[k] - STATE[k]));
    for (int k = 1; k < 6; k += 2)
        g.vel = fmax(g.vel, fabs(m[k] - STATE[k]));
    for (int k = 6; k < 13; k++)
        g.rot = fmax(g.rot, fabs(m[k] - STATE[k]));
    static const int spin[] = {18, 24, 28, 32};
    for (int k = 0; k < 4; k++)
        g.spin = fmax(g.spin, fabs(m[spin[k]] - STATE[spin[k]]));
    g.eng = fabs(m[34] - STATE[34]);
    return g;
}

static void growth_max(Growth *acc, const Growth *g)
{
    acc->at = g->at;
    acc->pos = fmax(acc->pos, g->pos);
    acc->vel = fmax(acc->vel, g->vel);
    acc->rot = fmax(acc->rot, g->rot);
    acc->spin = fmax(acc->spin, g->spin);
    acc->eng = fmax(acc->eng, g->eng);
}

static void print_growth(const char *name, const Growth *g, int n)
{
    printf(" %s: max |deviation| over the first N ticks (pos m, vel m/s, quat+omega, wheel spin rad/s, "
           "engine rad/s)\n", name);
    for (int i = 0; i < n; i++)
        printf("   N=%4d  pos %-10.3g vel %-10.3g rot %-10.3g spin %-10.3g engine %-10.3g\n",
               g[i].at, g[i].pos, g[i].vel, g[i].rot, g[i].spin, g[i].eng);
}

static bool report_tick(int n)
{
    return n == 1 || n == 9 || n == 36 || n == 72 || n == 180 || n == 360 || n == 720;
}

int diff_car(int argc, char **argv)
{
    int ticks = argc > 1 ? atoi(argv[1]) : 360;
    int window = argc > 2 ? atoi(argv[2]) : 108;
    int verbose = argc > 3 ? atoi(argv[3]) : 0;
    void *ocar = orig_start();
    if (!ocar) {
        printf("diff car: cannot start the original car (no game data?), skipped\n");
        return 0;
    }
    if (*(uint32_t *)HANDLER_SLOT != 0x004708e0u) {
        fprintf(stderr, "diff car: contact handler slot %#x holds %#x\n", HANDLER_SLOT,
                *(uint32_t *)HANDLER_SLOT);
        return 2;
    }
    *(uint32_t *)HANDLER_SLOT = (uint32_t)(uintptr_t)contact_hook;

    static TickRec rec[2]; /* current, previous */
    memset(rec, 0, sizeof rec);
    Replay r1 = {0}, r2 = {0}, r3 = {0}, r4 = {0};
    r1.import_anchors = true;
    Car *one = new_car(&r1), *phys = new_car(&r2), *full = new_car(&r3);
    if (!one || !phys || !full)
        return 2;
    Track *track = track_load("daytona");
    static TrackSurface ts;
    Car *tracked = track ? new_track_car(&r4, track, &ts) : NULL;
    if (!tracked)
        printf("diff car: clean track surface case skipped (no Daytona track data)\n");

    static DiffStat st[CAR_STATES], st_track[CAR_STATES];
    for (int k = 0; k < CAR_STATES; k++) {
        st[k].name = state_name(k);
        st[k].tol = state_tol(k);
        st_track[k].name = state_name(k);
        st_track[k].tol = state_tol(k);
    }
    /* The clean track evaluates the same road in double (plane offsets differ by up to 3.3e-4 m
     * against the original's float geometry), which feeds the drivetrain through the tyre forces. */
    st_track[33].tol = 2e-4; /* engine angle */
    st_track[34].tol = 0.02; /* engine speed */
    st_track[35].tol = 2e-4; /* clutch angle */
    st_track[36].tol = 0.02; /* clutch speed */
    enum { S_FUEL, S_PF, S_OIL, S_WATER, S_TREAD, S_CARCASS, S_KZ, S_GRIP, S_INPUT, S_NSLOW };
    DiffStat slow[S_NSLOW] = {
        {"engine fuel kg", 0, 0, 2e-5, 0, 0},      {"engine power fraction", 0, 0, 1e-6, 0, 0},
        {"engine oil temp", 0, 0, 1e-3, 0, 0},     {"engine water temp", 0, 0, 1e-3, 0, 0},
        {"tyre tread temps K", 0, 0, 2e-3, 0, 0},  {"tyre carcass temps K", 0, 0, 2e-3, 0, 0},
        {"tyre Kz N/m", 0, 0, 0.5, 0, 0},          {"tyre grip", 0, 0, 1e-5, 0, 0},
        {"controls in-cells (full)", 0, 0, 1e9, 0, 0}};
    Growth gphys[16], gfull[16];
    int nphys = 0, nfull = 0;
    Growth acc_phys = {0}, acc_full = {0};
    long contacts = 0;
    double ext_max = 0;
    int gear_mismatch = 0;

    /* full run: from the original's placement state */
    {
        double s0[CAR_STATES];
        for (int k = 0; k < CAR_STATES; k++)
            s0[k] = STATE[k];
        for (int w = 0; w < CAR_WHEELS; w++)
            for (int i = 0; i < CAR_MAX_CONTACTS; i++)
                full->anchor[w][i] = rv3(s0[0], s0[2], s0[4]);
        for (int i = 0; i < CTL_INPUTS; i++)
            full->in[i] = getf(INPUT_CELLS + 4u * (uint32_t)i);
        r3.rec = NULL;
        car_set_state(full, s0);
        if (verbose == -1000)
            for (int i = 0; i < CAR_BODIES; i++) {
                printf("   body %2d f0", i);
                for (int k = 0; k < 6; k++)
                    printf(" %9.3f/%9.3f", hf(BODY(i), 0x2b4 + 4u * (uint32_t)k), full->mb.body[i].f0[k]);
                printf("  qd0 eng %g/%g in4 %g\n", hf(BODY(i), 0x29c + 12), full->mb.body[i].qd0[3], getf(INPUT_CELLS + 16));
            }
    }

    for (int tick = 0; tick < ticks; tick++) {
        TickRec *cur = &rec[tick & 1], *prev = &rec[(tick + 1) & 1];
        Script sc = script(tick);
        apply_channels(&sc);
        psys_tick();
        /* car +0x4f8 for both: |v| at the tick start */
        float vair = sqrtf(STATE[1] * STATE[1] + STATE[3] * STATE[3] + STATE[5] * STATE[5]);
        putf((uint32_t)(uintptr_t)ocar + 0x4f8, vair);

        if (tick > 0) {
            g_detail = verbose == -tick;
            import_all(one, &r1, prev);
            if (tracked)
                import_all(tracked, &r4, prev);
            g_detail = false;
            for (int w = 0; w < CAR_WHEELS; w++) { /* FUN_004a2770 resets them after the import */
                tyre_begin_tick(&one->tyre[w]);
                if (tracked)
                    tyre_begin_tick(&tracked->tyre[w]);
            }
        }
        if (tick == window)
            import_all(phys, &r2, prev);

        cur->stage[0] = prev->stage[2 * STEPS];
        orig_tick(cur);
        for (int s = 1; s <= 2 * STEPS; s++) {
            contacts += cur->stage[s].ncontacts;
            for (int k = 0; k < 6; k++)
                ext_max = fmax(ext_max, fabs(cur->stage[s].ext[k]));
        }

        /* 1. one-tick */
        if (tick > 0) {
            one->air_speed = vair;
            r1.rec = cur;
            r1.eval = 1;
            for (int k = 0; k < STEPS; k++) {
                double s0[CAR_WHEELS], s1[CAR_WHEELS];
                for (int w = 0; w < CAR_WHEELS; w++)
                    s0[w] = one->tyre[w].slip_sum;
                car_physics_step(one, cur->in[k], 1.0 / 288.0);
                if (verbose == -tick) {
                    for (int w = 0; w < CAR_WHEELS; w++)
                        s1[w] = one->tyre[w].slip_sum - s0[w];
                    printf("   step %d: d eng %.3e LR %.3e LF %.3e  slips(2 evals) %.5f %.5f %.5f %.5f "
                           "fx %.1f %.1f %.1f %.1f\n", k, one->readout[34] - cur->state[k][34],
                           one->readout[28] - cur->state[k][28], one->readout[18] - cur->state[k][18],
                           s1[0], s1[1], s1[2], s1[3], one->tyre[0].fx, one->tyre[1].fx,
                           one->tyre[2].fx, one->tyre[3].fx);
                }
            }
            car_slow_update(one, 1.0 / 36.0);
            add_states(st, one, tick);
            uint32_t e = (uint32_t)(uintptr_t)FUN_0049b200();
            diff_stat_add(&slow[S_FUEL], tick, getd(e + 0x60), one->engine.fuel);
            diff_stat_add(&slow[S_PF], tick, getf(e + 0x80), one->engine.power_fraction);
            diff_stat_add(&slow[S_OIL], tick, getf(e + 0x44), one->engine.oil_temp);
            diff_stat_add(&slow[S_WATER], tick, getf(e + 0x50), one->engine.water_temp);
            for (int w = 0; w < CAR_WHEELS; w++) {
                for (int k = 0; k < 3; k++) {
                    diff_stat_add(&slow[S_TREAD], tick, getf(TYRE(w) + 0x60 + 4u * (uint32_t)k),
                                  one->tyre[w].t_tread[k]);
                    diff_stat_add(&slow[S_CARCASS], tick,
                                  getf(TYRE(w) + 0x6c + 4u * (uint32_t)k),
                                  one->tyre[w].t_carcass[k]);
                }
                diff_stat_add(&slow[S_KZ], tick, getf(TYRE(w) + 0x80), one->tyre[w].kz);
                diff_stat_add(&slow[S_GRIP], tick, getf(TYRE(w) + 0x54), one->tyre[w].grip);
            }
            if (verbose == -tick) {
                uint32_t e = (uint32_t)(uintptr_t)FUN_0049b200();
                printf("   engine: gross power %.1f/%.1f friction %.1f/%.1f rpm %.2f/%.2f\n",
                       getf(e + 0x34), one->engine.gross_power, getf(e + 0x38),
                       one->engine.friction_power, getf(e + 0x24), one->engine.rpm);
                for (int w = 0; w < CAR_WHEELS; w++) {
                    uint32_t b = TYRE(w);
                    const TyreState *t = &one->tyre[w];
                    printf("   tyre %d: fx %.2f/%.2f fy %.2f/%.2f slip_v %.4f/%.4f -vy %.4f/%.4f "
                           "1-g %.5f/%.5f pslide %.1f/%.1f kind %d/%d\n", w, getf(b + 0xb0), t->fx,
                           getf(b + 0xb4), t->fy, getf(b + 0xc0), t->slip_v, getf(b + 0xbc),
                           t->neg_vy, getf(b + 0xb8), t->one_minus_g, getf(b + 0xa8), t->p_slide,
                           geti(b + 0x98), t->kind);
                }
            }
            if (verbose && (tick % verbose) == 0) {
                int multi = 0;
                for (int sidx = 1; sidx <= 2 * STEPS; sidx++)
                    for (int i = 0; i < cur->stage[sidx].ncontacts; i++)
                        for (int j = 0; j < i; j++)
                            multi += cur->stage[sidx].c[i].wheel == cur->stage[sidx].c[j].wheel;
                printf("  multi %d\n", multi);
                printf("  d: vx %.2e eng %.2e LF %.2e RF %.2e LR %.2e RR %.2e trLF %.2e | gear %d in thr %.3f brk %.3f cl %.3f st %.4f\n",
                       one->readout[1] - STATE[1], one->readout[34] - STATE[34], one->readout[18] - STATE[18],
                       one->readout[24] - STATE[24], one->readout[28] - STATE[28], one->readout[32] - STATE[32],
                       one->readout[13] - STATE[13], geti(0x55d2ec), cur->in[7][2], cur->in[7][3], cur->in[7][4], cur->in[7][0]);
                printf("tick %d: orig v %.3f %.3f %.3f eng %.2f LR %.3f | one %.3f %.3f %.3f eng "
                       "%.2f LR %.3f  contacts %d\n", tick, STATE[1], STATE[3], STATE[5],
                       STATE[34], STATE[28], one->readout[1], one->readout[3], one->readout[5],
                       one->readout[34], one->readout[28], cur->stage[1].ncontacts);
            }
        }

        /* 4. the clean track surface, one tick from the original's imported state */
        if (tracked && tick > 0) {
            tracked->air_speed = vair;
            r4.rec = cur;
            r4.eval = 1;
            for (int k = 0; k < STEPS; k++)
                car_physics_step(tracked, cur->in[k], 1.0 / 288.0);
            car_slow_update(tracked, 1.0 / 36.0);
            add_states(st_track, tracked, tick);
        }

        /* 2. physics-only run from the window start */
        if (tick >= window) {
            r2.rec = cur;
            r2.eval = 1;
            phys->air_speed = vair;
            for (int k = 0; k < STEPS; k++)
                car_physics_step(phys, cur->in[k], 1.0 / 288.0);
            car_slow_update(phys, 1.0 / 36.0);
            Growth g = growth_of(phys, tick - window + 1);
            growth_max(&acc_phys, &g);
            if (report_tick(tick - window + 1) && nphys < 16)
                gphys[nphys++] = acc_phys;
        }

        /* 3. full run with its own controls */
        {
            static const ControlsGates gates = {true, true, false};
            ControlsInput in = controls_input(&sc);
            r3.rec = cur;
            r3.eval = 1;
            car_controls_tick(full, &in, &gates, STEPS, 1.0 / 36.0);
            full->air_speed = vair; /* the same air speed as the original (not its own |v|) */
            for (int k = 0; k < STEPS; k++) {
                car_substep(full, 1.0 / 288.0);
                for (int i = 0; i < 6; i++)
                    diff_stat_add(&slow[S_INPUT], tick * 8 + k, cur->in[k][i], full->in[i]);
            }
            car_slow_update(full, 1.0 / 36.0);
            gear_mismatch += full->controls.gear != geti(0x55d2ec);
            Growth g = growth_of(full, tick + 1);
            growth_max(&acc_full, &g);
            if (report_tick(tick + 1) && nfull < 16)
                gfull[nfull++] = acc_full;
        }
    }

    printf("original after %d ticks: pos %.2f %.2f %.3f  v %.2f %.2f %.2f  engine %.1f rad/s  "
           "gear %d\n", ticks, STATE[0], STATE[2], STATE[4], STATE[1], STATE[3], STATE[5],
           STATE[34], geti(0x55d2ec));
    printf("contacts recorded %ld (multiple per wheel/stage %ld, car body parts %ld, outside the "
           "player stages %ld, dropped %ld)\n", contacts, g_multi, g_parts, g_stray, g_dropped);
    printf("collision wrench from the pose object: max |component| %g\n", ext_max);
    printf("1. one-tick error (state imported each tick, %d ticks):\n", ticks - 1);
    int bad = diff_stat_report(st, CAR_STATES);
    printf(" slow models after the tick:\n");
    bad += diff_stat_report(slow, S_NSLOW - 1);
    if (tracked) {
        printf("4. clean track surface, state imported each tick (%d ticks):\n", ticks - 1);
        bad += diff_stat_report(st_track, CAR_STATES);
    }
    printf("2. physics-only run from tick %d (original input cells, own state):\n", window);
    print_growth("physics-only", gphys, nphys);
    printf("3. full run from the placement (own controls, %d ticks with a different gear; "
           "input cells vs original below):\n", gear_mismatch);
    diff_stat_report(&slow[S_INPUT], 1);
    print_growth("full", gfull, nfull);
    printf("diff car: %s\n", bad ? "FAIL" : "ok");
    track_free(track);
    return bad ? 1 : 0;
}
