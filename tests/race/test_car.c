/* race/car: the assembled Lotus on a flat plane — static rest, idle, driving, shifting, braking,
 * rate convergence (classic vs more sub-steps, with and without the second-order carry-over) and
 * the extended == classic identity. Needs no game data. */
#include "race/car.h"
#include "test.h"

#include <string.h>

#define LOTUS 5
#define TICK (1.0 / 36.0)

static RaceFlatGround ground = {0.0, 1};

static bool g_auto_shift;

static Car *new_car(RaceModelOptions opt)
{
    CarInit ci;
    memset(&ci, 0, sizeof ci);
    ci.type = LOTUS;
    ci.level = 3;
    ci.surface = (RaceSurface){race_flat_query, &ground, NULL, NULL};
    ci.options = opt;
    ci.seed = 0x2545f491;
    ci.controls.auto_shift = g_auto_shift;
    Car *c = malloc(car_size());
    if (!car_init(c, &ci)) {
        free(c);
        return NULL;
    }
    return c;
}

typedef void (*Script)(double t, ControlsInput *in);

/* One control tick with `steps` sub-steps, then the slow models (classic layout). */
static void tick(Car *c, const ControlsInput *in, int steps)
{
    static const ControlsGates gates = {true, true, false};
    car_controls_tick(c, in, &gates, steps, TICK);
    for (int k = 0; k < steps; k++)
        car_substep(c, TICK / steps);
    car_slow_update(c, TICK);
}

static void run(Car *c, double t0, double seconds, int steps, Script script)
{
    int n = (int)(seconds * 36.0 + 0.5);
    for (int i = 0; i < n; i++) {
        ControlsInput in;
        memset(&in, 0, sizeof in);
        in.h_gear = -1;
        if (script)
            script(t0 + i * TICK, &in);
        tick(c, &in, steps);
    }
}

static double gt0; /* script time origin */

/* into first, moderate throttle, a little steering */
static void script_drive(double t, ControlsInput *in)
{
    t -= gt0;
    in->shift_up = t >= 0.2 && t < 0.25;
    in->throttle = t > 0.4 ? 0.45 : 0.0;
    in->steer = t > 1.2 ? 0.08 : 0.0;
}

static void script_accelerate(double t, ControlsInput *in)
{
    t -= gt0;
    in->shift_up = (t >= 0.2 && t < 0.25) || (t >= 4.0 && t < 4.05);
    in->throttle = t > 0.4 ? (t < 1.5 ? 0.5 : 0.8) : 0.0;
}

/* auto-shift warm-up: first gear, then part throttle */
static void script_warmup(double t, ControlsInput *in)
{
    in->shift_up = t >= 0.2 && t < 0.25;
    in->throttle = t > 0.4 ? (t < 1.5 ? 0.5 : 0.6) : 0.0;
}

static void script_brake(double t, ControlsInput *in)
{
    (void)t;
    in->brake = 1.0;
}

static void test_rest_and_idle(void)
{
    Car *c = new_car((RaceModelOptions){0});
    CHECK(c != NULL);
    if (!c)
        return;
    double st[CAR_STATES], st1[CAR_STATES];
    car_get_state(c, st);
    /* static ride height: chassis origin ride + reference height above the ground */
    double want = c->setup.ride[0] * R_IN_M + c->spec->ref_height[0];
    printf("rest: z %.5f (static solution %.5f), travels %.4f %.4f %.4f %.4f (static %.4f %.4f)\n",
           st[4], want, st[13], st[19], st[25], st[29], -c->derived.static_defl[0],
           -c->derived.static_defl[2]);
    CHECK_NEAR(st[4], want, 3e-3);
    CHECK_NEAR(st[13], -c->derived.static_defl[0], 5e-3);
    CHECK_NEAR(st[25], -c->derived.static_defl[2], 5e-3);
    run(c, 0, 5.0, 8, NULL);
    car_get_state(c, st1);
    double dpos = fabs(st1[0] - st[0]) + fabs(st1[2] - st[2]) + fabs(st1[4] - st[4]);
    double v = sqrt(st1[1] * st1[1] + st1[3] * st1[3] + st1[5] * st1[5]);
    printf("rest: after 5 s idle |dpos| %.3g m, |v| %.3g m/s, rpm %.0f, gear %d\n", dpos, v,
           st1[34] * 9.5493, c->controls.gear);
    CHECK(dpos < 1e-3);
    CHECK(v < 1e-3);
    CHECK(c->controls.gear == CTL_GEAR_NEUTRAL);
    CHECK(st1[34] * 9.5493 > 1000 && st1[34] * 9.5493 < 1120); /* DFV idles near 1060 rpm */
    free(c);
}

static void test_drive_and_brake(void)
{
    Car *c = new_car((RaceModelOptions){0});
    if (!c)
        return;
    double st[CAR_STATES];
    gt0 = 0;
    run(c, 0, 1.5, 8, script_accelerate);
    CHECK(c->controls.gear == CTL_GEAR_FIRST);
    run(c, 1.5, 3.0, 8, script_accelerate);
    car_get_state(c, st);
    double v1 = st[1];
    printf("drive: t 4.5 s gear %d x %.2f vx %.2f rpm %.0f\n", c->controls.gear, st[0], st[1],
           st[34] * 9.5493);
    CHECK(c->controls.gear == CTL_GEAR_FIRST + 1); /* upshift at 4 s */
    CHECK(st[0] > 5.0);
    CHECK(v1 > 8.0);
    CHECK(fabs(st[2]) < 0.5 * st[0]);
    run(c, 4.5, 1.5, 8, script_accelerate);
    car_get_state(c, st);
    printf("drive: t 6 s gear %d x %.2f vx %.2f rpm %.0f\n", c->controls.gear, st[0], st[1],
           st[34] * 9.5493);
    CHECK(st[1] > v1);
    run(c, 6.0, 6.0, 8, script_brake);
    car_get_state(c, st);
    double v = sqrt(st[1] * st[1] + st[3] * st[3]);
    printf("brake: after 6 s |v| %.4f m/s at x %.2f\n", v, st[0]);
    CHECK(v < 0.05);
    free(c);
}

static void run_script(Car *c, int steps)
{
    gt0 = 0;
    run(c, 0, 2.0, steps, script_drive);
}

/* at speed: throttle changes and a steering input (the low-speed stiction regime and the gear
 * engagement are left out: they are stiff, dt-dependent events) */
static void script_corner(double t, ControlsInput *in)
{
    t -= gt0;
    in->throttle = t < 1.0 ? 0.6 : 0.45;
    in->steer = t > 0.3 ? 0.03 : 0.0;
}

static void run_corner(const Car *start, int steps, bool carry, double out[CAR_STATES])
{
    Car *c = malloc(car_size());
    memcpy(c, start, car_size());
    c->mb.second_order_carry = carry;
    gt0 = 8.0;
    run(c, 8.0, 2.0, steps, script_corner);
    car_get_state(c, out);
    free(c);
}

static double state_dev(const double *a, const double *b, bool rates)
{
    /* positions/velocities of the chassis, suspension and wheel spin rates */
    static const int pos[] = {0, 2, 4, 6, 7, 8, 9, 13, 19, 25, 29};
    static const int vel[] = {1, 3, 5, 10, 11, 12, 14, 18, 20, 24, 26, 28, 30, 32};
    double m = 0;
    if (!rates)
        for (size_t k = 0; k < sizeof pos / sizeof pos[0]; k++)
            m = fmax(m, fabs(a[pos[k]] - b[pos[k]]));
    else
        for (size_t k = 0; k < sizeof vel / sizeof vel[0]; k++)
            m = fmax(m, fabs(a[vel[k]] - b[vel[k]]));
    return m;
}

static void test_rates(void)
{
    double s8[CAR_STATES], s32[CAR_STATES], s32c[CAR_STATES], s128[CAR_STATES], w[CAR_STATES];
    g_auto_shift = true;
    Car *c = new_car((RaceModelOptions){0});
    g_auto_shift = false;
    if (!c)
        return;
    run(c, 0, 8.0, 8, script_warmup); /* common start */
    car_get_state(c, w);
    printf("rates: start state vx %.2f vy %.2f gear %d rpm %.0f\n", w[1], w[3], c->controls.gear,
           w[34] * 9.5493);
    run_corner(c, 8, false, s8);
    run_corner(c, 32, false, s32);
    run_corner(c, 32, true, s32c);
    run_corner(c, 128, true, s128);
    double s8c[CAR_STATES];
    run_corner(c, 8, true, s8c);
    free(c);
    printf("rates after 2 s: x %.3f vx %.3f; classic vs 4x: pos %.3g rates %.3g\n", s8[0], s8[1],
           state_dev(s8, s32, false), state_dev(s8, s32, true));
    double e_orig = state_dev(s32, s128, false), e_carry = state_dev(s32c, s128, false);
    double r_orig = state_dev(s32, s128, true), r_carry = state_dev(s32c, s128, true);
    printf("rates: 4x vs 16x reference: original carry pos %.6g rates %.6g; second-order pos "
           "%.6g rates %.6g\n", e_orig, r_orig, e_carry, r_carry);
    printf("rates: 1x vs 16x reference: original carry pos %.6g rates %.6g; second-order pos %.6g "
           "rates %.6g\n", state_dev(s8, s128, false), state_dev(s8, s128, true),
           state_dev(s8c, s128, false), state_dev(s8c, s128, true));
    CHECK(s8[1] > 2.0); /* the script actually moves the car */
    CHECK(state_dev(s8, s32, false) < 0.05);
    CHECK(state_dev(s8, s32, true) < 0.5);
    /* The carry-over removes the multibody's first-order term, but in the whole car that term is
     * small next to the other step-size effects (tyre slip floor, implicit Coulomb friction,
     * controls interpolation): measured 0.07 % better in position. Require it not to hurt. */
    CHECK(e_carry <= e_orig * 1.01);
    CHECK(e_orig < 0.01);
}

static void test_identity(void)
{
    RaceModelOptions ext = race_options_extended();
    ext.second_order_carry = false; /* every extension off */
    Car *a = new_car((RaceModelOptions){0}), *b = new_car(ext);
    if (!a || !b)
        return;
    run_script(a, 8);
    run_script(b, 8);
    double sa[CAR_STATES], sb[CAR_STATES];
    car_get_state(a, sa);
    car_get_state(b, sb);
    CHECK(memcmp(sa, sb, sizeof sa) == 0);
    /* a copied car continues identically (snapshots) */
    Car *c = malloc(car_size());
    memcpy(c, a, car_size());
    run(a, 2.0, 0.5, 8, script_drive);
    run(c, 2.0, 0.5, 8, script_drive);
    car_get_state(a, sa);
    car_get_state(c, sb);
    CHECK(memcmp(sa, sb, sizeof sa) == 0);
    free(a);
    free(b);
    free(c);
}

int main(void)
{
    test_rest_and_idle();
    test_drive_and_brake();
    test_rates();
    test_identity();
    return test_failures ? 1 : 0;
}
