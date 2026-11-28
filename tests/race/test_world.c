/* race/world: slipstream formula against the original's reference values (gdb run of the fixed
 * FUN_004aadb0, out/notes/extraout.md), one-car world == race_sim (bit identical), a car towing
 * behind another reaches a higher speed, determinism. Flat plane; needs no game data. */
#include "race/world.h"
#include "test.h"

#include <string.h>

#define LOTUS 5

static RaceFlatGround ground = {0.0, 1};

static CarInit car_at(double x, double y, bool player)
{
    CarInit ci;
    memset(&ci, 0, sizeof ci);
    ci.type = LOTUS;
    ci.level = 3;
    ci.position = rv3(x, y, 0.0);
    ci.surface = (RaceSurface){.query = race_flat_query, .user = &ground};
    ci.seed = 0x2545f491;
    ci.controls.auto_shift = true;
    ci.non_player = !player;
    return ci;
}

static void script(double t, ControlsInput *in)
{
    memset(in, 0, sizeof *in);
    in->h_gear = -1;
    in->shift_up = t >= 0.2 && t < 0.25;
    in->throttle = t > 0.4 ? (t < 1.5 ? 0.5 : 1.0) : 0.0;
}

static void test_slipstream_formula(void)
{
    const double L = 4023.0354;
    /* self, ahead, behind */
    SlipCar cars[3] = {{100, 1.0, 50}, {104, 1.5, 55}, {97, 0.2, 40}};
    int ring[3] = {2, 0, 1};
    SlipOut o;
    double dv = world_slipstream(cars, ring, 3, 1, L, &o);
    CHECK_NEAR(o.dv_ahead, 6.88441, 2e-5);
    CHECK_NEAR(o.s_ahead, 0.801095, 2e-6);
    CHECK_NEAR(o.dv_behind, 0.158944, 2e-6);
    CHECK_NEAR(o.s_behind, 0.0406896, 2e-7);
    CHECK_NEAR(50.0 - dv, 42.956646, 2e-5);
    /* ahead in the g ≥ 4.3 branch, the car behind too close (< 2.15) */
    cars[1].dlong = 108;
    cars[2].dlong = 99.5;
    dv = world_slipstream(cars, ring, 3, 1, L, &o);
    CHECK_NEAR(o.dv_ahead, 7.547303, 2e-5);
    CHECK_NEAR(o.dv_behind, 0.0, 0.0);
    CHECK_NEAR(50.0 - dv, 42.452698, 2e-5);
    /* wrap across the start/finish line: lead at 2 m, self at L − 2 */
    SlipCar w[2] = {{L - 2.0, 0.0, 50}, {2.0, 0.0, 50}};
    int r2[2] = {1, 0};
    dv = world_slipstream(w, r2, 2, 1, L, &o);
    CHECK(o.dv_ahead > 0.0);
    /* out of range / too wide */
    w[1].dlong = 70.0;
    w[0].dlong = 0.0;
    int r3[2] = {0, 1};
    CHECK_NEAR(world_slipstream(w, r3, 2, 0, L, NULL), 0.0, 0.0);
    w[1].dlong = 6.0;
    w[1].dlat = 2.0;
    CHECK_NEAR(world_slipstream(w, r3, 2, 0, L, NULL), 0.0, 0.0);
}

/* One car: the world's tick must reproduce race_sim_tick bit for bit. */
static void test_identity(void)
{
    RaceSimConfig sc = race_sim_classic();
    RaceSim sim;
    CarInit ci = car_at(0, 0, true);
    CHECK(race_sim_init(&sim, &sc, &ci));
    RaceWorldConfig wc = {0};
    wc.sim = sc;
    RaceWorld w;
    CHECK(race_world_init(&w, &wc));
    CHECK(race_world_add_car(&w, &ci) == 0);
    for (int i = 0; i < 180; i++) {
        ControlsInput in;
        script(i / 36.0, &in);
        const ControlsInput *ins[1] = {&in};
        race_sim_tick(&sim, &in, NULL);
        race_world_tick(&w, ins, NULL);
    }
    double a[CAR_STATES], b[CAR_STATES];
    car_get_state(sim.car, a);
    car_get_state(w.car[0], b);
    CHECK(memcmp(a, b, sizeof a) == 0);
    CHECK(sim.car->engine.fuel == w.car[0]->engine.fuel);
    race_sim_free(&sim);
    race_world_free(&w);
}

/* Give a car speed v along +x (chassis velocity and rolling wheels), in neutral. */
static void launch(Car *c, double v)
{
    static const int spin_rate[4] = {18, 24, 28, 32}; /* LF, RF, LR, RR spin rates */
    double st[CAR_STATES];
    car_get_state(c, st);
    st[1] = v;
    for (int k = 0; k < 4; k++)
        st[spin_rate[k]] = v / c->tyre[k].rec->radius;
    car_set_state(c, st);
}

/* The player coasts at 60 m/s with a leader `gap` m ahead on the same line (gap ≤ 0: alone).
 * Returns the player's speed after `ticks` and its smallest Vair/|v|. */
static double tow_run(double gap, int ticks, double *min_ratio, double *state_out)
{
    RaceWorldConfig wc = {0};
    wc.sim = race_sim_classic();
    RaceWorld w;
    race_world_init(&w, &wc);
    CarInit p = car_at(0, 0, true);
    int ip = race_world_add_car(&w, &p);
    launch(w.car[ip], 60.0);
    if (gap > 0.0) {
        CarInit l = car_at(gap, 0, false);
        launch(w.car[race_world_add_car(&w, &l)], 60.0);
    }
    *min_ratio = 1.0;
    for (int i = 0; i < ticks; i++) {
        race_world_tick(&w, NULL, NULL);
        double v = car_speed(w.car[ip]);
        if (v > 20.0 && w.info[ip].vair / v < *min_ratio)
            *min_ratio = w.info[ip].vair / v;
    }
    double v = car_speed(w.car[ip]);
    if (state_out)
        car_get_state(w.car[ip], state_out);
    race_world_free(&w);
    return v;
}

static void test_tow(void)
{
    int ticks = 36 * 3;
    double r_solo, r_tow;
    double solo = tow_run(0.0, ticks, &r_solo, NULL);
    double tow = tow_run(10.0, ticks, &r_tow, NULL);
    printf("tow: after 3 s coasting from 60 m/s: solo %.3f m/s, 10 m behind a car %.3f m/s, "
           "min Vair/|v| %.3f\n", solo, tow, r_tow);
    CHECK(r_solo == 1.0);
    CHECK(r_tow < 0.9);
    CHECK(tow > solo + 0.5);
}

static void test_determinism(void)
{
    double a[CAR_STATES], b[CAR_STATES], r;
    tow_run(10.0, 72, &r, a);
    tow_run(10.0, 72, &r, b);
    CHECK(memcmp(a, b, sizeof a) == 0);
}

int main(void)
{
    test_slipstream_formula();
    test_identity();
    test_tow();
    test_determinism();
    return test_failures ? 1 : 0;
}
