#include "race/sim.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* The original: 36 Hz tick (FUN_00452480), 8 sub-steps (FUN_004a12e0: round(288 / rate)). */
#define CLASSIC_TICK_HZ 36
#define CLASSIC_STEPS 8
#define MIN_STEP_HZ 288

RaceSimConfig race_sim_classic(void)
{
    RaceSimConfig c = {0};
    c.profile = RACE_PROFILE_CLASSIC;
    c.tick_hz = CLASSIC_TICK_HZ;
    c.steps_per_tick = CLASSIC_STEPS;
    c.slow_hz = CLASSIC_TICK_HZ;
    return c;
}

RaceSimConfig race_sim_extended(int tick_hz, int step_hz)
{
    RaceSimConfig c = {0};
    c.profile = RACE_PROFILE_EXTENDED;
    c.tick_hz = tick_hz;
    c.steps_per_tick = tick_hz > 0 ? (step_hz + tick_hz / 2) / tick_hz : 0;
    if (c.steps_per_tick < 1)
        c.steps_per_tick = 1;
    c.slow_hz = CLASSIC_TICK_HZ;
    c.options = race_options_extended();
    return c;
}

static bool fail(char *err, size_t len, const char *msg)
{
    if (err && len)
        snprintf(err, len, "%s", msg);
    return false;
}

bool race_sim_config_check(const RaceSimConfig *c, char *err, size_t len)
{
    if (c->profile == RACE_PROFILE_CLASSIC) {
        static const RaceModelOptions none;
        if (c->tick_hz != CLASSIC_TICK_HZ || c->steps_per_tick != CLASSIC_STEPS ||
            c->slow_hz != CLASSIC_TICK_HZ || memcmp(&c->options, &none, sizeof none) != 0)
            return fail(err, len, "classic profile must use 36 Hz, 8 steps, no model options");
        return true;
    }
    if (c->profile != RACE_PROFILE_EXTENDED)
        return fail(err, len, "unknown profile");
    if (c->tick_hz < CLASSIC_TICK_HZ)
        return fail(err, len, "tick rate must be at least 36 Hz");
    if (c->steps_per_tick < 1 || (long)c->tick_hz * c->steps_per_tick < MIN_STEP_HZ)
        return fail(err, len, "physics step rate must be at least 288 Hz");
    if (c->slow_hz < 1 || c->slow_hz > c->tick_hz)
        return fail(err, len, "slow-model rate must be between 1 Hz and the tick rate");
    return true;
}

bool race_sim_init(RaceSim *sim, const RaceSimConfig *cfg, const CarInit *init)
{
    char err[128];
    memset(sim, 0, sizeof *sim);
    if (!race_sim_config_check(cfg, err, sizeof err)) {
        fprintf(stderr, "sim: %s\n", err);
        return false;
    }
    sim->cfg = *cfg;
    sim->car = malloc(car_size());
    if (!sim->car) {
        fprintf(stderr, "sim: out of memory\n");
        return false;
    }
    CarInit ci = *init;
    ci.options = cfg->options;
    if (!car_init(sim->car, &ci)) {
        race_sim_free(sim);
        return false;
    }
    car_view(sim->car, &sim->cur);
    sim->prev = sim->cur;
    return true;
}

void race_sim_free(RaceSim *sim)
{
    free(sim->car);
    sim->car = NULL;
}

double race_sim_tick_dt(const RaceSim *sim) { return 1.0 / sim->cfg.tick_hz; }

double race_sim_time(const RaceSim *sim) { return (double)sim->ticks / sim->cfg.tick_hz; }

void race_sim_tick(RaceSim *sim, const ControlsInput *in, const ControlsGates *gates)
{
    const RaceSimConfig *c = &sim->cfg;
    double tick_dt = 1.0 / c->tick_hz;
    double dt = 1.0 / ((double)c->tick_hz * c->steps_per_tick);
    car_controls_tick(sim->car, in, gates, c->steps_per_tick, tick_dt);
    for (int i = 0; i < c->steps_per_tick; i++)
        car_substep(sim->car, dt);
    sim->ticks++;
    /* Slow models: floor(ticks · slow_hz / tick_hz) runs so far; exactly one per tick in
     * classic (the original runs FUN_004a4230/FUN_004a2420 at the end of every tick). */
    long due = (long)((long long)sim->ticks * c->slow_hz / c->tick_hz);
    while (sim->slow_runs < due) {
        car_slow_update(sim->car, 1.0 / c->slow_hz);
        sim->slow_runs++;
    }
    car_damage_update(sim->car, c->tick_hz); /* FUN_0044fac0 */
    sim->prev = sim->cur;
    car_view(sim->car, &sim->cur);
}

int race_sim_advance(RaceSim *sim, double wall_dt, int max_ticks, const ControlsInput *in,
                     const ControlsGates *gates)
{
    double tick_dt = race_sim_tick_dt(sim);
    int n = 0;
    sim->accum += wall_dt > 0.0 ? wall_dt : 0.0;
    while (sim->accum >= tick_dt && n < max_ticks) {
        race_sim_tick(sim, in, gates);
        sim->accum -= tick_dt;
        n++;
    }
    if (sim->accum >= tick_dt) /* dropped backlog */
        sim->accum = fmod(sim->accum, tick_dt);
    return n;
}

double race_sim_alpha(const RaceSim *sim) { return sim->accum * sim->cfg.tick_hz; }

static double lerp(double a, double b, double t) { return a + (b - a) * t; }

static RV3 lerp3(RV3 a, RV3 b, double t)
{
    return rv3(lerp(a.x, b.x, t), lerp(a.y, b.y, t), lerp(a.z, b.z, t));
}

/* Angle interpolation along the shorter way (wheel spin angles wrap). */
static double lerp_angle(double a, double b, double t)
{
    double d = remainder(b - a, 2.0 * R_PI);
    return a + d * t;
}

void race_sim_view(const RaceSim *sim, double alpha, CarView *out)
{
    const CarView *a = &sim->prev, *b = &sim->cur;
    double t = alpha < 0.0 ? 0.0 : alpha > 1.0 ? 1.0 : alpha;
    *out = *b;
    out->pos = lerp3(a->pos, b->pos, t);
    out->vel = lerp3(a->vel, b->vel, t);
    /* normalised lerp, taking the shorter arc */
    RQuat qa = a->rot, qb = b->rot;
    double dot = qa.x * qb.x + qa.y * qb.y + qa.z * qb.z + qa.w * qb.w;
    double s = dot < 0.0 ? -1.0 : 1.0;
    RQuat q = {lerp(qa.x, s * qb.x, t), lerp(qa.y, s * qb.y, t), lerp(qa.z, s * qb.z, t),
               lerp(qa.w, s * qb.w, t)};
    double n = sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (n > 0.0) {
        q.x /= n;
        q.y /= n;
        q.z /= n;
        q.w /= n;
    }
    out->rot = q;
    for (int i = 0; i < CAR_WHEELS; i++) {
        out->wheel_pos[i] = lerp3(a->wheel_pos[i], b->wheel_pos[i], t);
        out->wheel_spin[i] = lerp_angle(a->wheel_spin[i], b->wheel_spin[i], t);
        out->travel[i] = lerp(a->travel[i], b->travel[i], t);
    }
    for (int i = 0; i < 2; i++)
        out->wheel_steer[i] = lerp(a->wheel_steer[i], b->wheel_steer[i], t);
    out->rpm = lerp(a->rpm, b->rpm, t);
    out->speed = lerp(a->speed, b->speed, t);
    out->steer_torque = lerp(a->steer_torque, b->steer_torque, t);
}
