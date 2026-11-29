/* race/world: multi-car tick, running order, slipstream (see world.h). */
#include "race/world.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---- slipstream ---------------------------------------------------------------------------- */

#define SLIP_RANGE 64.5          /* 0x53ae5c: stop walking the running order here */
#define SLIP_WIDTH 1.9035        /* lateral half-width of the wake */
#define SLIP_NEAR 2.15           /* the wake starts 2.15 m behind the lead */
#define SLIP_CORE 4.3            /* full longitudinal factor from here */
#define SLIP_LEN_K 0.0037160495  /* wake length growth per (m/s)² */
#define SLIP_AHEAD_MAX 1.2
#define SLIP_AHEAD_K 0.15625
#define SLIP_BEHIND_MAX 0.15
#define SLIP_BEHIND_SCALE 0.125
#define SLIP_BEHIND_K 0.078125

/* 0x464140: b − a, plus the track length while negative (no upper wrap). */
static double fwd_gap(double a, double b, double length)
{
    double d = b - a;
    if (length > 0.0)
        while (d < 0.0)
            d += length;
    return d;
}

/* Wake strength at gap g and lateral distance lat behind a car at speed v (FUN_004aaf60 /
 * FUN_004ab090 without the accumulator limits); false when outside the wake. */
static bool wake(double v, double g, double lat, double *s)
{
    double lw = v * v * SLIP_LEN_K + SLIP_CORE;
    if (!(SLIP_NEAR <= g && g <= lw && lat <= SLIP_WIDTH))
        return false;
    double f;
    if (SLIP_CORE <= g) /* discontinuous at g = Lw (the original's shape) */
        f = (lw * lw - (g - SLIP_CORE) * (g - SLIP_CORE)) / (lw * lw);
    else
        f = (g - SLIP_NEAR) * (double)0.46511626f;
    /* (3.6233122 − lat²)·0.27599058 = 1 − (lat/1.9035)² */
    *s = (3.6233122 - lat * lat) * 0.27599058 * f;
    return true;
}

double world_slipstream(const SlipCar *cars, const int *ring, int n, int self, double length,
                        SlipOut *out)
{
    SlipOut o = {0, 0, 0, 0};
    const SlipCar *me = &cars[ring[self]];
    /* FUN_004aadb0: cars ahead (next links) */
    for (int k = 1; k < n; k++) {
        const SlipCar *c = &cars[ring[(self + k) % n]];
        double g = fwd_gap(me->dlong, c->dlong, length);
        if (!(g < SLIP_RANGE))
            break;
        double lat = fabs(me->dlat - c->dlat);
        if (!(lat < SLIP_WIDTH) || !(o.s_ahead < SLIP_AHEAD_MAX))
            continue;
        double s;
        if (!wake(c->vair, g, lat, &s)) /* FUN_004aaf60: the lead's air speed */
            continue;
        if (s > SLIP_AHEAD_MAX - o.s_ahead)
            s = SLIP_AHEAD_MAX - o.s_ahead;
        o.s_ahead += s;
        o.dv_ahead += c->vair * s * SLIP_AHEAD_K;
    }
    /* cars behind (prev links) */
    for (int k = 1; k < n; k++) {
        const SlipCar *c = &cars[ring[((self - k) % n + n) % n]];
        double g = fwd_gap(c->dlong, me->dlong, length);
        if (!(g < SLIP_RANGE))
            break;
        double lat = fabs(me->dlat - c->dlat);
        if (!(lat < SLIP_WIDTH) || !(o.s_behind < SLIP_BEHIND_MAX))
            continue;
        double s; /* FUN_004ab090: our own air speed; compares the speed sum with 0.15 (quirk) */
        if (!wake(me->vair, g, lat, &s) || !(o.dv_behind < SLIP_BEHIND_MAX))
            continue;
        s *= SLIP_BEHIND_SCALE;
        if (s > SLIP_BEHIND_MAX - o.s_behind)
            s = SLIP_BEHIND_MAX - o.s_behind;
        o.s_behind += s;
        o.dv_behind += me->vair * s * SLIP_BEHIND_K;
    }
    if (out)
        *out = o;
    return o.dv_behind + o.dv_ahead;
}

/* ---- world --------------------------------------------------------------------------------- */

bool race_world_init(RaceWorld *w, const RaceWorldConfig *cfg)
{
    char err[128];
    memset(w, 0, sizeof *w);
    if (!race_sim_config_check(&cfg->sim, err, sizeof err)) {
        fprintf(stderr, "world: %s\n", err);
        return false;
    }
    w->cfg = *cfg;
    if (cfg->sim.profile == RACE_PROFILE_CLASSIC)
        w->cfg.slipstream_all = false;
    w->player = -1;
    return true;
}

void race_world_free(RaceWorld *w)
{
    for (int i = 0; i < w->ncars; i++) {
        free(w->car[i]);
        w->car[i] = NULL;
    }
    w->ncars = 0;
}

static void locate(RaceWorld *w, int i)
{
    const Car *c = w->car[i];
    RV3 p = c->mb.body[CAR_B_CHASSIS].pos;
    double dl, dt;
    if (!w->cfg.locate) {
        w->info[i].dlong = p.x;
        w->info[i].dlat = p.y;
    } else if (w->cfg.locate(w->cfg.locate_user, p, &dl, &dt)) {
        w->info[i].dlong = dl;
        w->info[i].dlat = dt;
    }
}

int race_world_add_car(RaceWorld *w, const CarInit *init)
{
    if (w->ncars >= WORLD_MAX_CARS) {
        fprintf(stderr, "world: too many cars\n");
        return -1;
    }
    Car *c = malloc(car_size());
    if (!c) {
        fprintf(stderr, "world: out of memory\n");
        return -1;
    }
    CarInit ci = *init;
    ci.options = w->cfg.sim.options;
    if (!car_init(c, &ci)) {
        free(c);
        return -1;
    }
    int i = w->ncars++;
    w->car[i] = c;
    if (w->player < 0 && !init->non_player)
        w->player = i;
    locate(w, i);
    w->info[i].vair = 0.0;
    /* FUN_0046bc90 links a new car into the running order; keep the ring sorted */
    int k = i;
    while (k > 0 && w->info[w->order[k - 1]].dlong > w->info[i].dlong) {
        w->order[k] = w->order[k - 1];
        k--;
    }
    w->order[k] = i;
    car_view(c, &w->cur[i]);
    w->prev[i] = w->cur[i];
    return i;
}

double race_world_time(const RaceWorld *w) { return (double)w->ticks / w->cfg.sim.tick_hz; }

static int ring_pos(const RaceWorld *w, int car)
{
    for (int k = 0; k < w->ncars; k++)
        if (w->order[k] == car)
            return k;
    return 0;
}

/* Slipstream of car i with the extra (remote) cars in the running order: own cars as stored,
 * extras after them, the ring sorted by distance (ties: insertion order). */
static double slip_with_extras(const RaceWorld *w, int i)
{
    SlipCar sc[2 * WORLD_MAX_CARS];
    int ring[2 * WORLD_MAX_CARS], n = 0;
    for (int j = 0; j < w->ncars; j++)
        sc[n++] = (SlipCar){w->info[j].dlong, w->info[j].dlat, w->info[j].vair};
    for (int j = 0; j < w->nextra && n < 2 * WORLD_MAX_CARS; j++)
        sc[n++] = (SlipCar){w->extra[j].dlong, w->extra[j].dlat, w->extra[j].vair};
    int self = 0;
    for (int k = 0; k < n; k++) {
        int m = k;
        while (m > 0 && sc[ring[m - 1]].dlong > sc[k].dlong) {
            ring[m] = ring[m - 1];
            m--;
        }
        ring[m] = k;
    }
    for (int k = 0; k < n; k++)
        if (ring[k] == i)
            self = k;
    return world_slipstream(sc, ring, n, self, w->cfg.track_length, NULL);
}

/* FUN_0046bed0 for every car (index order): track position, air speed, slipstream. */
static void per_car_update(RaceWorld *w)
{
    SlipCar sc[WORLD_MAX_CARS];
    for (int i = 0; i < w->ncars; i++) {
        locate(w, i);
        double v = car_speed(w->car[i]);
        w->info[i].vair = v;
        double dv = 0.0;
        if ((i == w->player || w->cfg.slipstream_all) && w->nextra > 0) {
            dv = slip_with_extras(w, i);
        } else if (i == w->player || w->cfg.slipstream_all) {
            for (int j = 0; j < w->ncars; j++)
                sc[j] = (SlipCar){w->info[j].dlong, w->info[j].dlat, w->info[j].vair};
            dv = world_slipstream(sc, w->order, w->ncars, ring_pos(w, i), w->cfg.track_length,
                                  NULL);
            w->info[i].vair = fmax(v - dv, 0.0);
        }
        w->info[i].tow_dv = dv;
        w->car[i]->slipstream_dv = dv; /* car_controls_tick: Vair = max(|v| − dv, 0) */
    }
}

/* Insertion sort by distance, starting from the previous order (the original sorts its ring
 * incrementally; ties keep their order). */
static void sort_order(RaceWorld *w)
{
    for (int k = 1; k < w->ncars; k++) {
        int c = w->order[k], m = k;
        while (m > 0 && w->info[w->order[m - 1]].dlong > w->info[c].dlong) {
            w->order[m] = w->order[m - 1];
            m--;
        }
        w->order[m] = c;
    }
}

void race_world_tick(RaceWorld *w, const ControlsInput *const in[], const ControlsGates *gates)
{
    const RaceSimConfig *c = &w->cfg.sim;
    int n = w->ncars;
    double tick_dt = 1.0 / c->tick_hz;
    double dt = 1.0 / ((double)c->tick_hz * c->steps_per_tick);

    per_car_update(w);
    sort_order(w);
    for (int i = 0; i < n; i++)
        car_controls_tick(w->car[i], in ? in[i] : NULL, gates, c->steps_per_tick, tick_dt);

    for (int s = 0; s < c->steps_per_tick; s++) {
        for (int i = 0; i < n; i++) {
            double cin[CTL_INPUTS];
            car_step_controls(w->car[i], dt, cin);
            car_step_begin(w->car[i], cin, dt);
        }
        if (w->cfg.collide)
            w->cfg.collide(w->cfg.collide_user, w, 0, dt);
        for (int i = 0; i < n; i++)
            car_step_forces(w->car[i]);
        for (int i = 0; i < n; i++)
            car_step_correct(w->car[i]);
        if (w->cfg.collide)
            w->cfg.collide(w->cfg.collide_user, w, 1, dt);
        for (int i = 0; i < n; i++)
            car_step_forces(w->car[i]);
        for (int i = 0; i < n; i++)
            car_step_commit(w->car[i]);
    }
    w->ticks++;
    long due = (long)((long long)w->ticks * c->slow_hz / c->tick_hz);
    while (w->slow_runs < due) {
        for (int i = 0; i < n; i++)
            car_slow_update(w->car[i], 1.0 / c->slow_hz);
        w->slow_runs++;
    }
    for (int i = 0; i < n; i++) {
        car_damage_update(w->car[i], c->tick_hz);
        w->prev[i] = w->cur[i];
        car_view(w->car[i], &w->cur[i]);
    }
}

int race_world_advance(RaceWorld *w, double wall_dt, int max_ticks,
                       const ControlsInput *const in[], const ControlsGates *gates)
{
    double tick_dt = 1.0 / w->cfg.sim.tick_hz;
    int n = 0;
    w->accum += wall_dt > 0.0 ? wall_dt : 0.0;
    while (w->accum >= tick_dt && n < max_ticks) {
        race_world_tick(w, in, gates);
        w->accum -= tick_dt;
        n++;
    }
    if (w->accum >= tick_dt)
        w->accum = fmod(w->accum, tick_dt); /* dropped backlog */
    return n;
}

double race_world_alpha(const RaceWorld *w) { return w->accum * w->cfg.sim.tick_hz; }

void race_world_view(const RaceWorld *w, int car, double alpha, CarView *out)
{
    /* reuse race/sim's interpolation through a temporary single-car view pair */
    RaceSim tmp;
    memset(&tmp, 0, sizeof tmp);
    tmp.prev = w->prev[car];
    tmp.cur = w->cur[car];
    race_sim_view(&tmp, alpha, out);
}
