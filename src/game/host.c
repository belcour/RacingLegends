/* game/host: AI session server (see host.h). */
#include "game/host.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Default field: every 1967 car, the player's Lotus last. */
static const int default_types[] = {4, 0, 3, 1, 2, 6, 5};
#define NDEFAULT_TYPES ((int)(sizeof default_types / sizeof *default_types))
#define AI_LANE 9.0              /* m: reference lane of the speed plan */
#define RESET_CLEAR_BEHIND 120.0 /* m: no car this close behind a re-placement spot */
#define RESET_CLEAR_AHEAD 30.0
#define RESET_REPEAT 6           /* samples flagged NET_CAR_RESET after a re-placement */

GameHostConfig game_host_defaults(void)
{
    GameHostConfig c;
    memset(&c, 0, sizeof c);
    c.nai = 5;
    c.first_id = 1;
    c.first_stall = 0;
    c.sim = race_sim_classic();
    c.start_time = 5.0;
    c.skill_lo = 0.86;
    c.skill_hi = 0.93;
    c.sample_every = 1;
    c.seed = 1;
    return c;
}

static void host_collide(void *user, RaceWorld *rw, int stage, double dt)
{
    GameHost *h = user;
    game_remotes_pre(&h->humans, stage, dt);
    collide_race_step(&h->link, rw, stage, dt);
    game_remotes_post(&h->humans, stage, dt);
}

static int32_t session_tick(double t) { return (int32_t)floor(t * REMOTE_TICK_HZ + 1e-6); }

bool game_host_init(GameHost *h, const GameHostConfig *cfg, NetTransport net)
{
    memset(h, 0, sizeof *h);
    h->cfg = *cfg;
    h->net = net;
    if (h->cfg.sample_every < 1)
        h->cfg.sample_every = 1;
    if (h->cfg.nai > GAME_MAX_CARS - h->cfg.first_id)
        h->cfg.nai = GAME_MAX_CARS - h->cfg.first_id;
    const Track *t = cfg->track;
    if (!t || !ai_plan_build(&h->plan, t, AI_LANE))
        return false;
    track_surface_init(&h->surface, t);
    track_locator_init(&h->locator, t);
    track_collide_geom_init(&h->geom, t);
    h->cw = malloc(collide_world_size());
    if (!h->cw) {
        ai_plan_free(&h->plan);
        return false;
    }
    collide_world_init(h->cw, track_collide_geom, &h->geom);

    RaceWorldConfig wc;
    memset(&wc, 0, sizeof wc);
    wc.sim = cfg->sim;
    wc.track_length = track_length(t);
    wc.locate = track_world_locate;
    wc.locate_user = &h->locator;
    wc.collide = host_collide;
    wc.collide_user = h;
    if (!race_world_init(&h->world, &wc)) {
        game_host_free(h);
        return false;
    }
    uint32_t rng = cfg->seed ? cfg->seed : 1;
    for (int i = 0; i < h->cfg.nai; i++) {
        double dl = 0.0, dt = AI_LANE, heading = 0.0;
        if (!track_grid_stall(cfg->track_name, cfg->first_stall + i, &dl, &dt)) {
            dl = track_length(t) - 10.0 * (cfg->first_stall + i); /* no grid: a column */
            dt = AI_LANE;
        }
        RV3 pos;
        if (!track_place(t, dl, dt, &pos, &heading)) {
            game_host_free(h);
            return false;
        }
        CarInit *ci = &h->init[i];
        memset(ci, 0, sizeof *ci);
        ci->type = cfg->types ? cfg->types[i] : default_types[i % NDEFAULT_TYPES];
        ci->level = 0;
        ci->position = pos;
        ci->yaw = heading;
        ci->surface = track_surface(&h->surface);
        ci->non_player = true;
        ci->seed = (int32_t)(rng = rng * 1103515245u + 12345u);
        ai_controls_config(&ci->controls);
        if (race_world_add_car(&h->world, ci) != i) {
            fprintf(stderr, "host: cannot build AI car %d (type %d)\n", i, ci->type);
            game_host_free(h);
            return false;
        }
        double f = h->cfg.nai > 1 ? (double)i / (h->cfg.nai - 1) : 0.0;
        AiConfig ac;
        ac.skill = cfg->skill_hi + (cfg->skill_lo - cfg->skill_hi) * f;
        ac.lane = AI_LANE; /* one racing line; traffic rules handle the rest */
        ac.start_time = cfg->start_time;
        ai_init(&h->ai[i], &ac);
    }
    h->world.player = -1; /* nobody here is the local player: every car gets the AI rules */
    if (!collide_race_attach(&h->link, h->cw, h->world.car, h->world.ncars, -1)) {
        game_host_free(h);
        return false;
    }
    game_remotes_init(&h->humans, h->cw, t, false);
    return true;
}

void game_host_free(GameHost *h)
{
    race_world_free(&h->world);
    free(h->cw);
    h->cw = NULL;
    ai_plan_free(&h->plan);
}

/* Put AI car i back on its lane where it is (the original's server re-places wrecked AI cars;
 * TODO(verify) how). The collision hooks of the car survive car_init. */
static void reset_car(GameHost *h, int i)
{
    Car *car = h->world.car[i];
    AiDriver *d = &h->ai[i];
    double lo, hi, heading;
    ai_plan_road(&h->plan, d->dlong, &lo, &hi);
    double lane = r_clamp(d->cfg.lane, lo + 1.5, hi - 1.5);
    RV3 pos;
    if (!track_place(h->cfg.track, d->dlong, lane, &pos, &heading))
        return;
    fprintf(stderr, "host: AI car %d (%s) re-placed at %.0f m after %s\n", i,
            car_dir_names[car->type], d->dlong,
            d->off_time > 0.0 ? "leaving the road" : d->slow_time > 0.0 ? "being stuck" : "a crash");
    RaceSurface surface = car->surface;
    CarExternalFn ext = car->external;
    void *ext_user = car->external_user;
    CarWheelForceFn wf = car->wheel_force;
    void *wf_user = car->wheel_force_user;
    CarInit ci = h->init[i];
    ci.position = pos;
    ci.yaw = heading;
    ci.options = h->world.cfg.sim.options;
    if (!car_init(car, &ci))
        return;
    car->surface = surface;
    car->external = ext;
    car->external_user = ext_user;
    car->wheel_force = wf;
    car->wheel_force_user = wf_user;
    car_view(car, &h->world.cur[i]);
    h->world.prev[i] = h->world.cur[i];
    d->dlat = lane;
    ai_restart(d, 1.0);
    h->reset_flag[i] = RESET_REPEAT; /* repeated: a lost sample must not look like a jump */
    h->resets++;
}

/* A car re-placed at rest must not land in front of traffic: wait until nobody is within
 * RESET_CLEAR_BEHIND metres behind (or RESET_CLEAR_AHEAD ahead of) the spot. */
static bool road_clear(const GameHost *h, int i)
{
    double len = h->plan.length, at = h->ai[i].dlong;
    for (int j = 0; j < h->world.ncars + h->humans.n; j++) {
        double dl;
        if (j < h->world.ncars) {
            if (j == i)
                continue;
            dl = h->ai[j].dlong;
        } else {
            const GameRemote *r = &h->humans.car[j - h->world.ncars];
            if (!r->used || !r->tr.valid)
                continue;
            dl = r->dlong;
        }
        double g = fmod(dl - at + 1.5 * len, len) - 0.5 * len; /* (−len/2, len/2] */
        if (g > -RESET_CLEAR_BEHIND && g < RESET_CLEAR_AHEAD)
            return false;
    }
    return true;
}

void game_host_tick(GameHost *h)
{
    double now = h->time;
    uint8_t buf[NET_MAX_PACKET];
    size_t len;
    while ((len = net_recv(&h->net, buf, sizeof buf, now)) > 0) {
        NetCar m;
        if (net_car_decode(buf, len, &m) && m.id < h->cfg.first_id)
            game_remotes_receive(&h->humans, &m);
    }
    double tick_dt = 1.0 / h->world.cfg.sim.tick_hz;
    game_remotes_update(&h->humans, now * REMOTE_TICK_HZ, tick_dt, &h->world);

    int n = h->world.ncars;
    AiTraffic traffic[2 * GAME_MAX_CARS];
    ControlsInput in[GAME_MAX_CARS];
    const ControlsInput *inp[WORLD_MAX_CARS] = {NULL};
    for (int i = 0; i < n; i++) {
        int nt = 0;
        for (int j = 0; j < n; j++)
            if (j != i)
                traffic[nt++] = (AiTraffic){h->ai[j].dlong, h->ai[j].dlat, car_speed(h->world.car[j])};
        for (int j = 0; j < h->humans.n; j++)
            if (h->humans.car[j].used && h->humans.car[j].tr.valid)
                traffic[nt++] = (AiTraffic){h->humans.car[j].dlong, h->humans.car[j].dlat,
                                            h->humans.car[j].speed};
        ai_drive(&h->ai[i], h->world.car[i], h->cfg.track, &h->plan, traffic, nt, tick_dt, &in[i]);
        inp[i] = &in[i];
    }
    for (int i = 0; i < n; i++)
        if (h->ai[i].want_reset && road_clear(h, i))
            reset_car(h, i);
    ControlsGates gates = {true, true, false};
    race_world_tick(&h->world, inp, &gates);
    game_remotes_end_tick(&h->humans);
    h->time += tick_dt;

    if (h->world.ticks % h->cfg.sample_every == 0) {
        int32_t tick = session_tick(h->time);
        for (int i = 0; i < n; i++) {
            NetCar m;
            game_car_message(h->world.car[i], h->cfg.first_id + i, tick,
                             h->reset_flag[i] > 0 ? NET_CAR_RESET : 0, &m);
            len = net_car_encode(&m, buf, sizeof buf);
            if (len && net_send(&h->net, buf, len, h->time) && h->reset_flag[i] > 0)
                h->reset_flag[i]--;
        }
    }
}

int game_host_advance(GameHost *h, double wall_dt, int max_ticks)
{
    double tick_dt = 1.0 / h->world.cfg.sim.tick_hz;
    int n = 0;
    h->accum += wall_dt > 0.0 ? wall_dt : 0.0;
    while (h->accum >= tick_dt && n < max_ticks) {
        game_host_tick(h);
        h->accum -= tick_dt;
        n++;
    }
    if (h->accum >= tick_dt)
        h->accum = fmod(h->accum, tick_dt);
    return n;
}
