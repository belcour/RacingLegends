/* game/client: the local player's side of a session (see client.h). */
#include "game/client.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void client_collide(void *user, RaceWorld *rw, int stage, double dt)
{
    GameClient *c = user;
    game_remotes_pre(&c->remotes, stage, dt);
    collide_race_step(&c->link, rw, stage, dt);
    game_remotes_post(&c->remotes, stage, dt);
}

static int32_t session_tick(double t) { return (int32_t)floor(t * REMOTE_TICK_HZ + 1e-6); }

bool game_client_init(GameClient *c, const GameClientConfig *cfg, const NetTransport *net)
{
    memset(c, 0, sizeof *c);
    c->cfg = *cfg;
    if (c->cfg.sample_every < 1)
        c->cfg.sample_every = 1;
    if (net) {
        c->net = *net;
        c->online = true;
    }
    const Track *t = cfg->track;
    if (!t)
        return false;
    double dl = cfg->dlong, dt = cfg->dlat, heading = 0.0;
    if (!cfg->place_at && !track_grid_stall(cfg->track_name, cfg->stall, &dl, &dt)) {
        fprintf(stderr, "client: no grid stall %d in track.ini, starting at dlong 0\n", cfg->stall);
        dl = 0.0;
        dt = 0.0;
    }
    RV3 pos;
    if (!track_place(t, dl, dt, &pos, &heading)) {
        fprintf(stderr, "client: cannot place the car on %s\n", cfg->track_name);
        return false;
    }
    track_surface_init(&c->surface, t);
    track_locator_init(&c->locator, t);
    track_collide_geom_init(&c->geom, t);
    c->cw = malloc(collide_world_size());
    if (!c->cw)
        return false;
    collide_world_init(c->cw, track_collide_geom, &c->geom);

    CarInit init;
    memset(&init, 0, sizeof init);
    init.type = cfg->car_type;
    init.position = pos;
    init.yaw = heading;
    init.surface = track_surface(&c->surface);
    init.controls.auto_shift = true;
    init.controls.low_speed_steer = true;
    init.controls.steer_nonlinearity = 0.4;
    init.seed = 1;
    if (cfg->autopilot) {
        ai_controls_config(&init.controls);
        if (!ai_plan_build(&c->plan, t, 9.0)) {
            free(c->cw);
            c->cw = NULL;
            return false;
        }
        AiConfig ac = {9.0, 0.9, cfg->autopilot_start};
        ai_init(&c->ai, &ac);
    }

    RaceWorldConfig wc;
    memset(&wc, 0, sizeof wc);
    wc.sim = cfg->sim;
    wc.track_length = track_length(t);
    wc.locate = track_world_locate;
    wc.locate_user = &c->locator;
    wc.collide = client_collide;
    wc.collide_user = c;
    if (!race_world_init(&c->world, &wc) || race_world_add_car(&c->world, &init) != 0 ||
        !collide_race_attach(&c->link, c->cw, c->world.car, c->world.ncars, c->world.player)) {
        game_client_free(c);
        return false;
    }
    game_remotes_init(&c->remotes, c->cw, t, true);
    c->last_sent = -1;
    return true;
}

void game_client_free(GameClient *c)
{
    race_world_free(&c->world);
    free(c->cw);
    c->cw = NULL;
    ai_plan_free(&c->plan);
}

Car *game_client_car(GameClient *c) { return c->world.car[c->world.player]; }

void game_client_tick(GameClient *c, const ControlsInput *in, const ControlsGates *gates)
{
    double tick_dt = 1.0 / c->world.cfg.sim.tick_hz;
    if (c->online) {
        uint8_t buf[NET_MAX_PACKET];
        size_t len;
        while ((len = net_recv(&c->net, buf, sizeof buf, c->time)) > 0) {
            NetCar m;
            if (net_car_decode(buf, len, &m) && m.id != c->cfg.id) {
                game_remotes_receive(&c->remotes, &m);
                c->received++;
            }
        }
    }
    game_remotes_update(&c->remotes, c->time * REMOTE_TICK_HZ, tick_dt, &c->world);
    const ControlsInput *inp[WORLD_MAX_CARS] = {NULL};
    ControlsInput auto_in;
    if (c->cfg.autopilot) { /* the AI drives; it sees the remote cars as traffic */
        AiTraffic traffic[GAME_MAX_CARS];
        int nt = 0;
        for (int i = 0; i < c->remotes.n; i++)
            if (c->remotes.car[i].used && c->remotes.car[i].tr.valid)
                traffic[nt++] = (AiTraffic){c->remotes.car[i].dlong, c->remotes.car[i].dlat,
                                            c->remotes.car[i].speed};
        ai_drive(&c->ai, game_client_car(c), c->cfg.track, &c->plan, traffic, nt, tick_dt,
                 &auto_in);
        in = &auto_in;
    }
    inp[c->world.player] = in;
    race_world_tick(&c->world, inp, gates);
    game_remotes_end_tick(&c->remotes);
    c->time += tick_dt;
    int32_t tick = session_tick(c->time);
    if (c->online && tick != c->last_sent && tick % c->cfg.sample_every == 0) {
        NetCar m;
        uint8_t buf[NET_MAX_PACKET];
        game_car_message(game_client_car(c), c->cfg.id, tick, 0, &m);
        size_t len = net_car_encode(&m, buf, sizeof buf);
        if (len)
            net_send(&c->net, buf, len, c->time);
        c->last_sent = tick;
    }
}

int game_client_advance(GameClient *c, double wall_dt, int max_ticks, const ControlsInput *in,
                        const ControlsGates *gates)
{
    double tick_dt = 1.0 / c->world.cfg.sim.tick_hz;
    int n = 0;
    c->accum += wall_dt > 0.0 ? wall_dt : 0.0;
    while (c->accum >= tick_dt && n < max_ticks) {
        game_client_tick(c, in, gates);
        c->accum -= tick_dt;
        n++;
    }
    if (c->accum >= tick_dt)
        c->accum = fmod(c->accum, tick_dt);
    return n;
}

double game_client_alpha(const GameClient *c) { return c->accum * c->world.cfg.sim.tick_hz; }
