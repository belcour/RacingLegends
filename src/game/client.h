/* game/client: the local player's side of a session — the player's car (a full clean Car in a
 * RaceWorld with the track's collision world) plus every other car as a remote car
 * (game/remotes: tracker poses as passive hulls, proxy bodies when hit, slipstream).
 *
 * Each control tick: received samples → trackers dead-reckoned to now → player tick → the
 * player's own sample is sent once per session tick (36 Hz, every `sample_every` session
 * ticks). Without a transport the client is a lone car (the single-car gpldrive of before).
 * With `autopilot` the given inputs are ignored and race/ai drives the player's car.
 *
 * Ownership: game_client_free releases the world and the collision world; the Track and the
 * transport are the caller's. */
#ifndef GPL_GAME_CLIENT_H
#define GPL_GAME_CLIENT_H

#include "game/remotes.h"
#include "race/ai.h"
#include "race/track_collide.h"

typedef struct GameClientConfig {
    const Track *track;
    const char *track_name;      /* for the grid (track.ini) */
    int car_type;
    int stall;                   /* grid stall */
    bool place_at;               /* start at (dlong, dlat) instead of the stall */
    double dlong, dlat;
    RaceSimConfig sim;
    int id;                      /* session car id */
    int sample_every;            /* session ticks per sample (≥ 1) */
    bool autopilot;              /* the player's car is driven by race/ai (tests, demos) */
    double autopilot_start;      /* s: its race start */
} GameClientConfig;

typedef struct GameClient {
    GameClientConfig cfg;
    bool online;
    NetTransport net;
    RaceWorld world;
    TrackSurface surface;
    TrackLocator locator;
    TrackCollideGeom geom;
    CollideWorld *cw;
    CollideRaceLink link;
    GameRemotes remotes;
    double time, accum;          /* session time, s */
    int32_t last_sent;
    long received;
    AiPlan plan;                 /* autopilot */
    AiDriver ai;
} GameClient;

/* net may be NULL (offline). */
bool game_client_init(GameClient *c, const GameClientConfig *cfg, const NetTransport *net);
void game_client_free(GameClient *c);
void game_client_tick(GameClient *c, const ControlsInput *in, const ControlsGates *gates);
/* Run the ticks wall_dt covers (at most max_ticks); returns ticks run. */
int game_client_advance(GameClient *c, double wall_dt, int max_ticks, const ControlsInput *in,
                        const ControlsGates *gates);
/* Interpolation factor between the last two ticks for drawing. */
double game_client_alpha(const GameClient *c);
Car *game_client_car(GameClient *c);

#endif
