/* game/host: the session server that runs the AI cars (the original's server thread, which in
 * single player is a local thread feeding the client through "server packet freq via memory";
 * out/notes/world.md).
 *
 * The host owns a RaceWorld of full clean cars driven by race/ai (classic timing by default:
 * 36 Hz ticks = the session clock, 288 Hz physics), a CollideWorld with the track and those cars,
 * and the human players as remote cars (game/remotes: passive hulls from their samples, never
 * pushed — their own machine owns them). Each tick: received samples → trackers → AI inputs →
 * world tick → a NET_MSG_CAR sample of every AI car every `sample_every` ticks. A stuck or
 * upside-down AI car is re-placed on its lane (sample flag NET_CAR_RESET).
 *
 * The host never sees wall time: game_host_advance runs whole ticks of the session clock.
 *
 * Ownership: game_host_free releases the world and the collision world; the Track and the
 * transport are the caller's. */
#ifndef GPL_GAME_HOST_H
#define GPL_GAME_HOST_H

#include "game/remotes.h"
#include "race/ai.h"
#include "race/track_collide.h"

typedef struct GameHostConfig {
    const Track *track;
    const char *track_name;      /* for the grid (track.ini) */
    int nai;
    int first_id;                /* session id of the first AI car (humans use 0..first_id−1) */
    int first_stall;             /* grid stall of the first AI car */
    const int *types;            /* car type per AI car (NULL: cycle through the carset) */
    RaceSimConfig sim;           /* AI cars' timing (default classic) */
    double start_time;           /* s: the race start (clutch out) */
    double skill_lo, skill_hi;   /* AI skill range (spread over the field) */
    int sample_every;            /* host ticks per sample (≥ 1) */
    uint32_t seed;
} GameHostConfig;

typedef struct GameHost {
    GameHostConfig cfg;
    NetTransport net;
    RaceWorld world;
    TrackSurface surface;
    TrackLocator locator;
    TrackCollideGeom geom;
    CollideWorld *cw;
    CollideRaceLink link;
    GameRemotes humans;
    AiPlan plan;
    AiDriver ai[GAME_MAX_CARS];
    CarInit init[GAME_MAX_CARS];
    int reset_flag[GAME_MAX_CARS];   /* samples still to flag NET_CAR_RESET */
    int resets;
    double time, accum;          /* session time, s */
} GameHost;

GameHostConfig game_host_defaults(void);
bool game_host_init(GameHost *h, const GameHostConfig *cfg, NetTransport net);
void game_host_free(GameHost *h);
/* Run the ticks wall_dt covers (at most max_ticks; the rest of a stall is dropped). */
int game_host_advance(GameHost *h, double wall_dt, int max_ticks);
void game_host_tick(GameHost *h);

#endif
