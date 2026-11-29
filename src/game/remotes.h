/* game/remotes: the cars of a session that another machine simulates, as this machine sees them
 * (the original's pose trackers 0x6bbc40 + i·0x29c with their collision bodies):
 *
 *   samples (NET_MSG_CAR) → RemoteTracker per car (race/remote: dead reckoning, hardness);
 *   each control tick the tracker pose becomes a passive car of the local CollideWorld (hulls
 *   only, hardness exp(−(n/9)²)), so local cars hit it and their wheels may climb on it;
 *   when a local car touches it and proxies are enabled (client side), a free rigid body takes
 *   the pose over (the original's +0x4c collision body: Heun, gravity, penalty wheels) until it
 *   has been clear of contacts for GAME_PROXY_RELEASE, then the tracker resumes;
 *   their track position and speed feed the local slipstream (RaceWorld.extra).
 *
 * Install game_remotes_collide as (part of) the world's WorldCollideFn around collide_race_step.
 * TODO(verify): the original's hand-back rule (tracker +0x290/+0x294 counters) — here a fixed
 * release delay.
 *
 * Ownership: plain value; the CollideWorld and Track are the caller's. */
#ifndef GPL_GAME_REMOTES_H
#define GPL_GAME_REMOTES_H

#include "net/net.h"
#include "race/collide.h"
#include "race/remote.h"
#include "race/track.h"
#include "race/world.h"

#include <stdbool.h>

#define GAME_MAX_CARS 20
#define GAME_PROXY_RELEASE 0.6   /* s without contact before the tracker takes the car back */

typedef struct GameRemote {
    bool used;
    int id, type;
    RemoteTracker tr;
    int collide;                 /* index in the CollideWorld */
    CollideBody body;
    bool proxy, stepped;
    double clear_time;           /* s since the proxy last touched anything */
    NetCar last;                 /* presentation fields of the newest sample */
    double wheel_angle[CAR_WHEELS];
    int hint;
    double dlong, dlat, speed;
    /* poses after the previous and the latest local tick (for drawing between them) */
    bool valid_prev, valid;
    CollidePose prev, cur;
} GameRemote;

typedef struct GameRemotes {
    GameRemote car[GAME_MAX_CARS];
    int n;
    CollideWorld *cw;
    const Track *track;
    bool proxies;                /* wake proxy bodies on contact (client) */
} GameRemotes;

void game_remotes_init(GameRemotes *r, CollideWorld *cw, const Track *t, bool proxies);
/* A received car message; creates the car on its first sample. NULL when there is no room. */
GameRemote *game_remotes_receive(GameRemotes *r, const NetCar *m);
GameRemote *game_remotes_find(GameRemotes *r, int id);
/* Once per local control tick, before it: dead-reckon to `now` (36 Hz ticks), put the poses
 * into the CollideWorld, refresh the ground planes, track positions and the world's slipstream
 * extras (`w` may be NULL). dt = the local tick length (wheel spin animation). */
void game_remotes_update(GameRemotes *r, double now, double dt, RaceWorld *w);
/* Before collide_race_step at each stage: proxy predict/correct. */
void game_remotes_pre(GameRemotes *r, int stage, double dt);
/* After collide_race_step: proxy gravity; at stage 1 wake/release proxies. */
void game_remotes_post(GameRemotes *r, int stage, double dt);
/* After the local tick: remember the pose for drawing. */
void game_remotes_end_tick(GameRemotes *r);
/* Current pose (proxy or tracker). */
bool game_remote_pose(const GameRemote *c, CollidePose *out);

/* Rotation matrix → unit quaternion (x y z w). */
RQuat game_quat_from_m3(const RM3 *m);
/* Fill a car message from a local car. tick = the sender's 36 Hz session tick. */
void game_car_message(const Car *car, int id, int32_t tick, uint8_t flags, NetCar *out);

#endif
