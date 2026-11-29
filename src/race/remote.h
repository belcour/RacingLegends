/* race/remote: pose tracker for a car simulated elsewhere (a remote player or a server-side AI
 * car) — the original's per-car pose tracker 0x6bbc40 + i·0x29c (FUN_00499140 / FUN_00498ce0 on a
 * new sample, FUN_00499300 dead reckoning once per tick; out/notes/world.md).
 *
 * Samples carry only position, orientation and the sender's tick (the original's 36 Hz session
 * clock). The tracker derives everything else:
 *   new sample, n = ticks since the previous one (1..36; older/duplicate samples are dropped, a
 *   gap below −36 resets the tracker): v = Δp·36/n, body ω = 2·(q* ⊗ Δq)·36/n; from the second
 *   sample on both are averaged 50/50 with the previous estimate, the acceleration a = Δv·36/n
 *   (its ground-normal component replaced by the vertical-acceleration estimate) likewise, and
 *   a lag estimate L (ticks) starts at n/2 and follows L = 0.5·L + 0.75·n.
 *   update at tick T, n = T − sample tick (|n| > 36 resets): p = p_s + (v + a·(L + n/2)·dt)·n·dt,
 *   q = norm(q_s + q_s ⊗ (0, 0, ω_z·n·dt/2, 0)) (yaw only), dt = 1/36; the chassis origin is kept
 *   ≥ 0.225 m above the ground plane and, for stale samples (|n| ≥ 6), blended to 0.29 m (fully
 *   at |n| ≥ 10), velocity into the ground removed; collision hardness exp(−(n/9)²).
 *
 * The clock is in the original's ticks so the constants stay the original's; a client running
 * faster ticks passes fractional ticks (the step thresholds use |n| rounded down).
 * TODO(verify): the rate argument FUN_00451ac0 passes to FUN_00498ce0 (36 assumed) and who
 * refreshes the ground plane (+0x20c/+0x218; here: the caller, from the track under the car).
 *
 * Ownership: plain value, no heap. */
#ifndef GPL_RACE_REMOTE_H
#define GPL_RACE_REMOTE_H

#include "race/collide.h"
#include "race/rmath.h"

#include <stdbool.h>
#include <stdint.h>

#define REMOTE_TICK_HZ 36      /* the original's session tick: sample stamps */
#define REMOTE_MAX_GAP 36      /* 0x24: larger gaps reset the tracker */

typedef struct RemoteTracker {
    bool have;                 /* flag 1: a sample is stored */
    bool have_vel;             /* flag 2 */
    bool have_acc;             /* flag 4 */
    int32_t tick;              /* +0x288 tick of the newest sample */
    RV3 pos;                   /* +0x04 */
    RQuat q;                   /* +0x10 */
    RV3 vel;                   /* +0x20 world */
    RV3 omega;                 /* +0x2c body */
    RV3 acc;                   /* +0x38 world */
    double lag;                /* +0x44 ticks */
    double vert_acc;           /* +0x48 */
    RV3 ground_p, ground_n;    /* +0x20c / +0x218: ground plane under the car */
    /* output of the last remote_update */
    bool valid;                /* pose usable (a sample within ±36 ticks) */
    CollidePose pose;
    double age;                /* n of the last update, ticks */
    double hardness;           /* exp(−(n/9)²): collision softness of an old sample */
} RemoteTracker;

void remote_init(RemoteTracker *t);
/* FUN_00499140: a sample stamped `tick`. Returns false when it was dropped (old/duplicate). */
bool remote_sample(RemoteTracker *t, int32_t tick, RV3 pos, RQuat q);
/* Ground plane under the car (point, unit normal), used by the next update. */
void remote_set_ground(RemoteTracker *t, RV3 point, RV3 normal);
/* FUN_00499300: dead-reckon to tick `now` (fractional for clients with faster ticks). */
void remote_update(RemoteTracker *t, double now);

#endif
