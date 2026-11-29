/* race/world: several cars on one clock — the per-tick order of the original's background tick
 * (FUN_00452480), the slipstream (FUN_004aadb0), the running order and the hook for the
 * collision step (out/notes/world.md).
 *
 * One control tick (race_world_tick):
 *   1. per-car update in car index order (FUN_0046bed0): track position through the locate
 *      callback, air speed = |v| at the end of the previous tick, then the slipstream for the
 *      cars that get it (classic: the player only, as the original; extended can give it to
 *      every car). A car's tow reads the other cars' air speeds as currently stored, so cars
 *      updated earlier in the loop contribute this tick's value (as the original);
 *   2. running order insertion-sorted by distance along the track (FUN_00452480);
 *   3. controls of every car (FUN_004a2770);
 *   4. sub-steps (FUN_004a4a20): controls_substep + predictor of every car → collision hook
 *      (stage 0) → forces of every car → corrector of every car → collision hook (stage 1) →
 *      forces of every car → commit of every car;
 *   5. due slow-model updates of every car (FUN_004a4230, FUN_004a2420) — race/sim's clock;
 *   6. damage processing of every car (FUN_0044fac0 → car_damage_update).
 * With one car and no hooks this is exactly race_sim_tick (tested).
 *
 * The original runs only the player's car with the full multibody; AI cars are server-side rigid
 * bodies pushed by the AI controller (notes). Here every car is a full Car; non-player cars take
 * inputs from the caller (or none) until the AI milestone.
 *
 * Ownership: the world mallocs its cars (race_world_add_car) and frees them in race_world_free.
 * The callbacks' user data are the caller's. */
#ifndef GPL_RACE_WORLD_H
#define GPL_RACE_WORLD_H

#include "race/car.h"
#include "race/sim.h"

#include <stdbool.h>

#define WORLD_MAX_CARS 32

struct RaceWorld;

/* World position → distance along the track (m, 0..length) and lateral offset (m) — the pose
 * record's +0x3c / +0x40. Return false when the point is off the track model (the car then keeps
 * its last values). NULL in the config = a straight track along +x (dlong = x, dlat = y). */
typedef bool (*WorldLocateFn)(void *user, RV3 pos, double *dlong, double *dlat);

/* Collision step, run once per force evaluation after every car has been predicted (stage 0) or
 * corrected (stage 1) and before any car's forces: find car–car / car–wall contacts at the
 * current poses, store each car's wrench for its CarExternalFn (Car.external) and report impacts
 * with car_impact(). dt = the physics step. */
typedef void (*WorldCollideFn)(void *user, struct RaceWorld *w, int stage, double dt);

typedef struct RaceWorldConfig {
    RaceSimConfig sim;           /* profile and clock (race/sim) */
    double track_length;         /* m; gaps wrap at it (float 0x6afb04); ≤ 0: no wrap */
    WorldLocateFn locate;
    void *locate_user;
    WorldCollideFn collide;      /* NULL = no collisions */
    void *collide_user;
    bool slipstream_all;         /* extended only: every car gets the tow (classic: player only) */
} RaceWorldConfig;

/* What the per-car update leaves for each car (track position, air speed). */
typedef struct WorldCarInfo {
    double dlong, dlat;          /* pose +0x3c, +0x40 */
    double vair;                 /* car +0x4f8 */
    double tow_dv;               /* the slipstream's speed reduction this tick */
} WorldCarInfo;

/* A car simulated elsewhere (remote player, server AI) that only matters for the slipstream:
 * the caller refreshes these before each tick (in the original every car, local or tracked,
 * is in the running order the slipstream walks). */
typedef struct WorldExtraCar {
    double dlong, dlat, vair;
} WorldExtraCar;

typedef struct RaceWorld {
    RaceWorldConfig cfg;
    int nextra;
    WorldExtraCar extra[WORLD_MAX_CARS];
    int ncars;
    int player;                  /* index of the player's car, −1 = none */
    Car *car[WORLD_MAX_CARS];
    WorldCarInfo info[WORLD_MAX_CARS];
    int order[WORLD_MAX_CARS];   /* running order: car indices by increasing dlong (ring) */
    long ticks, slow_runs;
    double accum;
    CarView prev[WORLD_MAX_CARS], cur[WORLD_MAX_CARS];
} RaceWorld;

bool race_world_init(RaceWorld *w, const RaceWorldConfig *cfg);
void race_world_free(RaceWorld *w);

/* Add a car (init->options is replaced by the profile's). The first car without
 * init->non_player becomes the player. Returns the car index or −1. */
int race_world_add_car(RaceWorld *w, const CarInit *init);

/* One control tick. in[i] / gates may be NULL (idle inputs, driving gates). */
void race_world_tick(RaceWorld *w, const ControlsInput *const in[], const ControlsGates *gates);

/* Real-time callers feed wall time to race_world_advance(): whole ticks only, at most max_ticks
 * (the rest of a stall's backlog is dropped), with race_world_alpha() for interpolation. */
int race_world_advance(RaceWorld *w, double wall_dt, int max_ticks,
                       const ControlsInput *const in[], const ControlsGates *gates);
double race_world_alpha(const RaceWorld *w);

double race_world_time(const RaceWorld *w);
void race_world_view(const RaceWorld *w, int car, double alpha, CarView *out);

/* ---- slipstream (FUN_004aadb0 with FUN_004aaf60 / FUN_004ab090) ---------------------------- */

typedef struct SlipCar {
    double dlong, dlat, vair;
} SlipCar;

typedef struct SlipOut {
    double dv_ahead, s_ahead;    /* 0x79b898, 0x79b8a4: tow from cars ahead */
    double dv_behind, s_behind;  /* 0x79b8b0, 0x79b8a0: push from cars behind */
} SlipOut;

/* Speed reduction ΔV = dv_behind + dv_ahead for car ring[self] of a running-order ring of n cars
 * (ring = car indices into `cars` by increasing dlong). The caller sets Vair = max(Vair − ΔV, 0).
 * Ahead: walk forward while the gap (wrapped at track_length) is < 64.5 m; cars with |Δlat| <
 * 1.9035 m add V_lead·s·0.15625 (Σs ≤ 1.2), s = lateral (1 − (Δlat/1.9035)²) × longitudinal
 * factor over the wake 2.15 m … Lw = 4.3 + 0.0037160495·V_lead². Behind: the same walk backwards
 * with V_self, s·0.125 (Σ ≤ 0.15) and 0.078125. `out` may be NULL. */
double world_slipstream(const SlipCar *cars, const int *ring, int n, int self, double track_length,
                        SlipOut *out);

#endif
