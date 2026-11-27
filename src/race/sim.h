/* race/sim: the simulation clock — profiles, control ticks, physics sub-steps, the slow-model
 * clock and snapshots for render interpolation (docs/SIM_DESIGN.md §1–2).
 *
 *   classic  (default): 36 Hz control tick, 8 sub-steps (1/288 s), slow models once per tick,
 *            every RaceModelOptions off. This is the original; oracle-tested.
 *   extended (opt-in):  any tick rate and integer sub-steps per tick, slow models on their own
 *            clock (default 36 Hz, so random failures do not depend on the step rate), model
 *            options as chosen (race_options_extended() by default).
 *
 * The clock is integer-based: after tick n the slow models have run floor(n·slow_hz / tick_hz)
 * times, so a run is reproducible from (config, inputs) alone. Real-time callers feed wall time
 * to race_sim_advance(), which runs whole ticks and leaves the remainder as the interpolation
 * factor for race_sim_view(); the simulation never sees wall time.
 *
 * Ownership: RaceSim owns its Car (malloc in race_sim_init, free in race_sim_free). */
#ifndef GPL_RACE_SIM_H
#define GPL_RACE_SIM_H

#include "race/car.h"

#include <stdbool.h>
#include <stddef.h>

typedef enum RaceProfile { RACE_PROFILE_CLASSIC, RACE_PROFILE_EXTENDED } RaceProfile;

typedef struct RaceSimConfig {
    RaceProfile profile;
    int tick_hz;              /* control tick rate (classic 36) */
    int steps_per_tick;       /* physics sub-steps per tick (classic 8) */
    int slow_hz;              /* engine housekeeping + tyre thermal rate (classic = tick_hz) */
    RaceModelOptions options; /* classic: all off */
} RaceSimConfig;

/* The original's timing. */
RaceSimConfig race_sim_classic(void);
/* Extended profile at a tick rate and a physics step rate (rounded to a multiple of the tick
 * rate), slow clock 36 Hz, race_options_extended(). */
RaceSimConfig race_sim_extended(int tick_hz, int step_hz);
/* Validate a configuration; on failure writes a reason to err (if not NULL) and returns false.
 * Classic must match the original exactly; extended needs tick_hz ≥ 36, a physics step rate of
 * at least 288 Hz (the original models' stiffness budget) and slow_hz ≤ tick_hz. */
bool race_sim_config_check(const RaceSimConfig *cfg, char *err, size_t errlen);

typedef struct RaceSim {
    RaceSimConfig cfg;
    Car *car;
    long ticks;               /* control ticks run */
    long slow_runs;           /* slow-model updates run */
    double accum;             /* real-time remainder, s (race_sim_advance) */
    CarView prev, cur;        /* car views after the previous and the latest tick */
} RaceSim;

/* Build the simulation and its car. init->options is replaced by cfg->options. */
bool race_sim_init(RaceSim *sim, const RaceSimConfig *cfg, const CarInit *init);
void race_sim_free(RaceSim *sim);

double race_sim_tick_dt(const RaceSim *sim);
double race_sim_time(const RaceSim *sim);   /* simulated seconds (ticks · tick_dt) */

/* One control tick: controls, steps_per_tick physics steps, due slow-model updates. */
void race_sim_tick(RaceSim *sim, const ControlsInput *in, const ControlsGates *gates);

/* Real time: run as many ticks as wall_dt (plus the remainder) covers, at most max_ticks (the
 * rest of the backlog is dropped, so a stall does not cause a burst). Returns ticks run. */
int race_sim_advance(RaceSim *sim, double wall_dt, int max_ticks, const ControlsInput *in,
                     const ControlsGates *gates);

/* View interpolated between the last two ticks: alpha 0 = previous tick, 1 = latest. Use
 * race_sim_alpha() for real-time display. */
void race_sim_view(const RaceSim *sim, double alpha, CarView *out);
double race_sim_alpha(const RaceSim *sim);

#endif
