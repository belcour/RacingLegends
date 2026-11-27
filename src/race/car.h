/* race/car: one complete car — multibody, suspension, tyres, powertrain, controls — assembled
 * from the car type, the setup and the model options, stepped like the original's FUN_004a4a20.
 *
 * Assembly (FUN_004a2030 / FUN_0049e990 / FUN_004a1740): the 12-body template (mb_car_template)
 * with the per-car geometry (car_geometry), derived setup values (setup_derive), suspension and
 * damper tables, engine, tyre states and controls configuration.
 *
 * Stepping (the caller, usually race/sim, owns the clock):
 *
 *   car_controls_tick(in, gates, substeps, tick_dt)   once per control tick (FUN_004a2770)
 *   car_substep(dt) × substeps                         physics step (FUN_004a4a20's loop body):
 *       controls_substep → predict → contacts + forces → correct → contacts + forces → commit
 *   car_slow_update(dt)                                engine housekeeping (FUN_0049b8e0) and
 *                                                      tyre thermal model (FUN_004abbf0)
 *
 * Classic = 36 Hz control tick, 8 sub-steps of 1/288 s and car_slow_update(1/36) after each tick,
 * with RaceModelOptions all off; that reproduces the original (gplsim diff car). Force elements
 * are applied in the original order (ARCHITECTURE.md "Applied forces"). Nothing in here assumes
 * a rate; every model receives dt.
 *
 * Ownership: Car is a plain value (no heap); the RaceSurface's user data is the caller's. */
#ifndef GPL_RACE_CAR_H
#define GPL_RACE_CAR_H

#include "race/carspec.h"
#include "race/controls.h"
#include "race/driveline.h"
#include "race/engine.h"
#include "race/mbody.h"
#include "race/options.h"
#include "race/rng.h"
#include "race/setup.h"
#include "race/surface.h"
#include "race/tyre.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CAR_STATES 45 /* multibody state vector (FUN_004af140 order, ARCHITECTURE.md) */
#define CAR_WHEELS 4  /* LF, RF, LR, RR */
#define CAR_MAX_CONTACTS 4 /* surfaces per wheel and evaluation (RaceSurface.query_multi) */

/* Everything needed to build a car. */
typedef struct CarInit {
    int type;                 /* car type index (carspec) */
    const Setup *setup;       /* NULL: the default setup for (type, level) */
    int level;                /* difficulty level for the default setup */
    RV3 position;             /* world position of the car reference point on the ground */
    double yaw;               /* heading, rad (0 = +x) */
    RaceSurface surface;      /* road queries (race/surface.h) */
    ControlsConfig controls;  /* aids/shift settings; car data fields are filled in by car_init */
    RaceModelOptions options; /* zero = classic */
    int32_t seed;             /* papy RNG seed (failures, damage) */
    /* Added by the car engineer (zero = what gplsim does): */
    int grip_class;           /* car +0x2fc, FUN_0046dc50 param 2: tyre μ class (0x55d330..) and
                                 brake torque scaling. gplsim passes 0. TODO(verify): the game's
                                 value for the 1967 carset */
    double engine_failures;   /* option 0x5f8e88: failure multiplier 0, 0.15, 0.6 or 1.0 */
} CarInit;

/* Collision wrench hook (walls, other cars; the original reads it from the pose object's force
 * +0x158 and torque +0x164, FUN_004a0020/FUN_004a14f0): world force and world torque about the
 * chassis origin, asked for at every force evaluation. NULL = none. */
struct Car;
typedef void (*CarExternalFn)(void *user, const struct Car *car, RV3 *force, RV3 *torque);

/* What the presentation layer needs per car (interpolated by race/sim between ticks). */
typedef struct CarView {
    RV3 pos;                  /* chassis origin, world */
    RQuat rot;                /* chassis orientation, body -> world */
    RV3 vel;                  /* chassis velocity, world */
    RV3 wheel_pos[CAR_WHEELS];/* wheel centres, world */
    double wheel_spin[CAR_WHEELS];  /* spin angle, rad */
    double wheel_steer[2];    /* LF/RF steer angle, rad */
    double travel[CAR_WHEELS];/* suspension coordinate (compression), m */
    double rpm;
    int gear;                 /* controls numbering: 0 R, 1 N, 2 first, ... */
    double speed;             /* |v| m/s */
    double steer_torque;      /* aligning-moment feedback for FFB (controls fb_mz), N·m */
} CarView;

/* Multibody body indices of the car (template order, mb_car_template). */
enum {
    CAR_B_CHASSIS, CAR_B_FUEL, CAR_B_LFHUB, CAR_B_LFWHEEL, CAR_B_RFHUB, CAR_B_RFWHEEL,
    CAR_B_LRWHEEL, CAR_B_RRWHEEL, CAR_B_ENGINE, CAR_B_CLUTCH, CAR_B_OUTSHAFT, CAR_B_HEAD,
    CAR_BODIES
};

/* The car. Fields are public for diagnostics and differential tests. The struct holds no
 * pointers into itself that matter across copies: the engine's table views are re-pointed by
 * every car_* call, so a Car may be copied with memcpy (snapshots). */
typedef struct Car {
    /* configuration */
    int type;
    const CarSpec *spec;
    Setup setup;                  /* the live setup (0x775408) */
    CarDerived derived;           /* FUN_00489f70 */
    CarGeometry geo;              /* FUN_0049e990 per-car values */
    RaceModelOptions options;
    RaceSurface surface;
    CarExternalFn external;       /* collision wrench hook (NULL = none) */
    void *external_user;
    int grip_class;

    /* bodies and suspension */
    MBSystem mb;
    int wheel_body[CAR_WHEELS];   /* lf/rf wheel, lr/rr wheel (0x78a9c8..) */
    int slider_body[CAR_WHEELS];  /* lf/rf hub, lr/rr wheel (the suspension sliders) */
    SuspSpringParams spring_p[CAR_WHEELS];
    SuspDamperParams damper_p[CAR_WHEELS];
    SuspSpringTable spring[CAR_WHEELS];   /* 0x55c9e8 + i·0x60 */
    SuspDamperTable damper[CAR_WHEELS];   /* 0x55cbe8 + i·0x128 */

    /* powertrain */
    Engine engine;                /* car +0xc */
    EngineDamage damage;          /* engine damage inputs (no damage model yet) */
    double failure_scale;         /* 0x5f8e88 */
    PapyRng rng;                  /* slow-clock random stream (failures) */
    DrivelineProjection proj;     /* 0x55d1b8, rebuilt when (clutch, gear) change */
    double proj_clutch;           /* cache 0x55d198 / 0x55d19c */
    int proj_gear;
    bool proj_valid;

    /* tyres and contacts */
    const TyreModel *tyre_model;
    TyreState tyre[CAR_WHEELS];   /* 0x79b8d0 + i·0x111 */
    RV3 anchor[CAR_WHEELS][CAR_MAX_CONTACTS]; /* stiction anchor per wheel contact (the original
                                     keeps one per contact pair; here by contact order) */
    int surface_hint[CAR_WHEELS];
    int ncontacts[CAR_WHEELS];    /* surfaces found at the last evaluation */
    double rr_torque[CAR_WHEELS]; /* rolling-resistance torque 0x78a7a8.. (reset per solve) */
    double impact[CAR_WHEELS];    /* last FUN_0049e300 result per wheel */
    bool sparks;                  /* rim sparks since the last control tick */
    TyreEffects tyre_fx[CAR_WHEELS]; /* last slow update */

    /* controls */
    Controls controls;
    ControlsConfig ccfg;
    ControlsSteerFeedback fb;     /* front-tyre samples for the steering compliance / FFB */
    double in[CTL_INPUTS];        /* multibody input cells of the current step (0x7be708..) */

    /* clock-related state */
    double dt;                    /* current physics step */
    int substeps;                 /* of the current control tick */
    double air_speed;             /* car +0x4f8: |v| at the tick start minus the slipstream */
    double slipstream_dv;         /* tow speed reduction (FUN_004aadb0; hook, 0 = none) */
    double readout[CAR_STATES];   /* state readout after the last velocity solve (0x78ac80) */
    EngineTickOut engine_out;     /* last housekeeping result */
} Car;

/* One physics step with given multibody inputs (FUN_004a38f0 minus the controls, then the
 * contacts/forces/corrector/commit of FUN_004a4a20's loop). car_substep() = controls_substep() +
 * this; differential tests call it with the original's input cells. */
void car_physics_step(Car *car, const double in[CTL_INPUTS], double dt);

/* Build and place the car at rest on the surface (wheels at their static ride height). Returns
 * false (and logs) when the type or data is unusable. */
bool car_init(Car *car, const CarInit *init);

/* One control tick of length tick_dt followed by `substeps` physics steps (FUN_004a2770). */
void car_controls_tick(Car *car, const ControlsInput *in, const ControlsGates *gates,
                       int substeps, double tick_dt);

/* One physics step of length dt. */
void car_substep(Car *car, double dt);

/* Slow models over dt: engine housekeeping and tyre thermal model. */
void car_slow_update(Car *car, double dt);

/* Multibody state vector (original order) for snapshots and the oracle comparison. Setting it
 * also recomputes the start forces (contacts at the new pose). */
void car_get_state(const Car *car, double out[CAR_STATES]);
void car_set_state(Car *car, const double in[CAR_STATES]);

void car_view(const Car *car, CarView *out);

/* sizeof(Car), for callers that allocate it themselves. */
size_t car_size(void);

#endif
