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
#include "race/damage.h"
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
    double engine_failures;   /* option 0x5f8e88, the damage level 0, 0.15, 0.6 or 1.0 (default
                                 1.0 in the game): scales random engine failures AND impact damage
                                 (race/damage.h); 0 = indestructible */
    /* Added by the world/damage engineer (zero = the player's car, as before): */
    bool non_player;          /* not the player: no failure rolls (FUN_0049b8e0), no extra
                                 suspension roll (FUN_004507e0) and no suspension hooks
                                 (FUN_00450150) — the original's rules for the player only */
} CarInit;

/* One impact on this car, as the collision code records it (FUN_00450550). The car keeps the
 * largest impact per shape and tick; wheel contacts generate their own (shapes 0..3). */
typedef struct CarImpact {
    int shape;          /* collision shape id of this car (0..3 are the wheels; others free) */
    double magnitude;   /* impact value (wheel contacts: |Fy| + 0.25·|Fx|, N) */
    RV3 point;          /* contact point, world */
    RV3 normal;         /* unit contact normal, world */
    bool tyre;          /* the shape is a tyre (kind 0x11) or the contact touched the rim: corner
                           (wheel/suspension) damage applies (FUN_00450690) */
    int region;         /* hit region 0..9 (FUN_004504b0), −1 = derive from the point */
} CarImpact;

#define CAR_MAX_IMPACTS 16   /* impact slots per tick (shapes) */
#define CAR_MAX_SUSP_EVENTS 16 /* 0x5f8b88 queue length */

/* Collision wrench hook (walls, other cars; the original reads it from the pose object's force
 * +0x158 and torque +0x164, FUN_004a0020/FUN_004a14f0): world force and world torque about the
 * chassis origin, asked for at every force evaluation. NULL = none. */
struct Car;
typedef void (*CarExternalFn)(void *user, const struct Car *car, RV3 *force, RV3 *torque);
/* Per wheel/contact reaction on another car (FUN_004708e0): `force_world` is the tyre force
 * before the other car's hardness factor and `point` is the contact point (world). The hook may
 * accumulate the opposite force on the other car and returns the factor to apply to this wheel
 * (hardness product when another car was contacted, else 1). NULL = no reaction. */
typedef double (*CarWheelForceFn)(void *user, const struct Car *car, int wheel, int contact,
                                  RV3 force_world, RV3 point, int kind);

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
    CarWheelForceFn wheel_force;  /* wheel contact reaction hook (NULL = none) */
    void *wheel_force_user;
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
    EngineDamage damage;          /* engine view of drec, refreshed before every housekeeping */
    double failure_scale;         /* 0x5f8e88 (damage level) */
    PapyRng rng;                  /* slow-clock random stream (failures, damage) */
    bool player;                  /* !CarInit.non_player */

    /* damage (race/damage.h) */
    DamageRecord drec;            /* car +0x43c */
    struct {
        int shape, region;
        double magnitude;
        RV3 point, normal;
        bool tyre;
    } impact_slot[CAR_MAX_IMPACTS]; /* this tick's impacts, max per shape (0x5fa3a8 pool) */
    int nimpacts;
    struct { int corner, level; } susp_event[CAR_MAX_SUSP_EVENTS]; /* suspension level rises */
    int nsusp_events;
    bool damage_live;             /* false while car_init settles the car */
    int fire_delay;               /* > 0: ticks until the fuel leak burns (car +0x430; effect) */
    bool engine_blown;            /* engine-blown event since the last car_damage_update */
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
    /* The original evaluates the collision planes at the predictor pose and reuses them in the
     * corrector (FUN_004735b0/FUN_004736b0). Only RaceSurface.query_probe needs this cache. */
    RacePlane probe_plane[CAR_WHEELS][CAR_MAX_CONTACTS];
    int probe_n[CAR_WHEELS];
    bool probe_valid[CAR_WHEELS];
    int force_eval;               /* 0 = predictor (fresh planes), >0 = corrector (reuse) */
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

/* car_physics_step in phases, for a world that interleaves several cars and a collision step
 * like FUN_004a4a20 (predict all → contacts → forces all → correct all → contacts → forces all
 * → commit all). car_physics_step = begin, forces, correct, forces, commit. */
void car_step_begin(Car *car, const double in[CTL_INPUTS], double dt); /* inputs + predictor */
void car_step_forces(Car *car);   /* wheel contacts + force block at the current stage */
void car_step_correct(Car *car);  /* corrector */
void car_step_commit(Car *car);
/* The control part of car_substep: this step's multibody inputs. */
void car_step_controls(Car *car, double dt, double in[CTL_INPUTS]);

/* |chassis velocity| from the last readout (what the original's per-car update uses for car
 * +0x4f8: the pose speed at the end of the previous tick). */
double car_speed(const Car *car);

/* Record an impact on this car during the physics (FUN_00450550 → FUN_00450690): keeps the
 * maximum per shape for this tick and, when it grows on a tyre/rim shape, runs the corner damage
 * mapping at once (FUN_004507e0). Ignored while the damage level is 0. */
void car_impact(Car *car, const CarImpact *imp);

/* Once per control tick after the physics and the slow models (FUN_0044fac0): suspension damage
 * hooks for the tick's suspension level rises (player car, FUN_00450150), body/engine/leak damage
 * per recorded impact (FUN_0044f630), then the impact slots are cleared. tick_rate = control
 * ticks per second (the fire delay is counted in ticks, as the original's 12·rate). */
void car_damage_update(Car *car, int tick_rate);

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
