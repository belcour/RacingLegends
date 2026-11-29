/* race/ai: a clean AI driver for full clean cars (not the original's AI, whose controller in the
 * server code 0x443000–0x44f000 is not analysed yet; the original's AI cars are force-driven rigid
 * bodies, out/notes/world.md). It produces the same ControlsInput a human gives, so the car's
 * physics, aids and gearbox are the player's.
 *
 * Plan (ai_plan_build, once per track): every AI_PLAN_STEP metres along a reference lane, the road
 * edges (asphalt kinds 1–3 around the lane) and the corner speed from the lane's curvature κ and
 * the road's bank θ (positive towards the turn's centre): v² = g(sinθ + μcosθ) / (κ(cosθ − μsinθ)),
 * then a backward pass limits it to what braking at AI_BRAKE_DECEL reaches.
 *
 * Driving (ai_drive, once per control tick): launch (first gear, clutch ramp at the start time),
 * then pure pursuit towards a point on the car's lane ahead, the road-wheel angle converted to a
 * steering input through the controls' own ratio (controls_steer_ratio); speed from the plan
 * scaled by the driver's skill and limited by the car ahead (follow or pass on the free side);
 * throttle/brake from the speed error with the car's traction and brake aids on. A car stopped,
 * off the road or upside down for a while asks for a reset (want_reset); the owner re-places it.
 *
 * Ownership: AiPlan owns its arrays (ai_plan_free); AiDriver is a plain value. */
#ifndef GPL_RACE_AI_H
#define GPL_RACE_AI_H

#include "race/car.h"
#include "race/track.h"

#include <stdbool.h>

#define AI_PLAN_STEP 4.0      /* m */
#define AI_BRAKE_DECEL 7.0    /* m/s², planning value */
#define AI_MU 0.75            /* planning friction: the Lotus peaks at ≈0.77 g (flat ramp-steer test) */

typedef struct AiPlan {
    int n;
    double step, length, lane; /* reference lane (dlat, m) */
    float *vmax;               /* m/s per sample (with the braking pass) */
    float *vcorner;            /* m/s per sample: the corner speed alone (friction circle) */
    float *road_lo, *road_hi;  /* asphalt edges (dlat, m) per sample */
} AiPlan;

bool ai_plan_build(AiPlan *p, const Track *t, double lane);
void ai_plan_free(AiPlan *p);
/* Planned speed / road edges at dlong (wraps). */
double ai_plan_speed(const AiPlan *p, double dlong);
double ai_plan_corner(const AiPlan *p, double dlong);
void ai_plan_road(const AiPlan *p, double dlong, double *lo, double *hi);

/* Another car as the driver sees it. */
typedef struct AiTraffic {
    double dlong, dlat, speed;
} AiTraffic;

typedef struct AiConfig {
    double lane;               /* preferred dlat, m */
    double skill;              /* 0.8–1.0: fraction of the planned corner speed */
    double start_time;         /* s: clutch out (the race start) */
} AiConfig;

typedef struct AiDriver {
    AiConfig cfg;
    double time;               /* s since ai_init */
    int hint;                  /* track locate hint */
    double dlong, dlat;        /* last position */
    double lane_target, lane_cur;
    double steer_i;            /* yaw-rate loop integral (rad of road-wheel angle) */
    double yaw_err;            /* last desired − actual yaw rate, rad/s */
    double stuck_time, slow_time, off_time;
    bool started;              /* the first launch is done (stuck detection armed) */
    bool want_reset;
} AiDriver;

void ai_init(AiDriver *d, const AiConfig *cfg);
/* Restart the launch sequence (after a reset). start_time is relative to now. */
void ai_restart(AiDriver *d, double delay);
/* One control tick of length tick_dt: inputs for `car`. traffic[] = the other cars. */
void ai_drive(AiDriver *d, const Car *car, const Track *t, const AiPlan *plan,
              const AiTraffic *traffic, int ntraffic, double tick_dt, ControlsInput *out);
/* The controls settings an AI car uses (auto shift, aids, linear steering). */
void ai_controls_config(ControlsConfig *c);

#endif
