/* race/controls: the player's control pipeline — pedal/steering filters, driving aids, the
 * per-tick targets spread over the physics sub-steps, the gear-shift state machine, auto-shift,
 * the clutch rate limiter and the rev limiter — producing the multibody's input cells.
 *
 * Original: per tick FUN_004a2770 (filters FUN_004a2c90: steering 0x4a2fc0, throttle 0x4a3110 with
 * the traction aid, brake 0x4a32a0 with the brake aid, clutch 0x4a3490, shift buttons 0x4a3500;
 * steering ratio 0x4a4790; auto-shift 0x4a3680), per sub-step FUN_004a38f0 (interpolation,
 * steering compliance, shift machine 0x4a3bc0, clutch limiter 0x4a4010, rev limiter). See
 * ARCHITECTURE.md "Drivetrain, brakes, shifting, controls".
 *
 * Rates: the original's per-tick constants are converted to per-second rates at their definition
 * and applied with the tick length; the tick targets are spread linearly over however many
 * sub-steps the caller runs; shift timers are seconds counted in sub-steps with the original's
 * ftol(t/dt) rounding at the caller's dt; starter timers are counted in ticks with
 * ftol(rate·t). With a 36 Hz tick and 8 sub-steps this is exactly the original.
 *
 * Gears are numbered like the original's 0x55d2ec: 0 reverse, 1 neutral, 2 first, ... The state
 * is per car (no globals). Output cells (CTL_IN_*) follow the multibody's input cells
 * 0x7be708.. (FUN_004af000 copies 0x78abf8..). */
#ifndef GPL_RACE_CONTROLS_H
#define GPL_RACE_CONTROLS_H

#include <stdbool.h>

enum {
    CTL_IN_STEER_LF, CTL_IN_STEER_RF, CTL_IN_THROTTLE, CTL_IN_BRAKE, CTL_IN_CLUTCH, CTL_IN_GEAR,
    CTL_IN_6, CTL_IN_7, CTL_IN_8, CTL_INPUTS /* 6-8 are always 0 */
};

enum { CTL_GEAR_REVERSE = 0, CTL_GEAR_NEUTRAL = 1, CTL_GEAR_FIRST = 2 };

/* Raw driver inputs for one control tick (the original's control channels). */
typedef struct ControlsInput {
    double clutch;          /* ch 4: pedal 0..1 (1 = pressed, disengaged) */
    double throttle;        /* ch 5: 0..1 */
    double brake;           /* ch 6: 0..1 */
    double steer;           /* ch 8 − ch 7: −1 (left) .. +1 (right) */
    bool throttle_digital;  /* channel not analog: keyboard ramps (and the aid always on) */
    bool brake_digital;
    bool steer_digital;     /* keyboard steering: only the sign of steer counts */
    bool shift_up;          /* ch 0xc (sequential) */
    bool shift_down;        /* ch 0xb */
    int h_gear;             /* H-pattern request (ch 0xd..0x14 → gear 0..7), −1 = none */
    bool starter;           /* ch 0x18 */
} ControlsInput;

/* Settings and car data the pipeline reads. */
typedef struct ControlsConfig {
    bool auto_shift;           /* 0x55d2e4 == 0 */
    bool h_pattern;            /* 0x78ae68 */
    bool traction_aid;         /* 0x78ae64 */
    bool brake_aid;            /* 0x78ae60 */
    bool low_speed_steer;      /* profile "steer_ratio" 0x55d318 (default on) */
    double steer_nonlinearity; /* 0x55d2d8, 0..1: steer' = sign·|steer|^(1 + k) */
    double steer_ratio;        /* setup 0x22b (:1) */
    double toe[2];             /* LF/RF steer offsets 0x78ab78 (= toe·0.5 rad, plus damage) */
    int forward_gears;         /* engine +0x94 */
    double redline;            /* engine +0x10 */
    double engine_ratios[8];   /* engine +0x98: default ratios R, N, 1..6 (auto downshift) */
    double setup_ratios[8];    /* setup 0x1d3: R, N, 1..6 (auto upshift rpm prediction) */
    double final_drive;        /* setup 0x1f3 */
    double rear_radius[2];     /* free radius of the LR/RR tyre records (auto-shift) */
} ControlsConfig;

/* Game-state gates (the original reads them from the game/session objects). */
typedef struct ControlsGates {
    bool driving;      /* game state 3, controls enabled (0x78ae14 clear), view on own car */
    bool game_running; /* game state 3 (otherwise the shift state is reset, 0x4a1700) */
    bool brakes_held;  /* session phase 1 or driving not allowed: full brake, neutral request */
} ControlsGates;

/* Car state read at the control tick. */
typedef struct ControlsTickCar {
    double speed;              /* |v| m/s (0x4a4720) */
    double engine_omega;       /* crank ω rad/s (state 34) */
    double lf_omega;           /* LF wheel spin rate (state 18) */
    double power_fraction;     /* engine pf (+0x80) */
    double rear_slip[2];       /* tyre state +0x84 (slip_x_sum) of LR, RR, reset every tick */
    double brake_slip[4];      /* tyre state +0x8c (slip_sum) of all four wheels */
} ControlsTickCar;

/* Car state read at each sub-step (the previous step's readout). */
typedef struct ControlsStepCar {
    double engine_omega;
    double lf_omega;
} ControlsStepCar;

/* Front-tyre accumulators for the on-centre steering compliance (0x4a4640, averaged and reset
 * every sub-step by 0x4a4500). The tyre model adds one sample per front-wheel evaluation. */
typedef struct ControlsSteerFeedback {
    double slip[2], fz[2], fy[2], mz[2]; /* sums of slip angle, Fz, Fy, aligning moment */
    int count[2];
} ControlsSteerFeedback;

/* Per-car control state. */
typedef struct Controls {
    /* filtered per-tick values */
    double steer;             /* 0x78ac78: −1..1 */
    double throttle;          /* 0x78ac28 */
    double brake;             /* 0x78ae0c */
    double clutch;            /* 0x78ae10: engagement */
    double steer_target;      /* 0x78ac3c: road-wheel angle target (rad) */
    /* targets of the previous tick and per-sub-step increments */
    double prev_throttle, prev_brake, prev_clutch, prev_steer; /* add0, add4, add8, adec */
    double run_throttle, run_brake, run_clutch, run_steer;     /* ae00, ac04, ad80, ac70 */
    double inc_throttle, inc_brake, inc_clutch, inc_steer;     /* ac2c, abbc, adbc, adf0 */
    /* steering compliance */
    double fb_slip, fb_load, fb_fy, fb_mz;  /* ae24, 0x55d2cc, ae28, ae30 (Mz: for FFB) */
    double compliance_prev;                  /* ae8c */
    /* clutch rate limiter */
    double clutch_limited;    /* 0x55d328 */
    /* gearbox and shift machine */
    int gear;                 /* 0x55d2ec */
    int shift_phase;          /* 0x78ac7c: 0 idle, 1-4 upshift, 5-8 downshift */
    int arm;                  /* 0x78adfc: hand animation state */
    int arm_timer;            /* 0x78adf4: sub-steps */
    int target_gear;          /* 0x78ac34 */
    int starter_ticks;        /* 0x78ad78 */
    int lever;                /* 0x55d2e8: lever position (presentation) */
    double throttle_override; /* 0x55d2dc: < 0 = none */
    double clutch_override;   /* 0x55d2e0 */
    double blip_time;         /* 0x78ad84: 0 until the first blip, then 0.2 s */
    bool req_up, req_down, req_h; /* 0x78ad90..92 */
    int req_h_gear;           /* 0x78ad93 */
    bool gear_changed;        /* 0x78ae78: set on every gear engagement; the caller clears it */
    double time;              /* 0x78ae58 */
    double inputs[CTL_INPUTS];/* last sub-step's input cells (0x78abf8) */
} Controls;

/* 0x4a1650: reset for a new car (inputs zero, neutral). */
void controls_init(Controls *c);
/* 0x4a1700: reset the shift state (neutral, no override). */
void controls_reset_shift(Controls *c);
/* 0x4a4790: effective steering ratio at speed (low-speed override to 7:1). */
double controls_steer_ratio(const ControlsConfig *cfg, double speed);
/* Add one front-tyre sample (0x4a4640); wheel 0 = LF, 1 = RF. */
void controls_feedback_add(ControlsSteerFeedback *fb, int wheel, double slip_angle, double fz,
                           double fy, double mz);
/* FUN_004a2770: one control tick of length tick_dt (1/36 s classic) followed by `substeps`
 * physics steps. */
void controls_tick(Controls *c, const ControlsConfig *cfg, const ControlsGates *gates,
                   const ControlsInput *in, const ControlsTickCar *car, int substeps,
                   double tick_dt);
/* FUN_004a38f0 (control part): one physics sub-step of length dt; consumes and resets the
 * steering feedback (may be NULL = no samples) and writes the 9 input cells to out (and
 * c->inputs). */
void controls_substep(Controls *c, const ControlsConfig *cfg, const ControlsStepCar *car,
                      ControlsSteerFeedback *fb, double dt, double out[CTL_INPUTS]);
/* 0x4a46e0: rpm used by the controls: ω·9.549296 clamped to [140, 16000]. */
double controls_rpm(double engine_omega);

#endif
