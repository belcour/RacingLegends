#include "race/controls.h"

#include <math.h>
#include <string.h>

#define CLASSIC_TICK_RATE 36.0  /* the original's control tick; per-tick constants below */
#define CLASSIC_STEP (1.0 / 288.0)
#define R_PI_F 3.1415927410125732 /* the original's float π (0x53ab70, 0x4a38f0) */

/* 0x4a3110 / 0x4a32a0: keyboard pedal ramps, 1/18 per tick up and 1/6 down. */
#define KEY_PEDAL_UP (36.0 / 18.0)
#define KEY_PEDAL_DOWN (36.0 / 6.0)
/* Aids: the allowed pedal rise per tick is k·g(slip), g = 1 at zero slip. */
#define TRACTION_AID_RATE (0.0625 * 36.0) /* 0x4a3110 */
#define BRAKE_AID_RATE (0.125 * 36.0)     /* 0x4a32a0 */
#define AID_SLIP_KNEE 1.6
#define BRAKE_AID_MIN_SPEED 11.0          /* m/s: below, the aid just scales the pedal by 0.9 */
/* 0x4a38f0: on-centre steering compliance. */
#define COMPLIANCE_MAX_ANGLE 0.0418879203 /* 0x55d378: 2.4° */
#define COMPLIANCE_MAX_FY 1500.0          /* 0x55d374 */
#define COMPLIANCE_GAIN 0.6               /* 0x55d37c */
#define COMPLIANCE_RATIO 0.2              /* 0x55d370 */
#define COMPLIANCE_DERIV 0.1              /* 0x55d380, per 1/288 s step */
/* 0x4a3bc0: shift timings (s). */
#define SHIFT_REACH 0.13
#define SHIFT_REACH_QUICK 0.02            /* hand still on the lever after a downshift */
#define SHIFT_NEUTRAL 0.09f               /* 0x55d2f0 */
#define SHIFT_CLUTCH_OPEN 0.15f           /* 0x55d2f4 */
#define SHIFT_RETURN 0.2
#define SHIFT_HAND_ON_LEVER 0.8
#define SHIFT_BLIP 0.5
#define SHIFT_BLIP_TIME 0.2f
#define SHIFT_BLIP_RPM 1800.0
/* 0x4a4010: clutch engagement rate limits (1/s). */
#define CLUTCH_RELEASE_RATE 10.0
#define CLUTCH_ENGAGE_RATE 4.0
#define CLUTCH_ENGAGE_RATE_SLOW 1.0
#define WHEEL_SPEED_FACTOR 0.6818182      /* 0x4a46b0: |ω_LF|·this, compared with 10 */

/* 0x559178: lever position per gear (presentation). */
static const int lever_table[8] = {0, 4, 1, 1, 2, 2, 3, 3};
/* 0x55d388: auto upshift at this fraction of the redline, per gear. */
static const double upshift_fraction[8] = {0, 0, 0.75f, 0.8f, 0.85f, 0.87f, 0.87f, 0.9f};

static double clamp(double x, double lo, double hi) { return x < lo ? lo : x > hi ? hi : x; }
static int steps_for(double t, double dt) { return (int)(t / dt); } /* ftol(t/dt) */

void controls_reset_shift(Controls *c)
{
    c->throttle_override = -1.0;
    c->clutch_override = -1.0;
    c->shift_phase = 0;
    c->arm = 0;
    c->arm_timer = 0;
    c->lever = 4;
    c->gear = CTL_GEAR_NEUTRAL;
}

void controls_init(Controls *c)
{
    memset(c, 0, sizeof *c);
    c->inputs[CTL_IN_GEAR] = 1.0;
    controls_reset_shift(c);
    c->clutch_limited = 1.0; /* static initial value of 0x55d328 */
    c->fb_load = 1500.0;     /* static initial value of 0x55d2cc */
}

double controls_rpm(double engine_omega)
{
    double rpm = engine_omega * 9.549296;
    if (rpm < 140.0)
        return 140.0;
    return rpm > 16000.0 ? 16000.0 : rpm;
}

double controls_steer_ratio(const ControlsConfig *cfg, double speed)
{
    double r = cfg->steer_ratio;
    if (cfg->low_speed_steer && r >= 7.0 && speed <= 31.27) {
        if (speed > 11.16 && r > 7.0)
            return r - (r - 7.0) * (31.27 - speed) * 0.0497265;
        if (r > 7.0)
            r = 7.0;
    }
    return r;
}

void controls_feedback_add(ControlsSteerFeedback *fb, int wheel, double slip_angle, double fz,
                           double fy, double mz)
{
    fb->slip[wheel] += slip_angle;
    fb->fz[wheel] += fz;
    fb->fy[wheel] += fy;
    fb->mz[wheel] += mz;
    fb->count[wheel]++;
}

/* Keyboard ramp shared by throttle and brake. */
static double key_ramp(double target, double prev, double tick_dt)
{
    double v = prev;
    if (target > prev)
        v = prev + KEY_PEDAL_UP * tick_dt;
    else if (target < prev)
        v = prev - KEY_PEDAL_DOWN * tick_dt;
    return clamp(v, 0.0, 1.0);
}

/* 0x4a2fc0 */
static double filter_steer(const Controls *c, const ControlsInput *in, double speed, double tick_dt)
{
    if (!in->steer_digital)
        return in->steer;
    double k = tick_dt * CLASSIC_TICK_RATE; /* the rates below are per 36 Hz tick */
    double centre = speed >= 8.93376 ? 7.7867613 / (speed + 50.96441) : speed * 0.014551544;
    double step = (centre + 2.6738951 / (speed + 32.20309)) * k;
    centre *= k;
    double s = c->steer;
    if (in->steer > 0.0)
        s += step;
    else if (in->steer < 0.0)
        s -= step;
    if (s >= 0.0) {
        s -= centre;
        if (s < 0.0)
            s = 0.0;
    } else {
        s += centre;
        if (s > 0.0)
            s = 0.0;
    }
    return clamp(s, -1.0, 1.0);
}

static double aid_gain(double slip, double over)
{
    return slip <= AID_SLIP_KNEE ? (AID_SLIP_KNEE - slip) * 0.625 : (slip - AID_SLIP_KNEE) * over;
}

/* 0x4a3110 with the traction aid */
static double filter_throttle(const Controls *c, const ControlsConfig *cfg, const ControlsInput *in,
                              const ControlsTickCar *car, double tick_dt)
{
    double v = in->throttle;
    if (in->throttle_digital)
        v = key_ramp(v, c->throttle, tick_dt);
    if ((in->throttle_digital || cfg->traction_aid) && c->gear != CTL_GEAR_NEUTRAL &&
        c->throttle <= v) {
        double s = fmax(fabs(car->rear_slip[0]), fabs(car->rear_slip[1]));
        double lim = c->throttle + aid_gain(s, -0.26315787) * TRACTION_AID_RATE * tick_dt;
        if (lim < 0.0)
            return 0.0;
        if (lim <= v)
            return lim;
    }
    return v;
}

/* 0x4a32a0 with the brake aid */
static double filter_brake(const Controls *c, const ControlsConfig *cfg, const ControlsGates *g,
                           const ControlsInput *in, const ControlsTickCar *car, double tick_dt)
{
    double v = g->brakes_held ? 1.0 : in->brake;
    if (in->brake_digital)
        v = key_ramp(v, c->brake, tick_dt);
    if ((!in->brake_digital && !cfg->brake_aid) || v < c->brake)
        return v;
    if (car->speed <= BRAKE_AID_MIN_SPEED)
        return v * 0.9;
    double s = car->brake_slip[0];
    for (int i = 1; i < 4; i++)
        s = fmax(s, car->brake_slip[i]);
    double lim = c->brake + aid_gain(s, -0.31249997) * BRAKE_AID_RATE * tick_dt;
    if (lim < 0.0)
        return 0.0;
    return v < lim ? v : lim;
}

/* 0x4a3490 */
static double filter_clutch(const Controls *c, const ControlsConfig *cfg, const ControlsInput *in,
                            const ControlsTickCar *car)
{
    if (car->power_fraction <= 0.001)
        return 0.0;
    if (cfg->auto_shift)
        return 1.0;
    if (fabs(car->lf_omega * WHEEL_SPEED_FACTOR) < 10.0 && c->throttle < 0.2)
        return 0.0; /* anti-stall: open when slow and off the throttle */
    return 1.0 - in->clutch;
}

/* 0x4a3500 */
static void read_shift_buttons(Controls *c, const ControlsConfig *cfg, const ControlsGates *g,
                               const ControlsInput *in)
{
    if (g->brakes_held) {
        c->req_up = c->req_down = false;
        c->req_h = true;
        c->req_h_gear = CTL_GEAR_NEUTRAL;
        return;
    }
    if (!cfg->h_pattern) {
        c->req_up = in->shift_up;
        c->req_down = in->shift_down;
        c->req_h = false;
        return;
    }
    c->req_up = c->req_down = c->req_h = false;
    if (in->h_gear >= 0 && in->h_gear <= 7) {
        c->req_h = true;
        c->req_h_gear = in->h_gear;
    }
}

/* 0x4a2bf0 / 0x4a2c20: start a shift if the hand is free. */
static void request_shift(Controls *c, int phase)
{
    if (c->arm == 0 || c->arm == 3 || c->arm == 4) {
        c->shift_phase = phase;
        c->arm_timer = 0;
    }
}

/* 0x4a3680 */
static void auto_shift(Controls *c, const ControlsConfig *cfg, const ControlsTickCar *car)
{
    double rpm = controls_rpm(car->engine_omega);
    bool h = cfg->h_pattern;
    if (c->gear == CTL_GEAR_REVERSE) {
        if ((!h && c->req_up) || (h && c->req_h && c->req_h_gear > 0))
            request_shift(c, 1);
        return;
    }
    if (c->gear == CTL_GEAR_NEUTRAL) {
        bool want_reverse = (!h && c->req_down) || (h && c->req_h && c->req_h_gear == 0);
        if (!want_reverse) {
            if (rpm <= cfg->redline * 0.185567006 || c->run_throttle <= 0.2)
                return;
            if (h)
                c->req_h_gear = CTL_GEAR_FIRST;
            request_shift(c, 1);
            return;
        }
    } else if (c->gear != CTL_GEAR_FIRST || rpm >= 500.0 || c->run_throttle >= 0.2) {
        int g = c->gear;
        /* rpm the engine would turn at this speed in this gear (0.93·r effective radius) */
        double pred = cfg->setup_ratios[g] * cfg->final_drive * car->speed * 60.0 /
                      ((cfg->rear_radius[0] + cfg->rear_radius[1]) * 2.9216812);
        if (upshift_fraction[g] * cfg->redline < pred) {
            if (h)
                c->req_h_gear = g + 1;
            request_shift(c, 1);
            return;
        }
        /* Downshift threshold from the engine's default ratios, current over two gears below
         * (as the original indexes them), first and second gear special-cased. */
        double down;
        if (g < 4)
            down = g == 3 ? cfg->redline * 0.5 : 0.0;
        else
            down = cfg->engine_ratios[g] / cfg->engine_ratios[g - 2] * cfg->redline;
        if (down * 0.9 <= pred)
            return;
        if (h)
            c->req_h_gear = g - 1;
    } else if (h) {
        c->req_h_gear = CTL_GEAR_NEUTRAL;
    }
    request_shift(c, 5);
}

void controls_tick(Controls *c, const ControlsConfig *cfg, const ControlsGates *gates,
                   const ControlsInput *in, const ControlsTickCar *car, int substeps,
                   double tick_dt)
{
    double step_dt = tick_dt / substeps;
    /* FUN_004a2c90: filters */
    if (!gates->driving) {
        c->steer = 0.0;
        c->throttle = 0.0;
        c->brake = 0.6;
        c->clutch = 1.0;
        if (!gates->game_running)
            controls_reset_shift(c);
        c->req_up = c->req_down = c->req_h = false;
    } else {
        c->steer = filter_steer(c, in, car->speed, tick_dt);
        c->throttle = filter_throttle(c, cfg, in, car, tick_dt);
        c->brake = filter_brake(c, cfg, gates, in, car, tick_dt);
        c->clutch = filter_clutch(c, cfg, in, car);
        read_shift_buttons(c, cfg, gates, in);
        if (car->speed < 0.1 && c->brake < 0.36)
            c->brake = 0.36; /* hold the car when stopped */
        /* starter animation (no torque) */
        double rate = 1.0 / tick_dt;
        if (!in->starter) {
            if (c->arm == 6) {
                c->starter_ticks = (int)(rate * 0.5);
                c->arm = 7;
            }
        } else if (c->arm == 3) {
            c->arm_timer = steps_for(0.2, step_dt);
            c->arm = 4;
        } else if (c->arm == 0) {
            c->starter_ticks = (int)(rate * 0.2);
            c->arm = 5;
        }
    }
    /* 0x4a2c50 */
    if (c->starter_ticks != 0 && --c->starter_ticks == 0) {
        if (c->arm == 5)
            c->arm = 6;
        else if (c->arm == 7)
            c->arm = 0;
    }

    /* Steering target: y is left, so the right-positive input is negated. */
    double s = -c->steer;
    if (cfg->steer_nonlinearity != 0.0) {
        double e = cfg->steer_nonlinearity + 1.0;
        s = s > 0.0 ? pow(s, e) : -pow(-s, e);
    }
    double delta = s * R_PI_F / controls_steer_ratio(cfg, car->speed);

    /* Targets (pedals squared) spread over the sub-steps from the previous tick's targets. */
    double thr = c->throttle * c->throttle, brk = c->brake * c->brake;
    c->run_clutch = c->prev_clutch;
    c->run_steer = c->prev_steer;
    c->run_throttle = c->prev_throttle;
    c->run_brake = c->prev_brake;
    c->inc_clutch = (c->clutch - c->prev_clutch) / substeps;
    c->inc_throttle = (thr - c->prev_throttle) / substeps;
    c->inc_brake = (brk - c->prev_brake) / substeps;
    c->inc_steer = (delta - c->prev_steer) / substeps;
    c->prev_clutch = c->clutch;
    c->prev_throttle = thr;
    c->prev_brake = brk;
    c->prev_steer = delta;
    c->steer_target = delta;

    if (c->shift_phase != 0)
        return;
    if (cfg->auto_shift) {
        auto_shift(c, cfg, car);
        return;
    }
    int dir;
    if (!cfg->h_pattern)
        dir = (int)c->req_up - (int)c->req_down;
    else
        dir = !c->req_h ? 0 : c->gear < c->req_h_gear ? 1 : c->req_h_gear < c->gear ? -1 : 0;
    c->req_up = c->req_down = c->req_h = false;
    if (dir > 0)
        request_shift(c, 1);
    else if (dir < 0)
        request_shift(c, 5);
}

/* Arm a phase timer: the phase after this one runs N + 1 sub-steps later. */
static void arm_timer(Controls *c, int arm, double t, double dt)
{
    c->arm = arm;
    c->arm_timer = steps_for(t, dt);
}

/* 0x4a3bc0: shift state machine, then the overrides and the clutch limiter (0x4a4010). */
static void shift_substep(Controls *c, const ControlsConfig *cfg, const ControlsStepCar *car,
                          double dt, double *throttle, double *clutch)
{
    if (c->arm_timer != 0) {
        if (--c->arm_timer == 0) {
            if (c->arm == 3)
                arm_timer(c, 4, SHIFT_RETURN, dt);
            else if (c->arm == 4)
                c->arm = 0;
        }
    } else {
        switch (c->shift_phase) {
        case 1: /* upshift: reach for the lever */
            c->target_gear = cfg->h_pattern ? c->req_h_gear : c->gear + 1;
            if (c->target_gear <= cfg->forward_gears + 1) {
                arm_timer(c, 1, SHIFT_REACH, dt);
                c->shift_phase = 2;
                if (cfg->auto_shift)
                    c->throttle_override = 0.0; /* lift during the shift */
            } else {
                c->shift_phase = 0;
            }
            break;
        case 2: /* out of gear */
        case 6:
            c->lever = lever_table[c->gear & 7];
            c->gear = CTL_GEAR_NEUTRAL;
            if (c->shift_phase == 2) {
                arm_timer(c, 2, SHIFT_NEUTRAL, dt);
                c->shift_phase = 3;
            } else {
                if (controls_rpm(car->engine_omega) > SHIFT_BLIP_RPM && c->target_gear > 1) {
                    c->blip_time = SHIFT_BLIP_TIME;
                    c->throttle_override = SHIFT_BLIP;
                }
                arm_timer(c, 2, c->blip_time, dt);
                c->shift_phase = 7;
            }
            break;
        case 3: /* across the gate */
            c->lever = lever_table[c->target_gear & 7];
            arm_timer(c, 2, SHIFT_NEUTRAL, dt);
            c->shift_phase = 4;
            break;
        case 4: /* upshift engaged */
            c->gear = c->target_gear;
            c->gear_changed = true;
            arm_timer(c, 4, SHIFT_RETURN, dt);
            c->shift_phase = 0;
            if (cfg->auto_shift)
                c->throttle_override = -1.0;
            break;
        case 5: /* downshift: reach (quickly if the hand is still on the lever) */
            c->target_gear = cfg->h_pattern ? c->req_h_gear : c->gear - 1;
            if (c->target_gear >= 0) {
                if (c->arm == 3)
                    arm_timer(c, 2, SHIFT_REACH_QUICK, dt);
                else
                    arm_timer(c, 1, SHIFT_REACH, dt);
                c->shift_phase = 6;
            } else {
                c->shift_phase = 0;
            }
            break;
        case 7: /* end of blip, clutch open */
            c->lever = lever_table[c->target_gear & 7];
            c->throttle_override = -1.0;
            c->clutch_override = 0.0;
            arm_timer(c, 2, SHIFT_CLUTCH_OPEN, dt);
            c->shift_phase = 8;
            break;
        case 8: /* downshift engaged */
            c->gear = c->target_gear;
            c->gear_changed = true;
            c->clutch_override = -1.0;
            if (c->target_gear < 3)
                arm_timer(c, 4, SHIFT_RETURN, dt);
            else
                arm_timer(c, 3, SHIFT_HAND_ON_LEVER, dt);
            c->shift_phase = 0;
            break;
        default:
            break;
        }
    }
    if (c->throttle_override >= 0.0)
        *throttle = c->throttle_override;
    if (c->clutch_override >= 0.0)
        *clutch = c->clutch_override;

    /* 0x4a4010 */
    double lim = c->clutch_limited;
    if (*clutch < lim) {
        lim -= dt * CLUTCH_RELEASE_RATE;
        if (lim < *clutch)
            lim = *clutch;
        *clutch = c->clutch_limited = lim;
    } else if (lim < *clutch) {
        double rate = fabs(car->lf_omega * WHEEL_SPEED_FACTOR) >= 10.0 ? CLUTCH_ENGAGE_RATE
                                                                        : CLUTCH_ENGAGE_RATE_SLOW;
        lim += rate * dt;
        if (*clutch < lim)
            lim = *clutch;
        *clutch = c->clutch_limited = lim;
    }
}

/* 0x4a4500: average the front-tyre samples of the last step and reset them. */
static void average_feedback(Controls *c, ControlsSteerFeedback *fb)
{
    ControlsSteerFeedback zero;
    memset(&zero, 0, sizeof zero);
    if (!fb)
        fb = &zero;
    double f0 = 0.0, w = 0.0, f1 = 0.0;
    if (fb->count[0] >= 1) {
        f0 = 1.0 / fb->count[0];
        w = fb->fz[0] / (fb->fz[0] + fb->fz[1]);
    }
    if (fb->count[1] >= 1)
        f1 = 1.0 / fb->count[1];
    c->fb_load = fmin(f1 * fb->fz[1] + f0 * fb->fz[0], 1500.0);
    c->fb_slip = (1.0 - w) * f1 * fb->slip[1] + f0 * w * fb->slip[0];
    c->fb_fy = f0 * fb->fy[0] + f1 * fb->fy[1];
    c->fb_mz = f1 * fb->mz[1] + f0 * fb->mz[0];
    memset(fb, 0, sizeof *fb);
}

void controls_substep(Controls *c, const ControlsConfig *cfg, const ControlsStepCar *car,
                      ControlsSteerFeedback *fb, double dt, double out[CTL_INPUTS])
{
    double in[CTL_INPUTS] = {0};
    c->time += dt;
    c->run_throttle += c->inc_throttle;
    c->run_steer += c->inc_steer;
    average_feedback(c, fb);

    /* On-centre compliance: near straight ahead, with throttle and front load, the wheels follow
     * the front slip angle a little (0x4a38f0). */
    double d = c->run_steer, k = 0.0;
    if (fabs(d) <= COMPLIANCE_MAX_ANGLE && fabs(c->fb_fy) <= COMPLIANCE_MAX_FY) {
        double cf = cos(c->fb_fy * R_PI_F / (COMPLIANCE_MAX_FY + COMPLIANCE_MAX_FY));
        double cd = cos(d * R_PI_F / (COMPLIANCE_MAX_ANGLE + COMPLIANCE_MAX_ANGLE));
        k = (c->run_throttle * cf * cf * c->fb_load / COMPLIANCE_MAX_FY) * (cd * cd * COMPLIANCE_GAIN);
    }
    double comp = k * c->fb_slip;
    if (fabs(comp) > COMPLIANCE_MAX_ANGLE)
        comp = comp < 0.0 ? -COMPLIANCE_MAX_ANGLE : COMPLIANCE_MAX_ANGLE;
    double gain = 1.0 / (1.0 - k * COMPLIANCE_RATIO);
    double clutch = c->run_clutch + c->inc_clutch;
    /* derivative term: 0.1 of the change per 1/288 s step in the original */
    double deriv = (comp - c->compliance_prev) * COMPLIANCE_DERIV * (CLASSIC_STEP / dt);
    double steer = gain * d - comp + deriv;
    c->run_brake += c->inc_brake;
    in[CTL_IN_STEER_LF] = steer - cfg->toe[0];
    in[CTL_IN_STEER_RF] = cfg->toe[1] + steer;
    in[CTL_IN_THROTTLE] = c->run_throttle;
    in[CTL_IN_BRAKE] = c->run_brake;
    c->run_clutch = clutch;
    c->compliance_prev = comp;

    shift_substep(c, cfg, car, dt, &in[CTL_IN_THROTTLE], &clutch);
    in[CTL_IN_CLUTCH] = clutch;
    in[CTL_IN_GEAR] = (double)c->gear;

    /* rev limiter (the idle term of the torque is not limited) */
    double rpm = controls_rpm(car->engine_omega);
    if (cfg->redline < rpm)
        in[CTL_IN_THROTTLE] *= 200.0 / (rpm + 200.0 - cfg->redline);

    memcpy(c->inputs, in, sizeof in);
    if (out)
        memcpy(out, in, sizeof in);
}
