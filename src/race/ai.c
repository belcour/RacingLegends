/* race/ai: clean AI driver (see ai.h). */
#include "race/ai.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define G 9.80665
#define VMAX_CAP 100.0          /* m/s: above any 1967 car's top speed */
#define ROAD_SCAN 40.0          /* m: lateral search for the asphalt edges */
#define ROAD_MARGIN 1.3         /* m: lane limit inside the asphalt edge */
#define LANE_RATE 1.6           /* m/s: lateral lane change */
#define PASS_OFFSET 3.6         /* m: lateral offset to pass a car */
#define CAR_WIDTH 2.3           /* m: lateral overlap */
#define LOOK_AHEAD 60.0         /* m: traffic considered ahead */
#define FOLLOW_GAP 9.0          /* m: following distance at equal speed */
#define ALONGSIDE 9.0           /* m: along-track window of "alongside" */
#define SLOW_SPEED 10.0         /* m/s: below this for SLOW_RESET s after the start = in trouble */
#define SLOW_RESET 8.0
#define OFFROAD_SPEED 15.0      /* m/s: target speed off the asphalt */
#define OFFROAD_FAR 6.0         /* m beyond the asphalt edge ... */
#define OFFROAD_RESET 3.0       /* ... for this long (s): re-place */
#define YAW_KP 0.04             /* rad of road-wheel angle per rad/s of yaw-rate error */
#define YAW_KI 0.12             /* rad per rad of accumulated yaw error */
#define YAW_I_MAX 0.04          /* rad */
#define SLIP_EXTRA_MAX 0.07     /* rad: road-wheel angle beyond the geometric one, same direction */
#define COUNTER_MAX 0.15        /* rad: countersteer */
#define AI_STATE_YAW_RATE 12    /* car state readout: body z rate (FUN_004af140 order) */

static bool is_road(int kind) { return kind >= 1 && kind <= 3; }

static double wrap(double d, double len)
{
    if (len <= 0.0)
        return d;
    d = fmod(d, len);
    return d < 0.0 ? d + len : d;
}

/* Signed distance from a to b along the track, (−len/2, len/2]. */
static double gap(double a, double b, double len)
{
    double g = wrap(b - a, len);
    return g > len * 0.5 ? g - len : g;
}

bool ai_plan_build(AiPlan *p, const Track *t, double lane)
{
    memset(p, 0, sizeof *p);
    p->length = track_length(t);
    p->step = AI_PLAN_STEP;
    p->lane = lane;
    p->n = (int)ceil(p->length / p->step);
    if (p->n < 3)
        return false;
    p->vmax = calloc((size_t)p->n, sizeof *p->vmax);
    p->road_lo = calloc((size_t)p->n, sizeof *p->road_lo);
    p->road_hi = calloc((size_t)p->n, sizeof *p->road_hi);
    p->vcorner = calloc((size_t)p->n, sizeof *p->vcorner);
    RV3 *pos = calloc((size_t)p->n, sizeof *pos);
    RV3 *nrm = calloc((size_t)p->n, sizeof *nrm);
    if (!p->vmax || !p->vcorner || !p->road_lo || !p->road_hi || !pos || !nrm) {
        free(pos);
        free(nrm);
        ai_plan_free(p);
        return false;
    }
    int hint = 0;
    for (int i = 0; i < p->n; i++) {
        double s = i * p->step;
        TrackPos tp;
        if (track_point(t, s, lane, &hint, &tp)) {
            pos[i] = rv3(tp.x, tp.y, tp.z);
            nrm[i] = tp.normal;
        } else {
            pos[i] = i ? pos[i - 1] : rv3(0, 0, 0);
            nrm[i] = rv3(0, 0, 1);
        }
        /* asphalt edges around the lane */
        double lo = lane, hi = lane;
        int h2 = hint;
        for (double l = lane; l >= lane - ROAD_SCAN; l -= 0.5) {
            if (!track_point(t, s, l, &h2, &tp) || !is_road(tp.kind))
                break;
            lo = l;
        }
        for (double l = lane; l <= lane + ROAD_SCAN; l += 0.5) {
            if (!track_point(t, s, l, &h2, &tp) || !is_road(tp.kind))
                break;
            hi = l;
        }
        p->road_lo[i] = (float)lo;
        p->road_hi[i] = (float)hi;
    }
    for (int i = 0; i < p->n; i++) {
        RV3 a = pos[(i + p->n - 1) % p->n], b = pos[i], c = pos[(i + 1) % p->n];
        double abx = b.x - a.x, aby = b.y - a.y, bcx = c.x - b.x, bcy = c.y - b.y;
        double acx = c.x - a.x, acy = c.y - a.y;
        double cross = abx * bcy - aby * bcx;
        double la = hypot(abx, aby), lb = hypot(bcx, bcy), lc = hypot(acx, acy);
        double v = VMAX_CAP;
        if (la > 0 && lb > 0 && lc > 0 && fabs(cross) > 1e-9) {
            double kappa = 2.0 * fabs(cross) / (la * lb * lc);
            /* unit horizontal direction towards the turn's centre */
            double tx = acx / lc, ty = acy / lc;
            double cx = cross > 0 ? -ty : ty, cy = cross > 0 ? tx : -tx;
            double sn = nrm[i].x * cx + nrm[i].y * cy, cs = nrm[i].z;
            double den = kappa * (cs - AI_MU * sn);
            if (den > 1e-9)
                v = fmin(VMAX_CAP, sqrt(fmax(0.0, G * (sn + AI_MU * cs) / den)));
        }
        p->vmax[i] = p->vcorner[i] = (float)v;
    }
    for (int pass = 0; pass < 2; pass++) /* braking, backwards around the lap */
        for (int i = p->n - 1; i >= 0; i--) {
            double next = p->vmax[(i + 1) % p->n];
            double lim = sqrt(next * next + 2.0 * AI_BRAKE_DECEL * p->step);
            if (p->vmax[i] > lim)
                p->vmax[i] = (float)lim;
        }
    free(pos);
    free(nrm);
    return true;
}

void ai_plan_free(AiPlan *p)
{
    free(p->vmax);
    free(p->vcorner);
    free(p->road_lo);
    free(p->road_hi);
    memset(p, 0, sizeof *p);
}

static int plan_index(const AiPlan *p, double dlong)
{
    int i = (int)(wrap(dlong, p->length) / p->step);
    return i < 0 ? 0 : i >= p->n ? p->n - 1 : i;
}

double ai_plan_speed(const AiPlan *p, double dlong) { return p->vmax[plan_index(p, dlong)]; }

double ai_plan_corner(const AiPlan *p, double dlong) { return p->vcorner[plan_index(p, dlong)]; }

void ai_plan_road(const AiPlan *p, double dlong, double *lo, double *hi)
{
    int i = plan_index(p, dlong);
    *lo = p->road_lo[i];
    *hi = p->road_hi[i];
}

void ai_controls_config(ControlsConfig *c)
{
    c->auto_shift = true;
    c->traction_aid = true;
    c->brake_aid = true;
    c->low_speed_steer = true;
    c->steer_nonlinearity = 0.0; /* linear: the driver inverts the ratio exactly */
}

void ai_init(AiDriver *d, const AiConfig *cfg)
{
    memset(d, 0, sizeof *d);
    d->cfg = *cfg;
    if (d->cfg.skill <= 0.0)
        d->cfg.skill = 0.9;
    d->lane_target = d->lane_cur = cfg->lane;
}

void ai_restart(AiDriver *d, double delay)
{
    d->cfg.start_time = d->time + delay;
    d->want_reset = false;
    d->stuck_time = 0.0;
    d->slow_time = 0.0;
    d->off_time = 0.0;
    d->started = false;
    d->lane_cur = d->dlat;
    d->steer_i = 0.0;
}

/* Is the lane free of other cars around dlong ± span? */
static bool lane_free(const AiDriver *d, const AiTraffic *tr, int n, double lane, double span,
                      double len)
{
    for (int i = 0; i < n; i++) {
        double g = gap(d->dlong, tr[i].dlong, len);
        if (g > -span && g < span * 1.5 && fabs(tr[i].dlat - lane) < CAR_WIDTH)
            return false;
    }
    return true;
}

void ai_drive(AiDriver *d, const Car *car, const Track *t, const AiPlan *plan,
              const AiTraffic *traffic, int ntraffic, double tick_dt, ControlsInput *out)
{
    memset(out, 0, sizeof *out);
    out->h_gear = -1;
    d->time += tick_dt;
    CarView v;
    car_view(car, &v);
    RM3 R = rquat_to_m3(v.rot);
    double speed = v.speed, len = plan->length;
    TrackPos tp;
    if (track_locate(t, v.pos.x, v.pos.y, &d->hint, &tp)) {
        d->dlong = tp.dlong;
        d->dlat = tp.dlat;
    }
    double lo, hi;
    ai_plan_road(plan, d->dlong, &lo, &hi);
    double lane_lo = lo + ROAD_MARGIN, lane_hi = hi - ROAD_MARGIN;

    /* launch: neutral → first gear with the clutch in → clutch out at start_time */
    double ts = d->time - d->cfg.start_time;
    if (ts < 1.0) {
        out->clutch = ts < 0.0 ? 1.0 : 1.0 - ts;
        out->throttle = ts < -0.8 ? 0.0 : ts < 0.0 ? 0.45 : 0.75;
        /* sequential box: pulse the button until first is in (from reverse: R → N → 1) */
        out->shift_up = ts >= -1.0 && ts < 0.0 && car->controls.gear < CTL_GEAR_FIRST &&
                        fmod(ts + 1.0, 0.3) < 0.15;
        if (ts < 0.0) {
            out->brake = 1.0;
            return;
        }
    }

    /* traffic: follow or pass the nearest car ahead in our lane */
    double v_target = ai_plan_speed(plan, d->dlong + speed * 0.3) * d->cfg.skill;
    double lane_goal = r_clamp(d->cfg.lane, lane_lo, lane_hi);
    const AiTraffic *ahead = NULL;
    double ahead_gap = LOOK_AHEAD;
    for (int i = 0; i < ntraffic; i++) {
        double g = gap(d->dlong, traffic[i].dlong, len);
        if (g > 0.0 && g < ahead_gap && fabs(traffic[i].dlat - d->lane_cur) < CAR_WIDTH) {
            ahead = &traffic[i];
            ahead_gap = g;
        }
    }
    if (ahead) {
        double closing = speed - ahead->speed;
        double want = FOLLOW_GAP + fmax(closing, 0.0) * 2.5 + speed * 0.25;
        if (ahead_gap < want + 15.0 && closing > -1.0) {
            double cand[2] = {ahead->dlat + PASS_OFFSET, ahead->dlat - PASS_OFFSET};
            if (fabs(cand[1] - d->cfg.lane) < fabs(cand[0] - d->cfg.lane)) {
                double tmp = cand[0];
                cand[0] = cand[1];
                cand[1] = tmp;
            }
            bool passing = false;
            for (int k = 0; k < 2 && !passing; k++)
                if (cand[k] >= lane_lo && cand[k] <= lane_hi &&
                    lane_free(d, traffic, ntraffic, cand[k], 12.0, len)) {
                    lane_goal = cand[k];
                    passing = true;
                }
            if (!passing)
                v_target = fmin(v_target, ahead->speed + 0.3 * (ahead_gap - FOLLOW_GAP));
        }
    }
    /* cars alongside: keep our side of them while they occupy the lane we want, and the car
     * behind in the pair yields (two-wide grid rows merge into one line this way) */
    for (int i = 0; i < ntraffic; i++) {
        double g = gap(d->dlong, traffic[i].dlong, len);
        if (fabs(g) > ALONGSIDE)
            continue;
        double dl = d->dlat - traffic[i].dlat;           /* > 0: we are on its left */
        double clear = CAR_WIDTH + 0.9;
        bool blocks = fabs(traffic[i].dlat - lane_goal) < clear ||
                      (lane_goal - traffic[i].dlat) * dl < 0.0; /* goal on its other side */
        if (blocks) {
            double side = traffic[i].dlat + (dl >= 0.0 ? clear : -clear);
            if (side < lane_lo || side > lane_hi) /* no room on our side: tuck in behind */
                side = d->dlat;
            lane_goal = r_clamp(side, lane_lo, lane_hi);
            if (g > 0.0) /* it is ahead: drop back */
                v_target = fmin(v_target, traffic[i].speed - 1.5);
        }
    }
    d->lane_target = lane_goal;
    double step = LANE_RATE * tick_dt;
    d->lane_cur += r_clamp(d->lane_target - d->lane_cur, -step, step);
    d->lane_cur = r_clamp(d->lane_cur, lo, hi);

    /* steering: pure pursuit on the lane */
    double look = r_clamp(7.0 + 0.4 * speed, 9.0, 45.0);
    int h2 = d->hint;
    TrackPos target;
    if (track_point(t, d->dlong + look, d->lane_cur, &h2, &target)) {
        double yaw = atan2(R.m[1][0], R.m[0][0]);
        double dx = target.x - v.pos.x, dy = target.y - v.pos.y;
        double dist = hypot(dx, dy);
        double alpha = remainder(atan2(dy, dx) - yaw, 2.0 * R_PI);
        /* pure-pursuit arc → geometric angle, plus a PI loop on the yaw rate that supplies the
         * tyres' slip angles (understeer) and countersteers a slide */
        double kappa = 2.0 * sin(alpha) / fmax(dist, 1.0);
        double yaw_rate = car->readout[AI_STATE_YAW_RATE];
        double err = speed * kappa - yaw_rate;
        d->yaw_err = err;
        if (speed > 5.0)
            d->steer_i = r_clamp(d->steer_i + YAW_KI * err * tick_dt, -YAW_I_MAX, YAW_I_MAX);
        else
            d->steer_i *= 0.9;
        double delta_geo = atan(car->spec->wheelbase * kappa);
        double extra = d->steer_i + YAW_KP * err;
        /* More lock than the geometric angle only adds front slip, and past the tyres' peak
         * (a few degrees) it loses grip: cap it. Countersteer (against the arc) may go further. */
        if (extra * kappa >= 0.0)
            extra = r_clamp(extra, -SLIP_EXTRA_MAX, SLIP_EXTRA_MAX);
        else
            extra = r_clamp(extra, -COUNTER_MAX, COUNTER_MAX);
        double delta = delta_geo + extra;
        double ratio = controls_steer_ratio(&car->ccfg, speed);
        out->steer = r_clamp(-delta * ratio / R_PI, -1.0, 1.0);
    }

    /* off the asphalt: slow down to rejoin (grass grip ≈ 0.6 of the road's) */
    double off_by = fmax(lo - d->dlat, d->dlat - hi);
    if (off_by > 0.5)
        v_target = fmin(v_target, OFFROAD_SPEED);

    /* speed */
    double e = v_target - speed;
    if (ts >= 1.0) {
        out->throttle = e > -0.5 ? r_clamp(0.25 + 0.3 * e, 0.0, 1.0) : 0.0;
        /* friction circle: near the corner's limit there is little grip left for driving */
        double use = speed / fmax(ai_plan_corner(plan, d->dlong) * d->cfg.skill, 1.0);
        out->throttle = fmin(out->throttle, r_clamp(1.6 - 1.2 * use * use, 0.15, 1.0));
        double slide = fabs(d->yaw_err);   /* off the intended arc: ease off, lift in a slide */
        if (slide > 0.08)
            out->throttle *= r_clamp(1.0 - (slide - 0.08) / 0.15, 0.0, 1.0);
        if (slide > 0.35)
            out->brake = 0.0;              /* locked wheels make a spin worse */
        out->brake = e < -1.5 ? r_clamp(-0.12 * (e + 1.5), 0.0, 1.0) : 0.0;
        if (car->controls.gear < CTL_GEAR_FIRST && speed < 3.0)
            d->cfg.start_time = d->time + 1.2; /* out of gear: launch again (stuck timer runs on) */
    }

    /* recovery */
    bool upside = R.m[2][2] < 0.2;
    bool off = d->dlat < lo - 3.0 || d->dlat > hi + 3.0;
    if (ts > 2.0)
        d->started = true;
    if (d->started && (speed < 1.5 || upside || (off && speed < 8.0)))
        d->stuck_time += tick_dt;
    else
        d->stuck_time = 0.0;
    if (d->stuck_time > (upside ? 1.5 : 4.0))
        d->want_reset = true;
    d->slow_time = d->started && speed < SLOW_SPEED ? d->slow_time + tick_dt : 0.0;
    if (d->slow_time > SLOW_RESET) /* spinning about, tangled with others */
        d->want_reset = true;
    d->off_time = off_by > OFFROAD_FAR ? d->off_time + tick_dt : 0.0;
    if (d->off_time > OFFROAD_RESET)
        d->want_reset = true;
}
