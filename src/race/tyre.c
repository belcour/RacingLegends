/* race/tyre: the original tyre model ("gpl") and the wheel/road contact. See tyre.h. */
#include "race/tyre.h"

#include <math.h>
#include <stddef.h>

/* Constants of the force law (FUN_004ab2e0). */
#define SLIP_SPEED_FLOOR 6.0          /* m/s, denominator floor of the slip angles */
#define RIM_GRIP_FACTOR 0.22f         /* friction factor while the rim touches */
#define SPARK_FORCE 150.0             /* N, both rim friction components */
#define STICK_SPEED 1.3               /* m/s, |Vy| + |ωR − Vx| + |ωR| below: stiction */
#define STICK_RADIUS2 0.0001          /* m², anchored */
#define STICK_DRAG_RADIUS2 0.000225   /* m², anchor dragged to 1 cm */
#define STICK_K 140000.0              /* N/m */
#define STICK_D 2000.0                /* N·s/m */
#define TRAIL_SCALE 0.11928933        /* Mz = (TRAIL_SCALE·T_T(s) − TRAIL_OFFSET)·Fy */
#define TRAIL_OFFSET 0.02538071

/* Wheel-frame force clamps of FUN_0049e270. */
#define CLAMP_X 20000.0
#define CLAMP_Z 50000.0

void tyre_state_init(TyreState *t, int wheel, const TyreRecord *rec, int car_class)
{
    tyre_tables_init();
    *t = (TyreState){0};
    t->wheel = wheel;
    t->rec = rec;
    t->cold_pressure = rec->cold_pressure;
    t->opt_pressure = rec->opt_pressure;
    t->tread_cap = rec->tread_cap;
    t->carcass_cap = rec->carcass_cap;
    t->load_sens = rec->load_sens;
    t->ca_a = rec->ca_a;
    t->ca_b = rec->ca_b;
    t->stiff_cap = rec->stiff_cap;
    t->ck_ratio = rec->ck_ratio;
    t->wear_a = rec->wear_a;
    t->wear_b = rec->wear_b;
    t->conductance = rec->conductance;
    t->opt_temp = rec->opt_temp;
    t->max_temp = rec->max_temp;
    /* 0x004a1740: class friction replaces the record's, and the load cap follows it */
    int axle = wheel >= 2;
    int c = car_class < 0 ? 0 : car_class >= TYRE_CLASSES ? TYRE_CLASSES - 1 : car_class;
    t->mu_x0 = tyre_class_mu[axle][0][c];
    t->mu_y0 = tyre_class_mu[axle][1][c];
    t->load_cap = -(t->mu_x0 / (t->load_sens + t->load_sens));
    t->grip_scale = 1.0;
    t->grip = 1.0;
    for (int i = 0; i < 3; i++)
        t->t_tread[i] = t->t_carcass[i] = TYRE_AMBIENT_K;
    t->skid_active = false;
}

void tyre_begin_tick(TyreState *t)
{
    t->slip_x_sum = t->slip_y_sum = t->slip_sum = 0.0;
    t->slip_count = 0;
    t->slip_mean = false;
    t->sin_camber = 0.0;
    t->kind = 0;
    t->p_slide = t->p_roll = 0.0;
}

/* 0x004a1b10 */
void tyre_gpl_reset(TyreState *t, double cold_pressure, double dt)
{
    for (int i = 0; i < 3; i++)
        t->t_tread[i] = t->t_carcass[i] = TYRE_AMBIENT_K;
    t->cold_pressure = cold_pressure;
    t->grip_scale = 1.0;
    t->grip = 1.0;
    t->skid_active = false;
    t->abs_wr = t->fx = t->fy = t->one_minus_g = t->neg_vy = t->slip_v = t->f_rr = 0.0;
    t->slip_x_sum = t->slip_y_sum = t->slip_sum = 0.0;
    t->slip_count = 0;
    t->p_slide = t->p_roll = 0.0;
    t->sin_camber = 0.0;
    t->kind = 0;
    tyre_gpl_slow_update(t, 0.0, dt, NULL);
}

/* Rim against the surface (kind's rim row): damped spring on the rim penetration plus viscous
 * friction limited by MU·Fz. Returns the friction components through *fx (along long) / *fy. */
static void rim_friction(const TyreSurface *s, double vx, double vy, double fz, double *fx,
                         double *fy)
{
    double mu_fz = s->mu[0] * fz;
    double ly = s->v[0] * vy, lx = s->v[0] * vx;
    double l = sqrt(ly * ly + lx * lx);
    if (mu_fz < l) {
        double k = mu_fz / l;
        ly *= k;
        lx *= k;
    }
    *fx = lx;
    *fy = ly;
}

static void rim_sparks(TyreForceOut *out, double fx, double fy, const TyreForceIn *in)
{
    if (fabs(fx) > SPARK_FORCE && fabs(fy) > SPARK_FORCE) {
        out->sparks = true; /* FUN_00470b70 */
        out->spark_vx = in->vx;
        out->spark_vy = in->vy;
    }
}

/* 0x004ab2e0 */
void tyre_gpl_force(TyreState *t, const TyreForceIn *in, TyreForceOut *out)
{
    *out = (TyreForceOut){0};
    out->stick_mode = 2;
    t->slip_v = in->wr - in->vx;
    t->neg_vy = -in->vy;
    t->abs_wr = fabs(in->wr);
    t->sin_camber = in->sin_camber;

    if (in->defl >= 0.0) {
        /* tyre not compressed: only the rim can touch */
        if (in->rim_pen < 0.0) {
            const TyreSurface *s = tyre_surface(t->kind);
            out->fz = s->d[0] * in->vn + s->k[0] * in->rim_pen;
            double fx, fy;
            rim_friction(s, in->vx, in->vy, out->fz, &fx, &fy);
            out->fy = fy;
            out->f_stick = fx;
            rim_sparks(out, fx, fy, in);
        }
        t->f_rr = 0.0;
        t->one_minus_g = 0.0;
        t->neg_vy = 0.0;
        t->slip_v = 0.0;
        t->kind = 0;
        if (t->wheel < 2) {
            out->steer_valid = true;
            out->steer_fz = 0.01;
        }
        t->fz = out->fz;
        t->slip_angle = t->slip_long = 0.0;
        t->fy = out->fy;
        t->fx = out->fx;
        return;
    }

    double slip_v = t->slip_v, neg_vy = t->neg_vy, abs_wr = t->abs_wr;
    double den = fabs(in->vx) <= SLIP_SPEED_FLOOR ? SLIP_SPEED_FLOOR : fabs(in->vx);
    double alpha = atan2(neg_vy, den);   /* slip angle */
    double kappa = atan2(slip_v, den);   /* longitudinal slip as an angle */

    /* vertical: linear spring on the deflection, no damping */
    double f = t->kz * in->defl;
    out->fz = f;
    double fs = f <= t->stiff_cap ? f : t->stiff_cap;
    double c_alpha = (t->ca_a * fs + fs * fs * t->ca_b) * t->pf;
    double c_kappa = t->ck_ratio * c_alpha;
    double camber_ratio = t->rec->camber_ratio;
    if (t->load_cap <= f) {
        f = t->load_cap;
        t->mu_x = t->mu_x0 * 0.5;
        t->mu_y = t->mu_y0 * 0.5;
    } else {
        t->mu_x = t->load_sens * f + t->mu_x0;
        t->mu_y = t->load_sens * f + t->mu_y0;
    }
    t->mu_x *= t->grip;
    t->mu_y *= t->grip;
    double cg = rtable_eval(&tyre_camber_grip[t->wheel >= 2], t->sin_camber);
    t->mu_x *= cg;
    t->mu_y *= cg;
    const TyreSurface *s = tyre_surface(t->kind);
    if (in->rim_pen < 0.0) {
        out->fz += s->d[0] * in->vn + s->k[0] * in->rim_pen;
        t->mu_x *= RIM_GRIP_FACTOR;
        t->mu_y *= RIM_GRIP_FACTOR;
    }

    /* normalized slips */
    double fmy = f * t->mu_y;
    double sy = c_alpha * alpha / fmy;
    double sx = c_kappa * kappa / (f * t->mu_x);
    t->slip_count++;
    t->slip_y_sum += sy;
    t->slip_x_sum += sx;
    double sn = sqrt(sx * sx + sy * sy);
    t->slip_sum += sn;

    double ff = rtable_eval(&tyre_curve_force, sn);
    double fc = rtable_eval(&tyre_curve_force, -(camber_ratio * c_alpha) * t->sin_camber / fmy);
    double g = rtable_eval(&tyre_curve_blend, sn);
    t->one_minus_g = 1.0 - g;
    /* force direction: blend from the normalized-slip vector (adhesion, g = 1) to the sliding
     * velocity (g = 0) */
    double u = ((c_alpha * t->mu_x) / (c_kappa * t->mu_y) * g + (1.0 - g)) * neg_vy;
    double l = sqrt(u * u + slip_v * slip_v);
    double uy = 0.0, ux = 0.0;
    if (l >= 1e-30) {
        uy = u * ff / l;
        ux = ff * slip_v / l;
    }
    out->fy = (g * fc + uy) * f * t->mu_y;
    out->fx = ux * f * t->mu_x;
    out->f_stick = 0.0;

    /* rolling resistance acts as Coulomb friction on the wheel spin */
    t->f_rr = t->c_rr * f;
    out->rr_torque = t->rec->radius * t->f_rr;

    if (in->rim_pen < 0.0) {
        double fx, fy;
        rim_friction(s, in->vx, in->vy, out->fz, &fx, &fy);
        out->fy += fy;
        out->f_stick = fx;
        rim_sparks(out, fx, fy, in);
    }

    if (t->wheel < 2) {
        /* aligning moment from the pneumatic trail (FUN_004a4640, steering feel) */
        out->steer_valid = true;
        out->steer_alpha = alpha;
        out->steer_fz = out->fz;
        out->steer_fy = out->fy;
        out->steer_mz =
            (rtable_eval(&tyre_curve_trail, sn) * TRAIL_SCALE - TRAIL_OFFSET) * out->fy;
    }

    /* low-speed stiction: a spring/damper to the anchor point */
    if (fabs(neg_vy) + fabs(slip_v) + abs_wr < STICK_SPEED) {
        double d2 = in->dy * in->dy + in->dx * in->dx;
        if (d2 < STICK_RADIUS2) {
            out->stick_mode = 0;
            out->f_stick += (in->dx * -STICK_K - slip_v * -STICK_D) * in->brake;
            out->fy -= in->vy * STICK_D + in->dy * STICK_K;
        } else if (d2 < STICK_DRAG_RADIUS2) {
            out->stick_mode = 1;
            double k = 0.01 / sqrt(d2);
            out->stick_scale = k;
            out->f_stick += (in->dx * k * -STICK_K - slip_v * -STICK_D) * in->brake;
            out->fy -= in->vy * STICK_D + in->dy * k * STICK_K;
        }
    }
    t->fy = out->fy;
    t->fx = out->fx;
    t->fz = out->fz;
    t->slip_angle = alpha;
    t->slip_long = kappa;
}

/* 0x004abbf0 */
void tyre_gpl_slow_update(TyreState *t, double car_speed, double dt, TyreEffects *fx)
{
    const TyreSurface *s = tyre_surface(t->kind);
    TyreEffects e = {0};

    if (t->slip_count > 0) {
        double k = 1.0 / t->slip_count;
        t->slip_x_sum *= k;
        t->slip_y_sum *= k;
        t->slip_sum *= k;
    }
    t->slip_mean = true;
    t->c_rr = s->rr0 + s->rr2 * t->abs_wr * t->abs_wr;
    if (t->c_rr > 1.0)
        t->c_rr = 1.0;
    /* hot pressure from the mean carcass temperature (the original averages with 0.33333) */
    t->hot_pressure = (t->t_carcass[2] + t->t_carcass[0] + t->t_carcass[1]) * t->cold_pressure *
                      0.33333f / TYRE_AMBIENT_K;
    t->pf = 0.25 + t->hot_pressure * 0.03125;
    t->kz = s->k[1] * t->pf;
    t->c_rr /= t->pf;

    double py = t->fy * t->neg_vy * t->one_minus_g;
    double px = t->fx * t->one_minus_g * t->slip_v;
    t->p_slide = sqrt(px * px + py * py);
    t->p_roll = t->f_rr * t->abs_wr;

    if (t->kind == 5 || t->kind == 6 || t->kind == 7) {
        double x = (t->p_slide - 11500.0) + s->dust_weight * t->p_roll;
        if (fabs(t->neg_vy) + fabs(t->slip_v) + t->abs_wr > 6.0 && x > 0.0)
            e.dust = fmin(x * 4.1666666e-05, 1.0);
    }

    double p_slide = s->heat * t->p_slide;
    double p_roll = s->heat * t->p_roll;

    /* sliding heat goes to the tread zones by camber; the middle zone grows with pressure */
    double gam = (t->wheel & 1 ? 1.0 : -1.0) * t->sin_camber;
    double w[3];
    if (gam > 0.1396264f) {
        w[0] = 0.5;
        w[2] = 1.5;
    } else if (gam < -0.1396264f) {
        w[0] = 1.5;
        w[2] = 0.5;
    } else {
        w[0] = 1.0 - gam * 7.1619697f * 0.5;
        w[2] = 1.0 - gam * 7.1619697f * -0.5;
    }
    w[1] = (t->pf + 1.0) * 0.5;
    w[0] /= w[1];
    w[2] /= w[1];

    /* grip factors use the temperatures before this update */
    double tmax = fmax(fmax(t->t_tread[0], t->t_tread[1]), t->t_tread[2]) - t->opt_temp;
    double grip_temp = 1.0 - tmax * tmax * 1e-05;
    double dp = t->hot_pressure - t->opt_pressure;
    double grip_press = 1.0 - dp * dp * 0.00078125;

    double inv_ct = 1.0 / t->tread_cap, inv_cc = 1.0 / t->carcass_cap;
    double tread_rate = inv_ct * p_slide;  /* K/s of sliding heat, for skid marks */
    double cool = sqrt(car_speed + 2.0) * dt * 12.0;
    double cool_tread = t->rec->tread_area * cool;
    double side_area = t->rec->side_area;
    double hottest = 0.0;
    for (int i = 0; i < 3; i++) {
        double q = (t->t_tread[i] - t->t_carcass[i]) * t->conductance;
        t->t_tread[i] += (p_slide * w[i] - q) * inv_ct * dt;
        t->t_carcass[i] += (p_roll + q) * inv_cc * dt;
        t->t_tread[i] -= (t->t_tread[i] - TYRE_AMBIENT_K) * cool_tread * inv_ct;
        t->t_carcass[i] -= (t->t_carcass[i] - TYRE_AMBIENT_K) * cool * side_area * inv_cc;
        if (t->t_carcass[i] > t->max_temp)
            t->t_carcass[i] = t->max_temp;
        if (t->t_tread[i] > hottest)
            hottest = t->t_tread[i];
        if (t->t_tread[i] > t->max_temp)
            t->t_tread[i] = t->max_temp;
    }
    /* lateral conduction in the carcass, middle to each side */
    double c = (t->t_carcass[1] - t->t_carcass[0]) * inv_cc * dt * t->conductance * 0.03;
    t->t_carcass[1] -= c;
    t->t_carcass[0] += c;
    c = (t->t_carcass[1] - t->t_carcass[2]) * inv_cc * dt * t->conductance * 0.03;
    t->t_carcass[1] -= c;
    t->t_carcass[2] += c;

    /* effects (the original only runs them for cars with an effects object) */
    if (hottest > t->max_temp)
        e.smoke = (hottest - t->max_temp) * (1.0 / dt) * 0.008333334;
    if (tread_rate > 55.0) {
        e.skid = (tread_rate - 55.0) * 0.0125;
        if (tread_rate > 70.0)
            e.smoke += (tread_rate - 70.0) * 0.008333334;
    }
    if (!s->marks)
        t->skid_active = false;
    if (e.skid <= 0.01) {
        e.skid = 0.0;
        if (t->skid_active) {
            e.skid_end = s->marks;
            t->skid_active = false;
        }
    } else {
        if (e.skid > 1.0)
            e.skid = 1.0;
        if (!t->skid_active && s->marks) {
            t->skid_active = true;
            e.skid_start = true;
        }
    }
    e.smoke = e.smoke > 0.01 ? fmin(e.smoke, 1.0) : 0.0;

    t->grip = s->grip * t->grip_scale * grip_press * grip_temp;
    if (fx)
        *fx = e;
}

void tyre_gpl_telemetry(const TyreState *t, TyreTelemetry *out)
{
    for (int i = 0; i < 3; i++) {
        out->t_tread[i] = t->t_tread[i];
        out->t_carcass[i] = t->t_carcass[i];
    }
    out->hot_pressure = t->hot_pressure;
    out->grip = t->grip;
    out->load = t->fz;
    out->slip_angle = t->slip_angle;
    out->slip_long = t->slip_long;
    out->slip_avg = t->slip_sum;
    out->p_slide = t->p_slide;
    out->p_roll = t->p_roll;
    out->kind = t->kind;
}

const TyreModel tyre_model_gpl = {
    "gpl", tyre_gpl_reset, tyre_gpl_force, tyre_gpl_slow_update, tyre_gpl_telemetry,
};

/* Start of 0x0049da40. */
void tyre_wheel_angles(int wheel, double travel, double static_camber, double camber_gain,
                       double bump_steer, double steer_camber, double steer, double *camber,
                       double *toe)
{
    double c = (camber_gain * travel + static_camber) * tyre_side_camber[wheel & 3];
    if (wheel < 2)
        c += steer_camber * steer;
    *camber = c;
    *toe = bump_steer * travel * tyre_side_toe[wheel & 3];
}

/* 0x0049da40 (recorded wheel block) as run by 0x0049e300. */
void tyre_contact(TyreState *t, const TyreModel *model, const TyreWheelPose *pose,
                  const RacePlane *plane, RV3 *anchor, double brake, double dt,
                  TyreContactOut *out)
{
    const RM3 *R = &pose->frame;
    double rr = t->rec->rim_radius, hs = t->rec->sidewall;
    RV3 n = plane->n;
    t->kind = plane->kind;

    /* axle in the joint frame from toe and camber, then the contact frame */
    double ct = cos(pose->toe), cc = cos(pose->camber);
    RV3 axle = rm3_mul_v(R, rv3(sin(pose->toe), ct * cc, sin(pose->camber)));
    RV3 lon = rv3_norm(rv3_cross(axle, n));
    RV3 lat = rv3_norm(rv3_cross(n, lon));
    double h = rv3_dot(pose->centre, n) + plane->d;
    double sg = rv3_dot(axle, n);
    double cg = rv3_dot(axle, lat);

    /* lowest rim point and tyre deflection */
    double rim_side = fabs(sg * rr);
    double side2 = cg * (cg * hs);
    double rim_low = cg * rr + rim_side;
    double rim_pen = fmin(h - rim_low, 0.0);
    double tyre_low = rim_low + side2;
    double defl = fmin(h - tyre_low, 0.0) - rim_pen;
    double re = ((defl + side2) + rim_side) * cg + rr;   /* loaded radius */

    RV3 off = rv3_add(rv3_scale(n, -tyre_low - defl), rv3_scale(lat, sg * rr));
    RV3 off_l = rm3_tmul_v(R, off);
    RV3 contact = rv3_add(off, pose->centre);
    RV3 vel = rm3_mul_v(R, rv3_add(rv3_cross(pose->w_parent, off_l), pose->v_lin));
    double wr = pose->spin * re;

    TyreForceIn in;
    in.vx = rv3_dot(vel, lon);
    in.vy = rv3_dot(vel, lat);
    in.vn = rv3_dot(vel, n);
    in.wr = wr;
    in.defl = defl;
    in.rim_pen = rim_pen;
    in.sin_camber = sg;
    RV3 dvec = rv3_sub(contact, *anchor);
    in.dx = rv3_dot(dvec, lon) - wr * dt;
    in.dy = rv3_dot(dvec, lat);
    in.brake = brake;
    model->force(t, &in, &out->tyre);
    const TyreForceOut *tf = &out->tyre;

    RV3 fw = rv3_add(rv3_add(rv3_scale(lon, tf->fx), rv3_scale(lat, tf->fy)), rv3_scale(n, tf->fz));
    RV3 fl = rm3_tmul_v(R, fw);
    RV3 stick = rm3_tmul_v(R, rv3_scale(lon, tf->f_stick));
    /* the original adds the stick force's y and z before the clamp, its x after the moment */
    fl.y += stick.y;
    fl.z += stick.z;
    fl.x = r_clamp(fl.x, -CLAMP_X, CLAMP_X);
    fl.z = r_clamp(fl.z, -CLAMP_Z, CLAMP_Z);
    out->torque_local = rv3_cross(off_l, fl);
    fl.x += stick.x;
    out->force_local = fl;
    out->force_world = rm3_mul_v(R, fl);
    out->contact = contact;
    out->contact_vel = vel;
    out->impact = fabs(out->force_world.y) + fabs(out->force_world.x) * 0.25;

    if (tf->stick_mode == 2)
        *anchor = contact;
    else if (tf->stick_mode == 1)
        *anchor = rv3_sub(contact, rv3_scale(dvec, tf->stick_scale));
    t->contact_pos = contact;
    t->contact_vel = vel;
}
