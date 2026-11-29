/* race/car: one complete car, assembled and stepped like the original player car (see car.h).
 *
 * Original functions mirrored here: FUN_004a2030/FUN_004af390 (model build), FUN_0049e990
 * (per-car geometry, via setup.c car_geometry), FUN_004a1740/FUN_004a1b10 (tyre states),
 * FUN_004a1ac0/FUN_004a1ae0 (engine, fuel), FUN_004a1c10/FUN_004a1de0 (placement), FUN_004a2770
 * (control tick), FUN_004a4a20 (sub-step loop) with FUN_004a38f0/FUN_004a41e0/FUN_004a41f0/
 * FUN_004a4220, the force block 0x7bee40 (FUN_0049f330 + FUN_0049fcf0), the wheel contact blocks
 * 0x7bedf0[i] (FUN_0049e300) and the per-tick FUN_004a4230 (engine housekeeping, fuel mass) and
 * FUN_004a2420 (tyre thermal model). */
#include "race/car.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define GRAVITY 9.80665          /* 0x55d0d0: the dynamics' g (statics use SETUP_GRAVITY) */
#define SLOW_DT_INIT (1.0 / 36.0) /* the thermal run of FUN_004a1b10 at placement */
#define RPM_TO_OMEGA 0.10471976  /* FUN_004a1de0: initial crank speed from engine +0x24 */

/* Placement settling (not in the original, see car_init) */
#define SETTLE_DT (1.0 / 288.0)
#define SETTLE_STEPS 576         /* 2 s */
#define SETTLE_DAMP 0.95         /* rates are scaled by this after every step */

/* State vector indices (FUN_004af140 order, ARCHITECTURE.md) */
enum {
    ST_X = 0, ST_VX = 1, ST_Y = 2, ST_VY = 3, ST_Z = 4, ST_VZ = 5, ST_QX = 6, ST_QW = 9,
    ST_LF_TRAVEL = 13, ST_LF_STEER = 15, ST_LF_SPIN = 17, ST_LF_RATE = 18,
    ST_RF_TRAVEL = 19, ST_RF_STEER = 21, ST_RF_RATE = 24,
    ST_LR_TRAVEL = 25, ST_RR_TRAVEL = 29,
    ST_ENGINE_ANGLE = 33, ST_ENGINE_RATE = 34
};

static const int travel_state[CAR_WHEELS] = {ST_LF_TRAVEL, ST_RF_TRAVEL, ST_LR_TRAVEL,
                                             ST_RR_TRAVEL};

/* Rate entries of the state vector (everything that is a velocity). */
static bool is_rate_index(int i)
{
    static const int rates[] = {1, 3, 5, 10, 11, 12, 14, 16, 18, 20, 22, 24, 26, 28, 30, 32,
                                34, 36, 38, 40, 42, 44};
    for (size_t k = 0; k < sizeof rates / sizeof rates[0]; k++)
        if (rates[k] == i)
            return true;
    return false;
}

/* The engine keeps RTable views of its own arrays; re-point them so a copied Car works. */
static void fix_pointers(Car *car)
{
    car->engine.gross_table.y = car->engine.gross_y;
    car->engine.friction_table.y = car->engine.friction_y;
}

static void readout(Car *car)
{
    mb_get_state(&car->mb, car->readout);
}

/* ---- contacts (FUN_004708e0 → FUN_0049e300 → block 0x7bedf0[i]) --------------------------- */

static void wheel_contacts(Car *car)
{
    MBSystem *s = &car->mb;
    for (int w = 0; w < CAR_WHEELS; w++) {
        const MBBody *wb = &s->body[car->wheel_body[w]];
        const MBBody *sl = &s->body[car->slider_body[w]];
        TyreWheelPose pose;
        pose.centre = wb->pos;
        pose.frame = wb->joint_rot;
        pose.v_lin = rv3(wb->v[0], wb->v[1], wb->v[2]);
        const MBBody *parent = &s->body[wb->parent];
        pose.w_parent = rv3(parent->v[3], parent->v[4], parent->v[5]);
        pose.spin = wb->qd[MB_AY];
        double steer = w < 2 ? sl->angle : 0.0;
        tyre_wheel_angles(w, sl->d[2], car->geo.camber_cell[w], car->geo.camber_gain[w],
                          car->geo.bump_steer[w], car->geo.steer_camber, steer, &pose.camber,
                          &pose.toe);
        RacePlane planes[CAR_MAX_CONTACTS];
        int n = 0;
        bool cache_hit = false;
        if (car->surface.query_probe) {
            if (car->force_eval > 0 && car->probe_valid[w]) {
                n = car->probe_n[w];
                memcpy(planes, car->probe_plane[w], (size_t)n * sizeof planes[0]);
                cache_hit = true;
            } else {
                /* The original tests a sphere fixed in the chassis frame, not the wheel centre
                 * (FUN_004072f0/FUN_00407cd0, table 0x546b78). Its offset is pure car geometry, so
                 * the car computes it and lets the surface decide which planes it touches. */
                const MBBody *ch = &s->body[CAR_B_CHASSIS];
                const CarSpec *spec = car->spec;
                bool front = w < 2;
                double side = (w & 1) ? -0.5 : 0.5;
                double x = front ? spec->rear_weight * spec->wheelbase
                                 : -((1.0 - spec->rear_weight) * spec->wheelbase);
                RV3 off = rv3((float)x,
                              (float)(spec->track[front ? 0 : 1] * side),
                              (float)(carspec_tyre_radius(spec, w) - spec->cg_height - 0.00547));
                RaceWheelProbe pr = {
                    w, pose.centre, ch->pos, rv3_add(ch->pos, rm3_mul_v(&ch->body_rot, off)),
                    front ? (double)0.43f : (double)0.46f /* 0x547208..0x547214 */
                };
                n = car->surface.query_probe(car->surface.user, &pr, &car->surface_hint[w], planes,
                                             CAR_MAX_CONTACTS);
            }
        } else if (car->surface.query_multi) {
            n = car->surface.query_multi(car->surface.user, pose.centre, &car->surface_hint[w],
                                         planes, CAR_MAX_CONTACTS);
        } else if (car->surface.query) {
            n = car->surface.query(car->surface.user, pose.centre, &car->surface_hint[w],
                                   &planes[0]) ? 1 : 0;
        }
        if (n > CAR_MAX_CONTACTS)
            n = CAR_MAX_CONTACTS;
        if (car->surface.query_probe && !cache_hit) {
            car->probe_n[w] = n;
            memcpy(car->probe_plane[w], planes, (size_t)n * sizeof planes[0]);
            car->probe_valid[w] = true;
        }
        /* a wheel that came off (level 3) has its collision shape disabled (FUN_00450cd0 sets
         * shape +0x28). TODO(verify): +0x28 is the shape's "disabled" flag */
        if (damage_wheel_level(&car->drec, w) == 3)
            n = 0;
        car->ncontacts[w] = n;
        /* the collision system runs the wheel block once per contact (FUN_004708e0) */
        for (int i = 0; i < n; i++) {
            TyreContactOut o;
            tyre_contact(&car->tyre[w], car->tyre_model, &pose, &planes[i], &car->anchor[w][i],
                         car->in[CTL_IN_BRAKE], car->dt, &o);
            /* FUN_004708e0: when the wheel touches another car both cars' hardness scales the
             * tyre force, and the other car's pose gets the opposite force/torque. */
            if (car->wheel_force) {
                double scale = car->wheel_force(car->wheel_force_user, car, w, i, o.force_world,
                                                o.contact, planes[i].kind);
                if (scale != 1.0) {
                    o.force_local = rv3_scale(o.force_local, scale);
                    o.torque_local = rv3_scale(o.torque_local, scale);
                    o.force_world = rv3_scale(o.force_world, scale);
                    o.impact *= fabs(scale);
                }
            }
            double wr[6] = {o.force_local.x, o.force_local.y, o.force_local.z,
                            o.torque_local.x, o.torque_local.y, o.torque_local.z};
            mb_add_wrench(s, car->wheel_body[w], wr);
            car->rr_torque[w] += o.tyre.rr_torque;
            car->impact[w] = o.impact;
            car->sparks |= o.tyre.sparks;
            /* FUN_004708e0: an impact when hardness·m > 20000 or the rim touched (0x6dbfc4) */
            if (car->damage_live &&
                (tyre_surface(planes[i].kind)->hardness * o.impact > 20000.0 ||
                 (o.impact > 0.0 && o.tyre.sparks))) {
                CarImpact imp = {w, o.impact, o.contact, planes[i].n, true, w};
                car_impact(car, &imp);
            }
            if (w < 2 && o.tyre.steer_valid) /* FUN_004a4640 */
                controls_feedback_add(&car->fb, w, o.tyre.steer_alpha, o.tyre.steer_fz,
                                      o.tyre.steer_fy, o.tyre.steer_mz);
        }
    }
}

/* ---- force block 0x7bee40 ------------------------------------------------------------------ */

/* FUN_0049f330 (+ FUN_0049f680 when the clutch/gear cache is stale): velocity-level drivetrain
 * projection. Δω goes to the shafts' and rear wheels' rates; the chassis takes −I·Δω/dt about
 * x (shafts) and y (rear wheels) directly in its accumulator. */
static void drivetrain_projection(Car *car)
{
    MBSystem *s = &car->mb;
    double clutch = car->in[CTL_IN_CLUTCH];
    int gear = (int)car->in[CTL_IN_GEAR]; /* ftol: truncation */
    if (gear < 0)
        gear = 0;
    if (gear > 7)
        gear = 7;
    /* the matrix uses the left rear inertia (+0x194) for both rear wheels */
    double inertia[DL_SHAFTS] = {
        s->body[CAR_B_ENGINE].inertia[0], s->body[CAR_B_CLUTCH].inertia[0],
        s->body[CAR_B_OUTSHAFT].inertia[0], s->body[CAR_B_LRWHEEL].inertia[1],
        s->body[CAR_B_LRWHEEL].inertia[1]};
    if (!car->proj_valid || clutch != car->proj_clutch || gear != car->proj_gear) {
        driveline_projection(&car->proj, inertia, car->setup.ratio[gear],
                             car->setup.ratio[SETUP_GEAR_SLOTS - 1], clutch >= DL_CLUTCH_LOCK);
        car->proj_valid = true;
        car->proj_clutch = clutch;
        car->proj_gear = gear;
    }
    static const int body[DL_SHAFTS] = {CAR_B_ENGINE, CAR_B_CLUTCH, CAR_B_OUTSHAFT,
                                        CAR_B_LRWHEEL, CAR_B_RRWHEEL};
    static const int dir[DL_SHAFTS] = {MB_AX, MB_AX, MB_AX, MB_AY, MB_AY};
    double w[DL_SHAFTS], dw[DL_SHAFTS], rx, ry;
    for (int k = 0; k < DL_SHAFTS; k++)
        w[k] = s->body[body[k]].qd[dir[k]];
    /* the reaction uses each body's own inertia; LR and RR are equal for every car */
    inertia[DL_RR] = s->body[CAR_B_RRWHEEL].inertia[1];
    driveline_project(&car->proj, inertia, w, dw, car->dt, &rx, &ry);
    for (int k = 0; k < DL_SHAFTS; k++)
        mb_add_rate(s, body[k], dir[k], dw[k]);
    s->body[CAR_B_CHASSIS].f[MB_AX] += rx;
    s->body[CAR_B_CHASSIS].f[MB_AY] += ry;
}

/* FUN_004a0020: collision wrench from the pose object (world force; torque into the body frame). */
static void collision_wrench(Car *car)
{
    if (!car->external)
        return;
    RV3 f = rv3(0, 0, 0), t = rv3(0, 0, 0);
    car->external(car->external_user, car, &f, &t);
    MBBody *c = &car->mb.body[CAR_B_CHASSIS];
    RV3 tb = rm3_tmul_v(&c->body_rot, t);
    double w[6] = {f.x, f.y, f.z, tb.x, tb.y, tb.z};
    mb_add_wrench(&car->mb, CAR_B_CHASSIS, w);
}

/* FUN_0049fd80: m·(0, 0, −g) in the body's joint frame, on the body only. */
static void gravity(Car *car, int b)
{
    MBBody *body = &car->mb.body[b];
    RV3 f = rm3_tmul_v(&body->joint_rot, rv3(0, 0, -body->mass * GRAVITY));
    double w[6] = {f.x, f.y, f.z, 0, 0, 0};
    mb_add_wrench(&car->mb, b, w);
}

/* FUN_0049fe30: drag along the chassis velocity at (−0.15, 0, 0.05) plus rotational damping. */
static void aero(Car *car)
{
    static const RV3 point = {-0.15f, 0.0f, 0.05f}; /* 0x55c978 */
    MBBody *c = &car->mb.body[CAR_B_CHASSIS];
    RV3 v = rv3(c->qd[0], c->qd[1], c->qd[2]);      /* world (root joint frame) */
    RV3 om = rv3(c->qd[3], c->qd[4], c->qd[5]);     /* body frame */
    double speed = sqrt(rv3_dot(v, v));
    /* FUN_0049ffd0: Vair²/|v| for |v| > 1, else 0 (Vair = car +0x4f8) */
    double k = speed > 1.0 ? car->air_speed * car->air_speed / speed : 0.0;
    k = k * car->geo.aero_c * car->geo.air_density;
    RV3 f = rv3_scale(v, k);
    RV3 fb = rm3_tmul_v(&c->rot, f);
    RV3 t = rv3_cross(point, fb);
    double kr = sqrt(rv3_dot(om, om)) * car->geo.aero_c * car->geo.air_density;
    t = rv3_add(rv3_scale(om, kr), t);
    double w[6] = {f.x, f.y, f.z, t.x, t.y, t.z};
    mb_add_wrench(&car->mb, CAR_B_CHASSIS, w);
}

/* FUN_004a0290: anti-roll bar, F = K·(qL − qR) on the left slider, −F on the right. */
static void anti_roll_bar(Car *car, int axle)
{
    int l = car->slider_body[2 * axle], r = car->slider_body[2 * axle + 1];
    MBSystem *s = &car->mb;
    double f = car->geo.arb_k[axle] * (s->body[l].d[2] - s->body[r].d[2]);
    mb_add_joint_force(s, l, MB_LZ, f);
    mb_add_joint_force(s, r, MB_LZ, -f);
}

/* FUN_004a0150: spring + bump rubber table on the travel, damper table on its rate. */
static void spring_damper(Car *car, int w)
{
    MBSystem *s = &car->mb;
    int b = car->slider_body[w];
    RTable st = susp_spring_rtable(&car->spring[w]);
    RTable dt = susp_damper_rtable(&car->damper[w]);
    double f = rtable_eval(&st, s->body[b].d[2]);
    f += rtable_eval(&dt, s->body[b].qd[2]);
    mb_add_joint_force(s, b, MB_LZ, f);
}

/* FUN_004a03a0 / FUN_004a0490 / FUN_004a0520 */
static void engine_and_clutch(Car *car)
{
    MBSystem *s = &car->mb;
    MBBody *e = &s->body[CAR_B_ENGINE], *c = &s->body[CAR_B_CLUTCH];
    double t = engine_torque_omega(&car->engine, e->qd[MB_AX], car->in[CTL_IN_THROTTLE]);
    mb_add_joint_force(s, CAR_B_ENGINE, MB_AX, t);
    mb_add_joint_force(s, CAR_B_CLUTCH, MB_AX, driveline_gearbox_drag(c->qd[MB_AX]));
    double tc = driveline_clutch_torque(car->in[CTL_IN_CLUTCH], e->inertia[0], e->qd[MB_AX],
                                        e->f[MB_AX], c->inertia[0], c->qd[MB_AX], c->f[MB_AX],
                                        car->dt);
    c->f[MB_AX] += tc;
    e->f[MB_AX] -= tc;
}

/* FUN_004a0780: brake (with drag and rolling resistance) on a wheel, reaction into its parent. */
static void brake(Car *car, int w)
{
    MBSystem *s = &car->mb;
    int b = car->wheel_body[w];
    MBBody *wb = &s->body[b];
    double cap = driveline_brake_capacity(car->in[CTL_IN_BRAKE], car->geo.brake_torque[w],
                                          wb->qd[MB_AY], car->rr_torque[w]);
    double t = driveline_brake_torque(cap, wb->inertia[1], wb->qd[MB_AY], wb->f[MB_AY], car->dt);
    mb_add_joint_force(s, b, MB_AY, t);
}

/* FUN_004a0970 + FUN_004a0ba0: limited-slip differential between the rear wheels. */
static void limited_slip(Car *car)
{
    MBSystem *s = &car->mb;
    MBBody *l = &s->body[CAR_B_LRWHEEL], *r = &s->body[CAR_B_RRWHEEL];
    int gear = (int)car->in[CTL_IN_GEAR];
    if (gear < 0)
        gear = 0;
    if (gear > 7)
        gear = 7;
    double cap = driveline_lsd_capacity(s->body[CAR_B_CLUTCH].f[MB_AX],
                                        s->body[CAR_B_ENGINE].f[MB_AX], car->in[CTL_IN_CLUTCH],
                                        car->setup.ratio[gear],
                                        car->setup.ratio[SETUP_GEAR_SLOTS - 1],
                                        car->derived.lsd_k[0], car->derived.lsd_k[1]);
    double t = driveline_lsd_torque(cap, l->inertia[1], l->qd[MB_AY], l->f[MB_AY], r->inertia[1],
                                    r->qd[MB_AY], r->f[MB_AY], car->dt);
    l->f[MB_AY] += t;
    r->f[MB_AY] -= t;
}

/* FUN_004a0c10: the driver's head on per-axis spring/damper tables. */
static void head(Car *car)
{
    MBSystem *s = &car->mb;
    MBBody *h = &s->body[CAR_B_HEAD];
    double w[6] = {0};
    for (int k = 0; k < 3; k++)
        w[k] = rtable_eval(&susp_head_spring, h->d[k]) + rtable_eval(&susp_head_damper, h->qd[k]);
    mb_add_joint_wrench(s, CAR_B_HEAD, w);
}

/* Block 0x7bee40 in the original order (ARCHITECTURE.md "Applied forces"). */
static void force_block(Car *car)
{
    drivetrain_projection(car);                 /* FUN_0049f330 */
    collision_wrench(car);                      /* FUN_004a0020 */
    gravity(car, CAR_B_CHASSIS);                /* FUN_0049fd70 */
    gravity(car, CAR_B_FUEL);                   /* FUN_0049fde0 */
    gravity(car, CAR_B_LFHUB);                  /* FUN_0049fdf0 */
    gravity(car, CAR_B_RFHUB);                  /* FUN_0049fe00 */
    gravity(car, CAR_B_LRWHEEL);                /* FUN_0049fe10 */
    gravity(car, CAR_B_RRWHEEL);                /* FUN_0049fe20 */
    aero(car);                                  /* FUN_0049fe30 */
    anti_roll_bar(car, 0);                      /* FUN_004a0270 */
    spring_damper(car, 0);                      /* FUN_004a0130 */
    spring_damper(car, 1);                      /* FUN_004a0210 */
    anti_roll_bar(car, 1);                      /* FUN_004a0380 */
    spring_damper(car, 2);                      /* FUN_004a0230 */
    spring_damper(car, 3);                      /* FUN_004a0250 */
    engine_and_clutch(car);                     /* FUN_004a03a0, FUN_004a0490, FUN_004a0520 */
    for (int w = 0; w < CAR_WHEELS; w++)
        brake(car, w);                          /* FUN_004a0760, 0910, 0930, 0950 */
    limited_slip(car);                          /* FUN_004a0970 */
    head(car);                                  /* FUN_004a0c10 */
}

/* After a velocity solve (block 0x7be72c ends with FUN_0049e4f0/FUN_0049e4c0): the per-wheel
 * rolling-resistance accumulators restart. */
static void after_solve(Car *car)
{
    readout(car);
    for (int w = 0; w < CAR_WHEELS; w++)
        car->rr_torque[w] = 0.0;
}

/* One force evaluation: the collision stage runs the wheel contacts, then the force block. */
static void eval_forces(Car *car)
{
    wheel_contacts(car);
    force_block(car);
}

static void forces_cb(MBSystem *s, void *user)
{
    (void)s;
    eval_forces(user);
}

/* ---- stepping ------------------------------------------------------------------------------ */

void car_step_begin(Car *car, const double in[CTL_INPUTS], double dt)
{
    fix_pointers(car);
    car->dt = dt;
    memcpy(car->in, in, sizeof car->in);
    car->force_eval = 0;
    memset(car->probe_valid, 0, sizeof car->probe_valid);
    /* FUN_004a38f0: FUN_004af000 copies the input cells, predictor + velocity solve, readout */
    mb_set_input(&car->mb, 0, in[CTL_IN_STEER_LF]);
    mb_set_input(&car->mb, 1, in[CTL_IN_STEER_RF]);
    mb_predict(&car->mb, dt);
    after_solve(car);
}

void car_step_forces(Car *car)
{
    fix_pointers(car);
    eval_forces(car);                       /* contacts, FUN_004a41e0 */
    car->force_eval++;                      /* the next evaluation is the corrector */
}

void car_step_correct(Car *car)
{
    fix_pointers(car);
    mb_correct(&car->mb, car->dt);          /* FUN_004a41f0 */
    after_solve(car);
}

void car_step_commit(Car *car)
{
    mb_commit(&car->mb);                    /* FUN_004a4220 */
}

void car_physics_step(Car *car, const double in[CTL_INPUTS], double dt)
{
    car_step_begin(car, in, dt);
    car_step_forces(car);
    car_step_correct(car);
    car_step_forces(car);                   /* F0 of the next step */
    car_step_commit(car);
}

void car_step_controls(Car *car, double dt, double in[CTL_INPUTS])
{
    ControlsStepCar sc = {car->readout[ST_ENGINE_RATE], car->readout[ST_LF_RATE]};
    controls_substep(&car->controls, &car->ccfg, &sc, &car->fb, dt, in);
}

void car_substep(Car *car, double dt)
{
    double in[CTL_INPUTS];
    car_step_controls(car, dt, in);
    car_physics_step(car, in, dt);
}

static double readout_speed(const Car *car)
{
    const double *r = car->readout;
    return sqrt(r[ST_VZ] * r[ST_VZ] + r[ST_VY] * r[ST_VY] + r[ST_VX] * r[ST_VX]);
}

double car_speed(const Car *car) { return readout_speed(car); }

/* ---- damage (FUN_00450550, FUN_0044fac0) ---------------------------------------------------- */

static int impact_region(const Car *car, const CarImpact *imp)
{
    if (imp->region >= 0)
        return imp->region;
    const MBBody *c = &car->mb.body[CAR_B_CHASSIS];
    RV3 p = rm3_tmul_v(&c->rot, rv3_sub(imp->point, c->pos));
    return damage_region_fallback(p, 0.5 * car->geo.wheel[0].origin[0],
                                  0.5 * car->geo.wheel[2].origin[0]);
}

static DamageCar damage_car(const Car *car)
{
    DamageCar dc = {car->failure_scale, car->player, car->spec->durability};
    return dc;
}

void car_impact(Car *car, const CarImpact *imp)
{
    if (!car->damage_live || car->failure_scale == 0.0)
        return;
    int k;
    for (k = 0; k < car->nimpacts; k++)
        if (car->impact_slot[k].shape == imp->shape)
            break;
    if (k == car->nimpacts) {
        if (k == CAR_MAX_IMPACTS)
            return; /* pool exhausted: the original drops it too */
        car->nimpacts++;
        car->impact_slot[k].shape = imp->shape;
        car->impact_slot[k].magnitude = -1.0;
    }
    if (!(car->impact_slot[k].magnitude < imp->magnitude))
        return;
    car->impact_slot[k].magnitude = imp->magnitude;
    car->impact_slot[k].point = imp->point;
    car->impact_slot[k].normal = imp->normal;
    car->impact_slot[k].tyre = imp->tyre;
    int region = impact_region(car, imp);
    car->impact_slot[k].region = region;
    if (!imp->tyre)
        return;
    /* FUN_00450690 → FUN_004507e0 */
    int corner = damage_region_corner(region);
    if (corner < 0)
        return;
    const MBBody *c = &car->mb.body[CAR_B_CHASSIS];
    DamageImpact di = {imp->magnitude, rm3_tmul_v(&c->rot, rv3_norm(imp->normal))};
    DamageCar dc = damage_car(car);
    int old_a, old_b;
    if (damage_corner_impact(&car->drec, &car->rng, &dc, &di, corner, &old_a, &old_b) &&
        damage_susp_level(&car->drec, corner) > old_b &&
        car->nsusp_events < CAR_MAX_SUSP_EVENTS) {
        car->susp_event[car->nsusp_events].corner = corner;
        car->susp_event[car->nsusp_events].level = damage_susp_level(&car->drec, corner);
        car->nsusp_events++;
    }
}

/* FUN_0049e6c0 / FUN_0049e700 / FUN_0049e740 / FUN_0049e7b0 */
static void apply_susp_hook(Car *car, int w, const DamageSuspHook *h)
{
    switch (h->part) {
    case DAMAGE_SUSP_TOE:
        car->ccfg.toe[w] = susp_toe_damage(car->ccfg.toe[w], h->amount, h->toe_rnd);
        break;
    case DAMAGE_SUSP_CAMBER:
        car->geo.camber_cell[w] = susp_camber_damage(car->geo.camber_cell[w], h->amount);
        break;
    case DAMAGE_SUSP_SPRING:
        susp_spring_damage(&car->spring[w], &car->spring_p[w], h->amount);
        break;
    case DAMAGE_SUSP_DAMPER:
        susp_damper_damage(&car->damper[w], &car->damper_p[w], h->amount);
        break;
    }
}

void car_damage_update(Car *car, int tick_rate)
{
    /* FUN_00450150: what bends, for the player's car. TODO(verify): in the original the client
     * writes the levels when it records the impact, so this test only passes for events the
     * (local) server thread detected; here every suspension level rise bends something. */
    for (int i = 0; i < car->nsusp_events; i++) {
        if (!car->player)
            break;
        DamageSuspHook h;
        damage_suspension_hook(&car->rng, car->susp_event[i].corner, car->susp_event[i].level,
                               &h);
        apply_susp_hook(car, car->susp_event[i].corner, &h);
    }
    car->nsusp_events = 0;
    /* FUN_0044fac0 → FUN_0044f630 per impact record */
    for (int k = 0; k < car->nimpacts; k++) {
        DamageBodyOut o;
        damage_body_impact(&car->drec, &car->rng, car->failure_scale,
                           car->impact_slot[k].magnitude,
                           damage_region_panel(car->impact_slot[k].region), tick_rate, &o);
        if (o.fire_delay_ticks > 0)
            car->fire_delay = o.fire_delay_ticks;
        car->engine_blown |= o.engine_blown;
    }
    car->nimpacts = 0;
}

static double tyre_mean_slip(const TyreState *t, double sum)
{
    return t->slip_mean || t->slip_count == 0 ? sum : sum / t->slip_count;
}

void car_controls_tick(Car *car, const ControlsInput *in, const ControlsGates *gates,
                       int substeps, double tick_dt)
{
    fix_pointers(car);
    if (substeps < 1)
        substeps = 1;
    car->substeps = substeps;
    /* car +0x4f8, written by the car update between physics ticks (FUN_0046c0xx, then the
     * slipstream FUN_004aadb0): the speed at the tick start minus the tow */
    double speed = readout_speed(car);
    car->air_speed = fmax(speed - car->slipstream_dv, 0.0);
    ControlsTickCar tc;
    memset(&tc, 0, sizeof tc);
    tc.speed = speed; /* FUN_004a4720 */
    tc.engine_omega = car->readout[ST_ENGINE_RATE];
    tc.lf_omega = car->readout[ST_LF_RATE];
    tc.power_fraction = car->engine.power_fraction;
    /* The aids read the mean slip of the last tick. The original's slow update (every tick)
     * has averaged the sums by now; with slow models on their own slower clock (extended
     * profile) it may not have run, so average here instead. */
    for (int k = 0; k < 2; k++)
        tc.rear_slip[k] = tyre_mean_slip(&car->tyre[2 + k], car->tyre[2 + k].slip_x_sum);
    for (int k = 0; k < 4; k++)
        tc.brake_slip[k] = tyre_mean_slip(&car->tyre[k], car->tyre[k].slip_sum);
    static const ControlsInput idle = {.h_gear = -1};
    static const ControlsGates driving = {true, true, false};
    controls_tick(&car->controls, &car->ccfg, gates ? gates : &driving, in ? in : &idle, &tc,
                  substeps, tick_dt);
    car->controls.gear_changed = false;
    /* FUN_004a2770: per-tick tyre accumulators */
    for (int w = 0; w < CAR_WHEELS; w++)
        tyre_begin_tick(&car->tyre[w]);
    car->sparks = false;
}

void car_slow_update(Car *car, double dt)
{
    fix_pointers(car);
    /* FUN_004a4230 */
    car->engine.air_speed = car->air_speed;     /* FUN_0049b7d0 */
    damage_engine_inputs(&car->drec, &car->damage);
    EngineTickIn ti = {dt, car->player, car->failure_scale, car->damage};
    engine_tick(&car->engine, &ti, &car->rng, &car->engine_out);
    if (car->engine_out.failed)                 /* written back as ftol(d1·63) */
        damage_set_engine(&car->drec, car->engine_out.new_engine_damage);
    if (car->engine_out.out_of_fuel_event)
        damage_set_out_of_fuel(&car->drec, true);
    damage_engine_inputs(&car->drec, &car->damage);
    double fuel = car->engine.fuel;             /* FUN_0049fca0 */
    double fi = car->geo.fuel_inertia_k * fuel;
    mb_set_mass(&car->mb, CAR_B_FUEL, fuel, fi, fi, fi);
    /* FUN_004a21c0 → FUN_004a2420 */
    for (int w = 0; w < CAR_WHEELS; w++)
        car->tyre_model->slow_update(&car->tyre[w], car->air_speed, dt, &car->tyre_fx[w]);
}

/* ---- state ------------------------------------------------------------------------------- */

void car_get_state(const Car *car, double out[CAR_STATES])
{
    memcpy(out, car->readout, sizeof car->readout);
}

void car_set_state(Car *car, const double in[CAR_STATES])
{
    fix_pointers(car);
    car->force_eval = 0;
    memset(car->probe_valid, 0, sizeof car->probe_valid);
    mb_set_state(&car->mb, in);
    after_solve(car);
    mb_start(&car->mb, forces_cb, car);
}

void car_view(const Car *car, CarView *out)
{
    const MBSystem *s = &car->mb;
    const MBBody *c = &s->body[CAR_B_CHASSIS];
    memset(out, 0, sizeof *out);
    out->pos = c->pos;
    out->rot = c->quat;
    out->vel = rv3(car->readout[ST_VX], car->readout[ST_VY], car->readout[ST_VZ]);
    for (int w = 0; w < CAR_WHEELS; w++) {
        const MBBody *wb = &s->body[car->wheel_body[w]];
        out->wheel_pos[w] = wb->pos;
        out->wheel_spin[w] = wb->angle;
        out->travel[w] = s->body[car->slider_body[w]].d[2];
    }
    out->wheel_steer[0] = s->body[CAR_B_LFHUB].angle;
    out->wheel_steer[1] = s->body[CAR_B_RFHUB].angle;
    out->rpm = car->readout[ST_ENGINE_RATE] * 9.5493;
    out->gear = car->controls.gear;
    out->speed = readout_speed(car);
    out->steer_torque = car->controls.fb_mz;
}

size_t car_size(void)
{
    return sizeof(Car);
}

/* ---- assembly ------------------------------------------------------------------------------ */

/* FUN_0049e990 body overrides (car_geometry) on the template. */
static void apply_geometry(Car *car)
{
    MBSystem *s = &car->mb;
    const CarGeometry *g = &car->geo;
    const MBBody *ch = &s->body[CAR_B_CHASSIS];
    (void)ch;
    mb_set_mass(s, CAR_B_CHASSIS, g->chassis_mass, g->chassis_inertia[0], g->chassis_inertia[1],
                g->chassis_inertia[2]);
    mb_set_origin(s, CAR_B_FUEL, rv3(g->fuel_pos[0], g->fuel_pos[1], g->fuel_pos[2]));
    for (int w = 0; w < CAR_WHEELS; w++) {
        int b = car->slider_body[w];
        const CarWheelMount *m = &g->wheel[w];
        const MBBody *body = &s->body[b];
        mb_set_origin(s, b, rv3(m->origin[0], m->origin[1], m->origin[2]));
        /* the front hubs keep the template yaw (steering is prescribed on top) */
        double yaw = w < 2 ? 0.0 : m->euler_deg[0];
        mb_set_euler(s, b, yaw, m->euler_deg[1], m->euler_deg[2]);
        mb_set_mass(s, b, m->mass, body->inertia[0], body->inertia[1], body->inertia[2]);
    }
    for (int w = 0; w < 2; w++)
        mb_set_euler(s, car->wheel_body[w], 0.0, 0.0, g->front_wheel_roll_deg[w]);
}

static void fuel_mass(Car *car)
{
    double fuel = car->engine.fuel;
    double fi = car->geo.fuel_inertia_k * fuel;
    mb_set_mass(&car->mb, CAR_B_FUEL, fuel, fi, fi, fi);
}

/* Quaternion of a rotation by `angle` about unit `axis`. */
static RQuat quat_axis(RV3 axis, double angle)
{
    double s = sin(0.5 * angle);
    return (RQuat){axis.x * s, axis.y * s, axis.z * s, cos(0.5 * angle)};
}

/* Initial pose: the car at rest at its static ride height on the plane under init->position.
 * The original instead drops the car from 0.5 m above the track with every coordinate zero
 * (FUN_004a1c10 → FUN_004a1de0: z + 0.5, travels 0) and lets it fall; here we start from the
 * static solution of the setup (FUN_00489f70: the chassis origin sits ride + reference height
 * above the ground, the sliders at their static compression) and relax the remaining error. */
static void initial_state(Car *car, const CarInit *init, double st[CAR_STATES])
{
    memset(st, 0, sizeof(double) * CAR_STATES);
    RacePlane pl = {rv3(0, 0, 1), -init->position.z, 1};
    int hint = 0;
    if (!car->surface.query || !car->surface.query(car->surface.user, init->position, &hint, &pl))
        pl = (RacePlane){rv3(0, 0, 1), -init->position.z, 1};
    double h = rv3_dot(pl.n, init->position) + pl.d;
    RV3 ground = rv3_sub(init->position, rv3_scale(pl.n, h));

    const CarSpec *sp = car->spec;
    double a = car->geo.a, b = car->geo.b;
    double hf = car->setup.ride[0] * R_IN_M + sp->ref_height[0];
    double hr = car->setup.ride[1] * R_IN_M + sp->ref_height[1];
    double z0 = (b * hf + a * hr) / (a + b);
    double pitch = (hr - hf) / (a + b);

    RQuat q = quat_axis(rv3(0, 0, 1), init->yaw);
    q = rquat_mul(q, quat_axis(rv3(0, 1, 0), pitch));
    RV3 axis = rv3_cross(rv3(0, 0, 1), pl.n);
    double sa = rv3_len(axis);
    if (sa > 1e-12)
        q = rquat_mul(quat_axis(rv3_scale(axis, 1.0 / sa), atan2(sa, pl.n.z)), q);
    q = rquat_norm(q);

    RV3 p = rv3_add(ground, rv3_scale(pl.n, z0));
    st[ST_X] = p.x;
    st[ST_Y] = p.y;
    st[ST_Z] = p.z;
    st[ST_QX] = q.x;
    st[ST_QX + 1] = q.y;
    st[ST_QX + 2] = q.z;
    st[ST_QW] = q.w;
    for (int w = 0; w < CAR_WHEELS; w++)
        st[travel_state[w]] = -car->derived.static_defl[w]; /* compression */
    st[ST_LF_STEER] = car->in[CTL_IN_STEER_LF];
    st[ST_RF_STEER] = car->in[CTL_IN_STEER_RF];
    st[ST_ENGINE_RATE] = car->engine.rpm * RPM_TO_OMEGA;
}

/* Relax the initial pose to the static equilibrium: step with the at-rest inputs and scale every
 * rate down after each step (a damped settle; not part of the original). The engine keeps its
 * idle speed; the clutch shaft and gearbox are stopped. */
static void settle(Car *car, double idle_omega)
{
    double st[CAR_STATES];
    for (int i = 0; i < SETTLE_STEPS; i++) {
        double in[CTL_INPUTS];
        memcpy(in, car->in, sizeof in);
        car_physics_step(car, in, SETTLE_DT);
        mb_get_state(&car->mb, st);
        bool last = i == SETTLE_STEPS - 1;
        for (int k = 0; k < CAR_STATES; k++)
            if (is_rate_index(k))
                st[k] *= last ? 0.0 : SETTLE_DAMP;
        st[ST_ENGINE_RATE] = idle_omega;
        car_set_state(car, st);
    }
}

bool car_init(Car *car, const CarInit *init)
{
    memset(car, 0, sizeof *car);
    const CarSpec *spec = carspec_get(init->type);
    if (!spec) {
        fprintf(stderr, "car: bad car type %d\n", init->type);
        return false;
    }
    car->type = init->type;
    car->spec = spec;
    car->options = init->options;
    car->surface = init->surface;
    car->grip_class = init->grip_class;
    car->failure_scale = init->engine_failures;
    car->player = !init->non_player;
    rng_seed(&car->rng, init->seed);
    tyre_tables_init();

    /* engine (FUN_0046dc50 → FUN_0049b750; player class 3 = the car's own engine) */
    engine_init(&car->engine, spec->engine, spec->durability);

    /* setup (FUN_004889c0 default for the type when none is given) */
    if (init->setup) {
        car->setup = *init->setup;
        if (car->setup.car_type != init->type) {
            fprintf(stderr, "car: setup is for car type %d, using it on type %d\n",
                    car->setup.car_type, init->type);
            car->setup.car_type = init->type;
        }
    } else {
        SetupGearDefaults gd;
        gd.forward_gears = car->engine.forward_gears;
        for (int i = 0; i < 8; i++)
            gd.ratio[i] = car->engine.ratios[i];
        gd.final_drive = car->engine.final_drive;
        setup_init(&car->setup);
        setup_default(&car->setup, init->type, init->level, &gd);
    }
    /* FUN_004a1ae0: fuel from the setup */
    car->engine.fuel = setup_fuel_kg(&car->setup);

    /* FUN_004a1de0: derived values, then the model build FUN_004a2030 → FUN_0049e990 */
    setup_derive(&car->setup, &car->derived);
    car_geometry(&car->setup, &car->derived, carspec_brake_torque(spec, init->grip_class),
                 &car->geo);
    int n;
    const MBBodyDesc *tmpl = mb_car_template(&n);
    if (!mb_build(&car->mb, tmpl, n) || car->mb.nbodies != CAR_BODIES ||
        car->mb.nstates != CAR_STATES) {
        fprintf(stderr, "car: body template does not give the 45-state model\n");
        return false; /* FUN_004a12e0 refuses it as well */
    }
    car->mb.second_order_carry = init->options.second_order_carry;
    car->wheel_body[0] = CAR_B_LFWHEEL;
    car->wheel_body[1] = CAR_B_RFWHEEL;
    car->wheel_body[2] = CAR_B_LRWHEEL;
    car->wheel_body[3] = CAR_B_RRWHEEL;
    car->slider_body[0] = CAR_B_LFHUB;
    car->slider_body[1] = CAR_B_RFHUB;
    car->slider_body[2] = CAR_B_LRWHEEL;
    car->slider_body[3] = CAR_B_RRWHEEL;
    apply_geometry(car);
    fuel_mass(car);
    for (int w = 0; w < CAR_WHEELS; w++) {
        susp_spring_params(&car->setup, &car->derived, w, &car->spring_p[w]);
        susp_damper_params(&car->setup, w, &car->damper_p[w]);
        susp_spring_build(&car->spring[w], &car->spring_p[w]);
        susp_damper_build(&car->damper[w], &car->damper_p[w]);
    }

    /* tyres: FUN_004a1740 (records per wheel, class friction), FUN_004a1b10 (cold pressure,
     * 295 K, one thermal update) */
    car->tyre_model = &tyre_model_gpl;
    for (int w = 0; w < CAR_WHEELS; w++) {
        int r = spec->tyre[w];
        if (r < 0 || r >= TYRE_RECORDS)
            r = w < 2 ? 0 : 2;
        tyre_state_init(&car->tyre[w], w, &tyre_records[r], init->grip_class);
        car->tyre_model->reset(&car->tyre[w], car->geo.cold_pressure[w], SLOW_DT_INIT);
    }

    /* controls (FUN_004a1650) and the car data they read */
    controls_init(&car->controls);
    car->ccfg = init->controls;
    car->ccfg.steer_ratio = car->setup.steer_ratio;
    car->ccfg.toe[0] = car->geo.toe_half[0];
    car->ccfg.toe[1] = car->geo.toe_half[1];
    car->ccfg.forward_gears = car->engine.forward_gears;
    car->ccfg.redline = car->engine.redline;
    for (int i = 0; i < 8; i++) {
        car->ccfg.engine_ratios[i] = car->engine.ratios[i];
        car->ccfg.setup_ratios[i] = car->setup.ratio[i];
    }
    car->ccfg.final_drive = car->setup.ratio[SETUP_GEAR_SLOTS - 1];
    for (int k = 0; k < 2; k++)
        car->ccfg.rear_radius[k] = car->tyre[2 + k].rec->radius;

    /* at-rest inputs: wheels straight (toe offsets), no throttle, the stopped-car brake hold
     * (0.36, squared), clutch open, neutral */
    memset(car->in, 0, sizeof car->in);
    car->in[CTL_IN_STEER_LF] = -car->ccfg.toe[0];
    car->in[CTL_IN_STEER_RF] = car->ccfg.toe[1];
    car->in[CTL_IN_BRAKE] = 0.36 * 0.36;
    car->in[CTL_IN_GEAR] = CTL_GEAR_NEUTRAL;
    car->dt = SETTLE_DT;
    car->substeps = 8;

    double st[CAR_STATES];
    initial_state(car, init, st);
    for (int w = 0; w < CAR_WHEELS; w++)
        for (int i = 0; i < CAR_MAX_CONTACTS; i++) /* far: reset at the first contact */
            car->anchor[w][i] = rv3(st[ST_X], st[ST_Y], st[ST_Z]);
    car_set_state(car, st);
    settle(car, st[ST_ENGINE_RATE]);

    /* clean per-tick state after the settle */
    for (int w = 0; w < CAR_WHEELS; w++)
        tyre_begin_tick(&car->tyre[w]);
    memset(&car->fb, 0, sizeof car->fb);
    car->air_speed = 0.0;
    car->sparks = false;
    memset(&car->drec, 0, sizeof car->drec);
    car->nimpacts = car->nsusp_events = 0;
    car->damage_live = true;
    return true;
}
