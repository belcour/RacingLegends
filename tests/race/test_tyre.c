/* race/tyre: data spot checks, force-law symmetries, peak position, thermal sanity, contact. */
#include "race/tyre.h"
#include "test.h"

#define DT_STEP (1.0 / 288.0)
#define DT_TICK (1.0 / 36.0)
#define STICK_TEST_K 140000.0

/* A warm, loaded tyre on asphalt after one slow update (so pf, Kz, c_rr and grip are set). */
static void make_tyre(TyreState *t, int wheel)
{
    tyre_state_init(t, wheel, &tyre_records[wheel < 2 ? 1 : 5], 3);
    tyre_gpl_reset(t, wheel < 2 ? 20.0 : 28.0, DT_TICK);
    t->kind = 1;
    tyre_gpl_slow_update(t, 0.0, DT_TICK, NULL);
}

static TyreForceIn rolling(double v, double vy, double slip)
{
    TyreForceIn in = {0};
    in.vx = v;
    in.vy = vy;
    in.wr = v + slip;
    in.defl = -0.02;
    in.rim_pen = 0.0;
    in.dx = 1.0; /* far from the anchor: no stiction */
    return in;
}

static void test_data(void)
{
    tyre_tables_init();
    CHECK_NEAR(tyre_records[0].radius, 0.31725, 1e-6);
    CHECK_NEAR(tyre_records[2].radius, 0.34263, 1e-6);
    CHECK_NEAR(tyre_records[5].wheel_mass, 31.6, 1e-5);
    CHECK_NEAR(tyre_records[1].stiff_cap, 6785.714, 1e-3);
    CHECK_NEAR(tyre_class_mu[0][0][0], 1.16, 1e-6);
    CHECK_NEAR(tyre_class_mu[1][1][3], 1.53, 1e-6);
    CHECK_NEAR(tyre_surfaces[1].k[1], -140000.0, 1e-9);
    CHECK_NEAR(tyre_surfaces[6].rr0, 0.45, 1e-7);
    CHECK_NEAR(tyre_surfaces[1].k[0], -1.1e6, 1e-9);
    CHECK(tyre_surfaces[5].marks && !tyre_surfaces[8].marks);
    CHECK_NEAR(tyre_surface(99)->grip, 1.0, 0);
    /* curves: T_F odd with its peak 1.0 near s = 3; T_G = cos² blend; camber grip 1 at 0 */
    CHECK_NEAR(rtable_eval(&tyre_curve_force, 0.0), 0.0, 1e-6); /* float x0: not exactly 0 */
    CHECK_NEAR(rtable_eval(&tyre_curve_force, 1.0), 0.66, 1e-6);
    CHECK_NEAR(rtable_eval(&tyre_curve_force, -2.0), -0.917, 1e-6);
    CHECK_NEAR(rtable_eval(&tyre_curve_force, 3.2), 1.0, 1e-6);
    CHECK_NEAR(rtable_eval(&tyre_curve_blend, 0.0), 1.0, 1e-5);
    CHECK_NEAR(rtable_eval(&tyre_curve_blend, 3.1), 0.5, 1e-6);
    CHECK_NEAR(rtable_eval(&tyre_curve_blend, 8.0), 0.0, 0);
    CHECK_NEAR(rtable_eval(&tyre_camber_grip[0], 0.0), 1.0, 1e-6);
    CHECK_NEAR(rtable_eval(&tyre_camber_grip[0], 3 * 0.0174533), 0.9, 1e-3);
    CHECK_NEAR(rtable_eval(&tyre_camber_grip[1], -4 * 0.0174533), 0.9, 1e-3);
    CHECK_NEAR(rtable_eval(&tyre_curve_trail, 0.0), -1.2, 0.05);
}

static void test_zero_slip(void)
{
    TyreState t;
    TyreForceOut o;
    make_tyre(&t, 0);
    TyreForceIn in = rolling(30.0, 0.0, 0.0);
    tyre_gpl_force(&t, &in, &o);
    CHECK_NEAR(o.fx, 0.0, 1e-2); /* T_F(0) is −4e-7 in the original's float-header table */
    CHECK_NEAR(o.fy, 0.0, 1e-2);
    CHECK_NEAR(o.fz, -t.kz * 0.02, 1e-9);
    CHECK(o.fz > 2000.0);
    CHECK(o.stick_mode == 2);
    CHECK(o.rr_torque > 0.0);
    /* not in contact: nothing */
    in.defl = 0.0;
    tyre_gpl_force(&t, &in, &o);
    CHECK(o.fx == 0.0 && o.fy == 0.0 && o.fz == 0.0 && o.f_stick == 0.0);
}

/* Left/right mirror: LF with vy, sγ equals RF with −vy, −sγ, mirrored lateral outputs. The
 * original's table lookup (0x4a7feb) extrapolates with the forward difference, so ±s do not land
 * on mirrored interpolation segments: the law itself is only mirror-symmetric up to that (a few
 * %), exactly so when no lookup has a negative argument (vy = 0, sγ = 0). */
static void test_mirror(void)
{
    for (int axle = 0; axle < 2; axle++) {
        TyreState l, r;
        make_tyre(&l, 2 * axle);
        make_tyre(&r, 2 * axle + 1);
        for (int k = 0; k < 50; k++) {
            double vy = -4.0 + 0.17 * k, slip = -3.0 + 0.13 * k, sg = -0.1 + 0.004 * k;
            TyreForceIn a = rolling(25.0, vy, slip), b = a;
            a.sin_camber = sg;
            b.vy = -vy;
            b.sin_camber = -sg;
            TyreForceOut oa, ob;
            tyre_gpl_force(&l, &a, &oa);
            tyre_gpl_force(&r, &b, &ob);
            double scale = oa.fz * l.mu_y;
            CHECK_NEAR(oa.fx, ob.fx, 0.04 * scale);
            CHECK_NEAR(oa.fy, -ob.fy, 0.04 * scale);
            CHECK_NEAR(oa.fz, ob.fz, 1e-9 * fabs(oa.fz));
            /* exact for pure longitudinal slip */
            a = rolling(25.0, 0.0, slip);
            b = a;
            tyre_gpl_force(&l, &a, &oa);
            tyre_gpl_force(&r, &b, &ob);
            CHECK_NEAR(oa.fx, ob.fx, 1e-9 * (1 + fabs(oa.fx)));
            CHECK_NEAR(oa.fy, ob.fy, 1e-9);
            CHECK_NEAR(oa.steer_mz, ob.steer_mz, 1e-9);
        }
        /* thermal: mirrored camber heats mirrored zones */
        TyreForceIn a = rolling(25.0, 3.0, 0.0), b = a;
        a.sin_camber = 0.05;
        b.vy = -3.0;
        b.sin_camber = -0.05;
        TyreForceOut o;
        l.kind = r.kind = 1;
        tyre_gpl_force(&l, &a, &o);
        tyre_gpl_force(&r, &b, &o);
        /* use identical sliding power so only the zone weights matter */
        r.fx = l.fx;
        r.fy = -l.fy;
        r.one_minus_g = l.one_minus_g;
        r.neg_vy = -l.neg_vy;
        tyre_gpl_slow_update(&l, 25.0, DT_TICK, NULL);
        tyre_gpl_slow_update(&r, 25.0, DT_TICK, NULL);
        for (int i = 0; i < 3; i++)
            CHECK_NEAR(l.t_tread[i], r.t_tread[i], 1e-9);
        CHECK(l.t_tread[0] != l.t_tread[2]);
    }
}

/* Pure lateral force peaks where the normalized slip is about 3 (T_F peak). */
static void test_peak(void)
{
    TyreState t;
    make_tyre(&t, 0);
    double best = 0, best_vy = 0;
    double v = 40.0;
    for (int k = 1; k < 2000; k++) {
        double vy = -0.005 * k;
        TyreForceIn in = rolling(v, vy, 0.0);
        TyreForceOut o;
        tyre_gpl_force(&t, &in, &o);
        if (o.fy > best) {
            best = o.fy;
            best_vy = vy;
        }
    }
    TyreForceIn in = rolling(v, best_vy, 0.0);
    TyreForceOut o;
    tyre_gpl_force(&t, &in, &o);
    double fs = fmin(o.fz, t.stiff_cap);
    double ca = (t.ca_a * fs + t.ca_b * fs * fs) * t.pf;
    double sy = ca * atan2(-best_vy, v) / (o.fz * t.mu_y);
    CHECK(sy > 2.6 && sy < 3.6);
    CHECK_NEAR(best, o.fz * t.mu_y, 0.02 * best);
    /* longitudinal: driving slip gives forward force, braking backward */
    TyreForceIn d = rolling(v, 0.0, 1.0), b = rolling(v, 0.0, -1.0);
    TyreForceOut od, ob;
    tyre_gpl_force(&t, &d, &od);
    tyre_gpl_force(&t, &b, &ob);
    CHECK(od.fx > 0 && ob.fx < 0);
    CHECK_NEAR(od.fx, -ob.fx, 1e-9 * fabs(od.fx));
}

static void test_thermal(void)
{
    TyreState t;
    make_tyre(&t, 2);
    CHECK_NEAR(t.hot_pressure, 28.0 * 3 * 0.33333f, 1e-9); /* 3·295·P·0.33333/295 */
    double grip0 = t.grip;
    /* hard sliding on asphalt heats the tread above the carcass, raises pressure */
    for (int k = 0; k < 36 * 20; k++) {
        tyre_begin_tick(&t);
        TyreForceIn in = rolling(40.0, -8.0, 0.0);
        TyreForceOut o;
        t.kind = 1;
        for (int s = 0; s < 8; s++)
            tyre_gpl_force(&t, &in, &o);
        tyre_gpl_slow_update(&t, 40.0, DT_TICK, NULL);
    }
    CHECK(t.t_tread[1] > TYRE_AMBIENT_K + 20);
    CHECK(t.t_tread[1] > t.t_carcass[1]);
    CHECK(t.t_carcass[1] > TYRE_AMBIENT_K);
    CHECK(t.hot_pressure > 28.0 * 1.01);
    for (int i = 0; i < 3; i++)
        CHECK(t.t_tread[i] <= t.max_temp && t.t_carcass[i] <= t.max_temp);
    CHECK(t.grip != grip0);
    /* rolling free on grass does not heat (heat factor 0) and cools back toward ambient */
    double hot = t.t_tread[1];
    for (int k = 0; k < 36 * 60; k++) {
        tyre_begin_tick(&t);
        t.kind = 4;
        TyreForceIn in = rolling(40.0, 0.0, 0.0);
        TyreForceOut o;
        tyre_gpl_force(&t, &in, &o);
        tyre_gpl_slow_update(&t, 40.0, DT_TICK, NULL);
    }
    CHECK(t.t_tread[1] < hot);
    CHECK(t.t_tread[1] >= TYRE_AMBIENT_K - 1e-9);
    CHECK(t.grip <= tyre_surfaces[4].grip + 1e-12); /* grass grip factor 0.58 */
}

static void test_stiction(void)
{
    TyreState t;
    make_tyre(&t, 2);
    TyreForceIn in = rolling(0.0, 0.0, 0.0);
    in.dx = 0.005;
    in.dy = -0.004;
    in.brake = 1.0;
    TyreForceOut o;
    tyre_gpl_force(&t, &in, &o);
    CHECK(o.stick_mode == 0);
    CHECK_NEAR(o.f_stick, -STICK_TEST_K * 0.005, 1e-2);
    CHECK_NEAR(o.fy, STICK_TEST_K * 0.004, 1e-2);
    in.dx = 0.011;
    in.dy = 0.0;
    tyre_gpl_force(&t, &in, &o);
    CHECK(o.stick_mode == 1);
    CHECK_NEAR(o.f_stick, -STICK_TEST_K * 0.01, 1e-2);
    in.dx = 0.02;
    tyre_gpl_force(&t, &in, &o);
    CHECK(o.stick_mode == 2 && o.f_stick == 0.0);
}

/* Contact on a flat plane: wheel upright, centre at the static loaded height. */
static void test_contact(void)
{
    TyreState t;
    make_tyre(&t, 0);
    RaceFlatGround g = {0.0, 1};
    RacePlane pl;
    race_flat_query(&g, rv3(0, 0, 0), NULL, &pl);
    TyreWheelPose p = {0};
    p.frame = rm3_identity();
    double h = t.rec->rim_radius + t.rec->sidewall - 0.02;
    p.centre = rv3(1, 2, h);
    p.v_lin = rv3(20, 0, 0);
    p.spin = 20.0 / (t.rec->rim_radius + t.rec->sidewall - 0.02);
    double cam, toe;
    tyre_wheel_angles(0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, &cam, &toe);
    p.camber = cam;
    p.toe = toe;
    RV3 anchor = rv3(0, 0, 0);
    TyreContactOut o;
    tyre_contact(&t, &tyre_model_gpl, &p, &pl, &anchor, 0.0, DT_STEP, &o);
    CHECK_NEAR(o.contact.x, 1.0, 1e-12);
    CHECK_NEAR(o.contact.y, 2.0, 1e-12);
    CHECK_NEAR(o.contact.z, 0.0, 1e-12);
    CHECK_NEAR(o.force_world.z, -t.kz * 0.02, 1e-6);
    CHECK_NEAR(o.force_world.x, 0.0, 1e-2);
    CHECK_NEAR(o.force_world.y, 0.0, 1e-2);
    CHECK_NEAR(o.torque_local.x, 0.0, 1e-2);
    CHECK(anchor.x == o.contact.x && t.kind == 1);
    CHECK_NEAR(o.impact, 0.0, 1e-2);
    /* camber angles: LF camber sign −1, toe sign +1; steer camber added unsigned */
    tyre_wheel_angles(0, 0.01, 0.02, 0.5, 0.1, 0.2, 0.1, &cam, &toe);
    CHECK_NEAR(cam, -(0.5 * 0.01 + 0.02) + 0.02, 1e-12);
    CHECK_NEAR(toe, 0.001, 1e-12);
    tyre_wheel_angles(3, 0.01, 0.02, 0.5, 0.1, 0.2, 0.1, &cam, &toe);
    CHECK_NEAR(cam, 0.025, 1e-12);
    CHECK_NEAR(toe, -0.001, 1e-12);
    /* lifted wheel: no force */
    p.centre.z = 1.0;
    tyre_contact(&t, &tyre_model_gpl, &p, &pl, &anchor, 0.0, DT_STEP, &o);
    CHECK(o.force_world.x == 0 && o.force_world.y == 0 && o.force_world.z == 0);
}

int main(void)
{
    test_data();
    test_zero_slip();
    test_mirror();
    test_peak();
    test_thermal();
    test_stiction();
    test_contact();
    return test_failures ? 1 : 0;
}
