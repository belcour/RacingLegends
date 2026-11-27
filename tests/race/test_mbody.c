/* race/mbody: car template layout, conservation (free body, spinning wheel), slider oscillator
 * frequency, static equilibrium on springs, second-order convergence. */
#include "race/mbody.h"
#include "test.h"

#include <string.h>

#define G 9.80665

static MBBodyDesc desc(const char *name, const char *parent, uint32_t flags, double x, double y,
                       double z, double m, double ixx, double iyy, double izz)
{
    MBBodyDesc d = {0};
    strncpy(d.name, name, MB_NAME_LEN - 1);
    strncpy(d.parent, parent, MB_NAME_LEN - 1);
    d.flags = flags;
    d.origin[0] = x;
    d.origin[1] = y;
    d.origin[2] = z;
    d.mass = m;
    d.inertia[0] = ixx;
    d.inertia[1] = iyy;
    d.inertia[2] = izz;
    return d;
}

static void test_template(void)
{
    int n;
    const MBBodyDesc *t = mb_car_template(&n);
    static MBSystem s;
    CHECK(n == 12);
    CHECK(mb_build(&s, t, n));
    CHECK(s.nstates == 45); /* FUN_004a12e0 requires 45 */
    CHECK(s.ninputs == 2);  /* the two steer angles */
    CHECK(s.nroots == 1 && s.roots[0] == 0);
    static const char *names[] = {"chassis", "fuel", "lfhub", "lfwheel", "rfhub", "rfwheel",
                                  "lrwheel", "rrwheel", "engine", "clutch", "outshaft", "head"};
    static const int first_state[] = {0, 13, 13, 17, 19, 23, 25, 29, 33, 35, 37, 39};
    static const int ndof[] = {6, 0, 1, 1, 1, 1, 2, 2, 1, 1, 1, 3};
    for (int i = 0; i < 12; i++) {
        int b = mb_find(&s, names[i]);
        CHECK(b == i);
        CHECK(s.order[i] == i); /* depth-first order equals the table order */
        CHECK(s.body[i].state_index == first_state[i]);
        CHECK(s.body[i].ndof == ndof[i]);
    }
    CHECK(s.body[2].input == 0 && s.body[4].input == 1);
    CHECK(s.body[3].parent == 2 && s.body[5].parent == 4);
    /* state round trip */
    double st[45], back[45];
    for (int i = 0; i < 45; i++)
        st[i] = 0.01 * (i + 1);
    st[6] = 0, st[7] = 0, st[8] = 0.6, st[9] = 0.8; /* unit quaternion */
    mb_set_state(&s, st);
    mb_get_state(&s, back);
    for (int i = 0; i < 45; i++)
        CHECK_NEAR(back[i], st[i], 1e-12);
    CHECK_NEAR(s.input[0], st[15], 1e-15);
    CHECK_NEAR(s.input[1], st[21], 1e-15);
}

/* Torque-free asymmetric body: world angular momentum and energy are conserved. */
static void test_free_body(void)
{
    MBBodyDesc d = desc("body", "inertial", MB_FREE, 0, 0, 0, 2.0, 1.0, 2.0, 3.0);
    static MBSystem s;
    CHECK(mb_build(&s, &d, 1));
    double st[13] = {1, 0.5, 2, -0.25, 3, 1.0, 0, 0, 0, 1, 0.3, 0.2, 4.0};
    mb_set_state(&s, st);
    mb_start(&s, NULL, NULL);
    RV3 l0 = mb_angular_momentum(&s, mb_body_pos(&s, 0));
    double e0 = mb_kinetic_energy(&s);
    double dt = 1.0 / 288, max_dl = 0, max_de = 0;
    int steps = 288 * 10;
    for (int i = 0; i < steps; i++) {
        mb_step(&s, dt, NULL, NULL);
        RV3 l = mb_angular_momentum(&s, mb_body_pos(&s, 0));
        double dl = rv3_len(rv3_sub(l, l0)) / rv3_len(l0);
        double de = fabs(mb_kinetic_energy(&s) - e0) / e0;
        max_dl = fmax(max_dl, dl);
        max_de = fmax(max_de, de);
    }
    printf("free body 10 s: max |dL|/|L| %.3g, max |dE|/E %.3g\n", max_dl, max_de);
    CHECK(max_dl < 1e-3);
    CHECK(max_de < 1e-3);
    RV3 p = mb_body_pos(&s, 0);
    CHECK_NEAR(p.x, 1 + 0.5 * 10, 1e-9);
    CHECK_NEAR(p.z, 3 + 1.0 * 10, 1e-9);
}

/* Slider on a welded base with a linear spring: period 2π·sqrt(m/k). */
typedef struct Spring { int body; double k; } Spring;

static void spring_forces(MBSystem *s, void *user)
{
    const Spring *sp = user;
    mb_add_joint_force(s, sp->body, MB_LZ, -sp->k * mb_joint_q(s, sp->body, MB_LZ));
}

static void test_oscillator(void)
{
    MBBodyDesc d[2] = {desc("base", "inertial", 0, 0, 0, 0, 0, 0, 0, 0),
                       desc("bob", "base", MB_TZ, 0, 0, 0, 2.0, 0.1, 0.1, 0.1)};
    static MBSystem s;
    CHECK(mb_build(&s, d, 2));
    CHECK(s.nstates == 2);
    Spring sp = {1, 200.0};
    double st[2] = {0.1, 0.0};
    mb_set_state(&s, st);
    mb_start(&s, spring_forces, &sp);
    double dt = 1.0 / 288, prev = 0.1, first = -1, last = -1;
    int crossings = 0;
    for (int i = 1; i <= 288 * 5; i++) {
        mb_step(&s, dt, spring_forces, &sp);
        double q = mb_joint_q(&s, 1, MB_LZ);
        if (prev < 0 && q >= 0) { /* upward zero crossing, interpolated */
            double t = (i - 1 + (-prev) / (q - prev)) * dt;
            if (first < 0)
                first = t;
            last = t;
            crossings++;
        }
        prev = q;
    }
    double period = (last - first) / (crossings - 1);
    double expect = 2 * R_PI * sqrt(2.0 / 200.0);
    printf("oscillator: period %.6f s, expected %.6f s (%d crossings)\n", period, expect, crossings);
    CHECK(crossings >= 7);
    CHECK_NEAR(period, expect, expect * 1e-3);
}

/* Free chassis with a wheel spinning about y and a yaw torque: angular momentum follows the
 * torque exactly and the chassis rolls at ω̇x = Lw·Ωz/Ix (gyroscopic reaction). */
typedef struct Gyro { double tz; } Gyro;

static void gyro_forces(MBSystem *s, void *user)
{
    const Gyro *g = user;
    mb_add_torque_world(s, 0, rv3(0, 0, g->tz));
}

static void build_gyro(MBSystem *s)
{
    MBBodyDesc d[2] = {desc("chassis", "inertial", MB_FREE, 0, 0, 0, 100.0, 10.0, 20.0, 30.0),
                       desc("wheel", "chassis", MB_HINGE_Y | MB_NOGEOM, 0, 0, 0, 0.0, 0.0, 1.0, 0.0)};
    CHECK(mb_build(s, d, 2));
    CHECK(s->nstates == 15);
}

static void test_gyro(void)
{
    static MBSystem s;
    build_gyro(&s);
    double st[15] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 100.0};
    Gyro g = {5.0};
    mb_set_state(&s, st);
    mb_start(&s, gyro_forces, &g);
    RV3 l0 = mb_angular_momentum(&s, rv3(0, 0, 0));
    double dt = 1.0 / 288, max_err = 0;
    int steps = 29; /* ≈ 0.1 s */
    for (int i = 1; i <= steps; i++) {
        mb_step(&s, dt, gyro_forces, &g);
        RV3 l = mb_angular_momentum(&s, rv3(0, 0, 0));
        RV3 expect = rv3_add(l0, rv3(0, 0, g.tz * i * dt));
        max_err = fmax(max_err, rv3_len(rv3_sub(l, expect)));
    }
    double t = steps * dt;
    double wx = s.body[0].v[MB_AX], wx_expect = 100.0 * g.tz * t * t / (2 * 30.0 * 10.0);
    printf("gyro: max |L - (L0 + τt)| %.3g N·m·s, roll rate %.6f, expected %.6f\n", max_err, wx, wx_expect);
    CHECK(max_err < 1e-3);
    CHECK(wx > 0);
    CHECK_NEAR(wx, wx_expect, 0.05 * wx_expect);
}

/* Chassis on four sliding corners with springs/dampers and tyre springs, under gravity. */
typedef struct Car4 { double ks, cs, kt, ct, r0; } Car4;

static void car4_forces(MBSystem *s, void *user)
{
    const Car4 *c = user;
    for (int b = 0; b < s->nbodies; b++)
        mb_add_force_at_origin(s, b, rv3(0, 0, -s->body[b].mass * G));
    for (int b = 1; b < s->nbodies; b++) {
        double q = mb_joint_q(s, b, MB_LZ), qd = mb_joint_qd(s, b, MB_LZ);
        mb_add_joint_force(s, b, MB_LZ, -c->ks * q - c->cs * qd);
        RV3 p = mb_body_pos(s, b), v = mb_point_velocity(s, b, p);
        double fz = c->kt * (c->r0 - p.z) - c->ct * v.z;
        if (fz > 0)
            mb_add_force_at_origin(s, b, rv3(0, 0, fz));
    }
}

static void test_equilibrium(void)
{
    MBBodyDesc d[5] = {desc("chassis", "inertial", MB_FREE, 0, 0, 0, 400.0, 100.0, 300.0, 300.0),
                       desc("lf", "chassis", MB_TZ, 1.2, 0.7, 0, 20.0, 1, 1, 1),
                       desc("rf", "chassis", MB_TZ, 1.2, -0.7, 0, 20.0, 1, 1, 1),
                       desc("lr", "chassis", MB_TZ, -1.2, 0.7, 0, 20.0, 1, 1, 1),
                       desc("rr", "chassis", MB_TZ, -1.2, -0.7, 0, 20.0, 1, 1, 1)};
    static MBSystem s;
    CHECK(mb_build(&s, d, 5));
    Car4 c = {30000.0, 2500.0, 200000.0, 500.0, 0.3};
    double st[21] = {0, 0, 0, 0, 0.32, 0, 0.01, 0.02, 0, 1, 0, 0, 0};
    mb_set_state(&s, st);
    mb_start(&s, car4_forces, &c);
    for (int i = 0; i < 288 * 15; i++)
        mb_step(&s, 1.0 / 288, car4_forces, &c);
    double d_eq = 400.0 * G / (4 * c.ks);
    double ft = (400.0 / 4 + 20.0) * G;
    double z_eq = c.r0 - ft / c.kt - d_eq;
    /* vertical, roll, pitch and suspension motion must have died out; the undamped horizontal
     * and yaw modes keep a small drift from the (first-order, see test_convergence) coupling */
    double maxv = fmax(fabs(s.body[0].v[MB_LZ]), fmax(fabs(s.body[0].v[MB_AX]), fabs(s.body[0].v[MB_AY])));
    for (int b = 1; b < 5; b++)
        maxv = fmax(maxv, fabs(mb_joint_qd(&s, b, MB_LZ)));
    double drift = fmax(fabs(s.body[0].v[MB_LX]), fmax(fabs(s.body[0].v[MB_LY]), fabs(s.body[0].v[MB_AZ])));
    printf("equilibrium: d %.6f (expect %.6f), chassis z %.6f (expect %.6f), max |v| %.3g, drift %.3g\n",
           mb_joint_q(&s, 1, MB_LZ), d_eq, mb_body_pos(&s, 0).z, z_eq, maxv, drift);
    CHECK(drift < 1e-4);
    for (int b = 1; b < 5; b++)
        CHECK_NEAR(mb_joint_q(&s, b, MB_LZ), d_eq, 1e-6);
    CHECK_NEAR(mb_body_pos(&s, 0).z, z_eq, 1e-6);
    CHECK(maxv < 1e-6);
}

/* Convergence at T = 1 s, dt = 1/576..1/2304, against a fine reference (1/147456). A single free
 * body under forces is second order (Heun). Articulated bodies with the original carry-over are
 * only first order: the corrector projects the step-start momenta onto the corrected joints, so
 * the velocity-product term sees only the start velocities (here the spinning wheel dominates).
 * That is the original's formulation (FUN_004b0230 + FUN_004af690); measured here. The extended
 * second-order carry-over (MBSystem.second_order_carry) restores second order. The stiff hub
 * spring needs dt <= 1/576 to be in the asymptotic range. */
static void conv_forces(MBSystem *s, void *user)
{
    (void)user;
    mb_add_torque_world(s, 0, rv3(0.5, 0, 5.0));
    mb_add_force_world(s, 0, rv3(0, 30, 0), rv3(0.5, 0, 0.2));
    if (s->nbodies > 2)
        mb_add_joint_force(s, 2, MB_LZ, -20000.0 * mb_joint_q(s, 2, MB_LZ));
}

static void run_conv(int nb, bool second, int steps, double out[17])
{
    MBBodyDesc d[3] = {desc("chassis", "inertial", MB_FREE, 0, 0, 0, 100.0, 10.0, 20.0, 30.0),
                       desc("wheel", "chassis", MB_HINGE_Y | MB_NOGEOM, 0, 0, 0, 0.0, 0.0, 1.0, 0.0),
                       desc("hub", "chassis", MB_TZ, 1.0, 0.5, 0, 15.0, 0.3, 0.3, 0.3)};
    static MBSystem s;
    CHECK(mb_build(&s, d, nb));
    s.second_order_carry = second;
    double st[17] = {0, 10, 0, 0, 0, 0, 0, 0, 0, 1, 0.2, 0.1, 0.5, 0, 100.0, 0.02, 0};
    mb_set_state(&s, st);
    mb_start(&s, conv_forces, NULL);
    for (int i = 0; i < steps; i++)
        mb_step(&s, 1.0 / steps, conv_forces, NULL);
    mb_get_state(&s, out);
}

static void test_convergence(void)
{
    /* (bodies, second-order carry): 1 body either way and 3 bodies with the extended carry are
     * second order; 3 bodies with the original carry are first order. */
    static const int cases[3][2] = {{1, 0}, {3, 0}, {3, 1}};
    for (int ci = 0; ci < 3; ci++) {
        int nb = cases[ci][0];
        bool second = cases[ci][1];
        double ref[17], a[17], e[3];
        int n = nb == 1 ? 13 : 17;
        run_conv(nb, second, 144 * 1024, ref);
        for (int k = 0; k < 3; k++) {
            run_conv(nb, second, 576 << k, a);
            double m = 0;
            for (int i = 0; i < n; i++)
                if (i != 13) /* wheel angle wraps; its rate is compared */
                    m = fmax(m, fabs(a[i] - ref[i]));
            e[k] = m;
        }
        printf("convergence (%d bodies, %s carry): max error dt=1/576 %.3g, 1/1152 %.3g, "
               "1/2304 %.3g (ratios %.2f, %.2f)\n",
               nb, second ? "second-order" : "original", e[0], e[1], e[2], e[0] / e[1], e[1] / e[2]);
        bool order2 = nb == 1 || second;
        double lo = order2 ? 3.5 : 1.8, hi = order2 ? 4.5 : 2.5;
        CHECK(e[0] / e[1] > lo && e[0] / e[1] < hi);
        CHECK(e[1] / e[2] > lo && e[1] / e[2] < hi);
    }
}

int main(void)
{
    test_template();
    test_free_body();
    test_oscillator();
    test_gyro();
    test_equilibrium();
    test_convergence();
    return test_failures ? 1 : 0;
}
