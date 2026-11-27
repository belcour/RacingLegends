/* race/driveline: Coulomb clamp, clutch, projection constraints and the original closed form. */
#include "race/driveline.h"
#include "test.h"

/* Lotus template inertias: engine .05, clutch .03, outshaft .04, rear wheels .68 */
static const double I5[DL_SHAFTS] = {0.05, 0.03, 0.04, 0.68, 0.68};

static void check_projection(double ratio, double fd, bool locked)
{
    DrivelineProjection p;
    driveline_projection(&p, I5, ratio, fd, locked);
    double w[DL_SHAFTS] = {900.0, 500.0, 120.0, 40.0, 47.0}, w0[DL_SHAFTS], dw[DL_SHAFTS];
    for (int k = 0; k < DL_SHAFTS; k++)
        w0[k] = w[k];
    double rx, ry;
    double dt = 1.0 / 288.0;
    driveline_project(&p, I5, w, dw, dt, &rx, &ry);
    /* constraints hold afterwards */
    CHECK_NEAR(w[DL_OUTSHAFT], fd * 0.5 * (w[DL_LR] + w[DL_RR]), 1e-9);
    if (ratio != 0.0)
        CHECK_NEAR(w[DL_CLUTCH], ratio * w[DL_OUTSHAFT], 1e-9);
    if (locked)
        CHECK_NEAR(w[DL_ENGINE], w[DL_CLUTCH], 1e-9);
    /* idempotent: projecting again changes nothing */
    double w2[DL_SHAFTS];
    for (int k = 0; k < DL_SHAFTS; k++)
        w2[k] = w[k];
    driveline_project(&p, I5, w2, NULL, dt, NULL, NULL);
    for (int k = 0; k < DL_SHAFTS; k++)
        CHECK_NEAR(w2[k], w[k], 1e-9);
    /* the constraint impulse does no work on admissible motions: kinetic energy does not grow,
     * and the generalised momentum along any admissible velocity is conserved */
    double e0 = 0, e1 = 0, m0 = 0, m1 = 0;
    for (int k = 0; k < DL_SHAFTS; k++) {
        e0 += 0.5 * I5[k] * w0[k] * w0[k];
        e1 += 0.5 * I5[k] * w[k] * w[k];
        m0 += I5[k] * w0[k] * w[k];
        m1 += I5[k] * w[k] * w[k];
    }
    CHECK(e1 <= e0 + 1e-9);
    CHECK_NEAR(m0, m1, 1e-6 * m1);
    /* reaction = −Σ I Δω / dt */
    double sx = 0, sy = 0;
    for (int k = 0; k < DL_SHAFTS; k++)
        *(k <= DL_OUTSHAFT ? &sx : &sy) -= I5[k] * dw[k] / dt;
    CHECK_NEAR(rx, sx, 1e-9);
    CHECK_NEAR(ry, sy, 1e-9);
}

int main(void)
{
    /* Coulomb: sticks below capacity (stops the wheel in one step), slides above. */
    double dt = 1.0 / 288.0;
    double t = driveline_brake_torque(5000.0, 1.0, 10.0, 0.0, dt);
    CHECK_NEAR(t, -2880.0, 1e-9);
    CHECK_NEAR(10.0 + t * dt / 1.0, 0.0, 1e-12);
    CHECK_NEAR(driveline_brake_torque(1000.0, 1.0, 10.0, 0.0, dt), -1000.0, 0);
    CHECK_NEAR(driveline_brake_torque(1000.0, 1.0, -10.0, 0.0, dt), 1000.0, 0);
    CHECK_NEAR(driveline_coulomb(10.0, -3.0), 3.0, 0);
    CHECK_NEAR(driveline_coulomb(-10.0, 3.0), 10.0, 0); /* original branch order */
    CHECK_NEAR(driveline_brake_capacity(0.5, 1000.0, 100.0, 7.0), 500 + 4 + 1 + 7, 1e-9);

    /* Clutch: equal speeds and no torques → nothing; sticking clutch equalises the speeds. */
    CHECK_NEAR(driveline_clutch_torque(1.0, 0.05, 100, 0, 0.03, 100, 0, dt), 0.0, 1e-9);
    double we = 220, wc = 200;
    double tc = driveline_clutch_torque(1.0, 0.05, we, 0, 0.03, wc, 0, dt);
    CHECK(fabs(tc) < DL_CLUTCH_CAPACITY);
    CHECK_NEAR(we - tc * dt / 0.05, wc + tc * dt / 0.03, 1e-9);
    /* slipping clutch: full capacity */
    CHECK_NEAR(driveline_clutch_torque(0.5, 0.05, 900, 0, 0.03, 0, 0, dt), 250.0, 1e-9);
    CHECK_NEAR(driveline_gearbox_drag(100.0), -3.0, 1e-12);

    /* LSD capacity sides */
    CHECK_NEAR(driveline_lsd_capacity(100, 50, 1.0, 2.5, 3.4, 0.2, 0.3), 150 * 8.5 * 0.3, 1e-9);
    CHECK_NEAR(driveline_lsd_capacity(-100, 50, 0.5, 2.5, 3.4, 0.2, 0.3), 100 * 8.5 * 0.2, 1e-9);

    for (int locked = 0; locked < 2; locked++) {
        check_projection(0.0, 3.4375, locked);
        check_projection(2.5, 3.4375, locked);
        check_projection(-2.7333, 3.4375, locked);
    }

    /* Closed form of the original (0x49f680) for gear r, locked clutch. */
    double r = 1.8, F = 3.4375, i0 = I5[0], i1 = I5[1], i2 = I5[2], i3 = I5[3];
    DrivelineProjection p;
    driveline_projection(&p, I5, r, F, true);
    double F2 = F * F, inv = 1.0 / (F2 * (i2 + (i1 + i0) * r * r) + 2 * i3);
    CHECK_NEAR(p.p[0][0], -((i1 * r * r + i2) * F2 + 2 * i3) * inv, 1e-12);
    CHECK_NEAR(p.p[1][0], r * r * F2 * inv * i0, 1e-12);
    CHECK_NEAR(p.p[2][0], F2 * r * inv * i0, 1e-12);
    CHECK_NEAR(p.p[1][1], -((i0 * r * r + i2) * F2 + 2 * i3) * inv, 1e-12);
    CHECK_NEAR(p.p[3][3], -0.5 * inv * F2 * (i2 + (i1 + i0) * r * r), 1e-12);
    CHECK_NEAR(p.p[0][3], i3 * r * F * inv, 1e-12);
    CHECK_NEAR(p.p[2][3], F * inv * i3, 1e-12);
    /* neutral, open clutch: engine and clutch free */
    driveline_projection(&p, I5, 0.0, F, false);
    for (int k = 0; k < DL_SHAFTS; k++) {
        CHECK_NEAR(p.p[0][k], 0.0, 0);
        CHECK_NEAR(p.p[1][k], 0.0, 0);
    }
    CHECK_NEAR(p.p[2][2], -2 * i3 / (i2 * F2 + 2 * i3), 1e-12);
    return test_failures ? 1 : 0;
}
