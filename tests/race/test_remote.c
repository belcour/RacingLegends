/* race/remote: the pose tracker's rules (FUN_00499140 / FUN_00498ce0 / FUN_00499300) on
 * synthetic samples: constant-velocity extrapolation, yaw-only rotation, dropped and resetting
 * samples, the ride-height clamp and stale blend, hardness. */
#include "test.h"

#include "race/remote.h"

static RQuat yaw_quat(double a) { return (RQuat){0.0, 0.0, sin(a * 0.5), cos(a * 0.5)}; }

static RemoteTracker flat_tracker(void)
{
    RemoteTracker t;
    remote_init(&t);
    remote_set_ground(&t, rv3(0, 0, 0), rv3(0, 0, 1));
    return t;
}

static void test_constant_velocity(void)
{
    RemoteTracker t = flat_tracker();
    const double v = 50.0, z = 0.3;
    for (int k = 0; k < 6; k++)
        CHECK(remote_sample(&t, k, rv3(v * k / 36.0, 0.0, z), yaw_quat(0.0)));
    CHECK_NEAR(t.vel.x, v, 1e-9);
    CHECK_NEAR(rv3_len(t.acc), 0.0, 1e-9);
    remote_update(&t, 5.0 + 3.0); /* 3 ticks after the last sample */
    CHECK(t.valid);
    double x3 = t.pose.pos.x;
    CHECK_NEAR(x3, v * 8.0 / 36.0, 1e-9);
    CHECK_NEAR(t.pose.pos.z, z, 1e-12);
    CHECK_NEAR(t.hardness, exp(-(3.0 / 9.0) * (3.0 / 9.0)), 1e-12);
    /* fractional ticks (a client running 144 Hz ticks) */
    remote_update(&t, 5.25);
    CHECK_NEAR(t.pose.pos.x, v * 5.25 / 36.0, 1e-9);
    printf("constant velocity: x %.6f m after 3 ticks (exact %.6f), hardness %.4f\n", x3,
           v * 8.0 / 36.0, exp(-1.0 / 9.0));
}

static void test_yaw_rate(void)
{
    RemoteTracker t = flat_tracker();
    const double w = 0.36; /* rad/s */
    for (int k = 0; k < 4; k++)
        remote_sample(&t, k, rv3(0, 0, 0.3), yaw_quat(w * k / 36.0));
    CHECK_NEAR(t.omega.z, w, 1e-3);
    CHECK_NEAR(t.omega.x, 0.0, 1e-9);
    remote_update(&t, 3.0 + 9.0);
    double yaw = atan2(t.pose.rot.m[1][0], t.pose.rot.m[0][0]);
    /* q + q⊗(0,0,ωt/2,0) normalised: tan(Δ/2) = ωt/2 */
    double expect = w * 3.0 / 36.0 + 2.0 * atan(w * 9.0 / 36.0 * 0.5);
    printf("yaw rate %.4f rad/s, extrapolated yaw %.5f rad (expected %.5f)\n", t.omega.z, yaw, expect);
    CHECK_NEAR(yaw, expect, 2e-3);
}

static void test_drops_and_resets(void)
{
    RemoteTracker t = flat_tracker();
    CHECK(remote_sample(&t, 10, rv3(0, 0, 0.3), yaw_quat(0)));
    CHECK(!remote_sample(&t, 10, rv3(1, 0, 0.3), yaw_quat(0))); /* duplicate */
    CHECK(!remote_sample(&t, 9, rv3(1, 0, 0.3), yaw_quat(0)));  /* older */
    CHECK_NEAR(t.pos.x, 0.0, 0.0);
    CHECK(remote_sample(&t, 60, rv3(5, 0, 0.3), yaw_quat(0)));  /* gap > 36: stored, no velocity */
    CHECK(!t.have_vel);
    remote_update(&t, 60 + 37);                                 /* too old: reset */
    CHECK(!t.valid && !t.have);
    CHECK(remote_sample(&t, 100, rv3(0, 0, 0.3), yaw_quat(0)));
    CHECK(remote_sample(&t, 50, rv3(0, 0, 0.3), yaw_quat(0)));  /* < −36: reset, then stored */
    CHECK(t.tick == 50 && !t.have_vel);
}

static void test_ride_height(void)
{
    RemoteTracker t = flat_tracker();
    remote_sample(&t, 0, rv3(0, 0, 0.1), yaw_quat(0));
    remote_update(&t, 0.0);
    CHECK_NEAR(t.pose.pos.z, 0.225, 1e-12);       /* lifted to the minimum */
    remote_sample(&t, 1, rv3(0, 0, 0.5), yaw_quat(0));
    remote_update(&t, 1.0 + 7.0);                  /* n = 7: 40 % towards 0.29 */
    double h0 = 0.5 + t.vel.z * 7.0 / 36.0;
    printf("stale blend at n = 7: z %.4f (unblended %.4f)\n", t.pose.pos.z, h0);
    CHECK(t.pose.pos.z < h0 && t.pose.pos.z > 0.29);
    remote_update(&t, 1.0 + 12.0);                 /* n ≥ 10: at 0.29 */
    CHECK_NEAR(t.pose.pos.z, 0.29, 1e-9);
}

int main(void)
{
    test_constant_velocity();
    test_yaw_rate();
    test_drops_and_resets();
    test_ride_height();
    return test_failures ? 1 : 0;
}
