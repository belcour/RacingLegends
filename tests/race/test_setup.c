/* race/setup + race/carspec: defaults, STGP round trip, real setup files (GPL_DIR), Lotus derived
 * values and suspension table spot values. */
#include "core/fs.h"
#include "race/carspec.h"
#include "race/setup.h"
#include "test.h"

#include <string.h>

/* Ford DFV (engine spec 6, 0x547ad8): 5 gears, default ratios and final drive. */
static const SetupGearDefaults dfv = {
    5, {-2.73333335, 0, 2.5, 1.79999995, 1.43478262, 1.24000001, 1.07407403, 1}, 3.4375};

static void lotus_default(Setup *s)
{
    setup_init(s);
    setup_default(s, 5, 3, &dfv);
}

static void test_carspec(void)
{
    CHECK(carspec_find("Lotus") == 5);
    CHECK(carspec_find("lot") == -1);
    const CarSpec *l = carspec_get(5);
    CHECK_NEAR(l->mass, 500, 0);
    CHECK_NEAR(l->wheelbase, 2.411, 1e-6);
    CHECK_NEAR(l->cg_height * 39.4, 13.0, 1e-5);
    CHECK(l->tyre[2] == 5 && l->engine == 6);
    CHECK_NEAR(carspec_wheel_mass(l, 2), 31.6, 1e-6);
    CHECK_NEAR(carspec_tyre_radius(l, 0), 0.31725, 1e-7);
    CHECK_NEAR(carspec_brake_torque(l, 0), 1320, 0);
    CHECK_NEAR(carspec_brake_torque(l, 1), 1320 * 1.22 / 1.52, 1e-3);
    CHECK_NEAR(gear_pair_ratio(88), 31.0 / 9.0, 1e-6);
}

static void test_defaults(void)
{
    Setup s;
    setup_init(&s);
    CHECK_NEAR(s.ratio[0], -35.0 / 13.0, 1e-6);
    CHECK_NEAR(s.ratio[8], 31.0 / 9.0, 1e-6);
    CHECK(s.brake_bias == 60 && s.diff_plates == 5);
    lotus_default(&s);
    static const int idx[9] = {4, 0, 6, 22, 46, 63, 81, 83, 88};
    for (int i = 0; i < 9; i++)
        CHECK(s.ratio_index[i] == idx[i]);
    CHECK_NEAR(s.ratio[0], -35.0 / 13.0, 1e-6);
    CHECK_NEAR(s.ratio[1], 0, 0);
    CHECK_NEAR(s.ratio[2], 38.0 / 15.0, 1e-6);
    CHECK_NEAR(s.fuel, 130 * 0.3524, 1e-9);
    CHECK_NEAR(s.arb[1], 60, 0);
    CHECK(s.forward_gears == 5 && s.level == 3 && s.car_type == 5);
}

static void check_same(const Setup *a, const Setup *b)
{
#define F(x) CHECK_NEAR((float)(a->x), (float)(b->x), 0)
#define I(x) CHECK((a->x) == (b->x))
    for (int i = 0; i < 9; i++) {
        F(ratio[i]);
        I(ratio_index[i]);
    }
    for (int i = 0; i < 4; i++) {
        F(pressure[i]); F(wheel_rate[i]); I(bump[i]); I(rebound[i]); F(camber[i]);
        F(bump_rubber_force[i]); F(travel[i]); F(bump_rubber_len[i]);
    }
    for (int i = 0; i < 2; i++) {
        F(diff_ramp[i]); F(toe[i]); F(arb[i]); F(ride[i]);
    }
    I(diff_plates); F(fuel); F(steer_ratio); I(brake_bias); I(flag);
#undef F
#undef I
}

static void test_roundtrip(void)
{
    Setup s, r;
    lotus_default(&s);
    s.camber[3] = -1.25;
    s.bump[1] = 5;
    s.ride[0] = 2.75;
    s.flag = 0;
    uint8_t buf[300];
    size_t n = setup_write_stgp(&s, buf, sizeof buf);
    CHECK(n == 264);
    CHECK(memcmp(buf, "PGTS\3\0\0\0\xf9\0\0\0", 12) == 0);
    CHECK(buf[263] == ' ');
    setup_init(&r);
    CHECK(setup_read_stgp(&r, buf, n, 0));
    check_same(&s, &r);
    /* ride height clamp on read */
    s.ride[1] = 6.0;
    setup_write_stgp(&s, buf, sizeof buf);
    CHECK(setup_read_stgp(&r, buf, n, 0));
    CHECK_NEAR(r.ride[1], 5.0, 0);
    /* a v4 header is rejected unless asked for (and needs its 257-byte length) */
    buf[4] = 4;
    CHECK(!setup_read_stgp(&r, buf, n, SETUP_READ_ACCEPT_V4));
    CHECK(!setup_read_stgp(&r, buf, n, 0));
    /* v2: 248 bytes, flag forced to 1 */
    uint8_t v2[260];
    memcpy(v2, buf, 260);
    v2[4] = 2;
    v2[8] = 248;
    r.flag = 0;
    CHECK(setup_read_stgp(&r, v2, 260, 0));
    CHECK(r.flag == 1);
}

static void test_files(void)
{
    const char *dir = test_game_dir();
    if (!dir) {
        fprintf(stderr, "test_setup: GPL_DIR not set, skipping real setup files\n");
        return;
    }
    fs_set_root(dir);
    uint8_t *data;
    size_t size;
    Setup s;
    setup_init(&s);
    if (fs_read_all("setups/setupsrx/setuprx.rx1", &data, &size)) {
        CHECK(setup_read_stgp(&s, data, size, 0));
        CHECK_NEAR(s.ratio[0], -2.75, 1e-6);
        CHECK(s.ratio_index[2] == 26);
        CHECK_NEAR(s.wheel_rate[2], 230, 0);
        CHECK(s.brake_bias == 52 && s.bump[2] == 8);
        CHECK_NEAR(s.ride[0], 5.0, 0);
        free(data);
    } else {
        fprintf(stderr, "test_setup: setuprx.rx1 not found\n");
    }
    if (fs_read_all("setups/setups66/setup66.lo1", &data, &size)) {
        CHECK(!setup_read_stgp(&s, data, size, 0));
        CHECK(setup_read_stgp(&s, data, size, SETUP_READ_ACCEPT_V4));
        CHECK_NEAR(s.wheel_rate[0], 90, 0);
        CHECK(s.diff_plates == 6 && s.brake_bias == 58);
        CHECK_NEAR(s.arb[0], 155, 0);
        free(data);
    } else {
        fprintf(stderr, "test_setup: setup66.lo1 not found\n");
    }
}

static void test_derived(void)
{
    Setup s;
    CarDerived d;
    lotus_default(&s);
    setup_derive(&s, &d);
    /* ARCHITECTURE.md: sprung corner loads 125/125/179/179 kg, compression 0.100/0.118 m */
    CHECK_NEAR(d.sprung_mass[0], 125, 1.0);
    CHECK_NEAR(d.sprung_mass[1], d.sprung_mass[0], 1e-9);
    CHECK_NEAR(d.sprung_mass[2], 179, 1.0);
    CHECK_NEAR(d.static_defl[0], -0.100, 0.002);
    CHECK_NEAR(d.static_defl[2], -0.118, 0.002);
    CHECK_NEAR(d.corner_mass[0], d.sprung_mass[0] + 18.0, 1e-9);
    double total = 0;
    for (int w = 0; w < 4; w++)
        total += d.corner_mass[w];
    CHECK_NEAR(total, 577 + 130, 1e-6);
    CHECK_NEAR(d.brake_bias, 0.6, 1e-12);
    CHECK_NEAR(d.lsd_k[0], cos(85 * SETUP_DEG) * 0.3, 1e-12);
    /* at rest the wheel sits at camber: cell + gain·|x| = static camber */
    CHECK_NEAR(d.camber_cell[0] - car_specs[5].camber_gain[0] * d.static_defl[0],
               -1.0 * SETUP_DEG, 1e-12);
    /* ride height: rest offset − compression + loaded radius = ride + reference height */
    for (int w = 0; w < 4; w++)
        CHECK_NEAR(d.rest_offset[w] + d.static_defl[w] +
                       (carspec_tyre_radius(&car_specs[5], w) - d.tyre_defl[w]),
                   3 * 0.02538 + car_specs[5].ref_height[w >> 1], 1e-12);

    CarGeometry g;
    car_geometry(&s, &d, carspec_brake_torque(&car_specs[5], 0), &g);
    CHECK_NEAR(g.chassis_mass, 577 - 2 * 18 - 2 * 31.6, 1e-5);
    CHECK_NEAR(g.a + g.b, 2.411, 1e-6);
    CHECK_NEAR(g.wheel[3].origin[1], -1.523 / 2, 1e-6);
    CHECK_NEAR(g.brake_torque[0], 792, 1e-9);
    CHECK(g.wheel[0].euler_deg[2] < 0 && g.front_wheel_roll_deg[0] == -g.wheel[0].euler_deg[2]);
    CHECK(g.wheel[0].euler_deg[1] > 0 && g.wheel[2].euler_deg[1] < 0);
}

static void test_tables(void)
{
    Setup s;
    CarDerived d;
    lotus_default(&s);
    setup_derive(&s, &d);
    SuspSpringParams sp;
    SuspDamperParams dp;
    SuspSpringTable st;
    SuspDamperTable dt;
    susp_spring_params(&s, &d, 0, &sp);
    susp_damper_params(&s, 0, &dp);
    susp_spring_build(&st, &sp);
    susp_damper_build(&dt, &dp);
    CHECK_NEAR(st.y[0], 0, 0);
    CHECK_NEAR(st.y[1], -122.5, 1e-9);
    RTable sr = susp_spring_rtable(&st);
    CHECK_NEAR(rtable_eval(&sr, 0.05), -612.5, 1e-9);
    CHECK_NEAR(dp.rebound, 0.31, 1e-12);
    CHECK_NEAR(dt.y[35], 0, 0);
    CHECK_NEAR(dt.y[34], 231 * 0.31 * 0.7, 0.05);
    CHECK(dt.y[0] > 0 && dt.y[69] < 0);
    RTable dr = susp_damper_rtable(&dt);
    CHECK_NEAR(rtable_eval(&dr, 0.0), 0.0, 1e-3);
    CHECK_NEAR(rtable_eval(&susp_head_spring, -0.2), 900, 1e-3);
    CHECK_NEAR(rtable_eval(&susp_head_damper, 0.0), 0, 1e-6);
    /* damage */
    SuspSpringTable st2;
    susp_spring_damage(&st2, &sp, 0.5);
    CHECK_NEAR(st2.y[1], -61.25, 1e-9);
    SuspDamperTable dt2;
    susp_damper_damage(&dt2, &dp, 2.0);
    CHECK_NEAR(dt2.y[0], dt.y[0] * 0.05, 1e-9);
    CHECK_NEAR(susp_toe_damage(0.0, 0.5, 0.7), -0.08, 1e-12);
    CHECK_NEAR(susp_camber_damage(-0.01, 1.0), -0.01 - 0.26179948, 1e-12);
}

int main(void)
{
    test_carspec();
    test_defaults();
    test_roundtrip();
    test_files();
    test_derived();
    test_tables();
    return test_failures ? 1 : 0;
}
