/* race/engine and race/rng: DFV curve facts, idle equilibrium, housekeeping basics, RNG. */
#include "race/engine.h"
#include "race/rng.h"
#include "test.h"

#define HP 745.7 /* W per mechanical horsepower */

static double power_hp(Engine *e, double rpm)
{
    return engine_torque(e, rpm, 1.0) * rpm * 2.0 * 3.14159265358979 / 60.0 / HP;
}

int main(void)
{
    Engine e;
    engine_init(&e, ENGINE_DFV, 0.7);
    CHECK_NEAR(e.redline, 9400.0, 0);
    CHECK(e.forward_gears == 5);

    /* The cubic passes through the spec points with zero slope at peak torque. */
    const EngineSpec *s = e.spec;
    double r = s->torque_rpm;
    CHECK_NEAR(((e.bmep[0] * r + e.bmep[1]) * r + e.bmep[2]) * r + e.bmep[3], 215.0, 1e-9);
    CHECK_NEAR((3 * e.bmep[0] * r + 2 * e.bmep[1]) * r + e.bmep[2], 0.0, 1e-9);
    r = s->power_rpm;
    CHECK_NEAR(((e.bmep[0] * r + e.bmep[1]) * r + e.bmep[2]) * r + e.bmep[3], 187.0, 1e-9);
    CHECK_NEAR(e.bmep[3], 78.0, 1e-9);

    /* Full throttle: net torque = BMEP·V/4π: 353.6 N·m at 7300 rpm by formula; the table
     * (200 rpm samples, linear) gives 353.5 there. */
    CHECK_NEAR(engine_torque(&e, 7200.0, 1.0), ((e.bmep[0] * 7200 + e.bmep[1]) * 7200 + e.bmep[2]) * 7200 * 183.0 * 0.008987795 + e.bmep[3] * 183.0 * 0.008987795, 1e-9);
    CHECK_NEAR(engine_torque(&e, 7300.0, 1.0), 353.6, 0.1);
    double p8900 = power_hp(&e, 8900.0);
    printf("DFV: 353.6 N·m check, %.1f hp @ 8900, %.1f hp @ 9400\n", p8900, power_hp(&e, 9400.0));
    CHECK_NEAR(p8900, 406.0, 1.0);
    CHECK_NEAR(power_hp(&e, 9400.0), 399.0, 1.0);
    /* peak power near 8900 */
    double best = 0, best_rpm = 0;
    for (double rpm = 6000; rpm <= 11000; rpm += 50) {
        double p = power_hp(&e, rpm);
        if (p > best) {
            best = p;
            best_rpm = rpm;
        }
    }
    printf("DFV peak %.1f hp @ %.0f rpm\n", best, best_rpm);
    CHECK(best_rpm >= 8700 && best_rpm <= 9100);

    /* Idle equilibrium at zero throttle: idle torque balances friction near 1070 rpm. */
    double lo = 500, hi = 3000;
    for (int i = 0; i < 60; i++) {
        double mid = 0.5 * (lo + hi);
        if (engine_torque(&e, mid, 0.0) > 0)
            lo = mid;
        else
            hi = mid;
    }
    printf("DFV idle equilibrium %.1f rpm, engine braking %.1f N·m @ 9000\n", lo,
           engine_torque(&e, 9000, 0.0));
    CHECK_NEAR(lo, 1070.0, 15.0);
    CHECK_NEAR(engine_torque(&e, 9000, 0.0), -100.0, 20.0);
    /* a dead engine: no idle term, only friction */
    e.power_fraction = 0.0;
    CHECK(engine_torque(&e, 3000, 1.0) < 0.0);
    e.power_fraction = 1.0;

    /* Other engines' peak power (ARCHITECTURE.md): Repco 352, BRM 431, Maserati 388,
     * Weslake 416, Ferrari 414, Honda 439 hp. */
    static const double peak[6] = {352, 431, 388, 416, 414, 439};
    for (int t = 0; t < 6; t++) {
        Engine x;
        engine_init(&x, t, 1.0);
        double m = 0;
        for (double rpm = 3000; rpm <= x.redline; rpm += 25) {
            double p = power_hp(&x, rpm);
            m = p > m ? p : m;
        }
        printf("%-10s peak %.1f hp\n", x.spec->name, m);
        CHECK_NEAR(m, peak[t], 2.0);
    }

    /* RNG: multiplicative, zero stays zero. */
    PapyRng g;
    rng_seed(&g, 1);
    CHECK(rng_int(&g) == 0x19660d);
    CHECK((uint32_t)rng_int(&g) == (uint32_t)(0x19660du * 0x19660du));
    rng_seed(&g, 0);
    CHECK(rng_uniform(&g) == 0.0);
    rng_seed(&g, 12345);
    double sum = 0, sum2 = 0;
    for (int i = 0; i < 20000; i++) {
        double u = rng_uniform(&g);
        CHECK(u >= 0.0 && u < 1.0);
        double n = rng_normal(&g);
        sum += n;
        sum2 += n * n;
    }
    CHECK_NEAR(sum / 20000, 0.0, 0.05);
    CHECK_NEAR(sum2 / 20000, 1.0, 0.05);

    /* Housekeeping: healthy engine at 8000 rpm full throttle for 10 s burns fuel, warms up and
     * keeps full power; no failure with failure_scale 0. */
    engine_init(&e, ENGINE_DFV, 0.7);
    e.fuel = 50.0;
    e.air_speed = 50.0;
    rng_seed(&g, 0x2545f491);
    EngineTickIn in = {.dt = 1.0 / 36.0, .player = true, .failure_scale = 0.0};
    EngineTickOut out;
    for (int i = 0; i < 360; i++) {
        engine_torque(&e, 8000, 1.0);
        engine_tick(&e, &in, &g, &out);
        CHECK(!out.failed && !out.out_of_fuel_event);
    }
    double burn = 50.0 - e.fuel;
    printf("10 s @ 8000 rpm WOT: fuel %.3f kg, water %.1f C, oil %.1f C, oilP %.2f, fuelP %.2f\n",
           burn, e.water_temp, e.oil_temp, e.oil_pressure, e.fuel_pressure);
    CHECK(burn > 0.1 && burn < 1.0);
    CHECK_NEAR(e.power_fraction, 1.0, 0);
    CHECK_NEAR(e.oil_pressure, 5.45, 1e-12);
    CHECK(e.water_temp > 20.0 && e.oil_temp > 20.0);
    CHECK_NEAR(out.sound_rpm, 8000, 1e-9);

    /* out of fuel raises the event once and kills the power */
    e.fuel = 0.0005;
    engine_tick(&e, &in, &g, &out);
    CHECK(out.out_of_fuel_event);
    CHECK_NEAR(e.power_fraction, 0.0, 0);

    /* with failure scale 1 and heavy over-rev a failure eventually happens */
    engine_init(&e, ENGINE_DFV, 0.7);
    e.fuel = 50.0;
    in.failure_scale = 1.0;
    int failed_at = -1;
    for (int i = 0; i < 36 * 600 && failed_at < 0; i++) {
        engine_torque(&e, 10500, 1.0);
        engine_tick(&e, &in, &g, &out);
        if (out.failed)
            failed_at = i;
    }
    printf("over-rev failure after %.1f s\n", failed_at / 36.0);
    CHECK(failed_at > 0);
    CHECK(out.new_engine_damage >= 0.6);

    return test_failures ? 1 : 0;
}
