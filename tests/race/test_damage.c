/* race/damage: record fields, the corner and body mappings, the suspension hook choice, and a
 * synthetic impact sequence on a car (suspension parts bend, a wheel comes off, engine damage
 * cuts the power). Needs no game data. */
#include "race/car.h"
#include "race/damage.h"
#include "test.h"

#include <string.h>

#define LOTUS 5

static RaceFlatGround ground = {0.0, 1};

static void test_record(void)
{
    DamageRecord r = {{0}};
    for (int c = 0; c < 4; c++) {
        damage_set_wheel_level(&r, c, c);
        damage_set_susp_level(&r, c, 3 - c);
    }
    for (int c = 0; c < 4; c++) {
        CHECK(damage_wheel_level(&r, c) == c);
        CHECK(damage_susp_level(&r, c) == 3 - c);
    }
    CHECK(!damage_set_engine(&r, 0.5));
    CHECK((r.w[3] & 0x3f) == 31); /* ftol(0.5·63) */
    CHECK(damage_set_engine(&r, 1.0)); /* > 0.99 and a jump > 0.4: blown */
    CHECK((r.w[3] & 0x3f) == 63);
    r.w[1] = (2u << 26) | (1u << 28) | (3u << 30);
    r.w[3] |= 1u << 16;
    EngineDamage e;
    damage_engine_inputs(&r, &e);
    CHECK_NEAR(e.engine, 1.0, 1e-6);
    CHECK_NEAR(e.oil_leak, 2.0 / 3.0, 1e-6);
    CHECK_NEAR(e.water_leak, 1.0 / 3.0, 1e-6);
    CHECK_NEAR(e.fuel_leak, 1.0, 1e-6);
    CHECK(e.hazard_flag && !e.out_of_fuel);
    CHECK(damage_region_corner(7) == 0 && damage_region_panel(9) == 12);
}

static void test_mappings(void)
{
    PapyRng rng;
    rng_seed(&rng, 12345);
    DamageCar car = {1.0, false, 1.0};
    DamageRecord r = {{0}};
    DamageImpact soft = {20000.0, {1, 0, 0}};
    CHECK(!damage_corner_impact(&r, &rng, &car, &soft, 0, NULL, NULL));
    CHECK(rng.state == 12345u * 1u); /* no draw below the threshold (non-player) */
    /* a vertical hit counts 0.4: 60000·0.4 = 24000 < 25000 */
    DamageImpact vert = {60000.0, {0, 0, 1}};
    CHECK(!damage_corner_impact(&r, &rng, &car, &vert, 0, NULL, NULL));
    DamageImpact hard = {85000.0, {1, 0, 0}};
    int a, b;
    CHECK(damage_corner_impact(&r, &rng, &car, &hard, 1, &a, &b));
    CHECK(a == 0 && b == 0);
    CHECK(damage_wheel_level(&r, 1) >= 1 || damage_susp_level(&r, 1) >= 1);
    CHECK(r.w[3] & (1u << 17));
    /* damage level 0: nothing */
    DamageRecord z = {{0}};
    DamageCar off = {0.0, true, 1.0};
    CHECK(!damage_corner_impact(&z, &rng, &off, &hard, 0, NULL, NULL));
    /* body: 6e5 always damages the engine; below 1e5 nothing and no draws */
    DamageBodyOut o;
    uint32_t s0 = rng.state;
    damage_body_impact(&z, &rng, 1.0, 90000.0, 2, 36, &o);
    CHECK(!o.changed && rng.state == s0);
    damage_body_impact(&z, &rng, 1.0, 600000.0, 2, 36, &o);
    CHECK(o.changed);
    CHECK(damage_engine(&z) >= 0.15);
    CHECK(damage_panel_level(&z, 2) >= 1);
    /* hook choice: spring only for s > 0.5, toe only on front corners */
    int seen[4] = {0}, rear_toe = 0;
    for (int i = 0; i < 4000; i++) {
        DamageSuspHook h;
        int corner = i & 3, level = 1 + (i / 4) % 3;
        damage_suspension_hook(&rng, corner, level, &h);
        seen[h.part]++;
        if (h.part == DAMAGE_SUSP_TOE && corner >= 2)
            rear_toe++;
        if (h.part == DAMAGE_SUSP_SPRING)
            CHECK(h.amount == 1.0 && level >= 2);
        else
            CHECK(h.amount > 0.0 && h.amount <= 1.2); /* (0.45 + 0.75u)·level/3 */
    }
    CHECK(rear_toe == 0);
    for (int k = 0; k < 4; k++)
        CHECK(seen[k] > 0);
}

static Car *new_car(double level, int32_t seed)
{
    CarInit ci;
    memset(&ci, 0, sizeof ci);
    ci.type = LOTUS;
    ci.level = 3;
    ci.surface = (RaceSurface){.query = race_flat_query, .user = &ground};
    ci.seed = seed;
    ci.engine_failures = level;
    Car *c = malloc(car_size());
    if (!car_init(c, &ci)) {
        free(c);
        return NULL;
    }
    return c;
}

static void tick(Car *c)
{
    car_controls_tick(c, NULL, NULL, 8, 1.0 / 36.0);
    for (int k = 0; k < 8; k++)
        car_substep(c, 1.0 / 288.0);
    car_slow_update(c, 1.0 / 36.0);
    car_damage_update(c, 36);
}

/* Synthetic impacts: lateral hits on the left front tyre, then a big body hit. Returns a digest
 * of the damage state. */
static uint32_t impact_sequence(Car *c, bool verbose)
{
    SuspSpringTable spring0 = c->spring[0];
    SuspDamperTable damper0 = c->damper[0];
    double toe0 = c->ccfg.toe[0], camber0 = c->geo.camber_cell[0];
    int changed = 0;
    for (int i = 0; i < 40 && damage_wheel_level(&c->drec, 0) < 3; i++) {
        RV3 p = c->mb.body[CAR_B_LFWHEEL].pos;
        CarImpact imp = {100, 70000.0 + 2000.0 * i, p, rv3(0, -1, 0), true, 0};
        car_impact(c, &imp);
        tick(c);
        changed = (c->ccfg.toe[0] != toe0) + (c->geo.camber_cell[0] != camber0) +
                  (memcmp(&spring0, &c->spring[0], sizeof spring0) != 0) +
                  (memcmp(&damper0, &c->damper[0], sizeof damper0) != 0);
    }
    if (verbose)
        printf("damage: LF wheel %d susp %d, parts bent %d (toe %+.4f camber %+.4f)\n",
               damage_wheel_level(&c->drec, 0), damage_susp_level(&c->drec, 0), changed,
               c->ccfg.toe[0] - toe0, c->geo.camber_cell[0] - camber0);
    CHECK(damage_susp_level(&c->drec, 0) > 0);
    CHECK(changed >= 1);
    CHECK(damage_wheel_level(&c->drec, 0) == 3);
    tick(c);
    CHECK(c->ncontacts[0] == 0); /* the wheel is off */
    CHECK(c->ncontacts[1] == 1);
    /* body hit on the side pod */
    RV3 p = c->mb.body[CAR_B_CHASSIS].pos;
    CarImpact body = {200, 700000.0, p, rv3(0, 1, 0), false, 4};
    car_impact(c, &body);
    double pf0 = c->engine.power_fraction;
    tick(c);  /* body damage processed at the end of this tick */
    tick(c);  /* the housekeeping reads it */
    if (verbose)
        printf("damage: engine d1 %.3f, power fraction %.3f -> %.3f\n", c->damage.engine, pf0,
               c->engine.power_fraction);
    CHECK(c->damage.engine > 0.1);
    CHECK(c->engine.power_fraction < pf0);
    return c->drec.w[1] ^ (c->drec.w[2] * 3u) ^ (c->drec.w[3] * 7u) ^ c->rng.state;
}

static void test_car_damage(void)
{
    Car *a = new_car(1.0, 0x1234567), *b = new_car(1.0, 0x1234567), *z = new_car(0.0, 0x1234567);
    CHECK(a && b && z);
    if (!a || !b || !z)
        return;
    uint32_t da = impact_sequence(a, true), db = impact_sequence(b, false);
    CHECK(da == db); /* same seed, same damage */
    /* damage level 0: impacts are ignored */
    RV3 p = z->mb.body[CAR_B_LFWHEEL].pos;
    CarImpact imp = {100, 500000.0, p, rv3(0, -1, 0), true, 0};
    car_impact(z, &imp);
    tick(z);
    CHECK(z->drec.w[1] == 0 && z->drec.w[2] == 0 && z->drec.w[3] == 0);
    free(a);
    free(b);
    free(z);
}

int main(void)
{
    test_record();
    test_mappings();
    test_car_damage();
    return test_failures ? 1 : 0;
}
