#include "race/engine.h"

#include <math.h>
#include <stddef.h>

/* 0x547ad8 (values are the exe's floats; the f suffix keeps them bit-identical). Fields:
 * name, low rpm/BMEP, peak-torque rpm/BMEP, peak-power rpm/BMEP, stroke, displacement,
 * cylinders, valves/cyl, valve diameter, redline, oil/water quantity, oil/water cooling,
 * forward gears, ratios R N 1..6, final drive. */
const EngineSpec engine_specs[ENGINE_COUNT] = {
    {"Repco V8", 4000, 190, 6000, 210, 8000, 190,
     2.55f, 183, 8, 1, 1.875f, 8700, 10, 12, 0.0012f, 0.0025f, 5,
     {-2.7333333f, 0, 2.7333333f, 1.8f, 1.4347826f, 1.24f, 1.074074f, 1}, 3.4375f},
    {"H16", 600, 78, 9600, 184, 11000, 168,
     1.925f, 183, 16, 1, 1.5f, 11200, 10, 12, 0.0012f, 0.0025f, 6,
     {-2.7333333f, 0, 2.7333333f, 1.9473684f, 1.5454545f, 1.3333334f, 1.1538461f, 1}, 4.071429f},
    {"Maserati", 0, 75, 7500, 193, 9600, 175,
     2.2f, 183, 12, 2, 1.15f, 10000, 10, 12, 0.0012f, 0.0025f, 5,
     {-2.7333333f, 0, 2.7333333f, 1.8f, 1.4347826f, 1.24f, 1.074074f, 1}, 3.4375f},
    {"Weslake", 0, 75, 8300, 195, 10000, 180,
     2.36f, 183, 12, 2, 1.14f, 10400, 10, 12, 0.0014f, 0.0025f, 5,
     {-2.7333333f, 0, 2.7333333f, 1.8f, 1.4347826f, 1.24f, 1.074074f, 1}, 3.7333333f},
    {"Ferrari", 0, 73, 8500, 182, 10500, 170,
     2.11f, 183, 12, 2, 1.16f, 10900, 10, 12, 0.0012f, 0.0025f, 5,
     {-2.7333333f, 0, 2.7333333f, 1.8f, 1.4347826f, 1.24f, 1.074074f, 1}, 3.7333333f},
    {"Honda", 800, 76, 9800, 180, 11300, 168,
     2.06f, 183, 12, 2, 1.15f, 11500, 10, 12, 0.0012f, 0.0025f, 5,
     {-2.7333333f, 0, 2.7333333f, 1.8f, 1.4347826f, 1.24f, 1.074074f, 1}, 3.7333333f},
    {"Ford DFV", 0, 78, 7300, 215, 9300, 187,
     2.55f, 183, 8, 2, 1.34f, 9400, 10, 12, 0.0012f, 0.0025f, 5,
     {-2.7333333f, 0, 2.5f, 1.8f, 1.4347826f, 1.24f, 1.074074f, 1}, 3.4375f},
    {"2.0L street", 0, 90, 3100, 147, 5000, 117,
     2.67f, 122, 4, 1, 2, 5500, 5, 7, 0.0012f, 0.0025f, 4,
     {-2.7333333f, 0, 2.7333333f, 1.8f, 1.3333334f, 1, 1.1538461f, 1}, 3.4375f},
    {"2.0L race", 0, 88, 3800, 188, 5500, 160,
     2.62f, 122, 4, 1, 2.25f, 6200, 7, 9, 0.0012f, 0.0025f, 4,
     {-2.7333333f, 0, 2.7333333f, 1.8f, 1.3333334f, 1.1538461f, 1.1538461f, 1}, 3.4375f},
    {"2.5L race", 0, 83, 5400, 210, 8000, 170,
     2.3f, 153, 6, 1, 1.9f, 8200, 10, 12, 0.0012f, 0.0025f, 5,
     {-2.7333333f, 0, 2.7333333f, 1.8f, 1.4347826f, 1.24f, 1.074074f, 1}, 3.4375f},
};

#define MEP_TO_TORQUE 0.008987795 /* psi·in³ → N·m (/4π per cycle), 0x49b320 / 0x49b6e0 */
#define TABLE_DRPM 200.0
#define IDLE_TORQUE 26.0          /* 0x55b434: idle term 26·pf·1000/max(rpm, 1000) N·m */
#define RPM_PER_RAD_S 9.5493      /* 0x4a0460 (the controls use 9.549296) */

/* The original solves the 4×4 system in closed form in float; this writes the cubic as
 * B1 + u²(α + βu) with u = r − r1 (zero slope at r1 by construction) and expands it. */
void engine_bmep_cubic(const EngineSpec *s, double out[4])
{
    double r1 = s->torque_rpm, b1 = s->torque_bmep;
    double u0 = s->low_rpm - r1, u2 = s->power_rpm - r1;
    double p = (s->low_bmep - b1) / (u0 * u0);
    double q = (s->power_bmep - b1) / (u2 * u2);
    double beta = (q - p) / (u2 - u0);
    double alpha = p - beta * u0;
    out[0] = beta;
    out[1] = alpha - 3.0 * beta * r1;
    out[2] = -2.0 * alpha * r1 + 3.0 * beta * r1 * r1;
    out[3] = b1 + alpha * r1 * r1 - beta * r1 * r1 * r1;
}

/* Up = rpm·stroke/6 (piston speed, ft/min); the last term grows with the square of a gas-speed
 * index f = (displacement per cylinder / 61162.992) / (intake valve area in m²). */
double engine_fmep(const EngineSpec *s, double rpm)
{
    double up = rpm * (1.0 / 6.0) * s->stroke_in;
    double valve_area = s->valve_dia_in * s->valve_dia_in * 0.785398 * s->valves_per_cyl * 0.00064516;
    double f = s->displacement_in3 / (s->cylinders * 61162.992) / valve_area;
    return (up * 6.5476e-07 + 0.0030476) * up + 12.964 +
           (1.1 + 60.0 * f * f) * 1e-09 * rpm * rpm * 105.93288;
}

static void table_view(RTable *t, const double *y)
{
    t->x0 = 0.0;
    t->inv_dx = 1.0 / TABLE_DRPM;
    t->n = ENGINE_TABLE_SAMPLES - 2;
    t->y = y;
}

void engine_init(Engine *e, int type, double durability)
{
    if (type < 0 || type >= ENGINE_COUNT)
        type = ENGINE_DFV;
    const EngineSpec *s = &engine_specs[type];
    *e = (Engine){0};
    e->spec = s;
    e->type = type;
    e->forward_gears = s->forward_gears;
    for (int i = 0; i < 8; i++)
        e->ratios[i] = s->ratios[i];
    e->final_drive = s->final_drive;
    e->durability = durability;
    /* 0x49b230 */
    e->ambient = 20.0;
    e->redline = s->redline;
    engine_bmep_cubic(s, e->bmep);
    for (int i = 0; i < ENGINE_TABLE_SAMPLES; i++) {
        double rpm = i * TABLE_DRPM;
        double fmep = engine_fmep(s, rpm);
        double bmep = ((rpm * e->bmep[0] + e->bmep[1]) * rpm + e->bmep[2]) * rpm + e->bmep[3];
        e->gross_y[i] = (fmep + bmep) * s->displacement_in3 * MEP_TO_TORQUE;
        e->friction_y[i] = fmep * s->displacement_in3 * MEP_TO_TORQUE;
    }
    table_view(&e->gross_table, e->gross_y);
    table_view(&e->friction_table, e->friction_y);
    e->oil_temp = e->ambient;
    e->oil = s->oil_capacity;
    e->water = s->water_capacity;
    e->water_temp = e->ambient;
    e->oil_cooling = s->oil_cooling;
    e->water_cooling = s->water_cooling;
    e->power_fraction = 1.0;
    e->rpm = 1100.0;
    e->running = true;
}

double engine_torque(Engine *e, double rpm, double throttle)
{
    e->rpm = rpm < 0.0 ? 0.0 : rpm;
    e->throttle = throttle;
    double gross = rtable_eval(&e->gross_table, e->rpm) * e->power_fraction;
    double idle = IDLE_TORQUE * e->power_fraction * 1000.0 / (rpm >= 1000.0 ? rpm : 1000.0);
    double t = gross - idle;
    if (t < 0.0)
        t = 0.0;
    e->gross_torque = t * throttle + idle; /* the idle term is not throttled */
    double fr = rtable_eval(&e->friction_table, e->rpm);
    e->friction_torque = rpm < 0.0 ? -fr : fr;
    return e->gross_torque - e->friction_torque;
}

double engine_torque_omega(Engine *e, double omega, double throttle)
{
    return engine_torque(e, omega * RPM_PER_RAD_S, throttle);
}

static double clamp01(double x) { return x > 1.0 ? 1.0 : x < 0.0 ? 0.0 : x; }

#define PRESSURE_NOMINAL 5.45 /* oil and fuel pressure at full supply */

void engine_tick(Engine *e, const EngineTickIn *in, PapyRng *rng, EngineTickOut *out)
{
    const double dt = in->dt;
    const double d1 = in->damage.engine, d2 = in->damage.engine2;
    *out = (EngineTickOut){0};

    /* Power fraction from engine damage: an intermittent half loss in the middle range. */
    double loss = d1;
    if (d1 < 0.95 && d1 > 0.05 && !(d1 < rng_uniform(rng)))
        loss = d1 * 0.5;
    e->power_fraction = 1.0 - loss;
    if (d2 > 0.01) {
        if (d2 > 0.95 || rng_uniform(rng) < 0.75)
            e->power_fraction -= d2;
        else
            e->power_fraction -= d2 * 0.5;
        if (e->power_fraction < 0.0)
            e->power_fraction = 0.0;
    }

    /* Powers (W) and fuel: 240 g/kWh of indicated power. 0.10471971 = 2π/60. */
    e->gross_power = e->gross_torque * e->rpm * 0.10471971;
    e->friction_power = e->friction_torque * e->rpm * 0.10471971;
    e->fuel -= dt * e->gross_power * 240.0 * 2.7777777e-10;
    if (e->fuel <= 0.001) {
        e->fuel = 0.0;
        e->power_fraction = 0.0;
        if (!in->damage.out_of_fuel)
            out->out_of_fuel_event = true;
    }

    /* Fuel pressure; a dead engine only builds it with rpm. */
    double fuel_p = e->fuel < 5.0 ? e->fuel * 0.2 * PRESSURE_NOMINAL : PRESSURE_NOMINAL;
    if (!e->running || e->power_fraction <= 0.0) {
        e->power_fraction = 0.0;
        e->fuel_pressure = clamp01(e->rpm / e->redline) * fuel_p;
    } else {
        e->fuel_pressure = fuel_p;
    }
    if (e->fuel_pressure < 1.09 && e->fuel_pressure * 0.8256881 < rng_uniform(rng))
        e->power_fraction *= 0.65; /* starvation */

    /* Oil pressure. In the power-loss branch rpm > 0.35·redline, so the pressure equals its
     * nominal value and the factor is always 1/0.6 = 1.67: an original bug, kept (0x49bbd4).
     * With no oil left the original divides 0 by 0 here. */
    double oil_low = e->spec->oil_capacity * 0.75, rpm_low = e->redline * 0.35;
    double oil_p = e->oil < oil_low ? e->oil / oil_low * PRESSURE_NOMINAL : PRESSURE_NOMINAL;
    e->oil_pressure = e->rpm <= rpm_low ? oil_p * e->rpm / rpm_low : oil_p;
    if (e->oil_pressure < 3.27 && e->rpm > rpm_low)
        e->power_fraction *= e->oil_pressure / (oil_p * 0.6);

    /* Temperatures: friction heat into the oil, indicated power into the water, each cooled
     * towards ambient at k·(√v + 1). */
    double cool = sqrt(e->air_speed) + 1.0;
    double t = dt * e->friction_power / (e->oil * 9200.0) + e->oil_temp;
    e->oil_temp = t - (t - e->ambient) * e->oil_cooling * dt * cool;
    t = dt * e->gross_power / (e->water * 15000.0) + e->water_temp;
    e->water_temp = t - (t - e->ambient) * e->water_cooling * dt * cool;

    /* Leaks. */
    double l = in->damage.oil_leak;
    if (l > 0.0 && (e->oil -= l * l * dt * 0.2) < 0.0)
        e->oil = 0.0;
    l = in->damage.water_leak;
    if (l > 0.0 && (e->water -= l * l * dt * 0.8) < 0.0)
        e->water = 0.0;
    l = in->damage.fuel_leak;
    if (l > 0.0 && (e->fuel -= l * l * dt * 2.5 * 0.75) < 0.0)
        e->fuel = 0.0;

    /* Random failure, rolled at most every 0.2 s over the accumulated time. */
    double acc = e->failure_time += dt;
    if (in->player && acc > 0.2) {
        double load = (e->friction_power + e->gross_power) * 4e-06;
        load = load * load;
        if (load > 1.0)
            load = 1.0;
        if (load < 0.3)
            load = 0.3;
        double hazard = load * acc / 72000.0;
        if (d1 > 0.05 && e->rpm > e->redline * 0.6)
            hazard += d1 * acc / 900.0;
        if (e->water_temp > 100.0) {
            double x = fmin((e->water_temp - 100.0) / 70.0, 1.0);
            hazard += acc / 120.0 * x * x;
        }
        if (e->oil_temp > 115.0) {
            double x = fmin((e->oil_temp - 115.0) / 70.0, 1.0);
            hazard += acc / 120.0 * x * x;
        }
        double rev = 100.0 + e->redline * 0.995;
        if (e->rpm > rev) {
            double x = fmin((e->rpm - rev) / (e->redline * 1.12 - rev), 1.0);
            double y = load * x;
            hazard += acc * 10.0 * y * y * y;
        }
        if (e->oil_pressure < PRESSURE_NOMINAL && e->rpm > rpm_low) {
            double x = fmin((e->rpm - rpm_low) / (e->redline - rpm_low), 1.0);
            double z = 1.0 - e->oil_pressure / PRESSURE_NOMINAL;
            hazard += acc / 60.0 * x * x * z * z;
        }
        if (in->damage.hazard_flag && in->damage.fuel_leak > 0.0)
            hazard += acc / 35.0 * in->damage.fuel_leak;
        if (rng_uniform(rng) * e->durability < in->failure_scale * hazard) {
            double add = fmin(rng_uniform(rng) * 1.2 + 0.6, 1.0);
            double d = d1 + add;
            if (d >= 1.0) {
                d = 1.0;
                e->power_fraction = 0.0;
            }
            out->failed = true;
            out->new_engine_damage = d;
        }
        e->failure_time = 0.0;
    }

    /* Engine sound feed (0x4a26c0). */
    if (in->player) {
        double p = e->power_fraction < 0.0001 ? 0.0 : e->gross_power + e->friction_power * 0.33;
        double rpm = e->power_fraction < 0.0001 ? 0.0 : e->rpm;
        if (rpm <= 140.0) {
            out->sound_load = 0.0;
            out->sound_rpm = 140.0;
        } else {
            out->sound_load = (p < 0.0 ? 0.0 : p > 422000.0 ? 422000.0 : p) * 2.3696682e-06;
            out->sound_rpm = rpm;
        }
    }
}
