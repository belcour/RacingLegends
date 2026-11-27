/* race/engine: the original's engine model — specs, MEP torque tables, torque, and the per-tick
 * housekeeping (power fraction, fuel, pressures, temperatures, leaks, random failures).
 *
 * Original: engine object at car+0xc (0x49b200), init 0x49b750 → 0x49b230, torque 0x49b7f0
 * (called through the op-14 thunk 0x4a0460 with rpm = ω·9.5493), housekeeping 0x49b8e0 (once per
 * 36 Hz tick from 0x4a4230 with dt = 1/36). See ARCHITECTURE.md "Engine".
 *
 * Specs (0x547ad8, 10 × 0x68 bytes, names via 0x547ab0): +0/+4 low rpm & BMEP (psi), +8/+0xc
 * peak-torque rpm & BMEP, +0x10/+0x14 peak-power rpm & BMEP, +0x18 stroke (in), +0x1c displacement
 * (in³), +0x20 cylinders (float), +0x24 intake valves per cylinder (float), +0x28 valve diameter
 * (in), +0x2c redline, +0x30/+0x34 oil/water quantity, +0x38/+0x3c oil/water cooling
 * coefficients, +0x40 forward gears (int32), +0x44..+0x60 default ratios R, N, 1..6, +0x64 final
 * drive.
 *
 * Torque tables: torque = MEP·displacement·0.008987795 (psi·in³ → N·m over 4π), sampled every
 * 200 rpm from 0 to 12800 (65 samples) and evaluated with the original lookup (race/rtable).
 * Units: rpm, N·m, W, kg (fuel), °C. The housekeeping is a slow model: it takes dt and draws from
 * the RNG it is given (SIM_DESIGN.md §2). Damage comes in as plain values and events go out as
 * flags, so the module does not know about the damage record or the car object. */
#ifndef GPL_RACE_ENGINE_H
#define GPL_RACE_ENGINE_H

#include <stdbool.h>

#include "race/rng.h"
#include "race/rtable.h"

#define ENGINE_COUNT 10
#define ENGINE_TABLE_SAMPLES 65 /* 0..12800 rpm, 200 rpm apart (table n = 63) */
#define ENGINE_DFV 6

typedef struct EngineSpec {
    const char *name;
    double low_rpm, low_bmep;       /* +0x00, +0x04 */
    double torque_rpm, torque_bmep; /* +0x08, +0x0c: peak torque, zero BMEP slope */
    double power_rpm, power_bmep;   /* +0x10, +0x14 */
    double stroke_in;               /* +0x18 */
    double displacement_in3;        /* +0x1c */
    double cylinders;               /* +0x20 */
    double valves_per_cyl;          /* +0x24 intake valves */
    double valve_dia_in;            /* +0x28 */
    double redline;                 /* +0x2c */
    double oil_capacity;            /* +0x30 */
    double water_capacity;          /* +0x34 */
    double oil_cooling;             /* +0x38 per (°C·s·(√v+1)) */
    double water_cooling;           /* +0x3c */
    int forward_gears;              /* +0x40 */
    double ratios[8];               /* +0x44: R, N, 1st..6th */
    double final_drive;             /* +0x64 */
} EngineSpec;

/* The 10 engine specs of gpl.exe 1.2.0.2 (0x547ad8). 0 Repco V8, 1 BRM H16, 2 Maserati V12,
 * 3 Weslake V12, 4 Ferrari V12, 5 Honda V12, 6 Ford DFV, 7-9 2.0L street / 2.0L race / 2.5L race. */
extern const EngineSpec engine_specs[ENGINE_COUNT];

/* Engine state. Field comments give the original object offsets. */
typedef struct Engine {
    const EngineSpec *spec;   /* +0x90 */
    int type;                 /* +0x8c */
    double bmep[4];           /* +0x00: BMEP cubic a·r³ + b·r² + c·r + d (psi) */
    double redline;           /* +0x10 */
    double ambient;           /* +0x1c: 20 °C */
    double air_speed;         /* +0x20: car air speed (m/s, car+0x4f8), cooling; set by caller */
    double rpm;               /* +0x24: last torque call (clamped >= 0) */
    double throttle;          /* +0x28 */
    double gross_torque;      /* +0x2c: indicated torque incl. idle term */
    double friction_torque;   /* +0x30 */
    double gross_power;       /* +0x34: W */
    double friction_power;    /* +0x38 */
    double water;             /* +0x3c: water quantity */
    double oil;               /* +0x40: oil quantity */
    double oil_temp;          /* +0x44 */
    double oil_cooling;       /* +0x48 */
    double oil_pressure;      /* +0x4c */
    double water_temp;        /* +0x50 */
    double water_cooling;     /* +0x54 */
    double fuel_pressure;     /* +0x58 */
    double fuel;              /* +0x60: kg; set by the caller from the setup */
    bool running;             /* +0x78: 1 after init (never cleared by this module) */
    double power_fraction;    /* +0x80: pf, 0..1 (damage, starvation, oil) */
    double failure_time;      /* +0x84: time accumulated since the last failure roll */
    double durability;        /* +0x88: car spec +0x8c */
    int forward_gears;        /* +0x94 */
    double ratios[8];         /* +0x98: default ratios R, N, 1..6 (copied from the spec) */
    double final_drive;       /* +0xb8 */
    double gross_y[ENGINE_TABLE_SAMPLES];    /* +0xcc: (BMEP + FMEP)·V/4π */
    double friction_y[ENGINE_TABLE_SAMPLES]; /* +0x1dc: FMEP·V/4π */
    RTable gross_table, friction_table;      /* views of the arrays above */
} Engine;

/* Plain damage inputs for the housekeeping (the original reads them from the damage record). */
typedef struct EngineDamage {
    double engine;       /* d1: (rec+0xc & 0x3f)/63 */
    double engine2;      /* d2: (rec+0xc >> 8 & 3)/3 */
    double oil_leak;     /* (rec+4 >> 26 & 3)/3 */
    double water_leak;   /* (rec+4 >> 28 & 3)/3 */
    double fuel_leak;    /* (rec+4 >> 30)/3 */
    bool hazard_flag;    /* rec+0xc bit 16: adds a failure hazard scaled by fuel_leak */
    bool out_of_fuel;    /* rec+0xc bit 20: the out-of-fuel event has already been raised */
} EngineDamage;

typedef struct EngineTickIn {
    double dt;              /* s; the original runs once per tick, 1/36 */
    bool player;            /* failure rolls and the sound feed run for the player's engine only */
    double failure_scale;   /* option 0x5f8e88: 0, 0.15, 0.6 or 1.0 */
    EngineDamage damage;
} EngineTickIn;

typedef struct EngineTickOut {
    bool out_of_fuel_event; /* set rec bit 20 and notify the car (vtable +0x14) */
    bool failed;            /* random failure: store new_engine_damage (quantised to /63) */
    double new_engine_damage;
    double sound_load;      /* car+0x45c: 0..1 of 422 kW (player only) */
    double sound_rpm;       /* car+0x454 */
} EngineTickOut;

/* 0x49b430: BMEP cubic through the spec's three points with zero slope at peak torque. */
void engine_bmep_cubic(const EngineSpec *s, double out[4]);
/* 0x49b370: friction MEP (psi) at rpm. */
double engine_fmep(const EngineSpec *s, double rpm);
/* 0x49b750 + 0x49b230: initialise an engine of the given type (0..9) and durability. */
void engine_init(Engine *e, int type, double durability);
/* 0x49b7f0: net crank torque (N·m) at rpm and throttle (0..1); updates rpm/throttle/torques. */
double engine_torque(Engine *e, double rpm, double throttle);
/* 0x4a0460: torque from crank speed ω (rad/s), rpm = ω·9.5493 as the original. */
double engine_torque_omega(Engine *e, double omega, double throttle);
/* 0x49b8e0: per-tick housekeeping. Draws from rng in the original's order. */
void engine_tick(Engine *e, const EngineTickIn *in, PapyRng *rng, EngineTickOut *out);

#endif
