/* race/setup: car setups, the values derived from them, the per-car chassis geometry and the
 * suspension tables (docs/ARCHITECTURE.md "Setup (STGP)" and "Chassis, suspension, steering,
 * aero").
 *
 * The original keeps setups in objects of class 0x5376c8 (ctor 0x4887a0; 0x775408 is the live
 * one the physics reads). A Setup here holds the garage values in garage units (inches, lb/in,
 * psi, degrees, US gallons, clicks), as in the file. From it and the car record (carspec.h):
 *
 *   setup_derive()    FUN_00489f70, at placement: corner masses, static deflections, tyre
 *                     deflection, slider rest offsets, camber cells, brake bias, LSD factors;
 *   car_geometry()    the per-car part of FUN_0049e990: chassis mass/inertia, hub and rear wheel
 *                     mounts, sliding-pillar tilts, rear toe, wheel masses, brake torque split;
 *   susp_*()          spring + bump rubber and damper tables (FUN_0049e590 / FUN_0049e5f0), with
 *                     the damage rebuilds (FUN_0049e740 / FUN_0049e7b0), head tables, damage to
 *                     toe and camber (FUN_0049e6c0 / FUN_0049e700).
 *
 * STGP file (PIFF chunk, little-endian): u32 tag 'STGP' (bytes "PGTS"), u32 version, u32 length,
 * payload, padded with spaces to a multiple of 4. Payload order (v2 248 bytes, v3 249):
 *   ratio[9]f, index[9]i, diff_ramp[2]f, pressure[4]f, wheel_rate[4]f, bump[4]i, rebound[4]i,
 *   camber[4]f, bump_rubber_force[4]f, travel[4]f, bump_rubber_len[4]f, toe[2]f, arb[2]f,
 *   ride[2]f, plates i, fuel f, steer_ratio f, brake_bias i, (v3) flag u8.
 * GEM+ writes v4 (257 bytes: v3 + two floats, −1 −1 in every file seen); the original rejects
 * those, setup_read_stgp() can accept them and ignores the extra floats.
 *
 * Wheel index: 0 LF, 1 RF, 2 LR, 3 RR; axle 0 front, 1 rear. Everything is double; the original
 * stores floats. Nothing here allocates; tables live in caller-owned structs. */
#ifndef GPL_RACE_SETUP_H
#define GPL_RACE_SETUP_H

#include "race/carspec.h"
#include "race/rtable.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SETUP_GRAVITY 9.807839    /* 0x775400: g of the static loads (the dynamics use 9.80665) */
#define SETUP_GAL_PER_KG 0.3524   /* fuel: US gallons per kg (0x4889c0, 0x488d00) */
#define SETUP_DEG 0.0174533       /* the original's degrees -> rad in 0x489f70 */
#define SETUP_TOE_RAD 0.04        /* rad per inch of toe (0x488cc0) */
#define SETUP_TYRE_K 140000.0     /* 0x55b5a4: −K of tyre on asphalt (kind 1), N/m */
#define SETUP_STGP_TAG 0x53544750u

/* Setup object (garage units). Original offsets in comments. */
typedef struct Setup {
    int car_type;               /* +4d */
    int level;                  /* +49 driver level (1 = … 4; 0x4889c0 picks the rear ARB) */
    int forward_gears;          /* +45 from the engine */
    double fuel_capacity;       /* +3d gal (ctor 1.0; default setup: tank capacity) */
    /* file fields */
    double ratio[SETUP_GEAR_SLOTS];     /* +1d3 R (negative), N (0), 1st..6th, final drive */
    int ratio_index[SETUP_GEAR_SLOTS];  /* +1f7 into gear_pairs */
    double diff_ramp[2];        /* +21b deg; [0] used for negative input torque, [1] positive */
    int diff_plates;            /* +223 */
    double fuel;                /* +227 US gal */
    double steer_ratio;         /* +22b :1 */
    double pressure[4];         /* +22f cold, psi */
    double wheel_rate[4];       /* +23f lb/in */
    int bump[4];                /* +24f clicks */
    int rebound[4];             /* +25f clicks */
    double camber[4];           /* +26f static camber, deg */
    double bump_rubber_force[4];/* +27f N (800, not editable) */
    double travel[4];           /* +28f in (7, not editable) */
    double bump_rubber_len[4];  /* +29f in */
    double toe[2];              /* +2af in, F/R */
    double arb[2];              /* +2b7 lb/in, F/R */
    double ride[2];             /* +2bf static ride height, in, F/R */
    int brake_bias;             /* +2cb % front */
    uint8_t flag;               /* +1d2 v3 byte (ctor 1; v2 files set 1). TODO(verify): meaning */
    /* not in the file, always 0 in the original (no writer found) */
    double ride_offset_right;   /* +2c7 in, added to the right wheels' ride height */
    double jack[2];             /* +2cf, +2d3 lb: lateral/longitudinal weight-jacking terms */
    double cross_weight;        /* +2d7 lb: diagonal weight shift */
} Setup;

/* Engine data the default setup needs (engine object +0x94 gears, +0x98..+0xb8 ratios R, N,
 * 1–6 and final drive, copied from the engine spec). */
typedef struct SetupGearDefaults {
    int forward_gears;
    double ratio[8];            /* R (negative), N, 1st..6th */
    double final_drive;
} SetupGearDefaults;

/* Constructor defaults (0x4887a0): Lotus-like values, ratios from the ctor's tooth indices. */
void setup_init(Setup *s);
/* Default setup for a car (0x4889c0), applied in place like the original applies it to its
 * existing object (start from setup_init() for the game's behaviour): car type, level, a full
 * tank, the engine's default ratios snapped to the nearest tooth pair of each slot (neutral
 * keeps its index), and the rear ARB by level (1 → 0, 2 → 40, 3 → 60, otherwise unchanged).
 * Every other field is left as it was. */
void setup_default(Setup *s, int car_type, int level, const SetupGearDefaults *gears);

/* Decode a STGP payload of `version` into s (0x4892c0, read direction), in place as the
 * original: returns the bytes consumed (248 v2, 249 v3), or 0 (s untouched) for another version
 * or a short payload. Ride heights are clamped to 2.5–5 in; nothing else is checked. A v2
 * payload sets flag = 1. */
size_t setup_decode(Setup *s, const uint8_t *payload, size_t len, int version);
/* Encode the v3 payload (0x4892c0, write direction). out must hold 249 bytes; returns 249. */
size_t setup_encode(const Setup *s, uint8_t *out);

enum { SETUP_READ_ACCEPT_V4 = 1 };
/* Read a whole STGP file from memory (0x4895e0): header check, version 2–3 (and 4 with
 * SETUP_READ_ACCEPT_V4), payload length must equal what the version consumes (v4: 257).
 * On failure s is left unchanged and false is returned with a message on stderr. */
bool setup_read_stgp(Setup *s, const uint8_t *data, size_t size, unsigned flags);
/* Write a v3 STGP file (0x489510) into out (cap ≥ 264): returns the file size or 0. */
size_t setup_write_stgp(const Setup *s, uint8_t *out, size_t cap);

/* Garage readouts. Hot pressure (0x488dd0): cold · mean(carcass temperatures, K) / 295.
 * Start-line weight in lb (0x488d70 with 0x489180): (fuel kg + mass + 77)·2.205. */
double setup_hot_pressure(const Setup *s, int wheel, const double carcass_k[3]);
double setup_start_weight_lb(const Setup *s);
/* Setup values in SI as the original's accessors return them. */
double setup_fuel_kg(const Setup *s);                       /* 0x488d00 */
double setup_spring_k(const Setup *s, int wheel);           /* 0x488c30: −175·rate, N/m */
double setup_arb_k(const Setup *s, int axle);               /* 0x488ce0: −175·arb, N/m */
double setup_toe_rad(const Setup *s, int axle);             /* 0x488cc0 */

/* Values derived at placement (FUN_00489f70; setup object offsets in comments). */
typedef struct CarDerived {
    double jack_mass[4];        /* +1a2 kg, from jack[] (0 in practice) */
    double sprung_mass[4];      /* +1b2 kg per corner, fuel included */
    double corner_mass[4];      /* +1c2 kg: sprung + half the axle's unsprung mass */
    double static_defl[4];      /* local: static slider deflection, m; negative = compressed */
    double tyre_defl[4];        /* local: static tyre deflection, m (positive) */
    double rest_offset[4];      /* +156 slider origin below the chassis origin, m */
    double camber_cell[4];      /* +166 rad: camber + gain·static_defl */
    double travel[4];           /* +176 m */
    double brake_bias;          /* +186 front fraction */
    double lsd_k[2];            /* +18a/18e: locking factor for negative / positive torque */
    double lsd_cos[2];          /* +192 cos(ramp) */
    double lsd_plates;          /* +19a (plates + 1)·0.05 (both cells) */
} CarDerived;

/* FUN_00489f70 for setup s on its car type. */
void setup_derive(const Setup *s, CarDerived *d);

/* Per-car chassis geometry for the multibody (the per-car part of FUN_0049e990). Positions
 * and Euler angles are the body-template fields the original overwrites (record 0x547b68:
 * +0x44 origin in the parent, +0x50 joint-frame Euler angles in degrees, +0x5c mass,
 * +0x60 inertia). wheel[] = the slider bodies: lf/rf hub, lr/rr wheel. */
typedef struct CarWheelMount {
    double origin[3];           /* (a or −b, ±track/2, −rest_offset) */
    double euler_deg[3];        /* record order +0x50/54/58 = rotations about z, y, x:
                                 * [0] rear toe mount (yaw), [1] side-view tilt (anti-dive /
                                 * anti-squat), [2] front-view tilt (roll centre) */
    double mass;                /* tyre-record wheel mass (front: on the hub) */
} CarWheelMount;

typedef struct CarGeometry {
    double chassis_mass;        /* (m + 77) − 4 wheel masses − extra unsprung */
    double chassis_inertia[3];  /* (m + 77)·k (total mass, not sprung) */
    double a, b;                /* front / rear axle distance from the sprung CG, m */
    CarWheelMount wheel[4];
    double front_wheel_roll_deg[2]; /* lf/rf wheel body +0x58 (about x): counter-rotation */
    double fuel_pos[3];         /* fuel body origin */
    double fuel_inertia_k;      /* fuel body inertia = fuel kg · k; mass = fuel kg (variable) */
    double camber_cell[4];      /* rad, rears include −atan(rc/(track/2)) (0x78a9b0 cells) */
    double toe_half[4];         /* rad: setup toe/2 per axle (0x78ab78; fronts steer, rears mount) */
    double brake_torque[4];     /* N·m at full pedal: T·bias F, T·(1 − bias) R (0x78aa08..) */
    double camber_gain[4];      /* rad/m (0x78a7d8..) */
    double bump_steer[4];       /* rad/m (0x78aa18..) */
    double steer_camber;        /* 0x78a874 */
    double aero_c;              /* 0x55c968 */
    double air_density;         /* 0x78a9a8 = 1.29 */
    double cold_pressure[4];    /* tyre state +0x00 */
    double spring_k[4];         /* 0x55c988 N/m (negative) */
    double arb_k[2];            /* 0x55d110/114 N/m (negative) */
} CarGeometry;

/* brake_torque_total = car brake torque (carspec_brake_torque()). */
void car_geometry(const Setup *s, const CarDerived *d, double brake_torque_total,
                  CarGeometry *g);

/* ---- suspension tables --------------------------------------------------------------------- *
 * Slider coordinate q: hub displacement along the slider's +z from its origin, i.e. compression
 * (q = 0 at the spring's free length). Table values are the force on the hub along +z; the
 * chassis gets the opposite (FUN_004a0150), so compression gives a negative value. */

#define SUSP_SPRING_POINTS 20   /* x0 0, dx 0.01 m (0x55c9e8 + i·0x60) */
#define SUSP_DAMPER_POINTS 70   /* x0 −0.35 m/s, dx 0.01 (0x55cbe8 + i·0x128) */

/* Inputs of one wheel's spring table (0x49e990 → 0x55c988.. cells). */
typedef struct SuspSpringParams {
    double k;                   /* −175·rate */
    double contact;             /* rest offset + 0.54·travel (m); bump rubber at q > contact − len */
    double len;                 /* bump rubber length, m */
    double kbr;                 /* −bump rubber force (−800 N) */
} SuspSpringParams;

typedef struct SuspDamperParams {
    double bump;                /* (20·clicks + 37.5)·0.004 = 0.15 + 0.08·clicks */
    double rebound;
} SuspDamperParams;

typedef struct SuspSpringTable { double y[SUSP_SPRING_POINTS]; } SuspSpringTable;
typedef struct SuspDamperTable { double y[SUSP_DAMPER_POINTS]; } SuspDamperTable;

void susp_spring_params(const Setup *s, const CarDerived *d, int wheel, SuspSpringParams *p);
void susp_damper_params(const Setup *s, int wheel, SuspDamperParams *p);
/* FUN_0049e590: F(q) = k·q + (q > qc ? kbr·((q − qc)/len)³ : 0), qc = contact − len. */
void susp_spring_build(SuspSpringTable *t, const SuspSpringParams *p);
/* FUN_0049e5f0 with base curve 0x55cb78: rebound (v < 0) +0.7·rebound·base(0.7|v|), bump
 * −0.35·bump·base(0.7v). */
void susp_damper_build(SuspDamperTable *t, const SuspDamperParams *p);
/* Damage rebuilds: spring × clamp(1 − d, 0, 1) (FUN_0049e740), damper × clamp(1 − d, 0.05, 1)
 * (FUN_0049e7b0). */
void susp_spring_damage(SuspSpringTable *t, const SuspSpringParams *p, double damage);
void susp_damper_damage(SuspDamperTable *t, const SuspDamperParams *p, double damage);
/* RTable views (valid while the table lives). */
RTable susp_spring_rtable(const SuspSpringTable *t);
RTable susp_damper_rtable(const SuspDamperTable *t);
/* Damper base curve (0x55cb78) and driver-head spring/damper per axis (0x55d128, 0x55d160:
 * x0 −0.2 m, dx 0.04). */
extern const RTable susp_damper_base, susp_head_spring, susp_head_damper;

/* Damage to the wheel alignment. FUN_0049e6c0: toe_half += ±0.16·d, sign negative when the
 * caller's uniform draw (papy RNG) is > 0.5. FUN_0049e700: |camber cell| grows by d·15°. */
double susp_toe_damage(double toe_half, double damage, double rnd_uniform);
double susp_camber_damage(double camber_cell, double damage);

#endif
