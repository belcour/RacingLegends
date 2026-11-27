/* race/carspec: per-car-type data of the original (docs/ARCHITECTURE.md "Chassis, suspension,
 * steering, aero").
 *
 * The 1967 cars are seven records of 0x108 bytes at 0x546420 (pointer table PTR_DAT_00546b58,
 * index = car type): 0 brabham, 1 brm, 2 coventry (Cooper), 3 eagle, 4 ferrari, 5 lotus,
 * 6 murasama (Honda). The car files under cars/cars67/ hold no physics data; everything the
 * physics needs per car is here. Lengths are metres (the original wrote most of them as inches
 * / 39.4 and stored floats; the values below are those floats, exactly). Every field is listed
 * with its record offset; fields whose use is not known are kept as raw values.
 *
 * Also here: the gearbox tooth-pair table (0x53a240) and its per-slot index ranges
 * (0x53a138 / 0x53a160) that the garage and the default setup snap ratios to, the car-class
 * front friction table used to scale the brake torque, and the two tyre-record fields the chassis
 * geometry needs (free radius and wheel mass; the tyre module owns the full records). */
#ifndef GPL_RACE_CARSPEC_H
#define GPL_RACE_CARSPEC_H

#define CAR_TYPES 7
#define CARSPEC_TYRE_RECORDS 6  /* 0x5b1dc8: r0–1 front, r2–5 rear */
#define GEAR_PAIRS 90           /* 0x53a240 */
#define SETUP_GEAR_SLOTS 9      /* R, N, 1–6, final drive */
#define CAR_DRIVER_MASS 77.0    /* kg added to the dry mass everywhere (0x489f70, 0x49e990) */

typedef struct CarSpec {
    int index;                  /* +00 car type (same as the table index) */
    int engine;                 /* +04 engine spec index (GP class; other classes use class + 7) */
    double mass;                /* +08 dry mass, kg (the code adds CAR_DRIVER_MASS) */
    double inertia_k[3];        /* +0c..14 inertia factor: I = (mass + 77)·k, roll/pitch/yaw */
    double unsprung_extra[2];   /* +18/1c extra unsprung mass F/R, kg (0 for every 1967 car) */
    double fuel_capacity;       /* +20 kg */
    double fuel_inertia_k;      /* +24 fuel body inertia = fuel kg·k (each axis) */
    double fuel_pos[3];         /* +28..30 fuel position from the sprung CG, m */
    double wheelbase;           /* +34 m */
    double track[2];            /* +38/3c F/R, m */
    double length;              /* +40 overall length, m (car-to-car proximity test 0x447f50) */
    double rear_weight;         /* +44 rear fraction of mass + 77 */
    int tyre[4];                /* +48..54 tyre record per wheel LF RF LR RR (0x54cd08) */
    double cg_height;           /* +58 m (anti-dive / anti-squat geometry only) */
    double ref_height[2];       /* +5c/60 chassis reference height F/R, m */
    double roll_centre[2];      /* +64/68 roll-centre height F/R, m */
    double anti_dive;           /* +6c front */
    double anti_squat;          /* +70 rear */
    double camber_gain[2];      /* +74/78 rad per m of bump, F/R */
    double bump_steer[2];       /* +7c/80 rad per m of bump, F/R (0 for every 1967 car) */
    double steer_camber;        /* +84 camber per rad of steer (fronts; a caster effect) */
    double aero_c;              /* +88 −½·Cd·A, m² */
    double durability;          /* +8c engine durability (failure model) */
    /* +90..fc: 28 floats, not read by the physics. Pattern {1000, 12000, −130, 130} ×2, then
     * {0, 10.9, a0, a1}, {40, 150, a0, a1} ×2, {0, 10.9, a0, a1}, {0, 30, 0, 180}: value range ->
     * needle angle pairs, probably the cockpit instrument calibration (tachometer, pressures,
     * temperatures, fuel). TODO(verify): reader not found. */
    double gauge[28];
    double brake_torque;        /* +100 N·m at full pedal (before the class scaling, see below) */
    double ai_fuel_per_lap;     /* +104 0 in the exe; set at run time to 0.75 × "<car> fuel load
                                 * per lap" from track.ini (0x44a1f0); copied to car+0x2f0 */
} CarSpec;

extern const CarSpec car_specs[CAR_TYPES];

/* Short and display names (0x546178 directory names "lotus", 0x546198 "Lotus", 0x5461b8 setup
 * extension "lo"). */
extern const char *const car_dir_names[CAR_TYPES];
extern const char *const car_display_names[CAR_TYPES];
extern const char *const car_setup_abbrev[CAR_TYPES];

/* Car type for a directory name (case-insensitive), or -1. */
int carspec_find(const char *dir_name);
/* Record for a type, or NULL when out of range. */
const CarSpec *carspec_get(int type);

/* Tyre record fields used by the chassis (0x5b1dc8 + r·0x68: +00 free radius, +0c wheel mass). */
double carspec_tyre_radius(const CarSpec *spec, int wheel);
double carspec_wheel_mass(const CarSpec *spec, int wheel);
/* Unsprung mass per axle (axle 0 front, 1 rear): extra + both wheel masses (0x489f70). */
double carspec_unsprung_mass(const CarSpec *spec, int axle);

/* Front friction μx0 per tyre grip class (0x55d330: 1.16, 1.22, 1.40, 1.52). */
extern const double carspec_class_mu_front[4];
/* Brake torque the car uses (car+0x2ec, FUN_004a1740): spec +0x100, scaled by
 * μx0[class]/μx0[3] for classes 1–3; class 0 (and others) keep the spec value. */
double carspec_brake_torque(const CarSpec *spec, int grip_class);

/* Gearbox tooth pairs (0x53a240): ratio = driven/driving teeth. */
typedef struct GearPair { int driving, driven; } GearPair;
extern const GearPair gear_pairs[GEAR_PAIRS];
/* Index range per setup slot (R, N, 1st .. 6th, final drive): 0x53a138 low, 0x53a160 high. */
extern const int gear_slot_lo[SETUP_GEAR_SLOTS], gear_slot_hi[SETUP_GEAR_SLOTS];
/* Ratio of a pair (positive), 0 for an index out of range. Computed in float as the original. */
double gear_pair_ratio(int index);

#endif
