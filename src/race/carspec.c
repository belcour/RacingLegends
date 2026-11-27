#include "race/carspec.h"

#include <ctype.h>
#include <stddef.h>

/* 0x546420: the seven 1967 car records (floats of the exe, printed exactly). */
const CarSpec car_specs[CAR_TYPES] = {
    { /* 0 brabham */
        .index = 0, .engine = 0, .mass = 500,
        .inertia_k = {0.0700000003, 0.560000002, 0.560000002}, .unsprung_extra = {0, 0},
        .fuel_capacity = 121, .fuel_inertia_k = 0.100000001,
        .fuel_pos = {0.300000012, 0, 0.0500000007},
        .wheelbase = 2.37299991, .track = {1.34500003, 1.40900004}, .length = 3.95000005,
        .rear_weight = 0.600000024,
        .tyre = {0, 0, 2, 2},
        .cg_height = 0.310913682, .ref_height = {0.222081214, 0.222081214},
        .roll_centre = {0.0507614203, 0.0634517744},
        .anti_dive = 0, .anti_squat = 0.100000001, .camber_gain = {-0.524020016, -0.524020016},
        .bump_steer = {0, 0},
        .steer_camber = 0, .aero_c = -0.219999999, .durability = 1.5,
       
        .gauge = {1000, 12000, -130, 130, 1000, 12000, -130, 130, 0, 10.8999996, 0, 180,
                  40, 150, 0, -180, 40, 150, 0, -180, 0, 10.8999996, 0, 180, 0, 30, 0, 180},
        .brake_torque = 1320, .ai_fuel_per_lap = 0,
    },
    { /* 1 brm */
        .index = 1, .engine = 1, .mass = 625,
        .inertia_k = {0.0700000003, 0.560000002, 0.560000002}, .unsprung_extra = {0, 0},
        .fuel_capacity = 142, .fuel_inertia_k = 0.100000001,
        .fuel_pos = {0.300000012, 0, 0.0500000007},
        .wheelbase = 2.38599992, .track = {1.49100006, 1.523}, .length = 3.8499999,
        .rear_weight = 0.639999986,
        .tyre = {1, 1, 4, 4},
        .cg_height = 0.32994923, .ref_height = {0.228426382, 0.228426382},
        .roll_centre = {0.0380710661, 0.0456852764},
        .anti_dive = 0.150000006, .anti_squat = 0.200000003,
        .camber_gain = {-0.449160039, -0.449160039}, .bump_steer = {0, 0},
        .steer_camber = -0.0299999993, .aero_c = -0.254999995, .durability = 1,
       
        .gauge = {1000, 12000, -130, 130, 1000, 12000, -130, 130, 0, 10.8999996, 0, 180,
                  40, 150, 0, -180, 40, 150, -150, 150, 0, 10.8999996, 0, -180, 0, 30, 0, 180},
        .brake_torque = 1450, .ai_fuel_per_lap = 0,
    },
    { /* 2 coventry */
        .index = 2, .engine = 2, .mass = 557,
        .inertia_k = {0.0700000003, 0.560000002, 0.560000002}, .unsprung_extra = {0, 0},
        .fuel_capacity = 130, .fuel_inertia_k = 0.100000001,
        .fuel_pos = {0.300000012, 0, 0.0500000007},
        .wheelbase = 2.49399996, .track = {1.523, 1.523}, .length = 3.95000005,
        .rear_weight = 0.600000024,
        .tyre = {1, 1, 4, 4},
        .cg_height = 0.32994923, .ref_height = {0.228426382, 0.228426382},
        .roll_centre = {0.0609137043, 0.0609137043},
        .anti_dive = 0.100000001, .anti_squat = 0.200000003,
        .camber_gain = {-0.393999994, -0.393999994}, .bump_steer = {0, 0},
        .steer_camber = -0.0199999996, .aero_c = -0.25999999, .durability = 0.899999976,
       
        .gauge = {1000, 12000, -130, 130, 1000, 12000, -130, 130, 0, 10.8999996, -140, 140,
                  40, 150, -140, 140, 40, 150, -140, 140, 0, 10.8999996, -140, 140, 0, 30, 0, 180},
        .brake_torque = 1370, .ai_fuel_per_lap = 0,
    },
    { /* 3 eagle */
        .index = 3, .engine = 3, .mass = 527,
        .inertia_k = {0.0700000003, 0.560000002, 0.560000002}, .unsprung_extra = {0, 0},
        .fuel_capacity = 130, .fuel_inertia_k = 0.100000001,
        .fuel_pos = {0.300000012, 0, 0.0500000007},
        .wheelbase = 2.44899988, .track = {1.523, 1.523}, .length = 4.30000019,
        .rear_weight = 0.610000014,
        .tyre = {1, 1, 4, 4},
        .cg_height = 0.32994923, .ref_height = {0.228426382, 0.228426382},
        .roll_centre = {0.0380710661, 0.0444162413},
        .anti_dive = 0.100000001, .anti_squat = 0.200000003,
        .camber_gain = {-0.547659993, -0.547659993}, .bump_steer = {0, 0},
        .steer_camber = -0.0250000004, .aero_c = -0.234999999, .durability = 0.600000024,
       
        .gauge = {1000, 12000, -130, 130, 1000, 12000, -130, 130, 0, 10.8999996, -150, 150,
                  40, 150, 0, 180, 40, 150, -140, 140, 0, 10.8999996, -140, 140, 0, 30, 0, 180},
        .brake_torque = 1330, .ai_fuel_per_lap = 0,
    },
    { /* 4 ferrari */
        .index = 4, .engine = 4, .mass = 511,
        .inertia_k = {0.0700000003, 0.560000002, 0.560000002}, .unsprung_extra = {0, 0},
        .fuel_capacity = 130, .fuel_inertia_k = 0.100000001,
        .fuel_pos = {0.300000012, 0, 0.0500000007},
        .wheelbase = 2.398, .track = {1.50999999, 1.51600003}, .length = 4.1500001,
        .rear_weight = 0.610000014,
        .tyre = {0, 0, 3, 3},
        .cg_height = 0.32994923, .ref_height = {0.228426382, 0.228426382},
        .roll_centre = {0.0253807101, 0.0507614203},
        .anti_dive = 0.0500000007, .anti_squat = 0.150000006,
        .camber_gain = {-0.598880053, -0.598880053}, .bump_steer = {0, 0},
        .steer_camber = 0.00999999978, .aero_c = -0.25, .durability = 1,
       
        .gauge = {1000, 12000, -130, 130, 1000, 12000, -130, 130, 0, 10.8999996, -150, 150,
                  40, 150, -150, 150, 40, 150, 0, 180, 0, 10.8999996, 0, -180, 0, 30, 0, 180},
        .brake_torque = 1320, .ai_fuel_per_lap = 0,
    },
    { /* 5 lotus */
        .index = 5, .engine = 6, .mass = 500,
        .inertia_k = {0.0700000003, 0.560000002, 0.560000002}, .unsprung_extra = {0, 0},
        .fuel_capacity = 130, .fuel_inertia_k = 0.100000001,
        .fuel_pos = {0.300000012, 0, 0.0500000007},
        .wheelbase = 2.41100001, .track = {1.523, 1.523}, .length = 4.26499987,
        .rear_weight = 0.620000005,
        .tyre = {1, 1, 5, 5},
        .cg_height = 0.32994923, .ref_height = {0.228426382, 0.228426382},
        .roll_centre = {0.0888324827, 0.0888324827},
        .anti_dive = 0.100000001, .anti_squat = 0.200000003,
        .camber_gain = {-0.327020019, -0.327020019}, .bump_steer = {0, 0},
        .steer_camber = -0.0199999996, .aero_c = -0.25, .durability = 0.699999988,
       
        .gauge = {1000, 12000, -130, 130, 1000, 12000, -130, 130, 0, 10.8999996, -45, 225,
                  40, 150, -150, 150, 40, 150, 0, -180, 0, 10.8999996, 0, 180, 0, 30, 0, 180},
        .brake_torque = 1320, .ai_fuel_per_lap = 0,
    },
    { /* 6 murasama */
        .index = 6, .engine = 5, .mass = 594,
        .inertia_k = {0.0700000003, 0.560000002, 0.560000002}, .unsprung_extra = {0, 0},
        .fuel_capacity = 142, .fuel_inertia_k = 0.100000001,
        .fuel_pos = {0.300000012, 0, 0.0500000007},
        .wheelbase = 2.398, .track = {1.45899999, 1.44000006}, .length = 4.30000019,
        .rear_weight = 0.639999986,
        .tyre = {1, 1, 4, 4},
        .cg_height = 0.34517765, .ref_height = {0.243654817, 0.243654817},
        .roll_centre = {0.0507614203, 0.0761421323},
        .anti_dive = 0.200000003, .anti_squat = 0.25, .camber_gain = {-0.393999994, -0.393999994},
        .bump_steer = {0, 0},
        .steer_camber = -0.0350000001, .aero_c = -0.25, .durability = 1,
       
        .gauge = {1000, 12000, -130, 130, 1000, 12000, -130, 130, 0, 10.8999996, -140, 140,
                  40, 150, -140, 140, 40, 150, -140, 140, 0, 10.8999996, -140, 140, 0, 30, 0, 180},
        .brake_torque = 1400, .ai_fuel_per_lap = 0,
    },
};

const char *const car_dir_names[CAR_TYPES] = {"brabham", "brm",     "coventry", "eagle",
                                              "ferrari", "lotus",   "murasama"};
const char *const car_display_names[CAR_TYPES] = {"Brabham", "BRM",   "Coventry", "Eagle",
                                                  "Ferrari", "Lotus", "Murasama"};
const char *const car_setup_abbrev[CAR_TYPES] = {"bb", "br", "co", "ea", "fe", "lo", "mu"};

/* Tyre records 0x5b1dc8 + r·0x68 (static constructors 0x410d70..0x4118a0): +00 free radius
 * (0x5b1da0.. = 0.31725 front, 0.34263 rear), +0c wheel mass. */
static const double tyre_radius[CARSPEC_TYRE_RECORDS] = {
    0.317250013, 0.317250013, 0.342629999, 0.342629999, 0.342629999, 0.342629999};
static const double tyre_wheel_mass[CARSPEC_TYRE_RECORDS] = {17.5, 18, 29, 29.7000008,
                                                             30.5, 31.6000004};

const double carspec_class_mu_front[4] = {1.15999997, 1.22000003, 1.39999998, 1.51999998};

const GearPair gear_pairs[GEAR_PAIRS] = {
    {13, 46}, {14, 46}, {14, 45}, {12, 35}, {13, 35}, {16, 42}, {15, 38}, {14, 34},
    {14, 33}, {14, 32},
    {16, 42}, {15, 38}, {14, 34}, {17, 41}, {14, 33}, {14, 32}, {15, 33}, {16, 31},
    {15, 32}, {15, 31},
    {16, 32}, {16, 30}, {17, 31}, {17, 30}, {17, 29}, {14, 34}, {17, 41}, {14, 33},
    {14, 32}, {15, 33},
    {15, 32}, {15, 31}, {16, 32}, {16, 31}, {20, 38}, {16, 30}, {17, 31}, {17, 30},
    {17, 29}, {20, 34},
    {18, 30}, {18, 29}, {18, 28}, {19, 29}, {21, 32}, {19, 28}, {18, 26}, {19, 27},
    {24, 34}, {20, 28},
    {21, 29}, {24, 33}, {25, 34}, {20, 27}, {24, 32}, {25, 33}, {19, 25}, {23, 30},
    {21, 27}, {25, 32},
    {26, 33}, {19, 24}, {23, 29}, {25, 31}, {21, 26}, {26, 32}, {19, 23}, {24, 29},
    {27, 32}, {22, 26},
    {25, 29}, {19, 22}, {27, 31}, {28, 32}, {22, 25}, {25, 28}, {27, 30}, {28, 31},
    {29, 32}, {22, 24},
    {24, 26}, {25, 27}, {23, 24}, {24, 24}, {25, 24}, {26, 24}, {7, 31}, {8, 31}, {9, 31}, {10, 31},
};

const int gear_slot_lo[SETUP_GEAR_SLOTS] = {0, 0, 0, 10, 25, 25, 25, 25, 86};
const int gear_slot_hi[SETUP_GEAR_SLOTS] = {9, 0, 9, 24, 85, 85, 85, 85, 89};

int carspec_find(const char *dir_name)
{
    for (int t = 0; t < CAR_TYPES; t++) {
        const char *a = car_dir_names[t], *b = dir_name;
        while (*a && tolower((unsigned char)*b) == *a) {
            a++;
            b++;
        }
        if (!*a && !*b)
            return t;
    }
    return -1;
}

const CarSpec *carspec_get(int type)
{
    return type >= 0 && type < CAR_TYPES ? &car_specs[type] : NULL;
}

static int tyre_index(const CarSpec *spec, int wheel)
{
    int r = spec->tyre[wheel & 3];
    return r >= 0 && r < CARSPEC_TYRE_RECORDS ? r : 0;
}

double carspec_tyre_radius(const CarSpec *spec, int wheel)
{
    return tyre_radius[tyre_index(spec, wheel)];
}

double carspec_wheel_mass(const CarSpec *spec, int wheel)
{
    return tyre_wheel_mass[tyre_index(spec, wheel)];
}

double carspec_unsprung_mass(const CarSpec *spec, int axle)
{
    int w = axle ? 2 : 0;
    /* 0x489f70 adds them in this order: extra + right + left */
    return spec->unsprung_extra[axle ? 1 : 0] + carspec_wheel_mass(spec, w + 1) +
           carspec_wheel_mass(spec, w);
}

/* 0x4a1740 (end): classes 1–3 scale by μx0[class]/μx0[3] (0x55d330, 0x55d33c). */
double carspec_brake_torque(const CarSpec *spec, int grip_class)
{
    if (grip_class >= 1 && grip_class <= 3)
        return carspec_class_mu_front[grip_class] / carspec_class_mu_front[3] * spec->brake_torque;
    return spec->brake_torque;
}

/* 0x4887a0 / 0x4889c0: (float)driven / (float)driving. */
double gear_pair_ratio(int index)
{
    if (index < 0 || index >= GEAR_PAIRS)
        return 0.0;
    return (float)gear_pairs[index].driven / (float)gear_pairs[index].driving;
}
