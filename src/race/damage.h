/* race/damage: the damage record and how impacts become damage (out/notes/world.md).
 *
 * The original keeps one 16-byte damage record per car (car +0x43c, also network message 10);
 * the engine housekeeping, the suspension and the wheel collision shapes read it. Layout (bit
 * numbers within little-endian 32-bit words):
 *
 *   w[0] bits 6..11  car index (network; not used by the simulation)
 *   w[1] bits 0..25  13 body-panel levels, 2 bits each (visual), index by hit region (0x558444)
 *        bits 26..27 oil leak level (/3), 28..29 water leak, 30..31 fuel leak
 *   w[2] bits 0..7   flags (FUN_0044f0e0/FUN_0044f100; retirement reasons only)
 *        bits 8..15  per-corner WHEEL level a (2 bits; 3 = wheel off)
 *        bits 16..23 per-corner level read only by the retirement reasons (FUN_0044f200)
 *        bits 24..31 per-corner SUSPENSION level b (2 bits)
 *   w[3] bits 0..5   engine damage d1 (/63); 6..7 reasons only; 8..9 engine damage d2 (/3);
 *        10..15 retirement reason (FUN_0044e9d0); 16 fire hazard (fuel leak burns);
 *        17 "damaged" flag; 18, 19 reason side flags; 20 out of fuel
 *
 * Impacts reach the record through two mappings, both scaled by the damage level option
 * 0x5f8e88 (0, 0.15, 0.6, 1.0; the same float scales engine failures):
 *   damage_corner_impact  FUN_004507e0: tyre (kind 0x11) or rim contacts → wheel/suspension
 *                         levels of one corner, at the moment the impact is recorded;
 *   damage_body_impact    FUN_0044f630: every recorded impact, once per tick → panels, leaks,
 *                         fire, engine damage.
 * A suspension level increase on the player car then bends one part of that corner
 * (damage_suspension_hook, FUN_00450150 → FUN_0049e6c0/e700/e740/e7b0).
 *
 * Random draws use the car's PapyRng in the original's order. All functions are pure apart from
 * the record and the RNG they are given. */
#ifndef GPL_RACE_DAMAGE_H
#define GPL_RACE_DAMAGE_H

#include "race/engine.h"
#include "race/rmath.h"
#include "race/rng.h"

#include <stdbool.h>
#include <stdint.h>

#define DAMAGE_CORNERS 4   /* LF, RF, LR, RR */
#define DAMAGE_REGIONS 10  /* hit regions of the car (BSP 0x5a9f18[type], FUN_0044e850) */
#define DAMAGE_PANELS 13

/* Damage level option 0x5f8e88 (table 0x558490, default 0x55849c = 1.0). */
#define DAMAGE_LEVEL_DEFAULT 1.0

typedef struct DamageRecord {
    uint32_t w[4];
} DamageRecord;

/* ---- record fields ---- */
int damage_wheel_level(const DamageRecord *r, int corner);   /* FUN_0044f140 */
int damage_susp_level(const DamageRecord *r, int corner);    /* FUN_0044f1a0 */
void damage_set_wheel_level(DamageRecord *r, int corner, int level);  /* FUN_0044f160 */
void damage_set_susp_level(DamageRecord *r, int corner, int level);   /* FUN_0044f1c0 */
int damage_panel_level(const DamageRecord *r, int panel);    /* FUN_0044ee70 */
double damage_engine(const DamageRecord *r);                 /* FUN_0044ed30: d1 */
/* FUN_0044ed60: d1 := ftol(d·63) & 0x3f. Returns true for the "engine blown" event
 * (d > 0.99 and d − old > 0.4, FUN_0044fa60). */
bool damage_set_engine(DamageRecord *r, double d);
double damage_fuel_leak(const DamageRecord *r);              /* FUN_0044ef00 */
bool damage_hazard(const DamageRecord *r);                   /* w[3] bit 16 */
bool damage_out_of_fuel(const DamageRecord *r);              /* w[3] bit 20 */
void damage_set_out_of_fuel(DamageRecord *r, bool on);       /* FUN_0044ee00 */

/* The engine housekeeping's view of the record (race/engine.h). */
void damage_engine_inputs(const DamageRecord *r, EngineDamage *out);

/* Hit region → corner part (0x558440, −1 = none) and body panel (0x558444). */
int damage_region_corner(int region);
int damage_region_panel(int region);
/* Fallback region of a point in the car frame (x forward, y left; m), used until the car types'
 * region trees (0x5a9f18, built from the car data) are loaded: ahead of front_x a front corner
 * (0 left, 1 right), behind rear_x a rear corner (2, 3), else the middle (region 4, no corner).
 * TODO(verify): the original regions come from a BSP per car type. */
int damage_region_fallback(RV3 p_car, double front_x, double rear_x);

/* One impact as the collision code records it (FUN_00450550). */
typedef struct DamageImpact {
    double magnitude;   /* the contact's impact value (wheels: |Fy| + 0.25·|Fx|, N) */
    RV3 normal_car;     /* unit contact normal in the car frame (pose +0x54 transposed) */
} DamageImpact;

/* Car data the mappings need. */
typedef struct DamageCar {
    double level;       /* option 0x5f8e88 */
    bool player;        /* the player's car gets an extra suspension roll (FUN_00451540) */
    double durability;  /* car spec +0x8c */
} DamageCar;

/* FUN_004507e0: corner damage from one tyre/rim impact. Returns true when a level increased;
 * *old_* receive the levels before (for damage_suspension_hook). */
bool damage_corner_impact(DamageRecord *r, PapyRng *rng, const DamageCar *car,
                          const DamageImpact *imp, int corner, int *old_wheel, int *old_susp);

typedef struct DamageBodyOut {
    bool changed;           /* any field changed (sets the "damaged" flag) */
    int fire_delay_ticks;   /* > 0: the fuel leak catches fire after this many ticks (car +0x430) */
    bool engine_blown;      /* FUN_0044fa60 event (smoke, retirement) */
} DamageBodyOut;

/* FUN_0044f630: body/engine damage from one impact (the tick's maximum for one shape). `panel`
 * is damage_region_panel() of the hit region, −1 when the region is unknown (the original then
 * gives up entirely for impacts above 250000). tick_rate = 36 in the original (taskGetRate). */
void damage_body_impact(DamageRecord *r, PapyRng *rng, double level, double magnitude, int panel,
                        int tick_rate, DamageBodyOut *out);

/* FUN_00450150's choice of what bends when the suspension level of a corner rises to `level`. */
typedef enum DamageSuspPart {
    DAMAGE_SUSP_TOE,     /* FUN_0049e6c0 (front corners only) */
    DAMAGE_SUSP_CAMBER,  /* FUN_0049e700 */
    DAMAGE_SUSP_DAMPER,  /* FUN_0049e7b0 */
    DAMAGE_SUSP_SPRING   /* FUN_0049e740 with 1.0: the spring breaks */
} DamageSuspPart;

typedef struct DamageSuspHook {
    DamageSuspPart part;
    double amount;       /* damage argument of the hook */
    double toe_rnd;      /* toe only: FUN_0049e6c0's own uniform draw (sign) */
} DamageSuspHook;

void damage_suspension_hook(PapyRng *rng, int corner, int level, DamageSuspHook *out);

#endif
