/* race/tyre: tyres, surface materials and the wheel/road contact (docs/ARCHITECTURE.md "Tyres and
 * road contact", docs/SIM_DESIGN.md §4–5).
 *
 * The original evaluates each wheel/surface contact in a recorded equation block (FUN_0049da40,
 * run by FUN_0049e300 for every contact the collision system finds): it builds the contact frame
 * from the wheel axle and the surface plane, measures tyre and rim penetration, the contact-point
 * velocity and the stiction-anchor displacement, calls the native tyre force law (FUN_004ab2e0),
 * and applies the resulting wrench to the wheel body. Once per 36 Hz tick the thermal model
 * (FUN_004abbf0) updates temperatures, pressure, vertical stiffness, rolling resistance and grip.
 *
 * This module reproduces all of that in double precision:
 *   - data: tyre records, car-class friction tables, 18 surface materials, the slip curves
 *     T_F / T_T / T_G and the camber grip tables (tyre_data.c);
 *   - TyreState: one tyre's state (the original's 0x111-byte block at 0x79b8d0 + i·0x111);
 *   - the "gpl" tyre model (force law + thermal model) behind a small vtable (TyreModel), so other
 *     tyre models can be plugged in beside it (SIM_DESIGN §5);
 *   - tyre_contact(): the wheel contact geometry of FUN_0049da40 + FUN_0049e300.
 * Every rate is a parameter (dt); nothing assumes 288 Hz steps or 36 Hz ticks.
 *
 * Wheel indices: 0 LF, 1 RF, 2 LR, 3 RR. Frames: x forward, y left, z up. Units SI. */
#ifndef GPL_RACE_TYRE_H
#define GPL_RACE_TYRE_H

#include "race/rmath.h"
#include "race/rtable.h"
#include "race/surface.h"

#include <stdbool.h>

#define TYRE_RECORDS 6       /* 0x5b1dc8: r0–1 front, r2–5 rear */
#define TYRE_CLASSES 4       /* car classes of the friction tables 0x55d330.. */
#define TYRE_SURFACES 18     /* surface kinds 0..17 */
#define TYRE_AMBIENT_K 295.0 /* 0x56c370: ambient / start temperature, K */

/* ---- data ------------------------------------------------------------------------------------ */

/* Tyre record (0x5b1dc8 + r·0x68, filled by the static constructors 0x410ca0..0x4118f0). The part
 * from cold_pressure on (+0x20..+0x60) is copied into the tyre state. */
typedef struct TyreRecord {
    double radius;          /* +00 free radius, m; also the rolling-resistance lever */
    double rim_radius;      /* +04 Rr, m */
    double tread_width;     /* +08 m (skid-mark width + 0.01) */
    double wheel_mass;      /* +0c kg (wheel bodies) */
    double tread_area;      /* +10 m², tread cooling */
    double side_area;       /* +14 m², carcass cooling */
    double sidewall;        /* +18 H, sidewall height, m */
    double camber_ratio;    /* +1c camber thrust stiffness / Cα */
    double cold_pressure;   /* +20 psi (default; the setup overrides it) */
    double opt_pressure;    /* +24 optimum hot pressure, psi */
    double tread_cap;       /* +28 tread heat capacity, J/K */
    double carcass_cap;     /* +2c carcass heat capacity, J/K */
    double mu_x0, mu_y0;    /* +30, +34 friction at zero load (the car class overrides them) */
    double load_sens;       /* +38 k, friction load sensitivity, 1/N */
    double load_cap;        /* +3c friction load cap −μx0/(2k), N */
    double ca_a, ca_b;      /* +40, +44 Cα = a·F + b·F², per rad */
    double stiff_cap;       /* +48 stiffness load cap −a/(2b), N */
    double ck_ratio;        /* +4c Cκ / Cα */
    double wear_a, wear_b;  /* +50, +54 not used by the tyre functions (TODO(verify): wear?) */
    double conductance;     /* +58 tread <-> carcass, W/K */
    double opt_temp;        /* +5c optimum tread temperature, K */
    double max_temp;        /* +60 temperature clamp, K */
} TyreRecord;

extern const TyreRecord tyre_records[TYRE_RECORDS];

/* Car-class friction (0x55d330 front μx0, 0x55d340 front μy0, 0x55d350 rear μx0,
 * 0x55d360 rear μy0), indexed [front=0/rear=1][x=0/y=1][class]. */
extern const double tyre_class_mu[2][2][TYRE_CLASSES];

/* One surface material. The pair tables have a row for the rim/car metal (kind 0x10) and one for
 * the tyre (kind 0x11) against every surface kind; index [0] = rim, [1] = tyre. Signs as in the
 * original: K, D and V are negative (they multiply negative penetrations / velocities). */
typedef struct TyreSurface {
    double grip;         /* 0x558e40 grip factor */
    double heat;         /* 0x558e88 tyre heating factor */
    double hardness;     /* 0x55b8b8 impact multiplier (FUN_004708e0) */
    double k[2];         /* 0x55b558 contact stiffness, N/m (tyre row: Kz = K·pf) */
    double v[2];         /* 0x55b5e8 viscous friction, N·s/m */
    double d[2];         /* 0x55b678 contact damping, N·s/m */
    double mu[2];        /* 0x55b708 friction limit */
    double rr0, rr2;     /* 0x55b828, 0x55b870: c_rr = rr0 + rr2·(ωR)² */
    double dust_weight;  /* 0x56c378: weight of rolling power in the dust test */
    int sound_group;     /* 0x559208: tyre-noise group (FUN_004a2420; 9 = none) */
    bool marks;          /* 0x56c3c0: leaves skid marks */
} TyreSurface;

extern const TyreSurface tyre_surfaces[TYRE_SURFACES];

/* Surface material for a kind. Kinds outside 0..17 get grip 1 and heat 0 as in FUN_00460d60 /
 * FUN_00460d80; their other values are those of kind 0 (TODO(verify): the original reads past
 * its tables there). */
const TyreSurface *tyre_surface(int kind);

/* Slip curves (x0 −31.4, dx 0.2, 315 samples): T_F force vs normalized slip (0x55bf78), T_T
 * pneumatic-trail factor (0x55ba80), T_G adhesion/sliding blend cos²(πs/12.4) (0x55c470, built by
 * FUN_0049e530). Camber grip 0.8 + 0.2·2^(−(sγ/γ0)²), γ0 = 3° front (0x55b910), 4° rear (0x55b9c0)
 * (FUN_0049e960 → FUN_0049e8c0). Call tyre_tables_init() once before using them (idempotent). */
extern RTable tyre_curve_force, tyre_curve_trail, tyre_curve_blend;
extern RTable tyre_camber_grip[2];  /* [0] front, [1] rear */
void tyre_tables_init(void);

/* Per-wheel sign tables of the geometry (0x55d098 toe, 0x55d0a8 camber). */
extern const double tyre_side_toe[4], tyre_side_camber[4];

/* ---- state ----------------------------------------------------------------------------------- */

/* One tyre (the original's block at 0x79b8d0 + i·0x111; offsets cited). Owned by the car. */
typedef struct TyreState {
    int wheel;                      /* +44 */
    const TyreRecord *rec;          /* +48 */
    /* +00..+40, copied from the record (+20..+60); mu_x0/mu_y0 from the car class */
    double cold_pressure, opt_pressure, tread_cap, carcass_cap, mu_x0, mu_y0, load_sens, load_cap;
    double ca_a, ca_b, stiff_cap, ck_ratio, wear_a, wear_b, conductance, opt_temp, max_temp;
    double grip_scale;              /* +50 (1; wear/damage hook) */
    double grip;                    /* +54 grip factor from surface, pressure and temperature */
    double mu_x, mu_y;              /* +58, +5c friction of the last force evaluation */
    double t_tread[3];              /* +60 inner/middle/outer zones, K (zone 0 = −y side ±camber) */
    double t_carcass[3];            /* +6c */
    double pf;                      /* +78 pressure factor 0.25 + P_hot/32 */
    double hot_pressure;            /* +7c psi */
    double kz;                      /* +80 vertical stiffness K11[kind]·pf (negative) */
    double slip_x_sum, slip_y_sum, slip_sum; /* +84 +88 +8c per-tick sums (averages after the
                                                slow update) */
    int slip_count;                 /* +90 */
    bool slip_mean;                 /* the sums are means (slow update ran since the tick began) */
    double sin_camber;              /* +94 sγ of the last evaluation */
    int kind;                       /* +98 surface kind of the last contact (0 = none) */
    double c_rr;                    /* +9c rolling-resistance coefficient (÷ pf) */
    double f_rr;                    /* +a0 rolling-resistance force */
    double abs_wr;                  /* +a4 |ωR| */
    double p_slide, p_roll;         /* +a8 sliding power, +ac rolling power, W */
    double fx, fy;                  /* +b0, +b4 */
    double one_minus_g;             /* +b8 */
    double neg_vy, slip_v;          /* +bc −Vy, +c0 ωR − Vx */
    RV3 contact_pos, contact_vel;   /* +c4, +d0 (world, written by tyre_contact) */
    bool skid_active;               /* +110 skid-mark strip open */
    /* not in the original block: last values for telemetry */
    double fz, slip_angle, slip_long;
    void *ext;                      /* private state of non-original tyre models */
} TyreState;

/* Tyre part of FUN_004a1740: bind wheel `wheel` to `rec`, take μx0/μy0 from car class `car_class`
 * (0..3), set grip scale 1 and all temperatures to 295 K. Builds the tables if needed. */
void tyre_state_init(TyreState *t, int wheel, const TyreRecord *rec, int car_class);

/* Per-tick reset of the slip accumulators, last kind and powers (FUN_004a2770). Call at the start
 * of every control tick, before the steps. */
void tyre_begin_tick(TyreState *t);

/* ---- tyre force law -------------------------------------------------------------------------- */

/* Inputs of the force law (the arguments of FUN_004ab2e0 after the four outputs). */
typedef struct TyreForceIn {
    double vx, vy, vn;  /* contact-point velocity (without spin) along long, lat, n; m/s */
    double wr;          /* ωR: spin rate · loaded radius, m/s */
    double defl;        /* tyre deflection ≤ 0 (≥ 0: no tyre contact) */
    double rim_pen;     /* rim penetration ≤ 0 */
    double sin_camber;  /* sγ = axle·n */
    double dx, dy;      /* stiction-anchor displacement (Dx already − ωR·dt) */
    double brake;       /* brake input 0..1 (*0x7be714): scales the longitudinal stiction force */
} TyreForceIn;

typedef struct TyreForceOut {
    double f_stick;     /* force along `long` added outside the clamp (stiction, rim friction) */
    double fx, fy, fz;  /* along long, lat, n */
    double rr_torque;   /* rolling-resistance torque (radius·F_rr), Coulomb friction on the wheel
                           spin (the original adds it to 0x78a7a8[wheel]) */
    int stick_mode;     /* 0x78a828: 0 anchored, 1 anchor dragged, 2 anchor follows */
    double stick_scale; /* 0x78aaf4: 0.01/|d| in mode 1 */
    bool sparks;        /* FUN_00470b70: rim friction above 150 N in both directions */
    double spark_vx, spark_vy;
    /* front wheels: arguments of FUN_004a4640 (accumulated per tick for the steering feel) */
    bool steer_valid;
    double steer_alpha, steer_fz, steer_fy, steer_mz;
} TyreForceOut;

/* Effects reported by the slow (thermal) update, all 0..1 (presentation only). */
typedef struct TyreEffects {
    double dust;        /* FUN_0047c9d0 dust on kinds 5–7 */
    double skid;        /* skid marks / squeal intensity (tread heating above 55 K/s) */
    double smoke;       /* tyre smoke (over-temperature and heavy skidding) */
    bool skid_start, skid_end; /* the skid-mark strip opens / closes this tick */
} TyreEffects;

typedef struct TyreTelemetry {
    double t_tread[3], t_carcass[3];
    double hot_pressure, grip, load, slip_angle, slip_long, slip_avg;
    double p_slide, p_roll;
    int kind;
} TyreTelemetry;

/* A tyre model (SIM_DESIGN §5). The car calls it through this table; "gpl" is the original. */
typedef struct TyreModel {
    const char *name;
    /* FUN_004a1b10: reset for a new run with the setup's cold pressure, then one slow update of
     * length dt (the original runs the thermal model once here). */
    void (*reset)(TyreState *t, double cold_pressure, double dt);
    /* FUN_004ab2e0: forces for one contact evaluation. */
    void (*force)(TyreState *t, const TyreForceIn *in, TyreForceOut *out);
    /* FUN_004abbf0: thermal / pressure / grip update over dt seconds; car_speed in m/s
     * (car +0x4f8). `fx` may be NULL. */
    void (*slow_update)(TyreState *t, double car_speed, double dt, TyreEffects *fx);
    void (*telemetry)(const TyreState *t, TyreTelemetry *out);
} TyreModel;

extern const TyreModel tyre_model_gpl;

/* The gpl model's functions, also callable directly. */
void tyre_gpl_reset(TyreState *t, double cold_pressure, double dt);
void tyre_gpl_force(TyreState *t, const TyreForceIn *in, TyreForceOut *out);
void tyre_gpl_slow_update(TyreState *t, double car_speed, double dt, TyreEffects *fx);
void tyre_gpl_telemetry(const TyreState *t, TyreTelemetry *out);

/* ---- wheel/road contact (FUN_0049da40 + FUN_0049e300) ---------------------------------------- */

/* Camber and toe of a wheel (start of FUN_0049da40): camber = (gain·travel + static)·side_camber
 * [+ steer_camber·steer for the fronts, added after the side sign], toe = bump_steer·travel·
 * side_toe. Static toe and the rear static camber live in the wheel's joint frame instead. */
void tyre_wheel_angles(int wheel, double travel, double static_camber, double camber_gain,
                       double bump_steer, double steer_camber, double steer, double *camber,
                       double *toe);

/* Wheel pose and velocity, taken from the multibody (body offsets of the original wheel body). */
typedef struct TyreWheelPose {
    RV3 centre;       /* wheel origin in world (+0x32c) */
    RM3 frame;        /* wheel joint frame -> world (+0x308) */
    RV3 v_lin;        /* linear part of the wheel's spatial velocity, joint frame (+0x3cc) */
    RV3 w_parent;     /* parent body's angular velocity (parent +0x3d8: hub for the fronts, chassis
                         for the rears). The original treats it as if it were expressed in the
                         wheel joint frame; pass it unchanged to reproduce that. */
    double spin;      /* wheel spin rate about its y axis, rad/s (+0x394) */
    double camber, toe; /* rad, from tyre_wheel_angles */
} TyreWheelPose;

typedef struct TyreContactOut {
    RV3 force_local;   /* wrench on the wheel body, joint frame (added to +0x39c) */
    RV3 torque_local;
    RV3 force_world;   /* frame·force_local (0x78aaa8) */
    RV3 contact;       /* contact point, world (0x78aa40) */
    RV3 contact_vel;   /* contact-point velocity without spin, world (0x78a838) */
    double impact;     /* FUN_0049e300's result |Fw.y| + 0.25·|Fw.x| (world axes); the collision
                          code multiplies it by the surface hardness and compares with 20000 */
    TyreForceOut tyre;
} TyreContactOut;

/* One wheel/surface contact: geometry, force law (through `model`), clamps (FUN_0049e270:
 * joint-frame x ±20000 N, z ±50000 N) and the stiction-anchor update. `anchor` is the
 * caller-owned anchor point of this contact (world), read and updated. Sets t->kind to
 * plane->kind and t->contact_pos/contact_vel. */
void tyre_contact(TyreState *t, const TyreModel *model, const TyreWheelPose *pose,
                  const RacePlane *plane, RV3 *anchor, double brake, double dt,
                  TyreContactOut *out);

#endif
