/* race/driveline: clutch, gearbox, limited-slip differential and brakes of the original car model,
 * as functions over plain numbers so the car assembler can feed them from its bodies.
 *
 * Shafts (all rotate about one axis; engine, clutch and output shaft about the chassis x axis,
 * the rear wheels about y): DL_ENGINE (crank), DL_CLUTCH (gearbox input), DL_OUTSHAFT (gearbox
 * output), DL_LR and DL_RR (rear wheels). ω in rad/s, I in kg·m², torques in N·m, dt in s.
 * "τ" arguments are the torques already accumulated on a shaft at the point the element runs
 * (the original's force accumulator; the element order of ARCHITECTURE.md "Applied forces"
 * decides what they contain).
 *
 * Velocity-level friction (clutch, LSD, brakes) uses the original's implicit Coulomb rule: the
 * torque that would cancel the relative motion within one step, I·ω/dt + τ, clamped to the
 * capacity (0x4a0710). It is written with the actual step dt (SIM_DESIGN.md §2). */
#ifndef GPL_RACE_DRIVELINE_H
#define GPL_RACE_DRIVELINE_H

#include <stdbool.h>

enum { DL_ENGINE, DL_CLUTCH, DL_OUTSHAFT, DL_LR, DL_RR, DL_SHAFTS };

#define DL_CLUTCH_CAPACITY 500.0  /* 0x55d250: N·m at full engagement */
#define DL_CLUTCH_LOCK ((double)0.9f) /* 0x53aad8: engagement at which the projection locks the clutch */
#define DL_GEARBOX_DRAG -0.03     /* 0x55d248: N·m per rad/s on the clutch shaft */
#define DL_BRAKE_DRAG 4.0         /* 0x55d118: constant brake/bearing drag, N·m */
#define DL_BRAKE_DRAG_W2 1e-4     /* 0x55d11c: N·m per (rad/s)² */

/* 0x4a0710: torque to apply for a required torque and capacity, −clamp(required, ±capacity),
 * with the original's branch order (a negative capacity gives −capacity resp. +capacity). */
double driveline_coulomb(double capacity, double required);

/* 0x4a0520: clutch torque on the clutch shaft (the engine gets the negative). engagement 0..1
 * (input cell 4); the shafts' common speed after one step is
 * (I_e ω_e + I_c ω_c + dt (τ_e + τ_c)) / (I_e + I_c). The original takes 1/(I_e + I_c) from the
 * template inertias (0x78ab88); pass the same inertias here. */
double driveline_clutch_torque(double engagement, double i_engine, double w_engine,
                               double tau_engine, double i_clutch, double w_clutch,
                               double tau_clutch, double dt);

/* 0x4a0490: gearbox drag torque on the clutch shaft (reaction on the chassis). */
double driveline_gearbox_drag(double w_clutch);

/* Drivetrain projection matrix (0x49f680): Δω = P·ω removes the constraint-violating part of
 * the shaft speeds with the inertia-weighted projection −M⁻¹Jᵀ(JM⁻¹Jᵀ)⁻¹J. Constraints:
 * ω_out = F·(ω_LR + ω_RR)/2 always (open differential kinematics); ω_clutch = r·ω_out when
 * r ≠ 0 (in gear); ω_engine = ω_clutch when the clutch is locked. The original builds the
 * matrix with I_LR for both rear wheels; pass inertia[DL_RR] = inertia[DL_LR] for that. */
typedef struct DrivelineProjection {
    double p[DL_SHAFTS][DL_SHAFTS];
} DrivelineProjection;

void driveline_projection(DrivelineProjection *out, const double inertia[DL_SHAFTS],
                          double ratio, double final_drive, bool clutch_locked);

/* 0x49f330: apply the projection to w (in place), return Δω in dw (may be NULL) and the
 * reaction torques on the chassis: about x from the three shafts, about y from the rear wheels,
 * −Σ I·Δω/dt (the original multiplies by 288). */
void driveline_project(const DrivelineProjection *p, const double inertia[DL_SHAFTS],
                       double w[DL_SHAFTS], double dw[DL_SHAFTS], double dt,
                       double *reaction_x, double *reaction_y);

/* 0x4a0ba0: LSD locking capacity from the drive torque entering the differential:
 * x = (engagement < 0.9 ? τ_clutch : τ_clutch + τ_engine)·ratio·final_drive; capacity =
 * −x·k_coast for x < 0 (setup +0x18a), x·k_power otherwise (setup +0x18e). */
double driveline_lsd_capacity(double tau_clutch, double tau_engine, double engagement,
                              double ratio, double final_drive, double k_coast, double k_power);

/* 0x4a0970: LSD torque on LR (RR gets the negative), implicit Coulomb towards the common speed
 * (I_L ω_L + I_R ω_R + dt (τ_L + τ_R)) / (I_L + I_R). */
double driveline_lsd_torque(double capacity, double i_lr, double w_lr, double tau_lr,
                            double i_rr, double w_rr, double tau_rr, double dt);

/* 0x4a0780: brake capacity: brake·gain + 4 + 1e-4·ω² + rolling-resistance torque. brake is the
 * input cell (pedal² spread over the sub-steps), gain the wheel's brake torque (0x78aa08[i]). */
double driveline_brake_capacity(double brake, double gain, double w, double rolling_torque);

/* 0x4a0780: brake torque on the wheel (its parent gets the negative). */
double driveline_brake_torque(double capacity, double inertia, double w, double tau, double dt);

#endif
