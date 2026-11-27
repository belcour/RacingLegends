/* race/mbody: generic articulated multibody dynamics (the original's momentum-based
 * articulated-body algorithm, 0x4aee20-0x4b4fff), evaluated directly in double precision.
 *
 * Bodies form a tree built from MBBodyDesc records (matched by parent name, as FUN_004aee20).
 * Each body has a joint to its parent, described with the original's flag word (+0x40):
 *
 *   MB_TX/TY/TZ (0x1/0x2/0x4)  free translation along joint x/y/z (any subset)
 *   MB_HINGE_X/Y/Z (0x08/0x10/0x18)  one free rotation about joint x/y/z
 *   MB_FREE_ROT (0x20)          free 3-D rotation (quaternion + body angular velocity)
 *   MB_PRESCRIBED(k) (k << 7)   k = 1..3: translation along x/y/z, k = 4..6: rotation about
 *                               x/y/z, driven by an input value (not a DOF)
 *   MB_NOGEOM (0x40)            the rotation does not enter the geometry (spinning parts)
 *   0                           welded
 *
 * Frames and spatial vectors (as the original): a spatial vector is [linear; angular]. The
 * linear part is expressed in the body's *joint frame* (parent body orientation x fixed joint
 * rotation R_J, before the joint's own rotation), the angular part in the *body frame*. Both
 * refer to the body origin (its centre of mass). For a root the joint frame is the world
 * rotated by R_J, so a root's linear velocity is world (for R_J = I) and its angular velocity is
 * body-frame. X (child -> parent force transform) = [[Rrot_p·R_J, 0], [r~·R_J, R_J·Rrot]] with
 * r = origin + R_J·d in the parent body frame; X^T maps velocities parent -> child.
 *
 * Integration (Heun on positions and per-body spatial momenta h, "first same as last"):
 *
 *   mb_set_state()            import a state vector; clears the force accumulators
 *   [caller adds forces]      forces at the start state
 *   mb_commit()               saves the step-start state (h0 = I·v, q̇0, F0 = accumulated forces)
 *   loop:
 *     mb_predict(dt)          q = q0 + dt·q̇0, h = h0 + dt·F0, velocity solve (clears forces)
 *     [caller adds forces]    F1 at the predicted state
 *     mb_correct(dt)          q = q0 + dt/2·(q̇0 + q̇1), h = h0 + dt/2·(F0 + F1), velocity solve
 *     [caller adds forces]    at the corrected state: these become F0 of the next step
 *     mb_commit()
 *
 * This mirrors FUN_004a4a20's sub-step (FUN_004af000 / FUN_004af040 / FUN_004af050 /
 * FUN_004af070). After every position update the momenta are re-expressed in the new frames
 * (FUN_004b0230), which yields the gyroscopic terms without computing them.
 *
 * Accuracy: Heun is second order for a single body, but the original's carry-over is only first
 * order for articulated systems. The corrector projects the step-start momenta onto the joints of
 * the corrected configuration, so the velocity-product term of the generalised momenta
 * (dJᵀ/dt·M·v) only sees the start velocities. With MBSystem.second_order_carry set (extended
 * profile; not the original), mb_correct adds the generalised momentum (J_c − J_0)ᵀ·y with
 * y = ½·M·(v_p − v_0) − ½·dt·F_0 (world-fixed body momenta; p = predicted, c = corrected), which
 * turns that term into a trapezoid and makes the scheme second order. y is zero for a lone
 * free body, so single bodies are unchanged.
 *
 * All state lives in MBSystem (no globals, no allocation). Fields of MBBody are public for
 * diagnostics and differential tests; use the functions to change them. */
#ifndef GPL_RACE_MBODY_H
#define GPL_RACE_MBODY_H

#include "race/rmath.h"

#include <stdbool.h>
#include <stdint.h>

#define MB_MAX_BODIES 32
#define MB_MAX_INPUTS 16
#define MB_NAME_LEN 32

/* Joint flags: the original's encoding (body record +0x40). */
#define MB_TX 0x01u
#define MB_TY 0x02u
#define MB_TZ 0x04u
#define MB_HINGE_X 0x08u
#define MB_HINGE_Y 0x10u
#define MB_HINGE_Z 0x18u
#define MB_HINGE_MASK 0x18u
#define MB_FREE_ROT 0x20u
#define MB_NOGEOM 0x40u
#define MB_PRESCRIBED(k) ((uint32_t)(k) << 7)
#define MB_PRESCRIBED_KIND(f) (((f) >> 7) & 7u)
#define MB_FREE (MB_TX | MB_TY | MB_TZ | MB_FREE_ROT) /* 0x27: 6-DOF free body */

/* Spatial vector indices */
enum { MB_LX, MB_LY, MB_LZ, MB_AX, MB_AY, MB_AZ };

/* One body/joint record, as the template table 0x547b68 (12 x 0x504 bytes). */
typedef struct MBBodyDesc {
    char name[MB_NAME_LEN];
    char parent[MB_NAME_LEN];   /* "inertial" (or any unknown name) = root */
    uint32_t flags;             /* MB_* joint flags */
    double origin[3];           /* joint origin in the parent's body frame, m */
    double euler_deg[3];        /* fixed joint rotation: R = Rz(e0)·Ry(e1)·Rx(e2), degrees */
    double mass;                /* kg (the original: negative = runtime variable; sign ignored) */
    double inertia[3];          /* principal inertias about the body x, y, z axes, kg·m² */
} MBBodyDesc;

/* The original 12-body car (table 0x547b68 in gpl.exe 1.2.0.2, count 0x54b798), template values
 * before the per-car overrides of FUN_0049e990. Returns the table and its length. */
const MBBodyDesc *mb_car_template(int *count);

typedef struct MBBody {
    char name[MB_NAME_LEN];
    int parent;                 /* body index, -1 for a root */
    int first_child, next_sibling;
    uint32_t flags;
    int ndof;                   /* free DOFs (+0x78) */
    int dof[6];                 /* their spatial indices (+0x7c), translations first */
    double locked[6];           /* diagonal locked-direction mask M (+0x94): 1 locked, 0 free */
    int input;                  /* input slot of a prescribed joint, -1 if none */
    int state_index, state_count; /* position in the state vector */

    /* parameters */
    RV3 origin;                 /* +0x1b4 */
    RM3 rj;                     /* fixed joint rotation (+0x1c0) */
    double mass, inertia[3];    /* spatial inertia diag(m, m, m, Ixx, Iyy, Izz) (+0x124) */

    /* positions: current and saved at the step start (commit) */
    double d[3], d0[3];         /* joint translation in the joint frame (+0x2cc, +0x1e4) */
    RQuat quat, quat0;          /* free rotation, body -> joint frame (+0x35c, +0x274) */
    double angle, angle0;       /* hinge / prescribed rotation angle (+0x35c, +0x274) */
    RM3 rot;                    /* joint rotation (+0x2d8) */
    RV3 joint_pos;              /* joint frame origin in the world (+0x2fc) */
    RM3 joint_rot, joint_rot0;  /* joint frame -> world (+0x308, saved +0x220) */
    RV3 pos;                    /* body origin in the world (+0x32c) */
    RM3 body_rot, body_rot0;    /* body frame -> world (+0x338, saved +0x250) */

    /* dynamics */
    double h[6], h0[6];         /* spatial momentum (+0x36c), saved I·v (+0x284) */
    double qd[6], qd0[6];       /* joint rates as a spatial 6-vector (+0x384, saved +0x29c) */
    double f[6], f0[6];         /* force accumulator (+0x39c), saved (+0x2b4) */
    double v[6];                /* spatial velocity (+0x3cc) */
    double X[6][6];             /* child -> parent force transform (+0x3e4) */
    double X0[6][6];            /* X at the step start (second-order carry only) */
    double IA[6][6];            /* articulated inertia (+0x474) */
} MBBody;

typedef struct MBSystem {
    int nbodies;
    MBBody body[MB_MAX_BODIES];
    int nroots;
    int roots[MB_MAX_BODIES];   /* root list (0x7beb20), table order */
    int order[MB_MAX_BODIES];   /* depth-first pre-order (FUN_004af360 walk) */
    int ninputs;                /* prescribed joints, numbered in depth-first order */
    double input[MB_MAX_INPUTS];/* their values (0x7be708 cells) */
    int nstates;                /* state vector length (45 for the car) */
    /* Extended profile only (false = the original): second-order momentum carry-over in the
     * corrector, see mb_correct(). */
    bool second_order_carry;
} MBSystem;

/* Build the tree from `count` records. Returns false (and logs) on malformed descriptions:
 * too many bodies, duplicate names, conflicting rotation flags. Bodies keep the record order;
 * the state starts at rest at the template pose (call mb_set_state or mb_reset). */
bool mb_build(MBSystem *s, const MBBodyDesc *desc, int count);

/* Body index by name, or -1. */
int mb_find(const MBSystem *s, const char *name);

/* Runtime parameters (fuel burn, per-car geometry). Mass/inertia changes take effect at the next
 * velocity solve and commit (as the original's variable mass cells). */
void mb_set_mass(MBSystem *s, int b, double mass, double ixx, double iyy, double izz);
void mb_set_origin(MBSystem *s, int b, RV3 origin);
void mb_set_euler(MBSystem *s, int b, double z_deg, double y_deg, double x_deg);
/* Prescribed joint input (value of the original's input cell). */
void mb_set_input(MBSystem *s, int slot, double value);

/* State vector in the original's order (FUN_004af140, depth-first): per body translation x, ẋ,
 * y, ẏ, z, ż for free/prescribed translations, then angle and rate (hinge or prescribed
 * rotation) or quaternion x, y, z, w and body angular velocity (free rotation). */
void mb_get_state(const MBSystem *s, double *out);
/* Import a state vector (FUN_004b0b90): sets positions and rates, the kinematics and velocities
 * at that state, clears forces. Prescribed values in the vector also set the inputs. */
void mb_set_state(MBSystem *s, const double *in);
/* Template pose at rest (all coordinates 0, identity quaternions). */
void mb_reset(MBSystem *s);

/* Integration steps (see the header comment). dt in seconds. */
void mb_predict(MBSystem *s, double dt);
void mb_correct(MBSystem *s, double dt);
void mb_commit(MBSystem *s);
/* The velocity solve alone (block 0x7be72c): joint rates and spatial velocities from the current
 * positions and momenta h (FUN_004af650/FUN_004af870). Clears the force accumulators and leaves
 * the articulated momenta in h. mb_predict/mb_correct call it. */
void mb_velocity_solve(MBSystem *s);

/* Convenience driver: predict, forces, correct, forces, commit. `forces` adds the applied
 * forces of the current state (accumulators are already clear). */
typedef void (*MBForceFn)(MBSystem *s, void *user);
void mb_step(MBSystem *s, double dt, MBForceFn forces, void *user);
/* After mb_set_state: compute the start forces and commit. */
void mb_start(MBSystem *s, MBForceFn forces, void *user);

/* Forces. Accumulators are cleared by every velocity solve (inside predict/correct). */
void mb_clear_forces(MBSystem *s);
/* Raw spatial force [linear in the joint frame; torque in the body frame about the origin]. */
void mb_add_wrench(MBSystem *s, int b, const double w[6]);
/* World force at a world point / torque in world or body coordinates. */
void mb_add_force_world(MBSystem *s, int b, RV3 force, RV3 point);
void mb_add_force_at_origin(MBSystem *s, int b, RV3 force_world);
void mb_add_torque_world(MBSystem *s, int b, RV3 torque);
void mb_add_torque_body(MBSystem *s, int b, RV3 torque);
/* Joint force between a body and its parent (the original's force elements): the wrench f is
 * added to the body and X·f subtracted from the parent (nothing for a root). */
void mb_add_joint_wrench(MBSystem *s, int b, const double f[6]);
/* Generalised joint force along one spatial direction (e.g. slider spring, shaft torque). */
void mb_add_joint_force(MBSystem *s, int b, int dir, double value);
/* Velocity-level rate change (drivetrain projection, FUN_0049f330): q̇[dir] and v[dir] of the
 * body change by dqd. Descendants are not updated (the original applies it to leaf shafts). */
void mb_add_rate(MBSystem *s, int b, int dir, double dqd);

/* Queries (valid after mb_set_state / predict / correct). */
RV3 mb_body_pos(const MBSystem *s, int b);
RM3 mb_body_rot(const MBSystem *s, int b);
RM3 mb_joint_rot(const MBSystem *s, int b);
/* World velocity of a world point moving with the body. */
RV3 mb_point_velocity(const MBSystem *s, int b, RV3 point);
/* World angular velocity of the body. */
RV3 mb_angular_velocity(const MBSystem *s, int b);
/* Joint coordinate / rate along a spatial direction: translation d[dir] (dir < 3) or rotation
 * angle (dir >= 3, hinge/prescribed); rates are q̇[dir]. */
double mb_joint_q(const MBSystem *s, int b, int dir);
double mb_joint_qd(const MBSystem *s, int b, int dir);
const double *mb_spatial_velocity(const MBSystem *s, int b);
/* Diagnostics: total kinetic energy, total momentum and angular momentum about a world point. */
double mb_kinetic_energy(const MBSystem *s);
RV3 mb_linear_momentum(const MBSystem *s);
RV3 mb_angular_momentum(const MBSystem *s, RV3 about);

#endif
