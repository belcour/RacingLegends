/* race/collide: the collision system — car collision shapes, sphere/box against convex hulls,
 * the penalty contact model for car bodies (walls, barriers, objects, other cars), proxy rigid
 * bodies for cars knocked off their line, impact events for damage, and the per-wheel contact
 * planes the tyre model runs on. Reimplements the original's collision world (object 0x6cc098,
 * methods 0x471000-0x474ee0, rigid bodies 0x4e3db0-0x4e4d10); RE notes: out/notes/collide.md.
 *
 * Geometry. Everything a car can touch is a convex hull: the intersection of half-spaces
 * n·p + d <= 0 (n unit, outward). A point is inside when every plane distance is <= 0. The
 * original builds the road (track strips), walls, barriers and objects this way, and gives the
 * cars hulls of their own so other cars can hit them. Each plane carries the original's kind word:
 * surface kind 0..17 in the low bits plus two flags (COLLIDE_PLANE_*). The track provides hulls
 * through CollideGeomFn; car hulls come from collide_shape_init.
 *
 * Car shapes (FUN_004072f0 player, FUN_00407f10 other cars; table 0x546b78): 11 body spheres in a
 * body box and 4 wheel spheres, all in the chassis frame (origin = the multibody chassis origin,
 * x forward, y left, z up). Body spheres are "metal" (kind 16 row of the material tables), wheel
 * spheres "tyre" (kind 17). Wheels of a tyre car (the player) do not use the penalty model: their
 * contact planes are handed to the tyre model (FUN_004708e0 → FUN_0049e300), see
 * CollideCar.wheel_plane. Contacts are always A's spheres against B's hulls; a car without hulls
 * (the original's player car) can hit other cars but cannot be hit by their spheres.
 *
 * Contact state persists between evaluations (stiction anchors, the plane hint and its
 * hysteresis), per pair (car part, hull id) and per car pair, exactly as the original's pair tree
 * (FUN_00471950): when a box stops touching a hull the state of everything inside it is dropped.
 *
 * Rates. Nothing in here assumes a step: contacts are forces (penalty springs/dampers), proxy
 * bodies integrate with the dt they are given (Heun, as the original at 1/288 s). Stiffest
 * element: the metal-on-tarmac normal spring K = 1.1e6 N/m per sphere with damping 1.3e4 N·s/m;
 * against a car's yaw inertia (effective mass ≈ 80 kg at the nose) ω·dt ≈ 0.4 at 288 Hz, well
 * damped. 288 Hz (classic) and above are tested (tests/race/test_collide.c, 288 and 1152 Hz);
 * below ~144 Hz the springs are not resolved (no tunnelling guard either way: a sphere moving
 * more than its radius per step passes through thin hulls in the original too).
 *
 * Ownership: CollideWorld is a plain value (large: allocate it, collide_world_size()); geometry
 * user data is the caller's. No globals. */
#ifndef GPL_RACE_COLLIDE_H
#define GPL_RACE_COLLIDE_H

#include "race/car.h"
#include "race/carspec.h"
#include "race/rmath.h"
#include "race/surface.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ---- geometry ---------------------------------------------------------------------------- */

#define COLLIDE_KIND_MASK 0x3fffffffu
#define COLLIDE_PLANE_NOCONTACT 0x40000000u /* bounds the hull but is never a contact face (edge
                                               planes of a road strip) */
#define COLLIDE_PLANE_COHERENT 0x80000000u  /* hint path with hysteresis (FUN_00470b90, see
                                               collide_sphere_test) */
#define COLLIDE_KIND_METAL 16               /* material row 0x10: car body, rims */
#define COLLIDE_KIND_TYRE 17                /* material row 0x11 */

#define COLLIDE_HULL_PLANES 16

typedef struct CollidePlane {
    RV3 n;          /* unit outward normal */
    double d;       /* distance of p = n·p + d */
    uint32_t kind;  /* surface kind | COLLIDE_PLANE_* flags (the original's plane word +4) */
} CollidePlane;

/* A convex hull. The plane order matters (scan order, hint); keep it stable between queries. */
typedef struct CollideHull {
    uint32_t id;    /* stable identity for contact persistence (0 = none: state is not kept) */
    int nplanes;
    CollidePlane plane[COLLIDE_HULL_PLANES];
} CollideHull;

/* Hulls (world coordinates, planes evaluated near `centre`; curved road surfaces are tangent
 * planes there) that may touch the sphere (centre, radius). Writes up to `max`, returns the
 * count. The original asks with radius 3.3 m around each car part (FUN_004650f0). */
typedef int (*CollideGeomFn)(void *user, RV3 centre, double radius, CollideHull *out, int max);

#define COLLIDE_QUERY_RADIUS 3.3 /* 0x40533333 */

/* ---- car shapes --------------------------------------------------------------------------- */

#define COLLIDE_BODY_SPHERES 11
#define COLLIDE_PARTS (CAR_WHEELS + COLLIDE_BODY_SPHERES) /* shape ids: 0–3 wheels, 4–14 body */
#define COLLIDE_PART_BODY CAR_WHEELS                       /* shape id of body sphere 0 */

typedef struct CollideSphere {
    RV3 c;          /* centre, chassis frame */
    double r;
    int kind;       /* COLLIDE_KIND_METAL or COLLIDE_KIND_TYRE (material row) */
} CollideSphere;

typedef struct CollideBox { double lo[3], hi[3]; } CollideBox; /* chassis frame */

enum { COLLIDE_HULL_OUTER, COLLIDE_HULL_BODY, COLLIDE_HULL_FRONT, COLLIDE_HULL_REAR,
       COLLIDE_CAR_HULLS };

typedef struct CollideShape {
    CollideSphere body[COLLIDE_BODY_SPHERES]; /* table 0x546b78 entries 0–10 */
    CollideSphere wheel[CAR_WHEELS];          /* LF RF LR RR */
    CollideBox body_box;                      /* AABB of the body spheres */
    CollideBox root_box;                      /* body box ∪ wheel spheres */
    /* hulls other cars' spheres hit (FUN_00407f10): outer AABB (kind 0, culling only) with
     * children body (kind 16: box with two top slants), front and rear wheel boxes (kind 17) */
    CollideHull hull[COLLIDE_CAR_HULLS];
    /* proxy rigid body (FUN_004e3db0): mass + fuel capacity/2 + 77, inertia about the axes */
    double mass, inertia[3];
} CollideShape;

/* Shape of a car type. `player` selects the player's wheel spheres (0x539b90: y = ±track/2,
 * r = 0.43/0.46, FUN_004072f0) instead of the other cars' (0x539ba8: tyre-sized, FUN_00407f10). */
void collide_shape_init(CollideShape *s, const CarSpec *spec, bool player);

/* ---- poses and proxy bodies ------------------------------------------------------------- */

typedef struct CollidePose {
    RV3 pos;        /* chassis origin, world */
    RM3 rot;        /* body -> world */
    RV3 vel;        /* world */
    RV3 omega;      /* body frame */
} CollidePose;

/* Pose of a clean car from its state readout (FUN_004a40e0). */
void collide_pose_from_car(const Car *car, CollidePose *out);

/* Free rigid body standing in for a car that was hit (the original's pose object, 0x4e3xxx):
 * Heun on positions and momenta, forces accumulated over both evaluations of a step. */
typedef struct CollideBody {
    double mass, inertia[3];
    bool simulated;             /* +0x198: momenta integrate (else they are held) */
    /* step start (+0x00.. block) and current (+0x94.. block) */
    RV3 pos0, vel0, omega0; RQuat q0;
    RV3 pos, vel, omega; RQuat q; RM3 rot;
    RV3 p0, l0, p, l;           /* linear momentum, angular momentum (world) */
    RV3 force, torque;          /* accumulator (world, torque about pos) */
    bool knocked;               /* +0x194: horizontal contact acceleration > 2.45 m/s² seen */
} CollideBody;

void collide_body_init(CollideBody *b, const CollideShape *s);
/* Set position, orientation, world velocity and body angular velocity; momenta follow, the
 * accumulator is cleared (FUN_004e3e80). */
void collide_body_set(CollideBody *b, RV3 pos, RQuat q, RV3 vel, RV3 omega);
void collide_body_predict(CollideBody *b, double dt);   /* FUN_004e3ed0 */
void collide_body_correct(CollideBody *b, double dt);   /* FUN_004e4140 (clears the accumulator) */
void collide_body_commit(CollideBody *b);               /* FUN_004e3e30 */
/* FUN_004a4d50: the knocked test on the accumulated contact force, then gravity m·9.8. */
void collide_body_gravity(CollideBody *b);
void collide_body_pose(const CollideBody *b, CollidePose *out);

/* ---- the world --------------------------------------------------------------------------- */

#define COLLIDE_MAX_CARS 20
#define COLLIDE_TRACK_PAIRS 48   /* (part, hull) pairs per car */
#define COLLIDE_CAR_PAIRS 64     /* car pairs in the world */
#define COLLIDE_MAX_IMPACTS 64   /* per tick */
#define COLLIDE_QUERY_HULLS 16

/* Contact state of one shape against one hull (sub-node of FUN_00471950). */
typedef struct CollideNode {
    int hint;                   /* +0x10 plane index, −1 = none */
    double sep;                 /* +0x28 last separation (0 when not touching) */
    RV3 anchor;                 /* +0x14 stiction anchor, B frame (world for the track) */
    bool anchor_valid;          /* +0x2c */
} CollideNode;

#define COLLIDE_BODY_NODES (1 + COLLIDE_BODY_SPHERES)
#define COLLIDE_CC_SUB (1 + COLLIDE_BODY_NODES + CAR_WHEELS)    /* per car hull child */
#define COLLIDE_CC_NODES (1 + 3 * COLLIDE_CC_SUB)

typedef struct CollideTrackPair {
    bool used, seen;
    int part;                   /* 0–3 wheel sphere, 4 body box */
    uint32_t hull_id;
    CollideNode node[COLLIDE_BODY_NODES];
} CollideTrackPair;

typedef struct CollideCarPair {
    bool used, seen;
    bool touch;                 /* a sphere touched one of b's hulls in the last evaluation */
    int a, b;                   /* spheres of a against hulls of b */
    CollideNode node[COLLIDE_CC_NODES];
} CollideCarPair;

/* One impact (FUN_00450550): the largest measure per car part and tick. */
typedef struct CollideImpact {
    int car, part;              /* shape id: 0–3 wheel sphere, 4–14 body sphere */
    double measure;             /* |f_n| + 0.25·|f_t| (× hardness product against cars) */
    int part_kind;              /* 16 metal, 17 tyre */
    int surface;                /* surface kind (16/17 for another car) */
    RV3 pos;                    /* contact point, world */
    RV3 vel;                    /* velocity of the car, world */
    RV3 normal;                 /* contact normal, world (towards the car) */
    double vn, vt;              /* normal and |tangential| contact speeds */
    int other;                  /* the other car, −1 = track */
} CollideImpact;

typedef struct CollideCar {
    bool present;
    CollideShape shape;
    CollidePose pose;           /* pose for the next evaluation (proxies: copied from body) */
    CollideBody *body;          /* proxy rigid body or NULL (contacts then go to force/torque) */
    bool tyre_wheels;           /* wheel planes to the tyre model (player) instead of penalty */
    bool has_hull;              /* other cars' spheres can hit it (all cars but the player) */
    bool passive;               /* kinematic (a remote car's tracker pose): offers hulls only,
                                   its spheres are not evaluated unless `body` is set */
    double hardness;            /* +0x1a4: 1 offline (network extrapolation fades it) */
    /* results of the last evaluation */
    RV3 force, torque;          /* world, torque about pose.pos (cars without a proxy body) */
    int nwheel[CAR_WHEELS];     /* tyre_wheels: contact planes per wheel (FUN_004708e0 calls) */
    RacePlane wheel_plane[CAR_WHEELS][CAR_MAX_CONTACTS];
    int wheel_other[CAR_WHEELS][CAR_MAX_CONTACTS]; /* car the plane belongs to, −1 = track */
    bool touched;               /* any body/wheel contact (other cars: wake it up) */
    /* persistent state */
    CollideTrackPair tp[COLLIDE_TRACK_PAIRS];
    CollideHull world_hull[COLLIDE_CAR_HULLS]; /* hulls in world frame (this evaluation) */
} CollideCar;

/* Called whenever an impact is recorded (FUN_00450550 → FUN_00450690, which damages both cars of
 * a car contact). The world keeps the per-tick maxima in CollideWorld.impact as well. */
typedef void (*CollideImpactFn)(void *user, const CollideImpact *imp);

typedef struct CollideWorld {
    CollideGeomFn geom;
    void *geom_user;
    bool wheels_on_geom;        /* wheel spheres of tyre cars query the geometry (default true);
                                   false when their RaceSurface already handles the road (cars
                                   on the penalty model always query) */
    CollideImpactFn on_impact;
    void *impact_user;
    int ncars;
    CollideCar car[COLLIDE_MAX_CARS];
    CollideCarPair cp[COLLIDE_CAR_PAIRS];
    int nimpacts;
    CollideImpact impact[COLLIDE_MAX_IMPACTS];
} CollideWorld;

size_t collide_world_size(void);
void collide_world_init(CollideWorld *w, CollideGeomFn geom, void *geom_user);
/* Add a car (index = return value, −1 when full). */
int collide_add_car(CollideWorld *w, const CarSpec *spec, bool player);
/* Forget every impact (once per control tick, before the steps). */
void collide_tick_begin(CollideWorld *w);
/* One contact evaluation at the cars' current poses (FUN_00473570 / FUN_004735b0): clears the
 * force/torque of cars without a proxy body and the wheel planes, then runs every pair: wheel and
 * body spheres against the track and against other cars' hulls. Proxy bodies accumulate. */
void collide_eval(CollideWorld *w);
/* Groups of cars connected by touching car pairs (the flood fill FUN_00473070 builds the
 * same sets). group[i] = smallest car index of i's group. Returns the number of groups. */
int collide_groups(const CollideWorld *w, int group[COLLIDE_MAX_CARS]);

/* ---- primitives (exposed for tests and differential tests) ------------------------------- */

/* FUN_00470b90: sphere (centre c, radius r) against a hull, all in one frame. *hint and *sep are
 * the node's state (in/out). Returns true on contact with *contact = c projected onto the chosen
 * plane and *hint = that plane; false when separated (*hint = the separating plane). */
bool collide_sphere_test(RV3 c, double r, const CollideHull *h, int *hint, double *sep,
                         RV3 *contact);
/* FUN_00471090: box against a hull (same frame). true = may touch. */
bool collide_box_test(const CollideBox *b, const CollideHull *h, int *hint, double *sep);

/* FUN_0049d520: penalty force of a contact. Inputs in world frame: n normal, t / dt unit
 * directions of the tangential velocity and anchor displacement, vn, vt, sep, dtl = |D_t|.
 * Writes the force, returns the impact measure. part_kind 16/17, kind = surface. */
double collide_contact_force(int part_kind, int kind, RV3 n, RV3 t, RV3 dt, double vn, double vt,
                             double sep, double dtl, RV3 *force);

/* FUN_0046fac0 / FUN_004701a0: response of one sphere contact. a/b = the two poses (b NULL for
 * the track), cw = contact point (world), pl = contact plane (world), sep = separation (<= 0),
 * *anchor = stiction anchor in b's frame (world for the track; dragged here). Writes the force on
 * a (b gets −force), the lever arms from a's and b's origins, and the impact fields of *imp (car,
 * part, other untouched; imp may be NULL). Returns true when the contact is an impact. */
bool collide_sphere_response(const CollidePose *a, double hard_a, const CollidePose *b,
                            double hard_b, int part_kind, RV3 cw, const CollidePlane *pl,
                            double sep, RV3 *anchor, RV3 *force, RV3 *lever_a, RV3 *lever_b,
                            CollideImpact *imp);

/* Material tables not shared with the tyre (rows [metal, tyre] × 18 kinds). */
double collide_stick_k(int part_kind, int kind);    /* 0x55b4c8 tangential anchor spring */
double collide_anchor_max(int part_kind, int kind); /* 0x55b798 anchor drag distance */

/* ---- link to a clean Car (the player) ---------------------------------------------------- */

/* Drives the world from inside car_physics_step, the way FUN_004a4a20 interleaves the player's
 * stages with the collision world: the car's first wheel query of a force evaluation (wheel 0)
 * starts the stage — proxy bodies predict (first evaluation of the step) or correct (second),
 * the car's pose is taken from its readout, collide_eval runs —, the wheel queries return the
 * wheel planes, the external hook returns the wrench and applies gravity to the proxies. After
 * car_physics_step call collide_link_commit. The wheel index is recovered from the hint pointer
 * (&car->surface_hint[w]). */
typedef struct CollideCarLink {
    CollideWorld *world;
    int index;                  /* the car in the world */
    const Car *car;
    int stage;                  /* evaluations since the last commit */
} CollideCarLink;

void collide_link_init(CollideCarLink *l, CollideWorld *w, int index, Car *car);
int collide_link_surface(void *user, RV3 p, int *hint, RacePlane *out, int max);
int collide_link_probe(void *user, const RaceWheelProbe *probe, int *hint, RacePlane *out,
                       int max);
void collide_link_external(void *user, const Car *car, RV3 *force, RV3 *torque);
void collide_link_commit(CollideCarLink *l);

/* ---- link to race/world (every car a full clean Car) -------------------------------------- */

struct RaceWorld;

/* Mirrors a RaceWorld's cars: collide_race_step is the world's WorldCollideFn (run after all cars
 * predicted / corrected): it takes every car's pose from its readout and runs collide_eval. Each
 * Car's external hook then returns its wrench; its RaceSurface is wrapped so the wheels also see
 * the planes of other cars' hulls they touch (appended after the road's). Impacts go to
 * car_impact() of both cars (shape ids: this car's 0–14; the other car of a car contact gets
 * COLLIDE_OTHER_SHAPE + the hitting shape). Set world->geom to the walls/objects (and road
 * groups, for the body spheres); wheels_on_geom is switched off (the road reaches the wheels
 * through their own RaceSurface). */
#define COLLIDE_OTHER_SHAPE 16

typedef struct CollideRaceCar {
    struct CollideRaceLink *link;
    int index;
    Car *car;
    RaceSurface inner;          /* the car's own surface, called first */
    bool stepped;               /* proxy: a step was integrated (commit before the next) */
} CollideRaceCar;

typedef struct CollideRaceLink {
    CollideWorld *world;
    int ncars;
    long tick;                   /* RaceWorld.ticks of the last impact clear */
    /* Wheel-on-car reactions (FUN_004708e0) accumulate during the cars' force evaluations and
     * are added to the collision wrench at the next stage, before any car's force block. */
    RV3 react_force[COLLIDE_MAX_CARS], react_torque[COLLIDE_MAX_CARS];
    CollideRaceCar car[COLLIDE_MAX_CARS];
    CollideImpactFn on_impact;   /* optional: every impact, before it reaches the cars */
    void *impact_user;
} CollideRaceLink;

/* Add cars[0..n) (player = index of the player's car or −1: no collidee hulls, like the
 * original's player) and hook them. Returns false when a car does not fit. */
bool collide_race_attach(CollideRaceLink *l, CollideWorld *w, Car *const *cars, int n,
                         int player);
void collide_race_step(void *user, struct RaceWorld *rw, int stage, double dt);
/* The original's model of the other cars in a contact (out/notes/world.md): they are not
 * multibody cars but a free rigid body (FUN_004e3db0: mass + fuel/2 + 77, gravity 9.8, wheels
 * on the penalty model with the tyre row) that exists while they are in contact. Give car i such
 * a body (seed it with collide_body_set from the car's state; NULL ends it): collide_race_step
 * then integrates it (predict at stage 0, correct at stage 1, commit before the next predict, the
 * knocked test and gravity after each evaluation) and uses its pose. The world must not step that
 * Car meanwhile and should show/hand back collide_body_pose (request to the world engineer). */
void collide_race_set_proxy(CollideRaceLink *l, int i, CollideBody *body);

#endif
