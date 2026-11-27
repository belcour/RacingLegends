/* race/surface: the road as seen by the car.
 *
 * The original asks its collision system for the surfaces near each wheel (track strips from the
 * .trk model, walls, objects) and hands each contact to the wheel as a plane plus a surface kind
 * (FUN_004708e0 → FUN_0049e300). The clean car does the same through this callback, so it can run
 * on a flat test plane, on the clean track model, or on the original's track inside gplsim. */
#ifndef GPL_RACE_SURFACE_H
#define GPL_RACE_SURFACE_H

#include "race/rmath.h"

#include <stdbool.h>

/* A contact plane: height of a point p above the surface is dot(n, p) + d (n unit, world). */
typedef struct RacePlane {
    RV3 n;
    double d;
    int kind;   /* surface material 0..17 (ARCHITECTURE.md "Surface materials"); 1 = asphalt */
} RacePlane;

/* Find the surface under (or near) world point p. Returns false when there is none (the wheel
 * is then not in contact). `hint` is caller-owned per-wheel state for incremental lookups. */
typedef bool (*RaceSurfaceFn)(void *user, RV3 p, int *hint, RacePlane *out);

/* Optional: every surface touching the region around p (the original's collision system can hand
 * a wheel two or more contacts in one evaluation, e.g. across a strip seam, and runs the wheel
 * block once per contact). Writes up to `max` planes, returns how many. */
typedef int (*RaceSurfaceMultiFn)(void *user, RV3 p, int *hint, RacePlane *out, int max);

typedef struct RaceSurface {
    RaceSurfaceFn query;
    void *user;
    RaceSurfaceMultiFn query_multi; /* used instead of query when set (may be NULL) */
} RaceSurface;

/* A flat infinite plane z = height of one kind (tests and the headless tool). */
typedef struct RaceFlatGround {
    double height;
    int kind;
} RaceFlatGround;

static inline bool race_flat_query(void *user, RV3 p, int *hint, RacePlane *out)
{
    const RaceFlatGround *g = user;
    (void)p;
    (void)hint;
    out->n = rv3(0, 0, 1);
    out->d = -g->height;
    out->kind = g->kind;
    return true;
}

#endif
