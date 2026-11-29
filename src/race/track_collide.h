/* race/track_collide: the track as collision geometry (race/collide's CollideGeomFn).
 *
 * The original's collision broad phase asks the track for convex hulls near each car part: the
 * road's composite groups (FUN_004650f0/FUN_00462f40) and the wall/barrier solids built from
 * the .trk surface records. Wheels of a tyre car reach the road through RaceSurface; this adapter
 * supplies the same road groups and wall solids to the body spheres and to other cars' wheels.
 * All planes are evaluated in world coordinates at the query point, as the original's plane
 * objects do (FUN_004649a0/FUN_00464e60). */
#ifndef GPL_RACE_TRACK_COLLIDE_H
#define GPL_RACE_TRACK_COLLIDE_H

#include "race/collide.h"
#include "race/track.h"

typedef struct TrackCollideGeom {
    const Track *track;
    int hint;                   /* track_locate hint, carried between queries */
    TrackContactSet set;        /* scratch for the road groups */
} TrackCollideGeom;

void track_collide_geom_init(TrackCollideGeom *g, const Track *track);

/* CollideGeomFn: nearby road groups and wall solids as CollideHulls (max ≤ COLLIDE_QUERY_HULLS).
 * Wall ids are 0x10000000 | section·64 + surface record; road ids are 0x20000000 | a key from the
 * group's section and first plane (stable enough for contact persistence). */
int track_collide_geom(void *user, RV3 centre, double radius, CollideHull *out, int max);

#endif
