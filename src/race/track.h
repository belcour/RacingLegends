/* race/track: the clean track model used by the physics (the original's G:\race\track.c,
 * 0x45f400–0x467100, plus the track part of its collision broad phase FUN_004650f0/FUN_00462f40).
 *
 * Data: `<track>.trk` (PIFF-less "TRAK" v3000) inside `tracks/<track>/<track>.dat`:
 *
 *   int32 magic 'TRAK' (file bytes "KART"), version 3000, length (units), nlines, nsections,
 *         sizeA, sizeB, dlat[16] (lateral position of each height line, units)
 *   int32 section_offset[nsections]                 byte offsets into block B
 *   line records  nsections × nlines × 32 bytes     per section and height line:
 *         c0..c3 cubic z(t) = ((c0 t + c1) t + c2) t + c3 (units, t ∈ [0, 1] along the section),
 *         c4, c5 (derivative, unused here), x, y of the line start (straight) / radius (arc)
 *   block A  sizeA bytes: surface records, 32 bytes: lat at t = 0, lat at t = 1 (units), surface
 *         code (1..9 surfaces, 10 = none, 0x801..0x80b walls), flags, wall height (units), 3 more
 *   block B  sizeB bytes: section records, 13 int32: type (1 straight, 2 arc), dlong start,
 *         length (units), heading (2^32 binary angle), flags, straight: direction and lateral
 *         unit vectors (Q30) / arc: centre (units) and heading rate, ?, first line record,
 *         surface record count, first surface record
 *
 * 1 unit = 5.08e-5 m (0.002 in). World: metres, x/y ground plane, z up, lat positive to the left.
 * Each section becomes a straight or an arc with a normalised parameter t ∈ [0, 1]; the height
 * across the track is ruled between fixed lateral lines (`dlat`), cubic along t; surfaces and
 * walls are lateral bands whose boundaries move linearly in t (ARCHITECTURE.md "Track surface").
 *
 * The original computes this in float; the clean model uses double but reproduces the
 * original's formulas, including the table reciprocal square root with one Newton step
 * (0x697a10), which changes arc lateral positions by up to ~1e-4 relative (centimetres on a
 * 300 m radius), and the deterministic bump profile (papy RNG seeded with 1).
 *
 * Ownership: track_load* return a heap object freed with track_free. Everything else is
 * caller-owned plain data; a Track is immutable after loading (thread-safe for queries). */
#ifndef GPL_RACE_TRACK_H
#define GPL_RACE_TRACK_H

#include "race/carspec.h"
#include "race/rmath.h"
#include "race/surface.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define TRACK_UNIT 5.08e-5     /* metres per .trk unit */
#define TRACK_MAX_LINES 16     /* height lines (header dlat[16]) */
#define TRACK_BUMP_STEP 0.2    /* bump profile / grid pitch, m (0x558ed0) */

/* One lateral surface band of a section (runtime record at section +0x3a8 + i·0x18). Index 0
 * and nsurf + 1 are the outer sentinels. Boundary at t: lat0 + dlat·t (the band runs from its own
 * boundary to the next record's). */
typedef struct TrackSurf {
    int kind;          /* surface material 0..15 (FUN_0049d320 of the file code) */
    int wall;          /* 0 none, 1/2 wall (2: faces follow the ground slope) */
    double lat0;       /* boundary at t = 0, m */
    double dlat;       /* boundary change over the section, m */
    double slope;      /* dlat / length */
    double height;     /* wall height, m (sentinels 1e6) */
    int code;          /* raw file code (-1 for sentinels) */
} TrackSurf;

/* Height record s (s = 0..nlines + 1) spans lateral bounds [bound[s], bound[s + 1]]:
 * z = Z0(t) + u·ΔZ(t), u = (lat − bound[s]) / (bound[s + 1] − bound[s]). */
typedef struct TrackHeight {
    double z0[4];      /* Z0 cubic, highest power first */
    double dz0[2];     /* 3·z0[0], 2·z0[1] (Z0' = (dz0[0] t + dz0[1]) t + z0[2]) */
    double dz[4];      /* ΔZ cubic */
    double ddz[2];     /* ΔZ' coefficients (with dz[2]) */
} TrackHeight;

typedef struct TrackSection {
    int type;          /* 1 straight, 2 arc */
    double start;      /* dlong of t = 0, m (float sum of lengths in the original) */
    double length, inv_length;
    double tmax;       /* 1 + 0.05/length: t tolerance of the section searches */
    double cap[3];     /* start plane (nx, ny, d), vertical, normal along the direction */
    double ox, oy;     /* straight: start point at dlat 0; arc: centre */
    double ax, ay;     /* straight: direction / length (t = (p − o)·a); arc: unit radial at start */
    double nx, ny;     /* straight: left unit normal (lat = (p − o)·n); arc: unused */
    double radius;     /* arc */
    double inv_sweep;  /* arc: 1/sweep (signed: > 0 turns left) */
    double angle0;     /* arc: heading at t = 0 (rad) */
    double sweep;      /* arc: signed sweep, rad */
    float length_f;    /* the original's float length (bump profile leaf positions) */
    int nsurf;         /* surface records from the file (array holds nsurf + 2) */
    TrackSurf *surf;   /* owned by the Track */
    TrackHeight height[TRACK_MAX_LINES + 2];
} TrackSection;

typedef struct Track {
    char name[32];
    int nsections, nlines;
    int32_t length_units;     /* header length */
    double length;            /* m, sum of the section lengths (0x6afb04) */
    double line_lat[TRACK_MAX_LINES];         /* m */
    double bound[TRACK_MAX_LINES + 2];        /* lateral bounds B_s (B_0 = −1e24) */
    double inv_width[TRACK_MAX_LINES + 2];    /* 1/(B_s − B_{s−1}) */
    TrackSection *sec;
    TrackSurf *surf_pool;
    double *bump;             /* asphalt bump profile, one value per 0.2 m (0x61d8e8) */
    int nbump;
    /* raw file data kept for the fixed-point geometry (start/grid placement) */
    int32_t *raw_sec;         /* nsections × 13 */
    int32_t *raw_line;        /* nsections × nlines × 8 */
    int32_t dlat_units[TRACK_MAX_LINES];
} Track;

/* Load `tracks/<name>/<name>.dat` → `<name>.trk` from the game root (core/fs). NULL (logged) on
 * a missing or malformed file. */
Track *track_load(const char *name);
/* Parse a .trk image (e.g. from a Library); `name` is informational. */
Track *track_load_mem(const uint8_t *data, size_t size, const char *name);
/* Read grid stall 0 from `tracks/<name>/track.ini` (metres); false when absent/malformed. */
bool track_grid_stall0(const char *name, double *dlong, double *dlat);
/* Grid stall `stall` (0 = pole) from the same section. */
bool track_grid_stall(const char *name, int stall, double *dlong, double *dlat);
void track_free(Track *t);

/* Track length in metres (the dlong period). */
double track_length(const Track *t);

/* World → track (FUN_00461970 + its search FUN_00461ff0): the section whose parameter range
 * holds (x, y) and whose surface bands contain it, else the section with the smallest |lat|.
 * `hint` (in/out, may be NULL) is the original's packed position
 * (surface << 24 | height record << 16 | section); start with 0. */
typedef struct TrackPos {
    int section;
    double x, y;       /* world position (locate: the input point) */
    double t;          /* section parameter 0..tmax */
    double dlong;      /* m from the start/finish line, [0, length) */
    double dlat;       /* m, positive left of the reference line */
    double dir[2];     /* unit track direction at the point */
    double z;          /* surface height without bump */
    double z_bump;     /* surface height with bump (what the car stands on) */
    RV3 normal;        /* surface normal (without bump), table-rsqrt normalised */
    int kind;          /* surface material under the point */
    int surf;          /* surface record index */
    int height_rec;    /* height record index */
} TrackPos;
bool track_locate(const Track *t, double x, double y, int *hint, TrackPos *out);

/* Track → world (FUN_00462a50): the surface point at (dlong, dlat) metres; dlong wraps. */
bool track_point(const Track *t, double dlong, double dlat, int *hint, TrackPos *out);

/* Placement (as FUN_004a1c10 uses FUN_00462a50): world position of (dlong, dlat) metres on the
 * surface (z with bump) and the track heading (rad). track.ini grid positions are dlong/dlat in
 * metres (Daytona stall 0: 4004.30, 9.5). */
bool track_place(const Track *t, double dlong, double dlat, RV3 *pos, double *heading);

/* Bump height (FUN_00461f40) for a surface kind at (dlong, dlat) metres. */
double track_bump(const Track *t, int kind, double dlong, double dlat);

/* ---- road contact (the original's collision broad phase + wheel probes) --------------------
 *
 * The original tests one sphere per wheel, fixed in the chassis frame, against convex groups of
 * height records ("composites": the road between concave kinks, closed by vertical dividers)
 * and against wall solids, and evaluates every plane at the probe centre's (x, y) — not at the
 * wheel centre. A wheel gets at most one contact per group: the plane of least penetration, if
 * no plane of the group separates the sphere. track_probe_offset gives the spheres; the
 * RaceSurface below implements RaceSurface.query_probe with this model. */

/* Probe sphere of a wheel in the chassis frame (FUN_004072f0/FUN_00407cd0, table 0x546b78):
 * front (wr·wb, ±track_f/2, R_tyre − h_cg − 0.00547) radius 0.43, rear (−(1 − wr)·wb, ...)
 * radius 0.46 (0x547208..0x547214). */
void track_probe_offset(const CarSpec *spec, int wheel, RV3 *offset, double *radius);

#define TRACK_MAX_PLANES 128
#define TRACK_MAX_GROUPS 48

/* Plane object types of the broad phase (vtables 0x539908.., FUN_00462f40 output). */
enum {
    TRACK_P_STRIP = 0,   /* tangent plane of a height record (FUN_00465d00) */
    TRACK_P_WALL_L = 1,  /* wall face at its surface record's boundary (FUN_00466090) */
    TRACK_P_WALL_R = 2,  /* wall face at the next record's boundary (FUN_00466520) */
    TRACK_P_WALL_TOP = 3,/* wall top (FUN_00466990) */
    TRACK_P_CAP_START = 4, /* −section start plane (FUN_00464610) */
    TRACK_P_CAP_END = 5, /* next section's start plane (FUN_00464720) */
    TRACK_P_DIVIDER = 6  /* vertical divider at a concave kink (FUN_00465f40); never a contact */
};
#define TRACK_F_NOCONTACT 0x40000000 /* plane kind flag: bounds the solid, never a contact face */
#define TRACK_F_WALLFACE  0x80000000u

typedef struct TrackPlaneRef {
    int type;          /* TRACK_P_* */
    int section;
    int strip;         /* height record (strip / divider / wall top) */
    int surf;          /* surface record (walls) */
    int side;          /* dividers: 0 = upper (left) bound, 1 = lower (right) bound */
    uint32_t kind;     /* walls: kind | flags */
} TrackPlaneRef;

typedef struct TrackGroup {
    bool wall;         /* wall solid (else a road group) */
    int section;       /* walls: the section; road: section of the broad-phase dlong */
    int strip, surf;   /* walls: height record under the wall, surface record */
    double lat_lo, lat_hi;  /* road: divider bounds (±1e24 when open) */
    int first, count;  /* planes[first .. first + count) */
} TrackGroup;

/* The broad-phase result for one car (rebuilt per tick in the original, FUN_00473980). */
typedef struct TrackContactSet {
    int ngroups, nplanes;
    TrackGroup group[TRACK_MAX_GROUPS];
    TrackPlaneRef plane[TRACK_MAX_PLANES];
} TrackContactSet;

/* Broad phase (FUN_00462f40) around a car at dlong with lateral positions lat_a, lat_b (the
 * original passes the committed and current dlat of the chassis; lat_a is 0 for the player in
 * gplsim) and radius (3.3 m for cars). `hint` as track_locate. */
void track_contacts_build(const Track *t, TrackContactSet *set, double dlong, double lat_a,
                          double lat_b, double radius, int hint);

/* Evaluated plane of one group at a point (world, n unit by the table rsqrt). */
typedef struct TrackPlane {
    RV3 n;
    double d;
    uint32_t kind;     /* kind | TRACK_F_* flags */
} TrackPlane;

/* Evaluate all planes of a group at world (x, y) with the car hint (FUN_004649a0/FUN_00464e60 +
 * the plane functions). Returns the plane count (≤ max). */
int track_group_planes(const Track *t, const TrackContactSet *set, int g, double x, double y,
                       int hint, TrackPlane *out, int max);

/* Sphere test against all groups (FUN_00470b90): the contact planes for a probe sphere, in group
 * order, at most one per group. */
int track_probe_contacts(const Track *t, const TrackContactSet *set, RV3 centre, double radius,
                         int hint, RacePlane *out, int max);
/* The same with the planes evaluated at (ex, ey) instead of the sphere centre (the original's
 * corrector stage reuses the planes evaluated at the predictor-stage probe position). */
int track_probe_contacts_at(const Track *t, const TrackContactSet *set, double ex, double ey,
                            RV3 centre, double radius, int hint, RacePlane *out, int max);

/* ---- RaceSurface implementation ---------------------------------------------------------- */

typedef struct TrackSurface {
    const Track *track;
    double radius;          /* broad-phase radius (3.3) */
    double lat_a;           /* see track_contacts_build; NAN = use the current dlat */
    int car_hint;           /* chassis track position hint (pose +0xe4) */
    TrackContactSet set;
    /* statistics */
    long queries, multi;
} TrackSurface;

/* Initialise a surface over `track` (lat_a = 0 as in gplsim). */
void track_surface_init(TrackSurface *ts, const Track *track);
/* The RaceSurface: query/query_multi (tangent plane / probe at the given point, an
 * approximation) and query_probe (the original's wheel probe; the faithful path). */
RaceSurface track_surface(TrackSurface *ts);

/* ---- adapter for race/world (WorldLocateFn) ----------------------------------------------
 * world.h's callback has no car index, so the per-car hints (pose +0xe4) are matched by the
 * nearest previous query position (cars move < 3 m per tick; a fresh slot is used for a point
 * farther than 20 m from all of them). Usage:
 *   TrackLocator loc; track_locator_init(&loc, track);
 *   cfg.locate = track_world_locate; cfg.locate_user = &loc; cfg.track_length = track_length(t); */
#define TRACK_LOCATOR_SLOTS 32
typedef struct TrackLocator {
    const Track *track;
    int n;
    RV3 last[TRACK_LOCATOR_SLOTS];
    int hint[TRACK_LOCATOR_SLOTS];
} TrackLocator;
void track_locator_init(TrackLocator *loc, const Track *track);
/* WorldLocateFn: dlong in [0, length), dlat (m); false when the point is outside every
 * section's surface bands (values are then those of the nearest section). */
bool track_world_locate(void *user, RV3 pos, double *dlong, double *dlat);

/* ---- walls for the collision engine ------------------------------------------------------
 * Every wall solid near (x, y): five planes each (top, start cap, end cap, two faces; outward
 * normals, inside = all n·p + d ≤ 0), evaluated at (x, y). Returns the solid count (≤ max). */
typedef struct TrackWall {
    int section, surf;
    int kind;               /* wall material (9..15) */
    TrackPlane plane[5];    /* top, start cap, end cap, face at surf, face at surf + 1 */
} TrackWall;
int track_query_walls(const Track *t, double x, double y, double radius, int *hint,
                      TrackWall *out, int max);

#endif
