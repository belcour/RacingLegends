/* race/track: road contact — the original's collision broad phase over the track (FUN_00462f40,
 * groups built by FUN_004650f0), the composite surfaces and their planes (FUN_004649a0,
 * FUN_00465d00, FUN_00465f40, FUN_00464e60, FUN_00466090, FUN_00466520, FUN_00466990,
 * FUN_00464610, FUN_00464720), the wheel sphere test (FUN_00470b90) and the RaceSurface. */
#include "race/track_internal.h"

#include <math.h>
#include <string.h>

#define BIG 1e24

void track_probe_offset(const CarSpec *spec, int wheel, RV3 *offset, double *radius)
{
    bool front = wheel < 2;
    double side = (wheel & 1) ? -0.5 : 0.5;
    double r_tyre = carspec_tyre_radius(spec, wheel);
    double x = front ? spec->rear_weight * spec->wheelbase
                     : -((1.0 - spec->rear_weight) * spec->wheelbase);
    /* FUN_00407cd0 stores floats; the sphere centre is (float) of each expression */
    *offset = rv3((float)x, (float)(spec->track[front ? 0 : 1] * side),
                  (float)((r_tyre - spec->cg_height) - 0.00547));
    *radius = front ? (double)0.43f : (double)0.46f; /* 0x547208..0x547214 */
}

/* ---- broad phase (FUN_00462f40) --------------------------------------------------------- */

static int add_plane(TrackContactSet *set, int type, int sec, int strip, int surf, int side,
                     uint32_t kind)
{
    if (set->nplanes >= TRACK_MAX_PLANES)
        return -1;
    set->plane[set->nplanes] = (TrackPlaneRef){type, sec, strip, surf, side, kind};
    return set->nplanes++;
}

static double lat_slope(const Track *t, int sec, int s, double tt)
{
    const TrackHeight *h = &t->sec[sec].height[s];
    return -(((h->dz[0] * tt + h->dz[1]) * tt + h->dz[2]) * tt + h->dz[3]) * t->inv_width[s + 1];
}

static void open_group(TrackContactSet *set, bool wall, int sec)
{
    if (set->ngroups >= TRACK_MAX_GROUPS)
        return;
    TrackGroup *g = &set->group[set->ngroups++];
    memset(g, 0, sizeof *g);
    g->wall = wall;
    g->section = sec;
    g->lat_lo = -BIG;
    g->lat_hi = BIG;
    g->first = set->nplanes;
}

static void close_group(TrackContactSet *set)
{
    if (set->ngroups > 0) {
        TrackGroup *g = &set->group[set->ngroups - 1];
        g->count = set->nplanes - g->first;
    }
}

void track_contacts_build(const Track *t, TrackContactSet *set, double dlong, double lat_a,
                          double lat_b, double radius, int hint)
{
    set->ngroups = 0;
    set->nplanes = 0;
    uint32_t h = (uint32_t)hint;
    int sec = (int)(h & 0xffff), hs = (int)((h >> 16) & 0xff), ss = (int)(h >> 24);
    int n = t->nsections;
    if (sec == 0xffff)
        sec = n - 1;
    double tc = 0, k = 1.0;
    int last = 0;
    for (int guard = 0; guard < 2 * n + 4; guard++) {
        sec = trk_wrap_section(t, sec);
        while (dlong < t->sec[sec].start && sec > 0)
            sec--;
        while (sec < n - 1 && t->sec[sec + 1].start <= dlong)
            sec++;
        const TrackSection *S = &t->sec[sec];
        tc = (dlong - S->start) * S->inv_length;
        k = 1.0;
        if (S->type == 2) {
            double mid = S->inv_sweep >= 0 ? (lat_b + lat_a) * 0.5 : (lat_b + lat_a) * -0.5;
            double den = (S->radius - mid) - radius;
            k = den <= 0.1 ? 10.0 : S->radius / den;
        }
        int flag;
        if (tc < 0) {
            sec--;
            flag = 2;
        } else if (tc <= S->tmax) {
            break;
        } else {
            sec++;
            flag = 1;
        }
        if ((flag | last) == 3)
            break;
        last = flag;
    }
    sec = trk_wrap_section(t, sec);
    double lo = (lat_a <= lat_b ? lat_a : lat_b) - radius;
    double hi = (lat_a <= lat_b ? lat_b : lat_a) + radius;
    int s_lo = trk_height_walk(t, hs + 1, lo);
    int s_hi = trk_height_walk(t, hs + 1, hi);

    /* sections at dlong ∓ k·r for the convexity test */
    int sec0 = sec, sec1 = sec;
    double d0 = dlong - k * radius;
    if (d0 < 0) {
        d0 += t->length;
        sec0 = n - 1;
    }
    while (sec0 >= 0 && !(t->sec[sec0].start <= d0))
        sec0--;
    if (sec0 < 0)
        sec0 = 0; /* the original indexes section −1 here (never for in-range input) */
    double d1 = dlong + k * radius, d1w = d1;
    if (d1w >= t->length) {
        d1w -= t->length;
        sec1 = 0;
    }
    while (sec1 < n && !(d1w <= t->sec[sec1].start + t->sec[sec1].length))
        sec1++;
    if (sec1 >= n)
        sec1 = 0;
    int secs[3] = {sec0, sec1, sec};
    double ts[3] = {(d0 - t->sec[sec0].start) * t->sec[sec0].inv_length,
                    (d1w - t->sec[sec1].start) * t->sec[sec1].inv_length, tc};
    double prev[3] = {-BIG, -BIG, -BIG};

    /* road groups: convex runs of height records */
    if (s_lo <= s_hi) {
        open_group(set, false, sec);
        int in_group = 0;
        for (int s = s_lo; s <= s_hi; s++) {
            add_plane(set, TRACK_P_STRIP, sec, s, 0, 0, 0);
            in_group++;
            int j = 0;
            for (; j < 3; j++) {
                double sl = lat_slope(t, secs[j], s, ts[j]);
                if (in_group > 1 && sl - prev[j] < -1e-05)
                    break;
                prev[j] = sl;
            }
            if (in_group > 1 && j < 3) {
                for (int m = 0; m < 3; m++)
                    prev[m] = lat_slope(t, secs[m], s, ts[m]);
                /* the strip just added becomes the upper divider of this group ... */
                TrackPlaneRef *p = &set->plane[set->nplanes - 1];
                *p = (TrackPlaneRef){TRACK_P_DIVIDER, sec, s, 0, 0, TRACK_F_NOCONTACT};
                set->group[set->ngroups - 1].lat_hi = t->bound[s];
                close_group(set);
                /* ... and a new group starts with the lower divider and the strip */
                open_group(set, false, sec);
                set->group[set->ngroups - 1].lat_lo = t->bound[s];
                add_plane(set, TRACK_P_DIVIDER, sec, s, 0, 1, TRACK_F_NOCONTACT);
                add_plane(set, TRACK_P_STRIP, sec, s, 0, 0, 0);
                in_group = 2;
            }
        }
        close_group(set);
    }

    /* walls: sections [sec0, first section starting after dlong + k·r) */
    int send = sec;
    double d1b = d1;
    if (d1b >= t->length) {
        d1b -= t->length;
        send = 0;
    }
    while (send < n && !(d1b <= t->sec[send].start))
        send++;
    if (send >= n)
        send = 0;
    int w = sec0;
    for (int guard = 0; guard < n && w != send; guard++) {
        const TrackSection *S = &t->sec[w];
        double tt = w < sec ? 1.0 : w > sec ? 0.0 : tc;
        int r_lo = trk_surf_walk(S, ss + 1, tt, lo);
        int r_hi = trk_surf_walk(S, ss + 1, tt, hi);
        for (int i = r_lo; i <= r_hi; i++) {
            const TrackSurf *f = &S->surf[i];
            if (f->wall == 0 || i + 1 > S->nsurf + 1)
                continue;
            double b = tt * f->dlat + f->lat0;
            int strip = s_hi;
            while (strip >= s_lo && !(t->bound[strip] <= b))
                strip--;
            if (set->ngroups >= TRACK_MAX_GROUPS || set->nplanes + 5 > TRACK_MAX_PLANES)
                break;
            open_group(set, true, w);
            TrackGroup *g = &set->group[set->ngroups - 1];
            g->strip = strip < 0 ? 0 : strip;
            g->surf = i;
            uint32_t kind = (uint32_t)f->kind;
            add_plane(set, TRACK_P_WALL_TOP, w, g->strip, i, 0, kind | TRACK_F_WALLFACE);
            add_plane(set, TRACK_P_CAP_START, w, g->strip, i, 0, kind);
            add_plane(set, TRACK_P_CAP_END, w, g->strip, i, 0, kind);
            add_plane(set, TRACK_P_WALL_L, w, g->strip, i, 0, kind | TRACK_F_WALLFACE);
            add_plane(set, TRACK_P_WALL_R, w, g->strip, i + 1, 0, kind | TRACK_F_WALLFACE);
            close_group(set);
        }
        w = (w + 1 >= n) ? 0 : w + 1;
    }
}

/* ---- composite evaluation ---------------------------------------------------------------- */

/* Road composite at (x, y) (FUN_004649a0). */
typedef struct RoadEval {
    int sec;
    double t, lat, dir[2], bump;
    int kind;
} RoadEval;

static void road_eval(const Track *t, const TrackGroup *g, double x, double y, int hint,
                      RoadEval *e)
{
    int s = (int)((uint32_t)hint & 0xffff);
    int last = 0;
    for (int guard = 0; guard < 2 * t->nsections + 4; guard++) {
        s = trk_wrap_section(t, s);
        const TrackSection *S = &t->sec[s];
        trk_section_coords(S, x, y, &e->t, &e->lat, e->dir);
        int flag;
        if (e->t < 0) {
            s--;
            flag = 2;
        } else if (e->t <= S->tmax) {
            break;
        } else {
            s++;
            flag = 1;
        }
        if ((flag | last) == 3)
            break; /* quirk: the section index is the one after the last tested */
        last = flag;
    }
    e->sec = trk_wrap_section(t, s);
    const TrackSection *S = &t->sec[e->sec];
    double lc = e->lat;
    if (lc <= g->lat_lo)
        lc = g->lat_lo - -0.001;
    if (g->lat_hi <= lc)
        lc = g->lat_hi - 0.001;
    int ss = (int)((uint32_t)hint >> 24);
    if (ss > S->nsurf)
        ss = S->nsurf;
    int j = trk_surf_walk(S, ss + 1, e->t, lc);
    e->kind = S->surf[j].kind;
    double dl = S->length * e->t + S->start;
    if (dl < 0)
        dl = 0;
    else if (dl > t->length)
        dl = t->length;
    e->bump = track_bump(t, e->kind, dl, lc);
}

/* Point on a surface boundary b at parameter t of section S along direction dir. */
static void boundary_point(const TrackSection *S, double b, double tt, const double dir[2],
                           double *px, double *py, double *r)
{
    if (S->type == 1) {
        *px = S->nx * b + S->length * tt * dir[0] + S->ox;
        *py = S->ny * b + S->length * tt * dir[1] + S->oy;
        *r = 1.0;
    } else if (S->type == 2) {
        if (S->inv_sweep >= 0) {
            *r = S->radius - b;
            *px = *r * dir[1] + S->ox;
            *py = S->oy - *r * dir[0];
        } else {
            *r = S->radius + b;
            *px = S->ox - *r * dir[1];
            *py = *r * dir[0] + S->oy;
        }
    } else {
        *px = *py = 0;
        *r = 1.0;
    }
}

static TrackPlane strip_plane(const Track *t, const RoadEval *e, int s, double x, double y)
{
    double z, gs, gl;
    trk_height(t, &t->sec[e->sec], s, e->t, e->lat, true, &z, &gs, &gl);
    TrackPlane p;
    p.n = trk_normal(gs, gl, e->dir);
    p.d = -(p.n.z * (z + e->bump) + y * p.n.y + x * p.n.x);
    p.kind = (uint32_t)e->kind;
    return p;
}

static TrackPlane divider_plane(const Track *t, const RoadEval *e, int s, int side)
{
    const TrackSection *S = &t->sec[e->sec];
    double px, py, r;
    boundary_point(S, t->bound[s], e->t, e->dir, &px, &py, &r);
    double dx = e->dir[0], dy = e->dir[1];
    TrackPlane p;
    double d = px * dy - py * dx;
    if (side == 0) {
        p.n = rv3(-dy, dx, 0);
        p.d = d;
    } else {
        p.n = rv3(dy, -dx, 0);
        p.d = -d;
    }
    p.kind = TRACK_F_NOCONTACT;
    return p;
}

/* Wall composite at (x, y) (FUN_00464e60): t (straight: unclamped), direction. */
static void wall_eval(const Track *t, int sec, double x, double y, double *tt, double dir[2])
{
    const TrackSection *S = &t->sec[sec];
    if (S->type == 1) {
        *tt = (x - S->ox) * S->ax + (y - S->oy) * S->ay;
        dir[0] = S->ny;
        dir[1] = -S->nx;
    } else if (S->type == 2) {
        double dx = x - S->ox, dy = y - S->oy;
        double v = atan2(dy * S->ax - dx * S->ay, dx * S->ax + dy * S->ay) * S->inv_sweep;
        if (v < 0)
            v = 0;
        if (v > 1)
            v = 1;
        *tt = v;
        double a = S->sweep * v + S->angle0;
        dir[0] = cos(a);
        dir[1] = sin(a);
    } else {
        *tt = 0;
        dir[0] = 1;
        dir[1] = 0;
    }
}

/* Faces of a wall band (FUN_00466090 for `right` = false at record i, FUN_00466520 for
 * `right` = true at record i + 1; the slope-following variant when record i's wall type is 2). */
static TrackPlane wall_face(const Track *t, int sec, int strip, int i, bool right, double tt,
                            const double dir[2], uint32_t kind)
{
    const TrackSection *S = &t->sec[sec];
    const TrackSurf *f = &S->surf[right ? i + 1 : i];
    bool tilted = S->surf[i].wall == 2;
    double b = f->dlat * tt + f->lat0, sl = f->slope;
    double dx = dir[0], dy = dir[1];
    double px, py, r;
    boundary_point(S, b, tt, dir, &px, &py, &r);
    double a1, a2; /* FUN_00466090: local_1c, local_14; FUN_00466520: fVar11, local_1c */
    if (S->type == 1) {
        a1 = dx * sl + dy;
        a2 = dx - dy * sl;
    } else if (S->type == 2 && r > 0) {
        a1 = dx * sl + r * dy;
        a2 = r * dx - dy * sl;
    } else {
        a1 = dy;
        a2 = dx;
    }
    TrackPlane p;
    p.kind = kind;
    if (tilted) {
        double z, gs, gl;
        trk_height(t, S, strip, tt, b, false, &z, &gs, &gl);
        RV3 n;
        if (!right)
            n = rv3(a1, -a2, (gl * dx + gs * dy) * a2 - (gs * dx - gl * dy) * a1);
        else
            n = rv3(-a1, a2, (gs * dx - gl * dy) * a1 - (gl * dx + gs * dy) * a2);
        double k = track_rsqrt(n.z * n.z + n.y * n.y + n.x * n.x);
        p.n = rv3_scale(n, k);
        p.d = -(py * p.n.y + px * p.n.x + z * p.n.z);
    } else {
        RV3 n = right ? rv3(-a1, a2, 0) : rv3(a1, -a2, 0);
        double k = track_rsqrt(a2 * a2 + a1 * a1);
        p.n = rv3_scale(n, k);
        p.d = -(py * p.n.y + px * p.n.x);
    }
    return p;
}

/* Wall top (FUN_00466990). */
static TrackPlane wall_top(const Track *t, int sec, int strip, int i, double tt, const double dir[2],
                           uint32_t kind)
{
    const TrackSection *S = &t->sec[sec];
    const TrackSurf *f = &S->surf[i];
    TrackPlane p;
    p.kind = kind;
    if (f->kind == 0) {
        p.n = rv3(0, 0, 1);
        p.d = -f->height;
        return p;
    }
    double b = f->dlat * tt + f->lat0, px, py, r;
    boundary_point(S, b, tt, dir, &px, &py, &r);
    double z, gs, gl;
    trk_height(t, S, strip, tt, b, false, &z, &gs, &gl);
    if (f->wall != 2)
        gl = 0.0;
    RV3 n = rv3(gs * dir[0] - gl * dir[1], gs * dir[1] + gl * dir[0], 1.0);
    double k = track_rsqrt(n.y * n.y + n.x * n.x + 1.0);
    p.n = rv3_scale(n, k);
    p.d = -(p.n.z * z + py * p.n.y + px * p.n.x + f->height);
    return p;
}

int track_group_planes(const Track *t, const TrackContactSet *set, int gi, double x, double y,
                       int hint, TrackPlane *out, int max)
{
    const TrackGroup *g = &set->group[gi];
    int n = 0;
    if (!g->wall) {
        RoadEval e;
        road_eval(t, g, x, y, hint, &e);
        for (int k = 0; k < g->count && n < max; k++) {
            const TrackPlaneRef *r = &set->plane[g->first + k];
            out[n++] = r->type == TRACK_P_DIVIDER ? divider_plane(t, &e, r->strip, r->side)
                                                   : strip_plane(t, &e, r->strip, x, y);
        }
        return n;
    }
    double tt, dir[2];
    wall_eval(t, g->section, x, y, &tt, dir);
    for (int k = 0; k < g->count && n < max; k++) {
        const TrackPlaneRef *r = &set->plane[g->first + k];
        const TrackSection *S = &t->sec[g->section];
        TrackPlane p;
        switch (r->type) {
        case TRACK_P_WALL_TOP:
            p = wall_top(t, g->section, g->strip, g->surf, tt, dir, r->kind);
            break;
        case TRACK_P_CAP_START:
            p.n = rv3(-S->cap[0], -S->cap[1], 0);
            p.d = -S->cap[2];
            p.kind = r->kind;
            break;
        case TRACK_P_CAP_END: {
            const TrackSection *N = &t->sec[trk_wrap_section(t, g->section + 1)];
            p.n = rv3(N->cap[0], N->cap[1], 0);
            p.d = N->cap[2];
            p.kind = r->kind;
            break;
        }
        case TRACK_P_WALL_L:
            p = wall_face(t, g->section, g->strip, g->surf, false, tt, dir, r->kind);
            break;
        default:
            p = wall_face(t, g->section, g->strip, g->surf, true, tt, dir, r->kind);
            break;
        }
        out[n++] = p;
    }
    return n;
}

/* ---- sphere test (FUN_00470b90, the branch without a cached wall face) -------------------- */

int track_probe_contacts(const Track *t, const TrackContactSet *set, RV3 c, double radius,
                         int hint, RacePlane *out, int max)
{
    return track_probe_contacts_at(t, set, c.x, c.y, c, radius, hint, out, max);
}

int track_probe_contacts_at(const Track *t, const TrackContactSet *set, double ex, double ey,
                            RV3 c, double radius, int hint, RacePlane *out, int max)
{
    int n = 0;
    TrackPlane pl[TRACK_MAX_PLANES];
    /* the collision system's pair list holds the groups in reverse broad-phase order */
    for (int g = set->ngroups - 1; g >= 0 && n < max; g--) {
        int np = track_group_planes(t, set, g, ex, ey, hint, pl, TRACK_MAX_PLANES);
        double best = -1e9;
        int bi = -1;
        bool separated = false;
        for (int k = 0; k < np; k++) {
            double dist = rv3_dot(pl[k].n, c) + pl[k].d - radius;
            if (dist > 0) {
                separated = true;
                break;
            }
            if (best < dist && !(pl[k].kind & TRACK_F_NOCONTACT)) {
                best = dist;
                bi = k;
            }
        }
        if (separated || bi < 0)
            continue;
        out[n].n = pl[bi].n;
        out[n].d = pl[bi].d;
        out[n].kind = (int)(pl[bi].kind & 0x3fffffffu);
        n++;
    }
    return n;
}

/* ---- RaceSurface ------------------------------------------------------------------------ */

void track_surface_init(TrackSurface *ts, const Track *track)
{
    memset(ts, 0, sizeof *ts);
    ts->track = track;
    ts->radius = (double)3.3f; /* 0x40533333 */
    ts->lat_a = 0.0;
}

/* Tangent plane of the surface under p (with bump): a plain lookup for placement and tools. */
static bool ts_query(void *user, RV3 p, int *hint, RacePlane *out)
{
    TrackSurface *ts = user;
    TrackPos pos;
    track_locate(ts->track, p.x, p.y, hint, &pos);
    out->n = pos.normal;
    out->d = -(pos.normal.z * pos.z_bump + p.y * pos.normal.y + p.x * pos.normal.x);
    out->kind = pos.kind;
    return true;
}

static int probe_at(TrackSurface *ts, RV3 chassis, RV3 centre, double radius, int *hint,
                    RacePlane *out, int max)
{
    TrackPos pos;
    int h = hint ? *hint : ts->car_hint;
    track_locate(ts->track, chassis.x, chassis.y, &h, &pos);
    if (hint)
        *hint = h;
    ts->car_hint = h;
    double lat_a = isnan(ts->lat_a) ? pos.dlat : ts->lat_a;
    track_contacts_build(ts->track, &ts->set, pos.dlong, lat_a, pos.dlat, ts->radius, h);
    int n = track_probe_contacts(ts->track, &ts->set, centre, radius, h, out, max);
    ts->queries++;
    if (n > 1)
        ts->multi++;
    return n;
}

/* Without the chassis pose: probe a sphere at the wheel centre itself (an approximation). */
static int ts_query_multi(void *user, RV3 p, int *hint, RacePlane *out, int max)
{
    return probe_at(user, p, p, 0.45, hint, out, max);
}

static int ts_query_probe(void *user, const RaceWheelProbe *probe, int *hint, RacePlane *out,
                          int max)
{
    return probe_at(user, probe->chassis_pos, probe->centre, probe->radius, hint, out, max);
}

RaceSurface track_surface(TrackSurface *ts)
{
    RaceSurface s;
    s.query = ts_query;
    s.user = ts;
    s.query_multi = ts_query_multi;
    s.query_probe = ts_query_probe;
    return s;
}

/* ---- walls for the collision engine ------------------------------------------------------ */

int track_query_walls(const Track *t, double x, double y, double radius, int *hint,
                      TrackWall *out, int max)
{
    TrackPos pos;
    int h = hint ? *hint : 0;
    track_locate(t, x, y, &h, &pos);
    if (hint)
        *hint = h;
    static const TrackContactSet zero;
    TrackContactSet set = zero;
    track_contacts_build(t, &set, pos.dlong, pos.dlat, pos.dlat, radius, h);
    int n = 0;
    for (int g = 0; g < set.ngroups && n < max; g++) {
        if (!set.group[g].wall)
            continue;
        TrackWall *w = &out[n++];
        w->section = set.group[g].section;
        w->surf = set.group[g].surf;
        w->kind = t->sec[w->section].surf[w->surf].kind;
        track_group_planes(t, &set, g, x, y, h, w->plane, 5);
    }
    return n;
}

/* ---- race/world adapter ------------------------------------------------------------------- */

void track_locator_init(TrackLocator *loc, const Track *track)
{
    memset(loc, 0, sizeof *loc);
    loc->track = track;
}

bool track_world_locate(void *user, RV3 pos, double *dlong, double *dlat)
{
    TrackLocator *loc = user;
    int best = -1;
    double bd = 400.0; /* 20 m squared */
    for (int i = 0; i < loc->n; i++) {
        double dx = pos.x - loc->last[i].x, dy = pos.y - loc->last[i].y;
        double d = dx * dx + dy * dy;
        if (d < bd) {
            bd = d;
            best = i;
        }
    }
    if (best < 0) {
        best = loc->n < TRACK_LOCATOR_SLOTS ? loc->n++ : TRACK_LOCATOR_SLOTS - 1;
        loc->hint[best] = 0;
    }
    loc->last[best] = pos;
    TrackPos p;
    bool ok = track_locate(loc->track, pos.x, pos.y, &loc->hint[best], &p);
    *dlong = p.dlong;
    if (*dlong >= loc->track->length)
        *dlong -= loc->track->length;
    if (*dlong < 0)
        *dlong += loc->track->length;
    *dlat = p.dlat;
    return ok;
}
