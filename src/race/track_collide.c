/* race/track_collide: see track_collide.h. Reuses the clean track model's broad phase and plane
 * evaluation; the material kind and the two plane flags are the same words the original stores in
 * its collision plane objects (0x539908/0x5398f8). */
#include "race/track_collide.h"

#include <string.h>

void track_collide_geom_init(TrackCollideGeom *g, const Track *track)
{
    memset(g, 0, sizeof *g);
    g->track = track;
}

static void add_hull(CollideHull *out, int *n, int max, uint32_t id, const TrackPlane *p, int np)
{
    if (*n >= max || np <= 0)
        return;
    CollideHull *h = &out[(*n)++];
    h->id = id;
    h->nplanes = np > COLLIDE_HULL_PLANES ? COLLIDE_HULL_PLANES : np;
    for (int k = 0; k < h->nplanes; k++) {
        h->plane[k].n = p[k].n;
        h->plane[k].d = p[k].d;
        h->plane[k].kind = p[k].kind;
    }
}

int track_collide_geom(void *user, RV3 centre, double radius, CollideHull *out, int max)
{
    TrackCollideGeom *g = user;
    if (!g || !g->track || !out || max <= 0)
        return 0;
    int n = 0;

    /* Wall solids first: a car that touches a barrier needs its face, not the road under it. */
    TrackWall walls[8];
    int nw = track_query_walls(g->track, centre.x, centre.y, radius, &g->hint, walls,
                               max < 8 ? max : 8);
    for (int i = 0; i < nw && n < max; i++) {
        const TrackWall *w = &walls[i];
        add_hull(out, &n, max, 0x10000000u | ((uint32_t)w->section * 64u + (uint32_t)w->surf),
                 w->plane, 5);
    }
    if (n >= max)
        return n;

    TrackPos pos;
    if (!track_locate(g->track, centre.x, centre.y, &g->hint, &pos))
        return n;
    track_contacts_build(g->track, &g->set, pos.dlong, 0.0, pos.dlat, radius, g->hint);
    for (int k = 0; k < g->set.ngroups && n < max; k++) {
        const TrackGroup *grp = &g->set.group[k];
        if (grp->wall || grp->count <= 0)
            continue;
        TrackPlane planes[COLLIDE_HULL_PLANES];
        int np = track_group_planes(g->track, &g->set, k, centre.x, centre.y, g->hint, planes,
                                    COLLIDE_HULL_PLANES);
        const TrackPlaneRef *first = &g->set.plane[grp->first];
        uint32_t key = (uint32_t)grp->section * 64u + (uint32_t)first->strip * 16u +
                       (uint32_t)first->type;
        add_hull(out, &n, max, 0x20000000u | key, planes, np);
    }
    return n;
}
