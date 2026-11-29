/* Clean track model (race/track) on the installed Daytona: loading, locate/point round trips,
 * height continuity across sections, surface kinds across the track, bump determinism, road
 * contact through the RaceSurface. Needs GPL_DIR (skipped otherwise). */
#include "test.h"

#include "core/fs.h"
#include "race/track.h"
#include "race/track_collide.h"

#include <string.h>

int main(void)
{
    const char *dir = test_game_dir();
    if (!dir) {
        printf("GPL_DIR not set, skipping\n");
        return TEST_SKIP;
    }
    fs_set_root(dir);
    Track *t = track_load("daytona");
    if (!t) {
        printf("no Daytona track data, skipping\n");
        return TEST_SKIP;
    }
    double L = track_length(t);
    printf("daytona: %d sections, %d height lines, length %.3f m (header %.3f m)\n", t->nsections,
           t->nlines, L, t->length_units * TRACK_UNIT);
    CHECK(t->nsections == 19 && t->nlines == 5);
    CHECK(L > 3900 && L < 4100);                          /* 2.5-mile oval */
    CHECK_NEAR(L, t->length_units * TRACK_UNIT, 1.0);     /* header length agrees */

    /* point -> locate round trip over the lap and the road width */
    int ph = 0, lh = 0;
    double max_dl = 0, max_dt = 0, max_dz = 0;
    for (double dl = 0.5; dl < L; dl += 7.3)
        for (double dt = -15; dt <= 15; dt += 2.5) {
            TrackPos p, q;
            CHECK(track_point(t, dl, dt, &ph, &p));
            track_locate(t, p.x, p.y, &lh, &q);
            double e = fabs(q.dlong - p.dlong);
            if (e > L / 2)
                e = L - e;
            max_dl = fmax(max_dl, e);
            max_dt = fmax(max_dt, fabs(q.dlat - p.dlat));
            max_dz = fmax(max_dz, fabs(q.z - p.z));
        }
    printf("round trip: dlong %.2e m, dlat %.2e m, z %.2e m\n", max_dl, max_dt, max_dz);
    /* arcs: the original's table rsqrt makes lat approximate (up to ~1e-4 relative of the radius)
     * while track_point is exact: a few centimetres at Daytona's banking */
    CHECK(max_dl < 1e-3);
    CHECK(max_dt < 0.06);
    CHECK(max_dz < 0.06);

    /* height continuity across section joins (both sides of every start line) */
    double max_jump = 0;
    for (int s = 0; s < t->nsections; s++) {
        double d = t->sec[s].start;
        for (double dt = -15; dt <= 15; dt += 1.0) {
            TrackPos a, b;
            int h = 0;
            track_point(t, d - 1e-4 < 0 ? d - 1e-4 + L : d - 1e-4, dt, &h, &a);
            h = 0;
            track_point(t, d + 1e-4, dt, &h, &b);
            max_jump = fmax(max_jump, fabs(a.z - b.z));
            CHECK_NEAR(a.x, b.x, 0.01);
            CHECK_NEAR(a.y, b.y, 0.01);
        }
    }
    printf("max height step across section joins: %.2e m\n", max_jump);
    CHECK(max_jump < 0.01);

    /* lateral sweep on the start/finish straight: asphalt in the middle, other kinds outside */
    int h = 0, kinds[40], nk = 0, prev = -1;
    bool asphalt_centre = false;
    for (double dt = -20; dt <= 20; dt += 0.25) {
        TrackPos p;
        track_point(t, 200.0, dt, &h, &p);
        if (fabs(dt) < 5 && p.kind >= 1 && p.kind <= 3)
            asphalt_centre = true;
        if (p.kind != prev && nk < 40)
            kinds[nk++] = p.kind;
        prev = p.kind;
    }
    printf("kinds across dlong 200 m (left to right from dlat −20):");
    for (int i = 0; i < nk; i++)
        printf(" %d", kinds[i]);
    printf("\n");
    CHECK(asphalt_centre);
    CHECK(nk >= 2);

    /* bumps: deterministic and small */
    Track *t2 = track_load("daytona");
    CHECK(t2 && t2->nbump == t->nbump && !memcmp(t2->bump, t->bump, sizeof(double) * (size_t)t->nbump));
    double bmax = 0;
    for (int i = 0; i < t->nbump; i++)
        bmax = fmax(bmax, fabs(t->bump[i]));
    printf("bump profile: %d samples, max |bump| %.4f m\n", t->nbump, bmax);
    CHECK(bmax > 1e-4 && bmax < 0.1);
    CHECK(fabs(track_bump(t, 5, 10.0, 3.0)) <= 0.0088);
    track_free(t2);

    /* road contact through the RaceSurface: a probe at ride height on the grid finds the road */
    TrackSurface ts;
    track_surface_init(&ts, t);
    RaceSurface rs = track_surface(&ts);
    RV3 pos;
    double heading;
    CHECK(track_place(t, 4004.30, 9.5, &pos, &heading));
    RV3 chassis = rv3_add(pos, rv3(0, 0, 0.30));
    for (int w = 0; w < 4; w++) {
        RV3 off;
        double r;
        track_probe_offset(carspec_get(5), w, &off, &r);
        double c = cos(heading), s = sin(heading);
        RaceWheelProbe pr = {w, chassis, chassis,
                             rv3_add(chassis, rv3(c * off.x - s * off.y, s * off.x + c * off.y, off.z)), r};
        RacePlane pl[4];
        int hint = 0;
        int n = rs.query_probe(rs.user, &pr, &hint, pl, 4);
        CHECK(n >= 1);
        if (n >= 1) {
            double hgt = rv3_dot(pl[0].n, pr.centre) + pl[0].d;
            CHECK(hgt > 0.1 && hgt < 0.45);
            CHECK(pl[0].kind >= 1 && pl[0].kind <= 9);
        }
    }
    TrackWall walls[8];
    int hw = 0;
    int nw = track_query_walls(t, pos.x, pos.y, 30.0, &hw, walls, 8);
    printf("walls within 30 m of grid stall 0: %d\n", nw);
    CHECK(nw >= 1);
    for (int i = 0; i < nw; i++) { /* the grid stall is outside every wall solid */
        bool outside = false;
        for (int k = 0; k < 5; k++)
            outside |= rv3_dot(walls[i].plane[k].n, chassis) + walls[i].plane[k].d > 0;
        CHECK(outside);
    }

    /* the same track as collision geometry for race/collide's body spheres */
    TrackCollideGeom cg;
    track_collide_geom_init(&cg, t);
    CollideHull hulls[COLLIDE_QUERY_HULLS];
    int nh = track_collide_geom(&cg, chassis, COLLIDE_QUERY_RADIUS, hulls, COLLIDE_QUERY_HULLS);
    printf("collision hulls at the grid: %d\n", nh);
    CHECK(nh > 0);
    for (int i = 0; i < nh; i++) {
        CHECK(hulls[i].id != 0);
        CHECK(hulls[i].nplanes > 0 && hulls[i].nplanes <= COLLIDE_HULL_PLANES);
    }
    track_free(t);
    return test_failures ? 1 : 0;
}
