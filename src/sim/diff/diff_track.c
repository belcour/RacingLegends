/* gplsim diff track: the clean track model (race/track) against the translated original.
 *
 *   gplsim --root GPLDIR diff track [points] [ticks] [verbose]
 *
 * 1. Pure functions on `points` random positions over Daytona (dlong uniform over the lap,
 *    dlat uniform in [−25, 25] m): FUN_00462a50 (track → world: x, y, z, z+bump, normal,
 *    direction, kind) against track_point, then FUN_00461970 (world → track) at that world point
 *    against track_locate (dlong, dlat, z, z+bump, normal, kind).
 * 2. Road contact: the original Lotus is driven by a script (as diff car); every wheel/surface
 *    contact the collision system hands to FUN_004708e0 (hooked through vtable slot 0x539ba4) is
 *    recorded together with the chassis pose and the pose's track position (+0xd0, +0x40, +0xd4,
 *    +0xe4). For each wheel and stage the clean model rebuilds the broad phase from the same
 *    pose values (track_contacts_build) and runs the sphere test (track_probe_contacts_at, planes
 *    evaluated at the predictor-stage probe like the original) and the contact lists are compared:
 *    count, kind, normal, plane offset, and the height of the wheel probe above the plane. */
#include "diff/diff.h"
#include "ghidra.h"
#include "gmem.h"
#include "psys.h"
#include "sim_gen.c.protos.h"
#include "race/track.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define COLL ((void *)0x6cc098)
#define STATE ((float *)0x78ac80)
#define CTRL_VALUE 0x76b2d8u
#define CTRL_ANALOG 0x76c798u
#define BG_TRACKER 0x6bbc40u
#define POSE 0x6bbc8cu
#define HANDLER_SLOT 0x539ba4u

static int skip_texture(void *t, void *f) { (void)t; (void)f; return 1; }
static int texture_size(void *t) { (void)t; return 1; }

static bool orig_track(void)
{
    *(uint32_t *)0x866dc0 = (uint32_t)(uintptr_t)skip_texture;
    *(uint32_t *)0x867630 = (uint32_t)(uintptr_t)skip_texture;
    *(uint32_t *)0x866dd0 = (uint32_t)(uintptr_t)texture_size;
    *(uint32_t *)0x86a098 = (uint32_t)(uintptr_t)texture_size;
    diff_boot();
    rndSeed(0x2545f491);
    psys_set_dir("tracks/daytona");
    psys_add_library("tracks/daytona/daytona.dat");
    if (!FUN_0045f5c0("daytona.trk") || !FUN_004c9990((undefined4 *)0x78aeb4, "daytona.3do"))
        return false;
    FUN_004650d0((uint *)(uintptr_t)*(uint32_t *)(*(uint32_t *)0x78aeb4 + 0xe * 4));
    return true;
}

static void *orig_car(void)
{
    FUN_0046b6d0();
    *(uint8_t *)0x6cb4f8 = 1;
    *(int32_t *)(0x6cb4fc + 0x70) = 3;
    *(int32_t *)(0x6cb4fc + 0x6c) = 5;
    *(int16_t *)0x5fcb5a = 0;
    *(uint32_t *)0x5fd4f0 = (uint32_t)(uintptr_t)gmem_alloc(256);
    void *car = FUN_0046b990(0);
    FUN_0046dc50(car, 5, 0);
    FUN_004889c0((void *)0x775408, gh_u2f(5u), 3);
    FUN_004889c0((void *)0x775120, gh_u2f(5u), 3);
    if (!FUN_004a12e0())
        return NULL;
    FUN_0046b9b0((int)car);
    FUN_004a1ac0();
    FUN_004a1ae0();
    FUN_004a1be0();
    FUN_004a1c10(4004.30f, 9.5f);
    ((int32_t *)car)[0x119] = 0;
    FUN_004a10e0(0);
    *(int32_t *)(FUN_00456500(0) + 900) = 5;
    for (int i = 0; i < 20; i++) {
        FUN_00498ca0((void *)(uintptr_t)(BG_TRACKER + i * 0x29c));
        *(int32_t *)(BG_TRACKER + i * 0x29c + 0x1e8) = i;
    }
    FUN_00407e50(0, 5, BG_TRACKER + 0x4c);
    FUN_00472bb0(COLL);
    FUN_0046bc90((int)(uintptr_t)car);
    *(int32_t *)0x5fca4c = 3;
    *(int32_t *)0x5fca54 = 3;
    *(uint32_t *)(0x5fcc13u + 0xc) = (uint32_t)(uintptr_t)car;
    for (int ch = 0; ch < 0x30; ch++)
        *(int32_t *)(CTRL_ANALOG + ch * 0x1d) = 1;
    return car;
}

/* ---- 1. pure functions ------------------------------------------------------------------- */

static uint32_t g_rand = 12345;
static double urand(void)
{
    g_rand = g_rand * 1664525u + 1013904223u;
    return (g_rand >> 8) * (1.0 / 16777216.0);
}

static int diff_pure(const Track *t, long npoints, int verbose)
{
    enum { P_X, P_Y, P_Z, P_ZB, P_N, P_DIR, P_KIND, L_DLONG, L_DLAT, L_Z, L_ZB, L_N, L_KIND, L_INSIDE,
           NST };
    DiffStat st[NST] = {
        {"point x", 0, 0, 2e-3, 0, 0},       {"point y", 0, 0, 2e-3, 0, 0},
        {"point z", 0, 0, 2e-4, 0, 0},       {"point z+bump", 0, 0, 2e-4, 0, 0},
        {"point normal", 0, 0, 1e-4, 0, 0},  {"point direction", 0, 0, 2e-5, 0, 0},
        {"point kind (mismatch)", 0, 0, 0, 0, 0},
        {"locate dlong", 0, 0, 2e-3, 0, 0},  {"locate dlat", 0, 0, 2e-3, 0, 0},
        {"locate z", 0, 0, 2e-4, 0, 0},      {"locate z+bump", 0, 0, 0.02, 0, 0},
        {"locate normal", 0, 0, 2e-5, 0, 0}, {"locate kind (mismatch)", 0, 0, 0, 0, 0},
        {"locate section (mism.)", 0, 0, 0, 0, 0}};
    double L = (double)*(float *)0x6afb04;
    printf("track length: original %.4f m, clean %.4f m (%d sections, %d lines)\n", L,
           track_length(t), t->nsections, t->nlines);
    {   /* bump profile 0x61d8e8, count 0x6b0b14 */
        int on = *(int32_t *)0x6b0b14, bad = 0, first = -1;
        double mx = 0;
        const float *ob = (const float *)0x61d8e8;
        for (int i = 0; i < on && i < t->nbump; i++) {
            double d = fabs(ob[i] - t->bump[i]);
            if (d > 1e-7) {
                bad++;
                if (first < 0)
                    first = i;
            }
            mx = fmax(mx, d);
        }
        printf("bump profile: original %d samples, clean %d; %d differ (> 1e-7 m), first %d, max %.3g m\n",
               on, t->nbump - 1, bad, first, mx);
        if (verbose > 2 && first >= 0)
            for (int i = first - 2; i < first + 6; i++)
                printf("   bump[%d] %.9g / %.9g\n", i, ob[i], t->bump[i]);
    }
    int ohint = 0, chint = 0, lohint = 0, lchint = 0;
    long kind_p = 0, kind_l = 0, sec_l = 0, zflip = 0;
    for (long i = 0; i < npoints; i++) {
        float dl = (float)(urand() * L), dt = (float)(urand() * 50.0 - 25.0);
        float o[10] = {0};
        ohint = (int)FUN_00462a50(&o[0], &o[1], &o[2], &o[3], &o[4], &o[5], &o[6], &o[7], &o[8], &o[9],
                                  dl, dt, (uint)ohint);
        TrackPos p;
        track_point(t, dl, dt, &chint, &p);
        diff_stat_add(&st[P_X], i, o[0], p.x);
        diff_stat_add(&st[P_Y], i, o[1], p.y);
        diff_stat_add(&st[P_Z], i, o[2], p.z);
        diff_stat_add(&st[P_ZB], i, o[3], p.z_bump);
        double dn = fmax(fabs(o[4] - p.normal.x), fmax(fabs(o[5] - p.normal.y), fabs(o[6] - p.normal.z)));
        diff_stat_add(&st[P_N], i, 0, dn);
        diff_stat_add(&st[P_DIR], i, 0, fmax(fabs(o[7] - p.dir[0]), fabs(o[8] - p.dir[1])));
        bool km = (int)o[9] != p.kind;
        kind_p += km;
        diff_stat_add(&st[P_KIND], i, 0, km);
        if (verbose && km && kind_p < 10)
            printf("   point kind case %ld: dlong %.3f dlat %.3f orig %d clean %d\n", i, dl, dt,
                   (int)o[9], p.kind);

        /* world -> track at the original's world point */
        float q[12] = {0};
        lohint = (int)FUN_00461970(&q[0], &q[1], &q[2], &q[3], &q[4], &q[5], &q[6], &q[7], &q[8], &q[9],
                                   &q[10], &q[11], o[0], o[1], gh_f2u(o[2]), gh_u2f((uint32_t)lohint));
        TrackPos lp;
        track_locate(t, o[0], o[1], &lchint, &lp);
        double ddl = q[0] - lp.dlong;
        if (ddl > L / 2)
            ddl -= L;
        if (ddl < -L / 2)
            ddl += L;
        diff_stat_add(&st[L_DLONG], i, 0, ddl);
        diff_stat_add(&st[L_DLAT], i, q[1], lp.dlat);
        if (verbose > 2 && (fabs(q[1] - lp.dlat) > 2e-3 || fabs(o[3] - o[2] - (p.z_bump - p.z)) > 1e-4))
            printf("   case %ld sec %d type %d kind %d dlong %.4f dlat %.4f: locate dlat %.5f/%.5f  "
                   "bump %.6f/%.6f\n", i, lp.section, t->sec[lp.section].type, p.kind, dl, dt, q[1],
                   lp.dlat, o[3] - o[2], p.z_bump - p.z);
        diff_stat_add(&st[L_Z], i, q[4], lp.z);
        diff_stat_add(&st[L_ZB], i, q[5], lp.z_bump);
        zflip += fabs(q[5] - lp.z_bump) > 1e-4;
        dn = fmax(fabs(q[6] - lp.normal.x), fmax(fabs(q[7] - lp.normal.y), fabs(q[8] - lp.normal.z)));
        diff_stat_add(&st[L_N], i, 0, dn);
        km = (int)q[11] != lp.kind;
        kind_l += km;
        diff_stat_add(&st[L_KIND], i, 0, km);
        bool sm = (lohint & 0xffff) != (lchint & 0xffff);
        sec_l += sm;
        diff_stat_add(&st[L_INSIDE], i, 0, sm);
    }
    printf("pure functions, %ld random points (dlat −25..25 m): kind mismatches point %ld, locate %ld, "
           "section mismatches %ld, locate z+bump off by > 0.1 mm %ld (bump sample flips at x.5 "
           "boundaries of round(dlong·5) / round(dlat·5))\n", npoints, kind_p, kind_l, sec_l, zflip);
    return diff_stat_report(st, NST);
}

/* ---- 2. road contact during a car run ------------------------------------------------------ */

#define MAXC 16
typedef struct Contact {
    int wheel, kind;
    double n[3], d;
} Contact;

typedef struct StageRec {
    int n;
    Contact c[MAXC];
    double pos[3], q[4];        /* chassis pose at the stage */
    double dlong, lat_a, lat_b;
    int hint;
} StageRec;

static StageRec *g_stage;
void FUN_004708e0(void *this, float param_1, int *param_2, undefined4 param_3, undefined4 param_4,
                  float *param_5);

static void contact_hook(void *this, float param_1, int *param_2, undefined4 param_3,
                         undefined4 param_4, float *param_5)
{
    if (g_stage && (param_2[1] & 0x40000000) == 0 && g_stage->n < MAXC) {
        int wheel = *(int *)((int)this + 0x29);
        uint32_t pair = gh_f2u(param_1);
        int *plane = (int *)GH_TB(GCALL(*(code **)(*param_2 + 0xc))((int)(param_2),
                                                                    *(undefined4 *)GPTR(pair + 4)));
        if (wheel >= 0 && wheel < 4) {
            Contact *c = &g_stage->c[g_stage->n++];
            c->wheel = wheel;
            c->kind = param_2[1] & 0x3fffffff;
            for (int k = 0; k < 3; k++)
                c->n[k] = gh_u2f((uint32_t)plane[k]);
            c->d = gh_u2f((uint32_t)plane[3]);
        }
    }
    FUN_004708e0(this, param_1, param_2, param_3, param_4, param_5);
}

static void snap_pose(StageRec *s)
{
    for (int k = 0; k < 3; k++)
        s->pos[k] = STATE[2 * k];
    for (int k = 0; k < 4; k++)
        s->q[k] = STATE[6 + k];
    s->dlong = *(float *)(POSE + 0xd0);
    s->lat_a = *(float *)(POSE + 0x40);
    s->lat_b = *(float *)(POSE + 0xd4);
    s->hint = *(int32_t *)(POSE + 0xe4);
}

static RV3 quat_rotate(const double q[4], RV3 v)
{
    double x = q[0], y = q[1], z = q[2], w = q[3];
    RM3 m = {{{1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)},
              {2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)},
              {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}}};
    return rm3_mul_v(&m, v);
}

/* Script: launch, upshifts, steering towards the infield and onto the grass, braking. */
static void script(int tick)
{
    double t = tick / 36.0;
    float *ch = (float *)CTRL_VALUE;
    float thr = 0, brk = 0, sl = 0, sr = 0, up = 0;
    if ((t >= 0.3 && t < 0.36) || (t >= 3.05 && t < 3.11) || (t >= 6.05 && t < 6.11))
        up = 1;
    if (t >= 0.5 && t < 3.0)
        thr = 0.55f;
    else if (t >= 3.3 && t < 6.0)
        thr = 0.6f;
    else if (t >= 6.3 && t < 10.0)
        thr = 0.7f;
    if (t >= 4.0 && t < 6.0)
        sr = 0.12f;
    if (t >= 7.0 && t < 9.0)
        sl = 0.10f;
    if (t >= 10.0)
        brk = 0.7f;
    ch[5 * 2] = thr;
    ch[6 * 2] = brk;
    ch[7 * 2] = sl;
    ch[8 * 2] = sr;
    ch[0xc * 2] = up;
    ch[0xb * 2] = 0;
}

static int diff_contacts(const Track *t, int ticks, int verbose)
{
    if (!orig_car()) {
        printf("diff track: cannot start the original car, contact part skipped\n");
        return 0;
    }
    *(uint32_t *)HANDLER_SLOT = (uint32_t)(uintptr_t)contact_hook;
    enum { C_N, C_D, C_H, C_KIND, C_COUNT, C_DLONG, C_DLAT, NST };
    DiffStat st[NST] = {
        {"contact normal", 0, 0, 1e-4, 0, 0},      {"contact plane d", 0, 0, 2e-3, 0, 0},
        {"probe height above", 0, 0, 2e-3, 0, 0},  {"contact kind (mism.)", 0, 0, 0, 0, 0},
        {"contacts/wheel (mism.)", 0, 0, 0, 0, 0}, {"chassis locate dlong", 0, 0, 2e-3, 0, 0},
        {"chassis locate dlat", 0, 0, 2e-3, 0, 0}};
    RV3 off[4];
    double rad[4];
    for (int w = 0; w < 4; w++)
        track_probe_offset(carspec_get(5), w, &off[w], &rad[w]);
    static StageRec stage[2];
    long hflip = 0, ncase = 0, count_mism = 0, kind_mism = 0, total = 0, multi_o = 0, multi_c = 0;
    int lhint = 0;
    int32_t *step = (int32_t *)0x78aeac;
    for (int tick = 0; tick < ticks; tick++) {
        script(tick);
        psys_tick();
        float vair = sqrtf(STATE[1] * STATE[1] + STATE[3] * STATE[3] + STATE[5] * STATE[5]);
        float *va = (float *)((uint8_t *)FUN_0046b990(0) + 0x4f8);
        *va = vair;
        /* FUN_004a4a20 stage by stage (as diff car) */
        FUN_00472fd0(COLL, (undefined4)(uintptr_t)FUN_0046b990, (undefined4)(uintptr_t)FUN_0046db90);
        FUN_00473070(COLL);
        FUN_004735f0(COLL, (undefined *)0x004a4bd0);
        FUN_004a2770();
        for (*step = 0; *step < (int)FUN_004a4910(); (*step)++) {
            *(int32_t *)0x78aea0 = 1;
            FUN_004735f0(COLL, (undefined *)0x004a4cd0);
            FUN_004a38f0();
            for (int sg = 0; sg < 2; sg++) {
                StageRec *s = &stage[sg];
                s->n = 0;
                snap_pose(s);
                g_stage = s;
                if (sg == 0)
                    FUN_00473570(COLL);
                else
                    FUN_004735b0(COLL);
                g_stage = NULL;
                FUN_004735f0(COLL, (undefined *)0x004a4d50);
                FUN_004a41e0();
                if (sg == 0) {
                    *(int32_t *)0x78aea0 = 0;
                    FUN_004735f0(COLL, (undefined *)0x004a4cf0);
                    FUN_004a41f0();
                }
                /* clean contacts for this stage */
                TrackContactSet set;
                const StageRec *ev = &stage[0]; /* planes evaluated at the stage-1 pose */
                track_contacts_build(t, &set, ev->dlong, ev->lat_a, ev->lat_b, (double)3.3f, ev->hint);
                for (int w = 0; w < 4; w++) {
                    RV3 pe = rv3_add(rv3(ev->pos[0], ev->pos[1], ev->pos[2]), quat_rotate(ev->q, off[w]));
                    RV3 pc = rv3_add(rv3(s->pos[0], s->pos[1], s->pos[2]), quat_rotate(s->q, off[w]));
                    RacePlane mine[8];
                    int nm = track_probe_contacts_at(t, &set, pe.x, pe.y, pc, rad[w], ev->hint, mine, 8);
                    const Contact *oc[8];
                    int no = 0;
                    for (int i = 0; i < s->n; i++)
                        if (s->c[i].wheel == w && no < 8)
                            oc[no++] = &s->c[i];
                    total += no;
                    multi_o += no > 1;
                    multi_c += nm > 1;
                    ncase++;
                    diff_stat_add(&st[C_COUNT], ncase, 0, no != nm);
                    if (no != nm) {
                        count_mism++;
                        if (verbose && count_mism <= 10)
                            printf("   count tick %d step %d stage %d wheel %d: orig %d clean %d\n",
                                   tick, *step, sg, w, no, nm);
                    }
                    for (int i = 0; i < no && i < nm; i++) {
                        const Contact *c = oc[i];
                        double dn = fmax(fabs(c->n[0] - mine[i].n.x),
                                         fmax(fabs(c->n[1] - mine[i].n.y), fabs(c->n[2] - mine[i].n.z)));
                        diff_stat_add(&st[C_N], ncase, 0, dn);
                        diff_stat_add(&st[C_D], ncase, c->d, mine[i].d);
                        double ho = c->n[0] * pc.x + c->n[1] * pc.y + c->n[2] * pc.z + c->d;
                        double hm = rv3_dot(mine[i].n, pc) + mine[i].d;
                        diff_stat_add(&st[C_H], ncase, ho, hm);
                        if (fabs(ho - hm) > 1e-4) {
                            hflip++;
                            if (verbose > 1 && hflip < 6)
                                printf("   height case tick %d w %d kind %d: %.6f / %.6f\n", tick, w,
                                       c->kind, ho, hm);
                        }
                        bool km = c->kind != mine[i].kind;
                        kind_mism += km;
                        if (verbose > 1 && (km || dn > 1e-3) && kind_mism + (dn > 1e-3) < 12)
                            printf("   tick %d st %d w %d c%d/%d: orig k%d n %.5f %.5f %.5f d %.4f | "
                                   "clean k%d n %.5f %.5f %.5f d %.4f  probe %.2f %.2f dlat %.2f\n",
                                   tick, sg, w, i, no, c->kind, c->n[0], c->n[1], c->n[2], c->d,
                                   mine[i].kind, mine[i].n.x, mine[i].n.y, mine[i].n.z, mine[i].d,
                                   pc.x, pc.y, ev->lat_b);
                        diff_stat_add(&st[C_KIND], ncase, 0, km);
                    }
                }
                if (sg == 0) {
                    TrackPos lp;
                    track_locate(t, s->pos[0], s->pos[1], &lhint, &lp);
                    diff_stat_add(&st[C_DLONG], ncase, s->dlong, lp.dlong);
                    diff_stat_add(&st[C_DLAT], ncase, s->lat_b, lp.dlat);
                }
            }
            FUN_004735f0(COLL, (undefined *)0x004e3e30);
            FUN_004a4220();
        }
        FUN_004735f0(COLL, (undefined *)0x004a4ea0);
        FUN_004a4230();
        FUN_004736b0(COLL, (undefined *)0x004a4bd0);
        for (*step = 0; *step < (int)FUN_004a4910(); (*step)++) {
            FUN_004736b0(COLL, (undefined *)0x004a4d10);
            FUN_00473630(COLL);
            FUN_004736b0(COLL, (undefined *)0x004a4d50);
            FUN_004736b0(COLL, (undefined *)0x004a4d30);
            FUN_00473670(COLL);
            FUN_004736b0(COLL, (undefined *)0x004a4d50);
            FUN_004736b0(COLL, (undefined *)0x004e3e30);
        }
        FUN_004736b0(COLL, (undefined *)0x004a4ea0);
        if (verbose && tick % 36 == 0)
            printf("   t=%5.2f pos %8.2f %8.2f %6.3f dlong %8.2f dlat %6.2f  %5.1f km/h\n", tick / 36.0,
                   STATE[0], STATE[2], STATE[4], stage[0].dlong, stage[0].lat_b, vair * 3.6);
    }
    printf("road contact, %d ticks (%ld wheel-stage cases, %ld original contacts; multi-contact "
           "cases orig %ld clean %ld): count mismatches %ld, kind mismatches %ld, heights off by "
           "> 0.1 mm %ld (bump sample flips)\n",
           ticks, ncase, total, multi_o, multi_c, count_mism, kind_mism, hflip);
    return diff_stat_report(st, NST);
}

int diff_track(int argc, char **argv)
{
    long points = argc > 1 ? atol(argv[1]) : 100000;
    int ticks = argc > 2 ? atoi(argv[2]) : 432;
    int verbose = argc > 3 ? atoi(argv[3]) : 0;
    if (!orig_track()) {
        printf("diff track: no Daytona data, skipped\n");
        return 0;
    }
    Track *t = track_load("daytona");
    if (!t) {
        printf("diff track: clean loader failed\n");
        return 2;
    }
    int bad = diff_pure(t, points, verbose);
    bad += diff_contacts(t, ticks, verbose);
    track_free(t);
    return bad ? 1 : 0;
}
