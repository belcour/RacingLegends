/* gplsim diff collide: the clean collision module (race/collide) against the translated original.
 *
 *   gplsim --root GPLDIR diff collide [cases] [crash ticks]
 *
 * Random cases (original objects built in memory exactly as their constructors lay them out):
 *   1. sphere vs hull FUN_00470b90 (hint and hysteresis rules, flags) — collide_sphere_test;
 *   2. box vs hull FUN_00471090 — collide_box_test;
 *   3. contact force law FUN_0049d520 — collide_contact_force;
 *   4. body / other-car-wheel contact handlers FUN_0046fac0 / FUN_004701a0 against the track
 *      (plane object with a native world-plane method) and against another car's hull (the
 *      original plane class 0x536bd0, world plane from FUN_0046f810) — collide_sphere_response;
 *   5. proxy rigid body FUN_004e3db0/3e80/3ed0/4140/3e30 over 20 steps — collide_body_*.
 * Scripted crash (6): the original Lotus at Daytona (set up as `diff car`) accelerates and steers
 * into the outside wall. The body-sphere handler slot (0x539b8c) and the sphere test (0x539b80)
 * are hooked: every test records the hull planes (A frame), the node state before and the
 * original's result; every handler call records its inputs and the pose wrench it adds. The clean
 * module runs the same test and the same response from the same inputs. The original computes in
 * float, the clean module in double from the same float inputs. */
#include "diff/diff.h"
#include "ghidra.h"
#include "gmem.h"
#include "psys.h"
#include "sim_gen.c.protos.h"
#include "race/collide.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TRANSFORM_PTR 0x6f52fcu /* DAT_006f52fc: the pair's A→B transform */
#define PLANE_VTABLE 0x536bd0u  /* car hull plane class */
#define PLANE_WORDS 21          /* 0x54 bytes */

static uint32_t rng_state = 0x12345678u;
static double urand(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    return (rng_state >> 8) * (1.0 / 16777216.0);
}
static double srand1(double a) { return (2.0 * urand() - 1.0) * a; }
static float f(double v) { return (float)v; }
static uint32_t ptr(const void *p) { return (uint32_t)(uintptr_t)p; }

static RV3 rand_unit(void)
{
    for (;;) {
        RV3 v = rv3(srand1(1), srand1(1), srand1(1));
        double l = rv3_len(v);
        if (l > 0.1 && l <= 1.0)
            return rv3_scale(v, 1.0 / l);
    }
}

static RQuat rand_quat(void)
{
    RQuat q = {srand1(1), srand1(1), srand1(1), srand1(1)};
    return rquat_norm(q);
}

/* ---- original hull objects ---------------------------------------------------------------- */

typedef struct OrigHull {
    uint32_t container[8];               /* +0x10: first plane */
    uint32_t node[COLLIDE_HULL_PLANES][PLANE_WORDS];
    uint32_t vtable[8];
} OrigHull;

/* Native plane method (slot 3, `(this, owner)`): the plane is already in the world frame. */
static int plane_world_self(int self, int owner)
{
    (void)owner;
    return self + 8;
}

static void orig_hull_build(OrigHull *o, const CollideHull *h)
{
    memset(o, 0, sizeof *o);
    o->vtable[3] = ptr((void *)plane_world_self);
    o->container[4] = h->nplanes ? ptr(o->node[0]) : 0;
    for (int i = 0; i < h->nplanes; i++) {
        uint32_t *n = o->node[i];
        n[0] = ptr(o->vtable);
        n[1] = h->plane[i].kind;
        n[2] = gh_f2u(f(h->plane[i].n.x));
        n[3] = gh_f2u(f(h->plane[i].n.y));
        n[4] = gh_f2u(f(h->plane[i].n.z));
        n[5] = gh_f2u(f(h->plane[i].d));
        n[6] = i + 1 < h->nplanes ? ptr(o->node[i + 1]) : 0;
        n[7] = 0;               /* no pending transform */
        n[11] = 0xffffffffu;
    }
}

static int node_index(const OrigHull *o, int p)
{
    if (!p)
        return -1;
    return (int)(((uint32_t)p - ptr(o->node[0])) / (PLANE_WORDS * 4));
}

/* Hull with float-rounded planes (the values the original sees). */
static void hull_round(CollideHull *h)
{
    for (int i = 0; i < h->nplanes; i++) {
        h->plane[i].n = rv3(f(h->plane[i].n.x), f(h->plane[i].n.y), f(h->plane[i].n.z));
        h->plane[i].d = f(h->plane[i].d);
    }
}

static void rand_hull(CollideHull *h)
{
    memset(h, 0, sizeof *h);
    h->nplanes = 4 + (int)(urand() * 6);
    for (int i = 0; i < h->nplanes; i++) {
        h->plane[i].n = rand_unit();
        h->plane[i].d = -(0.1 + urand() * 2.0);
        uint32_t kind = (uint32_t)(urand() * 18);
        if (urand() < 0.5)
            kind |= COLLIDE_PLANE_COHERENT;
        if (urand() < 0.15 && i > 0) /* one contact face at least (else the original
                                         dereferences NULL without a hint) */
            kind |= COLLIDE_PLANE_NOCONTACT;
        h->plane[i].kind = kind;
    }
    hull_round(h);
}

/* ---- 1, 2: sphere and box tests ------------------------------------------------------------ */

static int test_sphere(long cases)
{
    DiffStat st[4] = {{"sphere: result", 0, 0, 0, 0, 0}, {"sphere: plane index", 0, 0, 0, 0, 0},
                      {"sphere: separation", 0, 0, 1e-5, 0, 0},
                      {"sphere: contact point", 0, 0, 1e-5, 0, 0}};
    static OrigHull o;
    long same = 0;
    for (long cs = 0; cs < cases; cs++) {
        CollideHull h;
        rand_hull(&h);
        orig_hull_build(&o, &h);
        RV3 c = rv3(f(srand1(2.5)), f(srand1(2.5)), f(srand1(2.5)));
        double r = f(0.1 + urand() * 0.5);
        int hint = urand() < 0.3 ? -1 : (int)(urand() * h.nplanes);
        double sep = urand() < 0.4 ? 0.0 : f(-urand() * 0.3);
        uint32_t sph[16] = {0};
        sph[5] = gh_f2u(f(c.x));
        sph[6] = gh_f2u(f(c.y));
        sph[7] = gh_f2u(f(c.z));
        sph[8] = gh_f2u(f(r));
        sph[9] = gh_f2u(f(r * r));
        int hp = hint >= 0 ? (int)ptr(o.node[hint]) : 0;
        float sepf = f(sep), cf[3] = {0, 0, 0};
        int ro = (int)(FUN_00470b90(sph, (int)ptr(o.container), &hp, cf, &sepf) & 0xff) != 0;
        RV3 cm;
        int hm = hint;
        double sm = sep;
        int rm = collide_sphere_test(c, r, &h, &hm, &sm, &cm);
        int ho = node_index(&o, hp);
        diff_stat_add(&st[0], cs, ro, rm);
        diff_stat_add(&st[1], cs, ho, hm);
        if (ro == rm && ho == hm) {
            same++;
            if (rm) {
                diff_stat_add(&st[2], cs, sepf, sm);
                diff_stat_add(&st[3], cs, 0.0,
                              rv3_len(rv3_sub(cm, rv3(cf[0], cf[1], cf[2]))));
            }
        }
    }
    printf(" sphere vs hull (FUN_00470b90), %ld random cases, %ld identical decisions\n", cases,
           same);
    return diff_stat_report(st, 4);
}

static int test_box(long cases)
{
    DiffStat st[3] = {{"box: result", 0, 0, 0, 0, 0}, {"box: plane index", 0, 0, 0, 0, 0},
                      {"box: separation", 0, 0, 1e-5, 0, 0}};
    static OrigHull o;
    for (long cs = 0; cs < cases; cs++) {
        CollideHull h;
        rand_hull(&h);
        orig_hull_build(&o, &h);
        CollideBox b;
        for (int k = 0; k < 3; k++) {
            double c = srand1(2), e = 0.05 + urand();
            b.lo[k] = f(c - e);
            b.hi[k] = f(c + e);
        }
        uint32_t box[24] = {0};
        box[4] = gh_f2u(f(b.hi[0]));
        box[5] = gh_f2u(f(b.lo[0]));
        box[6] = gh_f2u(f(b.hi[1]));
        box[7] = gh_f2u(f(b.lo[1]));
        box[8] = gh_f2u(f(b.hi[2]));
        box[9] = gh_f2u(f(b.lo[2]));
        box[16] = ptr(&box[4]);
        int hint = urand() < 0.3 ? -1 : (int)(urand() * h.nplanes);
        int hp = hint >= 0 ? (int)ptr(o.node[hint]) : 0;
        float sepf = 0;
        int ro = (int)(FUN_00471090(box, (int)ptr(o.container), (undefined4 *)&hp, 0, &sepf) &
                       0xff) != 0;
        int hm = hint;
        double sm = 0;
        int rm = collide_box_test(&b, &h, &hm, &sm);
        int ho = node_index(&o, hp);
        diff_stat_add(&st[0], cs, ro, rm);
        diff_stat_add(&st[1], cs, ho, hm);
        if (ro == rm && ho == hm)
            diff_stat_add(&st[2], cs, sepf, sm);
    }
    printf(" box vs hull (FUN_00471090), %ld random cases\n", cases);
    return diff_stat_report(st, 3);
}

/* ---- 3: force law -------------------------------------------------------------------------- */

static int test_force(long cases)
{
    DiffStat st[2] = {{"force law: force", 0, 0, 0.05, 0, 0},
                      {"force law: measure", 0, 0, 0.05, 0, 0}};
    for (long cs = 0; cs < cases; cs++) {
        int part = urand() < 0.5 ? 16 : 17, kind = (int)(urand() * 18);
        RV3 n = rand_unit(), t = rand_unit(), d = rand_unit();
        if (urand() < 0.2)
            t = rv3(0, 0, 0);
        if (urand() < 0.2)
            d = rv3(0, 0, 0);
        float nf[3] = {f(n.x), f(n.y), f(n.z)}, tf[3] = {f(t.x), f(t.y), f(t.z)};
        float df[3] = {f(d.x), f(d.y), f(d.z)};
        n = rv3(nf[0], nf[1], nf[2]);
        t = rv3(tf[0], tf[1], tf[2]);
        d = rv3(df[0], df[1], df[2]);
        double vn = f(srand1(15)), vt = f(urand() * 20), sep = f(-urand() * 0.1);
        double dl = f(urand() * 0.3);
        float out[3];
        double mo = (double)FUN_0049d520(out, 0, part, gh_u2f((uint32_t)kind), nf, tf, df, f(vn), f(vt),
                                         f(sep), f(dl));
        RV3 F;
        double mm = collide_contact_force(part, kind, n, t, d, vn, vt, sep, dl, &F);
        double scale = fmax(1.0, fabs(mo)) * 1e-6;
        diff_stat_add(&st[0], cs, 0.0, rv3_len(rv3_sub(F, rv3(out[0], out[1], out[2]))) / scale * 1e-6);
        diff_stat_add(&st[1], cs, mo, mm);
    }
    printf(" contact force law (FUN_0049d520), %ld random cases (force: |dF| / max(1, measure))\n",
           cases);
    return diff_stat_report(st, 2);
}

/* ---- 4: contact handlers ------------------------------------------------------------------- */

/* Pose object fields (float index): +0x94 pos, +0xa0 vel, +0xe8 R, +0x11c ω, +0x158 F, +0x164 T,
 * +0x1a4 hardness. */
enum { P_POS = 0x94 / 4, P_VEL = 0xa0 / 4, P_ROT = 0xe8 / 4, P_OMEGA = 0x11c / 4,
       P_FORCE = 0x158 / 4, P_TORQUE = 0x164 / 4, P_HARD = 0x1a4 / 4, P_WORDS = 0x1c0 / 4 };

static void pose_rand(CollidePose *p, float *o, double hard)
{
    memset(o, 0, P_WORDS * 4);
    RQuat q = rand_quat();
    RM3 R = rquat_to_m3(q);
    p->pos = rv3(f(srand1(600)), f(srand1(600)), f(srand1(5)));
    p->vel = rv3(f(srand1(40)), f(srand1(40)), f(srand1(3)));
    p->omega = rv3(f(srand1(3)), f(srand1(3)), f(srand1(3)));
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            o[P_ROT + 3 * i + j] = f(R.m[i][j]);
            p->rot.m[i][j] = o[P_ROT + 3 * i + j];
        }
    o[P_POS] = f(p->pos.x); o[P_POS + 1] = f(p->pos.y); o[P_POS + 2] = f(p->pos.z);
    o[P_VEL] = f(p->vel.x); o[P_VEL + 1] = f(p->vel.y); o[P_VEL + 2] = f(p->vel.z);
    o[P_OMEGA] = f(p->omega.x); o[P_OMEGA + 1] = f(p->omega.y); o[P_OMEGA + 2] = f(p->omega.z);
    o[P_HARD] = f(hard);
}

static RV3 getv(const float *o, int i) { return rv3(o[i], o[i + 1], o[i + 2]); }

static int test_handler(long cases)
{
    DiffStat st[6] = {{"handler: force A", 0, 0, 0, 0, 0}, {"handler: torque A", 0, 0, 0, 0, 0},
                      {"handler: force B", 0, 0, 0, 0, 0}, {"handler: torque B", 0, 0, 0, 0, 0},
                      {"handler: anchor", 0, 0, 2e-4, 0, 0},
                      {"handler: dF/max(F,100N)", 0, 0, 5e-4, 0, 0}};
    static float pa[P_WORDS], pb[P_WORDS], xf[12];
    static uint32_t node[PLANE_WORDS], vt[8];
    vt[3] = ptr((void *)plane_world_self);
    *(uint32_t *)(uintptr_t)TRANSFORM_PTR = ptr(xf);
    /* no impact records (FUN_00450550 would dispatch to car damage, no cars here): empty hash
     * 0x5fa3a8 and free list 0x5fa428, restored afterwards */
    static uint32_t saved[33];
    memcpy(saved, (void *)(uintptr_t)0x5fa3a8u, sizeof saved);
    memset((void *)(uintptr_t)0x5fa3a8u, 0, sizeof saved);
    double fmaxv = 1;
    for (long cs = 0; cs < cases; cs++) {
        bool owned = urand() < 0.5, wheel = urand() < 0.25;
        CollidePose A, B;
        double ha = owned && urand() < 0.3 ? f(urand()) : 1.0, hb = owned ? f(0.5 + urand()) : 1.0;
        pose_rand(&A, pa, ha);
        pose_rand(&B, pb, hb);
        if (!owned) {
            B.pos = rv3(0, 0, 0);
        } else { /* the other car is next to A */
            B.pos = rv3(f(A.pos.x + srand1(3)), f(A.pos.y + srand1(3)), f(A.pos.z + srand1(0.3)));
            pb[P_POS] = f(B.pos.x); pb[P_POS + 1] = f(B.pos.y); pb[P_POS + 2] = f(B.pos.z);
        }
        uint32_t sph[16] = {0}, shb[4] = {0};
        sph[1] = ptr(pa);
        sph[4] = wheel ? 0x11 : 0x10;
        shb[1] = owned ? ptr(pb) : 0;
        /* contact point (A frame), plane through it (world), separation, anchor */
        RV3 p = rv3(f(srand1(2)), f(srand1(1)), f(srand1(0.5)));
        RV3 cw = rv3_add(A.pos, rm3_mul_v(&A.rot, p));
        RV3 nw = rand_unit();
        int kind = (int)(urand() * 18);
        CollidePlane pl = {nw, -rv3_dot(nw, cw), (uint32_t)kind};
        memset(node, 0, sizeof node);
        node[1] = (uint32_t)kind;
        if (owned) { /* local plane in B's frame (+0x40), world plane by FUN_0046f810 */
            RV3 nl = rm3_tmul_v(&B.rot, nw);
            nl = rv3(f(nl.x), f(nl.y), f(nl.z));
            double dl = f(pl.d + rv3_dot(rm3_mul_v(&B.rot, nl), B.pos));
            node[0] = PLANE_VTABLE;
            node[16] = gh_f2u(f(nl.x));
            node[17] = gh_f2u(f(nl.y));
            node[18] = gh_f2u(f(nl.z));
            node[19] = gh_f2u(f(dl));
            node[20] = 0;
            pl.n = rm3_mul_v(&B.rot, nl);
            pl.d = dl - rv3_dot(pl.n, B.pos);
        } else {
            nw = rv3(f(nw.x), f(nw.y), f(nw.z));
            pl.n = nw;
            pl.d = f(pl.d);
            node[0] = ptr(vt);
            node[2] = gh_f2u(f(nw.x));
            node[3] = gh_f2u(f(nw.y));
            node[4] = gh_f2u(f(nw.z));
            node[5] = gh_f2u(f(pl.d));
        }
        /* transform A→B */
        RM3 M = A.rot;
        RV3 t = A.pos;
        if (owned) {
            RM3 bt = rm3_transpose(&B.rot);
            M = rm3_mul(&bt, &A.rot);
            t = rm3_tmul_v(&B.rot, rv3_sub(A.pos, B.pos));
        }
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                xf[3 * i + j] = f(M.m[i][j]);
        xf[9] = f(t.x); xf[10] = f(t.y); xf[11] = f(t.z);
        /* the clean side sees the transform the original uses */
        RV3 cb = rv3(xf[9], xf[10], xf[11]);
        for (int i = 0; i < 3; i++)
            cb = rv3_add(cb, rv3_scale(rv3(xf[i], xf[3 + i], xf[6 + i]), rv3_get(p, i)));
        RV3 anchor = rv3_add(cb, rv3(srand1(0.05), srand1(0.05), srand1(0.05)));
        anchor = rv3(f(anchor.x), f(anchor.y), f(anchor.z));
        float af[3] = {f(anchor.x), f(anchor.y), f(anchor.z)};
        float pf[3] = {f(p.x), f(p.y), f(p.z)};
        double sep = f(-urand() * 0.03);
        if (wheel)
            FUN_004701a0(sph, gh_u2f(ptr(shb)), (int *)node, pf, f(sep), af);
        else
            FUN_0046fac0(sph, gh_u2f(ptr(shb)), (int *)node, pf, f(sep), af);
        RV3 F, la, lb;
        collide_sphere_response(&A, ha, owned ? &B : NULL, hb, wheel ? 17 : 16, cw, &pl, sep,
                                &anchor, &F, &la, &lb, NULL);
        double s = fmax(rv3_len(F), 100.0); /* cancellation in f = cn·vn + kn·sep below */
        fmaxv = fmax(fmaxv, s);
        diff_stat_add(&st[0], cs, 0.0, rv3_len(rv3_sub(F, getv(pa, P_FORCE))));
        diff_stat_add(&st[1], cs, 0.0,
                      rv3_len(rv3_sub(rv3_cross(la, F), getv(pa, P_TORQUE))));
        if (owned) {
            diff_stat_add(&st[2], cs, 0.0, rv3_len(rv3_add(F, getv(pb, P_FORCE))));
            diff_stat_add(&st[3], cs, 0.0,
                          rv3_len(rv3_add(rv3_cross(lb, F), getv(pb, P_TORQUE))));
        }
        diff_stat_add(&st[4], cs, 0.0, rv3_len(rv3_sub(anchor, rv3(af[0], af[1], af[2]))));
        diff_stat_add(&st[5], cs, 0.0, rv3_len(rv3_sub(F, getv(pa, P_FORCE))) / s);
    }
    memcpy((void *)(uintptr_t)0x5fa3a8u, saved, sizeof saved);
    /* the original forms contact − anchor in float at ≈600 m world coordinates (6e-5 m
     * resolution) and multiplies it by stick springs up to 5e5 N/m: tens of newtons possible,
     * ≈1 N seen */
    for (int k = 0; k < 4; k++)
        st[k].tol = 5.0;
    printf(" contact handlers FUN_0046fac0 / FUN_004701a0, %ld random cases (track and car "
           "hulls, positions ±600 m; max |F| %.0f N)\n", cases, fmaxv);
    return diff_stat_report(st, 6);
}

/* ---- 5: proxy rigid body ------------------------------------------------------------------- */

static int test_body(long cases)
{
    DiffStat st[4] = {{"body: position", 0, 0, 2e-3, 0, 0},
                      {"body: quaternion", 0, 0, 1e-4, 0, 0},
                      {"body: velocity", 0, 0, 2e-3, 0, 0},
                      {"body: omega", 0, 0, 2e-3, 0, 0}};
    static float pb[0x70], blk[0x25];
    const double dt = 1.0 / 288;
    for (long cs = 0; cs < cases; cs++) {
        CollideShape shp;
        collide_shape_init(&shp, carspec_get((int)(urand() * CAR_TYPES)), false);
        CollideBody b;
        collide_body_init(&b, &shp);
        for (int k = 0; k < 3; k++)
            b.inertia[k] = f(b.inertia[k]);
        b.mass = f(b.mass);
        memset(pb, 0, sizeof pb);
        FUN_004e3db0((int)ptr(pb), f(b.mass), f(b.inertia[0]), f(b.inertia[1]), f(b.inertia[2]));
        RQuat q = rand_quat();
        q = (RQuat){f(q.x), f(q.y), f(q.z), f(q.w)};
        RM3 R = rquat_to_m3(q);
        RV3 pos = rv3(f(srand1(600)), f(srand1(600)), f(srand1(3)));
        RV3 vel = rv3(f(srand1(40)), f(srand1(40)), f(srand1(3)));
        RV3 om = rv3(f(srand1(4)), f(srand1(4)), f(srand1(4)));
        memset(blk, 0, sizeof blk);
        blk[0] = f(pos.x); blk[1] = f(pos.y); blk[2] = f(pos.z);
        blk[3] = f(vel.x); blk[4] = f(vel.y); blk[5] = f(vel.z);
        for (int i = 0; i < 9; i++)
            blk[0x15 + i] = f(R.m[i / 3][i % 3]);
        blk[0x1e] = f(q.x); blk[0x1f] = f(q.y); blk[0x20] = f(q.z); blk[0x21] = f(q.w);
        blk[0x22] = f(om.x); blk[0x23] = f(om.y); blk[0x24] = f(om.z);
        FUN_004e3e80((undefined4 *)pb, (undefined4 *)blk);
        collide_body_set(&b, pos, q, vel, om);
        for (int step = 0; step < 20; step++) {
            RV3 F0 = rv3(f(srand1(3e4)), f(srand1(3e4)), f(srand1(3e4)));
            RV3 T0 = rv3(f(srand1(1e4)), f(srand1(1e4)), f(srand1(1e4)));
            RV3 F1 = rv3(f(srand1(3e4)), f(srand1(3e4)), f(srand1(3e4)));
            RV3 T1 = rv3(f(srand1(1e4)), f(srand1(1e4)), f(srand1(1e4)));
            float *of = pb + 0x56;
            of[0] = f(F0.x); of[1] = f(F0.y); of[2] = f(F0.z);
            of[3] = f(T0.x); of[4] = f(T0.y); of[5] = f(T0.z);
            b.force = F0;
            b.torque = T0;
            FUN_004e3ed0(pb, f(dt));
            collide_body_predict(&b, dt);
            of[0] += f(F1.x); of[1] += f(F1.y); of[2] += f(F1.z);
            of[3] += f(T1.x); of[4] += f(T1.y); of[5] += f(T1.z);
            b.force = rv3(of[0], of[1], of[2]);
            b.torque = rv3(of[3], of[4], of[5]);
            FUN_004e4140(pb, f(dt));
            collide_body_correct(&b, dt);
            FUN_004e3e30((undefined4 *)pb);
            collide_body_commit(&b);
        }
        diff_stat_add(&st[0], cs, 0.0, rv3_len(rv3_sub(b.pos, getv(pb, 0x25))));
        RQuat qo = {pb[0x43], pb[0x44], pb[0x45], pb[0x46]};
        double dq = fabs(qo.x - b.q.x) + fabs(qo.y - b.q.y) + fabs(qo.z - b.q.z) + fabs(qo.w - b.q.w);
        double dq2 = fabs(qo.x + b.q.x) + fabs(qo.y + b.q.y) + fabs(qo.z + b.q.z) + fabs(qo.w + b.q.w);
        diff_stat_add(&st[1], cs, 0.0, fmin(dq, dq2));
        diff_stat_add(&st[2], cs, 0.0, rv3_len(rv3_sub(b.vel, getv(pb, 0x28))));
        diff_stat_add(&st[3], cs, 0.0, rv3_len(rv3_sub(b.omega, getv(pb, 0x47))));
    }
    printf(" proxy rigid body (FUN_004e3e80/3ed0/4140/3e30), %ld random bodies × 20 steps of "
           "1/288 s, random forces\n", cases);
    return diff_stat_report(st, 4);
}

int diff_crash(int ticks);
static RV3 getv(const float *o, int i);

int diff_collide(int argc, char **argv)
{
    long cases = argc > 1 ? atol(argv[1]) : 100000;
    int ticks = argc > 2 ? atoi(argv[2]) : 1080;
    diff_boot();
    int bad = 0;
    bad += test_sphere(cases);
    bad += test_box(cases);
    bad += test_force(cases);
    bad += test_handler(cases);
    bad += test_body(cases / 100 > 10 ? cases / 100 : 10);
    if (ticks > 0)
        bad += diff_crash(ticks);
    printf("diff collide: %s\n", bad ? "FAIL" : "ok");
    return bad ? 1 : 0;
}

/* ---- 6: scripted crash into a Daytona wall ------------------------------------------------- */

#define COLL ((void *)0x6cc098)
#define CTRL_VALUE 0x76b2d8u
#define CTRL_ANALOG 0x76c798u
#define BG_TRACKER 0x6bbc40u
#define SLOT_TEST 0x539b80u    /* body sphere vtable 0x539b78, slot 2: FUN_00470b90 */
#define SLOT_HANDLER 0x539b8cu /* slot 5: FUN_0046fac0 */

static int skip_texture(void *t, void *x) { (void)t; (void)x; return 1; }
static int texture_size(void *t) { (void)t; return 1; }

/* The original Lotus at Daytona, set up as `diff car` does (orig_start there). */
static double g_lat = 9.5;

static void *crash_start(void)
{
    *(uint32_t *)0x866dc0 = ptr((void *)skip_texture);
    *(uint32_t *)0x867630 = ptr((void *)skip_texture);
    *(uint32_t *)0x866dd0 = ptr((void *)texture_size);
    *(uint32_t *)0x86a098 = ptr((void *)texture_size);
    rndSeed(0x2545f491);
    psys_set_dir("tracks/daytona");
    psys_add_library("tracks/daytona/daytona.dat");
    if (!FUN_0045f5c0("daytona.trk") || !FUN_004c9990((undefined4 *)0x78aeb4, "daytona.3do"))
        return NULL;
    FUN_004650d0((uint *)(uintptr_t)*(uint32_t *)(*(uint32_t *)0x78aeb4 + 0xe * 4));
    FUN_0046b6d0();
    *(uint8_t *)0x6cb4f8 = 1;
    *(int32_t *)(0x6cb4fc + 0x70) = 3;
    *(int32_t *)(0x6cb4fc + 0x6c) = 5;
    *(int16_t *)0x5fcb5a = 0;
    *(uint32_t *)0x5fd4f0 = ptr(gmem_alloc(256));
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
    FUN_004a1c10(4004.30f, f(g_lat));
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
    *(uint32_t *)(0x5fcc13u + 0xc) = ptr(car);
    for (int ch = 0; ch < 0x30; ch++)
        *(int32_t *)(CTRL_ANALOG + ch * 0x1d) = 1;
    return car;
}

static float getf_(uint32_t a) { return *(float *)(uintptr_t)a; }
static double g_steer = -0.3, g_steer_t = 13.0; /* hits a vertical kind-0 face at 14.5 m/s */

static void crash_controls(int tick)
{
    double t = tick / 36.0;
    float *ch = (float *)(uintptr_t)CTRL_VALUE;
    double steer = t >= g_steer_t ? g_steer : 0.0;
    ch[4 * 2] = 0.0f;
    ch[5 * 2] = t >= 0.5 ? (t < 2.4 ? 0.55f : 0.9f) : 0.0f;
    ch[6 * 2] = 0.0f;
    ch[7 * 2] = steer < 0 ? f(-steer) : 0.0f;
    ch[8 * 2] = steer > 0 ? f(steer) : 0.0f;
    ch[0xc * 2] = ((t >= 0.3 && t < 0.36) || (t >= 2.5 && t < 2.56) || (t >= 6.0 && t < 6.06) ||
                   (t >= 10.0 && t < 10.06)) ? 1.0f : 0.0f;
    ch[0xb * 2] = 0.0f;
}

/* One original tick as FUN_004a4a20 runs it (player group, then the other groups). */
static void crash_tick(void)
{
    FUN_00472fd0(COLL, (undefined4)ptr((void *)FUN_0046b990), (undefined4)ptr((void *)FUN_0046db90));
    FUN_00473070(COLL);
    FUN_004735f0(COLL, (undefined *)0x004a4bd0);
    FUN_004a2770();
    int32_t *step = (int32_t *)0x78aeac;
    for (*step = 0; *step < (int)FUN_004a4910(); (*step)++) {
        *(int32_t *)0x78aea0 = 1;
        FUN_004735f0(COLL, (undefined *)0x004a4cd0);
        FUN_004a38f0();
        FUN_00473570(COLL);
        FUN_004735f0(COLL, (undefined *)0x004a4d50);
        FUN_004a41e0();
        *(int32_t *)0x78aea0 = 0;
        FUN_004735f0(COLL, (undefined *)0x004a4cf0);
        FUN_004a41f0();
        FUN_004735b0(COLL);
        FUN_004735f0(COLL, (undefined *)0x004a4d50);
        FUN_004a41e0();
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
}

static DiffStat cst[10] = {
    {"crash test: result", 0, 0, 0, 0, 0},       {"crash test: plane index", 0, 0, 0, 0, 0},
    {"crash test: separation", 0, 0, 1e-5, 0, 0}, {"crash test: contact pt", 0, 0, 1e-5, 0, 0},
    {"crash resp: force", 0, 0, 5.0, 0, 0},       {"crash resp: torque", 0, 0, 10.0, 0, 0},
    {"crash resp: anchor", 0, 0, 2e-4, 0, 0},     {"crash resp: dF/max(F,100)", 0, 0, 5e-4, 0, 0},
    {"crash: pose force", 0, 0, 0, 0, 0},         {"crash: pose torque", 0, 0, 0, 0, 0},
};
static long g_tests, g_skipped, g_contacts, g_handlers, g_tick;
static double g_fmax, g_vn_max, g_nz_min = 1.0;
static long g_kinds[32];

static void pose_of(uint32_t o, CollidePose *p)
{
    const float *x = (const float *)(uintptr_t)o;
    p->pos = getv(x, P_POS);
    p->vel = getv(x, P_VEL);
    p->omega = getv(x, P_OMEGA);
    for (int i = 0; i < 9; i++)
        p->rot.m[i / 3][i % 3] = x[P_ROT + i];
}

/* Native replacement of the sphere test slot: run the original, then the clean test on the planes
 * the original evaluated (A frame) with the node state the original started from. */
static uint hook_test(void *this, int B, int *hint, float *contact, float *sep)
{
    int hint0 = *hint;
    float sep0 = *sep;
    uint r = FUN_00470b90(this, B, hint, contact, sep);
    const uint32_t *s = (const uint32_t *)this;
    if (*(const uint8_t *)((const uint8_t *)this + 0x28))
        return r;
    CollideHull h;
    memset(&h, 0, sizeof h);
    int hi0 = -1, hi1 = -1;
    bool pending = false;
    for (uint32_t p = *(uint32_t *)(uintptr_t)(B + 0x10); p; p = *(uint32_t *)(uintptr_t)(p + 0x18)) {
        const uint32_t *n = (const uint32_t *)(uintptr_t)p;
        if (h.nplanes >= COLLIDE_HULL_PLANES)
            return r;
        if (n[7] != 0)
            pending = true;
        if ((int)p == hint0)
            hi0 = h.nplanes;
        if ((int)p == *hint)
            hi1 = h.nplanes;
        CollidePlane *q = &h.plane[h.nplanes++];
        q->n = rv3(gh_u2f(n[2]), gh_u2f(n[3]), gh_u2f(n[4]));
        q->d = gh_u2f(n[5]);
        q->kind = n[1];
    }
    if (pending) { /* separated before every plane was evaluated */
        g_skipped++;
        return r;
    }
    RV3 c = rv3(gh_u2f(s[5]), gh_u2f(s[6]), gh_u2f(s[7]));
    double rad = gh_u2f(s[8]), sm = sep0;
    int hm = hi0;
    RV3 cm;
    int rm = collide_sphere_test(c, rad, &h, &hm, &sm, &cm);
    int ro = (r & 0xff) != 0;
    g_tests++;
    diff_stat_add(&cst[0], g_tests, ro, rm);
    diff_stat_add(&cst[1], g_tests, hi1, hm);
    if (ro && rm && hi1 == hm) {
        g_contacts++;
        diff_stat_add(&cst[2], g_tests, *sep, sm);
        diff_stat_add(&cst[3], g_tests, 0.0,
                      rv3_len(rv3_sub(cm, rv3(contact[0], contact[1], contact[2]))));
    }
    return r;
}

static void hook_handler(void *this, float B, int *plane, float *p, float sep, float *anchor)
{
    uint32_t pa = *(uint32_t *)((uint8_t *)this + 4);
    uint32_t pb = *(uint32_t *)(uintptr_t)(gh_f2u(B) + 4);
    int part = *(int *)((uint8_t *)this + 0x10);
    CollidePose A, Bp;
    pose_of(pa, &A);
    if (pb)
        pose_of(pb, &Bp);
    float *fa = (float *)(uintptr_t)pa;
    RV3 f0 = getv(fa, P_FORCE), t0 = getv(fa, P_TORQUE);
    float a0[3] = {anchor[0], anchor[1], anchor[2]};
    uint32_t pw = (uint32_t)GH_TB(GCALL(*(code **)(*plane + 0xc))((int)plane, (int)pb));
    CollidePlane pl;
    pl.n = rv3(gh_u2f(*(uint32_t *)(uintptr_t)pw), gh_u2f(*(uint32_t *)(uintptr_t)(pw + 4)),
               gh_u2f(*(uint32_t *)(uintptr_t)(pw + 8)));
    pl.d = gh_u2f(*(uint32_t *)(uintptr_t)(pw + 12));
    pl.kind = (uint32_t)plane[1];
    FUN_0046fac0(this, B, plane, p, sep, anchor);
    if (pl.kind & COLLIDE_PLANE_NOCONTACT)
        return;
    g_handlers++;
    RV3 pt = rv3(p[0], p[1], p[2]);
    RV3 cw = rv3_add(A.pos, rm3_mul_v(&A.rot, pt));
    RV3 an = rv3(a0[0], a0[1], a0[2]), F, la, lb;
    double ha = fa[P_HARD], hb = pb ? ((float *)(uintptr_t)pb)[P_HARD] : 1.0;
    CollideImpact im;
    collide_sphere_response(&A, ha, pb ? &Bp : NULL, hb, part, cw, &pl, sep, &an, &F, &la, &lb,
                            &im);
    RV3 df = rv3_sub(getv(fa, P_FORCE), f0), dt = rv3_sub(getv(fa, P_TORQUE), t0);
    diff_stat_add(&cst[4], g_handlers, 0.0, rv3_len(rv3_sub(F, df)));
    diff_stat_add(&cst[5], g_handlers, 0.0, rv3_len(rv3_sub(rv3_cross(la, F), dt)));
    diff_stat_add(&cst[6], g_handlers, 0.0, rv3_len(rv3_sub(an, rv3(anchor[0], anchor[1], anchor[2]))));
    diff_stat_add(&cst[7], g_handlers, 0.0, rv3_len(rv3_sub(F, df)) / fmax(rv3_len(F), 100.0));
    g_fmax = fmax(g_fmax, rv3_len(F));
    g_kinds[pl.kind & 31]++;
    g_nz_min = fmin(g_nz_min, fabs(pl.n.z));
    g_vn_max = fmax(g_vn_max, fabs(im.vn));
}

int diff_crash(int ticks)
{
    const char *s = getenv("GPLSIM_CRASH_STEER");
    if (s)
        g_steer = atof(s);
    if ((s = getenv("GPLSIM_CRASH_LAT")))
        g_lat = atof(s);
    if ((s = getenv("GPLSIM_CRASH_T")))
        g_steer_t = atof(s);
    if (!crash_start()) {
        fprintf(stderr, "diff collide: Daytona set-up failed\n");
        return 1;
    }
    if (getenv("GPLSIM_CRASH_DUMP")) {
        uint32_t sec = *(uint32_t *)0x6aea1c;
        for (int s = 0; s < 19; s++) {
            uint32_t b = sec + (uint32_t)s * 0x5a0;
            int ns = *(int *)(uintptr_t)(b + 0x44);
            printf("section %d start %.1f len %.1f nsurf %d:", s, getf_(b + 4), getf_(b + 8), ns);
            for (int i = 0; i <= ns + 1; i++) {
                uint32_t r = b + 0x3a8 + (uint32_t)i * 0x18;
                printf(" [%d w%d %.2f%+.2f]", *(int *)(uintptr_t)r, *(int *)(uintptr_t)(r + 4),
                       getf_(r + 8), getf_(r + 12));
            }
            printf("\n");
        }
    }
    *(uint32_t *)(uintptr_t)SLOT_TEST = ptr((void *)hook_test);
    *(uint32_t *)(uintptr_t)SLOT_HANDLER = ptr((void *)hook_handler);
    const float *st = (const float *)0x78ac80;
    printf(" crash start at dlat %.1f: pos %.2f %.2f %.2f\n", g_lat, st[0], st[2], st[4]);
    long first = -1;
    double vmax = 0;
    for (g_tick = 0; g_tick < ticks; g_tick++) {
        crash_controls((int)g_tick);
        long h0 = g_handlers;
        crash_tick();
        double v = sqrt(st[1] * st[1] + st[3] * st[3] + st[5] * st[5]);
        vmax = fmax(vmax, v);
        if (g_handlers > h0 && first < 0) {
            first = g_tick;
            printf(" first body contact at tick %ld: pos %.2f %.2f %.2f speed %.1f m/s\n", g_tick,
                   st[0], st[2], st[4], v);
        }
    }
    printf(" scripted crash (Daytona, Lotus, steer %.2f from %.1f s): %ld ticks, top speed %.1f m/s, "
           "end pos %.2f %.2f %.2f, speed %.1f m/s\n", g_steer, g_steer_t, g_tick, vmax, st[0], st[2], st[4],
           sqrt(st[1] * st[1] + st[3] * st[3] + st[5] * st[5]));
    printf("   body-sphere tests %ld compared (%ld contacts, %ld skipped: separated before all planes "
           "were evaluated), handler calls %ld, max |F| %.0f N, max |vn| %.2f m/s\n", g_tests,
           g_contacts, g_skipped, g_handlers, g_fmax, g_vn_max);
    printf("   contact surface kinds:");
    for (int k = 0; k < 32; k++)
        if (g_kinds[k])
            printf(" %d×%ld", k, g_kinds[k]);
    printf(", min |n.z| %.3f (walls are vertical)\n", g_nz_min);
    if (g_handlers == 0) {
        printf("   no body contact: the car did not reach a wall (try GPLSIM_CRASH_STEER)\n");
        return 1;
    }
    return diff_stat_report(cst, 8);
}
