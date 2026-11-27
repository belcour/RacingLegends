/* gplsim diff mbody: race/mbody against the original multibody on the player's car.
 *
 *   gplsim --root GPLDIR diff mbody [track] [warmup ticks] [compared ticks]
 *
 * 1. Template: the body table at 0x547b68 in the exe image equals mb_car_template().
 * 2. The car is set up as `gplsim drive` does (Lotus, default setup) and driven with a fixed
 *    script (throttle, an upshift, steering). Tree, DOF lists, masks, state count/order and the
 *    fixed joint rotations are compared with the linked original records.
 * 3. Every sub-step of the compared ticks is replayed by race/mbody from the original's saved
 *    step-start fields (one-step error): the original runs its sub-step as FUN_004a4a20 does;
 *    the force accumulators (+0x39c) and the drivetrain projection's rate changes (+0x384) the
 *    original's force block produced are fed to mb_add_wrench/mb_add_rate; predictor, corrector
 *    and commit results are compared field by field and over the 45-float state vector.
 * 4. Velocity solve alone: from the original's predicted (pre-solve) momenta, with the dynamic
 *    cells snapshotted and restored around the original's blocks.
 *
 * The original computes in float with constant folding (docs/SIM_DESIGN.md §3); tolerances below
 * are float-rounding scale for each quantity. */
#include "diff/diff.h"
#include "ghidra.h"
#include "gmem.h"
#include "psys.h"
#include "sim_gen.c.protos.h"
#include "race/mbody.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define BODY(i) (0x547b68u + (uint32_t)(i) * 0x504u)
#define NBODY 12
#define COLL ((void *)0x6cc098)
#define CELLS_LO 0x79bd38u
#define CELLS_HI 0x79f3e8u
#define STATE ((float *)0x78ac80)
#define CTRL_VALUE 0x76b2d8u
#define CTRL_ANALOG 0x76c798u
#define BG_TRACKER 0x6bbc40u

static double hf(uint32_t b, uint32_t off)
{
    return *(float *)(uintptr_t)*(uint32_t *)(uintptr_t)(b + off);
}

static void hv(uint32_t b, uint32_t off, double *out, int n)
{
    for (int k = 0; k < n; k++)
        out[k] = hf(b, off + 4u * (uint32_t)k);
}

static RM3 hm(uint32_t b, uint32_t off)
{
    RM3 m;
    for (int i = 0; i < 9; i++)
        m.m[i / 3][i % 3] = hf(b, off + 4u * (uint32_t)i);
    return m;
}

/* ---- set-up (as sim_start in main.c, default setup) ---------------------------------------- */

static int skip_texture(void *t, void *f) { (void)t; (void)f; return 1; }
static int texture_size(void *t) { (void)t; return 1; }

static bool load_track(const char *track)
{
    *(uint32_t *)0x866dc0 = (uint32_t)(uintptr_t)skip_texture;
    *(uint32_t *)0x867630 = (uint32_t)(uintptr_t)skip_texture;
    *(uint32_t *)0x866dd0 = (uint32_t)(uintptr_t)texture_size;
    *(uint32_t *)0x86a098 = (uint32_t)(uintptr_t)texture_size;
    char dir[256], dat[256], trk[64], model[64];
    snprintf(dir, sizeof dir, "tracks/%s", track);
    snprintf(dat, sizeof dat, "tracks/%s/%s.dat", track, track);
    snprintf(trk, sizeof trk, "%s.trk", track);
    psys_set_dir(dir);
    psys_add_library(dat);
    if (!FUN_0045f5c0(trk))
        return false;
    snprintf(model, sizeof model, "%s.3do", track);
    if (!FUN_004c9990((undefined4 *)0x78aeb4, model))
        return false;
    FUN_004650d0((uint *)(uintptr_t)*(uint32_t *)(*(uint32_t *)0x78aeb4 + 0xe * 4));
    return true;
}

static void *car_start(const char *track, int car_type, float dlong, float dlat)
{
    diff_boot();
    rndSeed(0x2545f491);
    if (!load_track(track)) {
        fprintf(stderr, "diff mbody: track load failed\n");
        return NULL;
    }
    FUN_0046b6d0();
    *(uint8_t *)0x6cb4f8 = 1;
    *(int32_t *)(0x6cb4fc + 0x70) = 3;
    *(int32_t *)(0x6cb4fc + 0x6c) = car_type;
    *(int16_t *)0x5fcb5a = 0;
    *(uint32_t *)0x5fd4f0 = (uint32_t)(uintptr_t)gmem_alloc(256);
    void *car = FUN_0046b990(0);
    FUN_0046dc50(car, car_type, 0);
    FUN_004889c0((void *)0x775408, gh_u2f((uint32_t)car_type), 3);
    FUN_004889c0((void *)0x775120, gh_u2f((uint32_t)car_type), 3);
    if (!FUN_004a12e0()) {
        fprintf(stderr, "diff mbody: physics init failed\n");
        return NULL;
    }
    FUN_0046b9b0((int)car);
    FUN_004a1ac0();
    FUN_004a1ae0();
    FUN_004a1be0();
    FUN_004a1c10(dlong, dlat);
    ((int32_t *)car)[0x119] = 0;
    FUN_004a10e0(0);
    *(int32_t *)(FUN_00456500(0) + 900) = car_type;
    for (int i = 0; i < 20; i++) {
        FUN_00498ca0((void *)(uintptr_t)(BG_TRACKER + i * 0x29c));
        *(int32_t *)(BG_TRACKER + i * 0x29c + 0x1e8) = i;
    }
    FUN_00407e50(0, car_type, BG_TRACKER + 0x4c);
    FUN_00472bb0(COLL);
    FUN_0046bc90((int)(uintptr_t)car);
    *(int32_t *)0x5fca4c = 3;
    *(int32_t *)0x5fca54 = 3;
    *(uint32_t *)(0x5fcc13u + 0xc) = (uint32_t)(uintptr_t)car;
    for (int ch = 0; ch < 0x30; ch++)
        *(int32_t *)(CTRL_ANALOG + ch * 0x1d) = 1;
    return car;
}

/* Scripted controls per tick: throttle, one upshift into first, gentle steering. */
static void controls(int tick)
{
    float *ch = (float *)CTRL_VALUE;
    ch[5 * 2] = tick > 18 ? 0.7f : 0.3f;
    ch[0xc * 2] = (tick >= 10 && tick < 13) ? 1.0f : 0.0f;
    ch[8 * 2] = (tick > 60 && (tick / 30) % 2) ? 0.25f : 0.0f;
    ch[7 * 2] = (tick > 60 && !((tick / 30) % 2)) ? 0.15f : 0.0f;
}

/* ---- the clean model built from the linked original records ------------------------------- */

static bool build_from_original(MBSystem *s)
{
    MBBodyDesc d[NBODY];
    memset(d, 0, sizeof d);
    for (int i = 0; i < NBODY; i++) {
        const uint8_t *r = (const uint8_t *)(uintptr_t)BODY(i);
        memcpy(d[i].name, r, 31);
        memcpy(d[i].parent, r + 0x20, 31);
        d[i].flags = *(const uint32_t *)(r + 0x40);
        for (int k = 0; k < 3; k++) {
            d[i].origin[k] = *(const float *)(r + 0x44 + 4 * k);
            d[i].euler_deg[k] = *(const float *)(r + 0x50 + 4 * k);
            d[i].inertia[k] = *(const float *)(r + 0x60 + 4 * k);
        }
        d[i].mass = *(const float *)(r + 0x5c);
    }
    return mb_build(s, d, NBODY);
}

/* Runtime parameters and the saved step-start state from the original records. */
static void sync_from_original(MBSystem *s)
{
    for (int i = 0; i < NBODY; i++) {
        MBBody *b = &s->body[i];
        uint32_t o = BODY(i);
        mb_set_mass(s, i, hf(o, 0x124), hf(o, 0x178), hf(o, 0x194), hf(o, 0x1b0));
        b->origin = rv3(hf(o, 0x1b4), hf(o, 0x1b8), hf(o, 0x1bc));
        b->rj = hm(o, 0x1c0);
        hv(o, 0x1e4, b->d0, 3);
        double q[4];
        hv(o, 0x274, q, 4);
        b->quat0 = (RQuat){q[0], q[1], q[2], q[3]};
        b->angle0 = q[0];
        b->joint_rot0 = hm(o, 0x220);
        b->body_rot0 = hm(o, 0x250);
        hv(o, 0x284, b->h0, 6);
        hv(o, 0x29c, b->qd0, 6);
        hv(o, 0x2b4, b->f0, 6);
        hv(o, 0x384, b->qd, 6);
    }
}

/* ---- comparison ---------------------------------------------------------------------------- */

enum { F_D, F_ANG, F_POS, F_ROT, F_X, F_IA, F_H, F_QD, F_V, F_NFIELD };
static const char *field_name[F_NFIELD] = {"d (+2cc)", "angle/quat (+35c)", "pos (+32c)",
                                           "body rot (+338)", "X (+3e4)", "IA (+474)",
                                           "h articulated (+36c)", "qd (+384)", "v (+3cc)"};
/* d and pos hold world positions of ~600 m (float resolution 6e-5 m) */
static const double field_tol[F_NFIELD] = {2e-4, 1e-5, 2e-4, 1e-5, 1e-5, 1e-3, 5e-3, 1e-3, 1e-3};

typedef struct Stage {
    const char *name;
    DiffStat f[F_NFIELD];
} Stage;

static void stage_init(Stage *st, const char *name)
{
    memset(st, 0, sizeof *st);
    st->name = name;
    for (int k = 0; k < F_NFIELD; k++) {
        st->f[k].name = field_name[k];
        st->f[k].tol = field_tol[k];
    }
}

static void compare_bodies(Stage *st, const MBSystem *s, long cs)
{
    for (int i = 0; i < NBODY; i++) {
        const MBBody *b = &s->body[i];
        uint32_t o = BODY(i);
        double t[36];
        hv(o, 0x2cc, t, 3);
        for (int k = 0; k < 3; k++)
            diff_stat_add(&st->f[F_D], cs, t[k], b->d[k]);
        hv(o, 0x35c, t, 4);
        if (b->flags & MB_FREE_ROT) {
            double q[4] = {b->quat.x, b->quat.y, b->quat.z, b->quat.w};
            for (int k = 0; k < 4; k++)
                diff_stat_add(&st->f[F_ANG], cs, t[k], q[k]);
        } else if ((b->flags & MB_HINGE_MASK) || MB_PRESCRIBED_KIND(b->flags) >= 4) {
            diff_stat_add(&st->f[F_ANG], cs, t[0], b->angle);
        }
        hv(o, 0x32c, t, 3);
        diff_stat_add(&st->f[F_POS], cs, t[0], b->pos.x);
        diff_stat_add(&st->f[F_POS], cs, t[1], b->pos.y);
        diff_stat_add(&st->f[F_POS], cs, t[2], b->pos.z);
        hv(o, 0x338, t, 9);
        for (int k = 0; k < 9; k++)
            diff_stat_add(&st->f[F_ROT], cs, t[k], b->body_rot.m[k / 3][k % 3]);
        if (b->parent >= 0) {
            hv(o, 0x3e4, t, 36);
            for (int k = 0; k < 36; k++)
                diff_stat_add(&st->f[F_X], cs, t[k], b->X[k / 6][k % 6]);
        }
        hv(o, 0x474, t, 36);
        for (int k = 0; k < 36; k++)
            diff_stat_add(&st->f[F_IA], cs, t[k], b->IA[k / 6][k % 6]);
        hv(o, 0x36c, t, 6);
        for (int k = 0; k < 6; k++)
            diff_stat_add(&st->f[F_H], cs, t[k], b->h[k]);
        hv(o, 0x384, t, 6);
        for (int k = 0; k < 6; k++)
            diff_stat_add(&st->f[F_QD], cs, t[k], b->qd[k]);
        hv(o, 0x3cc, t, 6);
        for (int k = 0; k < 6; k++)
            diff_stat_add(&st->f[F_V], cs, t[k], b->v[k]);
    }
}

static int stage_report(const Stage *st)
{
    printf(" %s:\n", st->name);
    return diff_stat_report(st->f, F_NFIELD);
}

/* Feed the original force block's results: accumulators and rate changes since `qd_before`. */
static void feed_forces(MBSystem *s, double qd_before[NBODY][6], DiffStat *vcheck, long cs)
{
    for (int i = 0; i < NBODY; i++) {
        double f[6], qd[6], v[6];
        hv(BODY(i), 0x39c, f, 6);
        memcpy(s->body[i].f, f, sizeof f);
        hv(BODY(i), 0x384, qd, 6);
        for (int k = 0; k < 6; k++)
            if (qd[k] != qd_before[i][k])
                mb_add_rate(s, i, k, qd[k] - qd_before[i][k]);
        hv(BODY(i), 0x3cc, v, 6);
        for (int k = 0; k < 6; k++)
            diff_stat_add(vcheck, cs, v[k], s->body[i].v[k]);
    }
}

static void read_qd(double qd[NBODY][6])
{
    for (int i = 0; i < NBODY; i++)
        hv(BODY(i), 0x384, qd[i], 6);
}

static void compare_state(DiffStat *st, const MBSystem *s, long cs)
{
    double mine[64];
    mb_get_state(s, mine);
    for (int k = 0; k < s->nstates; k++)
        diff_stat_add(&st[k], cs, STATE[k], mine[k]);
}

/* 0x7be8f4 input list: values of the prescribed inputs after FUN_004af000 copied them. */
static void read_inputs(MBSystem *s)
{
    for (int k = 0; k < s->ninputs; k++)
        mb_set_input(s, k, *(float *)(uintptr_t)*(uint32_t *)(uintptr_t)(0x7be708u + 4u * (uint32_t)k));
}

int diff_mbody(int argc, char **argv)
{
    const char *track = argc > 1 ? argv[1] : "daytona";
    int warmup = argc > 2 ? atoi(argv[2]) : 108;
    int ticks = argc > 3 ? atoi(argv[3]) : 36;
    int bad = 0;
    static MBSystem s;

    /* 1. template */
    {
        int n;
        const MBBodyDesc *t = mb_car_template(&n);
        int mismatch = n != *(int32_t *)0x54b798;
        for (int i = 0; i < n && i < NBODY; i++) {
            const uint8_t *r = (const uint8_t *)(uintptr_t)BODY(i);
            mismatch += strncmp((const char *)r, t[i].name, 32) != 0;
            mismatch += strncmp((const char *)r + 0x20, t[i].parent, 32) != 0;
            mismatch += *(const uint32_t *)(r + 0x40) != t[i].flags;
            for (int k = 0; k < 3; k++) {
                mismatch += *(const float *)(r + 0x44 + 4 * k) != (float)t[i].origin[k];
                mismatch += *(const float *)(r + 0x50 + 4 * k) != (float)t[i].euler_deg[k];
                mismatch += *(const float *)(r + 0x60 + 4 * k) != (float)t[i].inertia[k];
            }
            mismatch += *(const float *)(r + 0x5c) != (float)t[i].mass;
        }
        printf("template 0x547b68: %d bodies, %d mismatching fields\n", n, mismatch);
        bad += mismatch != 0;
    }

    /* 2. set-up and structure */
    if (!car_start(track, 5, 4004.30f, 9.5f))
        return 2;
    if (!build_from_original(&s))
        return 2;
    {
        int errs = 0;
        int count = FUN_004af0b0((int)BODY(0));
        errs += count != s.nstates;
        /* depth-first walk of the original links (+0x74 first child, +0x70 sibling) */
        uint32_t stack[NBODY], walk[NBODY];
        int sp = 0, nw = 0;
        stack[sp++] = BODY(0);
        while (sp) {
            uint32_t b = stack[--sp];
            walk[nw++] = b;
            uint32_t kids[NBODY];
            int nk = 0;
            for (uint32_t c = *(uint32_t *)(uintptr_t)(b + 0x74); c; c = *(uint32_t *)(uintptr_t)(c + 0x70))
                kids[nk++] = c;
            while (nk)
                stack[sp++] = kids[--nk];
        }
        errs += nw != s.nbodies;
        for (int k = 0; k < nw && k < s.nbodies; k++)
            errs += walk[k] != BODY(s.order[k]);
        DiffStat rj = {"R_J from Euler (+1c0)", 0, 0, 1e-6, 0, 0};
        for (int i = 0; i < NBODY; i++) {
            const MBBody *b = &s.body[i];
            const uint8_t *r = (const uint8_t *)(uintptr_t)BODY(i);
            errs += *(const int32_t *)(r + 0x78) != b->ndof;
            for (int k = 0; k < b->ndof; k++)
                errs += *(const int32_t *)(r + 0x7c + 4 * k) != b->dof[k];
            for (int k = 0; k < 6; k++)
                errs += hf(BODY(i), 0x94u + 0x1cu * (uint32_t)k) != b->locked[k];
            RM3 m = hm(BODY(i), 0x1c0);
            for (int k = 0; k < 9; k++)
                diff_stat_add(&rj, i, m.m[k / 3][k % 3], b->rj.m[k / 3][k % 3]);
        }
        printf("structure: original state count %d, mine %d; %d mismatches (DFS order, ndof, DOF lists, masks)\n",
               count, s.nstates, errs);
        bad += errs != 0;
        bad += diff_stat_report(&rj, 1);
    }

    /* 3. drive; replay the compared ticks sub-step by sub-step */
    Stage pred, corr, commit;
    stage_init(&pred, "after predictor + velocity solve (FUN_004a38f0)");
    stage_init(&corr, "after corrector + velocity solve (FUN_004a41f0)");
    stage_init(&commit, "after commit (FUN_004a4220): reread at next step start");
    DiffStat vforce = {"v after force block", 0, 0, 1e-3, 0, 0};
    DiffStat saved[3] = {{"h0 = I·v (+284)", 0, 0, 5e-3, 0, 0},
                         {"qd0 (+29c)", 0, 0, 1e-3, 0, 0},
                         {"d0 (+1e4)", 0, 0, 2e-4, 0, 0}};
    static DiffStat state[64];
    static char state_names[64][24];
    for (int k = 0; k < s.nstates; k++) {
        snprintf(state_names[k], sizeof state_names[k], "state[%d] corrected", k);
        state[k].name = state_names[k];
        state[k].tol = 1e-3; /* rates up to ~600 rad/s in float */
    }
    long cs = 0;
    double qd_before[NBODY][6];
    for (int tick = 0; tick < warmup + ticks; tick++) {
        bool cmp = tick >= warmup;
        controls(tick);
        psys_tick();
        /* FUN_004a4a20 */
        FUN_00472fd0(COLL, (undefined4)(uintptr_t)FUN_0046b990, (undefined4)(uintptr_t)FUN_0046db90);
        FUN_00473070(COLL);
        FUN_004735f0(COLL, (undefined *)0x004a4bd0);
        FUN_004a2770();
        int32_t *step = (int32_t *)0x78aeac;
        for (*step = 0; *step < (int)FUN_004a4910(); (*step)++) {
            if (cmp)
                sync_from_original(&s);
            *(int32_t *)0x78aea0 = 1;
            FUN_004735f0(COLL, (undefined *)0x004a4cd0);
            FUN_004a38f0();
            if (cmp) {
                read_inputs(&s);
                mb_predict(&s, 1.0 / 288);
                compare_bodies(&pred, &s, cs);
                read_qd(qd_before);
            }
            FUN_00473570(COLL);
            FUN_004735f0(COLL, (undefined *)0x004a4d50);
            FUN_004a41e0();
            if (cmp)
                feed_forces(&s, qd_before, &vforce, cs);
            *(int32_t *)0x78aea0 = 0;
            FUN_004735f0(COLL, (undefined *)0x004a4cf0);
            FUN_004a41f0();
            if (cmp) {
                mb_correct(&s, 1.0 / 288);
                compare_bodies(&corr, &s, cs);
                compare_state(state, &s, cs);
                read_qd(qd_before);
            }
            FUN_004735b0(COLL);
            FUN_004735f0(COLL, (undefined *)0x004a4d50);
            FUN_004a41e0();
            if (cmp)
                feed_forces(&s, qd_before, &vforce, cs);
            FUN_004735f0(COLL, (undefined *)0x004e3e30);
            FUN_004a4220();
            if (cmp) {
                mb_commit(&s);
                for (int i = 0; i < NBODY; i++) {
                    double t[6];
                    hv(BODY(i), 0x284, t, 6);
                    for (int k = 0; k < 6; k++)
                        diff_stat_add(&saved[0], cs, t[k], s.body[i].h0[k]);
                    hv(BODY(i), 0x29c, t, 6);
                    for (int k = 0; k < 6; k++)
                        diff_stat_add(&saved[1], cs, t[k], s.body[i].qd0[k]);
                    hv(BODY(i), 0x1e4, t, 3);
                    for (int k = 0; k < 3; k++)
                        diff_stat_add(&saved[2], cs, t[k], s.body[i].d0[k]);
                }
                cs++;
            }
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
    printf("car after %d ticks: pos %.3f %.3f %.3f  vel %.3f %.3f %.3f  wheel rates %.1f %.1f %.1f %.1f"
           "  engine %.1f rad/s  steer %.4f %.4f (rates %g %g)\n",
           warmup + ticks, STATE[0], STATE[2], STATE[4], STATE[1], STATE[3], STATE[5], STATE[18],
           STATE[24], STATE[28], STATE[32], STATE[34], STATE[15], STATE[21], STATE[16], STATE[22]);
    printf("one-step comparison over %ld sub-steps:\n", cs);
    bad += stage_report(&pred);
    bad += stage_report(&corr);
    printf(" force block feed / commit:\n");
    bad += diff_stat_report(&vforce, 1);
    bad += diff_stat_report(saved, 3);
    printf(" state vector (0x78ac80) after the corrector:\n");
    bad += diff_stat_report(state, s.nstates);

    /* 4. velocity solve alone from the original's pre-solve momenta */
    {
        size_t n = CELLS_HI - CELLS_LO;
        uint8_t *snap = malloc(n);
        memcpy(snap, (void *)(uintptr_t)CELLS_LO, n);
        Stage vs;
        stage_init(&vs, "velocity solve alone (block 0x7be72c)");
        sync_from_original(&s);
        read_inputs(&s);
        mb_predict(&s, 1.0 / 288);           /* positions, X, ... */
        FUN_004b12d0(*(undefined **)0x7be7d8); /* original predictor block only */
        double qd_old[NBODY][6];
        read_qd(qd_old);
        for (int i = 0; i < NBODY; i++) {
            hv(BODY(i), 0x36c, s.body[i].h, 6);
            memcpy(s.body[i].qd, qd_old[i], sizeof qd_old[i]);
        }
        FUN_004b12d0(*(undefined **)0x7be72c);
        mb_velocity_solve(&s);
        compare_bodies(&vs, &s, 0);
        bad += stage_report(&vs);
        memcpy((void *)(uintptr_t)CELLS_LO, snap, n);
        free(snap);
    }
    printf("diff mbody: %s\n", bad ? "FAIL" : "ok");
    return bad ? 1 : 0;
}
