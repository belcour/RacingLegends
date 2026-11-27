/* gplsim diff tyre: race/tyre against the translated original.
 *
 *   gplsim --root .. diff tyre [cases] [seed]     (default 200000 cases)
 *   gplsim --root .. diff tyre dump               print the original's tables (development aid)
 *
 * Parts: (a) data tables against the gpl.exe image after the static constructors and the table
 * builders FUN_0049e530 / FUN_0049e960; (b) the force law FUN_004ab2e0 on random inputs and
 * states (contact / no contact, rim contact, the three stiction modes, all 18 surface kinds),
 * comparing every output and every tyre-state field it writes; (c) the thermal model
 * FUN_004abbf0 on random states; (d) the wheel contact block FUN_0049e300 (FUN_0049da40) on the
 * player car at Daytona with random planes, anchors and wheel velocities, against tyre_contact.
 *
 * Forces are compared relative to max(|reference|, |Fz|, 1 N) (the original computes in float /
 * x87, so absolute errors scale with the load); target 1e-5. Cases whose stiction-speed sum lies
 * within 1e-5 of the 1.3 m/s threshold are skipped (the branch may flip on float rounding). */
#include "diff/diff.h"
#include "ghidra.h"
#include "gmem.h"
#include "psys.h"
#include "sim_gen.c.protos.h"

#include "race/tyre.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TYRE_BASE 0x79b8d0u
#define TYRE_STRIDE 0x111u
#define REC_BASE 0x5b1dc8u

static float getf(uint32_t a) { float f; memcpy(&f, (void *)(uintptr_t)a, 4); return f; }
static void putf(uint32_t a, double v) { float f = (float)v; memcpy((void *)(uintptr_t)a, &f, 4); }
static int32_t geti(uint32_t a) { int32_t i; memcpy(&i, (void *)(uintptr_t)a, 4); return i; }
static void puti(uint32_t a, int32_t v) { memcpy((void *)(uintptr_t)a, &v, 4); }

/* ---- random numbers (xorshift, independent of the papy RNG) ---- */
static uint64_t rng_state = 0x9e3779b97f4a7c15ull;
static double urand(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return (double)(rng_state >> 11) * (1.0 / 9007199254740992.0);
}
static double uni(double a, double b) { return a + (b - a) * urand(); }
static int irand(int n) { return (int)(urand() * n); }

/* ---- state transfer between TyreState and the original block (float cells) ---- */
static void state_put(uint32_t a, const TyreState *t)
{
    const double head[17] = {t->cold_pressure, t->opt_pressure, t->tread_cap, t->carcass_cap,
                             t->mu_x0, t->mu_y0, t->load_sens, t->load_cap, t->ca_a, t->ca_b,
                             t->stiff_cap, t->ck_ratio, t->wear_a, t->wear_b, t->conductance,
                             t->opt_temp, t->max_temp};
    for (int i = 0; i < 17; i++)
        putf(a + 4u * (uint32_t)i, head[i]);
    puti(a + 0x44, t->wheel);
    puti(a + 0x48, (int32_t)(REC_BASE + 0x68u * (uint32_t)(t->rec - tyre_records)));
    putf(a + 0x50, t->grip_scale);
    putf(a + 0x54, t->grip);
    putf(a + 0x58, t->mu_x);
    putf(a + 0x5c, t->mu_y);
    for (int i = 0; i < 3; i++) {
        putf(a + 0x60 + 4u * (uint32_t)i, t->t_tread[i]);
        putf(a + 0x6c + 4u * (uint32_t)i, t->t_carcass[i]);
    }
    putf(a + 0x78, t->pf);
    putf(a + 0x7c, t->hot_pressure);
    putf(a + 0x80, t->kz);
    putf(a + 0x84, t->slip_x_sum);
    putf(a + 0x88, t->slip_y_sum);
    putf(a + 0x8c, t->slip_sum);
    puti(a + 0x90, t->slip_count);
    putf(a + 0x94, t->sin_camber);
    puti(a + 0x98, t->kind);
    putf(a + 0x9c, t->c_rr);
    putf(a + 0xa0, t->f_rr);
    putf(a + 0xa4, t->abs_wr);
    putf(a + 0xa8, t->p_slide);
    putf(a + 0xac, t->p_roll);
    putf(a + 0xb0, t->fx);
    putf(a + 0xb4, t->fy);
    putf(a + 0xb8, t->one_minus_g);
    putf(a + 0xbc, t->neg_vy);
    putf(a + 0xc0, t->slip_v);
    *(uint8_t *)(uintptr_t)(a + 0x110) = t->skid_active;
}

static void state_get(uint32_t a, TyreState *t)
{
    double *head[17] = {&t->cold_pressure, &t->opt_pressure, &t->tread_cap, &t->carcass_cap,
                        &t->mu_x0, &t->mu_y0, &t->load_sens, &t->load_cap, &t->ca_a, &t->ca_b,
                        &t->stiff_cap, &t->ck_ratio, &t->wear_a, &t->wear_b, &t->conductance,
                        &t->opt_temp, &t->max_temp};
    for (int i = 0; i < 17; i++)
        *head[i] = getf(a + 4u * (uint32_t)i);
    t->wheel = geti(a + 0x44);
    t->rec = &tyre_records[(uint32_t)(geti(a + 0x48) - (int32_t)REC_BASE) / 0x68u];
    t->grip_scale = getf(a + 0x50);
    t->grip = getf(a + 0x54);
    t->mu_x = getf(a + 0x58);
    t->mu_y = getf(a + 0x5c);
    for (int i = 0; i < 3; i++) {
        t->t_tread[i] = getf(a + 0x60 + 4u * (uint32_t)i);
        t->t_carcass[i] = getf(a + 0x6c + 4u * (uint32_t)i);
    }
    t->pf = getf(a + 0x78);
    t->hot_pressure = getf(a + 0x7c);
    t->kz = getf(a + 0x80);
    t->slip_x_sum = getf(a + 0x84);
    t->slip_y_sum = getf(a + 0x88);
    t->slip_sum = getf(a + 0x8c);
    t->slip_count = geti(a + 0x90);
    t->sin_camber = getf(a + 0x94);
    t->kind = geti(a + 0x98);
    t->c_rr = getf(a + 0x9c);
    t->f_rr = getf(a + 0xa0);
    t->abs_wr = getf(a + 0xa4);
    t->p_slide = getf(a + 0xa8);
    t->p_roll = getf(a + 0xac);
    t->fx = getf(a + 0xb0);
    t->fy = getf(a + 0xb4);
    t->one_minus_g = getf(a + 0xb8);
    t->neg_vy = getf(a + 0xbc);
    t->slip_v = getf(a + 0xc0);
    t->skid_active = *(uint8_t *)(uintptr_t)(a + 0x110) != 0;
}

/* A random but plausible tyre state on wheel w. */
static void random_state(TyreState *t, int w)
{
    int rec = w < 2 ? irand(2) : 2 + irand(4);
    tyre_state_init(t, w, &tyre_records[rec], irand(4));
    t->kind = irand(TYRE_SURFACES);
    t->cold_pressure = uni(14, 34);
    for (int i = 0; i < 3; i++) {
        t->t_tread[i] = uni(280, 520);
        t->t_carcass[i] = uni(280, 520);
    }
    t->hot_pressure = uni(14, 40);
    t->pf = 0.25 + t->hot_pressure / 32;
    t->kz = tyre_surface(t->kind)->k[1] * t->pf;
    t->c_rr = uni(0, 0.5);
    t->grip = uni(0.05, 1.1);
    t->grip_scale = uni(0.8, 1.0);
    t->slip_count = irand(10);
    t->slip_x_sum = uni(-20, 20);
    t->slip_y_sum = uni(-20, 20);
    t->slip_sum = uni(0, 30);
    t->sin_camber = uni(-0.25, 0.25);
    t->f_rr = uni(0, 300);
    t->abs_wr = uni(0, 80);
    t->fx = uni(-8000, 8000);
    t->fy = uni(-8000, 8000);
    t->one_minus_g = uni(0, 1);
    t->neg_vy = uni(-20, 20);
    t->slip_v = uni(-30, 30);
    t->skid_active = irand(2);
}

/* ---- (a) tables ---- */
static int diff_tables(void)
{
    FUN_0049e530();
    FUN_0049e960();
    tyre_tables_init();
    DiffStat st[] = {{"records", 0, 0, 0, 0, 0}, {"class mu", 0, 0, 0, 0, 0},
                     {"surfaces", 0, 0, 0, 0, 0}, {"T_F", 0, 0, 0, 0, 0},
                     {"T_T", 0, 0, 0, 0, 0}, {"T_G", 0, 0, 1e-7, 0, 0},
                     {"camber grip", 0, 0, 1e-7, 0, 0}, {"table headers", 0, 0, 0, 0, 0}};
    for (int r = 0; r < TYRE_RECORDS; r++) {
        const double *v = &tyre_records[r].radius;
        for (int i = 0; i < 25; i++)
            diff_stat_add(&st[0], r * 100 + i,
                          getf(REC_BASE + 0x68u * (uint32_t)r + 4u * (uint32_t)i), v[i]);
    }
    for (int i = 0; i < 16; i++)
        diff_stat_add(&st[1], i, getf(0x55d330 + 4u * (uint32_t)i), (&tyre_class_mu[0][0][0])[i]);
    for (int k = 0; k < TYRE_SURFACES; k++) {
        const TyreSurface *s = &tyre_surfaces[k];
        uint32_t o = 4u * (uint32_t)k;
        double ref[] = {getf(0x558e40 + o), getf(0x558e88 + o), getf(0x55b8b8 + o),
                        getf(0x55b558 + o), getf(0x55b558 + 0x48 + o), getf(0x55b5e8 + o),
                        getf(0x55b5e8 + 0x48 + o), getf(0x55b678 + o), getf(0x55b678 + 0x48 + o),
                        getf(0x55b708 + o), getf(0x55b708 + 0x48 + o), getf(0x55b828 + o),
                        getf(0x55b870 + o), getf(0x56c378 + o), geti(0x559208 + o),
                        *(uint8_t *)(uintptr_t)(0x56c3c0 + (uint32_t)k)};
        double val[] = {s->grip, s->heat, s->hardness, s->k[0], s->k[1], s->v[0], s->v[1],
                        s->d[0], s->d[1], s->mu[0], s->mu[1], s->rr0, s->rr2, s->dust_weight,
                        s->sound_group, s->marks};
        for (int i = 0; i < 16; i++)
            diff_stat_add(&st[2], k * 100 + i, ref[i], val[i]);
    }
    struct { const RTable *t; uint32_t a; int stat, n; } tabs[] = {
        {&tyre_curve_force, 0x55bf78, 3, 315}, {&tyre_curve_trail, 0x55ba80, 4, 315},
        {&tyre_curve_blend, 0x55c470, 5, 315}, {&tyre_camber_grip[0], 0x55b910, 6, 41},
        {&tyre_camber_grip[1], 0x55b9c0, 6, 41}};
    for (int t = 0; t < 5; t++) {
        for (int i = 0; i < tabs[t].n; i++)
            diff_stat_add(&st[tabs[t].stat], t * 1000 + i, getf(tabs[t].a + 12 + 4u * (uint32_t)i),
                          tabs[t].t->y[i]);
        diff_stat_add(&st[7], t * 10, getf(tabs[t].a), tabs[t].t->x0);
        diff_stat_add(&st[7], t * 10 + 1, getf(tabs[t].a + 4), tabs[t].t->inv_dx);
        diff_stat_add(&st[7], t * 10 + 2, geti(tabs[t].a + 8), tabs[t].t->n);
    }
    printf("(a) tables\n");
    return diff_stat_report(st, (int)(sizeof st / sizeof st[0]));
}

/* ---- (b) force law ---- */
static float g_rr_cell[4], g_brake_cell;

static int diff_force(long cases)
{
    enum { O_STICK, O_FX, O_FY, O_FZ, O_RRT, O_SCALE, O_MUX, O_MUY, O_SX, O_SY, O_S, O_FRR, O_STATE,
           O_ALPHA, O_SFZ, O_SFY, O_MZ, O_SPARK, O_MODE, O_COUNT, O_N };
    DiffStat st[O_N] = {
        {"f_stick", 0, 0, 1e-5, 0, 0}, {"fx", 0, 0, 1e-5, 0, 0}, {"fy", 0, 0, 1e-5, 0, 0},
        {"fz", 0, 0, 1e-5, 0, 0}, {"rr_torque", 0, 0, 1e-5, 0, 0},
        {"stick_scale", 0, 0, 1e-5, 0, 0},
        {"mu_x (+58)", 0, 0, 1e-5, 0, 0}, {"mu_y (+5c)", 0, 0, 1e-5, 0, 0},
        {"slip_x sum (+84)", 0, 0, 1e-5, 0, 0}, {"slip_y sum (+88)", 0, 0, 1e-5, 0, 0},
        {"slip sum (+8c)", 0, 0, 1e-5, 0, 0}, {"f_rr (+a0)", 0, 0, 1e-5, 0, 0},
        {"other state fields", 0, 0, 1e-5, 0, 0}, {"steer alpha", 0, 0, 1e-5, 0, 0},
        {"steer fz", 0, 0, 1e-5, 0, 0}, {"steer fy", 0, 0, 1e-5, 0, 0},
        {"steer mz", 0, 0, 1e-5, 0, 0}, {"sparks flag+v", 0, 0, 0, 0, 0},
        {"stick mode", 0, 0, 0, 0, 0}, {"steer count", 0, 0, 0, 0, 0}};
    long skipped = 0, modes[3] = {0}, rim = 0, nocontact = 0, sparks = 0;
    for (int w = 0; w < 4; w++)
        *(uint32_t *)(uintptr_t)(0x78a7a8 + 4u * (uint32_t)w) = (uint32_t)(uintptr_t)&g_rr_cell[w];
    *(uint32_t *)0x7be714 = (uint32_t)(uintptr_t)&g_brake_cell;

    for (long c = 0; c < cases; c++) {
        int w = irand(4);
        uint32_t a = TYRE_BASE + TYRE_STRIDE * (uint32_t)w;
        TyreState t;
        random_state(&t, w);
        state_put(a, &t);
        state_get(a, &t);

        TyreForceIn in;
        bool slow = irand(4) == 0;
        double vs = slow ? 0.6 : 60.0;
        in.vx = uni(-vs, vs);
        in.vy = uni(-vs / 3, vs / 3);
        in.vn = uni(-3, 3);
        in.wr = in.vx + (irand(3) ? uni(-vs / 10, vs / 10) : uni(-vs / 2, vs / 2));
        in.defl = irand(5) == 0 ? uni(0, 0.02) : -uni(0, 0.06) * urand();
        in.rim_pen = irand(4) == 0 ? -uni(0, 0.02) : 0.0;
        in.sin_camber = uni(-0.25, 0.25);
        double dr = irand(2) ? 0.012 : 0.03;
        in.dx = uni(-dr, dr);
        in.dy = uni(-dr, dr);
        in.brake = irand(3) ? uni(0, 1) : 1.0;
        /* the original's inputs are floats */
        in.vx = (float)in.vx; in.vy = (float)in.vy; in.vn = (float)in.vn; in.wr = (float)in.wr;
        in.defl = (float)in.defl; in.rim_pen = (float)in.rim_pen;
        in.sin_camber = (float)in.sin_camber; in.dx = (float)in.dx; in.dy = (float)in.dy;
        in.brake = (float)in.brake;
        double ssum = fabs(in.vy) + fabs(in.wr - in.vx) + fabs(in.wr);
        if (in.defl < 0 && fabs(ssum - 1.3) < 1e-5) {
            skipped++;
            continue;
        }

        /* original */
        float p1 = 0, p2 = 0, p3 = 0, p4 = 0;
        g_rr_cell[w] = 0;
        g_brake_cell = (float)in.brake;
        *(int32_t *)0x78a828 = -1;
        *(float *)0x78aaf4 = 0;
        *(uint8_t *)0x6dbfc4 = 0;
        *(float *)0x6cf438 = 0;
        *(float *)0x6cf43c = 0;
        float *acc = (float *)0x78ae38; /* α[2], Fz[2], Fy[2], Mz[2] (FUN_004a4640) */
        for (int i = 0; i < 8; i++)
            acc[i] = 0;
        int32_t *cnt = (int32_t *)0x55d2d0;
        cnt[0] = cnt[1] = 0;
        float sg = (float)in.sin_camber;
        uint32_t sgbits;
        memcpy(&sgbits, &sg, 4);
        FUN_004ab2e0((void *)(uintptr_t)a, &p1, &p2, &p3, &p4, (float)in.vx, (float)in.vy,
                     (float)in.vn, (float)in.wr, (float)in.defl, (float)in.rim_pen, sgbits,
                     (float)in.dx, (float)in.dy);
        TyreState ref;
        state_get(a, &ref);

        /* clean */
        TyreForceOut o;
        tyre_gpl_force(&t, &in, &o);

        /* rim spring and damper terms can cancel: scale by their size too */
        const TyreSurface *sf = tyre_surface(t.kind);
        double scale = fmax(fabs(p4), 1.0);
        if (in.rim_pen < 0)
            scale = fmax(scale, fabs(sf->k[0] * in.rim_pen) + fabs(sf->d[0] * in.vn));
        bool contact = in.defl < 0;
        nocontact += !contact;
        rim += in.rim_pen < 0;
#define CMPF(idx, r, v) do { double s_ = fmax(fabs(r), scale); \
        diff_stat_add(&st[idx], c, (r) / s_, (v) / s_); } while (0)
        CMPF(O_STICK, p1, o.f_stick);
        CMPF(O_FX, p2, o.fx);
        CMPF(O_FY, p3, o.fy);
        CMPF(O_FZ, p4, o.fz);
        CMPF(O_RRT, g_rr_cell[w], o.rr_torque);
        int mode = *(int32_t *)0x78a828;
        diff_stat_add(&st[O_MODE], c, mode, o.stick_mode);
        if (mode >= 0 && mode < 3)
            modes[mode]++;
        if (mode == 1 && o.stick_mode == 1)
            diff_stat_add(&st[O_SCALE], c, *(float *)0x78aaf4, o.stick_scale);
        bool spark = *(uint8_t *)0x6dbfc4 != 0;
        sparks += spark;
        diff_stat_add(&st[O_SPARK], c, spark, o.sparks);
        if (spark && o.sparks) {
            diff_stat_add(&st[O_SPARK], c, *(float *)0x6cf438, o.spark_vx);
            diff_stat_add(&st[O_SPARK], c, *(float *)0x6cf43c, o.spark_vy);
        }
        if (contact) {
            diff_stat_add(&st[O_MUX], c, ref.mu_x, t.mu_x);
            diff_stat_add(&st[O_MUY], c, ref.mu_y, t.mu_y);
        }
        double sref = fmax(fabs(ref.slip_x_sum), 1.0);
        diff_stat_add(&st[O_SX], c, ref.slip_x_sum / sref, t.slip_x_sum / sref);
        sref = fmax(fabs(ref.slip_y_sum), 1.0);
        diff_stat_add(&st[O_SY], c, ref.slip_y_sum / sref, t.slip_y_sum / sref);
        sref = fmax(fabs(ref.slip_sum), 1.0);
        diff_stat_add(&st[O_S], c, ref.slip_sum / sref, t.slip_sum / sref);
        CMPF(O_FRR, ref.f_rr, t.f_rr);
        CMPF(O_STATE, ref.fx, t.fx);
        CMPF(O_STATE, ref.fy, t.fy);
        diff_stat_add(&st[O_STATE], c, ref.slip_count, t.slip_count);
        diff_stat_add(&st[O_STATE], c, ref.kind, t.kind);
        diff_stat_add(&st[O_STATE], c, ref.sin_camber, t.sin_camber);
        diff_stat_add(&st[O_STATE], c, ref.one_minus_g, t.one_minus_g);
        double vsc = fmax(fabs(ref.slip_v), 1.0);
        diff_stat_add(&st[O_STATE], c, ref.slip_v / vsc, t.slip_v / vsc);
        diff_stat_add(&st[O_STATE], c, ref.neg_vy / vsc, t.neg_vy / vsc);
        diff_stat_add(&st[O_STATE], c, ref.abs_wr / vsc, t.abs_wr / vsc);
        if (w < 2) {
            diff_stat_add(&st[O_COUNT], c, cnt[w], o.steer_valid);
            diff_stat_add(&st[O_ALPHA], c, acc[w], o.steer_alpha);
            CMPF(O_SFZ, acc[2 + w], o.steer_fz);
            CMPF(O_SFY, acc[4 + w], o.steer_fy);
            CMPF(O_MZ, acc[6 + w], o.steer_mz);
        }
#undef CMPF
    }
    printf("(b) force law FUN_004ab2e0: %ld cases (%ld no contact, %ld rim, modes %ld/%ld/%ld, "
           "%ld sparks, %ld skipped at the 1.3 m/s threshold)\n", cases, nocontact, rim, modes[0],
           modes[1], modes[2], sparks, skipped);
    return diff_stat_report(st, O_N);
}

/* ---- (c) thermal model ---- */
static int diff_thermal(long cases)
{
    enum { T_TREAD, T_CARC, T_PHOT, T_PF, T_KZ, T_CRR, T_GRIP, T_PS, T_PR, T_AVG, T_N };
    DiffStat st[T_N] = {
        {"tread temps", 0, 0, 1e-5, 0, 0}, {"carcass temps", 0, 0, 1e-5, 0, 0},
        {"hot pressure", 0, 0, 1e-5, 0, 0}, {"pf", 0, 0, 1e-5, 0, 0}, {"kz", 0, 0, 1e-5, 0, 0},
        {"c_rr", 0, 0, 1e-5, 0, 0}, {"grip", 0, 0, 1e-5, 0, 0}, {"p_slide", 0, 0, 1e-5, 0, 0},
        {"p_roll", 0, 0, 1e-5, 0, 0}, {"slip averages", 0, 0, 1e-5, 0, 0}};
    /* no effects object on the player's car: the original then skips the dust/skid/smoke code
     * including the skid-mark flag (+0x110), so effects are not compared */
    uint32_t car = 0x6bf080u + (uint32_t)*(int16_t *)0x5fcb5a * 0x182u * 4u;
    uint32_t saved_fx = *(uint32_t *)(uintptr_t)(car + 0xc3 * 4);
    *(uint32_t *)(uintptr_t)(car + 0xc3 * 4) = 0;
    double dt = 1.0 / taskGetRate();
    for (long c = 0; c < cases; c++) {
        int w = irand(4);
        uint32_t a = TYRE_BASE + TYRE_STRIDE * (uint32_t)w;
        TyreState t;
        random_state(&t, w);
        if (irand(4) == 0) /* exercise the tread clamp */
            t.fy = uni(-60000, 60000);
        state_put(a, &t);
        state_get(a, &t);
        float speed = (float)uni(0, 90);
        *(float *)0x79b8c4 = speed;
        FUN_004abbf0((void *)(uintptr_t)a);
        TyreState ref;
        state_get(a, &ref);
        tyre_gpl_slow_update(&t, speed, dt, NULL);
        for (int i = 0; i < 3; i++) {
            diff_stat_add(&st[T_TREAD], c, ref.t_tread[i] / 300, t.t_tread[i] / 300);
            diff_stat_add(&st[T_CARC], c, ref.t_carcass[i] / 300, t.t_carcass[i] / 300);
        }
        diff_stat_add(&st[T_PHOT], c, ref.hot_pressure, t.hot_pressure);
        diff_stat_add(&st[T_PF], c, ref.pf, t.pf);
        diff_stat_add(&st[T_KZ], c, ref.kz / 1e5, t.kz / 1e5);
        diff_stat_add(&st[T_CRR], c, ref.c_rr, t.c_rr);
        diff_stat_add(&st[T_GRIP], c, ref.grip, t.grip);
        double ps = fmax(ref.p_slide, 1.0), pr = fmax(ref.p_roll, 1.0);
        diff_stat_add(&st[T_PS], c, ref.p_slide / ps, t.p_slide / ps);
        diff_stat_add(&st[T_PR], c, ref.p_roll / pr, t.p_roll / pr);
        double sx = fmax(fabs(ref.slip_x_sum), 1), sy = fmax(fabs(ref.slip_y_sum), 1),
               ss = fmax(fabs(ref.slip_sum), 1);
        diff_stat_add(&st[T_AVG], c, ref.slip_x_sum / sx, t.slip_x_sum / sx);
        diff_stat_add(&st[T_AVG], c, ref.slip_y_sum / sy, t.slip_y_sum / sy);
        diff_stat_add(&st[T_AVG], c, ref.slip_sum / ss, t.slip_sum / ss);
    }
    *(uint32_t *)(uintptr_t)(car + 0xc3 * 4) = saved_fx;
    printf("(c) thermal model FUN_004abbf0: %ld cases, dt = 1/%d (temperatures relative to 300 K, "
           "kz to 1e5 N/m)\n", cases, taskGetRate());
    return diff_stat_report(st, T_N);
}

/* ---- (d) wheel contact on the real player car ---- */
static int skip_texture(void *texture, void *file) { (void)texture; (void)file; return 1; }
static int texture_size(void *texture) { (void)texture; return 1; }

/* The start-up of gplsim's sim_start (main.c), without the setup file and the controls. */
static bool start_car(void)
{
    *(uint32_t *)0x866dc0 = (uint32_t)(uintptr_t)skip_texture;
    *(uint32_t *)0x867630 = (uint32_t)(uintptr_t)skip_texture;
    *(uint32_t *)0x866dd0 = (uint32_t)(uintptr_t)texture_size;
    *(uint32_t *)0x86a098 = (uint32_t)(uintptr_t)texture_size;
    rndSeed(0x2545f491);
    psys_set_dir("tracks/daytona");
    psys_add_library("tracks/daytona/daytona.dat");
    if (!FUN_0045f5c0("daytona.trk"))
        return false;
    if (!FUN_004c9990((undefined4 *)0x78aeb4, "daytona.3do"))
        return false;
    FUN_004650d0((uint *)(uintptr_t)*(uint32_t *)(*(uint32_t *)0x78aeb4 + 0xe * 4));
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
        return false;
    FUN_0046b9b0((int)car);
    FUN_004a1ac0();
    FUN_004a1ae0();
    FUN_004a1be0();
    FUN_004a1c10(4004.30f, 9.5f);
    return true;
}

/* Body working fields of the multibody are handles (slots holding the address of a float cell);
 * only cells in [0x79bd38, 0x79f3e8) are variables and may be written. */
static float cellf(uint32_t handle_addr) { return getf(*(uint32_t *)(uintptr_t)handle_addr); }
static void cellput(uint32_t handle_addr, double v)
{
    uint32_t cell = *(uint32_t *)(uintptr_t)handle_addr;
    if (cell >= 0x79bd38u && cell < 0x79f3e8u)
        putf(cell, v);
}
static RV3 v3f(uint32_t a) { return rv3(cellf(a), cellf(a + 4), cellf(a + 8)); }

static int diff_contact(long cases)
{
    enum { C_F, C_T, C_FW, C_P, C_V, C_IMP, C_ANCH, C_KIND, C_N };
    DiffStat st[C_N] = {
        {"force (joint frame)", 0, 0, 1e-4, 0, 0}, {"torque (joint frame)", 0, 0, 1e-4, 0, 0},
        {"force (world)", 0, 0, 1e-4, 0, 0}, {"contact point", 0, 0, 1e-5, 0, 0},
        {"contact velocity", 0, 0, 1e-5, 0, 0}, {"impact", 0, 0, 1e-4, 0, 0},
        {"anchor", 0, 0, 1e-5, 0, 0}, {"kind", 0, 0, 0, 0, 0}};
    if (!start_car()) {
        printf("(d) contact: cannot start the player car (no game data?), skipped\n");
        return 0;
    }
    for (int w = 0; w < 4; w++)
        *(uint32_t *)(uintptr_t)(0x78a7a8 + 4u * (uint32_t)w) = (uint32_t)(uintptr_t)&g_rr_cell[w];
    *(uint32_t *)0x7be714 = (uint32_t)(uintptr_t)&g_brake_cell;
    long skipped = 0, halfidx = 0, modes[3] = {0};
    for (long c = 0; c < cases; c++) {
        int w = irand(4);
        uint32_t body = *(uint32_t *)(uintptr_t)(0x78a9c8 + 4u * (uint32_t)w);
        uint32_t parent = *(uint32_t *)(uintptr_t)(body + 0x6c);
        uint32_t slider = w < 2 ? parent : body;
        uint32_t ts = TYRE_BASE + TYRE_STRIDE * (uint32_t)w;
        /* random wheel motion: travel, steer, velocities and spin (written into the body cells) */
        cellput(slider + 0x2d4, uni(-0.05, 0.05));
        if (w < 2)
            cellput(parent + 0x35c, uni(-0.3, 0.3));
        for (int i = 0; i < 3; i++) {
            cellput(body + 0x3cc + 4u * (uint32_t)i, uni(-40, 40) * (i == 0 ? 1 : 0.2));
            cellput(parent + 0x3d8 + 4u * (uint32_t)i, uni(-3, 3));
        }
        bool slow = irand(4) == 0;
        if (slow)
            for (int i = 0; i < 3; i++)
                cellput(body + 0x3cc + 4u * (uint32_t)i, uni(-0.4, 0.4));
        cellput(body + 0x394, uni(-150, 150) * (slow ? 0.003 : 1));
        /* random tyre state */
        TyreState t;
        random_state(&t, w);
        t.rec = &tyre_records[(uint32_t)(geti(ts + 0x48) - (int32_t)REC_BASE) / 0x68u];
        state_put(ts, &t);
        state_get(ts, &t);
        /* move the wheel centre near the origin: at the car's world position (≈ 600 m) the
         * original's float coordinates alone cost ~3e-5 m in the deflection and anchor
         * distances, which would hide formula errors */
        for (int i = 0; i < 3; i++)
            cellput(body + 0x32c + 4u * (uint32_t)i, i == 2 ? uni(0.2, 0.5) : uni(-1, 1));
        /* plane through the wheel's contact region, tilted, random kind */
        RV3 centre = v3f(body + 0x32c);
        RV3 n = rv3_norm(rv3(uni(-0.3, 0.3), uni(-0.3, 0.3), 1));
        n = rv3((float)n.x, (float)n.y, (float)n.z);
        double h = t.rec->rim_radius + t.rec->sidewall + uni(-0.13, 0.02);
        RacePlane pl = {n, (float)(h - rv3_dot(n, centre)), irand(TYRE_SURFACES)};
        float anchor[5];
        for (int i = 0; i < 3; i++)
            anchor[i] = (float)(rv3_get(centre, i) + uni(-0.02, 0.02) - (i == 2 ? h : 0));
        anchor[3] = anchor[4] = 0;
        g_brake_cell = (float)uni(0, 1);

        /* clean inputs from the same cells (before the original's block runs) */
        TyreWheelPose p;
        p.centre = centre;
        for (int r = 0; r < 3; r++)
            for (int k = 0; k < 3; k++)
                p.frame.m[r][k] = cellf(body + 0x308 + 4u * (uint32_t)(3 * r + k));
        p.v_lin = v3f(body + 0x3cc);
        p.w_parent = v3f(parent + 0x3d8);
        p.spin = cellf(body + 0x394);
        tyre_wheel_angles(w, cellf(slider + 0x2d4), cellf(0x78a9b0 + 4u * (uint32_t)w),
                          cellf(0x78a7d8 + 4u * (uint32_t)w), cellf(0x78aa18 + 4u * (uint32_t)w),
                          cellf(0x78a874), w < 2 ? cellf(parent + 0x35c) : 0.0, &p.camber, &p.toe);
        RV3 anch = rv3(anchor[0], anchor[1], anchor[2]);

        /* original */
        float fw[3], cp[3];
        float acc0[6];
        for (int i = 0; i < 6; i++) {
            cellput(body + 0x39c + 4u * (uint32_t)i, 0.0);
            acc0[i] = cellf(body + 0x39c + 4u * (uint32_t)i);
        }
        uint32_t nb[3], db, kb = (uint32_t)pl.kind;
        float nf[3] = {(float)n.x, (float)n.y, (float)n.z}, df = (float)pl.d;
        memcpy(nb, nf, 12);
        memcpy(&db, &df, 4);
        float imp = (float)FUN_0049e300(fw, cp, anchor, w, nb[0], nb[1], nb[2], db, kb);
        int mode = *(int32_t *)0x78a828;
        float facc[6];
        for (int i = 0; i < 6; i++)
            facc[i] = cellf(body + 0x39c + 4u * (uint32_t)i) - acc0[i];

        TyreContactOut o;
        double sum0 = t.slip_sum;
        tyre_contact(&t, &tyre_model_gpl, &p, &pl, &anch, g_brake_cell, 1.0 / 288.0, &o);
        if (getenv("DIFF_TYRE_VERBOSE") && (c < 4 || c == atol(getenv("DIFF_TYRE_VERBOSE"))))
            printf("w%d mode %d/%d fw %g %g %g / %g %g %g  cp %g %g %g / %g %g %g  acc %g %g %g / "
                   "%g %g %g  centre %g %g %g h %g\n", w, mode, o.tyre.stick_mode, fw[0], fw[1],
                   fw[2], o.force_world.x, o.force_world.y, o.force_world.z, cp[0], cp[1], cp[2],
                   o.contact.x, o.contact.y, o.contact.z, facc[0], facc[1], facc[2],
                   o.force_local.x, o.force_local.y, o.force_local.z, centre.x, centre.y,
                   centre.z, h);
        /* 0x4a7feb is discontinuous where the rounded index switches (f = i + 0.5, the forward
         * difference changes segment): skip contacts whose slip lands there */
        double sn = t.slip_sum - sum0;
        double fi = (sn + (double)-31.4f * -1.0) * 5.0, fc = (t.sin_camber + 0.2f) * 100.0;
        if (fabs(fi - floor(fi) - 0.5) < 1e-3 || fabs(fc - floor(fc) - 0.5) < 1e-3) {
            halfidx++;
            continue;
        }
        if (mode != o.tyre.stick_mode) {
            skipped++;
            continue;
        }
        if (mode >= 0 && mode < 3)
            modes[mode]++;
        /* the original's float wheel height (~1e-7 m) times the tyre stiffness gives an absolute
         * floor of ~0.03 N, hence the 1000 N minimum scale */
        double fs = fmax(fmax(fabs(o.tyre.fz), rv3_len(o.force_world)), 1000.0);
        for (int i = 0; i < 3; i++) {
            diff_stat_add(&st[C_F], c, facc[i] / fs, rv3_get(o.force_local, i) / fs);
            diff_stat_add(&st[C_T], c, facc[3 + i] / fs, rv3_get(o.torque_local, i) / fs);
            diff_stat_add(&st[C_FW], c, fw[i] / fs, rv3_get(o.force_world, i) / fs);
            diff_stat_add(&st[C_P], c, cp[i], rv3_get(o.contact, i));
            diff_stat_add(&st[C_ANCH], c, anchor[i], rv3_get(anch, i));
            double vref = getf(ts + 0xd0 + 4u * (uint32_t)i);
            diff_stat_add(&st[C_V], c, vref / 40, rv3_get(o.contact_vel, i) / 40);
        }
        diff_stat_add(&st[C_IMP], c, imp / fs, o.impact / fs);
        diff_stat_add(&st[C_KIND], c, geti(ts + 0x98), t.kind);
    }
    printf("(d) wheel contact FUN_0049e300 on the Lotus at Daytona: %ld cases (modes %ld/%ld/%ld, "
           "%ld skipped: stick mode flipped, %ld at a table half-index; forces relative to "
           "max(|F|, Fz, 1000 N), velocity to 40 m/s)\n", cases, modes[0], modes[1], modes[2],
           skipped, halfidx);
    return diff_stat_report(st, C_N);
}

/* ---- dump (development aid) ---- */
static void dumpf(const char *name, uint32_t addr, int n)
{
    printf("%s @%#x:", name, addr);
    for (int i = 0; i < n; i++)
        printf("%s %.9g", i % 8 == 0 ? "\n  " : "", getf(addr + 4u * (uint32_t)i));
    printf("\n");
}

int diff_tyre(int argc, char **argv)
{
    diff_boot();
    if (argc > 1 && !strcmp(argv[1], "dump")) {
        for (int r = 0; r < 6; r++) {
            char nm[32];
            snprintf(nm, sizeof nm, "rec%d", r);
            dumpf(nm, REC_BASE + 0x68u * (uint32_t)r, 26);
        }
        dumpf("class mu 0x55d330", 0x55d330, 16);
        dumpf("grip 0x558e40", 0x558e40, 18);
        dumpf("heat 0x558e88", 0x558e88, 18);
        dumpf("hard 0x55b8b8", 0x55b8b8, 18);
        dumpf("mat 0x55b558", 0x55b558, 36);
        dumpf("mat 0x55b5e8", 0x55b5e8, 36);
        dumpf("mat 0x55b678", 0x55b678, 36);
        dumpf("mat 0x55b708", 0x55b708, 36);
        dumpf("rr0 0x55b828", 0x55b828, 18);
        dumpf("rr2 0x55b870", 0x55b870, 18);
        dumpf("56c378", 0x56c378, 18);
        return 0;
    }
    long cases = argc > 1 ? atol(argv[1]) : 200000;
    if (argc > 2)
        rng_state = strtoull(argv[2], NULL, 0) | 1;
    int bad = 0;
    bad += diff_tables();
    bad += diff_force(cases);
    bad += diff_thermal(cases);
    bad += diff_contact(cases / 4);
    printf("diff tyre: %s\n", bad ? "FAIL" : "ok");
    return bad ? 1 : 0;
}
