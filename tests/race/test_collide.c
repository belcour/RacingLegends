/* race/collide: shapes, sphere/box tests and their hint rules, the contact force law, proxy
 * bodies hitting a synthetic wall (rebound, no tunnelling, no energy gain at 288 and 1152 Hz),
 * two cars side by side and rear-end, resting contact, impact events, and the clean Lotus driven
 * into a wall through the CollideCarLink. Needs no game data. */
#include "race/collide.h"
#include "race/world.h"
#include "test.h"

#include <string.h>

#define LOTUS 5

/* ---- synthetic geometry ------------------------------------------------------------------ */

typedef struct Geom {
    int n;
    CollideHull hull[8];
} Geom;

static CollideHull slab(uint32_t id, double x0, double x1, double y0, double y1, double z0,
                        double z1, int kind)
{
    CollideHull h;
    memset(&h, 0, sizeof h);
    h.id = id;
    h.nplanes = 6;
    CollidePlane p[6] = {
        {{0, 0, 1}, -z1, (uint32_t)kind},  {{1, 0, 0}, -x1, (uint32_t)kind},
        {{-1, 0, 0}, x0, (uint32_t)kind},  {{0, 1, 0}, -y1, (uint32_t)kind},
        {{0, -1, 0}, y0, (uint32_t)kind},  {{0, 0, -1}, z0, (uint32_t)kind},
    };
    memcpy(h.plane, p, sizeof p);
    return h;
}

static int geom_query(void *user, RV3 c, double r, CollideHull *out, int max)
{
    const Geom *g = user;
    int n = 0;
    for (int i = 0; i < g->n && n < max; i++) {
        /* cheap cull: skip hulls a plane of which separates the query sphere */
        bool sep = false;
        for (int k = 0; k < g->hull[i].nplanes; k++)
            if (rv3_dot(g->hull[i].plane[k].n, c) + g->hull[i].plane[k].d > r)
                sep = true;
        if (!sep)
            out[n++] = g->hull[i];
    }
    return n;
}

/* ---- proxy world stepping (the original's stage order) ----------------------------------- */

static CollideBody g_body[4];

static void proxies_gravity(CollideWorld *w, bool gravity)
{
    for (int i = 0; i < w->ncars; i++)
        if (w->car[i].body) {
            if (gravity)
                collide_body_gravity(w->car[i].body);
        }
}

static void world_step(CollideWorld *w, double dt, bool gravity)
{
    for (int i = 0; i < w->ncars; i++)
        if (w->car[i].body)
            collide_body_predict(w->car[i].body, dt);
    collide_eval(w);
    proxies_gravity(w, gravity);
    for (int i = 0; i < w->ncars; i++)
        if (w->car[i].body)
            collide_body_correct(w->car[i].body, dt);
    collide_eval(w);
    proxies_gravity(w, gravity);
    for (int i = 0; i < w->ncars; i++)
        if (w->car[i].body)
            collide_body_commit(w->car[i].body);
}

static double kinetic(const CollideBody *b)
{
    double e = 0.5 * b->mass * rv3_dot(b->vel, b->vel);
    for (int k = 0; k < 3; k++) {
        double wk = rv3_get(b->omega, k);
        e += 0.5 * b->inertia[k] * wk * wk;
    }
    return e;
}

static int add_proxy(CollideWorld *w, int slot, RV3 pos, RV3 vel)
{
    int i = collide_add_car(w, carspec_get(LOTUS), false);
    collide_body_init(&g_body[slot], &w->car[i].shape);
    collide_body_set(&g_body[slot], pos, rquat_identity(), vel, rv3(0, 0, 0));
    w->car[i].body = &g_body[slot];
    return i;
}

/* ---- tests ------------------------------------------------------------------------------- */

static void test_shape(void)
{
    CollideShape s;
    collide_shape_init(&s, carspec_get(LOTUS), true);
    CHECK_NEAR(s.body_box.hi[0], 2.24 + 0.147, 1e-6);
    CHECK_NEAR(s.body_box.lo[0], -1.043 - 0.19, 1e-6);
    CHECK_NEAR(s.wheel[0].r, 0.43, 1e-6);
    CHECK_NEAR(s.wheel[3].r, 0.46, 1e-6);
    CHECK(s.wheel[0].c.y > 0 && s.wheel[1].c.y < 0 && s.wheel[2].c.x < 0);
    CHECK(s.mass > 500 && s.mass < 800);
    CHECK(s.inertia[0] > 0 && s.inertia[1] > s.inertia[0] && s.inertia[2] > s.inertia[0]);
    /* every body sphere centre is inside the body hull, the nose tip is too */
    for (int i = 0; i < COLLIDE_BODY_SPHERES; i++)
        for (int k = 0; k < s.hull[COLLIDE_HULL_BODY].nplanes; k++) {
            const CollidePlane *p = &s.hull[COLLIDE_HULL_BODY].plane[k];
            CHECK(rv3_dot(p->n, s.body[i].c) + p->d <= 1e-9);
        }
    CHECK(s.hull[COLLIDE_HULL_BODY].nplanes == 7 && s.hull[COLLIDE_HULL_OUTER].nplanes == 6);
}

static void test_sphere_box(void)
{
    CollideHull g = slab(1, -10, 10, -10, 10, -1, 0, 1);
    int hint = -1;
    double sep = 0;
    RV3 c;
    CHECK(!collide_sphere_test(rv3(0, 0, 0.6), 0.5, &g, &hint, &sep, &c));
    CHECK(hint == 0); /* separated by the top */
    sep = 0;
    CHECK(collide_sphere_test(rv3(1, 2, 0.4), 0.5, &g, &hint, &sep, &c));
    CHECK_NEAR(sep, -0.1, 1e-12);
    CHECK_NEAR(c.z, 0.0, 1e-12);
    CHECK_NEAR(c.x, 1.0, 1e-12);
    /* hysteresis on coherent planes: a corner where the other face is 90° away keeps the hint */
    CollideHull k = g;
    for (int i = 0; i < k.nplanes; i++)
        k.plane[i].kind |= COLLIDE_PLANE_COHERENT;
    hint = 0;
    sep = -0.01;
    /* over the +x edge: the side plane is the least penetrated (max) */
    CHECK(collide_sphere_test(rv3(10.2, 0, -0.1), 0.5, &k, &hint, &sep, &c));
    CHECK(hint == 0);             /* side normal · top normal = 0 <= 0.7: hint kept */
    CHECK_NEAR(sep, -0.6, 1e-12); /* the hint's separation */
    CHECK_NEAR(c.z, -0.1 - (-0.3 + 0.5), 1e-12); /* point uses the max distance along the hint */
    /* without the coherent flag the max plane wins */
    hint = 0;
    sep = -0.01;
    CHECK(collide_sphere_test(rv3(10.2, 0, -0.1), 0.5, &g, &hint, &sep, &c));
    CHECK(hint == 1);
    CHECK_NEAR(sep, -0.3, 1e-12);
    /* box */
    CollideBox b = {{-1, -1, 0.1}, {1, 1, 0.5}};
    hint = -1;
    CHECK(!collide_box_test(&b, &g, &hint, &sep));
    b.lo[2] = -0.05;
    CHECK(collide_box_test(&b, &g, &hint, &sep));
    CHECK_NEAR(sep, -0.05, 1e-12);
}

static void test_force_law(void)
{
    RV3 n = rv3(0, 0, 1), F;
    /* metal on asphalt (kind 1): f = −13000·vn − 1.1e6·sep */
    double m = collide_contact_force(16, 1, n, rv3(1, 0, 0), rv3(0, 0, 0), -1.0, 0.0, -0.01, 0.0,
                                     &F);
    CHECK_NEAR(F.z, 13000.0 + 11000.0, 1e-6);
    CHECK_NEAR(m, 24000.0, 1e-6);
    /* sliding: friction capped at μ·f opposite to the motion */
    m = collide_contact_force(16, 1, n, rv3(1, 0, 0), rv3(0, 0, 0), 0.0, 10.0, -0.01, 0.0, &F);
    CHECK_NEAR(F.x, -0.31f * 11000.0, 1e-3);
    CHECK_NEAR(m, 11000.0 + 0.25 * 0.31f * 11000.0, 1e-3);
    /* separating fast: the normal force pulls (not clamped), friction flips sign */
    collide_contact_force(16, 1, n, rv3(1, 0, 0), rv3(0, 0, 0), 2.0, 1.0, -0.001, 0.0, &F);
    CHECK(F.z < 0 && F.x > 0);
}

/* Car-sized proxy flying into a wall (no gravity). */
static void test_wall(double hz)
{
    static Geom g;
    g.n = 1;
    g.hull[0] = slab(7, 5.0, 6.0, -50, 50, -2, 3, 9);
    CollideWorld *w = malloc(collide_world_size());
    collide_world_init(w, geom_query, &g);
    int a = add_proxy(w, 0, rv3(0, 0, 0), rv3(25, 0, 0));
    CollideBody *b = w->car[a].body;
    double dt = 1.0 / hz, e0 = kinetic(b), emax = e0, pen = 0;
    collide_eval(w);
    for (int i = 0; i < (int)(1.0 * hz); i++) {
        collide_tick_begin(w);
        world_step(w, dt, false);
        double e = kinetic(b);
        if (e > emax)
            emax = e;
        for (int s = 0; s < COLLIDE_BODY_SPHERES; s++) {
            RV3 c = rv3_add(b->pos, rm3_mul_v(&b->rot, w->car[a].shape.body[s].c));
            double d = c.x + w->car[a].shape.body[s].r - 5.0;
            if (d > pen)
                pen = d;
        }
        if (i == (int)(0.15 * hz))
            CHECK(w->nimpacts > 0 && w->impact[0].measure > 1000);
    }
    printf("wall %4.0f Hz: v %.3f -> %.3f m/s, KE %.0f -> %.0f J (max %.0f), max penetration "
           "%.4f m\n", hz, 25.0, b->vel.x, e0, kinetic(b), emax, pen);
    CHECK(b->vel.x < 0.0);                 /* rebounds */
    CHECK(emax <= e0 * (1.0 + 1e-9));      /* energy not gained */
    /* no tunnelling: the 1 m wall holds (the original's concrete is soft: K = 1e6 N/m per
     * sphere, so a 90 km/h hit sinks the nose ≈0.3 m in) and the depth converges with the rate */
    CHECK(pen < 0.35);
    CHECK(b->pos.x < 3.0);
    static double pen288;
    if (hz < 300)
        pen288 = pen;
    else
        CHECK(fabs(pen - pen288) < 0.1 * pen288);
    free(w);
}

static void test_cars(void)
{
    static Geom g;
    g.n = 0;
    CollideWorld *w = malloc(collide_world_size());
    collide_world_init(w, geom_query, &g);
    /* rear-end: A at 10 m/s behind B at rest */
    int a = add_proxy(w, 0, rv3(-5, 0, 0), rv3(10, 0, 0));
    int b = add_proxy(w, 1, rv3(0, 0, 0), rv3(0, 0, 0));
    RV3 p0 = rv3_add(g_body[0].p, g_body[1].p);
    double e0 = kinetic(&g_body[0]) + kinetic(&g_body[1]);
    collide_eval(w);
    bool impact_seen = false;
    for (int i = 0; i < 288; i++) {
        collide_tick_begin(w);
        world_step(w, 1.0 / 288, false);
        for (int k = 0; k < w->nimpacts; k++)
            impact_seen |= w->impact[k].other >= 0;
    }
    RV3 p1 = rv3_add(g_body[0].p, g_body[1].p);
    double e1 = kinetic(&g_body[0]) + kinetic(&g_body[1]);
    printf("rear-end: vA %.3f vB %.3f, |dP| %.3g of %.0f, KE %.0f -> %.0f\n", g_body[0].vel.x,
           g_body[1].vel.x, rv3_len(rv3_sub(p1, p0)), rv3_len(p0), e0, e1);
    CHECK(g_body[1].vel.x > 3.0);
    CHECK(g_body[0].vel.x < g_body[1].vel.x);
    CHECK(rv3_len(rv3_sub(p1, p0)) < 1e-6 * rv3_len(p0)); /* action = reaction */
    CHECK(e1 <= e0);
    CHECK(impact_seen);
    int group[COLLIDE_MAX_CARS];
    (void)a;
    (void)b;
    /* side by side: A slides sideways into B */
    collide_world_init(w, geom_query, &g);
    a = add_proxy(w, 0, rv3(0, 1.8, 0), rv3(0, -4, 0));
    b = add_proxy(w, 1, rv3(0, 0, 0), rv3(0, 0, 0));
    collide_eval(w);
    int touching = 0;
    for (int i = 0; i < 288; i++) {
        world_step(w, 1.0 / 288, false);
        if (collide_groups(w, group) == 1)
            touching++;
    }
    printf("side: vA %.3f vB %.3f (touching %d steps)\n", g_body[0].vel.y, g_body[1].vel.y,
           touching);
    CHECK(g_body[1].vel.y < -1.0);
    CHECK(touching > 0);
    free(w);
}

static void test_rest(void)
{
    static Geom g;
    g.n = 1;
    g.hull[0] = slab(3, -100, 100, -100, 100, -2, 0, 1);
    CollideWorld *w = malloc(collide_world_size());
    collide_world_init(w, geom_query, &g);
    int a = add_proxy(w, 0, rv3(0, 0, 0.36), rv3(0, 0, 0));
    CollideBody *b = w->car[a].body;
    collide_eval(w);
    proxies_gravity(w, true);
    double z1 = 0;
    for (int i = 0; i < 288 * 4; i++) {
        world_step(w, 1.0 / 288, true);
        if (i == 288 * 3)
            z1 = b->pos.z;
    }
    printf("rest: z %.5f (drift %.2e over 1 s), |v| %.2e, |w| %.2e\n", b->pos.z, b->pos.z - z1,
           rv3_len(b->vel), rv3_len(b->omega));
    CHECK(fabs(b->pos.z - z1) < 1e-4);
    CHECK(rv3_len(b->vel) < 1e-3);
    CHECK(rv3_len(b->omega) < 1e-3);
    CHECK(!b->knocked);
    free(w);
}

/* The clean Lotus (tyre wheels, multibody) driven into a wall through the link. */
static void test_car_link(int steps)
{
    static Geom g;
    g.n = 2;
    g.hull[0] = slab(1, -100, 100, -100, 100, -2, 0, 1);
    g.hull[1] = slab(2, 6.0, 7.0, -50, 50, -1, 3, 9);
    static RaceFlatGround ground = {0.0, 1};
    CarInit ci;
    memset(&ci, 0, sizeof ci);
    ci.type = LOTUS;
    ci.level = 3;
    ci.surface.query = race_flat_query;
    ci.surface.user = &ground;
    ci.seed = 1;
    Car *car = malloc(car_size());
    CHECK(car_init(car, &ci));
    CollideWorld *w = malloc(collide_world_size());
    collide_world_init(w, geom_query, &g);
    int idx = collide_add_car(w, car->spec, true);
    CollideCarLink link;
    collide_link_init(&link, w, idx, car);
    double st[CAR_STATES];
    car_get_state(car, st);
    double z0 = st[4];
    st[1] = 15.0;
    car_set_state(car, st);
    collide_link_commit(&link);
    double maxf = 0, pen = 0;
    int impacts = 0;
    for (int t = 0; t < 72; t++) {
        ControlsInput in;
        memset(&in, 0, sizeof in);
        in.h_gear = -1;
        static const ControlsGates gates = {true, true, false};
        collide_tick_begin(w);
        car_controls_tick(car, &in, &gates, steps, 1.0 / 36);
        for (int k = 0; k < steps; k++) {
            car_substep(car, 1.0 / 36 / steps);
            collide_link_commit(&link);
            double f = rv3_len(w->car[idx].force);
            if (f > maxf)
                maxf = f;
            CollidePose p;
            collide_pose_from_car(car, &p);
            double nose = p.pos.x + rm3_mul_v(&p.rot, rv3(2.24, 0, 0)).x + 0.147 - 6.0;
            if (nose > pen)
                pen = nose;
        }
        impacts += w->nimpacts;
        car_slow_update(car, 1.0 / 36);
    }
    car_get_state(car, st);
    printf("car link %d steps: vx %.3f, z %.4f (start %.4f), max wall force %.0f N, max nose "
           "penetration %.4f m, impacts %d\n", steps, st[1], st[4], z0, maxf, pen, impacts);
    CHECK(st[1] < 0.5);          /* stopped or bounced */
    CHECK(pen < 0.25);
    CHECK(maxf > 1e4);
    CHECK(impacts > 0);
    CHECK(fabs(st[4] - z0) < 0.05); /* still on its wheels */
    free(w);
    free(car);
}

/* The last block of FUN_004708e0: a wheel touching another car's hull scales the tyre force by
 * both hardnesses and pushes the other car back. */
static void test_wheel_reaction(void)
{
    static Geom g;
    g.n = 0;
    CollideWorld *cw = malloc(collide_world_size());
    collide_world_init(cw, geom_query, &g);
    static RaceFlatGround ground = {0.0, 1};
    static CollideRaceLink link;
    RaceWorldConfig wc;
    memset(&wc, 0, sizeof wc);
    wc.sim = race_sim_classic();
    RaceWorld w;
    CHECK(race_world_init(&w, &wc));
    for (int k = 0; k < 2; k++) {
        CarInit ci;
        memset(&ci, 0, sizeof ci);
        ci.type = LOTUS;
        ci.level = 3;
        ci.position = rv3(k * 5.0, 0.0, 0.0);
        ci.surface.query = race_flat_query;
        ci.surface.user = &ground;
        ci.seed = 7;
        CHECK(race_world_add_car(&w, &ci) == k);
    }
    CHECK(collide_race_attach(&link, cw, w.car, w.ncars, w.player));
    CollideCar *a = &cw->car[0], *b = &cw->car[1];
    a->nwheel[0] = 1;
    a->wheel_other[0][0] = 1;
    a->hardness = 0.5;
    b->hardness = 0.25;
    RV3 f = rv3(100.0, 200.0, 300.0);
    RV3 lever = rv3(0.1, 0.2, 0.3);
    RV3 point = rv3_add(b->pose.pos, lever);
    double scale = w.car[0]->wheel_force(w.car[0]->wheel_force_user, w.car[0], 0, 0, f, point, 17);
    RV3 expect_f = rv3_scale(f, -0.125);
    RV3 expect_t = rv3_cross(lever, expect_f);
    printf("wheel reaction: scale %.3f, force %.1f %.1f %.1f, torque %.1f %.1f %.1f\n", scale,
           link.react_force[1].x, link.react_force[1].y, link.react_force[1].z,
           link.react_torque[1].x, link.react_torque[1].y, link.react_torque[1].z);
    CHECK_NEAR(scale, 0.125, 1e-12);
    CHECK_NEAR(link.react_force[1].x, expect_f.x, 1e-9);
    CHECK_NEAR(link.react_force[1].y, expect_f.y, 1e-9);
    CHECK_NEAR(link.react_force[1].z, expect_f.z, 1e-9);
    CHECK_NEAR(link.react_torque[1].x, expect_t.x, 1e-9);
    CHECK_NEAR(link.react_torque[1].y, expect_t.y, 1e-9);
    CHECK_NEAR(link.react_torque[1].z, expect_t.z, 1e-9);
    race_world_free(&w);
    free(cw);
}

/* race/world: the player rear-ends a non-player car through CollideRaceLink (wrenches through
 * Car.external, impacts to car_impact of both cars). */
static void test_race_world(bool proxy)
{
    static Geom g;
    g.n = 1;
    g.hull[0] = slab(1, -500, 500, -100, 100, -2, 0, 1); /* the road for the body spheres */
    static RaceFlatGround ground = {0.0, 1};
    static CollideRaceLink link;
    CollideWorld *cw = malloc(collide_world_size());
    collide_world_init(cw, geom_query, &g);
    RaceWorldConfig wc;
    memset(&wc, 0, sizeof wc);
    wc.sim = race_sim_classic();
    wc.collide = collide_race_step;
    wc.collide_user = &link;
    RaceWorld w;
    CHECK(race_world_init(&w, &wc));
    for (int k = 0; k < 2; k++) {
        CarInit ci;
        memset(&ci, 0, sizeof ci);
        ci.type = LOTUS;
        ci.level = 3;
        ci.position = rv3(k == 0 ? 0.0 : 4.8, 0.0, 0.0);
        ci.surface.query = race_flat_query;
        ci.surface.user = &ground;
        ci.seed = 7;
        ci.non_player = k == 1;
        CHECK(race_world_add_car(&w, &ci) == k);
    }
    CHECK(collide_race_attach(&link, cw, w.car, w.ncars, w.player));
    static CollideBody body;
    if (proxy) { /* the other car as the original's collision body, seeded from its state */
        CollidePose p;
        collide_pose_from_car(w.car[1], &p);
        const double *r = w.car[1]->readout;
        collide_body_init(&body, &cw->car[1].shape);
        collide_body_set(&body, p.pos, rquat_norm((RQuat){r[6], r[7], r[8], r[9]}), p.vel,
                         p.omega);
        collide_race_set_proxy(&link, 1, &body);
    }
    double st[CAR_STATES];
    car_get_state(w.car[0], st);
    st[1] = 8.0;
    static const int spin[4] = {18, 24, 28, 32};
    for (int k = 0; k < 4; k++)
        st[spin[k]] = 8.0 / w.car[0]->tyre[k].rec->radius;
    car_set_state(w.car[0], st);
    double fmax = 0;
    int both = 0, nimp = 0, wheel_car = 0;
    for (int t = 0; t < 54; t++) {
        race_world_tick(&w, NULL, NULL);
        fmax = fmax > rv3_len(cw->car[0].force) ? fmax : rv3_len(cw->car[0].force);
        for (int k = 0; k < CAR_WHEELS; k++)
            for (int j = 0; j < cw->car[0].nwheel[k]; j++)
                wheel_car += cw->car[0].wheel_other[k][j] >= 0 ? 1 : 0;
        nimp += cw->nimpacts;
        for (int i = 0; i < cw->nimpacts; i++)
            both |= cw->impact[i].other == 1 ? 1 : 0;
    }
    double a[CAR_STATES], b[CAR_STATES];
    car_get_state(w.car[0], a);
    car_get_state(w.car[1], b);
    if (proxy) {
        b[0] = body.pos.x;
        b[1] = body.vel.x;
        printf("  proxy: z %.4f, knocked %d\n", body.pos.z, body.knocked);
        CHECK(body.knocked);
        CHECK(fabs(body.pos.z - cw->car[1].pose.pos.z) < 1e-12);
    }
    printf("race world rear-end (%s): player vx %.3f, other vx %.3f, gap %.3f m, max wrench %.0f N, "
           "impacts %d, wheel-on-car %d\n", proxy ? "other car = proxy body" : "multibody",
           a[1], b[1], b[0] - a[0], fmax, nimp, wheel_car);
    CHECK(b[1] > 1.0);        /* pushed */
    CHECK(a[1] < 8.0 - 1.0);  /* slowed */
    CHECK(b[0] - a[0] > 3.5); /* no interpenetration of the bodies */
    CHECK(both);
    race_world_free(&w);
    free(cw);
}

int main(void)
{
    test_shape();
    test_sphere_box();
    test_force_law();
    test_wall(288.0);
    test_wall(1152.0);
    test_cars();
    test_rest();
    test_car_link(8);
    test_car_link(32);
    test_wheel_reaction();
    test_race_world(false);
    test_race_world(true);
    return test_failures ? 1 : 0;
}
