/* race/collide: collision system (see collide.h; RE notes out/notes/collide.md). */
#include "race/collide.h"

#include "race/tyre.h"
#include "race/world.h"

#include <math.h>
#include <string.h>

/* ---- material tables -------------------------------------------------------------------- */

/* 0x55b4c8: tangential anchor spring, N/m, rows kind 0x10 (metal) and 0x11 (tyre). */
static const float stick_k[2][TYRE_SURFACES] = {
    {-500000.0f, -500000.0f, -500000.0f, -500000.0f, -90000.0f, -90000.0f, -40000.0f, -40000.0f,
     -1500.0f, -500000.0f, -30000.0f, -60000.0f, -30000.0f, -8000.0f, -8000.0f, -500000.0f,
     -500000.0f, -140000.0f},
    {-140000.0f, -140000.0f, -140000.0f, -140000.0f, -90000.0f, -110000.0f, -40000.0f, -60000.0f,
     -1500.0f, -140000.0f, -30000.0f, -75000.0f, -30000.0f, -8000.0f, -8000.0f, -120000.0f,
     -140000.0f, -140000.0f},
};

/* 0x55b798: largest anchor displacement before the anchor is dragged, m. */
static const float anchor_max[2][TYRE_SURFACES] = {
    {0.01f, 0.01f, 0.01f, 0.01f, 0.1f, 0.1f, 0.2f, 0.2f, 0.0f, 0.02f, 0.3f, 0.1f, 0.3f, 0.3f,
     0.3f, 0.03f, 0.01f, 0.04f},
    {0.04f, 0.04f, 0.04f, 0.04f, 0.1f, 0.1f, 0.2f, 0.2f, 0.0f, 0.04f, 0.3f, 0.1f, 0.3f, 0.3f,
     0.3f, 0.04f, 0.04f, 0.04f},
};

static int row_of(int part_kind) { return part_kind == COLLIDE_KIND_TYRE ? 1 : 0; }
static int col_of(int kind) { return kind >= 0 && kind < TYRE_SURFACES ? kind : 0; }

double collide_stick_k(int part_kind, int kind)
{
    return stick_k[row_of(part_kind)][col_of(kind)];
}

double collide_anchor_max(int part_kind, int kind)
{
    return anchor_max[row_of(part_kind)][col_of(kind)];
}

/* ---- shapes ------------------------------------------------------------------------------ */

/* 0x546b78 entries 0–10 (identical for the seven 1967 cars): x, y, z, r. */
static const float body_spheres[COLLIDE_BODY_SPHERES][4] = {
    {2.24f, 0.109f, -0.02f, 0.147f},  {2.24f, -0.109f, -0.02f, 0.147f},
    {1.79f, 0.0f, 0.0f, 0.204f},      {1.247f, 0.136f, 0.022f, 0.227f},
    {1.247f, -0.136f, 0.022f, 0.227f}, {0.657f, 0.0f, 0.068f, 0.272f},
    {0.09f, 0.147f, 0.0f, 0.204f},    {0.09f, -0.147f, 0.0f, 0.204f},
    {-0.113f, 0.0f, 0.328f, 0.158f},  {-0.476f, 0.0f, 0.091f, 0.294f},
    {-1.043f, 0.0f, 0.023f, 0.19f},
};

/* 0x547208: the player's wheel sphere radii. */
static const float player_wheel_r[CAR_WHEELS] = {0.43f, 0.43f, 0.46f, 0.46f};

static void box_empty(CollideBox *b)
{
    for (int k = 0; k < 3; k++) {
        b->lo[k] = 1e20;
        b->hi[k] = -1e20;
    }
}

/* FUN_00407ba0 */
static void box_add(CollideBox *b, const CollideSphere *s)
{
    double c[3] = {s->c.x, s->c.y, s->c.z};
    for (int k = 0; k < 3; k++) {
        if (c[k] - s->r < b->lo[k])
            b->lo[k] = c[k] - s->r;
        if (b->hi[k] < c[k] + s->r)
            b->hi[k] = c[k] + s->r;
    }
}

static CollidePlane plane(double nx, double ny, double nz, double d, uint32_t kind)
{
    CollidePlane p = {rv3(nx, ny, nz), d, kind};
    return p;
}

/* Planes are linked by prepending (FUN_00407f10), so the list runs last-built first. */
static void hull_from_list(CollideHull *h, uint32_t id, const CollidePlane *built, int n)
{
    h->id = id;
    h->nplanes = n;
    for (int i = 0; i < n; i++)
        h->plane[i] = built[n - 1 - i];
}

static void hull_box(CollideHull *h, uint32_t id, const CollideBox *b, uint32_t kind)
{
    CollidePlane p[6] = {
        plane(1, 0, 0, -b->hi[0], kind), plane(-1, 0, 0, b->lo[0], kind),
        plane(0, 1, 0, -b->hi[1], kind), plane(0, -1, 0, b->lo[1], kind),
        plane(0, 0, 1, -b->hi[2], kind), plane(0, 0, -1, b->lo[2], kind),
    };
    hull_from_list(h, id, p, 6);
}

void collide_shape_init(CollideShape *s, const CarSpec *spec, bool player)
{
    memset(s, 0, sizeof *s);
    for (int i = 0; i < COLLIDE_BODY_SPHERES; i++) {
        s->body[i].c = rv3(body_spheres[i][0], body_spheres[i][1], body_spheres[i][2]);
        s->body[i].r = body_spheres[i][3];
        s->body[i].kind = COLLIDE_KIND_METAL;
    }
    box_empty(&s->body_box);
    for (int i = 0; i < COLLIDE_BODY_SPHERES; i++)
        box_add(&s->body_box, &s->body[i]);

    /* FUN_00407cd0: table entries 11–14 (the other cars' wheel spheres) */
    double a = (float)(spec->rear_weight * spec->wheelbase);
    double xr = -((1.0 - spec->rear_weight) * spec->wheelbase);
    CollideSphere entry[CAR_WHEELS];
    for (int w = 0; w < CAR_WHEELS; w++) {
        const TyreRecord *t = &tyre_records[spec->tyre[w] >= 0 && spec->tyre[w] < TYRE_RECORDS
                                                ? spec->tyre[w] : 0];
        double track = spec->track[w / 2];
        double y = t->tread_width - (t->radius + track * -0.5) + 0.1;
        entry[w].c = rv3(w < 2 ? a : xr, (w & 1) ? -y : y,
                         t->radius - spec->cg_height - 0.00547);
        entry[w].r = t->radius;
        entry[w].kind = COLLIDE_KIND_TYRE;
    }
    for (int w = 0; w < CAR_WHEELS; w++) {
        if (player) { /* FUN_004072f0: x and z of the entry, y = ±track/2, r 0x547208 */
            s->wheel[w].c = rv3(entry[w].c.x, ((w & 1) ? -0.5 : 0.5) * spec->track[w / 2],
                                entry[w].c.z);
            s->wheel[w].r = player_wheel_r[w];
            s->wheel[w].kind = COLLIDE_KIND_TYRE;
        } else {
            s->wheel[w] = entry[w];
        }
    }
    s->root_box = s->body_box;
    for (int w = 0; w < CAR_WHEELS; w++)
        box_add(&s->root_box, &s->wheel[w]);

    /* collidee hulls (FUN_00407f10) */
    const CollideBox *bb = &s->body_box;
    double minx = bb->lo[0], maxx = bb->hi[0], maxz = bb->hi[2];
    double zf = maxz - (body_spheres[0][2] + body_spheres[0][3]);
    double lf = sqrt(zf * zf + maxx * maxx);
    double zr = maxz - (body_spheres[10][2] + body_spheres[10][3]);
    double lr = sqrt(zr * zr + minx * minx);
    double fn_x = zf / lf, fn_z = maxx / lf;
    double rn_z = -(minx / lr), rn_x = -(zr / lr);
    CollidePlane body[7] = {
        plane(1, 0, 0, -maxx, COLLIDE_KIND_METAL),        plane(-1, 0, 0, minx, COLLIDE_KIND_METAL),
        plane(0, 1, 0, -bb->hi[1], COLLIDE_KIND_METAL),   plane(0, -1, 0, bb->lo[1], COLLIDE_KIND_METAL),
        plane(fn_x, 0, fn_z, -fn_z * maxz, COLLIDE_KIND_METAL),  /* front top slant */
        plane(rn_x, 0, rn_z, -rn_z * maxz, COLLIDE_KIND_METAL),  /* rear top slant */
        plane(0, 0, -1, bb->lo[2], COLLIDE_KIND_METAL),
    };
    hull_from_list(&s->hull[COLLIDE_HULL_BODY], 1, body, 7);
    CollideBox outer = *bb, front, rear;
    for (int w = 0; w < CAR_WHEELS; w++)
        box_add(&outer, &entry[w]);
    box_empty(&front);
    box_add(&front, &entry[0]);
    box_add(&front, &entry[1]);
    box_empty(&rear);
    box_add(&rear, &entry[2]);
    box_add(&rear, &entry[3]);
    hull_box(&s->hull[COLLIDE_HULL_OUTER], 0, &outer, 0);
    hull_box(&s->hull[COLLIDE_HULL_FRONT], 2, &front, COLLIDE_KIND_TYRE);
    hull_box(&s->hull[COLLIDE_HULL_REAR], 3, &rear, COLLIDE_KIND_TYRE);

    /* proxy mass and inertia (FUN_004072f0 / FUN_00407f10 → FUN_004e3db0) */
    double m = (spec->mass - spec->fuel_capacity * -0.5) + CAR_DRIVER_MASS;
    double b = spec->wheelbase - a;
    double hf = carspec_tyre_radius(spec, 0) - spec->cg_height;
    double hr = carspec_tyre_radius(spec, 2) - spec->cg_height;
    double tf = spec->track[0] * 0.5, tr = spec->track[1] * 0.5;
    double mf = carspec_wheel_mass(spec, 0), mr = carspec_wheel_mass(spec, 2);
    double ix = (hr * hr + tr * tr) * mr + (hf * hf + tf * tf) * mf;
    double iy = (b * b + hr * hr) * mr + (a * a + hf * hf) * mf;
    double iz = (a * a + tf * tf) * mf + (b * b + tr * tr) * mr;
    s->mass = m;
    s->inertia[0] = spec->inertia_k[0] * m + ix + ix;
    s->inertia[1] = spec->inertia_k[1] * m + iy + iy;
    s->inertia[2] = spec->inertia_k[2] * m + iz + iz;
}

/* ---- poses and bodies -------------------------------------------------------------------- */

void collide_pose_from_car(const Car *car, CollidePose *out)
{
    const double *r = car->readout;
    out->pos = rv3(r[0], r[2], r[4]);
    out->vel = rv3(r[1], r[3], r[5]);
    out->rot = rquat_to_m3(rquat_norm((RQuat){r[6], r[7], r[8], r[9]}));
    out->omega = rv3(r[10], r[11], r[12]);
}

static RV3 mul3(const double a[3], RV3 v) { return rv3(a[0] * v.x, a[1] * v.y, a[2] * v.z); }

/* FUN_004e40c0: velocities from the momenta at the current orientation. */
static void body_velocities(CollideBody *b)
{
    b->vel = rv3_scale(b->p, 1.0 / b->mass);
    RV3 lb = rm3_tmul_v(&b->rot, b->l);
    double inv[3] = {1.0 / b->inertia[0], 1.0 / b->inertia[1], 1.0 / b->inertia[2]};
    b->omega = mul3(inv, lb);
}

void collide_body_init(CollideBody *b, const CollideShape *s)
{
    memset(b, 0, sizeof *b);
    b->mass = s->mass;
    for (int k = 0; k < 3; k++)
        b->inertia[k] = s->inertia[k];
    b->simulated = true;
    collide_body_set(b, rv3(0, 0, 0), rquat_identity(), rv3(0, 0, 0), rv3(0, 0, 0));
}

void collide_body_set(CollideBody *b, RV3 pos, RQuat q, RV3 vel, RV3 omega)
{
    b->pos0 = b->pos = pos;
    b->q0 = b->q = rquat_norm(q);
    b->rot = rquat_to_m3(b->q);
    b->vel0 = b->vel = vel;
    b->omega0 = b->omega = omega;
    b->p0 = b->p = rv3_scale(vel, b->mass); /* FUN_004e3d20 */
    b->l0 = b->l = rm3_mul_v(&b->rot, mul3(b->inertia, omega));
    b->force = b->torque = rv3(0, 0, 0);
}

static RQuat quat_step(RQuat q, RV3 half_angle)
{
    RQuat dq = rquat_mul(q, (RQuat){half_angle.x, half_angle.y, half_angle.z, 0.0});
    return rquat_norm((RQuat){q.x + dq.x, q.y + dq.y, q.z + dq.z, q.w + dq.w});
}

void collide_body_predict(CollideBody *b, double dt)
{
    if (b->simulated) {
        b->p = rv3_add(b->p0, rv3_scale(b->force, dt));
        b->l = rv3_add(b->l0, rv3_scale(b->torque, dt));
    } else {
        b->p = b->p0;
        b->l = b->l0;
    }
    b->pos = rv3_add(b->pos0, rv3_scale(b->vel0, dt));
    b->q = quat_step(b->q0, rv3_scale(b->omega0, dt * 0.5));
    b->rot = rquat_to_m3(b->q);
    body_velocities(b);
}

void collide_body_correct(CollideBody *b, double dt)
{
    double h = dt * 0.5;
    if (b->simulated) { /* the accumulator holds F0 + F1 */
        b->p = rv3_add(b->p0, rv3_scale(b->force, h));
        b->l = rv3_add(b->l0, rv3_scale(b->torque, h));
    } else {
        b->p = b->p0;
        b->l = b->l0;
    }
    b->pos = rv3_add(b->pos0, rv3_scale(rv3_add(b->vel0, b->vel), h));
    b->q = quat_step(b->q0, rv3_scale(rv3_add(b->omega0, b->omega), h * 0.5));
    b->rot = rquat_to_m3(b->q);
    body_velocities(b);
    b->force = b->torque = rv3(0, 0, 0);
}

void collide_body_commit(CollideBody *b)
{
    b->pos0 = b->pos;
    b->vel0 = b->vel;
    b->q0 = b->q;
    b->omega0 = b->omega;
    b->p0 = b->p;
    b->l0 = b->l;
}

#define PROXY_GRAVITY 9.8      /* FUN_004a4d50 (not 9.80665) */
#define KNOCK_ACCEL2 6.0025    /* (2.45 m/s²)² */

void collide_body_gravity(CollideBody *b)
{
    double inv = 1.0 / b->mass;
    double a2 = (b->force.y * b->force.y + b->force.x * b->force.x) * inv * inv;
    b->force.z -= b->mass * PROXY_GRAVITY;
    if (a2 > KNOCK_ACCEL2)
        b->knocked = true;
}

void collide_body_pose(const CollideBody *b, CollidePose *out)
{
    out->pos = b->pos;
    out->rot = b->rot;
    out->vel = b->vel;
    out->omega = b->omega;
}

/* ---- narrow phase ------------------------------------------------------------------------ */

bool collide_sphere_test(RV3 c, double r, const CollideHull *h, int *hint, double *sep,
                         RV3 *contact)
{
    int n = h->nplanes;
    if (n <= 0)
        return false;
    const CollidePlane *P = h->plane;
    int hi = *hint >= 0 && *hint < n ? *hint : -1;
#define DIST(i) (rv3_dot(P[i].n, c) + P[i].d - r)
    if (hi >= 0 && *sep != 0.0 && (P[hi].kind & COLLIDE_PLANE_COHERENT)) {
        double dh = DIST(hi);
        if (dh > 0.0)
            return false;
        int best = hi;
        double bestd = dh;
        for (int k = 1; k < n; k++) {
            int i = (hi + k) % n;
            double d = DIST(i);
            /* a separating plane facing away from the hint is ignored */
            if (d > 0.0 && rv3_dot(P[i].n, P[hi].n) > -0.5) {
                *hint = i;
                return false;
            }
            if (bestd < d && !(P[i].kind & COLLIDE_PLANE_NOCONTACT)) {
                best = i;
                bestd = d;
            }
        }
        if (best != hi && rv3_dot(P[best].n, P[hi].n) <= 0.7) {
            /* hysteresis: keep the hint; the separation is the hint's, the point uses the max */
            *sep = dh;
            *contact = rv3_sub(c, rv3_scale(P[hi].n, bestd + r));
            return true;
        }
        *hint = best;
        *sep = bestd;
        *contact = rv3_sub(c, rv3_scale(P[best].n, bestd + r));
        return true;
    }
    int start = hi >= 0 ? hi : 0, best = hi;
    double bestd = -1e9;
    for (int k = 0; k < n; k++) {
        int i = (start + k) % n;
        double d = DIST(i);
        if (d > 0.0) {
            *hint = i;
            return false;
        }
        if (bestd < d && !(P[i].kind & COLLIDE_PLANE_NOCONTACT)) {
            best = i;
            bestd = d;
        }
    }
#undef DIST
    if (best < 0)
        return false; /* no contact face and no hint (the original dereferences NULL here) */
    /* with every plane NOCONTACT the original keeps the start hint at distance −1e9; the
     * handlers then ignore it (NOCONTACT) */
    *hint = best;
    *sep = bestd;
    *contact = rv3_sub(c, rv3_scale(P[best].n, bestd + r));
    return true;
}

bool collide_box_test(const CollideBox *b, const CollideHull *h, int *hint, double *sep)
{
    int n = h->nplanes;
    if (n <= 0)
        return false;
    int start = *hint >= 0 && *hint < n ? *hint : 0, best = -1;
    double bestd = -1e6;
    for (int k = 0; k < n; k++) {
        int i = (start + k) % n;
        const CollidePlane *p = &h->plane[i];
        /* support corner: the box point deepest behind the plane */
        double d = p->d;
        d += p->n.x * (p->n.x < 0 ? b->hi[0] : b->lo[0]);
        d += p->n.y * (p->n.y < 0 ? b->hi[1] : b->lo[1]);
        d += p->n.z * (p->n.z < 0 ? b->hi[2] : b->lo[2]);
        if (d >= 0.0) {
            *hint = i;
            *sep = d;
            return false;
        }
        if (bestd < d) {
            bestd = d;
            best = i;
        }
    }
    *hint = best;
    *sep = bestd;
    return true;
}

/* ---- contact model (FUN_0049d520) --------------------------------------------------------- */

double collide_contact_force(int part_kind, int kind, RV3 n, RV3 t, RV3 dt, double vn, double vt,
                             double sep, double dtl, RV3 *force)
{
    const TyreSurface *m = tyre_surface(kind);
    int row = row_of(part_kind);
    double f = m->d[row] * vn + m->k[row] * sep; /* not clamped: pulls when separating fast */
    RV3 F = rv3_scale(n, f);
    double ks = collide_stick_k(part_kind, kind) * dtl;
    double kv = m->v[row] * vt;
    RV3 T = rv3_add(rv3_scale(dt, ks), rv3_scale(t, kv));
    double tl = rv3_len(T);
    double cap = m->mu[row] * f, used = tl;
    if (cap < 0.0) {
        cap = fabs(cap);
        if (cap < tl) {
            T = rv3_scale(T, cap / tl);
            used = cap;
        }
        F = rv3_sub(F, T);
    } else {
        if (cap < tl) {
            T = rv3_scale(T, cap / tl);
            used = cap;
        }
        F = rv3_add(F, T);
    }
    *force = F;
    return fabs(f) - used * -0.25;
}

/* ---- world ------------------------------------------------------------------------------- */

size_t collide_world_size(void) { return sizeof(CollideWorld); }

static void node_reset(CollideNode *n, int count)
{
    for (int i = 0; i < count; i++) {
        n[i].hint = -1;
        n[i].sep = 0.0;
        n[i].anchor = rv3(0, 0, 0);
        n[i].anchor_valid = false;
    }
}

void collide_world_init(CollideWorld *w, CollideGeomFn geom, void *geom_user)
{
    memset(w, 0, sizeof *w);
    w->geom = geom;
    w->geom_user = geom_user;
    w->wheels_on_geom = true;
}

int collide_add_car(CollideWorld *w, const CarSpec *spec, bool player)
{
    if (w->ncars >= COLLIDE_MAX_CARS || !spec)
        return -1;
    int i = w->ncars++;
    CollideCar *c = &w->car[i];
    memset(c, 0, sizeof *c);
    c->present = true;
    collide_shape_init(&c->shape, spec, player);
    c->tyre_wheels = player;
    c->has_hull = !player;
    c->hardness = 1.0;
    c->pose.rot = rm3_identity();
    return i;
}

void collide_tick_begin(CollideWorld *w) { w->nimpacts = 0; }

static void impact_add(CollideWorld *w, const CollideImpact *im)
{
    for (int i = 0; i < w->nimpacts; i++) {
        CollideImpact *e = &w->impact[i];
        if (e->car == im->car && e->part == im->part) {
            if (e->measure < im->measure)
                *e = *im;
            return;
        }
    }
    if (w->nimpacts < COLLIDE_MAX_IMPACTS)
        w->impact[w->nimpacts++] = *im;
}

static void add_wrench(CollideCar *c, RV3 f, RV3 lever)
{
    RV3 t = rv3_cross(lever, f);
    if (c->body) {
        c->body->force = rv3_add(c->body->force, f);
        c->body->torque = rv3_add(c->body->torque, t);
    } else {
        c->force = rv3_add(c->force, f);
        c->torque = rv3_add(c->torque, t);
    }
}

bool collide_sphere_response(const CollidePose *a, double hard_a, const CollidePose *b,
                            double hard_b, int part_kind, RV3 cw, const CollidePlane *pl,
                            double sep, RV3 *anchor, RV3 *force, RV3 *lever_a, RV3 *lever_b,
                            CollideImpact *imp)
{
    int kind = (int)(pl->kind & COLLIDE_KIND_MASK);
    RV3 n = pl->n;
    RV3 lever = rv3_sub(cw, a->pos);
    RV3 cb = b ? rm3_tmul_v(&b->rot, rv3_sub(cw, b->pos)) : cw;
    RV3 db = rv3_sub(cb, *anchor);
    RV3 v = rv3_add(rv3_cross(rm3_mul_v(&a->rot, a->omega), lever), a->vel);
    RV3 D = db, lb = rv3(0, 0, 0);
    if (b) {
        D = rm3_mul_v(&b->rot, db);
        lb = rv3_sub(cw, b->pos);
        RV3 wb = rm3_mul_v(&b->rot, b->omega);
        v = rv3_sub(v, rv3_add(rv3_cross(wb, lb), b->vel));
    }
    double vn = rv3_dot(v, n);
    RV3 tv = rv3_sub(v, rv3_scale(n, vn));
    double vt = rv3_len(tv);
    if (vt <= 1e-7) {
        tv = rv3(0, 0, 0);
        vt = 0.0;
    } else {
        tv = rv3_scale(tv, 1.0 / vt);
    }
    RV3 dt = rv3_sub(D, rv3_scale(n, rv3_dot(D, n)));
    double dtl = rv3_len(dt);
    if (dtl <= 1e-7) {
        dt = rv3(0, 0, 0);
        dtl = 0.0;
    } else {
        dt = rv3_scale(dt, 1.0 / dtl);
    }
    double dmax = collide_anchor_max(part_kind, kind);
    if (dmax < dtl) { /* drag the anchor (the whole displacement is scaled) */
        db = rv3_scale(db, dmax / dtl);
        *anchor = rv3_sub(cb, db);
        dtl = dmax;
    }
    RV3 F;
    double measure = collide_contact_force(part_kind, kind, n, tv, dt, vn, vt, sep, dtl, &F);
    if (b) {
        double k = hard_a * hard_b;
        F = rv3_scale(F, k);
        measure *= k;
    }
    *force = F;
    *lever_a = lever;
    *lever_b = lb;
    bool hit = (measure > 0.0 && (fabs(vn) > 2.0 || fabs(vt) > 2.0)) ||
               tyre_surface(kind)->hardness * measure > 20000.0;
    if (imp) {
        imp->measure = measure;
        imp->part_kind = part_kind;
        imp->surface = kind;
        imp->pos = cw;
        imp->vel = a->vel;
        imp->normal = rv3_norm(n);
        imp->vn = vn;
        imp->vt = fabs(vt);
    }
    return hit;
}

/* Penalty contact of a sphere of car ia (FUN_0046fac0 body, FUN_004701a0 other cars' wheels). */
static void penalty(CollideWorld *w, int ia, int part, int part_kind, RV3 cw, const CollidePlane *pl,
                    double sep, CollideNode *node, int ib)
{
    CollideCar *A = &w->car[ia];
    CollideCar *B = ib >= 0 ? &w->car[ib] : NULL;
    RV3 F, la, lb;
    CollideImpact im;
    bool hit = collide_sphere_response(&A->pose, A->hardness, B ? &B->pose : NULL,
                                       B ? B->hardness : 1.0, part_kind, cw, pl, sep,
                                       &node->anchor, &F, &la, &lb, &im);
    if (hit) {
        im.car = ia;
        im.part = part;
        im.other = ib;
        impact_add(w, &im);
        if (w->on_impact)
            w->on_impact(w->impact_user, &im);
    }
    add_wrench(A, F, la);
    if (B)
        add_wrench(B, rv3_neg(F), lb);
}

/* A leaf: sphere s of car ia (shape id `part`) against hull h (world) of car ib / the track. */
static bool leaf(CollideWorld *w, int ia, int part, const CollideSphere *s, const CollideHull *h,
                 CollideNode *node, int ib)
{
    CollideCar *A = &w->car[ia];
    RV3 c = rv3_add(A->pose.pos, rm3_mul_v(&A->pose.rot, s->c));
    RV3 contact;
    if (!collide_sphere_test(c, s->r, h, &node->hint, &node->sep, &contact)) {
        node->sep = 0.0;
        return false;
    }
    A->touched = true;
    if (!node->anchor_valid) { /* FUN_00471950: the first contact point, B frame */
        CollideCar *B = ib >= 0 ? &w->car[ib] : NULL;
        node->anchor = B ? rm3_tmul_v(&B->pose.rot, rv3_sub(contact, B->pose.pos)) : contact;
        node->anchor_valid = true;
    }
    const CollidePlane *pl = &h->plane[node->hint];
    if (pl->kind & COLLIDE_PLANE_NOCONTACT)
        return true;
    if (part < CAR_WHEELS && A->tyre_wheels) {
        int wh = part;
        if (A->nwheel[wh] < CAR_MAX_CONTACTS) {
            RacePlane *rp = &A->wheel_plane[wh][A->nwheel[wh]];
            rp->n = pl->n;
            rp->d = pl->d;
            rp->kind = (int)(pl->kind & COLLIDE_KIND_MASK);
            A->wheel_other[wh][A->nwheel[wh]] = ib;
            A->nwheel[wh]++;
        }
        return true;
    }
    penalty(w, ia, part, s->kind, contact, pl, node->sep, node, ib);
    return true;
}

/* Hull planes from world into a car's frame (the original transforms B's planes into A's frame
 * for the box tests, FUN_0046f760). */
static void hull_to_frame(const CollideHull *h, const CollidePose *p, CollideHull *out)
{
    out->id = h->id;
    out->nplanes = h->nplanes;
    for (int i = 0; i < h->nplanes; i++) {
        out->plane[i].n = rm3_tmul_v(&p->rot, h->plane[i].n);
        out->plane[i].d = rv3_dot(h->plane[i].n, p->pos) + h->plane[i].d;
        out->plane[i].kind = h->plane[i].kind;
    }
}

static void hull_to_world(const CollideHull *h, const CollidePose *p, CollideHull *out)
{
    out->id = h->id;
    out->nplanes = h->nplanes;
    for (int i = 0; i < h->nplanes; i++) {
        RV3 n = rm3_mul_v(&p->rot, h->plane[i].n);
        out->plane[i].n = n;
        out->plane[i].d = h->plane[i].d - rv3_dot(n, p->pos);
        out->plane[i].kind = h->plane[i].kind;
    }
}

/* Body box with its spheres against a hull (world). nodes[0] box, nodes[1..11] spheres. */
static bool body_group(CollideWorld *w, int ia, const CollideHull *h, CollideNode *nodes, int ib)
{
    CollideCar *A = &w->car[ia];
    CollideHull local;
    hull_to_frame(h, &A->pose, &local);
    if (!collide_box_test(&A->shape.body_box, &local, &nodes[0].hint, &nodes[0].sep)) {
        nodes[0].sep = 0.0;
        node_reset(nodes + 1, COLLIDE_BODY_SPHERES);
        return false;
    }
    bool any = false;
    for (int s = 0; s < COLLIDE_BODY_SPHERES; s++)
        any |= leaf(w, ia, COLLIDE_PART_BODY + s, &A->shape.body[s], h, &nodes[1 + s], ib);
    return any;
}

static CollideTrackPair *track_pair(CollideCar *c, int part, uint32_t id)
{
    CollideTrackPair *free_pair = NULL;
    for (int i = 0; i < COLLIDE_TRACK_PAIRS; i++) {
        CollideTrackPair *p = &c->tp[i];
        if (p->used && p->part == part && p->hull_id == id)
            return p;
        if (!p->used && !free_pair)
            free_pair = p;
    }
    if (!free_pair)
        return NULL;
    free_pair->used = true;
    free_pair->part = part;
    free_pair->hull_id = id;
    node_reset(free_pair->node, COLLIDE_BODY_NODES);
    return free_pair;
}

static void track_contacts(CollideWorld *w, int ia)
{
    CollideCar *A = &w->car[ia];
    for (int i = 0; i < COLLIDE_TRACK_PAIRS; i++)
        A->tp[i].seen = false;
    if (!w->geom)
        return;
    CollideHull hulls[COLLIDE_QUERY_HULLS];
    for (int part = w->wheels_on_geom || !A->tyre_wheels ? 0 : CAR_WHEELS; part <= CAR_WHEELS;
         part++) {
        RV3 q = A->pose.pos; /* body: the car's origin (pair +0x30); wheels: the sphere centre */
        if (part < CAR_WHEELS)
            q = rv3_add(q, rm3_mul_v(&A->pose.rot, A->shape.wheel[part].c));
        int n = w->geom(w->geom_user, q, COLLIDE_QUERY_RADIUS, hulls, COLLIDE_QUERY_HULLS);
        if (n > COLLIDE_QUERY_HULLS)
            n = COLLIDE_QUERY_HULLS;
        for (int k = 0; k < n; k++) {
            CollideTrackPair scratch, *p = NULL;
            if (hulls[k].id != 0)
                p = track_pair(A, part, hulls[k].id);
            if (!p) { /* no identity: state is not kept */
                p = &scratch;
                node_reset(p->node, COLLIDE_BODY_NODES);
            }
            p->seen = true;
            if (part < CAR_WHEELS)
                leaf(w, ia, part, &A->shape.wheel[part], &hulls[k],
                     &p->node[0], -1);
            else
                body_group(w, ia, &hulls[k], p->node, -1);
        }
    }
    for (int i = 0; i < COLLIDE_TRACK_PAIRS; i++)
        if (A->tp[i].used && !A->tp[i].seen)
            A->tp[i].used = false;
}

static double box_radius(const CollideBox *b)
{
    double r2 = 0;
    for (int k = 0; k < 3; k++) {
        double m = fmax(fabs(b->lo[k]), fabs(b->hi[k]));
        r2 += m * m;
    }
    return sqrt(r2);
}

static CollideCarPair *car_pair(CollideWorld *w, int a, int b)
{
    CollideCarPair *free_pair = NULL;
    for (int i = 0; i < COLLIDE_CAR_PAIRS; i++) {
        CollideCarPair *p = &w->cp[i];
        if (p->used && p->a == a && p->b == b)
            return p;
        if (!p->used && !free_pair)
            free_pair = p;
    }
    if (!free_pair)
        return NULL;
    free_pair->used = true;
    free_pair->a = a;
    free_pair->b = b;
    node_reset(free_pair->node, COLLIDE_CC_NODES);
    return free_pair;
}

/* Spheres of car a against the hull tree of car b (the pair tree of FUN_00471950: B's children
 * first, then A's: root box vs outer hull → per hull child (body, front, rear): root box →
 * body box with its spheres, wheel spheres). */
static void car_vs_car(CollideWorld *w, CollideCarPair *p)
{
    int a = p->a, b = p->b;
    CollideCar *A = &w->car[a], *B = &w->car[b];
    CollideNode *nd = p->node;
    CollideHull local;
    p->touch = false;
    hull_to_frame(&B->world_hull[COLLIDE_HULL_OUTER], &A->pose, &local);
    if (!collide_box_test(&A->shape.root_box, &local, &nd[0].hint, &nd[0].sep)) {
        nd[0].sep = 0.0;
        node_reset(nd + 1, COLLIDE_CC_NODES - 1);
        return;
    }
    static const int child[3] = {COLLIDE_HULL_BODY, COLLIDE_HULL_FRONT, COLLIDE_HULL_REAR};
    for (int k = 0; k < 3; k++) {
        const CollideHull *h = &B->world_hull[child[k]];
        CollideNode *sub = nd + 1 + k * COLLIDE_CC_SUB;
        hull_to_frame(h, &A->pose, &local);
        if (!collide_box_test(&A->shape.root_box, &local, &sub[0].hint, &sub[0].sep)) {
            sub[0].sep = 0.0;
            node_reset(sub + 1, COLLIDE_CC_SUB - 1);
            continue;
        }
        p->touch |= body_group(w, a, h, sub + 1, b);
        for (int wh = 0; wh < CAR_WHEELS; wh++)
            p->touch |= leaf(w, a, wh, &A->shape.wheel[wh], h,
                             &sub[1 + COLLIDE_BODY_NODES + wh], b);
    }
    if (p->touch)
        B->touched = true;
}

/* A passive car (a remote car's tracker pose) only offers its hulls, unless a proxy body has
 * taken it over. */
static bool sphere_active(const CollideCar *c) { return !c->passive || c->body; }

static void car_contacts(CollideWorld *w)
{
    for (int i = 0; i < COLLIDE_CAR_PAIRS; i++)
        w->cp[i].seen = false;
    for (int i = 0; i < w->ncars; i++) {
        for (int j = i + 1; j < w->ncars; j++) {
            CollideCar *ci = &w->car[i], *cj = &w->car[j];
            if (!ci->present || !cj->present)
                continue;
            /* A's spheres against B's hulls; passive cars only offer hulls */
            bool ij = sphere_active(ci) && cj->has_hull, ji = sphere_active(cj) && ci->has_hull;
            if (!ij && !ji)
                continue;
            double reach = box_radius(&ci->shape.root_box) + box_radius(&cj->shape.root_box);
            RV3 dp = rv3_sub(ci->pose.pos, cj->pose.pos);
            if (rv3_dot(dp, dp) > reach * reach)
                continue;
            int a = i, b = j;
            if (!ij) {
                a = j;
                b = i;
            } else if (ji) { /* FUN_00473820: the faster-rotating car is A */
                double wi = rv3_dot(ci->pose.omega, ci->pose.omega);
                double wj = rv3_dot(cj->pose.omega, cj->pose.omega);
                if (wi < wj) {
                    a = j;
                    b = i;
                }
            }
            CollideCarPair *p = car_pair(w, a, b);
            if (!p)
                continue;
            p->seen = true;
            car_vs_car(w, p);
        }
    }
    for (int i = 0; i < COLLIDE_CAR_PAIRS; i++)
        if (w->cp[i].used && !w->cp[i].seen) {
            w->cp[i].used = false;
            w->cp[i].touch = false;
        }
}

void collide_eval(CollideWorld *w)
{
    for (int i = 0; i < w->ncars; i++) {
        CollideCar *c = &w->car[i];
        if (!c->present)
            continue;
        if (c->body)
            collide_body_pose(c->body, &c->pose);
        c->force = c->torque = rv3(0, 0, 0);
        c->touched = false;
        for (int k = 0; k < CAR_WHEELS; k++)
            c->nwheel[k] = 0;
        if (c->has_hull)
            for (int k = 0; k < COLLIDE_CAR_HULLS; k++)
                hull_to_world(&c->shape.hull[k], &c->pose, &c->world_hull[k]);
    }
    for (int i = 0; i < w->ncars; i++)
        if (w->car[i].present && sphere_active(&w->car[i]))
            track_contacts(w, i);
    car_contacts(w);
}

int collide_groups(const CollideWorld *w, int group[COLLIDE_MAX_CARS])
{
    for (int i = 0; i < COLLIDE_MAX_CARS; i++)
        group[i] = i;
    for (int k = 0; k < COLLIDE_CAR_PAIRS; k++) {
        const CollideCarPair *p = &w->cp[k];
        if (!p->used || !p->touch)
            continue;
        int ra = p->a, rb = p->b;
        while (group[ra] != ra)
            ra = group[ra];
        while (group[rb] != rb)
            rb = group[rb];
        if (ra < rb)
            group[rb] = ra;
        else
            group[ra] = rb;
    }
    int n = 0;
    for (int i = 0; i < w->ncars; i++) {
        int r = i;
        while (group[r] != r)
            r = group[r];
        group[i] = r;
        if (r == i)
            n++;
    }
    return n;
}

/* ---- link to a clean Car -------------------------------------------------------------------- */

void collide_link_init(CollideCarLink *l, CollideWorld *w, int index, Car *car)
{
    l->world = w;
    l->index = index;
    l->car = car;
    l->stage = 0;
    memset(&car->surface, 0, sizeof car->surface);
    car->surface.user = l;
    car->surface.query_multi = collide_link_surface;
    car->surface.query_probe = collide_link_probe;
    car->external = collide_link_external;
    car->external_user = l;
}

int collide_link_surface(void *user, RV3 p, int *hint, RacePlane *out, int max)
{
    (void)p;
    CollideCarLink *l = user;
    CollideWorld *w = l->world;
    int wh = (int)(hint - l->car->surface_hint);
    if (wh < 0 || wh >= CAR_WHEELS)
        return 0;
    if (wh == 0) { /* start of a force evaluation */
        for (int i = 0; i < w->ncars; i++) {
            CollideBody *b = w->car[i].present ? w->car[i].body : NULL;
            if (!b || i == l->index)
                continue;
            if (l->stage % 2 == 0)
                collide_body_predict(b, l->car->dt);   /* FUN_004a4cd0 */
            else
                collide_body_correct(b, l->car->dt);   /* FUN_004a4cf0 */
        }
        collide_pose_from_car(l->car, &w->car[l->index].pose);
        collide_eval(w);
    }
    const CollideCar *c = &w->car[l->index];
    int n = c->nwheel[wh] < max ? c->nwheel[wh] : max;
    for (int i = 0; i < n; i++)
        out[i] = c->wheel_plane[wh][i];
    return n;
}

void collide_link_external(void *user, const Car *car, RV3 *force, RV3 *torque)
{
    (void)car;
    CollideCarLink *l = user;
    CollideWorld *w = l->world;
    *force = w->car[l->index].force;
    *torque = w->car[l->index].torque;
    for (int i = 0; i < w->ncars; i++) /* FUN_004a4d50 */
        if (w->car[i].present && w->car[i].body && i != l->index)
            collide_body_gravity(w->car[i].body);
    l->stage++;
}

void collide_link_commit(CollideCarLink *l)
{
    CollideWorld *w = l->world;
    for (int i = 0; i < w->ncars; i++) /* FUN_004e3e30 */
        if (w->car[i].present && w->car[i].body && i != l->index)
            collide_body_commit(w->car[i].body);
    l->stage = 0;
}

/* ---- link to race/world --------------------------------------------------------------------- */

/* Link entry of collision car k (cars added to the world after collide_race_attach — remote cars
 * — have none). */
static Car *race_car_of(const CollideRaceLink *l, int k)
{
    for (int i = 0; i < l->ncars; i++)
        if (l->car[i].index == k)
            return l->car[i].car;
    return NULL;
}

static void race_impact(void *user, const CollideImpact *im)
{
    CollideRaceLink *l = user;
    if (l->on_impact)
        l->on_impact(l->impact_user, im);
    Car *self = race_car_of(l, im->car), *other = im->other >= 0 ? race_car_of(l, im->other) : NULL;
    CarImpact ci;
    memset(&ci, 0, sizeof ci);
    ci.shape = im->part;
    ci.magnitude = im->measure;
    ci.point = im->pos;
    ci.normal = im->normal;
    ci.tyre = im->part_kind == COLLIDE_KIND_TYRE; /* FUN_00450690: record +8 == 0x11 */
    ci.region = -1;
    if (self)
        car_impact(self, &ci);
    if (other) { /* the other car: record +0xc (the hull's kind) decides the corner */
        ci.shape = COLLIDE_OTHER_SHAPE + im->part;
        ci.normal = rv3_neg(im->normal);
        ci.tyre = im->surface == COLLIDE_KIND_TYRE;
        car_impact(other, &ci);
    }
}

/* Wheel planes of other cars' hulls appended to the road's. */
static int race_append(const CollideRaceCar *rc, int wheel, RacePlane *out, int n, int max)
{
    const CollideCar *c = &rc->link->world->car[rc->index];
    for (int i = 0; i < c->nwheel[wheel] && n < max; i++)
        out[n++] = c->wheel_plane[wheel][i];
    return n;
}

static int race_surface(void *user, RV3 p, int *hint, RacePlane *out, int max)
{
    CollideRaceCar *rc = user;
    int n = 0;
    if (rc->inner.query_multi)
        n = rc->inner.query_multi(rc->inner.user, p, hint, out, max);
    else if (rc->inner.query)
        n = rc->inner.query(rc->inner.user, p, hint, &out[0]) ? 1 : 0;
    if (n > max)
        n = max;
    int wheel = (int)(hint - rc->car->surface_hint);
    return wheel >= 0 && wheel < CAR_WHEELS ? race_append(rc, wheel, out, n, max) : n;
}

static int race_probe(void *user, const RaceWheelProbe *probe, int *hint, RacePlane *out, int max)
{
    CollideRaceCar *rc = user;
    int n = rc->inner.query_probe(rc->inner.user, probe, hint, out, max);
    if (n > max)
        n = max;
    return probe->wheel >= 0 && probe->wheel < CAR_WHEELS ? race_append(rc, probe->wheel, out, n, max)
                                                          : n;
}

static void race_external(void *user, const Car *car, RV3 *force, RV3 *torque)
{
    (void)car;
    const CollideRaceCar *rc = user;
    const CollideCar *c = &rc->link->world->car[rc->index];
    *force = c->force;
    *torque = c->torque;
}

/* FUN_004708e0's last block: a wheel touching another car's hull pushes that car back with the
 * tyre force, scaled by both cars' +0x1a4 hardness. The hook runs from Car's force evaluation;
 * the opposite wrench is stored until the next collision stage so every car sees it in the same
 * evaluation (the original computes all wheel forces inside the collision stage). */
static double race_wheel_force(void *user, const Car *car, int wheel, int contact, RV3 force,
                               RV3 point, int kind)
{
    (void)car;
    (void)kind;
    CollideRaceCar *rc = user;
    if (!rc || !rc->link)
        return 1.0;
    CollideRaceLink *l = rc->link;
    CollideCar *c = &l->world->car[rc->index];
    if (wheel < 0 || wheel >= CAR_WHEELS || contact < 0 || contact >= c->nwheel[wheel])
        return 1.0;
    int other = c->wheel_other[wheel][contact];
    if (other < 0 || other >= l->world->ncars)
        return 1.0;
    double scale = c->hardness * l->world->car[other].hardness;
    RV3 f = rv3_scale(force, scale);
    CollideCar *b = &l->world->car[other];
    RV3 lever = rv3_sub(point, b->pose.pos);
    l->react_force[other] = rv3_add(l->react_force[other], rv3_neg(f));
    l->react_torque[other] = rv3_add(l->react_torque[other], rv3_cross(lever, rv3_neg(f)));
    return scale;
}

bool collide_race_attach(CollideRaceLink *l, CollideWorld *w, Car *const *cars, int n, int player)
{
    memset(l, 0, sizeof *l);
    l->world = w;
    l->tick = -1;
    w->wheels_on_geom = false;
    w->on_impact = race_impact;
    w->impact_user = l;
    for (int i = 0; i < n; i++) {
        int k = collide_add_car(w, cars[i]->spec, i == player);
        if (k < 0)
            return false;
        CollideCar *cc = &w->car[k];
        cc->tyre_wheels = true; /* every world car is a full multibody car with tyres */
        CollideRaceCar *rc = &l->car[l->ncars++];
        rc->link = l;
        rc->index = k;
        rc->car = cars[i];
        rc->inner = cars[i]->surface;
        cars[i]->surface.user = rc;
        cars[i]->surface.query_multi = race_surface;
        cars[i]->surface.query_probe = rc->inner.query_probe ? race_probe : NULL;
        cars[i]->external = race_external;
        cars[i]->external_user = rc;
        cars[i]->wheel_force = race_wheel_force;
        cars[i]->wheel_force_user = rc;
    }
    return true;
}

void collide_race_step(void *user, struct RaceWorld *rw, int stage, double dt)
{
    CollideRaceLink *l = user;
    if (rw && rw->ticks != l->tick) { /* once per control tick (FUN_00452480) */
        collide_tick_begin(l->world);
        l->tick = rw->ticks;
    }
    for (int i = 0; i < l->ncars; i++) {
        CollideRaceCar *rc = &l->car[i];
        CollideCar *cc = &l->world->car[rc->index];
        if (!cc->body) {
            collide_pose_from_car(rc->car, &cc->pose);
        } else if (stage == 0) {
            if (rc->stepped)
                collide_body_commit(cc->body);         /* FUN_004e3e30 */
            collide_body_predict(cc->body, dt);         /* FUN_004a4cd0 */
            rc->stepped = true;
        } else {
            collide_body_correct(cc->body, dt);         /* FUN_004a4cf0 */
        }
    }
    collide_eval(l->world);
    for (int i = 0; i < l->world->ncars; i++) { /* wheel reactions from the previous evaluation */
        CollideCar *cc = &l->world->car[i];
        cc->force = rv3_add(cc->force, l->react_force[i]);
        cc->torque = rv3_add(cc->torque, l->react_torque[i]);
        l->react_force[i] = l->react_torque[i] = rv3(0, 0, 0);
    }
    for (int i = 0; i < l->ncars; i++) {
        CollideCar *cc = &l->world->car[l->car[i].index];
        if (cc->body)
            collide_body_gravity(cc->body);             /* FUN_004a4d50 */
    }
}

void collide_race_set_proxy(CollideRaceLink *l, int i, CollideBody *body)
{
    if (i < 0 || i >= l->ncars)
        return;
    CollideCar *cc = &l->world->car[l->car[i].index];
    if (body && !cc->body) /* a fresh body: no step to commit yet */
        l->car[i].stepped = false;
    cc->body = body;
    cc->tyre_wheels = body == NULL; /* proxies roll on the penalty model (FUN_004701a0) */
}

/* RaceSurface.query_probe for CollideCarLink (the wheel index comes with the probe). */
int collide_link_probe(void *user, const RaceWheelProbe *probe, int *hint, RacePlane *out,
                       int max)
{
    CollideCarLink *l = user;
    return collide_link_surface(user, probe->centre, (int *)&l->car->surface_hint[probe->wheel],
                                out, max);
}
