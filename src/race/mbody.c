/* race/mbody: generic articulated multibody (momentum-based ABA, Heun), after the original's
 * 0x4aee20-0x4b4fff. See mbody.h for frames and the step protocol, and docs/ARCHITECTURE.md
 * "Multibody dynamics". */
#include "race/mbody.h"

#include <stdio.h>
#include <string.h>

/* 0x547b68: the original body template (12 x 0x504 bytes, count 0x54b798). Float literals keep
 * the exact values of the exe's float fields. */
static const MBBodyDesc car_template[12] = {
    {"chassis", "inertial", 0x27, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, 584.8f, {39.6f, 324.14f, 324.0f}},
    {"fuel", "chassis", 0x00, {0.35f, 0.0f, 0.05f}, {0.0f, 0.0f, 0.0f}, 110.497734f, {11.049773f, 11.049773f, 11.049773f}},
    {"lfhub", "chassis", 0x304, {1.52f, 0.762f, -0.022f}, {0.0f, 0.0f, 0.0f}, 18.13f, {0.35f, 0.05f, 0.35f}},
    {"lfwheel", "lfhub", 0x50, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, 0.0f, {0.0f, 0.55f, 0.0f}},
    {"rfhub", "chassis", 0x304, {1.52f, -0.762f, -0.022f}, {0.0f, 0.0f, 0.0f}, 18.13f, {0.35f, 0.05f, 0.35f}},
    {"rfwheel", "rfhub", 0x50, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, 0.0f, {0.0f, 0.55f, 0.0f}},
    {"lrwheel", "chassis", 0x54, {-0.893f, 0.762f, 0.013f}, {0.0f, 0.0f, 0.0f}, 31.6f, {0.44f, 0.68f, 0.44f}},
    {"rrwheel", "chassis", 0x54, {-0.893f, -0.762f, 0.013f}, {0.0f, 0.0f, 0.0f}, 31.6f, {0.44f, 0.68f, 0.44f}},
    {"engine", "chassis", 0x48, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, 0.0f, {0.05f, 0.0f, 0.0f}},
    {"clutch", "chassis", 0x48, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, 0.0f, {0.03f, 0.0f, 0.0f}},
    {"outshaft", "chassis", 0x48, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, 0.0f, {0.04f, 0.0f, 0.0f}},
    {"head", "chassis", 0x07, {0.05f, 0.0f, 0.41f}, {0.0f, 0.0f, 0.0f}, 3.0f, {0.0f, 0.0f, 0.0f}},
};

const MBBodyDesc *mb_car_template(int *count)
{
    if (count)
        *count = (int)(sizeof car_template / sizeof car_template[0]);
    return car_template;
}

/* ---- small helpers ------------------------------------------------------------------------ */

#define DEG2RAD 0.017453292 /* the original's constant (FUN_004b0640) */
#define TWO_PI_F 6.2831854820251465 /* (float)2π, cell 0x55952c: the hinge angle wrap */

/* Reciprocal with the original's rule: 1/0 = 1 (the JIT skips the divide when the exponent is
 * (almost) zero, (bits & 0x7f000000) == 0, i.e. |x| < 2^-125). */
static double recip(double x)
{
    return fabs(x) < 0x1p-125 ? 1.0 : 1.0 / x;
}

/* FUN_004b41d0: R = Rz(a)·Ry(b)·Rx(c). */
static RM3 euler_zyx(double a, double b, double c)
{
    double ca = cos(a), sa = sin(a), cb = cos(b), sb = sin(b), cc = cos(c), sc = sin(c);
    return (RM3){{{cb * ca, ca * sc * sb - cc * sa, sc * sa + ca * cc * sb},
                  {cb * sa, cc * ca + sa * sc * sb, sa * cc * sb - sc * ca},
                  {-sb, sc * cb, cc * cb}}};
}

/* FUN_004b3e50: quaternion (x, y, z, w) -> matrix, diagonal written as 2w² + 2x² - 1. */
static RM3 quat_matrix(RQuat q)
{
    double x = q.x, y = q.y, z = q.z, w = q.w;
    return (RM3){{{2 * w * w + 2 * x * x - 1, 2 * x * y - 2 * w * z, 2 * x * z + 2 * w * y},
                  {2 * x * y + 2 * w * z, 2 * w * w + 2 * y * y - 1, 2 * y * z - 2 * w * x},
                  {2 * x * z - 2 * w * y, 2 * y * z + 2 * w * x, 2 * w * w + 2 * z * z - 1}}};
}

/* FUN_004b4ba0 */
static RQuat quat_normalize(RQuat q)
{
    double r = recip(sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w));
    return (RQuat){q.x * r, q.y * r, q.z * r, q.w * r};
}

/* FUN_004b3d90 */
static RM3 skew(RV3 v)
{
    return (RM3){{{0, -v.z, v.y}, {v.z, 0, -v.x}, {-v.y, v.x, 0}}};
}

static RV3 v3_of(const double *a) { return rv3(a[0], a[1], a[2]); }
static void v3_put(double *a, RV3 v)
{
    a[0] = v.x;
    a[1] = v.y;
    a[2] = v.z;
}

/* spatial inertia · v (diag(m, m, m, Ixx, Iyy, Izz)) */
static void inertia_mul(const MBBody *b, const double v[6], double out[6])
{
    for (int i = 0; i < 3; i++) {
        out[i] = b->mass * v[i];
        out[3 + i] = b->inertia[i] * v[3 + i];
    }
}

static int axis_of(const MBBody *b)
{
    unsigned kind = MB_PRESCRIBED_KIND(b->flags);
    if (kind >= 4)
        return (int)kind - 4;
    return (int)((b->flags >> 3) & 3u) - 1;
}

static bool has_angle(const MBBody *b)
{
    return (b->flags & MB_HINGE_MASK) || MB_PRESCRIBED_KIND(b->flags) >= 4;
}

/* ---- construction ------------------------------------------------------------------------- */

static void walk(MBSystem *s, int i, int *n)
{
    s->order[(*n)++] = i;
    for (int c = s->body[i].first_child; c >= 0; c = s->body[c].next_sibling)
        walk(s, c, n);
}

/* Per-body DOF list and mask (FUN_004b0640), input slots and state layout (FUN_004af140). */
static void layout(MBSystem *s)
{
    int input = 0, state = 0;
    for (int k = 0; k < s->nbodies; k++) {
        MBBody *b = &s->body[s->order[k]];
        uint32_t f = b->flags;
        unsigned kind = MB_PRESCRIBED_KIND(f);
        b->ndof = 0;
        for (int i = 0; i < 6; i++)
            b->locked[i] = 1.0;
        for (int i = 0; i < 3; i++) {
            if (f & (1u << i)) {
                b->locked[i] = 0.0;
                b->dof[b->ndof++] = i;
            }
        }
        if (kind == 0 && (f & MB_HINGE_MASK)) {
            int a = 3 + axis_of(b);
            b->locked[a] = 0.0;
            b->dof[b->ndof++] = a;
        } else if (kind == 0 && (f & MB_FREE_ROT)) {
            for (int i = 3; i < 6; i++) {
                b->locked[i] = 0.0;
                b->dof[b->ndof++] = i;
            }
        }
        b->input = kind ? input++ : -1;
        b->state_index = state;
        int n = 0;
        for (int i = 0; i < 3; i++)
            if ((f & (1u << i)) || kind == (unsigned)i + 1)
                n += 2;
        if (has_angle(b))
            n += 2;
        else if (f & MB_FREE_ROT)
            n += 7;
        b->state_count = n;
        state += n;
    }
    s->ninputs = input;
    s->nstates = state;
}

bool mb_build(MBSystem *s, const MBBodyDesc *desc, int count)
{
    memset(s, 0, sizeof *s);
    if (count < 1 || count > MB_MAX_BODIES) {
        fprintf(stderr, "mbody: bad body count %d\n", count);
        return false;
    }
    for (int i = 0; i < count; i++) {
        const MBBodyDesc *d = &desc[i];
        uint32_t f = d->flags;
        unsigned kind = MB_PRESCRIBED_KIND(f);
        int rot_kinds = ((f & MB_HINGE_MASK) != 0) + ((f & MB_FREE_ROT) != 0) + (kind >= 4);
        if (kind == 7 || rot_kinds > 1 || (kind >= 1 && kind <= 3 && (f & (1u << (kind - 1))))) {
            fprintf(stderr, "mbody: body %.32s: conflicting joint flags %#x\n", d->name, (unsigned)f);
            return false;
        }
        for (int j = 0; j < i; j++) {
            if (!strncmp(desc[j].name, d->name, MB_NAME_LEN)) {
                fprintf(stderr, "mbody: duplicate body name %.32s\n", d->name);
                return false;
            }
        }
        MBBody *b = &s->body[i];
        memcpy(b->name, d->name, MB_NAME_LEN);
        b->name[MB_NAME_LEN - 1] = 0;
        b->flags = f;
        b->parent = b->first_child = b->next_sibling = -1;
        b->origin = rv3(d->origin[0], d->origin[1], d->origin[2]);
        b->rj = euler_zyx(d->euler_deg[0] * DEG2RAD, d->euler_deg[1] * DEG2RAD, d->euler_deg[2] * DEG2RAD);
        b->mass = fabs(d->mass);
        for (int k = 0; k < 3; k++)
            b->inertia[k] = d->inertia[k];
    }
    s->nbodies = count;
    /* FUN_004aee90: link by parent name, appending to the end of the sibling list; bodies
     * without a matching parent are roots (list 0x7beb20). */
    for (int i = 0; i < count; i++) {
        int p = -1;
        for (int j = 0; j < count; j++) {
            if (!strncmp(desc[j].name, desc[i].parent, MB_NAME_LEN)) {
                p = j;
                break;
            }
        }
        if (p == i) {
            fprintf(stderr, "mbody: body %.32s is its own parent\n", desc[i].name);
            return false;
        }
        s->body[i].parent = p;
        if (p < 0) {
            s->roots[s->nroots++] = i;
        } else if (s->body[p].first_child < 0) {
            s->body[p].first_child = i;
        } else {
            int c = s->body[p].first_child;
            while (s->body[c].next_sibling >= 0)
                c = s->body[c].next_sibling;
            s->body[c].next_sibling = i;
        }
    }
    int n = 0;
    for (int r = 0; r < s->nroots; r++)
        walk(s, s->roots[r], &n);
    if (n != count) { /* a cycle: some bodies are unreachable from any root */
        fprintf(stderr, "mbody: parent cycle (%d of %d bodies reachable)\n", n, count);
        return false;
    }
    layout(s);
    if (s->ninputs > MB_MAX_INPUTS) {
        fprintf(stderr, "mbody: too many prescribed joints (%d)\n", s->ninputs);
        return false;
    }
    mb_reset(s);
    return true;
}

int mb_find(const MBSystem *s, const char *name)
{
    for (int i = 0; i < s->nbodies; i++)
        if (!strncmp(s->body[i].name, name, MB_NAME_LEN))
            return i;
    return -1;
}

void mb_set_mass(MBSystem *s, int b, double mass, double ixx, double iyy, double izz)
{
    MBBody *body = &s->body[b];
    body->mass = mass;
    body->inertia[0] = ixx;
    body->inertia[1] = iyy;
    body->inertia[2] = izz;
}

void mb_set_origin(MBSystem *s, int b, RV3 origin) { s->body[b].origin = origin; }

void mb_set_euler(MBSystem *s, int b, double z_deg, double y_deg, double x_deg)
{
    s->body[b].rj = euler_zyx(z_deg * DEG2RAD, y_deg * DEG2RAD, x_deg * DEG2RAD);
}

void mb_set_input(MBSystem *s, int slot, double value)
{
    if (slot >= 0 && slot < s->ninputs)
        s->input[slot] = value;
}

/* ---- kinematics --------------------------------------------------------------------------- */

/* Positions from the saved ones and the given rates over dt: FUN_004aff30 (root) /
 * FUN_004b0310 (child), then the joint rotation FUN_004b0040. */
static void body_positions(MBSystem *s, MBBody *b, const double rates[6], double dt)
{
    unsigned kind = MB_PRESCRIBED_KIND(b->flags);
    for (int k = 0; k < 3; k++)
        b->d[k] = b->d0[k] + dt * rates[k];
    /* FUN_004afff0. The original then skips integrating the other two components; they are
     * locked in every original model, so integrating them (rate 0) is equivalent. */
    if (kind >= 1 && kind <= 3)
        b->d[kind - 1] = s->input[b->input];
    if (b->parent < 0) {
        b->joint_rot = b->rj;
        b->joint_pos = b->origin;
    } else {
        const MBBody *p = &s->body[b->parent];
        b->joint_rot = rm3_mul(&p->body_rot, &b->rj);
        b->joint_pos = rv3_add(rm3_mul_v(&p->body_rot, b->origin), p->pos);
    }
    b->pos = rv3_add(rm3_mul_v(&b->joint_rot, v3_of(b->d)), b->joint_pos);

    if (has_angle(b)) {
        int axis = axis_of(b);
        if (kind >= 4) /* FUN_004b01e0 */
            b->angle = s->input[b->input];
        else /* op 1: add, then fprem by 2π (truncating, keeps the sign) */
            b->angle = fmod(b->angle0 + dt * rates[3 + axis], TWO_PI_F);
        b->rot = (b->flags & MB_NOGEOM) ? rm3_identity() : rm3_axis(axis, b->angle);
    } else if (b->flags & MB_FREE_ROT) {
        RQuat dq = {0.5 * rates[3] * dt, 0.5 * rates[4] * dt, 0.5 * rates[5] * dt, 0.0};
        RQuat t = rquat_mul(b->quat0, dq);
        b->quat = quat_normalize((RQuat){b->quat0.x + t.x, b->quat0.y + t.y, b->quat0.z + t.z,
                                         b->quat0.w + t.w});
        b->rot = quat_matrix(b->quat);
    } else {
        b->rot = rm3_identity();
    }
    b->body_rot = rm3_mul(&b->joint_rot, &b->rot);
}

/* FUN_004b0230: h = h0 + scale·F, re-expressed in the new frames. */
static void body_momentum(MBBody *b, const double force[6], double scale)
{
    for (int i = 0; i < 6; i++)
        b->h[i] = b->h0[i] + scale * force[i];
    RM3 rl = rm3_transpose(&b->joint_rot), ra = rm3_transpose(&b->body_rot);
    rl = rm3_mul(&rl, &b->joint_rot0);
    ra = rm3_mul(&ra, &b->body_rot0);
    v3_put(b->h, rm3_mul_v(&rl, v3_of(b->h)));
    v3_put(b->h + 3, rm3_mul_v(&ra, v3_of(b->h + 3)));
}

/* FUN_004af7b0: X = [[Rrot_p·R_J, 0], [r~·R_J, R_J·Rrot]], r = origin + R_J·d. */
static void body_transform(MBSystem *s, MBBody *b)
{
    const MBBody *p = &s->body[b->parent];
    RV3 r = rv3_add(rm3_mul_v(&b->rj, v3_of(b->d)), b->origin);
    RM3 rt = skew(r);
    RM3 c = rm3_mul(&rt, &b->rj);
    RM3 e1 = rm3_mul(&p->rot, &b->rj);
    RM3 e2 = rm3_mul(&b->rj, &b->rot);
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            b->X[i][j] = e1.m[i][j];
            b->X[i][j + 3] = 0.0;
            b->X[i + 3][j] = c.m[i][j];
            b->X[i + 3][j + 3] = e2.m[i][j];
        }
    }
}

/* ---- velocity solve (block 0x7be72c) ------------------------------------------------------ */

static void inward(MBSystem *s, int i)
{
    MBBody *b = &s->body[i];
    memset(b->f, 0, sizeof b->f);
    memset(b->IA, 0, sizeof b->IA);
    for (int k = 0; k < 3; k++) {
        b->IA[k][k] = b->mass;
        b->IA[3 + k][3 + k] = b->inertia[k];
    }
    for (int c = b->first_child; c >= 0; c = s->body[c].next_sibling)
        inward(s, c);
    if (b->parent < 0)
        return;
    /* FUN_004af690: parent.h += X·M·(h - IA·q̇), parent.IA += (X·M·IA)·Xᵀ */
    MBBody *p = &s->body[b->parent];
    body_transform(s, b);
    double xmia[6][6], xmh[6];
    for (int r = 0; r < 6; r++) {
        double acc = 0.0;
        for (int c = 0; c < 6; c++) {
            double sum = 0.0;
            for (int k = 0; k < 6; k++)
                sum += b->X[r][k] * (b->locked[k] * b->IA[k][c]);
            xmia[r][c] = sum;
        }
        for (int k = 0; k < 6; k++)
            acc += b->X[r][k] * (b->locked[k] * b->h[k]);
        xmh[r] = acc;
    }
    for (int r = 0; r < 6; r++) {
        double t = 0.0;
        for (int k = 0; k < 6; k++)
            t += xmia[r][k] * b->qd[k];
        p->h[r] += xmh[r] - t;
        for (int c = 0; c < 6; c++) {
            double sum = 0.0;
            for (int k = 0; k < 6; k++)
                sum += xmia[r][k] * b->X[c][k];
            p->IA[r][c] += sum;
        }
    }
}

/* Solve A·q̇ = rhs on the free indices: one DOF directly, several by Crout LU without pivoting
 * (FUN_004af980) and substitution (FUN_004afbd0). */
static void solve_rates(MBBody *b, double a[6][6], const double rhs[6])
{
    const int n = b->ndof, *p = b->dof;
    if (n == 1) {
        b->qd[p[0]] = recip(a[p[0]][p[0]]) * rhs[p[0]];
        return;
    }
    double lu[6][6] = {{0}};
    for (int j = 0; j < n; j++) {
        int pj = p[j];
        for (int i = 0; i < n; i++) {
            int pi = p[i], m = i < j ? i : j;
            double sum = a[pi][pj];
            for (int k = 0; k < m; k++)
                sum -= lu[pi][p[k]] * lu[p[k]][pj];
            lu[pi][pj] = sum;
        }
        if (j != n - 1) {
            double r = recip(lu[pj][pj]);
            for (int i = j + 1; i < n; i++)
                lu[p[i]][pj] *= r;
        }
    }
    double *x = b->qd;
    for (int i = 0; i < n; i++) {
        double sum = rhs[p[i]];
        for (int k = 0; k < i; k++)
            sum -= lu[p[i]][p[k]] * x[p[k]];
        x[p[i]] = sum;
    }
    for (int i = n - 1; i >= 0; i--) {
        double sum = x[p[i]];
        for (int k = i + 1; k < n; k++)
            sum -= lu[p[i]][p[k]] * x[p[k]];
        x[p[i]] = recip(lu[p[i]][p[i]]) * sum;
    }
}

/* FUN_004af870 (root) / FUN_004afd90 (child) */
static void outward(MBSystem *s, int i)
{
    MBBody *b = &s->body[i];
    double vin[6] = {0};
    if (b->parent >= 0) {
        const MBBody *p = &s->body[b->parent];
        for (int r = 0; r < 6; r++) {
            double sum = 0.0;
            for (int k = 0; k < 6; k++)
                sum += b->X[k][r] * p->v[k];
            vin[r] = sum;
        }
        memcpy(b->v, vin, sizeof vin);
    }
    if (b->ndof > 0) {
        double a[6][6], rhs[6];
        for (int r = 0; r < 6; r++) {
            double free = 1.0 - b->locked[r], iav = 0.0;
            for (int c = 0; c < 6; c++) {
                a[r][c] = free * b->IA[r][c];
                iav += a[r][c] * vin[c];
            }
            rhs[r] = free * b->h[r] - iav;
        }
        solve_rates(b, a, rhs);
        for (int r = 0; r < 6; r++)
            b->v[r] = (b->parent >= 0 ? vin[r] : 0.0) + b->qd[r];
    }
    for (int c = b->first_child; c >= 0; c = s->body[c].next_sibling)
        outward(s, c);
}

void mb_velocity_solve(MBSystem *s)
{
    for (int r = 0; r < s->nroots; r++)
        inward(s, s->roots[r]);
    for (int r = 0; r < s->nroots; r++)
        outward(s, s->roots[r]);
}

/* ---- state -------------------------------------------------------------------------------- */

void mb_get_state(const MBSystem *s, double *out)
{
    for (int k = 0; k < s->nbodies; k++) {
        const MBBody *b = &s->body[s->order[k]];
        unsigned kind = MB_PRESCRIBED_KIND(b->flags);
        for (int i = 0; i < 3; i++) {
            if ((b->flags & (1u << i)) || kind == (unsigned)i + 1) {
                *out++ = b->d[i];
                *out++ = b->qd[i];
            }
        }
        if (has_angle(b)) {
            *out++ = b->angle;
            *out++ = b->qd[3 + axis_of(b)];
        } else if (b->flags & MB_FREE_ROT) {
            *out++ = b->quat.x;
            *out++ = b->quat.y;
            *out++ = b->quat.z;
            *out++ = b->quat.w;
            for (int i = 3; i < 6; i++)
                *out++ = b->qd[i];
        }
    }
}

/* Kinematics and velocities at the saved positions (FUN_004b0510 / FUN_004b05a0, without the
 * original's one-step position advance at set-up). */
static void settle_state(MBSystem *s)
{
    for (int k = 0; k < s->nbodies; k++) {
        MBBody *b = &s->body[s->order[k]];
        body_positions(s, b, b->qd0, 0.0);
        memcpy(b->qd, b->qd0, sizeof b->qd);
        memset(b->f, 0, sizeof b->f);
        memset(b->f0, 0, sizeof b->f0);
        if (b->parent >= 0) {
            const MBBody *p = &s->body[b->parent];
            body_transform(s, b);
            for (int r = 0; r < 6; r++) {
                double sum = 0.0;
                for (int c = 0; c < 6; c++)
                    sum += b->X[c][r] * p->v[c];
                b->v[r] = sum + b->qd[r];
            }
        } else {
            memcpy(b->v, b->qd, sizeof b->v);
        }
        b->joint_rot0 = b->joint_rot;
        b->body_rot0 = b->body_rot;
        memcpy(b->X0, b->X, sizeof b->X0);
        inertia_mul(b, b->v, b->h0);
        memcpy(b->h, b->h0, sizeof b->h);
    }
}

void mb_set_state(MBSystem *s, const double *in)
{
    for (int k = 0; k < s->nbodies; k++) {
        MBBody *b = &s->body[s->order[k]];
        unsigned kind = MB_PRESCRIBED_KIND(b->flags);
        memset(b->qd0, 0, sizeof b->qd0);
        for (int i = 0; i < 3; i++) {
            if ((b->flags & (1u << i)) || kind == (unsigned)i + 1) {
                b->d0[i] = *in++;
                b->qd0[i] = *in++;
                if (kind == (unsigned)i + 1)
                    s->input[b->input] = b->d0[i];
            }
        }
        if (has_angle(b)) {
            b->angle0 = *in++;
            b->qd0[3 + axis_of(b)] = *in++;
            if (kind >= 4)
                s->input[b->input] = b->angle0;
        } else if (b->flags & MB_FREE_ROT) {
            b->quat0.x = *in++;
            b->quat0.y = *in++;
            b->quat0.z = *in++;
            b->quat0.w = *in++;
            for (int i = 3; i < 6; i++)
                b->qd0[i] = *in++;
        }
    }
    settle_state(s);
}

void mb_reset(MBSystem *s)
{
    for (int i = 0; i < s->nbodies; i++) {
        MBBody *b = &s->body[i];
        memset(b->d0, 0, sizeof b->d0);
        memset(b->qd0, 0, sizeof b->qd0);
        b->angle0 = 0.0;
        b->quat0 = rquat_identity();
    }
    for (int i = 0; i < s->ninputs; i++)
        s->input[i] = 0.0;
    settle_state(s);
}

/* ---- integration -------------------------------------------------------------------------- */

static void predict_body(MBSystem *s, int i, double dt)
{
    MBBody *b = &s->body[i];
    body_positions(s, b, b->qd0, dt);
    body_momentum(b, b->f0, dt);
    for (int c = b->first_child; c >= 0; c = s->body[c].next_sibling)
        predict_body(s, c, dt);
}

/* FUN_004afef0 + block 0x7be72c */
void mb_predict(MBSystem *s, double dt)
{
    for (int r = 0; r < s->nroots; r++)
        predict_body(s, s->roots[r], dt);
    mb_velocity_solve(s);
}

static void correct_body(MBSystem *s, int i, double dt)
{
    MBBody *b = &s->body[i];
    double rates[6];
    for (int k = 0; k < 6; k++)
        rates[k] = b->qd0[k] + b->qd[k];
    body_positions(s, b, rates, 0.5 * dt);
    body_momentum(b, b->f0, 0.5 * dt);
    for (int k = 0; k < 6; k++)
        b->h[k] += 0.5 * dt * b->f[k];
    for (int c = b->first_child; c >= 0; c = s->body[c].next_sibling)
        correct_body(s, c, dt);
}

/* ---- second-order carry-over (extended profile, not the original) -------------------------- */

/* Local spatial vector (linear in the joint frame, angular in the body frame) to the world, or
 * back with `inverse`. */
static void spatial_rotate(const RM3 *jr, const RM3 *br, const double in[6], double out[6],
                           bool inverse)
{
    RV3 l = v3_of(in), a = v3_of(in + 3);
    v3_put(out, inverse ? rm3_tmul_v(jr, l) : rm3_mul_v(jr, l));
    v3_put(out + 3, inverse ? rm3_tmul_v(br, a) : rm3_mul_v(br, a));
}

/* Generalised momenta of local body momenta y (accumulated in place into subtree sums Σ X·y):
 * g = free components of each body's subtree sum. `start` uses the step-start transforms. */
static void project(const MBSystem *s, int i, double (*y)[6], bool start, double (*g)[6])
{
    const MBBody *b = &s->body[i];
    for (int c = b->first_child; c >= 0; c = s->body[c].next_sibling) {
        project(s, c, y, start, g);
        const double (*X)[6] = start ? (const double (*)[6])s->body[c].X0 : (const double (*)[6])s->body[c].X;
        for (int r = 0; r < 6; r++)
            for (int k = 0; k < 6; k++)
                y[i][r] += X[r][k] * y[c][k];
    }
    for (int r = 0; r < 6; r++)
        g[i][r] = (1.0 - b->locked[r]) * y[i][r];
}

/* Add body momenta z (free components only) whose generalised momenta are g (the inverse of
 * project at the current configuration); t receives the subtree sums. */
static void lift(MBSystem *s, int i, double (*g)[6], double (*t)[6])
{
    MBBody *b = &s->body[i];
    double acc[6] = {0};
    for (int c = b->first_child; c >= 0; c = s->body[c].next_sibling) {
        lift(s, c, g, t);
        for (int r = 0; r < 6; r++)
            for (int k = 0; k < 6; k++)
                acc[r] += s->body[c].X[r][k] * t[c][k];
    }
    for (int r = 0; r < 6; r++) {
        double z = (1.0 - b->locked[r]) * (g[i][r] - acc[r]);
        b->h[r] += z;
        t[i][r] = z + acc[r];
    }
}

/* FUN_004b03f0 / FUN_004b0480 + block 0x7be72c */
void mb_correct(MBSystem *s, double dt)
{
    double yw[MB_MAX_BODIES][6], y0[MB_MAX_BODIES][6], yc[MB_MAX_BODIES][6];
    double g0[MB_MAX_BODIES][6], gc[MB_MAX_BODIES][6];
    if (s->second_order_carry) {
        /* y = ½·M·(v_p − v_0) − ½·dt·F_0 in the world (state is at the predicted configuration). */
        for (int i = 0; i < s->nbodies; i++) {
            const MBBody *b = &s->body[i];
            double iv[6], start[6], wp[6], w0[6];
            inertia_mul(b, b->v, iv);
            spatial_rotate(&b->joint_rot, &b->body_rot, iv, wp, false);
            for (int k = 0; k < 6; k++)
                start[k] = 0.5 * b->h0[k] + 0.5 * dt * b->f0[k];
            spatial_rotate(&b->joint_rot0, &b->body_rot0, start, w0, false);
            for (int k = 0; k < 6; k++)
                yw[i][k] = 0.5 * wp[k] - w0[k];
            spatial_rotate(&b->joint_rot0, &b->body_rot0, yw[i], y0[i], true);
        }
    }
    for (int r = 0; r < s->nroots; r++)
        correct_body(s, s->roots[r], dt);
    if (s->second_order_carry) {
        for (int i = 0; i < s->nbodies; i++) {
            MBBody *b = &s->body[i];
            if (b->parent >= 0)
                body_transform(s, b);
            spatial_rotate(&b->joint_rot, &b->body_rot, yw[i], yc[i], true);
        }
        for (int r = 0; r < s->nroots; r++) {
            project(s, s->roots[r], yc, false, gc);
            project(s, s->roots[r], y0, true, g0);
        }
        for (int i = 0; i < s->nbodies; i++)
            for (int k = 0; k < 6; k++)
                gc[i][k] -= g0[i][k];
        for (int r = 0; r < s->nroots; r++)
            lift(s, s->roots[r], gc, yc);
    }
    mb_velocity_solve(s);
}

/* FUN_004af430 */
void mb_commit(MBSystem *s)
{
    for (int i = 0; i < s->nbodies; i++) {
        MBBody *b = &s->body[i];
        memcpy(b->d0, b->d, sizeof b->d0);
        b->joint_rot0 = b->joint_rot;
        b->body_rot0 = b->body_rot;
        b->quat0 = b->quat;
        b->angle0 = b->angle;
        inertia_mul(b, b->v, b->h0);
        memcpy(b->qd0, b->qd, sizeof b->qd0);
        memcpy(b->f0, b->f, sizeof b->f0);
        memcpy(b->X0, b->X, sizeof b->X0);
    }
}

void mb_step(MBSystem *s, double dt, MBForceFn forces, void *user)
{
    mb_predict(s, dt);
    if (forces)
        forces(s, user);
    mb_correct(s, dt);
    if (forces)
        forces(s, user);
    mb_commit(s);
}

void mb_start(MBSystem *s, MBForceFn forces, void *user)
{
    mb_clear_forces(s);
    if (forces)
        forces(s, user);
    mb_commit(s);
}

/* ---- forces ------------------------------------------------------------------------------- */

void mb_clear_forces(MBSystem *s)
{
    for (int i = 0; i < s->nbodies; i++)
        memset(s->body[i].f, 0, sizeof s->body[i].f);
}

void mb_add_wrench(MBSystem *s, int b, const double w[6])
{
    for (int i = 0; i < 6; i++)
        s->body[b].f[i] += w[i];
}

void mb_add_force_world(MBSystem *s, int b, RV3 force, RV3 point)
{
    MBBody *body = &s->body[b];
    RV3 fl = rm3_tmul_v(&body->joint_rot, force);
    RV3 t = rm3_tmul_v(&body->body_rot, rv3_cross(rv3_sub(point, body->pos), force));
    double w[6] = {fl.x, fl.y, fl.z, t.x, t.y, t.z};
    mb_add_wrench(s, b, w);
}

void mb_add_force_at_origin(MBSystem *s, int b, RV3 force_world)
{
    RV3 fl = rm3_tmul_v(&s->body[b].joint_rot, force_world);
    double w[6] = {fl.x, fl.y, fl.z, 0, 0, 0};
    mb_add_wrench(s, b, w);
}

void mb_add_torque_world(MBSystem *s, int b, RV3 torque)
{
    mb_add_torque_body(s, b, rm3_tmul_v(&s->body[b].body_rot, torque));
}

void mb_add_torque_body(MBSystem *s, int b, RV3 torque)
{
    double w[6] = {0, 0, 0, torque.x, torque.y, torque.z};
    mb_add_wrench(s, b, w);
}

void mb_add_joint_wrench(MBSystem *s, int b, const double f[6])
{
    MBBody *body = &s->body[b];
    mb_add_wrench(s, b, f);
    if (body->parent < 0)
        return;
    MBBody *p = &s->body[body->parent];
    for (int r = 0; r < 6; r++) {
        double sum = 0.0;
        for (int k = 0; k < 6; k++)
            sum += body->X[r][k] * f[k];
        p->f[r] -= sum;
    }
}

void mb_add_joint_force(MBSystem *s, int b, int dir, double value)
{
    double f[6] = {0};
    f[dir] = value;
    mb_add_joint_wrench(s, b, f);
}

void mb_add_rate(MBSystem *s, int b, int dir, double dqd)
{
    s->body[b].qd[dir] += dqd;
    s->body[b].v[dir] += dqd;
}

/* ---- queries ------------------------------------------------------------------------------ */

RV3 mb_body_pos(const MBSystem *s, int b) { return s->body[b].pos; }
RM3 mb_body_rot(const MBSystem *s, int b) { return s->body[b].body_rot; }
RM3 mb_joint_rot(const MBSystem *s, int b) { return s->body[b].joint_rot; }

RV3 mb_angular_velocity(const MBSystem *s, int b)
{
    return rm3_mul_v(&s->body[b].body_rot, v3_of(s->body[b].v + 3));
}

RV3 mb_point_velocity(const MBSystem *s, int b, RV3 point)
{
    const MBBody *body = &s->body[b];
    RV3 v = rm3_mul_v(&body->joint_rot, v3_of(body->v));
    return rv3_add(v, rv3_cross(mb_angular_velocity(s, b), rv3_sub(point, body->pos)));
}

double mb_joint_q(const MBSystem *s, int b, int dir)
{
    const MBBody *body = &s->body[b];
    return dir < 3 ? body->d[dir] : body->angle;
}

double mb_joint_qd(const MBSystem *s, int b, int dir) { return s->body[b].qd[dir]; }

const double *mb_spatial_velocity(const MBSystem *s, int b) { return s->body[b].v; }

double mb_kinetic_energy(const MBSystem *s)
{
    double e = 0.0;
    for (int i = 0; i < s->nbodies; i++) {
        const MBBody *b = &s->body[i];
        double iv[6];
        inertia_mul(b, b->v, iv);
        for (int k = 0; k < 6; k++)
            e += 0.5 * iv[k] * b->v[k];
    }
    return e;
}

RV3 mb_linear_momentum(const MBSystem *s)
{
    RV3 p = rv3(0, 0, 0);
    for (int i = 0; i < s->nbodies; i++) {
        const MBBody *b = &s->body[i];
        p = rv3_add(p, rm3_mul_v(&b->joint_rot, rv3_scale(v3_of(b->v), b->mass)));
    }
    return p;
}

RV3 mb_angular_momentum(const MBSystem *s, RV3 about)
{
    RV3 l = rv3(0, 0, 0);
    for (int i = 0; i < s->nbodies; i++) {
        const MBBody *b = &s->body[i];
        RV3 p = rm3_mul_v(&b->joint_rot, rv3_scale(v3_of(b->v), b->mass));
        RV3 la = rv3(b->inertia[0] * b->v[3], b->inertia[1] * b->v[4], b->inertia[2] * b->v[5]);
        l = rv3_add(l, rv3_add(rv3_cross(rv3_sub(b->pos, about), p), rm3_mul_v(&b->body_rot, la)));
    }
    return l;
}
