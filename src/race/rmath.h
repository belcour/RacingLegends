/* race/rmath: small double-precision vector, matrix and quaternion helpers for the simulation.
 *
 * Conventions follow the original car model: right-handed, x forward, y left, z up; matrices
 * are row-major 3x3 and act on column vectors (v' = M·v); quaternions are Hamilton (x, y, z, w)
 * and rotate body -> world. Everything is header-only and portable C17. */
#ifndef GPL_RACE_RMATH_H
#define GPL_RACE_RMATH_H

#include <math.h>

#define R_PI 3.14159265358979323846
#define R_IN_M 0.02538      /* the original's metres per inch (not 0.0254) */
#define R_LBIN_NM 175.0     /* the original's lb/in -> N/m (0x55d0..: -175 * rate) */

typedef struct RV3 { double x, y, z; } RV3;
typedef struct RM3 { double m[3][3]; } RM3;
typedef struct RQuat { double x, y, z, w; } RQuat;

static inline RV3 rv3(double x, double y, double z) { return (RV3){x, y, z}; }
static inline RV3 rv3_add(RV3 a, RV3 b) { return rv3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline RV3 rv3_sub(RV3 a, RV3 b) { return rv3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline RV3 rv3_scale(RV3 a, double s) { return rv3(a.x * s, a.y * s, a.z * s); }
static inline RV3 rv3_neg(RV3 a) { return rv3(-a.x, -a.y, -a.z); }
static inline double rv3_dot(RV3 a, RV3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline double rv3_len(RV3 a) { return sqrt(rv3_dot(a, a)); }
static inline RV3 rv3_cross(RV3 a, RV3 b)
{
    return rv3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static inline RV3 rv3_norm(RV3 a)
{
    double l = rv3_len(a);
    return l > 0 ? rv3_scale(a, 1.0 / l) : a;
}
static inline double rv3_get(RV3 a, int i) { return i == 0 ? a.x : i == 1 ? a.y : a.z; }

static inline RM3 rm3_identity(void) { return (RM3){{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}}; }
static inline RV3 rm3_mul_v(const RM3 *a, RV3 v)
{
    return rv3(a->m[0][0] * v.x + a->m[0][1] * v.y + a->m[0][2] * v.z,
               a->m[1][0] * v.x + a->m[1][1] * v.y + a->m[1][2] * v.z,
               a->m[2][0] * v.x + a->m[2][1] * v.y + a->m[2][2] * v.z);
}
/* Mᵀ·v */
static inline RV3 rm3_tmul_v(const RM3 *a, RV3 v)
{
    return rv3(a->m[0][0] * v.x + a->m[1][0] * v.y + a->m[2][0] * v.z,
               a->m[0][1] * v.x + a->m[1][1] * v.y + a->m[2][1] * v.z,
               a->m[0][2] * v.x + a->m[1][2] * v.y + a->m[2][2] * v.z);
}
static inline RM3 rm3_mul(const RM3 *a, const RM3 *b)
{
    RM3 r;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            r.m[i][j] = a->m[i][0] * b->m[0][j] + a->m[i][1] * b->m[1][j] + a->m[i][2] * b->m[2][j];
    return r;
}
static inline RM3 rm3_transpose(const RM3 *a)
{
    RM3 r;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            r.m[i][j] = a->m[j][i];
    return r;
}
/* Rotation about a principal axis (0 = x, 1 = y, 2 = z) by angle a (right-handed). */
static inline RM3 rm3_axis(int axis, double a)
{
    double c = cos(a), s = sin(a);
    RM3 r = rm3_identity();
    int i = (axis + 1) % 3, j = (axis + 2) % 3;
    r.m[i][i] = c;
    r.m[i][j] = -s;
    r.m[j][i] = s;
    r.m[j][j] = c;
    return r;
}

static inline RQuat rquat_identity(void) { return (RQuat){0, 0, 0, 1}; }
static inline RQuat rquat_mul(RQuat a, RQuat b)
{
    return (RQuat){a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                   a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                   a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
                   a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}
static inline RQuat rquat_norm(RQuat q)
{
    double l = sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    return l > 0 ? (RQuat){q.x / l, q.y / l, q.z / l, q.w / l} : rquat_identity();
}
static inline RM3 rquat_to_m3(RQuat q)
{
    double x = q.x, y = q.y, z = q.z, w = q.w;
    return (RM3){{{1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
                  {2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
                  {2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)}}};
}

static inline double r_clamp(double x, double lo, double hi) { return x < lo ? lo : x > hi ? hi : x; }

#endif
