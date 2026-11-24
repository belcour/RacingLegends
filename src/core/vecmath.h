#ifndef GPL_CORE_VECMATH_H
#define GPL_CORE_VECMATH_H

#include <math.h>

typedef struct Vec3 { float x, y, z; } Vec3;

/* Affine transform: p' = r * p + t (r is row-major 3x3). */
typedef struct Xform {
    float r[3][3];
    Vec3 t;
} Xform;

/* Column-major 4x4 matrix (GLSL/Vulkan layout). */
typedef struct Mat4 { float m[16]; } Mat4;

static inline Vec3 v3(float x, float y, float z) { return (Vec3){x, y, z}; }
static inline Vec3 v3_add(Vec3 a, Vec3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline Vec3 v3_sub(Vec3 a, Vec3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline Vec3 v3_scale(Vec3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
static inline float v3_dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline Vec3 v3_cross(Vec3 a, Vec3 b)
{
    return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static inline Vec3 v3_norm(Vec3 a)
{
    float l = sqrtf(v3_dot(a, a));
    return l > 0 ? v3_scale(a, 1.0f / l) : a;
}

static inline Xform xf_identity(void)
{
    return (Xform){{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}};
}

static inline Vec3 xf_apply(const Xform *x, Vec3 p)
{
    return v3(x->r[0][0] * p.x + x->r[0][1] * p.y + x->r[0][2] * p.z + x->t.x,
              x->r[1][0] * p.x + x->r[1][1] * p.y + x->r[1][2] * p.z + x->t.y,
              x->r[2][0] * p.x + x->r[2][1] * p.y + x->r[2][2] * p.z + x->t.z);
}

static inline Vec3 xf_rotate(const Xform *x, Vec3 p)
{
    return v3(x->r[0][0] * p.x + x->r[0][1] * p.y + x->r[0][2] * p.z,
              x->r[1][0] * p.x + x->r[1][1] * p.y + x->r[1][2] * p.z,
              x->r[2][0] * p.x + x->r[2][1] * p.y + x->r[2][2] * p.z);
}

/* Inverse of a rigid transform (rotation part orthonormal) applied to a point. */
static inline Vec3 xf_apply_inv(const Xform *x, Vec3 p)
{
    Vec3 d = v3_sub(p, x->t);
    return v3(x->r[0][0] * d.x + x->r[1][0] * d.y + x->r[2][0] * d.z,
              x->r[0][1] * d.x + x->r[1][1] * d.y + x->r[2][1] * d.z,
              x->r[0][2] * d.x + x->r[1][2] * d.y + x->r[2][2] * d.z);
}

/* a * b (apply b first). */
static inline Xform xf_mul(const Xform *a, const Xform *b)
{
    Xform o;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            o.r[i][j] = a->r[i][0] * b->r[0][j] + a->r[i][1] * b->r[1][j] + a->r[i][2] * b->r[2][j];
    o.t = xf_apply(a, b->t);
    return o;
}

static inline Mat4 m4_mul(Mat4 a, Mat4 b)
{
    Mat4 o;
    for (int c = 0; c < 4; c++)
        for (int r = 0; r < 4; r++)
            o.m[c * 4 + r] = a.m[0 * 4 + r] * b.m[c * 4 + 0] + a.m[1 * 4 + r] * b.m[c * 4 + 1] +
                             a.m[2 * 4 + r] * b.m[c * 4 + 2] + a.m[3 * 4 + r] * b.m[c * 4 + 3];
    return o;
}

/* Vulkan clip space: y down, depth 0..1. Reverse-Z is not used. */
static inline Mat4 m4_perspective(float fovy, float aspect, float zn, float zf)
{
    float f = 1.0f / tanf(fovy * 0.5f);
    Mat4 o = {{0}};
    o.m[0] = f / aspect;
    o.m[5] = -f;
    o.m[10] = zf / (zn - zf);
    o.m[11] = -1.0f;
    o.m[14] = zn * zf / (zn - zf);
    return o;
}

/* Reversed-Z perspective with an infinite far plane: depth = zn / distance (1 at the near
 * plane, 0 at infinity); use with a depth clear of 0 and a GREATER test. */
static inline Mat4 m4_perspective_reverse_z(float fovy, float aspect, float zn)
{
    float f = 1.0f / tanf(fovy * 0.5f);
    Mat4 o = {{0}};
    o.m[0] = f / aspect;
    o.m[5] = -f;
    o.m[11] = -1.0f;
    o.m[14] = zn;
    return o;
}

/* Right-handed look-at view matrix. */
static inline Mat4 m4_look_at(Vec3 eye, Vec3 at, Vec3 up)
{
    Vec3 f = v3_norm(v3_sub(at, eye));
    Vec3 s = v3_norm(v3_cross(f, up));
    Vec3 u = v3_cross(s, f);
    Mat4 o = {{s.x, u.x, -f.x, 0, s.y, u.y, -f.y, 0, s.z, u.z, -f.z, 0,
               -v3_dot(s, eye), -v3_dot(u, eye), v3_dot(f, eye), 1}};
    return o;
}

#endif
