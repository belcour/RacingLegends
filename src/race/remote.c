/* race/remote: pose tracker (see remote.h). */
#include "race/remote.h"

#include <math.h>
#include <string.h>

#define RIDE_MIN 0.225       /* 0.225: lowest chassis origin height above the ground plane */
#define RIDE_STALE 0.29      /* 0.29: height a stale sample is blended to */
#define STALE_FROM 6         /* |n| ≥ 6 starts the blend, (|n| − 5)·0.2 */
#define STALE_FULL 10
#define HARD_TICKS 9.0       /* hardness exp(−(n/9)²) */

void remote_init(RemoteTracker *t)
{
    memset(t, 0, sizeof *t);
    t->q = rquat_identity();
    t->ground_n = rv3(0, 0, 1);
    t->pose.rot = rm3_identity();
}

/* FUN_00498ca0: forget everything (the car disappears until the next sample). */
static void reset(RemoteTracker *t)
{
    RV3 gp = t->ground_p, gn = t->ground_n;
    remote_init(t);
    t->ground_p = gp;
    t->ground_n = gn;
}

static RQuat qsub(RQuat a, RQuat b) { return (RQuat){a.x - b.x, a.y - b.y, a.z - b.z, a.w - b.w}; }
static RQuat qadd(RQuat a, RQuat b) { return (RQuat){a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w}; }

/* FUN_00498ce0: velocity, body rate and acceleration from the sample n ticks after the stored
 * one. rate = ticks per second (k = rate/n per tick gap). */
static void derive(RemoteTracker *t, int n, RV3 p, RQuat q)
{
    double k = (double)REMOTE_TICK_HZ / n;
    RV3 v_new = rv3_scale(rv3_sub(p, t->pos), k);
    RQuat dq = qsub(q, t->q);
    if (dq.x * dq.x + dq.y * dq.y + dq.z * dq.z + dq.w * dq.w >= 1.0)
        dq = qadd(q, t->q); /* the other hemisphere */
    /* body rate = 2·vec(q* ⊗ q̇) */
    RV3 qv = rv3(q.x, q.y, q.z), dv = rv3(dq.x, dq.y, dq.z);
    RV3 c = rv3_cross(qv, dv);
    RV3 w_new = rv3_scale(rv3_sub(rv3_sub(rv3_scale(dv, q.w), rv3_scale(qv, dq.w)), c), 2.0 * k);
    if (!t->have_vel) {
        t->lag = n * 0.5;
    } else {
        v_new = rv3_add(rv3_scale(v_new, 0.5), rv3_scale(t->vel, 0.5));
        t->lag = t->lag * 0.5 + n * 0.75;
        RV3 a = rv3_scale(rv3_sub(v_new, t->vel), k);
        if (t->have_acc) {
            a = rv3_add(a, rv3_scale(t->ground_n, t->vert_acc - rv3_dot(a, t->ground_n)));
            a = rv3_add(rv3_scale(t->acc, 0.5), rv3_scale(a, 0.5));
        }
        t->acc = a;
        t->have_acc = true;
        w_new = rv3_add(rv3_scale(t->omega, 0.5), rv3_scale(w_new, 0.5));
    }
    t->vel = v_new;
    t->omega = w_new;
    t->have_vel = true;
}

bool remote_sample(RemoteTracker *t, int32_t tick, RV3 pos, RQuat q)
{
    if (t->have) {
        int32_t n = tick - t->tick;
        if (n < -REMOTE_MAX_GAP)
            reset(t);
        else if (n < 1)
            return false;
        else if (n <= REMOTE_MAX_GAP)
            derive(t, (int)n, pos, q);
    }
    t->pos = pos;
    t->q = q;
    t->tick = tick;
    t->have = true;
    return true;
}

void remote_set_ground(RemoteTracker *t, RV3 point, RV3 normal)
{
    t->ground_p = point;
    t->ground_n = normal;
}

void remote_update(RemoteTracker *t, double now)
{
    t->valid = false;
    if (!t->have)
        return;
    double n = now - t->tick;
    if (n < -REMOTE_MAX_GAP || n > REMOTE_MAX_GAP) {
        reset(t);
        return;
    }
    const double dt = 1.0 / REMOTE_TICK_HZ;
    RV3 p = t->pos;
    RQuat q = t->q;
    if (n != 0.0) {
        double s = (t->lag + 0.5 * n) * dt, tt = n * dt;
        p = rv3_add(t->pos, rv3_scale(rv3_add(t->vel, rv3_scale(t->acc, s)), tt));
        double h = t->omega.z * tt * 0.5;
        RQuat dq = rquat_mul(t->q, (RQuat){0.0, 0.0, h, 0.0});
        q = rquat_norm(qadd(t->q, dq));
    }
    /* ride height against the ground plane */
    RV3 nrm = t->ground_n;
    double h = rv3_dot(nrm, rv3_sub(p, t->ground_p));
    int m = (int)floor(fabs(n));
    double f = m < STALE_FROM ? 0.0 : m < STALE_FULL ? (m - 5) * 0.2 : 1.0;
    double h2 = h < RIDE_MIN ? RIDE_MIN : h;
    if (f > 0.0)
        h2 = (1.0 - f) * h2 + f * RIDE_STALE;
    if (h2 != h) {
        p = rv3_add(p, rv3_scale(nrm, h2 - h));
        double vn = rv3_dot(nrm, t->vel);
        if (vn < 0.0) /* the original removes it from the tracker's velocity itself */
            t->vel = rv3_sub(t->vel, rv3_scale(nrm, vn));
    }
    double va = (h - RIDE_STALE) * -20.0, vg = nrm.z * -9.8;
    t->vert_acc = ((va < vg ? vg : va) + t->vert_acc) * 0.5;

    t->pose.pos = p;
    t->pose.rot = rquat_to_m3(q);
    t->pose.vel = t->vel;
    t->pose.omega = t->omega;
    t->age = n;
    t->hardness = exp(-(n / HARD_TICKS) * (n / HARD_TICKS));
    t->valid = true;
}
