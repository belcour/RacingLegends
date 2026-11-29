/* game/remotes: tracked cars of other machines (see remotes.h). */
#include "game/remotes.h"

#include <math.h>
#include <string.h>

/* Car state readout cells of the wheel spin rates (LF RF LR RR, FUN_004af140 order). */
static const int wheel_rate_state[CAR_WHEELS] = {18, 24, 28, 32};

void game_remotes_init(GameRemotes *r, CollideWorld *cw, const Track *t, bool proxies)
{
    memset(r, 0, sizeof *r);
    r->cw = cw;
    r->track = t;
    r->proxies = proxies;
}

GameRemote *game_remotes_find(GameRemotes *r, int id)
{
    for (int i = 0; i < r->n; i++)
        if (r->car[i].used && r->car[i].id == id)
            return &r->car[i];
    return NULL;
}

static void end_proxy(GameRemotes *r, GameRemote *c)
{
    if (c->proxy && c->collide >= 0)
        r->cw->car[c->collide].body = NULL;
    c->proxy = false;
}

GameRemote *game_remotes_receive(GameRemotes *r, const NetCar *m)
{
    GameRemote *c = game_remotes_find(r, m->id);
    if (!c) {
        const CarSpec *spec = carspec_get(m->type);
        if (!spec || r->n >= GAME_MAX_CARS)
            return NULL;
        int k = r->cw ? collide_add_car(r->cw, spec, false) : -1;
        if (r->cw && k < 0)
            return NULL;
        c = &r->car[r->n++];
        memset(c, 0, sizeof *c);
        c->used = true;
        c->id = m->id;
        c->type = m->type;
        c->collide = k;
        if (k >= 0) {
            r->cw->car[k].passive = true;
            r->cw->car[k].present = false; /* until the tracker has a pose */
        }
        remote_init(&c->tr);
    }
    if (m->flags & NET_CAR_RESET) { /* re-placed: no velocity from the jump */
        end_proxy(r, c);
        RV3 gp = c->tr.ground_p, gn = c->tr.ground_n;
        remote_init(&c->tr);
        remote_set_ground(&c->tr, gp, gn);
    }
    RQuat q = rquat_norm((RQuat){m->quat[0], m->quat[1], m->quat[2], m->quat[3]});
    if (remote_sample(&c->tr, m->tick, rv3(m->pos[0], m->pos[1], m->pos[2]), q))
        c->last = *m;
    return c;
}

bool game_remote_pose(const GameRemote *c, CollidePose *out)
{
    if (c->proxy) {
        collide_body_pose(&c->body, out);
        return true;
    }
    if (!c->tr.valid)
        return false;
    *out = c->tr.pose;
    return true;
}

void game_remotes_update(GameRemotes *r, double now, double dt, RaceWorld *w)
{
    if (w)
        w->nextra = 0;
    for (int i = 0; i < r->n; i++) {
        GameRemote *c = &r->car[i];
        if (!c->used)
            continue;
        /* ground plane under the car (the physics surface, with bumps) */
        RV3 at = c->tr.valid ? c->tr.pose.pos : c->tr.pos;
        TrackPos tp;
        if (r->track && c->tr.have && track_locate(r->track, at.x, at.y, &c->hint, &tp))
            remote_set_ground(&c->tr, rv3(tp.x, tp.y, tp.z_bump), tp.normal);
        remote_update(&c->tr, now);
        CollidePose pose;
        bool ok = game_remote_pose(c, &pose);
        if (c->collide >= 0) {
            CollideCar *cc = &r->cw->car[c->collide];
            cc->present = ok;
            if (ok && !c->proxy) {
                cc->pose = pose;
                cc->hardness = c->tr.hardness;
            }
        }
        for (int k = 0; k < CAR_WHEELS; k++)
            c->wheel_angle[k] = remainder(c->wheel_angle[k] + c->last.wheel_rate[k] * dt,
                                          2.0 * R_PI);
        if (!ok)
            continue;
        c->speed = rv3_len(pose.vel);
        if (r->track && track_locate(r->track, pose.pos.x, pose.pos.y, &c->hint, &tp)) {
            c->dlong = tp.dlong;
            c->dlat = tp.dlat;
        }
        if (w && w->nextra < WORLD_MAX_CARS)
            w->extra[w->nextra++] = (WorldExtraCar){c->dlong, c->dlat, c->speed};
    }
}

/* Does any car's sphere touch remote collision car k (car pairs of the last evaluation)? */
static bool car_contact(const CollideWorld *w, int k)
{
    for (int i = 0; i < COLLIDE_CAR_PAIRS; i++) {
        const CollideCarPair *p = &w->cp[i];
        if (p->used && p->touch && (p->a == k || p->b == k))
            return true;
    }
    return false;
}

void game_remotes_pre(GameRemotes *r, int stage, double dt)
{
    for (int i = 0; i < r->n; i++) {
        GameRemote *c = &r->car[i];
        if (!c->used || c->collide < 0 || !r->cw->car[c->collide].present)
            continue;
        CollideCar *cc = &r->cw->car[c->collide];
        if (c->proxy) {
            if (stage == 0) {
                if (c->stepped)
                    collide_body_commit(&c->body);
                collide_body_predict(&c->body, dt);
                c->stepped = true;
            } else {
                collide_body_correct(&c->body, dt);
            }
        } else if (stage == 0) {
            /* between samples the tracker pose moves on with its velocity, so a local car does
             * not meet a hull that jumps once per tick. TODO(verify): the original's pose of a
             * non-player car over the sub-steps of FUN_004a4a20. */
            cc->pose.pos = rv3_add(cc->pose.pos, rv3_scale(cc->pose.vel, dt));
        }
    }
}

void game_remotes_post(GameRemotes *r, int stage, double dt)
{
    for (int i = 0; i < r->n; i++) {
        GameRemote *c = &r->car[i];
        if (!c->used || c->collide < 0 || !r->cw->car[c->collide].present)
            continue;
        CollideCar *cc = &r->cw->car[c->collide];
        if (c->proxy)
            collide_body_gravity(&c->body); /* FUN_004a4d50 */
        if (stage != 1)
            continue;
        bool hit = car_contact(r->cw, c->collide);
        if (!c->proxy && hit && r->proxies) {
            /* a local car hit it: a free body takes the pose over (FUN_004e3e80) */
            collide_body_init(&c->body, &cc->shape);
            RQuat q = game_quat_from_m3(&cc->pose.rot);
            collide_body_set(&c->body, cc->pose.pos, q, cc->pose.vel, cc->pose.omega);
            cc->body = &c->body;
            c->proxy = true;
            c->stepped = false;
            c->clear_time = 0.0;
        } else if (c->proxy) {
            c->clear_time = hit ? 0.0 : c->clear_time + dt;
            if (c->clear_time > GAME_PROXY_RELEASE)
                end_proxy(r, c);
        }
    }
}

void game_remotes_end_tick(GameRemotes *r)
{
    for (int i = 0; i < r->n; i++) {
        GameRemote *c = &r->car[i];
        if (!c->used)
            continue;
        c->prev = c->cur;
        c->valid_prev = c->valid;
        c->valid = game_remote_pose(c, &c->cur);
        if (!c->valid_prev)
            c->prev = c->cur;
    }
}

RQuat game_quat_from_m3(const RM3 *m)
{
    const double (*a)[3] = m->m;
    double tr = a[0][0] + a[1][1] + a[2][2];
    RQuat q;
    if (tr > 0.0) {
        double s = sqrt(tr + 1.0) * 2.0;
        q = (RQuat){(a[2][1] - a[1][2]) / s, (a[0][2] - a[2][0]) / s, (a[1][0] - a[0][1]) / s,
                    0.25 * s};
    } else if (a[0][0] > a[1][1] && a[0][0] > a[2][2]) {
        double s = sqrt(1.0 + a[0][0] - a[1][1] - a[2][2]) * 2.0;
        q = (RQuat){0.25 * s, (a[0][1] + a[1][0]) / s, (a[0][2] + a[2][0]) / s,
                    (a[2][1] - a[1][2]) / s};
    } else if (a[1][1] > a[2][2]) {
        double s = sqrt(1.0 + a[1][1] - a[0][0] - a[2][2]) * 2.0;
        q = (RQuat){(a[0][1] + a[1][0]) / s, 0.25 * s, (a[1][2] + a[2][1]) / s,
                    (a[0][2] - a[2][0]) / s};
    } else {
        double s = sqrt(1.0 + a[2][2] - a[0][0] - a[1][1]) * 2.0;
        q = (RQuat){(a[0][2] + a[2][0]) / s, (a[1][2] + a[2][1]) / s, 0.25 * s,
                    (a[1][0] - a[0][1]) / s};
    }
    return rquat_norm(q);
}

void game_car_message(const Car *car, int id, int32_t tick, uint8_t flags, NetCar *out)
{
    CarView v;
    car_view(car, &v);
    RM3 R = rquat_to_m3(v.rot);
    memset(out, 0, sizeof *out);
    out->id = (uint8_t)id;
    out->type = (uint8_t)car->type;
    out->gear = (uint8_t)(v.gear < 0 ? 0 : v.gear);
    out->flags = flags;
    out->tick = tick;
    out->pos[0] = (float)v.pos.x;
    out->pos[1] = (float)v.pos.y;
    out->pos[2] = (float)v.pos.z;
    out->quat[0] = (float)v.rot.x;
    out->quat[1] = (float)v.rot.y;
    out->quat[2] = (float)v.rot.z;
    out->quat[3] = (float)v.rot.w;
    out->rpm = (float)v.rpm;
    out->steer = (float)v.wheel_steer[0];
    for (int w = 0; w < CAR_WHEELS; w++) {
        out->wheel_rate[w] = (float)car->readout[wheel_rate_state[w]];
        RV3 local = rm3_tmul_v(&R, rv3_sub(v.wheel_pos[w], v.pos));
        out->wheel[w][0] = (float)local.x;
        out->wheel[w][1] = (float)local.y;
        out->wheel[w][2] = (float)local.z;
        /* FUN_004a20d0 + FUN_0049fc50: hub offset = clamp(travel, ±0.2) + slider origin z */
        out->hub[w] = (float)(r_clamp(v.travel[w], -0.2, 0.2) +
                              car->mb.body[car->slider_body[w]].origin.z);
    }
}
