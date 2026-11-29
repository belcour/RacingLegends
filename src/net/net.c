/* net: messages and the loopback transport (see net.h). */
#include "net/net.h"

#include "core/bytes.h"

#include <stdlib.h>
#include <string.h>

#define MAGIC 'G'
#define HEADER 3

int net_msg_type(const uint8_t *buf, size_t len)
{
    if (len < HEADER || buf[0] != MAGIC || buf[1] != NET_VERSION)
        return -1;
    return buf[2];
}

size_t net_car_encode(const NetCar *c, uint8_t *buf, size_t max)
{
    if (max < NET_CAR_SIZE)
        return 0;
    uint8_t *p = buf;
    *p++ = MAGIC;
    *p++ = NET_VERSION;
    *p++ = NET_MSG_CAR;
    *p++ = c->id;
    *p++ = c->type;
    *p++ = c->gear;
    *p++ = c->flags;
    wr_u32(p, (uint32_t)c->tick);
    p += 4;
#define PUTF(v) do { wr_f32(p, (v)); p += 4; } while (0)
    for (int i = 0; i < 3; i++) PUTF(c->pos[i]);
    for (int i = 0; i < 4; i++) PUTF(c->quat[i]);
    PUTF(c->rpm);
    PUTF(c->steer);
    for (int i = 0; i < 4; i++) PUTF(c->wheel_rate[i]);
    for (int i = 0; i < 4; i++)
        for (int k = 0; k < 3; k++) PUTF(c->wheel[i][k]);
    for (int i = 0; i < 4; i++) PUTF(c->hub[i]);
#undef PUTF
    return (size_t)(p - buf);
}

bool net_car_decode(const uint8_t *buf, size_t len, NetCar *c)
{
    if (len != NET_CAR_SIZE || net_msg_type(buf, len) != NET_MSG_CAR)
        return false;
    const uint8_t *p = buf + HEADER;
    c->id = *p++;
    c->type = *p++;
    c->gear = *p++;
    c->flags = *p++;
    c->tick = rd_s32(p);
    p += 4;
#define GETF(v) do { (v) = rd_f32(p); p += 4; } while (0)
    for (int i = 0; i < 3; i++) GETF(c->pos[i]);
    for (int i = 0; i < 4; i++) GETF(c->quat[i]);
    GETF(c->rpm);
    GETF(c->steer);
    for (int i = 0; i < 4; i++) GETF(c->wheel_rate[i]);
    for (int i = 0; i < 4; i++)
        for (int k = 0; k < 3; k++) GETF(c->wheel[i][k]);
    for (int i = 0; i < 4; i++) GETF(c->hub[i]);
#undef GETF
    return true;
}

/* ---- loopback ---------------------------------------------------------------------------- */

NetLoopConfig net_loop_lan(void) { return (NetLoopConfig){0.005, 0.002, 0.0, 1}; }
NetLoopConfig net_loop_internet(void) { return (NetLoopConfig){0.060, 0.020, 0.02, 1}; }

static double uniform(uint32_t *s) /* xorshift32 → [0, 1) */
{
    uint32_t x = *s ? *s : 0x9e3779b9u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *s = x;
    return (x >> 8) * (1.0 / 16777216.0);
}

static bool loop_send(void *user, const uint8_t *data, size_t len, double now)
{
    NetLoopEnd *e = user;
    NetLoop *l = e->loop;
    if (len > NET_MAX_PACKET)
        return false;
    l->sent++;
    double r = uniform(&l->rng);
    if (r < l->cfg.loss) {
        l->dropped++;
        return true; /* datagrams vanish silently */
    }
    NetLoopQueue *q = &l->q[e->side];
    if (q->n == q->cap) {
        int cap = q->cap ? q->cap * 2 : 256;
        NetLoopPacket *pk = realloc(q->pk, (size_t)cap * sizeof *pk);
        if (!pk)
            return false;
        q->pk = pk;
        q->cap = cap;
    }
    NetLoopPacket *p = &q->pk[q->n++];
    p->deliver = now + l->cfg.latency + l->cfg.jitter * uniform(&l->rng);
    p->seq = l->seq++;
    p->len = (uint16_t)len;
    memcpy(p->data, data, len);
    return true;
}

static size_t loop_recv(void *user, uint8_t *buf, size_t max, double now)
{
    NetLoopEnd *e = user;
    NetLoopQueue *q = &e->loop->q[1 - e->side];
    int best = -1;
    for (int i = 0; i < q->n; i++) {
        const NetLoopPacket *p = &q->pk[i];
        if (p->deliver > now)
            continue;
        if (best < 0 || p->deliver < q->pk[best].deliver ||
            (p->deliver == q->pk[best].deliver && p->seq < q->pk[best].seq))
            best = i;
    }
    if (best < 0)
        return 0;
    size_t len = q->pk[best].len;
    if (len > max)
        len = 0; /* too big for the caller: dropped */
    else
        memcpy(buf, q->pk[best].data, len);
    q->pk[best] = q->pk[--q->n];
    return len;
}

void net_loop_init(NetLoop *l, const NetLoopConfig *cfg)
{
    memset(l, 0, sizeof *l);
    l->cfg = *cfg;
    l->rng = cfg->seed ? cfg->seed : 1;
    for (int s = 0; s < 2; s++) {
        l->end[s].loop = l;
        l->end[s].side = s;
    }
}

void net_loop_free(NetLoop *l)
{
    free(l->q[0].pk);
    free(l->q[1].pk);
    memset(l, 0, sizeof *l);
}

NetTransport net_loop_transport(NetLoop *l, int side)
{
    NetTransport t = {&l->end[side & 1], loop_send, loop_recv};
    return t;
}
