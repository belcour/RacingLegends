/* net: multiplayer messages and transports.
 *
 * Messages are little-endian byte strings (core/bytes.h), never structs on the wire:
 *
 *   header   u8 'G', u8 NET_VERSION, u8 message type
 *   NET_MSG_CAR (sender → everyone, once per sample; the original's pose sample, FUN_00499140):
 *            u8 car id, u8 car type, u8 gear (controls numbering: 0 R, 1 N, 2 first …), u8 flags,
 *            s32 tick (sender's 36 Hz session tick), f32 pos[3] (chassis origin, world m),
 *            f32 quat[4] (x y z w, body → world) — what the tracker needs —, then presentation
 *            only: f32 rpm, f32 front steer angle (rad), f32 wheel spin rate[4] (rad/s),
 *            f32 wheel centre[4][3] (chassis frame, m), f32 hub offset[4] (3DO hub travel, m)
 *
 * A transport moves whole messages (datagram semantics: they may arrive late, out of order or
 * not at all; senders repeat state instead of retransmitting). `now` is the caller's session
 * time in seconds. The loopback transport delivers inside one process with configurable
 * latency, jitter and loss (deterministic from a seed), so a single-player session goes through
 * exactly the code path a LAN/internet transport (UDP, in src/platform/) will use.
 *
 * Ownership: NetLoop owns its queues (net_loop_free). */
#ifndef GPL_NET_NET_H
#define GPL_NET_NET_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define NET_VERSION 1
#define NET_MAX_PACKET 256

enum { NET_MSG_CAR = 1 };

enum { NET_CAR_RESET = 1 }; /* the car was re-placed: trackers drop their history */

typedef struct NetCar {
    uint8_t id, type, gear, flags;
    int32_t tick;
    float pos[3], quat[4];
    float rpm, steer;
    float wheel_rate[4];
    float wheel[4][3];
    float hub[4];
} NetCar;

#define NET_CAR_SIZE (3 + 4 + 4 + 12 + 16 + 8 + 16 + 48 + 16)

/* Encode into buf (≥ NET_CAR_SIZE bytes); returns the length. */
size_t net_car_encode(const NetCar *c, uint8_t *buf, size_t max);
/* Decode; false on a foreign or malformed message. */
bool net_car_decode(const uint8_t *buf, size_t len, NetCar *c);
/* Message type of a received buffer, or −1. */
int net_msg_type(const uint8_t *buf, size_t len);

typedef struct NetTransport {
    void *user;
    bool (*send)(void *user, const uint8_t *data, size_t len, double now);
    /* Next message due at `now` into buf; returns its length, 0 when none. */
    size_t (*recv)(void *user, uint8_t *buf, size_t max, double now);
} NetTransport;

static inline bool net_send(const NetTransport *t, const uint8_t *d, size_t n, double now)
{
    return t->send(t->user, d, n, now);
}
static inline size_t net_recv(const NetTransport *t, uint8_t *buf, size_t max, double now)
{
    return t->recv(t->user, buf, max, now);
}

/* ---- loopback ---------------------------------------------------------------------------- */

typedef struct NetLoopConfig {
    double latency;          /* s, one way */
    double jitter;           /* s, uniform 0..jitter added per message (reorders) */
    double loss;             /* 0..1 */
    uint32_t seed;
} NetLoopConfig;

typedef struct NetLoopPacket {
    double deliver;
    uint32_t seq;
    uint16_t len;
    uint8_t data[NET_MAX_PACKET];
} NetLoopPacket;

typedef struct NetLoopQueue {
    NetLoopPacket *pk;
    int n, cap;
} NetLoopQueue;

struct NetLoop;
typedef struct NetLoopEnd {
    struct NetLoop *loop;
    int side;                /* 0 sends on queue 0 and receives from queue 1, 1 the reverse */
} NetLoopEnd;

typedef struct NetLoop {
    NetLoopConfig cfg;
    uint32_t rng, seq;
    NetLoopQueue q[2];
    NetLoopEnd end[2];
    long sent, dropped;
} NetLoop;

/* Presets: LAN (5 ms ± 2 ms, no loss) and a typical internet path (60 ms ± 20 ms, 2 % loss). */
NetLoopConfig net_loop_lan(void);
NetLoopConfig net_loop_internet(void);
void net_loop_init(NetLoop *l, const NetLoopConfig *cfg);
void net_loop_free(NetLoop *l);
/* Endpoint `side` (0 or 1) as a transport. */
NetTransport net_loop_transport(NetLoop *l, int side);

#endif
