/* net: car message round trip, foreign/malformed messages, loopback latency, reordering by
 * jitter, loss rate and determinism. */
#include "test.h"

#include "net/net.h"

#include <string.h>

static void test_message(void)
{
    NetCar a;
    memset(&a, 0, sizeof a);
    a.id = 3;
    a.type = 4;
    a.gear = 5;
    a.flags = NET_CAR_RESET;
    a.tick = -123456;
    for (int i = 0; i < 3; i++)
        a.pos[i] = 100.5f * (i + 1);
    a.quat[3] = 1.0f;
    a.rpm = 9000.0f;
    a.steer = -0.05f;
    for (int w = 0; w < 4; w++) {
        a.wheel_rate[w] = 150.0f + w;
        a.hub[w] = -0.1f * w;
        for (int k = 0; k < 3; k++)
            a.wheel[w][k] = (float)(w * 3 + k);
    }
    uint8_t buf[NET_MAX_PACKET];
    size_t n = net_car_encode(&a, buf, sizeof buf);
    CHECK(n == NET_CAR_SIZE);
    CHECK(net_msg_type(buf, n) == NET_MSG_CAR);
    NetCar b;
    CHECK(net_car_decode(buf, n, &b));
    CHECK(memcmp(&a, &b, sizeof a) == 0);
    CHECK(!net_car_decode(buf, n - 1, &b));       /* truncated */
    buf[0] = 'X';
    CHECK(!net_car_decode(buf, n, &b));           /* foreign */
    CHECK(net_car_encode(&a, buf, 10) == 0);      /* no room */
    printf("car message: %zu bytes\n", n);
}

static void test_loopback(void)
{
    NetLoopConfig cfg = {0.050, 0.020, 0.0, 7};
    NetLoop l;
    net_loop_init(&l, &cfg);
    NetTransport a = net_loop_transport(&l, 0), b = net_loop_transport(&l, 1);
    uint8_t msg[4], buf[NET_MAX_PACKET];
    int sent = 200, got = 0, reordered = 0, prev = -1;
    double max_delay = 0.0, min_delay = 1.0;
    double now = 0.0;
    for (int i = 0; i < sent; i++, now += 0.005) {
        memcpy(msg, &i, 4);
        CHECK(net_send(&a, msg, 4, now));
        size_t n;
        CHECK(net_recv(&a, buf, sizeof buf, now) == 0); /* nothing comes back to the sender */
        while ((n = net_recv(&b, buf, sizeof buf, now)) > 0) {
            int k;
            memcpy(&k, buf, 4);
            double delay = now - k * 0.005;
            max_delay = delay > max_delay ? delay : max_delay;
            min_delay = delay < min_delay ? delay : min_delay;
            reordered += k < prev;
            prev = k;
            got++;
        }
    }
    for (int s = 0; s < 40; s++, now += 0.005)
        while (net_recv(&b, buf, sizeof buf, now) > 0)
            got++;
    printf("loopback: %d/%d delivered, delay %.3f..%.3f s, %d reordered\n", got, sent, min_delay,
           max_delay, reordered);
    CHECK(got == sent);
    CHECK(min_delay >= 0.050 - 1e-9 && max_delay <= 0.050 + 0.020 + 0.005 + 1e-9);
    CHECK(reordered > 0); /* jitter of 4 send intervals reorders datagrams */
    net_loop_free(&l);

    /* loss: deterministic for a seed, close to the configured rate */
    NetLoopConfig lossy = {0.0, 0.0, 0.1, 99};
    long dropped[2];
    for (int run = 0; run < 2; run++) {
        net_loop_init(&l, &lossy);
        a = net_loop_transport(&l, 0);
        for (int i = 0; i < 10000; i++)
            net_send(&a, msg, 4, 0.0);
        dropped[run] = l.dropped;
        net_loop_free(&l);
    }
    printf("loss 10 %%: %ld of 10000 dropped (twice)\n", dropped[0]);
    CHECK(dropped[0] == dropped[1]);
    CHECK(dropped[0] > 800 && dropped[0] < 1200);
}

int main(void)
{
    test_message();
    test_loopback();
    return test_failures ? 1 : 0;
}
