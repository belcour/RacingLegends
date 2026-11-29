/* game: a whole session on the installed Daytona — a host with three AI cars and a client whose
 * car is driven by the autopilot, connected through the loopback transport (internet preset:
 * 60 ms ± 20 ms, 2 % loss). Every car must lap, the client's dead-reckoned view of the AI cars
 * must stay close to the host's truth, and the host must see the client's car. Needs GPL_DIR. */
#include "test.h"

#include "core/fs.h"
#include "game/client.h"
#include "game/host.h"

#include <string.h>

#define SECONDS 150.0
#define FRAME (1.0 / 120.0)

static int lap_crossings(double *last, double dlong, double len)
{
    int n = dlong < *last - 0.5 * len;
    *last = dlong;
    return n;
}

int main(void)
{
    const char *dir = test_game_dir();
    if (!dir) {
        printf("GPL_DIR not set, skipping\n");
        return TEST_SKIP;
    }
    fs_set_root(dir);
    Track *t = track_load("daytona");
    if (!t) {
        printf("no Daytona track data, skipping\n");
        return TEST_SKIP;
    }
    double len = track_length(t);
    static NetLoop loop;
    NetLoopConfig nc = net_loop_internet();
    net_loop_init(&loop, &nc);

    static GameHost host;
    GameHostConfig hc = game_host_defaults();
    hc.track = t;
    hc.track_name = "daytona";
    hc.nai = 3;
    CHECK(game_host_init(&host, &hc, net_loop_transport(&loop, 0)));

    static GameClient client;
    GameClientConfig cc;
    memset(&cc, 0, sizeof cc);
    cc.track = t;
    cc.track_name = "daytona";
    cc.car_type = 5;
    cc.stall = hc.nai;
    cc.sim = race_sim_extended(144, 1152);
    cc.sample_every = 1;
    cc.autopilot = true;
    cc.autopilot_start = hc.start_time;
    NetTransport ct = net_loop_transport(&loop, 1);
    CHECK(game_client_init(&client, &cc, &ct));
    if (test_failures)
        return 1;

    int laps[GAME_MAX_CARS] = {0}, player_laps = 0;
    double last[GAME_MAX_CARS], player_last = client.world.info[0].dlong;
    for (int i = 0; i < host.world.ncars; i++)
        last[i] = host.ai[i].dlong;
    double err_sum = 0.0, err_max = 0.0;
    long err_n = 0;
    bool finite = true;
    ControlsGates gates = {true, true, false};
    for (double tt = 0.0; tt < SECONDS; tt += FRAME) {
        game_host_advance(&host, FRAME, 8);
        game_client_advance(&client, FRAME, 16, NULL, &gates);
        player_laps += lap_crossings(&player_last, client.world.info[0].dlong, len);
        for (int i = 0; i < host.world.ncars; i++) {
            laps[i] += lap_crossings(&last[i], host.ai[i].dlong, len);
            GameRemote *r = game_remotes_find(&client.remotes, hc.first_id + i);
            CollidePose p;
            if (!r || tt < hc.start_time || r->proxy || !game_remote_pose(r, &p))
                continue;
            finite = finite && isfinite(p.pos.x) && isfinite(p.pos.y) && isfinite(p.pos.z);
            CarView v;
            car_view(host.world.car[i], &v);
            double e = rv3_len(rv3_sub(p.pos, v.pos));
            if (e < 10.0) { /* re-placements show up as one-off jumps */
                err_sum += e;
                err_max = e > err_max ? e : err_max;
                err_n++;
            }
        }
    }
    printf("laps (incl. the grid→line crossing): AI");
    for (int i = 0; i < host.world.ncars; i++)
        printf(" %d", laps[i]);
    printf(", player %d; resets %d\n", player_laps, host.resets);
    printf("client view of the AI: mean %.3f m, max %.3f m over %ld samples; loss %ld/%ld\n",
           err_sum / (double)(err_n ? err_n : 1), err_max, err_n, loop.dropped, loop.sent);
    for (int i = 0; i < host.world.ncars; i++)
        CHECK(laps[i] >= 2);
    CHECK(player_laps >= 2);
    CHECK(host.resets <= 3);
    CHECK(finite);
    CHECK(err_n > 1000);
    CHECK(err_sum / (double)(err_n ? err_n : 1) < 0.8);
    CHECK(client.remotes.n == hc.nai);
    CHECK(host.humans.n == 1 && host.humans.car[0].tr.valid);

    game_client_free(&client);
    game_host_free(&host);
    net_loop_free(&loop);
    track_free(t);
    return test_failures ? 1 : 0;
}
