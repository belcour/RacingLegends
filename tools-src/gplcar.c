/* gplcar: run the clean car simulation (src/race) headless on a flat test plane (or on a track
 * of the game install with --track) and print telemetry. Scripted driver: idle, select first gear, full throttle with auto-shift, then full
 * brake. Used to compare profiles and rates.
 *
 *   gplcar [--car N] [--classic | --extended TICK_HZ STEP_HZ] [--carry original|second]
 *          [--time S] [--brake-at S] [--every S] [--steer X] [--throttle X]
 *          [--root GPLDIR] [--track NAME]
 *
 * --track loads tracks/NAME (race/track) from the game root (default "..") and starts the car on
 * the grid stall 0 of track.ini ([ starting_grid_0 ] stall_0 = dlong dlat).
 */
#include "core/fs.h"
#include "race/collide.h"
#include "race/sim.h"
#include "race/track.h"
#include "race/track_collide.h"
#include "race/world.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void usage(void)
{
    fprintf(stderr, "usage: gplcar [--car N] [--classic | --extended TICK_HZ STEP_HZ]\n"
                    "              [--carry original|second] [--time S] [--brake-at S]\n"
                    "              [--every S] [--steer X] [--throttle X]\n"
                    "              [--root GPLDIR] [--track NAME]\n");
    exit(2);
}

int main(int argc, char **argv)
{
    const char *root = "..", *track_name = NULL;
    RaceSimConfig cfg = race_sim_classic();
    int car_type = 5; /* Lotus */
    double time = 12.0, brake_at = 9.0, every = 0.5, steer = 0.0, throttle = 1.0;
    const char *carry = NULL;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--car") && i + 1 < argc)
            car_type = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--classic"))
            cfg = race_sim_classic();
        else if (!strcmp(argv[i], "--extended") && i + 2 < argc) {
            int tick = atoi(argv[i + 1]), step = atoi(argv[i + 2]);
            cfg = race_sim_extended(tick, step);
            i += 2;
        } else if (!strcmp(argv[i], "--carry") && i + 1 < argc)
            carry = argv[++i];
        else if (!strcmp(argv[i], "--time") && i + 1 < argc)
            time = atof(argv[++i]);
        else if (!strcmp(argv[i], "--brake-at") && i + 1 < argc)
            brake_at = atof(argv[++i]);
        else if (!strcmp(argv[i], "--every") && i + 1 < argc)
            every = atof(argv[++i]);
        else if (!strcmp(argv[i], "--steer") && i + 1 < argc)
            steer = atof(argv[++i]);
        else if (!strcmp(argv[i], "--throttle") && i + 1 < argc)
            throttle = atof(argv[++i]);
        else if (!strcmp(argv[i], "--root") && i + 1 < argc)
            root = argv[++i];
        else if (!strcmp(argv[i], "--track") && i + 1 < argc)
            track_name = argv[++i];
        else
            usage();
    }
    if (carry) {
        if (cfg.profile == RACE_PROFILE_CLASSIC) {
            fprintf(stderr, "gplcar: --carry needs --extended\n");
            return 2;
        }
        cfg.options.second_order_carry = !strcmp(carry, "second");
    }

    RaceFlatGround ground = {0.0, 1};
    CarInit init = {0};
    init.type = car_type;
    init.level = 0;
    init.surface.query = race_flat_query;
    init.surface.user = &ground;
    init.controls.auto_shift = true;
    init.controls.low_speed_steer = true;
    init.controls.steer_nonlinearity = 0.4;
    init.seed = 1;

    Track *track = NULL;
    static TrackSurface ts;
    static TrackCollideGeom geom;
    static TrackLocator locator;
    static CollideRaceLink link;
    CollideWorld *cw = NULL;
    if (track_name) {
        fs_set_root(root);
        track = track_load(track_name);
        if (!track)
            return 1;
        double dl = 0, dt = 0, heading = 0;
        if (!track_grid_stall0(track_name, &dl, &dt))
            fprintf(stderr, "gplcar: no grid stall 0 in track.ini, starting at dlong 0\n");
        RV3 pos;
        track_place(track, dl, dt, &pos, &heading);
        track_surface_init(&ts, track);
        init.surface = track_surface(&ts);
        init.position = pos;
        init.yaw = heading;
        track_collide_geom_init(&geom, track);
        track_locator_init(&locator, track);
        cw = malloc(collide_world_size());
        if (!cw)
            return 1;
        collide_world_init(cw, track_collide_geom, &geom);
        printf("# track %s: %.3f m, grid stall 0 dlong %.2f dlat %.2f -> %.3f %.3f %.3f heading %.2f deg\n",
               track_name, track_length(track), dl, dt, pos.x, pos.y, pos.z, heading * 57.29578);
    }

    RaceWorldConfig wc = {0};
    wc.sim = cfg;
    if (track) {
        wc.track_length = track_length(track);
        wc.locate = track_world_locate;
        wc.locate_user = &locator;
        wc.collide = collide_race_step;
        wc.collide_user = &link;
    }
    RaceWorld world;
    if (!race_world_init(&world, &wc)) {
        free(cw);
        return 1;
    }
    if (race_world_add_car(&world, &init) != 0) {
        race_world_free(&world);
        free(cw);
        return 1;
    }
    if (cw && !collide_race_attach(&link, cw, world.car, world.ncars, world.player)) {
        race_world_free(&world);
        free(cw);
        return 1;
    }
    printf("# profile %s, tick %d Hz, %d steps (%d Hz), slow %d Hz, carry %s\n",
           cfg.profile == RACE_PROFILE_CLASSIC ? "classic" : "extended", cfg.tick_hz,
           cfg.steps_per_tick, cfg.tick_hz * cfg.steps_per_tick, cfg.slow_hz,
           cfg.options.second_order_carry ? "second-order" : "original");
    printf("#      t        x        y       z   km/h    rpm gear  thr  brk%s\n",
           track ? "    dlong   dlat  ride kinds" : "");

    ControlsGates gates = {true, true, false};
    const ControlsInput *inputs[WORLD_MAX_CARS] = {NULL};
    long total = lround(time * cfg.tick_hz), report = lround(every * cfg.tick_hz);
    if (report < 1)
        report = 1;
    for (long n = 0; n <= total; n++) {
        double t = (double)n / cfg.tick_hz;
        ControlsInput in = {0};
        in.h_gear = -1;
        if (t >= 1.0 && t < brake_at) {
            in.throttle = throttle;
            in.shift_up = t < 1.0 + 2.0 / cfg.tick_hz; /* into first; auto-shift does the rest */
            in.steer = steer;
        } else if (t >= brake_at) {
            in.brake = 1.0;
        }
        if (n % report == 0) {
            CarView v;
            race_world_view(&world, 0, 1.0, &v);
            printf("%8.3f %8.3f %8.3f %7.4f %6.1f %6.0f %4d %4.2f %4.2f", t, v.pos.x, v.pos.y,
                   v.pos.z, v.speed * 3.6, v.rpm, v.gear - 1, in.throttle, in.brake);
            if (track) {
                static int hint;
                TrackPos p;
                track_locate(track, v.pos.x, v.pos.y, &hint, &p);
                /* ride: chassis origin above the surface under it; kinds under the wheels */
                printf(" %8.2f %6.2f %5.3f ", p.dlong, p.dlat, v.pos.z - p.z_bump);
                for (int w = 0; w < 4; w++) {
                    int wh = hint;
                    TrackPos q;
                    track_locate(track, v.wheel_pos[w].x, v.wheel_pos[w].y, &wh, &q);
                    printf("%d", q.kind);
                }
            }
            printf("\n");
        }
        inputs[0] = &in;
        if (n < total)
            race_world_tick(&world, inputs, &gates);
    }
    race_world_free(&world);
    free(cw);
    track_free(track);
    return 0;
}
