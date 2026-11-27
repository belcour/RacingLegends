/* gplcar: run the clean car simulation (src/race) headless on a flat test plane and print
 * telemetry. Scripted driver: idle, select first gear, full throttle with auto-shift, then full
 * brake. Used to compare profiles and rates.
 *
 *   gplcar [--car N] [--classic | --extended TICK_HZ STEP_HZ] [--carry original|second]
 *          [--time S] [--brake-at S] [--every S] [--steer X] [--throttle X]
 */
#include "race/sim.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void usage(void)
{
    fprintf(stderr, "usage: gplcar [--car N] [--classic | --extended TICK_HZ STEP_HZ]\n"
                    "              [--carry original|second] [--time S] [--brake-at S]\n"
                    "              [--every S] [--steer X] [--throttle X]\n");
    exit(2);
}

int main(int argc, char **argv)
{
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

    RaceSim sim;
    if (!race_sim_init(&sim, &cfg, &init))
        return 1;
    printf("# profile %s, tick %d Hz, %d steps (%d Hz), slow %d Hz, carry %s\n",
           cfg.profile == RACE_PROFILE_CLASSIC ? "classic" : "extended", cfg.tick_hz,
           cfg.steps_per_tick, cfg.tick_hz * cfg.steps_per_tick, cfg.slow_hz,
           cfg.options.second_order_carry ? "second-order" : "original");
    printf("#      t        x        y       z   km/h    rpm gear  thr  brk\n");

    ControlsGates gates = {true, true, false};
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
            race_sim_view(&sim, 1.0, &v);
            printf("%8.3f %8.3f %8.3f %7.4f %6.1f %6.0f %4d %4.2f %4.2f\n", t, v.pos.x, v.pos.y,
                   v.pos.z, v.speed * 3.6, v.rpm, v.gear - 1, in.throttle, in.brake);
        }
        if (n < total)
            race_sim_tick(&sim, &in, &gates);
    }
    race_sim_free(&sim);
    return 0;
}
