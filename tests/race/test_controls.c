/* race/controls: pedal spreading, keyboard ramps, and shift timings independent of the rate. */
#include "race/controls.h"
#include "race/engine.h"
#include "test.h"

#include <string.h>

static ControlsConfig lotus_config(void)
{
    const EngineSpec *s = &engine_specs[ENGINE_DFV];
    ControlsConfig cfg = {0};
    cfg.low_speed_steer = true;
    cfg.steer_nonlinearity = 0.4;
    cfg.steer_ratio = 18.0;
    cfg.forward_gears = s->forward_gears;
    cfg.redline = s->redline;
    for (int i = 0; i < 8; i++)
        cfg.engine_ratios[i] = cfg.setup_ratios[i] = s->ratios[i];
    cfg.final_drive = s->final_drive;
    cfg.rear_radius[0] = cfg.rear_radius[1] = 0.34263;
    return cfg;
}

/* Run a scripted sequence: hold `in` (with up/down pressed in the first tick only) and return
 * the time (s) at which the gear first equals `want`, or −1. Also reports the time span over
 * which the clutch override and the blip were active. */
typedef struct ShiftTiming {
    double engaged, blip_start, blip_end, clutch_open_start, clutch_open_end;
} ShiftTiming;

static ShiftTiming run_shift(int tick_hz, int substeps, int start_gear, bool up, double rpm,
                             int want)
{
    ControlsConfig cfg = lotus_config();
    ControlsGates gates = {.driving = true, .game_running = true};
    ControlsTickCar car = {.speed = 30.0, .engine_omega = rpm / 9.549296, .lf_omega = 100.0,
                           .power_fraction = 1.0};
    ControlsStepCar sc = {.engine_omega = car.engine_omega, .lf_omega = 100.0};
    Controls c;
    controls_init(&c);
    c.gear = start_gear;
    double tick_dt = 1.0 / tick_hz, dt = tick_dt / substeps, t = 0.0;
    ShiftTiming st = {-1, -1, -1, -1, -1};
    for (int tick = 0; tick < tick_hz * 3; tick++) {
        ControlsInput in = {.throttle = 0.5};
        in.shift_up = up && tick == 0;
        in.shift_down = !up && tick == 0;
        controls_tick(&c, &cfg, &gates, &in, &car, substeps, tick_dt);
        for (int k = 0; k < substeps; k++) {
            double out[CTL_INPUTS];
            controls_substep(&c, &cfg, &sc, NULL, dt, out);
            t += dt;
            if (st.engaged < 0 && c.gear == want)
                st.engaged = t;
            if (c.throttle_override == 0.5 && st.blip_start < 0)
                st.blip_start = t;
            if (st.blip_start >= 0 && st.blip_end < 0 && c.throttle_override < 0)
                st.blip_end = t;
            if (c.clutch_override == 0.0 && st.clutch_open_start < 0)
                st.clutch_open_start = t;
            if (st.clutch_open_start >= 0 && st.clutch_open_end < 0 && c.clutch_override < 0)
                st.clutch_open_end = t;
        }
    }
    return st;
}

int main(void)
{
    ControlsConfig cfg = lotus_config();
    ControlsGates gates = {.driving = true, .game_running = true};
    ControlsTickCar car = {.speed = 40.0, .engine_omega = 800.0, .lf_omega = 120.0,
                           .power_fraction = 1.0};
    ControlsStepCar sc = {.engine_omega = 800.0, .lf_omega = 120.0};

    /* Pedal squared and spread linearly over the sub-steps. */
    Controls c;
    controls_init(&c);
    ControlsInput in = {.throttle = 0.8, .brake = 0.0, .clutch = 0.0};
    controls_tick(&c, &cfg, &gates, &in, &car, 8, 1.0 / 36.0);
    double out[CTL_INPUTS];
    for (int k = 1; k <= 8; k++) {
        controls_substep(&c, &cfg, &sc, NULL, 1.0 / 288.0, out);
        CHECK_NEAR(out[CTL_IN_THROTTLE], 0.64 * k / 8.0, 1e-12);
        CHECK_NEAR(out[CTL_IN_GEAR], 1.0, 0);
    }
    /* steering: δ = s^1.4·π/ratio with the toe offsets */
    controls_init(&c);
    cfg.toe[0] = cfg.toe[1] = 0.001;
    in = (ControlsInput){.steer = -0.5};
    controls_tick(&c, &cfg, &gates, &in, &car, 8, 1.0 / 36.0);
    for (int k = 0; k < 8; k++)
        controls_substep(&c, &cfg, &sc, NULL, 1.0 / 288.0, out);
    double delta = pow(0.5, 1.4) * 3.1415927410125732 / controls_steer_ratio(&cfg, 40.0);
    CHECK_NEAR(out[CTL_IN_STEER_LF], delta - 0.001, 1e-12);
    CHECK_NEAR(out[CTL_IN_STEER_RF], delta + 0.001, 1e-12);
    /* low-speed steering ratio */
    CHECK_NEAR(controls_steer_ratio(&cfg, 5.0), 7.0, 0);
    CHECK_NEAR(controls_steer_ratio(&cfg, 31.27), 18.0, 1e-12);
    CHECK_NEAR(controls_steer_ratio(&cfg, 11.16 + 1e-9), 7.0, 1e-6);

    /* Keyboard throttle ramp: the same per-second rate at 36 and 72 Hz ticks. */
    for (int hz = 36; hz <= 72; hz += 36) {
        controls_init(&c);
        c.gear = 2;
        cfg.traction_aid = false;
        in = (ControlsInput){.throttle = 1.0, .throttle_digital = true};
        car.rear_slip[0] = car.rear_slip[1] = 0.0;
        int n = 0;
        for (; n < 200 && c.throttle < 1.0; n++)
            controls_tick(&c, &cfg, &gates, &in, &car, 8, 1.0 / hz);
        car.rear_slip[0] = car.rear_slip[1] = 0.0;
        printf("keyboard throttle 0→1 at %d Hz: %d ticks (%.3f s)\n", hz, n, (double)n / hz);
        /* the keyboard counts as aided: zero slip allows 2.25/s, so the ramp (2/s) wins */
        CHECK_NEAR((double)n / hz, 0.5, 1.0 / hz + 1e-9);
    }

    /* Shift timings in seconds at 288 Hz and 1152 Hz steps. */
    ShiftTiming a = run_shift(36, 8, 2, true, 8000, 3);
    ShiftTiming b = run_shift(36, 32, 2, true, 8000, 3);
    printf("upshift engaged: %.4f s @288, %.4f s @1152\n", a.engaged, b.engaged);
    CHECK_NEAR(a.engaged, (1 + 38 + 26 + 26) / 288.0, 1e-9); /* ftol: 37, 25, 25 steps + 1 each */
    CHECK_NEAR(a.engaged, b.engaged, 3.0 / 288.0);
    CHECK_NEAR(a.engaged, 0.13 + 0.09 + 0.09, 3.0 / 288.0);

    /* Downshift from 3rd at 8000 rpm: the first blip uses blip_time 0 (not set yet), so run a
     * downshift twice and time the second. */
    ShiftTiming d1 = run_shift(36, 8, 4, false, 8000, 3);
    ShiftTiming d2 = run_shift(36, 32, 4, false, 8000, 3);
    printf("downshift engaged: %.4f s @288, %.4f s @1152; blip %.4f-%.4f / %.4f-%.4f; clutch open"
           " %.4f-%.4f / %.4f-%.4f\n", d1.engaged, d2.engaged, d1.blip_start, d1.blip_end,
           d2.blip_start, d2.blip_end, d1.clutch_open_start, d1.clutch_open_end,
           d2.clutch_open_start, d2.clutch_open_end);
    CHECK(d1.engaged > 0 && d2.engaged > 0);
    CHECK_NEAR(d1.engaged, d2.engaged, 4.0 / 288.0);
    CHECK_NEAR(d1.blip_end - d1.blip_start, d2.blip_end - d2.blip_start, 2.0 / 288.0);
    CHECK_NEAR(d1.blip_end - d1.blip_start, 0.2, 2.0 / 288.0);
    CHECK_NEAR(d1.clutch_open_end - d1.clutch_open_start, 0.15, 2.0 / 288.0);
    CHECK_NEAR(d1.clutch_open_end - d1.clutch_open_start,
               d2.clutch_open_end - d2.clutch_open_start, 2.0 / 288.0);

    /* Clutch rate limiter: releasing at 10/s regardless of the step. */
    for (int sub = 8; sub <= 32; sub *= 4) {
        controls_init(&c);
        c.clutch_limited = 1.0;
        c.prev_clutch = 1.0;
        in = (ControlsInput){.clutch = 1.0, .throttle = 0.5};
        double tt = 0;
        int done = 0;
        for (int tick = 0; tick < 36 && !done; tick++) {
            controls_tick(&c, &cfg, &gates, &in, &car, sub, 1.0 / 36.0);
            for (int k = 0; k < sub; k++) {
                controls_substep(&c, &cfg, &sc, NULL, 1.0 / (36.0 * sub), out);
                tt += 1.0 / (36.0 * sub);
                if (!done && out[CTL_IN_CLUTCH] <= 0.0) {
                    done = 1;
                    break;
                }
            }
        }
        printf("clutch release to 0 with %d sub-steps: %.4f s\n", sub, tt);
        CHECK_NEAR(tt, 0.1, 1.0 / 36.0 + 1e-9);
    }
    return test_failures ? 1 : 0;
}
