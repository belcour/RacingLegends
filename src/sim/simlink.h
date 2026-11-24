/* Shared-memory link between the 32-bit simulation (gplsim serve) and a 64-bit front end.
 *
 * One file (normally under /dev/shm) mapped by both processes. Only fixed-size types, so the
 * layout is identical for -m32 and x86-64. The simulation publishes a snapshot after every
 * 36 Hz tick (seqlock: `seq` is odd while it writes); the front end writes the controls
 * whenever it likes (plain floats, read once per tick). */
#ifndef GPL_SIMLINK_H
#define GPL_SIMLINK_H

#include <stdint.h>

#define SIMLINK_MAGIC 0x4b4e4c53u /* "SLNK" */
#define SIMLINK_VERSION 3

enum {
    SIMLINK_SHIFT_UP = 1u << 0,   /* buttons: held while pressed */
    SIMLINK_SHIFT_DOWN = 1u << 1,
};

typedef struct SimLinkState {
    uint32_t tick;      /* 36 Hz ticks since the start */
    float pos[3];       /* chassis centre of gravity, world metres */
    float rot[9];       /* body -> world rotation, row-major (x forward, y left, z up) */
    float vel[3];       /* m/s, world */
    float speed;        /* m/s */
    float rpm;
    int32_t gear;       /* -1 reverse, 0 neutral, 1.. forward */
    float throttle, brake, clutch, steer; /* as applied by the car (after the game's filters) */
    float dlong, dlat;  /* car's track position, metres */
    int32_t track_length;  /* track units (1/500 inch) */
    int32_t cam_dlong;     /* track position of controls.camera, track units */
    float cam_track_dir[2]; /* track direction (xy, unit) at cam_dlong */
    /* wheels LF, RF, LR, RR (as the game's car animation, 0x46d490) */
    float wheel_angle[4];  /* spin angle, radians */
    float wheel_rate[4];   /* spin rate, rad/s (picks the tyre model: <20, <60, faster) */
    float wheel_susp[4];   /* hub frame z offset, metres */
    float front_steer;     /* front wheel steering angle, radians (+ = left) */
} SimLinkState;

typedef struct SimLinkControls {
    float throttle; /* 0..1 */
    float brake;    /* 0..1 */
    float clutch;   /* 0..1, 1 = pedal pressed (disengaged) */
    float steer;    /* -1 full left .. +1 full right */
    uint32_t buttons;
    uint32_t quit;  /* front end asks the simulation to exit */
    float camera[3]; /* front end's camera position (world metres), for the track renderer */
} SimLinkControls;

typedef struct SimLink {
    uint32_t magic, version;
    volatile uint32_t ready; /* set by the simulation once the car is on track */
    volatile uint32_t seq;   /* seqlock over `state` */
    SimLinkState state;
    SimLinkControls controls;
} SimLink;

#endif
