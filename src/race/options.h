/* race/options: model switches of the extended profile (docs/SIM_DESIGN.md §1, §5).
 *
 * Zero-initialised = the original (classic). Every option names its model; new realism models
 * from the roadmap (SIM_DESIGN §8) add a field here, default off. Replays and online sessions
 * record the whole struct. */
#ifndef GPL_RACE_OPTIONS_H
#define GPL_RACE_OPTIONS_H

#include <stdbool.h>

typedef struct RaceModelOptions {
    /* Multibody: second-order momentum carry-over in the corrector (MBSystem.second_order_carry;
     * SIM_DESIGN §3). Not the original. */
    bool second_order_carry;
} RaceModelOptions;

/* The extended profile's defaults (every model that is a pure accuracy improvement on). */
static inline RaceModelOptions race_options_extended(void)
{
    RaceModelOptions o = {0};
    o.second_order_carry = true;
    return o;
}

#endif
