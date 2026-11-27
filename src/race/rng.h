/* race/rng: the papy random number generator (psys rnd*, state 0x949d78).
 *
 * A pure multiplicative congruential generator modulo 2^32: s ← s·0x19660d, with no additive
 * term. A zero state therefore stays zero forever (every uniform draw is 0), which makes the
 * engine fail at once in the original; seed with a non-zero value. The original keeps one global
 * state shared by engine failures, damage and track bump generation; here the state is explicit
 * so the simulation can give the slow-model clock its own stream (SIM_DESIGN.md §2). */
#ifndef GPL_RACE_RNG_H
#define GPL_RACE_RNG_H

#include <stdint.h>

typedef struct PapyRng {
    uint32_t state;
} PapyRng;

/* rndSeed (0x4e38c0): set the state. */
void rng_seed(PapyRng *r, int32_t seed);
/* rndInt (0x4e38d0): advance and return the new state as a signed integer. */
int32_t rng_int(PapyRng *r);
/* rndUniform (0x4e38f0): (state & 0x7fffffff)·2^-31 after advancing, in [0, 1). */
double rng_uniform(PapyRng *r);
/* rndNormal (0x4e3910): standard normal deviate by the ratio-of-uniforms method. */
double rng_normal(PapyRng *r);

#endif
