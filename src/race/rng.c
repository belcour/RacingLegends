#include "race/rng.h"

#include <math.h>

void rng_seed(PapyRng *r, int32_t seed)
{
    r->state = (uint32_t)seed;
}

int32_t rng_int(PapyRng *r)
{
    r->state *= 0x19660du; /* unsigned: wraps modulo 2^32 like the i386 imul */
    return (int32_t)r->state;
}

double rng_uniform(PapyRng *r)
{
    uint32_t u = (uint32_t)rng_int(r) & 0x7fffffffu;
    return (double)u * 4.656612873077393e-10; /* 2^-31 */
}

/* The original evaluates the test in x87 extended precision (log via fyl2x · ln 2); double
 * gives the same accept/reject decision except within rounding of the boundary. */
double rng_normal(PapyRng *r)
{
    for (;;) {
        double u = rng_uniform(r);
        double v = rng_uniform(r);
        double x = (v - 0.5) * 1.71552777 / u;
        double x2 = x * x;
        if (x2 <= 5.0 - u * 5.136101667)
            return x;
        if (!(-4.0 * log(u) < x2))
            return x;
    }
}
