#include "race/rtable.h"

#include <math.h>

/* 0x4a7feb: the x87 code rounds the index with fist (round to nearest even). */
double rtable_eval(const RTable *t, double x)
{
    double f = (x - t->x0) * t->inv_dx;
    int i = (int)rint(f);
    double fi;
    if (i < 0) {
        i = 0;
        fi = 0.0;
    } else if (i > t->n) {
        i = t->n;
        fi = (double)t->n;
    } else {
        fi = (double)i;
    }
    return (t->y[i + 1] - t->y[i]) * (f - fi) + t->y[i];
}
