/* race/rtable: the original's 1-D lookup tables (0x4a7feb).
 *
 * In memory the original stores {float x0, float 1/dx, int32 n, ?, y[0..n]}. The lookup computes
 * f = (x - x0)/dx, takes i = round-to-nearest(f) clamped to [0, n], and returns
 * y[i] + (y[i+1] - y[i])·(f - i) (with y indexed from word 3 of the table, i.e. one slot below
 * the first sample), so it extrapolates linearly at both ends and uses the forward difference
 * even for negative fractions. Springs, dampers, engine torque and the tyre curves all use it.
 * RTable reproduces that exactly; `y` points at word 3 and must hold n + 2 values. */
#ifndef GPL_RACE_RTABLE_H
#define GPL_RACE_RTABLE_H

typedef struct RTable {
    double x0, inv_dx;
    int n;              /* last valid index (the original's int field) */
    const double *y;    /* n + 2 values: original words 3 .. n + 4 */
} RTable;

/* Evaluate a table with the original's rounding and extrapolation. */
double rtable_eval(const RTable *t, double x);

#endif
