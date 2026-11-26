#include "diff/diff.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>

void diff_stat_add(DiffStat *s, long case_index, double reference, double value)
{
    double d = fabs(value - reference);
    if (isnan(value) != isnan(reference))
        d = INFINITY;
    else if (isnan(value))
        d = 0.0;
    double rel = d / fmax(fabs(reference), 1e-9);
    if (d > s->max_abs || s->n == 0) {
        s->max_abs = d;
        s->worst_case = case_index;
    }
    if (rel > s->max_rel)
        s->max_rel = rel;
    s->n++;
}

int diff_stat_report(const DiffStat *s, int count)
{
    int bad = 0;
    for (int i = 0; i < count; i++) {
        bool ok = s[i].max_abs <= s[i].tol;
        bad += !ok;
        printf("  %-24s n=%-8ld max|d|=%-12.4g max rel=%-10.3g (case %ld) tol %-8g %s\n", s[i].name,
               s[i].n, s[i].max_abs, s[i].max_rel, s[i].worst_case, s[i].tol, ok ? "ok" : "FAIL");
    }
    return bad;
}
