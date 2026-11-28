/* Differential tests: the clean simulation (src/race) against the translated original.
 *
 *   gplsim [--root GPLDIR] diff <name> [args...]
 *
 * Each test lives in diff/diff_<name>.c and defines `int diff_<name>(int argc, char **argv)`
 * (argv[0] = name). It calls original functions (FUN_xxxxxxxx from sim_gen.c.protos.h, running
 * on the gpl.exe image) and the src/race reimplementation on the same inputs, prints the maximum
 * deviation per output, and returns 0 when every deviation is within its stated tolerance.
 * The game image is loaded before the test runs; call diff_boot() first if the test needs the
 * static constructors (tyre records, setup objects, …). */
#ifndef GPL_SIM_DIFF_H
#define GPL_SIM_DIFF_H

/* Registered tests (add a line here and a diff/diff_<name>.c). */
#define DIFF_TESTS(X) \
    X(tyre)           \
    X(engine)         \
    X(setup)          \
    X(mbody)          \
    X(car)            \
    X(track)          \
    X(collide)        \
    X(damage)

#define DIFF_DECLARE(name) int diff_##name(int argc, char **argv);
DIFF_TESTS(DIFF_DECLARE)
#undef DIFF_DECLARE

/* Run the original's C++ static constructors (once). */
void diff_boot(void);

/* Small helper for reporting: tracks the maximum absolute and relative deviation of one output. */
typedef struct DiffStat {
    const char *name;
    double max_abs, max_rel, tol;
    long n, worst_case;
} DiffStat;

void diff_stat_add(DiffStat *s, long case_index, double reference, double value);
/* Print one line per stat; returns the number of stats above tolerance (max_abs > tol). */
int diff_stat_report(const DiffStat *s, int count);

#endif
