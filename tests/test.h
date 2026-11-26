/* Minimal test helpers for the CTest executables in tests/ (one executable per test_*.c).
 * A test returns 0 on success; CHECK* report the failing line and count failures.
 * Tests that need the game install use test_game_dir() and return TEST_SKIP when it is unset. */
#ifndef GPL_TESTS_TEST_H
#define GPL_TESTS_TEST_H

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define TEST_SKIP 77 /* CTest SKIP_RETURN_CODE */

static int test_failures;

#define CHECK(cond)                                                                    \
    do {                                                                               \
        if (!(cond)) {                                                                 \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond);   \
            test_failures++;                                                           \
        }                                                                              \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                          \
    do {                                                                               \
        double a_ = (a), b_ = (b);                                                     \
        if (!(fabs(a_ - b_) <= (tol))) {                                               \
            fprintf(stderr, "%s:%d: CHECK_NEAR failed: %s = %.9g, %s = %.9g (tol %g)\n", \
                    __FILE__, __LINE__, #a, a_, #b, b_, (double)(tol));                \
            test_failures++;                                                           \
        }                                                                              \
    } while (0)

/* Game root from GPL_DIR, or NULL (the test should then print why and return TEST_SKIP). */
static inline const char *test_game_dir(void) { return getenv("GPL_DIR"); }

#endif
