/* race/rtable: rounding, interpolation and extrapolation like 0x4a7feb. */
#include "race/rtable.h"
#include "test.h"

int main(void)
{
    /* x0 = 0, dx = 0.5, samples y = 2x on 0, 0.5, 1, 1.5 (n = 2: indices 0..2, n + 2 values) */
    static const double y[] = {0.0, 1.0, 2.0, 3.0};
    RTable t = {0.0, 2.0, 2, y};
    CHECK_NEAR(rtable_eval(&t, 0.0), 0.0, 1e-12);
    CHECK_NEAR(rtable_eval(&t, 0.6), 1.2, 1e-12);   /* i = 1, f - i = 0.2 */
    CHECK_NEAR(rtable_eval(&t, 0.4), 0.8, 1e-12);   /* i = 1 (rounded), negative fraction */
    CHECK_NEAR(rtable_eval(&t, -1.0), -2.0, 1e-12); /* extrapolates below */
    CHECK_NEAR(rtable_eval(&t, 3.0), 6.0, 1e-12);   /* extrapolates above */
    return test_failures ? 1 : 0;
}
