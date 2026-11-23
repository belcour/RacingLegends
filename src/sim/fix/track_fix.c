/* Hand-corrected track-module functions (G:\race\track.c). */
#include "ghidra.h"

#include <stdlib.h>

/* 0x460030: angle of a Q13 slope value. Uses the CRT asin (0x520a00, x87 in/out) which Ghidra
 * cannot express. Angle units: 2^29/pi per radian. */
int FUN_00460030(int x)
{
    if (abs(x) <= 0x2000)
        return (int)__ftol(asinl((long double)x * 0.0001220703125L) * 170891318.89421132L);
    return 0x40000000 - (int)__ftol(asinl(8192.0L / (long double)x) * 170891318.89421132L);
}
