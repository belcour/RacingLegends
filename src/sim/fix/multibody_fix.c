/* Hand-corrected functions of the multibody expression runtime (0x475xxx-0x477xxx).
 *
 * Values are handles: a handle points at a slot holding a pointer to a float cell. Mode-0 ops
 * fold constants; when an operand is a variable they produce a variable result. */
#include "ghidra.h"
#include "sim_gen.c.protos.h"

/* 0x476340: reciprocal (mode 0). 1/0 is defined as 1. The result is passed on as raw float
 * bits, which Ghidra printed as a float->pointer cast. */
void FUN_00476340(undefined **dst, undefined4 *src)
{
    float x = *(float *)GPTR(*src);
    float r = (x == 0.0f) ? 1.0f : 1.0f / x;
    if (FUN_00475ac0(src) == 0) {
        FUN_00475c90(dst, r);
        return;
    }
    FUN_00475bc0((undefined4 *)dst, gh_f2u(r));
}
