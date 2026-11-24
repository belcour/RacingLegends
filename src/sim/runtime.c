/* Runtime support for the translated code: stubs, C runtime functions of the original binary. */
#include "ghidra.h"
#include "stub.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <setjmp.h>

void *ExceptionList;

/* When set (static constructor phase), an untranslated call abandons the current constructor. */
jmp_buf *gpl_stub_escape;
int gpl_stub_quiet;

void gpl_stub(const char *name, uint32_t addr)
{
    if (gpl_stub_escape) {
        if (!gpl_stub_quiet)
            fprintf(stderr, "gplsim: static constructor skipped at untranslated %s\n", name);
        longjmp(*gpl_stub_escape, 1);
    }
    fprintf(stderr, "gplsim: called untranslated original function %s (%#x)\n", name, addr);
    abort();
}

/* MSVC CRT functions referenced by name in the decompilation. */
char *_strncpy(char *d, char *s, size_t n) { return strncpy(d, s, n); }
char *_strrchr(char *s, int c) { return strrchr(s, c); }

/* 0x51e890: CRT atexit (static destructors are not needed by the simulation host). */
int FUN_0051e890(undefined4 fn) { return 0; }

/* 0x520390: MSVC "eh vector constructor iterator": construct `count` objects of `size` bytes at
 * `ptr` with the __thiscall constructor `ctor` (the object is passed as the first argument). */
void FUN_00520390(undefined4 ptr, undefined4 size, int count, undefined *ctor)
{
    for (int i = 0; i < count; i++)
        ((void (*)(uint32_t))GCALL(ctor))(ptr + (uint32_t)i * size);
}

/* Debug: report the first NaN stored by the multibody setters (GPLSIM_NANTRACE=1). */
void gh_nan_hit(uint32_t where) { __asm__ volatile("" ::: "memory"); }
void gh_nan_check(float v, uint32_t where)
{
    static int on = -1, reported;
    if (on < 0)
        on = getenv("GPLSIM_NANTRACE") != NULL;
    if (on && isnan(v) && reported++ < 3) {
        fprintf(stderr, "NaN stored by %#x\n", where);
        gh_nan_hit(where);
    }
}

/* 0x468120 / 0x413410 (FID-labelled "CRect::CRect"): 4-dword constructor, used for float
 * 4-vectors in the track collision code. */
void *CRect__CRect(CRect *this, undefined4 a, undefined4 b, undefined4 c, undefined4 d)
{
    uint32_t *p = (uint32_t *)this;
    p[0] = a;
    p[1] = b;
    p[2] = c;
    p[3] = d;
    return this;
}

/* 0x52e530: CRT _stricmp (C locale: ASCII case folding). */
uint FUN_0052e530(byte *a, byte *b)
{
    for (;; a++, b++) {
        int ca = *a, cb = *b;
        if (ca >= 'A' && ca <= 'Z')
            ca += 32;
        if (cb >= 'A' && cb <= 'Z')
            cb += 32;
        if (ca != cb)
            return (uint)(ca < cb ? -1 : 1);
        if (!ca)
            return 0;
    }
}
