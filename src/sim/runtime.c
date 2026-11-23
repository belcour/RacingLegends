/* Runtime support for the translated code: stubs, C runtime functions of the original binary. */
#include "ghidra.h"
#include "stub.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void gpl_stub(const char *name, uint32_t addr)
{
    fprintf(stderr, "gplsim: called untranslated original function %s (%#x)\n", name, addr);
    abort();
}

/* MSVC CRT functions referenced by name in the decompilation. */
char *_strncpy(char *d, char *s, size_t n) { return strncpy(d, s, n); }
char *_strrchr(char *s, int c) { return strrchr(s, c); }
