/* Original-code-address -> translated-function registry used by GCALL(). Game memory stores
 * code addresses of the original binary (vtables, callback tables, function pointers passed
 * around as values); calls through them are redirected here. */
#include "ghidra.h"

#include <setjmp.h>
#include <stdio.h>
#include "stub.h"
#include <stdlib.h>

typedef struct GCallEntry {
    uint32_t addr;
    code *fn;
} GCallEntry;

#define GCALL_ENTRY(a, f) {a, (code *)f},
#include "gcall_protos.h"

static const GCallEntry g_table[] = {
#include "gcall_table.inc"
};

static int cmp(const void *a, const void *b)
{
    uint32_t x = ((const GCallEntry *)a)->addr, y = ((const GCallEntry *)b)->addr;
    return (x > y) - (x < y);
}

static GCallEntry *sorted;
static size_t n;

code *gcall_find(uint32_t addr)
{
    if (!sorted) {
        n = sizeof g_table / sizeof g_table[0];
        sorted = malloc(sizeof g_table);
        memcpy(sorted, g_table, sizeof g_table);
        qsort(sorted, n, sizeof *sorted, cmp);
    }
    GCallEntry key = {addr, NULL};
    GCallEntry *e = bsearch(&key, sorted, n, sizeof *sorted, cmp);
    return e ? e->fn : NULL;
}

code *gcall_lookup(uint32_t addr)
{
    if (addr < 0x401000u || addr >= 0x536000u)
        return (code *)(uintptr_t)addr; /* already a native function pointer */
    code *fn = gcall_find(addr);
    if (!fn) {
        extern jmp_buf *gpl_stub_escape;
        if (gpl_stub_escape)
            gpl_stub("indirect call", addr);
        fprintf(stderr, "gcall: no translation for original function %#x\n", addr);
        abort();
    }
    return fn;
}
