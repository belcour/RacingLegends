/* Physics "tape": replaces GPL's multibody JIT (FUN_004ad250 and the x86 code generator).
 *
 * In recording mode (FUN_00477010(2)) the description functions evaluate the car's equations
 * and report every operation on a dynamic cell through the emitters below. The original
 * compiled those into x86 code blocks; here they are appended to a tape and FUN_004b12d0
 * interprets a block, performing the same float operations on the same cells in the same order.
 *
 * Cells: dynamic cells live in [0x79bd38, 0x79f3e8); constants are interned by FUN_004b0f10
 * into a pool, so every operand is a float cell address. */
#include "ghidra.h"
#include "sim_gen.c.protos.h"

#include <stdio.h>
#include <stdlib.h>

enum {
    T_ADD = 0, T_ADDWRAP, T_SUB, T_MUL, T_COPY, T_NEG, T_RECIP, T_SQRT, T_SIN, T_COS, T_MIN0,
    T_ABS, T_PUSHOUT, T_PUSHVAL, T_CALL, T_TABLE, T_BEGIN, T_END
};

typedef struct TapeOp {
    uint8_t op;
    float *d, *a, *b;   /* T_CALL: a = function (original address); T_TABLE: a = table */
} TapeOp;

static TapeOp *g_tape;
static int g_len, g_cap;
static int g_block_start;
static int g_nantrace = -1;

typedef struct Block {
    int start, end;
} Block;
static Block *g_blocks;
static int g_nblocks, g_bcap;

static bool is_dynamic(undefined4 *h)
{
    uint32_t p = *h;
    return p >= 0x79bd38u && p < 0x79f3e8u;
}

/* Cell address for a handle: dynamic cell, or the interned constant (as FUN_004b0f70). */
static float *cell(undefined4 *h)
{
    if (!is_dynamic(h))
        return FUN_004b0f10(*(float *)GPTR(*h));
    return (float *)GPTR(*h);
}

void tape_nan_hit(void) {}

static void emit(int op, float *d, float *a, float *b)
{
    static int reported;
    if (d && op != T_PUSHOUT && isnan(*d) && reported++ < 3) {
        fprintf(stderr, "record: NaN result op %d d=%p a=%p(%g) b=%p(%g)\n", op, (void *)d, (void *)a,
                a && op != T_CALL && op != T_TABLE ? *a : 0.0, (void *)b, b ? *b : 0.0);
        tape_nan_hit();
    }
    if (g_len == g_cap) {
        g_cap = g_cap ? g_cap * 2 : 65536;
        g_tape = realloc(g_tape, sizeof *g_tape * (size_t)g_cap);
    }
    g_tape[g_len++] = (TapeOp){(uint8_t)op, d, a, b};
}

/* Binary ops 0..3 (dst = a op b). */
void FUN_004b0fc0(int op, undefined4 *dst, undefined4 *a, undefined4 *b)
{
    float *cb = cell(b), *ca = cell(a);
    emit(op, cell(dst), ca, cb);
}

/* Unary ops 4..11 (dst = op a). */
void FUN_004b1000(int op, undefined4 *dst, undefined4 *a)
{
    float *ca = cell(a);
    emit(op, cell(dst), ca, NULL);
}

void FUN_004b11b0(undefined4 *h) { emit(T_PUSHOUT, cell(h), NULL, NULL); }
void FUN_004b11d0(undefined4 *h) { emit(T_PUSHVAL, NULL, cell(h), NULL); }
void FUN_004b11f0(int fn) { emit(T_CALL, NULL, (float *)GPTR(fn), NULL); }
void FUN_004b1210(undefined4 *dst, int table, undefined4 *src)
{
    float *cs = cell(src);
    emit(T_TABLE, cell(dst), (float *)GPTR(table), cs);
}
void FUN_004b1240(void) { emit(T_BEGIN, NULL, NULL, NULL); }
void FUN_004b1260(void) { emit(T_END, NULL, NULL, NULL); }

/* Block management: blocks are consecutive tape segments; handles are 1-based indices. */
void FUN_004b1280(void)
{
    g_len = 0;
    g_nblocks = 0;
}

void FUN_004b1290(void)
{
    g_block_start = g_len;
    FUN_004b1240();
}

void FUN_004b12a0(void)
{
    FUN_004b1280();
    FUN_004b1290();
}

undefined4 FUN_004b12b0(void)
{
    FUN_004b1260();
    if (g_nblocks == g_bcap) {
        g_bcap = g_bcap ? g_bcap * 2 : 64;
        g_blocks = realloc(g_blocks, sizeof *g_blocks * (size_t)g_bcap);
    }
    g_blocks[g_nblocks] = (Block){g_block_start, g_len};
    undefined4 handle = (undefined4)(g_nblocks + 1);
    g_nblocks++;
    FUN_004b1290();
    return handle;
}

#define TWO_PI 6.2831855f
#define ARG_BLOCK ((uint32_t *)0x703400)

/* Execute a recorded block. */
void FUN_004b12d0(undefined *handle)
{
    int idx = (int)(uintptr_t)handle - 1;
    if (idx < 0 || idx >= g_nblocks) {
        fprintf(stderr, "tape: bad block handle %d\n", idx + 1);
        abort();
    }
    if (g_nantrace < 0)
        g_nantrace = getenv("GPLSIM_NANTRACE") != NULL;
    int nargs = 0;
    for (int i = g_blocks[idx].start; i < g_blocks[idx].end; i++) {
        TapeOp *t = &g_tape[i];
        switch (t->op) {
        case T_ADD: *t->d = *t->a + *t->b; break;
        case T_ADDWRAP: /* fadd; fld 2pi; fxch; fprem (truncating, keeps the sign); fstp */
            *t->d = isfinite(*t->a + *t->b)
                        ? (float)fmodl((long double)*t->a + *t->b, (long double)TWO_PI) : *t->a + *t->b;
            break;
        case T_SUB: *t->d = *t->a - *t->b; break;
        case T_MUL: *t->d = *t->a * *t->b; break;
        case T_COPY: *t->d = *t->a; break;
        case T_NEG: *t->d = -*t->a; break;
        case T_RECIP: /* the JIT skips the fdiv when (bits & 0x7f000000) == 0 */
            *t->d = (gh_f2u(*t->a) & 0x7f000000u) == 0 ? 1.0f : 1.0f / *t->a;
            break;
        case T_SQRT: *t->d = (float)sqrtl(*t->a); break;
        case T_SIN: *t->d = (float)sinl(*t->a); break;
        case T_COS: *t->d = (float)cosl(*t->a); break;
        case T_MIN0: *t->d = (*t->a > 0.0f) ? 0.0f : *t->a; break;
        case T_ABS: *t->d = fabsf(*t->a); break;
        case T_PUSHOUT:
            ARG_BLOCK[nargs++] = (uint32_t)(uintptr_t)t->d;
            break;
        case T_PUSHVAL: ARG_BLOCK[nargs++] = gh_f2u(*t->a); break;
        case T_CALL:
            ((void (*)(uint32_t *))GCALL(t->a))(ARG_BLOCK);
            nargs = 0;
            break;
        case T_TABLE: *t->d = (float)FUN_004a7feb(t->a, *t->b); break;
        default: break;
        }
        if (g_nantrace && t->d && isnan(*t->d)) {
            static int reported;
            if (reported++ < 5)
                fprintf(stderr, "tape: NaN at block %d op %d (#%d) d=%p a=%p(%g) b=%p(%g)\n", idx + 1,
                        t->op, i - g_blocks[idx].start, (void *)t->d, (void *)t->a,
                        t->a && t->op != T_CALL && t->op != T_TABLE ? *t->a : 0.0, (void *)t->b,
                        t->b ? *t->b : 0.0);
        }
    }
}

int tape_length(void) { return g_len; }

void tape_dump_calls(void)
{
    for (int b = 0; b < g_nblocks; b++) {
        int n = 0;
        for (int i = g_blocks[b].start; i < g_blocks[b].end; i++) {
            TapeOp *t = &g_tape[i];
            if (t->op == T_CALL || t->op == T_TABLE)
                fprintf(stderr, "block %d op#%d %s %#x\n", b + 1, i - g_blocks[b].start,
                        t->op == T_CALL ? "call" : "table", (unsigned)(uintptr_t)t->a);
            n++;
        }
        fprintf(stderr, "block %d: %d ops\n", b + 1, n);
    }
}
int tape_blocks(void) { return g_nblocks; }

/* 0x4a7feb: table lookup used by the physics (op 15): table = {x0, 1/dx, n (int), ?, y[0..n]}.
 * Linear interpolation, extrapolating below 0 and above n. The index is rounded with the FPU
 * mode (fist, round to nearest); n is an integer field, which the decompilation converted
 * numerically ((int)table[2]). */
float10 FUN_004a7feb(float *table, float x)
{
    long double f = ((long double)x - table[0]) * table[1];
    int n = *(int32_t *)&table[2];
    int i = (int)rintl(f);
    long double fi;
    if (i < 0) {
        i = 0;
        fi = 0.0L;
    } else if (i > n) {
        i = n;
        fi = (long double)n;
    } else {
        fi = (long double)i;
    }
    return (float10)(((long double)table[i + 4] - table[i + 3]) * (f - fi) + table[i + 3]);
}
