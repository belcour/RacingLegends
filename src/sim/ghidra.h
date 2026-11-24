/* Compatibility layer for C translated from Ghidra decompiler output (src/sim/gen).
 *
 * The simulation is built as 32-bit code (i386, ILP32: int, long and pointers are 32-bit, as on
 * Win32) and runs against "game memory": the original gpl.exe image mapped at its original
 * addresses (see gmem.h), so the decompiled code's pointer/int mixing works unchanged. */
#ifndef GPL_SIM_GHIDRA_H
#define GPL_SIM_GHIDRA_H

#if !defined(__i386__)
#error "the simulation layer must be compiled for i386 (-m32)"
#endif

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

typedef uint8_t undefined;
typedef uint8_t undefined1;
typedef uint16_t undefined2;
typedef uint32_t undefined3;
typedef uint32_t undefined4;
typedef uint64_t undefined5;
typedef uint64_t undefined6;
typedef uint64_t undefined7;
typedef uint64_t undefined8;
typedef uint8_t byte;
typedef uint16_t ushort;
typedef uint32_t uint;
typedef unsigned long ulong; /* 32-bit on i386, as on Win32 */
typedef int64_t longlong;
typedef uint64_t ulonglong;
typedef uint32_t uint3;
typedef int32_t int3;
typedef uint32_t dword;
typedef uint16_t word;
typedef long double float10; /* x87 extended precision, as in the original */
typedef float float4;
typedef double float8;
typedef uint16_t wchar16;
typedef int32_t success; /* psys enum: 1 = success, 0 = failure */
typedef int code();      /* unprototyped; EAX result. Indirect calls go through GCALL() */

/* Opaque psys / Win32 types that only appear behind pointers. */
typedef struct PapyFile PapyFile;
typedef struct CRect CRect;
typedef struct piffChunk piffChunk;
typedef struct piffParseList piffParseList;
typedef uint8_t PapyFile_b, piffParseList_b, piffChunk_b; /* generated code: byte-sized as in Ghidra */
typedef void *HANDLE;
typedef void *HWND;
typedef void *HMODULE;
typedef uint32_t DWORD;
typedef uint32_t UINT;
typedef uint16_t WORD;
typedef int32_t BOOL;
typedef uint32_t LCID;
typedef void *FARPROC;
typedef struct _IO_FILE_GPL FILE_GPL;

/* MSVC SEH frame link (fs:[0]); exceptions are never raised in translated code. */
extern void *ExceptionList;

#define __thiscall
#define __cdecl
#define __stdcall
#define __fastcall

#define GPTR(a) ((void *)(uintptr_t)(uint32_t)(a))

/* --- Ghidra p-code intrinsics -------------------------------------------------------- */

#define CONCAT11(a, b) ((uint16_t)(((uint16_t)(uint8_t)(a) << 8) | (uint8_t)(b)))
#define CONCAT12(a, b) ((uint32_t)(((uint32_t)(uint8_t)(a) << 16) | (uint16_t)(b)))
#define CONCAT13(a, b) ((uint32_t)(((uint32_t)(uint8_t)(a) << 24) | ((uint32_t)(b) & 0xffffffu)))
#define CONCAT14(a, b) ((uint64_t)(((uint64_t)(uint8_t)(a) << 32) | (uint32_t)(b)))
#define CONCAT21(a, b) ((uint32_t)(((uint32_t)(uint16_t)(a) << 8) | (uint8_t)(b)))
#define CONCAT22(a, b) ((uint32_t)(((uint32_t)(uint16_t)(a) << 16) | (uint16_t)(b)))
#define CONCAT24(a, b) ((uint64_t)(((uint64_t)(uint16_t)(a) << 32) | (uint32_t)(b)))
#define CONCAT31(a, b) ((uint32_t)((((uint32_t)(a) & 0xffffffu) << 8) | (uint8_t)(b)))
#define CONCAT44(a, b) ((uint64_t)(((uint64_t)(uint32_t)(a) << 32) | (uint32_t)(b)))
#define CONCAT26(a, b) ((uint64_t)(((uint64_t)(uint16_t)(a) << 48) | ((uint64_t)(b) & 0xffffffffffffull)))

#define SUB21(x, n) ((uint8_t)((uint16_t)(x) >> ((n) * 8)))
#define SUB41(x, n) ((uint8_t)((uint32_t)(x) >> ((n) * 8)))
#define SUB42(x, n) ((uint16_t)((uint32_t)(x) >> ((n) * 8)))
#define SUB81(x, n) ((uint8_t)((uint64_t)(x) >> ((n) * 8)))
#define SUB82(x, n) ((uint16_t)((uint64_t)(x) >> ((n) * 8)))
#define SUB84(x, n) ((uint32_t)((uint64_t)(x) >> ((n) * 8)))

static inline uint32_t gh_f2u(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
static inline float gh_u2f(uint32_t u) { float f; memcpy(&f, &u, 4); return f; }
static inline uint64_t gh_d2u(double d) { uint64_t u; memcpy(&u, &d, 8); return u; }

/* Ghidra partial variable access x._B_N_ : N bytes starting at byte B. */
#define GH_PART(x, b, n) ((uint32_t)(((uint64_t)(x) >> ((b) * 8)) & ((n) >= 4 ? 0xffffffffu : ((1u << ((n) * 8)) - 1u))))

#define GH_SETPART(v, b, n, val)                                                   \
    do {                                                                           \
        uint64_t gh_t_ = (uint64_t)(val);                                          \
        memcpy((uint8_t *)&(v) + (b), &gh_t_, (n));                                \
    } while (0)

#define ZEXT14(x) ((uint32_t)(uint8_t)(x))
#define ZEXT24(x) ((uint32_t)(uint16_t)(x))
#define ZEXT48(x) ((uint64_t)(uint32_t)(x))
#define ZEXT816(x) ((uint64_t)(x))
#define SEXT14(x) ((int32_t)(int8_t)(x))
#define SEXT24(x) ((int32_t)(int16_t)(x))
#define SEXT48(x) ((int64_t)(int32_t)(x))
#define SEXT816(x) ((int64_t)(x))

#define CARRY1(a, b) ((uint8_t)((uint8_t)(a) + (uint8_t)(b)) < (uint8_t)(a))
#define CARRY2(a, b) ((uint16_t)((uint16_t)(a) + (uint16_t)(b)) < (uint16_t)(a))
#define CARRY4(a, b) ((uint32_t)((uint32_t)(a) + (uint32_t)(b)) < (uint32_t)(a))
static inline bool SCARRY4(int32_t a, int32_t b) { int32_t r; return __builtin_add_overflow(a, b, &r); }
static inline bool SBORROW4(int32_t a, int32_t b) { int32_t r; return __builtin_sub_overflow(a, b, &r); }
static inline bool SCARRY1(int8_t a, int8_t b) { int8_t r; return __builtin_add_overflow(a, b, &r); }
static inline bool SBORROW1(int8_t a, int8_t b) { int8_t r; return __builtin_sub_overflow(a, b, &r); }
static inline bool SBORROW2(int16_t a, int16_t b) { int16_t r; return __builtin_sub_overflow(a, b, &r); }
/* x86 "lock" prefix markers: the simulation is single-threaded. */
#define LOCK() ((void)0)
#define UNLOCK() ((void)0)
#define POPCOUNT(x) __builtin_popcount((uint32_t)(x))

/* Floating point: computed in x87 extended precision like the original code. */
#define ABS(x) ((x) < 0 ? -(x) : (x))
#define SQRT(x) sqrtl((long double)(x))
#define fsqrt(x) sqrtl((long double)(x))
#define fsin(x) sinl((long double)(x))
#define fcos(x) cosl((long double)(x))
#define ftan(x) tanl((long double)(x))
#define fabs_x87(x) fabsl((long double)(x))
#define fpatan(y, x) atan2l((long double)(y), (long double)(x)) /* FPATAN: atan(ST1/ST0) */
#define f2xm1(x) (exp2l((long double)(x)) - 1.0L)
#define fyl2x(x, y) ((long double)(y) * log2l((long double)(x)))
#define fscale(x, y) ldexpl((long double)(x), (int)(y))
#define frndint(x) nearbyintl((long double)(x))
#define ROUND(x) ((int64_t)llrintl((long double)(x)))
#define NAN_CHECK(x) isnan((long double)(x))
#include <math.h>
#undef NAN /* Ghidra's NAN(x) test replaces the math.h constant here */
#define NAN(x) isnan((long double)(x))
#define TRUNC(x) truncl((long double)(x))

/* Same-size reinterpretations inserted by re/ghidra_scripts/ExportDecompC.java where Ghidra's
 * C would otherwise imply a numeric conversion. Floating inputs pass through unchanged. */
static inline double gh_u2d(uint64_t u) { double d; memcpy(&d, &u, 8); return d; }
static inline float gh_rf_f(long double v) { return (float)v; }
static inline uint32_t gh_tb_f(long double v) { return gh_f2u((float)v); }
static inline uint32_t gh_tb_u(uint32_t v) { return v; }
static inline double gh_rd_f(long double v) { return (double)v; }
static inline double gh_rd_u(uint64_t v) { return gh_u2d(v); }
static inline uint64_t gh_tb8_f(long double v) { return gh_d2u((double)v); }
static inline uint64_t gh_tb8_u(uint64_t v) { return v; }
/* Selecting a function (not an expression) keeps every _Generic branch valid for any type. */
#define GH_RF(x) _Generic((x), float: gh_rf_f, double: gh_rf_f, long double: gh_rf_f, \
                          default: gh_u2f)(x)
#define GH_TB(x) _Generic((x), float: gh_tb_f, double: gh_tb_f, long double: gh_tb_f, \
                          default: gh_tb_u)(x)
#define GH_RD(x) _Generic((x), float: gh_rd_f, double: gh_rd_f, long double: gh_rd_f, \
                          default: gh_rd_u)(x)
#define GH_TB8(x) _Generic((x), float: gh_tb8_f, double: gh_tb8_f, long double: gh_tb8_f, \
                           default: gh_tb8_u)(x)

/* MSVC __ftol: truncate toward zero to a 64-bit integer. */
static inline int64_t __ftol(long double x) { return (int64_t)x; }

void gh_nan_check(float v, uint32_t where);

/* --- Indirect calls through game memory ---------------------------------------------- */

/* Resolve an original code address stored in game memory to its translated function. */
code *gcall_lookup(uint32_t original_address);
/* NULL if the original function has no translation. */
code *gcall_find(uint32_t original_address);
#define GCALL(expr) ((code *)gcall_lookup((uint32_t)(uintptr_t)(expr)))

#endif
