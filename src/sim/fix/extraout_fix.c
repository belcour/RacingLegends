/* Hand-corrected functions whose translation reads a lost x87 operand ("extraout_ST0"). In each
 * the original either calls a helper that returns its result in ST0 but which Ghidra typed void
 * (0x464140 forward track distance, 0x449c20 wrap to [0, track length]), or keeps an operand on
 * the FPU stack across __ftol (0x51e7d0 pops only its own argument). decomp2c turns the value
 * into an uninitialised local. The helpers stay as translated (void); the values are recomputed
 * here with static functions so no caller leaves an unpopped x87 register. Evidence and the exact
 * slipstream semantics: out/notes/extraout.md. */
#include "ghidra.h"
#include "sim_gen.c.protos.h"

#define F32(a) (*(float *)(uintptr_t)(a))
#define I32(a) (*(int32_t *)(uintptr_t)(a))
#define TRACK_LENGTH F32(0x6afb04) /* FUN_00464170() */

/* Round to float through memory, as the original's fst/fstp DWORD does. */
static float store_f(long double v)
{
    volatile float f = (float)v;
    return f;
}

/* 0x464140: d = b - a (extended), plus the track length while d < 0; result left in ST0. */
static long double track_fwd_dist(float a, float b)
{
    long double d = (long double)b - a;
    while (d < 0.0L)
        d += TRACK_LENGTH;
    return d;
}

/* 0x449c20: x + L while x < 0, then x - L while x > L (extended); result left in ST0. */
static long double track_wrap(float x)
{
    float len = TRACK_LENGTH;
    long double v = x;
    if (v < 0.0L) {
        do
            v += len;
        while (v < 0.0L);
    }
    while (v > len)
        v -= len;
    return v;
}

/* 0x460026: not a real entry point; 0x460024-0x46002f is NOP padding that falls through into
 * 0x460030. Ghidra created a function here; it is only reachable through the gcall table. */
int FUN_00460026(uint param_1)
{
    return FUN_00460030(param_1);
}

/* 0x44ed60: set the 6-bit field param_1[3] & 0x3f to ftol(param_2*63); if param_2 > 0.99 and it
 * rose by more than 0.4 from the old field value, call 0x44fa60(param_1[0] >> 6 & 0x3f).
 * Lost operand: the old value. 0x44ed7d fild qword (field) / fmul [0x53935c] (1/63f) is loaded
 * before ftol(param_2*63) and stays in ST0 below it; 0x44edb5 fld param_2 / fsub st, st(1). */
void FUN_0044ed60(uint *param_1, float param_2)
{
    uint old = param_1[3];
    long double prev = (long double)(old & 0x3f) * 0.015873017f;
    int64_t v = __ftol((long double)param_2 * 63.0f);
    param_1[3] = (((uint)v ^ old) & 0x3f) ^ old;
    if (param_2 > 0.99f && (long double)param_2 - prev > 0.4f)
        FUN_0044fa60(*param_1 >> 6 & 0x3f);
}

/* 0x46c600: lost operand is the return value of 0x449c20(param_2[0xf]): 0x46c613 call 0x449c20,
 * 0x46c618 fmul [0x5399f4] (0.33333334f), fstp [ebp-4], fistp -> DAT_006c6950. The rest is the
 * translation unchanged. */
#define DAT_005590d0 (*(undefined4 *)0x005590d0)
#define DAT_005590d8 (*(undefined4 *)0x005590d8)
#define DAT_006c6950 (*(int *)0x006c6950)
#define DAT_006c6958 (*(undefined4 *)0x006c6958)
#define DAT_006c6968 (*(undefined4 *)0x006c6968)
void FUN_0046c600(int param_1, float *param_2)
{
  float fVar1;
  float fVar2;
  float fVar3;
  float fVar4;
  int iVar5;
  float *pfVar6;
  float10 fVar7;
  uint8_t gh_frame[152] __attribute__((aligned(16))) = {0};
#define local_88 (*(float (*)[12])(gh_frame + 0))
#define local_58 (*(float *)(gh_frame + 48))
#define local_38 (*(float *)(gh_frame + 80))
#define local_34 (*(float * *)(gh_frame + 84))
#define local_30 (*(float * *)(gh_frame + 88))
#define local_2c (*(float *)(gh_frame + 92))
#define local_28 (*(float *)(gh_frame + 96))
#define local_24 (*(float *)(gh_frame + 100))
#define local_20 (*(float (*)[2])(gh_frame + 104))
#define local_18 (*(float *)(gh_frame + 112))
#define local_14 (*(float *)(gh_frame + 116))
#define local_10 (*(float *)(gh_frame + 120))
#define local_c (*(float *)(gh_frame + 124))
#define local_8 (*(float * *)(gh_frame + 128))
  float lo = store_f(track_wrap(param_2[0xf]) * 0.33333334f); /* [ebp-4] as a float */
  DAT_006c6950 = (int)ROUND(lo);
  iVar5 = DAT_006c6950;
  fVar7 = FUN_0044a7c0(1,DAT_006c6950);
  lo = store_f(fVar7);
  fVar7 = FUN_0044a7c0(2,iVar5);
  if ((lo < param_2[0x10]) && ((float10)param_2[0x10] < fVar7)) {
    local_14 = param_2[6] - *param_2;
    local_10 = param_2[7] - param_2[1];
    local_c = param_2[0xc] - param_2[2];
    FUN_004e4830(&local_14,param_2 + 0x15,&local_14);
    FUN_004e4830(&local_2c,param_2 + 0x15,param_2 + 9);
    pfVar6 = (float *)&DAT_005590d8;
    iVar5 = 0;
    do {
      fVar1 = (local_c - *pfVar6) * local_24 +
              (local_14 - pfVar6[-2]) * local_2c + (local_10 - pfVar6[-1]) * local_28;
      if (*(float *)((int)&DAT_006c6958 + iVar5) <= fVar1) {
        if (*(float *)((int)&DAT_006c6968 + iVar5) < fVar1) {
          fVar1 = *(float *)((int)&DAT_006c6968 + iVar5);
        }
      }
      else {
        fVar1 = *(float *)((int)&DAT_006c6958 + iVar5);
      }
      *(float *)(param_1 + iVar5) = fVar1;
      pfVar6 = pfVar6 + 3;
      iVar5 = iVar5 + 4;
    } while ((int)pfVar6 < 0x559108);
    return;
  }
  local_8 = param_2 + 0x15;
  local_34 = local_20;
  local_30 = local_20;
  pfVar6 = (float *)&DAT_005590d0;
  iVar5 = 0;
  do {
    FUN_004e4750(local_20,local_8,pfVar6);
    fVar1 = local_34[1];
    fVar2 = param_2[1];
    fVar3 = local_34[2];
    fVar4 = param_2[2];
    *local_30 = *local_34 + *param_2;
    local_30[1] = fVar1 + fVar2;
    local_30[2] = fVar3 + fVar4;
    local_38 = param_2[0x14];
    FUN_004e3990(local_88,local_20);
    fVar1 = local_58 - local_18;
    if (*(float *)((int)&DAT_006c6958 + iVar5) <= fVar1) {
      if (*(float *)((int)&DAT_006c6968 + iVar5) < fVar1) {
        fVar1 = *(float *)((int)&DAT_006c6968 + iVar5);
      }
    }
    else {
      fVar1 = *(float *)((int)&DAT_006c6958 + iVar5);
    }
    pfVar6 = pfVar6 + 3;
    *(float *)(param_1 + iVar5) = fVar1;
    iVar5 = iVar5 + 4;
  } while ((int)pfVar6 < 0x559100);
}
#undef DAT_005590d0
#undef DAT_005590d8
#undef DAT_006c6950
#undef DAT_006c6958
#undef DAT_006c6968
#undef local_88
#undef local_58
#undef local_38
#undef local_34
#undef local_30
#undef local_2c
#undef local_28
#undef local_24
#undef local_20
#undef local_18
#undef local_14
#undef local_10
#undef local_c
#undef local_8

/* 0x47c700: emits particles from param_1 along the per-tick displacement -param_2/rate,
 * n = ftol(2|d|) steps (plus one at the start), each jittered by +-0.05 (rndUniform).
 * Lost operand: z = (-1/rate)*param_2[2] (extended). 0x47c742 fmul [eax+8] leaves it in ST0;
 * the |d| sqrt and ftol push/pop their own copies; 0x47c7aa fmul st, st(1) gives local_c, then
 * fstp st(0) drops z. The jitter multiplies rndUniform()'s ST0 result by -0.1f unrounded. */
undefined4 FUN_0047c700(float *param_1, float *param_2, float param_3, float param_4,
                        float param_5)
{
    int rate = taskGetRate();
    if ((*(byte *)0x00559a08 & 1) == 0)
        return 1;
    long double k = -(1.0L / (long double)rate);
    float step[3], pos[3], p[3];
    step[0] = store_f(k * param_2[0]);
    step[1] = store_f((long double)param_2[1] * k);
    long double z = k * param_2[2];
    long double len = sqrtl((long double)step[0] * step[0] + (long double)step[1] * step[1] + z * z);
    int n = (int)__ftol(len + len);
    pos[0] = param_1[0];
    pos[1] = param_1[1];
    pos[2] = param_1[2];
    long double f = 1.0L / ((long double)n - -1.0f);
    step[0] = store_f(f * step[0]);
    step[1] = store_f(f * step[1]);
    step[2] = store_f(f * z);
    FUN_0047c870(pos, param_3, param_4, param_5);
    for (int i = n; i > 0; i--) {
        for (int j = 0; j < 3; j++)
            pos[j] = store_f((long double)pos[j] + step[j]);
        for (int j = 0; j < 3; j++)
            p[j] = store_f(((long double)pos[j] - (long double)rndUniform() * -0.1f) - 0.05f);
        FUN_0047c870(p, param_3, param_4, param_5);
    }
    return 1;
}

/* 0x49a310: is the object at index param_2 (0x49a190) just ahead of car param_1: forward track
 * distance from car+0x3c to p[0] + 0.5 below 3.5 and lateral |car+0x40 - p[1]| below 1.
 * Lost operand: the result of 0x464140, compared directly (0x49a333 call, 0x49a338 fcomp
 * [0x53a87c] = 3.5f). */
undefined4 __thiscall FUN_0049a310(void *this, int param_1, int param_2)
{
    float *p = (float *)FUN_0049a190(this, param_2);
    float ahead = store_f((long double)p[0] - -0.5f);
    if (track_fwd_dist(F32(param_1 + 0x3c), ahead) < 3.5f &&
        fabsf(store_f((long double)F32(param_1 + 0x40) - p[1])) < 1.0)
        return 1;
    return 0;
}

/* 0x4aadb0: slipstream for the player car (called from 0x46bed0). Walks the circular car list
 * ahead (+4 link) and behind (+8 link; links point at the neighbour's +4 field), stops at the
 * first car 64.5 m or more away along the track (car+0x30c -> position record, +0x3c s, +0x40
 * lateral), lets 0x4aaf60 (ahead) / 0x4ab090 (behind) accumulate into the scratch globals
 * 0x79b898/8a4 and 0x79b8b0/8a0, then subtracts 0x79b8b0 + 0x79b898 from car+0x4f8 (air speed),
 * clamped at 0. Lost operand: the 0x464140 result, 0x4aae24 fst [ebp+8] (float, passed to the
 * callee) / fcomp [0x53ae5c] (64.5f, extended compare); same at 0x4aaeba. */
#define SLIP_AHEAD_DV F32(0x0079b898)
#define SLIP_BEHIND_S F32(0x0079b8a0)
#define SLIP_AHEAD_S F32(0x0079b8a4)
#define SLIP_BEHIND_DV F32(0x0079b8b0)
static int car_link(int car, int off)
{
    int link = I32(car + off);
    return link == 0 ? 0 : link - 4;
}

void FUN_004aadb0(int param_1)
{
    if (I32(param_1 + 4) == 0)
        return;
    SLIP_AHEAD_DV = 0.0f;
    SLIP_AHEAD_S = 0.0f;
    SLIP_BEHIND_DV = 0.0f;
    SLIP_BEHIND_S = 0.0f;
    for (int o = car_link(param_1, 4); o != param_1; o = car_link(o, 4)) {
        int self_pos = I32(param_1 + 0x30c), pos = I32(o + 0x30c);
        long double gap = track_fwd_dist(F32(self_pos + 0x3c), F32(pos + 0x3c));
        if (!(gap < 64.5f))
            break;
        float lat = fabsf(store_f((long double)F32(self_pos + 0x40) - F32(pos + 0x40)));
        if (lat < 1.9035f)
            FUN_004aaf60(param_1, o, store_f(gap), lat);
    }
    for (int o = car_link(param_1, 8); o != param_1; o = car_link(o, 8)) {
        int self_pos = I32(param_1 + 0x30c), pos = I32(o + 0x30c);
        long double gap = track_fwd_dist(F32(pos + 0x3c), F32(self_pos + 0x3c));
        if (!(gap < 64.5f))
            break;
        float lat = fabsf(store_f((long double)F32(self_pos + 0x40) - F32(pos + 0x40)));
        if (lat < 1.9035f)
            FUN_004ab090(param_1, o, store_f(gap), lat);
    }
    long double v = (long double)F32(param_1 + 0x4f8) -
                    ((long double)SLIP_BEHIND_DV + SLIP_AHEAD_DV);
    F32(param_1 + 0x4f8) = store_f(v);
    if (v < 0.0L)
        F32(param_1 + 0x4f8) = 0.0f;
}
