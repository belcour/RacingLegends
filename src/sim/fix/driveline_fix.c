/* Hand-corrected drivetrain functions. The translation of both reads uninitialised values: the
 * original keeps an x87 operand on the FPU stack across a call (__ftol), which the decompiler
 * prints as "extraout_ST0/ST1" and decomp2c cannot recover. Checked by gplsim diff engine (the
 * clean src/race/driveline.c agrees with these to <= 1.6e-7 / 6e-5 N·m). */
#include "ghidra.h"

#define F32(a) (*(float *)(uintptr_t)(a))
#define I32(a) (*(int32_t *)(uintptr_t)(a))

/* Transcription of 0x49f680's matrix code (cells written to M instead of 0x55d1b8 + 0x18i + 4j). */
static void projection_matrix(float c, float ratio, float fd, const float I[4], float M[5][5])
{
    float fVar1, fVar2, fVar3, fVar4, fVar5, fVar6, fVar7, fVar8, fVar9, fVar10, fVar11, fVar12,
        fVar13, fStack_20, fStack_c;
    fVar6 = fd;
  fVar1 = ratio;
  fVar13 = fd * fd;
  fStack_20 = I[0];
  fVar2 = I[1];
  fVar3 = I[2];
  fVar4 = I[3];
  if (fVar1 == 0.0) {
    if ((float10)0.9f <= (float10)c) {
      fVar1 = 1.0 / (fVar2 + fStack_20);
    }
    else {
      fVar1 = 0.0;
    }
    fVar5 = 1.0 / (fVar3 * fVar13 - fVar4 * -2.0);
    fVar3 = fVar5 * fVar3;
    fVar5 = fVar5 * fVar4;
    M[0][0] = -(fVar1 * fVar2);
    M[1][0] = fVar1 * fStack_20;
    M[2][0] = 0;
    M[3][0] = 0;
    M[4][0] = 0;
    M[0][1] = fVar1 * fVar2;
    fVar2 = fVar6 * fVar3;
    fVar6 = fVar6 * fVar5;
    M[1][1] = -(fVar1 * fStack_20);
    fVar1 = fVar13 * fVar3 * -0.5;
    M[2][1] = 0;
    M[3][1] = 0;
    M[4][1] = 0;
    M[0][2] = 0;
    M[1][2] = 0;
    M[2][2] = fVar5 * -2.0;
    M[3][2] = fVar2;
    M[4][2] = fVar2;
    M[0][3] = 0;
    M[1][3] = 0;
    M[2][3] = fVar6;
    M[3][3] = fVar1;
    M[4][3] = fVar1;
    M[0][4] = 0;
    M[1][4] = 0;
    M[2][4] = fVar6;
    M[3][4] = fVar1;
    M[4][4] = fVar1;
    return;
  }
  fVar5 = fVar1 * fVar1;
  fStack_c = 1.0;
  if ((float10)0.9f > (float10)c) {
    fStack_20 = 0.0;
    fStack_c = 0.0;
  }
  fVar7 = (fVar2 + fStack_20) * fVar5;
  fVar9 = fVar4 * -2.0;
  fVar8 = fVar3 + fVar7;
  fVar10 = 1.0 / (fVar13 * fVar8 - fVar9);
  fVar11 = fVar1 * fVar10 * fStack_20;
  M[0][0] = -(((fVar2 * fVar5 + fVar3) * fVar13 - fVar9) * fStack_c * fVar10);
  M[1][0] = fVar5 * fVar13 * fVar10 * fStack_20;
  M[2][0] = fVar13 * fVar11;
  fVar12 = fVar10 * fVar2 * fVar1;
  fVar11 = fVar6 * fVar11;
  M[3][0] = fVar11;
  fStack_c = fStack_c * fVar10;
  M[4][0] = fVar11;
  fVar11 = fVar6 * fVar12;
  M[0][1] = fVar2 * fVar5 * fVar13 * fStack_c;
  M[1][1] = -(((fStack_20 * fVar5 + fVar3) * fVar13 - fVar9) * fVar10);
  M[2][1] = fVar13 * fVar12;
  M[3][1] = fVar11;
  M[4][1] = fVar11;
  M[0][2] = fVar3 * fVar1 * fVar13 * fStack_c;
  M[1][2] = fVar1 * fVar13 * fVar10 * fVar3;
  M[2][2] = -((fVar13 * fVar7 - fVar9) * fVar10);
  fVar2 = fVar6 * fVar10 * fVar3;
  M[3][2] = fVar2;
  fStack_c = fVar4 * fVar1 * fVar6 * fStack_c;
  M[4][2] = fVar2;
  fVar2 = fVar1 * fVar6 * fVar10 * fVar4;
  fVar6 = fVar6 * fVar10 * fVar4;
  fVar1 = fVar10 * fVar13 * fVar8 * -0.5;
  M[0][3] = fStack_c;
  M[1][3] = fVar2;
  M[2][3] = fVar6;
  M[3][3] = fVar1;
  M[4][3] = fVar1;
  M[0][4] = fStack_c;
  M[1][4] = fVar2;
  M[2][4] = fVar6;
  M[3][4] = fVar1;
  M[4][4] = fVar1;
}

/* 0x49f680: drivetrain projection matrix for the arg block [clutch engagement, gear]. The
 * original loads arg[0] and keeps it on the x87 stack across ftol(arg[1]). Rebuilt only when
 * (clutch, gear) differ from the cache 0x55d198/0x55d19c. Inertias: engine, clutch, out-shaft,
 * left rear (+0x194, used for both rear wheels); ratio 0x7755db[gear], final drive 0x7755fb. */
void FUN_0049f680(int param_1)
{
    float clutch = F32(param_1);
    int gear = (int)__ftol((float10)F32(param_1 + 4));
    if (clutch == F32(0x55d198) && gear == I32(0x55d19c))
        return;
    float I[4] = {F32(I32(I32(0x78a878) + 0x178)), F32(I32(I32(0x78aa00) + 0x178)),
                  F32(I32(I32(0x78a8c4) + 0x178)), F32(I32(I32(0x78a9d0) + 0x194))};
    float M[5][5];
    projection_matrix(clutch, F32(0x7755db + 4 * gear), F32(0x7755fb), I, M);
    for (int i = 0; i < 5; i++)
        for (int j = 0; j < 5; j++)
            F32(I32(0x55d1b8 + 0x18 * i + 4 * j)) = M[i][j];
    F32(0x55d198) = clutch;
    I32(0x55d19c) = gear;
}

/* 0x4a0ba0: limited-slip capacity, args [out, τ_clutch, τ_engine, clutch, gear]:
 * x = (clutch < 0.9 ? τc : τe + τc)·ratio[gear]·final drive; out = x·k_power (x >= 0) or
 * −x·k_coast (0x775596 / 0x775592). */
void FUN_004a0ba0(undefined4 *param_1)
{
    float tc = F32(&param_1[1]), te = F32(&param_1[2]), c = F32(&param_1[3]);
    int gear = (int)__ftol((float10)F32(&param_1[4]));
    float10 t = c < 0.9f ? (float10)tc : (float10)te + tc;
    float10 x = (float10)F32(0x7755db + 4 * gear) * F32(0x7755fb) * t;
    if (x < 0.0L)
        F32(param_1[0]) = (float)-(x * F32(0x775592));
    else
        F32(param_1[0]) = (float)(x * F32(0x775596));
}
