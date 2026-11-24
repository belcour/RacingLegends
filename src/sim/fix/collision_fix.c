/* Collision-system methods whose stack frames Ghidra could not recover. */
#include "ghidra.h"
#include "sim_gen.c.protos.h"

#include <stdio.h>
#include <stdlib.h>

#define CONTACT_IMPACT (*(char *)0x006dbfc4)
#define CONTACT_FLAGS (*(int *)0x006cf438)
#define CONTACT_SPEED (*(float *)0x006cf43c)

/* 0x4708e0: contact of a car part with a surface (vtable 0x539b78 slot 11). Runs the wheel/body
 * contact model (FUN_0049e300) against the surface plane returned by the surface object, applies
 * the reaction to the other object's accumulated force/torque and reports hard impacts.
 *
 * Five stack arguments (ret 0x14; Ghidra's prototype has four): pair, surface, ?, ?, contact
 * point. The original passes the address of its saved-EBX slot as the first float of the force vector
 * (out[0] below, Ghidra's "unaff_EBX"); out[1..2] are the following locals. */
void FUN_004708e0(void *this, float param_1, int *param_2, undefined4 param_3, undefined4 param_4,
                  float *param_5)
{
    (void)param_3;
    (void)param_4;
    uint32_t pair = gh_f2u(param_1); /* contact pair record; +4: the other object */
    if ((param_2[1] & 0x40000000U) != 0)
        return;
    CONTACT_IMPACT = 0;
    CONTACT_SPEED = 0.0f;
    CONTACT_FLAGS = 0;
    int *plane = (int *)GH_TB(GCALL(*(code **)(*param_2 + 0xc))((int)(param_2), *(undefined4 *)GPTR(pair + 4)));
    float out[3], pos[3];
    int normal[3];
    float10 r = FUN_0049e300(out, pos, param_5, *(int *)((int)this + 0x29), plane[0], plane[1], plane[2],
                             plane[3], param_2[1] & 0x3fffffff);
    float load = (float)r;
    if (getenv("GPLSIM_CONTACT")) {
        static int n;
        if (n++ < 40)
            fprintf(stderr, "contact part %d plane %g %g %g d %g kind %#x -> load %g out %g %g %g at %g %g %g\n",
                    *(int *)((int)this + 0x29), gh_u2f(plane[0]), gh_u2f(plane[1]), gh_u2f(plane[2]),
                    gh_u2f(plane[3]), param_2[1], load, out[0], out[1], out[2], pos[0], pos[1], pos[2]);
    }
    int other = *(int *)GPTR(pair + 4);
    if (other != 0) {
        float k = *(float *)(*(int *)((int)this + 4) + 0x1a4) * *(float *)(other + 0x1a4);
        out[0] *= k;
        out[1] *= k;
        out[2] *= k;
        load *= k;
    }
    float10 hard = FUN_0049d400(param_2[1] & 0x3fffffff);
    normal[0] = plane[0];
    normal[1] = plane[1];
    normal[2] = plane[2];
    if ((float10)20000.0 < hard * (float10)load || (0.0f < load && CONTACT_IMPACT != 0)) {
        FUN_00450550((int)this, load, (-(uint)(CONTACT_IMPACT != 0) & 0x2000000) | *(uint *)((int)this + 0x10),
                     param_2[1] & 0x3fffffff, (int *)pos, (int *)(*(int *)((int)this + 4) + 0xa0),
                     CONTACT_FLAGS, CONTACT_SPEED, other, normal);
    }
    other = *(int *)GPTR(pair + 4);
    if (other != 0 && 0.0f < out[2] * out[2] + out[1] * out[1] + out[0] * out[0]) {
        *(float *)(other + 0x158) -= out[0];
        *(float *)(other + 0x15c) -= out[1];
        *(float *)(other + 0x160) -= out[2];
        pos[0] -= *(float *)(other + 0x94);
        pos[1] -= *(float *)(other + 0x98);
        pos[2] -= *(float *)(other + 0x9c);
        *(float *)(other + 0x164) -= pos[1] * out[2] - pos[2] * out[1];
        *(float *)(other + 0x168) -= pos[2] * out[0] - pos[0] * out[2];
        *(float *)(other + 0x16c) -= pos[0] * out[1] - pos[1] * out[0];
    }
}

/* ---- Contact-graph flood fill (0x473070, 0x4723d0, 0x472160) ------------------------------
 * These pass 8-byte iterators {pair, object} by value, which Ghidra cannot model; written from
 * the disassembly. Collision system (this = 0x6cc098):
 *   +0x004 count, +0x008 objects   "player group" objects (flag byte obj+0x44)
 *   +0x418 count, +0x41c objects   other awake objects    (flag byte obj+0x45)
 *   +0x82c count, +0x830 objects   objects woken this pass
 *   +0x1fac count, +0x1fb0 pairs   player-group pairs     (mark word pair+8)
 *   +0x2960 count, +0x2964 pairs   other pairs            (mark word pair+0xa)
 *   +0x336c                        awake-object list (obj+0x3c next, obj+0x40 back link)
 *   +0x3378 player object, +0x337c[5] player part objects
 * Pair: +0 object A, +4 object B, +0x44 A's next pair, +0x4c B's next pair.
 * Object: +0xc owner (0 for static track surfaces), +0x10 first pair, +0x46/+0x47 awake/fixed;
 * owner+0x198: owner simulated. */
#define U32(a) (*(uint32_t *)(uintptr_t)(a))
#define U16(a) (*(uint16_t *)(uintptr_t)(a))
#define U8(a) (*(uint8_t *)(uintptr_t)(a))

static void cs_push(uint32_t cs, uint32_t list, uint32_t v) /* FUN_004744f0 / FUN_00474530 */
{
    U32(cs + list + 4 + U32(cs + list) * 4) = v;
    U32(cs + list) += 1;
}

static void cs_add_group(uint32_t cs, uint32_t obj) /* FUN_004743a0 */
{
    if (!U8(obj + 0x44)) {
        cs_push(cs, 0x4, obj);
        U8(obj + 0x44) = 1;
    }
}

static void cs_add_other(uint32_t cs, uint32_t obj) /* FUN_004743c0 */
{
    if (!U8(obj + 0x45)) {
        cs_push(cs, 0x418, obj);
        U8(obj + 0x45) = 1;
    }
}

static void cs_wake(uint32_t cs, uint32_t obj) /* inline / FUN_004742f0 + push to +0x82c */
{
    if (U8(obj + 0x46) || U8(obj + 0x47))
        return;
    U8(obj + 0x46) = 1;
    uint32_t head = cs + 0x336c;
    if (U32(head))
        U32(U32(head) + 0x40) = obj + 0x3c;
    U32(obj + 0x40) = head;
    U32(obj + 0x3c) = U32(head);
    U32(head) = obj;
    cs_push(cs, 0x82c, obj);
}

static int awake(uint32_t obj) { return U8(obj + 0x46) || U8(obj + 0x47); }

static uint32_t next_pair(uint32_t cur, uint32_t obj)
{
    if (obj == U32(cur))
        return U32(cur + 0x44);
    if (obj == U32(cur + 4))
        return U32(cur + 0x4c);
    return cur;
}

static void mark_group_pair(uint32_t cs, uint32_t cur)
{
    if (U16(cur + 8) == 0) {
        U16(cur + 8) = 1;
        cs_push(cs, 0x1fac, cur);
        cs_add_group(cs, U32(cur));
        if (U32(U32(cur + 4) + 0xc))
            cs_add_group(cs, U32(cur + 4));
    }
}

static void mark_other_pair(uint32_t cs, uint32_t cur)
{
    if (U16(cur + 0xa) == 0) {
        U16(cur + 0xa) = 1;
        cs_push(cs, 0x2960, cur);
        cs_add_other(cs, U32(cur));
        if (U32(U32(cur + 4) + 0xc))
            cs_add_other(cs, U32(cur + 4));
    }
}

static int simulated(uint32_t obj) { return U32(obj + 0xc) && U32(U32(obj + 0xc) + 0x198); }

/* 0x472160: flood the player group from an object's pair list. */
void FUN_00472160(void *this, uint node, uint obj, uint end_node, uint end_obj, int flag)
{
    (void)end_obj;
    uint32_t cs = (uint32_t)(uintptr_t)this, cur = node;
    if (cur == end_node)
        return;
    do {
        if (U16(cur + 8) == 0) {
            uint32_t A = U32(cur), B = U32(cur + 4);
            if (flag == 0 && U32(B + 0xc) != 0) {
                if (U32(U32(B + 0xc) + 0x198) == 0 || !awake(B) || !awake(A))
                    goto next;
                mark_group_pair(cs, cur);
                FUN_00472160(this, U32(U32(cur) + 0x10), U32(cur), 0, 0, 0);
            } else {
                mark_group_pair(cs, cur);
                cs_wake(cs, U32(cur));
                FUN_00472160(this, U32(U32(cur) + 0x10), U32(cur), 0, 0, 0);
                if (!simulated(U32(cur + 4)))
                    goto next;
                cs_wake(cs, U32(cur + 4));
            }
            FUN_00472160(this, U32(U32(cur + 4) + 0x10), U32(cur + 4), 0, 0, 0);
        }
    next:
        cur = next_pair(cur, obj);
    } while (cur != end_node);
}

/* 0x4723d0: flood the other (non-player) groups; a pair with the player object hands over to
 * the player-group fill and ends the walk. */
void FUN_004723d0(void *this, uint node, uint obj, uint end_node, uint end_obj, int flag)
{
    (void)end_obj;
    uint32_t cs = (uint32_t)(uintptr_t)this, cur = node;
    if (cur == end_node)
        return;
    do {
        uint32_t A = U32(cur), B = U32(cur + 4);
        if (A == U32(cs + 0x3378)) {
            if (U16(cur + 8) != 0)
                return;
            if (flag == 0 && U32(B + 0xc) != 0) {
                if (U32(U32(B + 0xc) + 0x198) == 0 || !awake(B) || !awake(A))
                    return;
                mark_group_pair(cs, cur);
                FUN_00472160(this, U32(U32(cur) + 0x10), U32(cur), 0, 0, 0);
            } else {
                mark_group_pair(cs, cur);
                cs_wake(cs, U32(cur));
                FUN_00472160(this, U32(U32(cur) + 0x10), U32(cur), 0, 0, 0);
                if (!simulated(U32(cur + 4)))
                    return;
                cs_wake(cs, U32(cur + 4));
            }
            FUN_00472160(this, U32(U32(cur + 4) + 0x10), U32(cur + 4), 0, 0, 0);
            return;
        }
        if (U16(cur + 0xa) == 0) {
            if (flag == 0 && U32(B + 0xc) != 0) {
                if (U32(U32(B + 0xc) + 0x198) == 0 || !awake(B) || !awake(A))
                    goto next;
                mark_other_pair(cs, cur);
                FUN_004723d0(this, U32(U32(cur) + 0x10), U32(cur), 0, 0, 0);
            } else {
                mark_other_pair(cs, cur);
                cs_wake(cs, U32(cur));
                FUN_004723d0(this, U32(U32(cur) + 0x10), U32(cur), 0, 0, 0);
                if (!simulated(U32(cur + 4)))
                    goto next;
                cs_wake(cs, U32(cur + 4));
            }
            FUN_004723d0(this, U32(U32(cur + 4) + 0x10), U32(cur + 4), 0, 0, 0);
        }
    next:
        cur = next_pair(cur, obj);
    } while (cur != end_node);
}

/* 0x473070: per-tick contact grouping. */
void FUN_00473070(void *this)
{
    uint32_t cs = (uint32_t)(uintptr_t)this;
    U32(cs + 0x1fac) = 0;
    U32(cs + 0x4) = 0;
    U32(cs + 0x2960) = 0;
    U32(cs + 0x418) = 0;
    for (int k = 0; k < 5; k++) { /* the player's parts: all their pairs are in the group */
        uint32_t obj = U32(cs + 0x337c + k * 4);
        for (uint32_t p = U32(obj + 0x10); p != 0; p = next_pair(p, obj))
            mark_group_pair(cs, p);
    }
    uint32_t set = cs + U32(cs + 0x1fa8) * 0x9b4 + 0xc40; /* candidate pairs: count, pairs */
    uint32_t e = set + 4, end = set + 4 + U32(set) * 4;
    for (; e != end; e += 4) {
        FUN_00471fc0((void *)(uintptr_t)U32(e));
        if ((char)FUN_00472890((void *)(uintptr_t)U32(e)) == 0)
            continue;
        uint32_t pair = U32(e);
        int flag = U8(U32(pair) + 0x47) || U8(U32(pair + 4) + 0x47);
        int player = U32(U32(pair) + 0xc) == U32(U32(cs + 0x3378) + 0xc);
        if (player)
            mark_group_pair(cs, pair);
        else
            mark_other_pair(cs, pair);
        cs_wake(cs, U32(U32(e)));
        if (U32(U32(U32(e) + 4) + 0xc))
            cs_wake(cs, U32(U32(e) + 4));
        uint32_t A = U32(U32(e)), B = U32(U32(e) + 4);
        if (U32(U32(A + 0xc) + 0x198)) {
            if (player)
                FUN_00472160(this, U32(A + 0x10), A, 0, 0, flag);
            else
                FUN_004723d0(this, U32(A + 0x10), A, 0, 0, flag);
        }
        if (simulated(B)) {
            if (player)
                FUN_00472160(this, U32(B + 0x10), B, 0, 0, flag);
            else
                FUN_004723d0(this, U32(B + 0x10), B, 0, 0, flag);
        }
    }
    int rounds = 2;
    while (U32(cs + 0x82c) != 0) {
        rounds--;
        FUN_00473820(this, (int *)(uintptr_t)(cs + 0x830), (int *)(uintptr_t)(cs + 0x830 + U32(cs + 0x82c) * 4));
        U32(cs + 0x82c) = 0;
        set = cs + U32(cs + 0x1fa8) * 0x9b4 + 0xc40;
        end = set + 4 + U32(set) * 4;
        for (; e != end; e += 4) {
            uint32_t A = U32(U32(e)), B = U32(U32(e) + 4);
            FUN_004723d0(this, U32(A + 0x10), A, 0, 0, rounds);
            if (simulated(B))
                FUN_004723d0(this, U32(B + 0x10), B, 0, 0, rounds);
        }
        if (rounds == 0)
            break;
    }
}
