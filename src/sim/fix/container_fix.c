/* Hand-written MSVC container accessors whose EAX-returned temporaries Ghidra cannot follow. */
#include "ghidra.h"
#include "sim_gen.c.protos.h"

/* 0x4686b0: tree begin(): leftmost node (0 for an empty or unconstructed tree). */
void FUN_004686b0(void *this, int *out)
{
    int node = 0;
    FUN_00468980(this, &node);
    *out = node;
}

/* 0x468710: tree end(): null node. */
void FUN_00468710(void *this, int *out) { *out = 0; }

/* 0x468770: map find(key) for the collision system's surface cache: builds the 4-dword key
 * {key[0], key[1], 0, 1} (FUN_00468da0) and returns the matching node (0 if absent). */
void FUN_00468770(void *this, int *out, uint *key)
{
    uint32_t k[4];
    int node;
    FUN_00468da0(k, (undefined4 *)key);
    FUN_004689e0(this, &node, k);
    *out = node;
}

/* 0x4687f0: map insert(key, value) -> iterator: builds the pair {key[0..1], value[0..1]}
 * (FUN_00468dd0) and inserts it (FUN_00468ae0). Ghidra missed the value argument (ret 0xc). */
void FUN_004687f0(void *this, undefined4 *out, undefined4 *key, undefined4 *value)
{
    uint32_t kv[4];
    undefined4 it;
    FUN_00468dd0(kv, key, value);
    undefined4 *r = (undefined4 *)(uintptr_t)FUN_00468ae0(this, &it, (int *)kv);
    *out = *r;
}

/* 0x468870: map erase(iterator) -> next; the iterator (node pointer) is passed by value. */
void FUN_00468870(void *this, int *out, uint node)
{
    int next;
    FUN_00468cc0(this, &next, (undefined4 *)(uintptr_t)node);
    *out = next;
}

/* 0x465c00: collision system: drop track surface objects not touched since the last pass
 * (map at +0x3314, node +0x18 object, +0x1c "used" flag). `it = erase(it++)` and the deleting
 * destructor call (vtable[0](obj, 1)) are not representable in the decompilation. */
void FUN_00465c00(void *this)
{
    void *map = (uint8_t *)this + 0x3314;
    int it, end;
    FUN_004686b0(map, &it);
    FUN_00468710(map, &end);
    while (it != end) {
        uint8_t *node = (uint8_t *)(uintptr_t)it;
        if (*(int *)(node + 0x1c) == 0) {
            uint32_t obj = *(uint32_t *)(node + 0x18);
            int refs = --*(int *)GPTR(obj + 0x28);
            if (refs < 1 && obj != 0)
                ((void (*)(uint32_t, int))GCALL(*(code **)GPTR(*(uint32_t *)GPTR(obj))))(obj, 1);
            int old = it, next;
            FUN_00468900(&it, (undefined4 *)&old, 0); /* it++ (returns the old node) */
            FUN_00468870(map, &next, (uint)old);
        } else {
            *(int *)(node + 0x1c) = 0;
            int n = *(int *)(node + 0xc); /* in-order successor */
            if (n != 0) {
                while (*(int *)GPTR(n + 8) != 0)
                    n = *(int *)GPTR(n + 8);
                it = n;
            } else {
                int cur = it, p = *(int *)(node + 4);
                while (p != 0 && cur == *(int *)GPTR(p + 0xc)) {
                    cur = p;
                    p = *(int *)GPTR(p + 4);
                }
                it = p;
            }
        }
    }
}
