#ifndef GPL_ASSETS_OBJ3D_H
#define GPL_ASSETS_OBJ3D_H

/* 3DO4 objects (psys obj3d.c).
 *
 * Chunks: XYZS (vertices, 16 bytes: u32 runtime cache slot, float x, y, z),
 * NORM (normals, same 16-byte layout), PLAN (planes, float a, b, c, d),
 * STRN (NUL-separated names), PRIM (display-list program), HAND, TEXC, PREP.
 *
 * PRIM starts with a u32 byte offset of the root instruction. Instruction pointers are byte
 * offsets inside PRIM; -1 means "none". See docs/ARCHITECTURE.md for the opcode table. */

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#include "../core/vecmath.h"

/* HAND entry: a named PRIM node (usually a transform the game animates, or an entry point
 * such as "car", "cockpit", "shadow"). */
typedef struct Obj3DHandle {
    uint32_t name;   /* STRN offset */
    uint32_t node;   /* PRIM byte offset */
} Obj3DHandle;

typedef struct Obj3D {
    int nverts, nnorms, nplanes;
    Vec3 *verts;
    Vec3 *norms;
    float (*planes)[4];
    char *strn;
    uint32_t strn_size;
    uint8_t *prim;
    uint32_t prim_size;
    uint32_t root; /* byte offset into prim */
    Obj3DHandle *handles;
    int nhandles;
    int version;
} Obj3D;

bool obj3d_parse(Obj3D *o, const uint8_t *data, size_t size);
void obj3d_free(Obj3D *o);

/* PRIM offset of the named handle, or UINT32_MAX. */
uint32_t obj3d_handle(const Obj3D *o, const char *name);

/* Name at a STRN byte offset (empty string if out of range). */
const char *obj3d_str(const Obj3D *o, uint32_t off);

/* PRIM opcodes. */
enum {
    P3_NOP = 0x01,
    P3_SPRITE = 0x03,
    P3_LIST = 0x04,
    P3_MATERIAL = 0x05,
    P3_BSP_FRONT = 0x06,
    P3_BSP_2 = 0x07,
    P3_BSP_3 = 0x08,
    P3_BSP_3B = 0x09,
    P3_BSP_3C = 0x0a,
    P3_BSP_ORDER = 0x0b,
    P3_JUMP = 0x0c,
    P3_XFORM = 0x0d,
    P3_EXTERN = 0x0e,
    P3_CELL = 0x0f,
    P3_DATA = 0x10,
    P3_SWITCH = 0x11,
    P3_NOP12 = 0x12,
    P3_XFORM13 = 0x13,
    P3_SETVAR = 0x14,
    P3_LINE = 0x15,
    P3_XFORM16 = 0x16,
    P3_PRELIGHT = 0x17,
    P3_SPHERE = 0x18,
    P3_BBOX = 0x19,
    P3_FLAT = 0x1b,
    P3_GOURAUD = 0x1c,
    P3_LIT = 0x1d,
    P3_LIT_GOURAUD = 0x1e,
    P3_TEX = 0x1f,
    P3_TEX_GOURAUD = 0x20,
    P3_TEX_LIT = 0x21,
    P3_TEX_LIT_GOURAUD = 0x22,
    P3_END = 0xff,
};

/* Byte length of the instruction at `off` (0 if unknown/invalid). */
uint32_t obj3d_insn_len(const Obj3D *o, uint32_t off);

/* Material (op 0x05) flag bits. */
enum {
    MAT_TEXTURE = 0x01,
    MAT_F2 = 0x02,
    MAT_MODE = 0x04,
    MAT_SPECULAR = 0x08,
    MAT_MULTI = 0x10,
    MAT_SLOT = 0x20,
};

#endif
