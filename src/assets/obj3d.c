#include "obj3d.h"
#include "piff.h"
#include "../core/bytes.h"

#include <stdlib.h>
#include <string.h>
#include <strings.h>

#define TAG_3DO4 PIFF_TAG('3', 'D', 'O', '4')

static Vec3 *read_vec_array(const PiffChunk *c, int *count)
{
    *count = (int)(c->size / 16);
    Vec3 *v = malloc(sizeof(Vec3) * (size_t)(*count ? *count : 1));
    for (int i = 0; i < *count; i++) {
        const uint8_t *p = c->data + i * 16 + 4;
        v[i] = v3(rd_f32(p), rd_f32(p + 4), rd_f32(p + 8));
    }
    return v;
}

bool obj3d_parse(Obj3D *o, const uint8_t *data, size_t size)
{
    memset(o, 0, sizeof *o);
    PiffChunk top;
    if (!piff_find(data, size, TAG_3DO4, &top))
        return false;
    o->version = (int)top.version;

    PiffIter it;
    PiffChunk c;
    piff_iter_init(&it, top.data, top.size);
    while (piff_next(&it, &c)) {
        switch (c.tag) {
        case PIFF_TAG('X', 'Y', 'Z', 'S'):
            o->verts = read_vec_array(&c, &o->nverts);
            break;
        case PIFF_TAG('N', 'O', 'R', 'M'):
            o->norms = read_vec_array(&c, &o->nnorms);
            break;
        case PIFF_TAG('P', 'L', 'A', 'N'):
            o->nplanes = (int)(c.size / 16);
            o->planes = malloc(16 * (size_t)(o->nplanes ? o->nplanes : 1));
            for (int i = 0; i < o->nplanes; i++)
                for (int k = 0; k < 4; k++)
                    o->planes[i][k] = rd_f32(c.data + i * 16 + k * 4);
            break;
        case PIFF_TAG('S', 'T', 'R', 'N'):
            o->strn_size = c.size;
            o->strn = malloc(c.size + 1);
            memcpy(o->strn, c.data, c.size);
            o->strn[c.size] = '\0';
            break;
        case PIFF_TAG('P', 'R', 'I', 'M'):
            o->prim_size = c.size;
            o->prim = malloc(c.size + 64); /* slack so fixed-size header reads stay in bounds */
            memcpy(o->prim, c.data, c.size);
            memset(o->prim + c.size, 0xff, 64);
            o->root = c.size >= 4 ? rd_u32(c.data) : 0;
            break;
        case PIFF_TAG('H', 'A', 'N', 'D'):
            o->nhandles = (int)(c.size / 8);
            o->handles = malloc(sizeof(Obj3DHandle) * (size_t)(o->nhandles ? o->nhandles : 1));
            for (int i = 0; i < o->nhandles; i++) {
                o->handles[i].name = rd_u32(c.data + i * 8);
                o->handles[i].node = rd_u32(c.data + i * 8 + 4);
            }
            break;
        default:
            break;
        }
    }
    if (!o->prim || o->root >= o->prim_size) {
        obj3d_free(o);
        return false;
    }
    return true;
}

void obj3d_free(Obj3D *o)
{
    free(o->verts);
    free(o->norms);
    free(o->planes);
    free(o->strn);
    free(o->prim);
    free(o->handles);
    memset(o, 0, sizeof *o);
}

uint32_t obj3d_handle(const Obj3D *o, const char *name)
{
    for (int i = 0; i < o->nhandles; i++)
        if (strcasecmp(obj3d_str(o, o->handles[i].name), name) == 0)
            return o->handles[i].node;
    return UINT32_MAX;
}

const char *obj3d_str(const Obj3D *o, uint32_t off)
{
    return (o->strn && off < o->strn_size) ? o->strn + off : "";
}

static uint32_t material_len(uint32_t flags, uint32_t w3)
{
    uint32_t names;
    bool single = (flags & MAT_TEXTURE) && !(flags & MAT_MULTI);
    if (single || (flags & MAT_SLOT))
        names = 4;
    else if ((flags & MAT_TEXTURE) && (flags & MAT_MULTI))
        names = w3 * 4 + 4;
    else
        names = 0;
    uint32_t f2 = (flags & MAT_F2) ? 4 : 0;
    uint32_t f4 = (flags & MAT_MODE) ? 4 : 0;
    return ((flags & MAT_SPECULAR) ? 0x14 : 0x0c) + names + f2 + f4;
}

/* Mirrors the original length function at 0x4cf1b0. */
uint32_t obj3d_insn_len(const Obj3D *o, uint32_t off)
{
    if (off + 4 > o->prim_size)
        return 0;
    const uint8_t *p = o->prim + off;
#define W(i) rd_u32(p + 4 * (i))
    switch (p[0]) {
    case 0x01: return 4;
    case 0x03: case 0x08: return 0x18;
    case 0x04: case 0x10: case 0x17: return W(1) * 4 + 8;
    case 0x05: return material_len(W(2), W(3));
    case 0x06: case 0x0e: case 0x14: return 0x0c;
    case 0x07: case 0x0b: case 0x15: case 0x18: return 0x10;
    case 0x09: case 0x0a: return 0x14;
    case 0x0c: case 0x1b: return W(2) * 4 + 0x0c;
    case 0x0d: case 0x13: case 0x16: return 0x24;
    case 0x0f: case 0x1a: return (W(15) + 4) * 0x10;
    case 0x11: return W(4) * 8 + 0x14;
    case 0x12: return 0x1c;
    case 0x19: return 0x28;
    case 0x1c: case 0x1d: return W(2) * 8 + 0x0c;
    case 0x1e: return (W(2) + 1) * 0x0c;
    case 0x1f: return W(3) * 0x0c + 0x10;
    case 0x20: case 0x21: return (W(3) + 1) * 0x10;
    case 0x22: return W(3) * 0x14 + 0x10;
    default: return 0;
    }
#undef W
}
