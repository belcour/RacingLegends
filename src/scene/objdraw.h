#ifndef GPL_SCENE_OBJDRAW_H
#define GPL_SCENE_OBJDRAW_H

/* Executes 3DO PRIM display lists (reimplementation of the interpreter at 0x4c9730) and
 * emits world-space polygons in the original painter's order. */

#include <stdint.h>
#include <stdbool.h>

#include "../assets/library.h"
#include "../core/vecmath.h"

typedef struct DrawVertex {
    float pos[3];
    float uv[2];
    uint32_t color; /* RGBA8 (r in the low byte) */
    uint32_t tex;   /* texture id, 0 = untextured (white) */
    uint32_t normal; /* world normal, snorm 10:10:10 in bits 0..29, bit 30 set if present
                        (0 = none: the renderer uses the face normal) */
} DrawVertex;

/* Pack a unit vector into DrawVertex.normal. */
static inline uint32_t drawvertex_pack_normal(Vec3 n)
{
    int x = (int)(n.x * 511.0f + (n.x < 0 ? -0.5f : 0.5f));
    int y = (int)(n.y * 511.0f + (n.y < 0 ? -0.5f : 0.5f));
    int z = (int)(n.z * 511.0f + (n.z < 0 ? -0.5f : 0.5f));
    return ((uint32_t)x & 1023u) | (((uint32_t)y & 1023u) << 10) | (((uint32_t)z & 1023u) << 20) |
           (1u << 30);
}

typedef struct DrawList {
    DrawVertex *v; /* triangle list, 3 vertices per triangle, in draw order */
    uint32_t count, cap;
    uint32_t polys;
} DrawList;

/* Maps a texture file name ("armco_s.mip") to a renderer texture id (0 = none). */
typedef uint32_t (*TextureResolver)(void *user, const char *mip_name);

/* Per-frame changes to an XFORM node, as the game animates car parts (wheels, hubs): replace
 * some of its six parameters (tx, ty, tz, rot z, rot y, rot x) and/or draw another object's
 * root instead of the node's child (the game hangs the current tyre model under each wheel). */
typedef struct NodeOverride {
    const Obj3D *obj; /* object whose PRIM holds the node */
    uint32_t node;
    uint32_t mask;    /* bit k set: param[k] replaces parameter k */
    float param[6];
    const Obj3D *child;
} NodeOverride;

typedef struct DrawContext {
    Library *lib;
    TextureResolver resolve_texture;
    void *resolve_user;
    Vec3 camera;      /* world space */
    float time;       /* seconds, drives animated switches */
    float lod_scale;  /* multiplies distances for LOD switches (1 = original) */
    Vec3 light_dir;   /* world space, normalised, towards the light */
    bool unlit;       /* no per-vertex lighting from normals: base colours for the renderer's
                         own lighting (normals are emitted either way) */
    uint32_t vars[1024];
    DrawList *hidden; /* if set, parts the camera-side plane tests skip (P3_BSP_*: faces
                         turned away from the camera) go here instead of being dropped:
                         invisible, but needed whole for ray-traced shadows */
    const NodeOverride *overrides;
    int noverrides;
} DrawContext;

void drawlist_reset(DrawList *dl);
void drawlist_free(DrawList *dl);
/* Append src's triangles to dst. */
void drawlist_append(DrawList *dst, const DrawList *src);

/* Draw `obj` placed with `xf` (object -> world). */
void obj_draw(DrawContext *ctx, DrawList *out, const Obj3D *obj, const Xform *xf);
/* Draw starting at a specific PRIM node (e.g. a HAND entry point). */
void obj_draw_node(DrawContext *ctx, DrawList *out, const Obj3D *obj, const Xform *xf,
                   uint32_t node);

#endif
