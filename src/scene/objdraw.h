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
} DrawVertex;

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
    uint32_t vars[1024];
    const NodeOverride *overrides;
    int noverrides;
} DrawContext;

void drawlist_reset(DrawList *dl);
void drawlist_free(DrawList *dl);

/* Draw `obj` placed with `xf` (object -> world). */
void obj_draw(DrawContext *ctx, DrawList *out, const Obj3D *obj, const Xform *xf);
/* Draw starting at a specific PRIM node (e.g. a HAND entry point). */
void obj_draw_node(DrawContext *ctx, DrawList *out, const Obj3D *obj, const Xform *xf,
                   uint32_t node);

#endif
