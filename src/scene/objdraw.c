#include "objdraw.h"
#include "../core/bytes.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NONE 0xffffffffu
#define MAX_DEPTH 200
#define MAX_POLY_VERTS 64

/* Per-object-draw vertex cache: the original transforms a vertex the first time it is used
 * (0x4cfbb0) and reuses that result for the rest of the object, so geometry such as
 * suspension arms can join vertices placed in different transform frames. */
typedef struct VertCache {
    Vec3 *pos;
    uint32_t *stamp;
    int cap;
    uint32_t gen;
} VertCache;

typedef struct Walker {
    DrawContext *ctx;
    DrawList *out;
    const Obj3D *obj;
    VertCache *vc;
    Xform xf;       /* object -> world */
    Vec3 cam;       /* camera in object space */
    uint32_t tex;   /* current texture id */
    int depth;
} Walker;

static void exec(Walker *w, uint32_t off);

static void vc_begin(VertCache *vc, int nverts)
{
    if (nverts > vc->cap) {
        vc->pos = realloc(vc->pos, sizeof(Vec3) * (size_t)nverts);
        vc->stamp = realloc(vc->stamp, sizeof(uint32_t) * (size_t)nverts);
        memset(vc->stamp + vc->cap, 0, sizeof(uint32_t) * (size_t)(nverts - vc->cap));
        vc->cap = nverts;
    }
    if (++vc->gen == 0) { /* wrapped: clear stamps */
        memset(vc->stamp, 0, sizeof(uint32_t) * (size_t)vc->cap);
        vc->gen = 1;
    }
}

static void vc_free(VertCache *vc)
{
    free(vc->pos);
    free(vc->stamp);
}

/* World position of vertex `vi`, transformed with the current frame on first use. */
static Vec3 vertex_world(Walker *w, uint32_t vi)
{
    VertCache *vc = w->vc;
    if (vc->stamp[vi] != vc->gen) {
        vc->pos[vi] = xf_apply(&w->xf, w->obj->verts[vi]);
        vc->stamp[vi] = vc->gen;
    }
    return vc->pos[vi];
}

void drawlist_reset(DrawList *dl)
{
    dl->count = 0;
    dl->polys = 0;
}

static DrawVertex *dl_alloc(DrawList *dl, uint32_t n);

void drawlist_append(DrawList *dst, const DrawList *src)
{
    if (!src->count)
        return;
    DrawVertex *v = dl_alloc(dst, src->count);
    memcpy(v, src->v, sizeof *v * src->count);
    dst->polys += src->polys;
}

void drawlist_free(DrawList *dl)
{
    free(dl->v);
    memset(dl, 0, sizeof *dl);
}

static DrawVertex *dl_alloc(DrawList *dl, uint32_t n)
{
    if (dl->count + n > dl->cap) {
        dl->cap = dl->cap ? dl->cap * 2 : 65536;
        while (dl->count + n > dl->cap)
            dl->cap *= 2;
        dl->v = realloc(dl->v, sizeof(DrawVertex) * dl->cap);
    }
    DrawVertex *v = dl->v + dl->count;
    dl->count += n;
    return v;
}

static inline uint32_t W(const Walker *w, uint32_t off, int i)
{
    return rd_u32(w->obj->prim + off + 4u * (uint32_t)i);
}

static inline float WF(const Walker *w, uint32_t off, int i)
{
    return rd_f32(w->obj->prim + off + 4u * (uint32_t)i);
}

static bool valid_child(const Walker *w, uint32_t off)
{
    if (off == NONE || off + 4 > w->obj->prim_size)
        return false;
    uint32_t op = W(w, off, 0);
    return (int32_t)op >= 0 && (op & 0xff) != P3_END;
}

static void child(Walker *w, uint32_t off)
{
    if (valid_child(w, off))
        exec(w, off);
}

/* A branch the camera-side tests skip (faces turned away from the camera). Drawn into
 * DrawContext.hidden when the caller wants it (ray tracing needs the whole shape). */
static void hidden_child(Walker *w, uint32_t off)
{
    if (!w->ctx->hidden)
        return;
    DrawList *save = w->out;
    w->out = w->ctx->hidden;
    child(w, off);
    w->out = save;
}

/* Plane test of the original (0x4c7880): true when the camera is on the plane's front side. */
static bool camera_in_front(const Walker *w, uint32_t plane)
{
    if (plane >= (uint32_t)w->obj->nplanes)
        return true;
    const float *p = w->obj->planes[plane];
    return p[0] * w->cam.x + p[1] * w->cam.y + p[2] * w->cam.z + p[3] >= 0.0f;
}

/* PRIM colours are stored as 0xAARRGGBB (B,G,R,A bytes); output is RGBA8 (R in low byte). */
static inline uint32_t bgra_to_rgba(uint32_t c)
{
    return (c & 0xff00ff00u) | ((c >> 16) & 0xffu) | ((c & 0xffu) << 16);
}

static inline uint32_t modulate(uint32_t a, uint32_t b)
{
    uint32_t o = 0;
    for (int s = 0; s < 32; s += 8) {
        uint32_t x = (a >> s) & 0xff, y = (b >> s) & 0xff;
        o |= (((x * (y + 1)) >> 8) & 0xff) << s;
    }
    return o;
}

/* Palette colour for polygons without a literal colour (flag 0x800 clear).
 * TODO: use the game's colormap once its source is identified. */
static uint32_t palette_color(uint8_t index)
{
    uint8_t g = (uint8_t)(64 + index / 2);
    return 0xff000000u | ((uint32_t)g << 16) | ((uint32_t)g << 8) | g;
}

static uint32_t light_normal(const Walker *w, uint32_t nidx)
{
    if (nidx >= (uint32_t)w->obj->nnorms)
        return 0xffffffffu;
    Vec3 n = v3_norm(xf_rotate(&w->xf, w->obj->norms[nidx]));
    float d = v3_dot(n, w->ctx->light_dir);
    float i = 0.55f + 0.45f * (d > 0 ? d : 0);
    uint32_t c = (uint32_t)(i * 255.0f);
    return 0xff000000u | (c << 16) | (c << 8) | c;
}

/* Emit a polygon with per-vertex data; layout pointers may be NULL. */
static void emit_poly(Walker *w, uint32_t color, int n, const uint8_t *uvs, const uint8_t *idx,
                      const uint8_t *norms, const uint8_t *rgba, bool textured)
{
    if (n < 3 || n > MAX_POLY_VERTS)
        return;
    DrawVertex pv[MAX_POLY_VERTS];
    uint32_t base = bgra_to_rgba(color);
    for (int i = 0; i < n; i++) {
        uint32_t vi = rd_u32(idx + 4 * i);
        if (vi >= (uint32_t)w->obj->nverts)
            return;
        Vec3 p = vertex_world(w, vi);
        DrawVertex *d = &pv[i];
        d->pos[0] = p.x;
        d->pos[1] = p.y;
        d->pos[2] = p.z;
        d->uv[0] = uvs ? rd_f32(uvs + 8 * i) : 0.0f;
        d->uv[1] = uvs ? rd_f32(uvs + 8 * i + 4) : 0.0f;
        uint32_t c = base;
        d->normal = 0;
        if (norms) {
            uint32_t ni = rd_u32(norms + 4 * i);
            if (ni < (uint32_t)w->obj->nnorms)
                d->normal = drawvertex_pack_normal(v3_norm(xf_rotate(&w->xf, w->obj->norms[ni])));
            if (!w->ctx->unlit)
                c = modulate(c, light_normal(w, ni));
        }
        if (rgba)
            c = modulate(c, bgra_to_rgba(rd_u32(rgba + 4 * i)));
        d->color = c;
        d->tex = textured ? w->tex : 0;
    }
    DrawVertex *o = dl_alloc(w->out, (uint32_t)(n - 2) * 3);
    for (int i = 1; i + 1 < n; i++) {
        *o++ = pv[0];
        *o++ = pv[i];
        *o++ = pv[i + 1];
    }
    w->out->polys++;
}

static uint32_t poly_color(const Walker *w, uint32_t off, int color_word)
{
    if (W(w, off, 0) & 0x800)
        return W(w, off, color_word);
    return palette_color((uint8_t)(W(w, off, color_word) >> 24));
}

static void draw_polygon(Walker *w, uint32_t off, int op)
{
    const uint8_t *p = w->obj->prim + off;
    if (op <= P3_LIT_GOURAUD) {
        /* {op, colour, n, idx[n], [norm[n]], [rgba[n]]} */
        uint32_t color = poly_color(w, off, 1);
        int n = (int)W(w, off, 2);
        const uint8_t *idx = p + 12;
        const uint8_t *norms = (op == P3_LIT || op == P3_LIT_GOURAUD) ? idx + 4 * n : NULL;
        const uint8_t *rgba = op == P3_GOURAUD ? idx + 4 * n
                            : op == P3_LIT_GOURAUD ? idx + 8 * n : NULL;
        emit_poly(w, color, n, NULL, idx, norms, rgba, false);
    } else {
        /* {op, ?, colour, n, uv[n], idx[n], [norm[n]], [rgba[n]]} */
        uint32_t color = poly_color(w, off, 2);
        int n = (int)W(w, off, 3);
        const uint8_t *uvs = p + 16;
        const uint8_t *idx = uvs + 8 * n;
        const uint8_t *norms = (op == P3_TEX_LIT || op == P3_TEX_LIT_GOURAUD) ? idx + 4 * n : NULL;
        const uint8_t *rgba = op == P3_TEX_GOURAUD ? idx + 4 * n
                            : op == P3_TEX_LIT_GOURAUD ? idx + 8 * n : NULL;
        emit_poly(w, color, n, uvs, idx, norms, rgba, true);
    }
}

/* Transform opcodes (0x4c69a0): the game right-multiplies its camera matrix by
 * T(t) * Rz(a) * Ry(b) * Rx(c) (standard right-handed rotations; the original code applies
 * each as a rotation by -angle of the negated parameter). */
static Xform make_xform(float tx, float ty, float tz, float a, float b, float c)
{
    float ca = cosf(a), sa = sinf(a);
    float cb = cosf(b), sb = sinf(b);
    float cc = cosf(c), sc = sinf(c);
    Xform rz = {{{ca, -sa, 0}, {sa, ca, 0}, {0, 0, 1}}, {0, 0, 0}};
    Xform ry = {{{cb, 0, sb}, {0, 1, 0}, {-sb, 0, cb}}, {0, 0, 0}};
    Xform rx = {{{1, 0, 0}, {0, cc, -sc}, {0, sc, cc}}, {0, 0, 0}};
    Xform t = xf_mul(&rz, &ry);
    Xform r = xf_mul(&t, &rx);
    r.t = v3(tx, ty, tz);
    return r;
}

static void exec_xform(Walker *w, uint32_t off)
{
    float p[6];
    for (int k = 0; k < 6; k++)
        p[k] = WF(w, off, 1 + k);
    const NodeOverride *ov = NULL;
    for (int i = 0; i < w->ctx->noverrides; i++)
        if (w->ctx->overrides[i].obj == w->obj && w->ctx->overrides[i].node == off)
            ov = &w->ctx->overrides[i];
    if (ov)
        for (int k = 0; k < 6; k++)
            if (ov->mask & (1u << k))
                p[k] = ov->param[k];
    Xform local = make_xform(p[0], p[1], p[2], p[3], p[4], p[5]);
    Walker sub = *w;
    sub.xf = xf_mul(&w->xf, &local);
    sub.cam = xf_apply_inv(&local, w->cam);
    if (ov && ov->child) {
        VertCache vc = {0};
        vc_begin(&vc, ov->child->nverts);
        sub.obj = ov->child;
        sub.vc = &vc;
        exec(&sub, ov->child->root);
        vc_free(&vc);
        return;
    }
    child(&sub, W(w, off, 8));
}

static void exec_extern(Walker *w, uint32_t off)
{
    char name[96];
    snprintf(name, sizeof name, "%s.3do", obj3d_str(w->obj, W(w, off, 1)));
    const Obj3D *o = lib_object(w->ctx->lib, name);
    if (!o)
        return;
    VertCache vc = {0};
    vc_begin(&vc, o->nverts);
    Walker sub = *w;
    sub.obj = o;
    sub.vc = &vc;
    sub.tex = 0;
    exec(&sub, o->root);
    vc_free(&vc);
}

static void exec_material(Walker *w, uint32_t off)
{
    uint32_t flags = W(w, off, 2);
    uint32_t saved = w->tex;
    if ((flags & MAT_TEXTURE) && w->ctx->resolve_texture) {
        /* Single texture: STRN offset in word 3. Multi: count in word 3, offsets follow
         * (animated textures; the first frame is used for now). */
        uint32_t name_off = (flags & MAT_MULTI) ? W(w, off, 4) : W(w, off, 3);
        char name[96];
        snprintf(name, sizeof name, "%s.mip", obj3d_str(w->obj, name_off));
        w->tex = w->ctx->resolve_texture(w->ctx->resolve_user, name);
    } else if (flags & MAT_SLOT) {
        w->tex = 0; /* per-car dynamic texture slot: not bound yet */
    }
    child(w, W(w, off, 1));
    w->tex = saved;
}

typedef struct CellEntry {
    float dist2;
    uint32_t child;
} CellEntry;

static int cmp_far_first(const void *a, const void *b)
{
    float da = ((const CellEntry *)a)->dist2, db = ((const CellEntry *)b)->dist2;
    return (da < db) - (da > db);
}

static void exec_cell(Walker *w, uint32_t off)
{
    child(w, W(w, off, 10));
    uint32_t n = W(w, off, 15);
    if (n == 0 || n > 4096)
        return;
    CellEntry *e = malloc(sizeof *e * n);
    for (uint32_t i = 0; i < n; i++) {
        uint32_t base = 16 + 4 * i;
        Vec3 c = v3(WF(w, off, (int)base), WF(w, off, (int)base + 1), WF(w, off, (int)base + 2));
        Vec3 d = v3_sub(c, w->cam);
        e[i].dist2 = v3_dot(d, d);
        e[i].child = W(w, off, (int)base + 3);
    }
    qsort(e, n, sizeof *e, cmp_far_first);
    for (uint32_t i = 0; i < n; i++)
        child(w, e[i].child);
    free(e);
}

static bool switch_compare(uint32_t kind, float value, float threshold)
{
    switch (kind) {
    case 1: return value <= threshold;
    case 2: return value >= threshold;
    case 3: return value == threshold;
    case 4: return value != 0.0f && threshold != 0.0f;
    default: return false;
    }
}

static void exec_switch(Walker *w, uint32_t off)
{
    uint32_t src = W(w, off, 1), arg = W(w, off, 2), cmp = W(w, off, 3), n = W(w, off, 4);
    float value = 0.0f;
    switch (src) {
    case 0: { /* distance to a reference vertex */
        if (arg < (uint32_t)w->obj->nverts) {
            Vec3 d = v3_sub(w->obj->verts[arg], w->cam);
            value = sqrtf(v3_dot(d, d)) * w->ctx->lod_scale;
        }
        break;
    }
    case 3: /* animation: background task ticks / arg (60 Hz approximation) */
        value = arg ? (float)((int)(w->ctx->time * 60.0f) / (int)arg) : 0.0f;
        break;
    case 4:
        value = (float)w->ctx->vars[arg & 0x3ff];
        break;
    default:
        value = (float)src;
        break;
    }
    if (n == 0)
        return;
    if (cmp == 5) {
        uint32_t i = (uint32_t)(int)value % n;
        child(w, W(w, off, 5 + 2 * (int)i + 1));
        return;
    }
    for (uint32_t i = 0; i < n; i++) {
        float thr = WF(w, off, 5 + 2 * (int)i);
        if (switch_compare(cmp, value, thr)) {
            child(w, W(w, off, 5 + 2 * (int)i + 1));
            return;
        }
    }
}

static void exec(Walker *w, uint32_t off)
{
    if (++w->depth > MAX_DEPTH) {
        w->depth--;
        return;
    }
    int op = (int)(W(w, off, 0) & 0xff);
    switch (op) {
    case P3_LIST: {
        uint32_t n = W(w, off, 1);
        for (uint32_t i = 0; i < n; i++)
            child(w, W(w, off, 2 + (int)i));
        break;
    }
    case P3_MATERIAL:
        exec_material(w, off);
        break;
    case P3_BSP_FRONT:
        if (camera_in_front(w, W(w, off, 1)))
            child(w, W(w, off, 2));
        else
            hidden_child(w, W(w, off, 2));
        break;
    case P3_BSP_2: {
        bool front = camera_in_front(w, W(w, off, 1));
        child(w, W(w, off, front ? 2 : 3));
        hidden_child(w, W(w, off, front ? 3 : 2));
        break;
    }
    case P3_BSP_3:
        if (!camera_in_front(w, W(w, off, 1))) {
            child(w, W(w, off, 2)); child(w, W(w, off, 4)); child(w, W(w, off, 5));
            hidden_child(w, W(w, off, 3));
        } else {
            child(w, W(w, off, 5)); child(w, W(w, off, 3)); child(w, W(w, off, 2));
            hidden_child(w, W(w, off, 4));
        }
        break;
    case P3_BSP_3B:
        if (!camera_in_front(w, W(w, off, 1))) {
            child(w, W(w, off, 2)); child(w, W(w, off, 4));
            hidden_child(w, W(w, off, 3));
        } else {
            child(w, W(w, off, 4)); child(w, W(w, off, 3)); child(w, W(w, off, 2));
        }
        break;
    case P3_BSP_3C:
        if (!camera_in_front(w, W(w, off, 1))) {
            child(w, W(w, off, 2)); child(w, W(w, off, 3)); child(w, W(w, off, 4));
        } else {
            child(w, W(w, off, 4)); child(w, W(w, off, 3)); child(w, W(w, off, 2));
        }
        break;
    case P3_BSP_ORDER:
        if (!camera_in_front(w, W(w, off, 1))) {
            child(w, W(w, off, 2)); child(w, W(w, off, 3));
        } else {
            child(w, W(w, off, 3)); child(w, W(w, off, 2));
        }
        break;
    case P3_JUMP:
        child(w, W(w, off, 1));
        break;
    case P3_XFORM:
    case P3_XFORM13:
    case P3_XFORM16:
        exec_xform(w, off);
        break;
    case P3_EXTERN:
        exec_extern(w, off);
        break;
    case P3_CELL:
        exec_cell(w, off);
        break;
    case P3_SWITCH:
        exec_switch(w, off);
        break;
    case P3_SETVAR:
        w->ctx->vars[W(w, off, 1) & 0x3ff] = W(w, off, 2);
        break;
    case P3_PRELIGHT: { /* {op, n, idx[n]}: transform these vertices in the current frame */
        uint32_t n = W(w, off, 1);
        for (uint32_t i = 0; i < n; i++) {
            uint32_t vi = W(w, off, 2 + (int)i);
            if (vi < (uint32_t)w->obj->nverts)
                vertex_world(w, vi);
        }
        break;
    }
    case P3_SPHERE:
        child(w, W(w, off, 3));
        break;
    case P3_BBOX:
        child(w, W(w, off, 9));
        break;
    case P3_FLAT: case P3_GOURAUD: case P3_LIT: case P3_LIT_GOURAUD:
    case P3_TEX: case P3_TEX_GOURAUD: case P3_TEX_LIT: case P3_TEX_LIT_GOURAUD:
        draw_polygon(w, off, op);
        break;
    default: /* NOP, DATA, LINE, SPRITE: not drawn yet */
        break;
    }
    w->depth--;
}

void obj_draw_node(DrawContext *ctx, DrawList *out, const Obj3D *obj, const Xform *xf,
                   uint32_t node)
{
    VertCache vc = {0};
    vc_begin(&vc, obj->nverts);
    Walker w = {0};
    w.ctx = ctx;
    w.out = out;
    w.obj = obj;
    w.vc = &vc;
    w.xf = *xf;
    w.cam = xf_apply_inv(xf, ctx->camera);
    if (valid_child(&w, node))
        exec(&w, node);
    vc_free(&vc);
}

void obj_draw(DrawContext *ctx, DrawList *out, const Obj3D *obj, const Xform *xf)
{
    obj_draw_node(ctx, out, obj, xf, obj->root);
}
