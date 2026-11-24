/* Track section selection, after the original scene renderer (0x487620 -> 0x485960 ->
 * 0x485ff0). Track model layout:
 *
 *   root      LIST {sections, distances}
 *   sections  LIST {lookup (DATA), section[0..n-1] (LIST), extra (LIST)}
 *   section   LIST of 8: [0..3] high detail pieces, [4..5] medium detail, [6] low detail,
 *             [7] DATA {d0 start, d1, d2, d3 (piece boundaries)}; missing pieces are NOP/-1
 *   distances DATA: per 1/(n/4) of the lap, 4 draw distances (forward, backward, backward when
 *             looking sideways, forward when looking backwards), track units, drawn at half
 *
 * A section is drawn at high detail within min(distance, 117 m * 0.25) of the camera's
 * section, medium within min(distance, 312 m * 0.25), low detail up to the distance (capped at
 * half a lap); far sections first, those ahead of the camera from the far end back, the
 * camera's own section last. */
#include "trackdraw.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NONE 0xffffffffu

/* LOD distances 0x559fb8 / 0x559fbc (track units) and their scale 0x76e768. */
#define HIGH_DETAIL_DIST 2304000
#define MEDIUM_DETAIL_DIST 6144000
#define DETAIL_SCALE 0.25

static uint32_t rd(const Obj3D *o, uint32_t off, int i)
{
    uint32_t pos = off + 4u * (uint32_t)i, v;
    if (off == NONE || pos + 4 > o->prim_size)
        return NONE;
    memcpy(&v, o->prim + pos, 4);
    return v;
}

static int op_of(const Obj3D *o, uint32_t node) { return node == NONE ? -1 : (int)(rd(o, node, 0) & 0xff); }

static bool empty(const Obj3D *o, uint32_t node) { return node == NONE || op_of(o, node) == P3_NOP; }

static uint32_t sections_node(const Obj3D *o, uint32_t *distances)
{
    uint32_t root = o->root;
    if (op_of(o, root) != P3_LIST || rd(o, root, 1) != 2)
        return NONE;
    uint32_t sec = rd(o, root, 2), dist = rd(o, root, 3);
    if (op_of(o, sec) != P3_LIST || op_of(o, dist) != P3_DATA || rd(o, sec, 1) < 3)
        return NONE;
    if (distances)
        *distances = dist;
    return sec;
}

bool track_is_sectioned(const Obj3D *obj) { return sections_node(obj, NULL) != NONE; }

static uint32_t section(const Obj3D *o, uint32_t sec, int i) { return rd(o, sec, 3 + i); }
static int32_t section_data(const Obj3D *o, uint32_t s, int k) { return (int32_t)rd(o, rd(o, s, 9), 2 + k); }

/* Section index containing dlong (0x485fa0, linear search). */
static int section_of(const Obj3D *o, uint32_t sec, int count, int32_t dlong, int32_t length)
{
    dlong %= length;
    if (dlong < 0)
        dlong += length;
    int i = 0;
    while (i < count - 1 && dlong >= section_data(o, section(o, sec, i + 1), 0))
        i++;
    return i;
}

typedef struct Emit {
    DrawContext *ctx;
    DrawList *out;
    const Obj3D *obj;
    Xform id;
} Emit;

static void piece(Emit *e, uint32_t node)
{
    if (!empty(e->obj, node))
        obj_draw_node(e->ctx, e->out, e->obj, &e->id, node);
}

/* One section in a band (0x485ff0): 0 low, 1 medium, 2 high detail; `ahead` reverses the
 * piece order (the far pieces of a section ahead of the camera are its last ones). */
static void draw_section(Emit *e, uint32_t s, int band, bool ahead)
{
    const Obj3D *o = e->obj;
    uint32_t c[7];
    for (int k = 0; k < 7; k++)
        c[k] = rd(o, s, 2 + k);
    if (band == 0) {
        piece(e, c[6]);
    } else if (band == 1) {
        if (empty(o, c[5])) {
            piece(e, c[4]);
        } else if (ahead) {
            piece(e, c[5]);
            piece(e, c[4]);
        } else {
            piece(e, c[4]);
            piece(e, c[5]);
        }
    } else {
        int n = !empty(o, c[2]) ? 4 : !empty(o, c[1]) ? 2 : 1;
        for (int k = 0; k < n; k++)
            piece(e, c[ahead ? n - 1 - k : k]);
    }
}

/* The camera's section: high detail, pieces behind the camera first, then those ahead from the
 * far end, the piece the camera is in last. */
static void draw_camera_section(Emit *e, uint32_t s, int32_t dlong)
{
    const Obj3D *o = e->obj;
    uint32_t c[4];
    for (int k = 0; k < 4; k++)
        c[k] = rd(o, s, 2 + k);
    int n = !empty(o, c[2]) ? 4 : !empty(o, c[1]) ? 2 : 1;
    int cp = 0;
    if (n == 4)
        cp = dlong >= section_data(o, s, 3) ? 3 : dlong >= section_data(o, s, 2) ? 2 : dlong >= section_data(o, s, 1) ? 1 : 0;
    else if (n == 2)
        cp = dlong >= section_data(o, s, 1) ? 1 : 0;
    for (int k = 0; k < cp; k++)
        piece(e, c[k]);
    for (int k = n - 1; k > cp; k--)
        piece(e, c[k]);
    piece(e, c[cp]);
}

static int32_t min32(int32_t a, int32_t b) { return a < b ? a : b; }

void track_draw(DrawContext *ctx, DrawList *out, const Obj3D *obj, const TrackView *view)
{
    uint32_t dist;
    uint32_t sec = sections_node(obj, &dist);
    Emit e = {ctx, out, obj, xf_identity()};
    if (sec == NONE || view->track_length <= 0) {
        obj_draw(ctx, out, obj, &e.id);
        return;
    }
    int count = (int)rd(obj, sec, 1) - 2;
    int32_t length = view->track_length, cam = view->cam_dlong % length;
    if (cam < 0)
        cam += length;

    /* draw distances for this part of the lap and look direction (0x487620) */
    int entries = (int)(rd(obj, dist, 1) / 4);
    int i = (int)((double)cam * entries / length);
    if (i >= entries)
        i = entries - 1;
    double a = fabs(remainder(view->look_angle, 2.0 * M_PI));
    int32_t fwd, back;
    if (a < M_PI / 4) {
        fwd = (int32_t)rd(obj, dist, 2 + 4 * i);
        back = (int32_t)rd(obj, dist, 3 + 4 * i);
    } else if (a <= 3 * M_PI / 4) {
        fwd = (int32_t)rd(obj, dist, 2 + 4 * i);
        back = (int32_t)rd(obj, dist, 4 + 4 * i);
    } else {
        fwd = (int32_t)rd(obj, dist, 5 + 4 * i);
        back = (int32_t)rd(obj, dist, 4 + 4 * i);
    }
    fwd /= 2;
    back /= 2;
    int32_t high = (int32_t)(HIGH_DETAIL_DIST * DETAIL_SCALE), medium = (int32_t)(MEDIUM_DETAIL_DIST * DETAIL_SCALE);
    int32_t half = length / 2;
    int32_t far_f = min32(fwd, half), mid_f = min32(min32(fwd, medium), half), near_f = min32(min32(mid_f, high), half);
    int32_t far_b = min32(back, half), mid_b = min32(min32(back, medium), half), near_b = min32(min32(mid_b, high), half);

    /* section indices, unwrapped around the camera's (0x485960) */
    int c = section_of(obj, sec, count, cam, length);
    int nf = section_of(obj, sec, count, cam + near_f, length), mf = section_of(obj, sec, count, cam + mid_f, length);
    int ff = section_of(obj, sec, count, cam + far_f, length);
    int nb = section_of(obj, sec, count, cam - near_b, length), mb = section_of(obj, sec, count, cam - mid_b, length);
    int fb = section_of(obj, sec, count, cam - far_b, length);
    if (nf < c) nf += count;
    if (mf < nf) mf += count;
    if (ff < mf) ff += count;
    if (nb > c) nb -= count;
    if (mb > nb) mb -= count;
    if (fb > mb) fb -= count;

    if (getenv("GPL_TRACKDEBUG")) {
        static int n;
        if (n++ % 60 == 0)
            fprintf(stderr, "track: cam %d/%d (%.1f m) angle %.2f fwd %d back %d sections %d: c %d near %d..%d mid %d..%d far %d..%d\n",
                    cam, length, cam / 19685.039, view->look_angle, fwd, back, count, c, nb, nf, mb, mf, fb, ff);
    }
    for (int k = fb; k < c; k++) {
        int band = k < mb ? 0 : k < nb ? 1 : 2;
        draw_section(&e, section(obj, sec, (k + count) % count), band, false);
    }
    for (int k = ff; k > c; k--) {
        int band = k > mf ? 0 : k > nf ? 1 : 2;
        draw_section(&e, section(obj, sec, k % count), band, true);
    }
    draw_camera_section(&e, section(obj, sec, c), cam);
}
