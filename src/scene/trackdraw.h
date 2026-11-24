#ifndef GPL_SCENE_TRACKDRAW_H
#define GPL_SCENE_TRACKDRAW_H

/* Track drawing with the original's section/LOD selection (scene renderer 0x487620,
 * 0x485960, 0x485ff0): only the sections around the camera are drawn, each at one level of
 * detail chosen from its distance along the track, far sections first. Drawing the whole
 * <track>.3do instead emits every level of detail on top of each other. */

#include <stdbool.h>
#include <stdint.h>

#include "objdraw.h"

typedef struct TrackView {
    int32_t cam_dlong;    /* camera position along the track, track units (1/500 inch) */
    int32_t track_length; /* track units */
    float look_angle;     /* camera heading relative to the track direction, radians */
} TrackView;

/* True when `obj` has the section structure of a track (root = {sections, distance table}). */
bool track_is_sectioned(const Obj3D *obj);

/* Emit the visible sections of the track. */
void track_draw(DrawContext *ctx, DrawList *out, const Obj3D *obj, const TrackView *view);

#endif
