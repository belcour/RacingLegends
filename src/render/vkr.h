#ifndef GPL_RENDER_VKR_H
#define GPL_RENDER_VKR_H

/* Vulkan renderer: draws the game's polygon stream (scene/objdraw DrawVertex triangles) in
 * submission order with one bindless draw per frame. */

#include <stdint.h>
#include <stdbool.h>
#include <SDL3/SDL.h>

#include "../core/vecmath.h"
#include "../scene/objdraw.h"

typedef struct Vkr Vkr;

typedef struct VkrFrame {
    Mat4 viewproj;
    Vec3 camera;
    float clear[3];
    bool depth_test;  /* false = pure painter's order, like the original rasterizers */
    bool fog;
    float fog_color[3];
    float fog_start, fog_end;
    uint32_t background_count; /* leading vertices drawn without depth (sky, horizon) */
    uint32_t painter_count;    /* next vertices: painter's order, depth written but not tested
                                  (track: coplanar decals need the original's draw order) */
    const char *capture_path;  /* if set, save this frame as PNG */
} VkrFrame;

Vkr *vkr_create(SDL_Window *window, bool validation);
void vkr_destroy(Vkr *r);

/* Upload a texture with `levels` mip levels (each half the previous size, RGBA8).
 * Returns a texture id >= 1, or 0 on failure. Id 0 is a white texture. */
uint32_t vkr_texture_create(Vkr *r, uint32_t width, uint32_t height, uint32_t levels,
                            const uint8_t *const *rgba_levels);

bool vkr_draw(Vkr *r, const VkrFrame *frame, const DrawVertex *verts, uint32_t count);

const char *vkr_device_name(const Vkr *r);

#endif
