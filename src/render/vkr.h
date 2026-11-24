#ifndef GPL_RENDER_VKR_H
#define GPL_RENDER_VKR_H

/* Vulkan renderer for the game's polygon stream (scene/objdraw DrawVertex triangles).
 *
 * Frame: visibility buffer (triangle ids + depth, opaque and alpha-tested polygons) ->
 * G-buffer resolve (compute; layout in shaders/gbuffer_layout.h, packing in
 * shaders/gbuffer.glsl) -> deferred shading (compute, HDR) -> forward pass for translucent
 * polygons -> composite to the swapchain -> 2D overlay. */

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
    bool reverse_z;            /* depth 1 = near, 0 = far (use a reversed projection) */
    float order_bias;          /* per vertex after the background: depth *= 1 + bias * order,
                                  so coplanar polygons resolve in submission (painter's) order */
    uint32_t overlay_start;    /* vertices from here on: 2D overlay in NDC (no depth, no fog);
                                  0 = none */
    uint32_t hidden_start;     /* vertices from here up to the overlay: ray tracing only (parts
                                  the camera doesn't see: DrawContext.hidden), not drawn;
                                  0 = none */
    const char *capture_path;  /* if set, save this frame as PNG */
    /* deferred shading */
    int debug_view;            /* 0 final, 1 albedo, 2 normal, 3 material, 4 depth,
                                  5 triangle ids, 6 shading model, 7 lighting on grey */
    bool lighting;             /* light the surfaces (Lambertian, sun + sky, ray-traced
                                  shadows when the device supports ray queries); the
                                  original look otherwise. Draw lists should then come from
                                  objdraw with DrawContext.unlit set. */
    Vec3 sun_dir;              /* towards the sun; zero = default */
    float sun_color[3];        /* radiance; all zero = default */
    float ambient[3];
    /* procedural sky (replaces the sky/horizon objects; fog then takes the sky's horizon
     * colour) */
    bool procedural_sky;
    float sky_exposure;        /* 0 = default */
    float cloud_cover;         /* 0 clear .. 1 overcast */
    float time;                /* seconds, moves the clouds */
    float ground_albedo[3];    /* ground beyond the track; all zero = default (grass) */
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
