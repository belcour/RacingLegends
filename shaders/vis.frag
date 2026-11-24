#version 450
/* Visibility pass: opaque fragments write their triangle index + 1 (0 = nothing). */
#include "common.glsl"

layout(location = 0) in vec2 v_uv;
layout(location = 1) in vec4 v_color;
layout(location = 2) flat in uint v_tex;
layout(location = 3) in float v_dist;
layout(location = 4) flat in uint v_tri;

layout(location = 0) out uint out_id;

void main()
{
    float a = v_color.a * texture(textures[nonuniformEXT(v_tex)], v_uv).a; /* before any discard */
    bool background = v_tri * 3u < frame.options.z;
    if (background ? a < 0.5 : is_translucent(v_color.a, v_tex) || a < OPAQUE_ALPHA)
        discard; /* transparent, or blended in the forward pass */
    out_id = v_tri + 1u;
}
