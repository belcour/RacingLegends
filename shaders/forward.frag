#version 450
/* Forward pass: translucent triangles over the shaded scene (mode 0), and the 2D overlay on the
 * final image (mode 1). Colour = vertex colour x texture (GL_MODULATE, as the original). */
#include "common.glsl"
#include "sky.glsl"

layout(location = 0) in vec2 v_uv;
layout(location = 1) in vec4 v_color;
layout(location = 2) flat in uint v_tex;
layout(location = 3) in float v_dist;
layout(location = 4) flat in uint v_tri;
layout(location = 5) in vec3 v_world;

layout(push_constant) uniform Push { uint mode; } pc;
layout(set = 1, binding = 3, r32ui) uniform readonly uimage2D vis_image;

layout(location = 0) out vec4 out_color;

void main()
{
    vec4 c = v_color * texture(textures[nonuniformEXT(v_tex)], v_uv); /* before any discard */
    if (pc.mode == 0u && frame.options.w != 0u && imageLoad(vis_image, ivec2(gl_FragCoord.xy)).x > v_tri + 1u)
        discard; /* painter's order: an opaque polygon submitted later covers this one */
    if (pc.mode == 0u && !is_translucent(v_color.a, v_tex) && c.a >= OPAQUE_ALPHA)
        discard; /* already in the visibility buffer */
    if (c.a < 1.0 / 255.0)
        discard;
    if (pc.mode == 0u)
    {
        vec3 fog = frame.fog_color.rgb;
        if (sky_enabled())
            fog = sky_fog_color(normalize(v_world - frame.camera.xyz));
        c.rgb = mix(c.rgb, fog, fog_factor(v_dist));
    }
    out_color = c;
}
