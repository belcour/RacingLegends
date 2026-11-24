#version 460
#ifdef USE_RT
#extension GL_EXT_ray_query : require
#endif
/* Forward pass: translucent triangles over the shaded scene (mode 0), and the 2D overlay on the
 * final image (mode 1). Colour = vertex colour x texture (GL_MODULATE, as the original). */
#include "common.glsl"
#include "sky.glsl"
#include "raytrace.glsl"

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
    vec3 ng = cross(dFdx(v_world), dFdy(v_world));
    if (pc.mode == 0u && frame.options.w != 0u && imageLoad(vis_image, ivec2(gl_FragCoord.xy)).x > v_tri + 1u)
        discard; /* painter's order: an opaque polygon submitted later covers this one */
    if (pc.mode == 0u && !is_translucent(v_color.a, v_tex) && c.a >= OPAQUE_ALPHA)
        discard; /* already in the visibility buffer */
    if (c.a < 1.0 / 255.0)
        discard;
    if (pc.mode == 0u && frame.options.y != 0u) {
        /* lit like the deferred pass: sun with a shadow ray, sky irradiance unshadowed */
        ng = dot(ng, ng) > 0.0 ? normalize(ng) : vec3(0.0, 0.0, 1.0);
        if (dot(ng, frame.camera.xyz - v_world) < 0.0)
            ng = -ng;
        vec3 o = v_world + ng * (2e-3 + 2e-5 * v_dist);
        /* one direction in the sun disc (importance-sampled): soft shadows as in the
         * deferred pass */
        vec3 l = sample_sun(random3(uvec2(gl_FragCoord.xy), frame.rt.x, 3u).xy);
        float nl = max(dot(ng, l), 0.0);
        vec3 e = vec3(0.0);
        float pl = sun_pdf(l);
        if (nl > 0.0 && pl > 0.0)
            e = sun_radiance(l, 0.0) * nl / pl * visibility(o, l, 1e6, v_tri);
        e += mix(sky_state.irradiance_down.rgb, sky_state.irradiance_up.rgb, 0.5 + 0.5 * ng.z);
        c.rgb = sky_to_display(srgb_to_linear(c.rgb) / SKY_PI * e);
    }
    if (pc.mode == 0u)
    {
        vec3 fog = frame.fog_color.rgb;
        if (sky_enabled())
            fog = sky_fog_color(normalize(v_world - frame.camera.xyz));
        c.rgb = mix(c.rgb, fog, fog_factor(v_dist));
    }
    out_color = c;
}
