#version 450
#extension GL_EXT_nonuniform_qualifier : require

layout(set = 0, binding = 0) uniform sampler2D textures[];

layout(push_constant) uniform Push {
    mat4 viewproj;
    vec4 camera_pos;
    vec4 fog_color;
    vec4 fog_params;
    vec4 bias;
} pc;

layout(location = 0) in vec2 v_uv;
layout(location = 1) in vec4 v_color;
layout(location = 2) flat in uint v_tex;
layout(location = 3) in float v_dist;

layout(location = 0) out vec4 out_color;

void main()
{
    /* GL_MODULATE, as in the reference OpenGL rasterizer. */
    vec4 c = v_color * texture(textures[nonuniformEXT(v_tex)], v_uv);
    if (c.a < 1.0 / 255.0)
        discard;
    if (pc.fog_color.a > 0.0) {
        float f = clamp((v_dist - pc.fog_params.x) / (pc.fog_params.y - pc.fog_params.x), 0.0, 1.0);
        c.rgb = mix(c.rgb, pc.fog_color.rgb, f);
    }
    out_color = c;
}
