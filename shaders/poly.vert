#version 450

layout(location = 0) in vec3 in_pos;
layout(location = 1) in vec2 in_uv;
layout(location = 2) in vec4 in_color;
layout(location = 3) in uint in_tex;

layout(push_constant) uniform Push {
    mat4 viewproj;
    vec4 camera_pos;  /* xyz camera, w unused */
    vec4 fog_color;   /* rgb colour, a = enabled */
    vec4 fog_params;  /* x start, y end */
} pc;

layout(location = 0) out vec2 v_uv;
layout(location = 1) out vec4 v_color;
layout(location = 2) flat out uint v_tex;
layout(location = 3) out float v_dist;

void main()
{
    gl_Position = pc.viewproj * vec4(in_pos, 1.0);
    v_uv = in_uv;
    v_color = in_color;
    v_tex = in_tex;
    v_dist = distance(in_pos, pc.camera_pos.xyz);
}
