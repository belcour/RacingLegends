#version 450
/* Vertex shader for every pass that rasterises DrawVertex triangles: visibility (mode 0),
 * forward translucent (mode 0) and 2D overlay (mode 1, positions already in NDC). */
#include "common.glsl"

layout(location = 0) in vec3 in_pos;
layout(location = 1) in vec2 in_uv;
layout(location = 2) in vec4 in_color;
layout(location = 3) in uint in_tex;

layout(push_constant) uniform Push { uint mode; } pc;

layout(location = 0) out vec2 v_uv;
layout(location = 1) out vec4 v_color;
layout(location = 2) flat out uint v_tex;
layout(location = 3) out float v_dist;
layout(location = 4) flat out uint v_tri;
layout(location = 5) out vec3 v_world;

void main()
{
    v_uv = in_uv;
    v_color = in_color;
    v_tex = in_tex;
    v_world = in_pos;
    v_tri = uint(gl_VertexIndex) / 3u; /* non-indexed list: the provoking vertex names the triangle */
    if (pc.mode == 1u) {
        gl_Position = vec4(in_pos, 1.0);
        v_dist = 0.0;
        return;
    }
    gl_Position = frame.viewproj * vec4(in_pos, 1.0);
    /* later polygons slightly closer: coplanar ones resolve in submission order */
    int i = gl_VertexIndex;
    if (frame.bias.z != 0.0 && i >= int(frame.bias.x) && i < int(frame.bias.y))
        gl_Position.z *= 1.0 + frame.bias.z * float(i - int(frame.bias.x));
    v_dist = distance(in_pos, frame.camera.xyz);
}
