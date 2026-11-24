/* Resources shared by all renderer shaders (descriptor set layout in src/render/vkr.c). */
#extension GL_EXT_nonuniform_qualifier : require

/* set 0: bindless textures (id 0 = white) */
layout(set = 0, binding = 0) uniform sampler2D textures[];

/* set 1: per frame */
layout(set = 1, binding = 0, std430) readonly buffer Vertices { uint vdata[]; }; /* DrawVertex[] */
layout(set = 1, binding = 1, std430) readonly buffer TexFlags { uint texflags[]; };
layout(set = 1, binding = 2) uniform Frame {
    mat4 viewproj;
    mat4 inv_viewproj;
    vec4 camera;      /* xyz camera, w = 1 for reversed depth (clear 0) */
    vec4 fog_color;   /* rgb, a = enabled */
    vec4 fog_params;  /* x start, y end */
    vec4 clear_color;
    vec4 screen;      /* width, height, 1/width, 1/height */
    vec4 sun_dir;     /* towards the sun (world, normalised) */
    vec4 sun_color;   /* radiance */
    vec4 ambient;     /* sky/ambient radiance */
    uvec4 options;    /* x debug view, y lighting on, z background vertex count, w painter's order */
    vec4 bias;        /* x first biased vertex, y end, z per-vertex depth scale */
    vec4 sky;         /* x procedural sky on, y exposure, z cloud cover 0..1, w time (s) */
    vec4 ground_albedo; /* rgb: the ground beyond the track, seen in the procedural sky */
    uvec4 rt;         /* x frame counter (random seeds), y TLAS valid, z first triangle in it */
} frame;

#define GBUFFER_BINDING_BASE 12

/* texture flags (vkr_texture_create) */
const uint TEX_CUTOUT = 1u;      /* alpha only 0 / 1 (informational) */
const uint TEX_TRANSLUCENT = 2u; /* soft alpha: drawn in the forward translucent pass */

struct Vertex {
    vec3 pos;
    vec2 uv;
    vec4 color;
    uint tex;
    uint normal; /* packed, see unpack_normal */
};

/* DrawVertex (scene/objdraw.h): pos[3], uv[2], color RGBA8, tex, normal: 8 dwords */
Vertex fetch_vertex(uint i)
{
    uint b = i * 8u;
    Vertex v;
    v.pos = vec3(uintBitsToFloat(vdata[b]), uintBitsToFloat(vdata[b + 1u]), uintBitsToFloat(vdata[b + 2u]));
    v.uv = vec2(uintBitsToFloat(vdata[b + 3u]), uintBitsToFloat(vdata[b + 4u]));
    v.color = unpackUnorm4x8(vdata[b + 5u]);
    v.tex = vdata[b + 6u];
    v.normal = vdata[b + 7u];
    return v;
}

bool has_normal(uint n) { return (n & (1u << 30)) != 0u; }

/* snorm 10:10:10 (drawvertex_pack_normal) */
vec3 unpack_normal(uint n)
{
    ivec3 v = ivec3(int(n << 22) >> 22, int(n << 12) >> 22, int(n << 2) >> 22);
    return normalize(vec3(v) / 511.0);
}

vec3 srgb_to_linear(vec3 c)
{
    return mix(c / 12.92, pow((c + 0.055) / 1.055, vec3(2.4)), step(vec3(0.04045), c));
}

/* PCG-based hash: uncorrelated per pixel and frame */
uvec3 pcg3d(uvec3 v)
{
    v = v * 1664525u + 1013904223u;
    v.x += v.y * v.z; v.y += v.z * v.x; v.z += v.x * v.y;
    v ^= v >> 16u;
    v.x += v.y * v.z; v.y += v.z * v.x; v.z += v.x * v.y;
    return v;
}

vec3 random3(uvec2 pixel, uint frame_index, uint stream)
{
    return vec3(pcg3d(uvec3(pixel, frame_index * 4u + stream)) >> 8) * (1.0 / 16777216.0);
}

/* Triangles that need blending go to the forward pass instead of the visibility buffer. */
bool is_translucent(float vertex_alpha, uint tex)
{
    return vertex_alpha < 0.996 || (texflags[tex] & TEX_TRANSLUCENT) != 0u;
}

/* Per fragment: opaque ones go to the visibility buffer, partly covered ones (filtered
 * cut-out edges, distant mip levels of fences) are blended in the forward pass, as the
 * original blends them. vis.frag and forward.frag sample identically, so they agree. */
const float OPAQUE_ALPHA = 0.99;

float fog_factor(float dist)
{
    if (frame.fog_color.a <= 0.0)
        return 0.0;
    return clamp((dist - frame.fog_params.x) / (frame.fog_params.y - frame.fog_params.x), 0.0, 1.0);
}
