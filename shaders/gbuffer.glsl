/* G-buffer: the surface description written by the resolve pass and read by the shading pass.
 * The images come from gbuffer_layout.h; only the packing below knows how GSurface maps onto
 * them, so changing the G-buffer means editing gbuffer_layout.h and these two functions. */

#define GBUFFER_TARGET(i, name, fmt, vk) layout(set = 1, binding = GBUFFER_BINDING_BASE + i, fmt) uniform image2D gbuf_##name;
#include "gbuffer_layout.h"
#undef GBUFFER_TARGET

/* shading models */
const uint SHADING_EMPTY = 0u;      /* nothing drawn: clear colour */
const uint SHADING_UNLIT = 1u;      /* colour used as is (the original art, lighting baked in) */
const uint SHADING_PBR = 2u;        /* metallic/roughness, lit by the deferred pass */
const uint SHADING_BACKGROUND = 3u; /* sky / horizon: unlit, at infinity */

struct GSurface {
    vec3 albedo;
    float alpha;
    vec3 normal;     /* world space, unit */
    uint shading;
    float roughness;
    float metallic;
    float ao;
    float specular;  /* dielectric reflectance scale (0.5 = F0 0.04) */
    vec3 emissive;
};

void gbuffer_store(ivec2 p, GSurface s)
{
    imageStore(gbuf_ALBEDO, p, vec4(s.albedo, s.alpha));
    imageStore(gbuf_NORMAL, p, vec4(s.normal, float(s.shading)));
    imageStore(gbuf_MATERIAL, p, vec4(s.roughness, s.metallic, s.ao, s.specular));
    imageStore(gbuf_EMISSIVE, p, vec4(s.emissive, 0.0));
}

GSurface gbuffer_load(ivec2 p)
{
    vec4 a = imageLoad(gbuf_ALBEDO, p);
    vec4 n = imageLoad(gbuf_NORMAL, p);
    vec4 m = imageLoad(gbuf_MATERIAL, p);
    vec4 e = imageLoad(gbuf_EMISSIVE, p);
    GSurface s;
    s.albedo = a.rgb;
    s.alpha = a.a;
    s.normal = n.xyz;
    s.shading = uint(n.w + 0.5);
    s.roughness = m.r;
    s.metallic = m.g;
    s.ao = m.b;
    s.specular = m.a;
    s.emissive = e.rgb;
    return s;
}
