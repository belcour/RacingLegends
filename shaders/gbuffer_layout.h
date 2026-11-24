/* G-buffer layout, shared by the renderer (C) and the shaders (GLSL).
 *
 *   GBUFFER_TARGET(index, NAME, GLSL storage image format, VkFormat)
 *
 * Each line becomes one image (created by src/render/vkr.c, bound in shaders as
 * `gbuf_<NAME>`). To change what the G-buffer holds: edit this list, then the packing and
 * unpacking in shaders/gbuffer.glsl (gbuffer_store / gbuffer_load) and, if needed, the
 * GSurface struct there. Indices must be consecutive from 0. Formats must support storage
 * images (rgba8, rgba16f, rgba32f, r32f, r32ui, ... are always available). */
GBUFFER_TARGET(0, ALBEDO,   rgba8,   VK_FORMAT_R8G8B8A8_UNORM)      /* base colour, alpha */
GBUFFER_TARGET(1, NORMAL,   rgba16f, VK_FORMAT_R16G16B16A16_SFLOAT) /* world normal, shading model */
GBUFFER_TARGET(2, MATERIAL, rgba8,   VK_FORMAT_R8G8B8A8_UNORM)      /* roughness, metallic, ao, specular */
GBUFFER_TARGET(3, EMISSIVE, rgba16f, VK_FORMAT_R16G16B16A16_SFLOAT) /* emitted radiance */
