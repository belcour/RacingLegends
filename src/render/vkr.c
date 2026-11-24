/* Vulkan renderer: visibility buffer -> G-buffer -> deferred shading (see vkr.h). */
#include "vkr.h"

#include <SDL3/SDL_vulkan.h>
#include <vulkan/vulkan.h>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "third_party/stb_image_write.h"

#define FRAMES_IN_FLIGHT 2
#define MAX_TEXTURES 4096
#define MAX_SWAP_IMAGES 8

#define SPV(name, file) static const uint32_t name[] =
SPV(geom_vert_spv, geom.vert)
#include "geom.vert.inc"
;
SPV(vis_frag_spv, vis.frag)
#include "vis.frag.inc"
;
SPV(forward_frag_spv, forward.frag)
#include "forward.frag.inc"
;
SPV(resolve_comp_spv, resolve.comp)
#include "resolve.comp.inc"
;
SPV(deferred_comp_spv, deferred.comp)
#include "deferred.comp.inc"
;
SPV(fullscreen_vert_spv, fullscreen.vert)
#include "fullscreen.vert.inc"
;
SPV(sky_comp_spv, sky.comp)
#include "sky.comp.inc"
;
SPV(sky_dist_comp_spv, sky_dist.comp)
#include "sky_dist.comp.inc"
;
SPV(deferred_rt_comp_spv, deferred_rt.comp)
#include "deferred_rt.comp.inc"
;
SPV(forward_rt_frag_spv, forward_rt.frag)
#include "forward_rt.frag.inc"
;
SPV(composite_frag_spv, composite.frag)
#include "composite.frag.inc"
;

/* G-buffer targets (shaders/gbuffer_layout.h) */
#define GBUFFER_TARGET(i, name, fmt, vk) +1
enum { GBUFFER_COUNT = 0
#include "gbuffer_layout.h"
};
#undef GBUFFER_TARGET
#define GBUFFER_TARGET(i, name, fmt, vk) vk,
static const VkFormat gbuffer_formats[GBUFFER_COUNT] = {
#include "gbuffer_layout.h"
};
#undef GBUFFER_TARGET

/* descriptor set 1 bindings (shaders/common.glsl) */
enum {
    B_VERTICES = 0,
    B_TEXFLAGS = 1,
    B_FRAME = 2,
    B_VIS = 3,
    B_DEPTH = 4,
    B_SCENE = 5,
    B_SCENE_TEX = 6,
    B_SKY = 7,       /* sky-view LUT, written by sky.comp */
    B_SKY_TEX = 8,   /* same, sampled */
    B_SKY_STATE = 9, /* sun transmittance, zenith radiance, irradiance (sky passes) */
    B_SKY_DIST = 10, /* sky importance sampling CDFs (sky_dist.comp) */
    B_TLAS = 11,     /* ray tracing: the frame's top-level acceleration structure */
    B_GBUFFER = 12,
    B_COUNT = B_GBUFFER + GBUFFER_COUNT
};

#define VIS_FORMAT VK_FORMAT_R32_UINT
#define SCENE_FORMAT VK_FORMAT_R16G16B16A16_SFLOAT
#define SKY_LUT_W 192 /* SKY_W/SKY_H in shaders/sky.glsl */
#define SKY_LUT_H 108
#define SKY_DIST_SIZE ((4 + SKY_LUT_H + SKY_LUT_H * SKY_LUT_W) * sizeof(float))

/* texture flags (shaders/common.glsl) */
#define TEX_CUTOUT 1u
#define TEX_TRANSLUCENT 2u

typedef struct Buffer {
    VkBuffer buf;
    VkDeviceMemory mem;
    VkDeviceSize size;
    void *mapped;
} Buffer;

typedef struct Texture {
    VkImage image;
    VkDeviceMemory mem;
    VkImageView view;
} Texture;

typedef struct FrameUBO {
    float viewproj[16];
    float inv_viewproj[16];
    float camera[4];
    float fog_color[4];
    float fog_params[4];
    float clear_color[4];
    float screen[4];
    float sun_dir[4];
    float sun_color[4];
    float ambient[4];
    uint32_t options[4];
    float bias[4];
    float sky[4];
    float ground_albedo[4];
    uint32_t rt[4];
} FrameUBO;

typedef struct Frame {
    VkCommandBuffer cmd;
    VkSemaphore acquired;
    VkFence fence;
    Buffer vbuf;
    Buffer ubo;
    VkDescriptorSet set;
    /* ray tracing: rebuilt every frame over this frame's vertex buffer */
    Buffer blas_buf, tlas_buf, scratch, instances;
    VkAccelerationStructureKHR blas, tlas;
} Frame;

struct Vkr {
    SDL_Window *window;
    VkInstance instance;
    VkDebugUtilsMessengerEXT messenger;
    VkSurfaceKHR surface;
    VkPhysicalDevice phys;
    VkPhysicalDeviceProperties props;
    VkPhysicalDeviceMemoryProperties memprops;
    VkDevice dev;
    uint32_t qfamily;
    VkQueue queue;
    VkCommandPool pool;

    VkSwapchainKHR swapchain;
    VkFormat swap_format;
    VkExtent2D extent;
    uint32_t nimages;
    VkImage images[MAX_SWAP_IMAGES];
    VkImageView views[MAX_SWAP_IMAGES];
    VkSemaphore rendered[MAX_SWAP_IMAGES];
    bool swap_dirty;

    /* render targets (swapchain size) */
    Texture depth;
    VkFormat depth_format;
    Texture vis;
    Texture scene;
    Texture gbuffer[GBUFFER_COUNT];
    Texture sky_lut;   /* fixed size, shared by the frames (ordered by barriers) */
    Buffer sky_state;
    Buffer sky_dist;
    bool sky_lut_ready;

    VkDescriptorSetLayout dsl;     /* set 0: bindless textures */
    VkDescriptorPool dpool;
    VkDescriptorSet dset;
    VkDescriptorSetLayout frame_dsl; /* set 1: per frame */
    VkDescriptorPool frame_pool;
    VkPipelineLayout layout;
    VkPipeline vis_pipeline, forward_pipeline, overlay_pipeline, composite_pipeline;
    VkPipeline resolve_pipeline, deferred_pipeline, sky_pipeline, sky_dist_pipeline;

    /* hardware ray tracing (VK_KHR_acceleration_structure + VK_KHR_ray_query) */
    bool rt;
    VkDeviceSize scratch_align;
    PFN_vkGetAccelerationStructureBuildSizesKHR get_as_build_sizes;
    PFN_vkCreateAccelerationStructureKHR create_as;
    PFN_vkDestroyAccelerationStructureKHR destroy_as;
    PFN_vkCmdBuildAccelerationStructuresKHR cmd_build_as;
    PFN_vkGetAccelerationStructureDeviceAddressKHR get_as_address;
    PFN_vkGetBufferDeviceAddress get_buffer_address;
    uint32_t frame_counter;
    VkSampler sampler;
    VkSampler point_sampler;
    VkSampler clamp_sampler;
    Buffer texflags;

    Texture textures[MAX_TEXTURES];
    uint32_t ntextures;

    Frame frames[FRAMES_IN_FLIGHT];
    uint32_t frame_index;
};

typedef struct PushConstants {
    uint32_t mode; /* geom.vert / forward.frag: 0 world, 1 overlay */
} PushConstants;

#define VK_CHECK(x)                                                              \
    do {                                                                         \
        VkResult r_ = (x);                                                       \
        if (r_ != VK_SUCCESS) {                                                  \
            fprintf(stderr, "vulkan: %s failed (%d) at %s:%d\n", #x, r_, __FILE__, \
                    __LINE__);                                                   \
            return false;                                                        \
        }                                                                        \
    } while (0)

static VKAPI_ATTR VkBool32 VKAPI_CALL debug_cb(VkDebugUtilsMessageSeverityFlagBitsEXT sev,
                                               VkDebugUtilsMessageTypeFlagsEXT type,
                                               const VkDebugUtilsMessengerCallbackDataEXT *d,
                                               void *user)
{
    if (sev >= VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT)
        fprintf(stderr, "vulkan: %s\n", d->pMessage);
    return VK_FALSE;
}

static uint32_t find_memory(Vkr *r, uint32_t type_bits, VkMemoryPropertyFlags want)
{
    for (uint32_t i = 0; i < r->memprops.memoryTypeCount; i++)
        if ((type_bits & (1u << i)) && (r->memprops.memoryTypes[i].propertyFlags & want) == want)
            return i;
    return UINT32_MAX;
}

/* host_visible: mapped, coherent; otherwise device local. Buffers with
 * SHADER_DEVICE_ADDRESS usage get device-address memory. */
static bool buffer_create_ex(Vkr *r, Buffer *b, VkDeviceSize size, VkBufferUsageFlags usage,
                             bool host_visible)
{
    memset(b, 0, sizeof *b);
    VkBufferCreateInfo bi = {.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO,
                             .size = size, .usage = usage,
                             .sharingMode = VK_SHARING_MODE_EXCLUSIVE};
    VK_CHECK(vkCreateBuffer(r->dev, &bi, NULL, &b->buf));
    VkMemoryRequirements req;
    vkGetBufferMemoryRequirements(r->dev, b->buf, &req);
    VkMemoryAllocateFlagsInfo fi = {.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_FLAGS_INFO,
                                    .flags = VK_MEMORY_ALLOCATE_DEVICE_ADDRESS_BIT};
    VkMemoryAllocateInfo ai = {.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
                               .pNext = (usage & VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT) ? &fi : NULL,
                               .allocationSize = req.size,
                               .memoryTypeIndex = find_memory(r, req.memoryTypeBits,
                                   host_visible ? VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                                                      VK_MEMORY_PROPERTY_HOST_COHERENT_BIT
                                                : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)};
    VK_CHECK(vkAllocateMemory(r->dev, &ai, NULL, &b->mem));
    VK_CHECK(vkBindBufferMemory(r->dev, b->buf, b->mem, 0));
    if (host_visible)
        VK_CHECK(vkMapMemory(r->dev, b->mem, 0, size, 0, &b->mapped));
    b->size = size;
    return true;
}

static bool buffer_create(Vkr *r, Buffer *b, VkDeviceSize size, VkBufferUsageFlags usage)
{
    return buffer_create_ex(r, b, size, usage, true);
}

static VkDeviceAddress buffer_address(Vkr *r, const Buffer *b)
{
    VkBufferDeviceAddressInfo ai = {.sType = VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO,
                                    .buffer = b->buf};
    return r->get_buffer_address(r->dev, &ai);
}

/* the per-frame vertex buffer is also the ray tracing geometry */
static VkBufferUsageFlags vbuf_usage(const Vkr *r)
{
    VkBufferUsageFlags u = VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
    if (r->rt)
        u |= VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT |
             VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR;
    return u;
}

static void buffer_destroy(Vkr *r, Buffer *b)
{
    if (b->buf)
        vkDestroyBuffer(r->dev, b->buf, NULL);
    if (b->mem)
        vkFreeMemory(r->dev, b->mem, NULL);
    memset(b, 0, sizeof *b);
}

static bool image_create(Vkr *r, Texture *t, uint32_t w, uint32_t h, uint32_t levels,
                         VkFormat fmt, VkImageUsageFlags usage, VkImageAspectFlags aspect)
{
    VkImageCreateInfo ii = {.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO,
                            .imageType = VK_IMAGE_TYPE_2D, .format = fmt,
                            .extent = {w, h, 1}, .mipLevels = levels, .arrayLayers = 1,
                            .samples = VK_SAMPLE_COUNT_1_BIT,
                            .tiling = VK_IMAGE_TILING_OPTIMAL, .usage = usage,
                            .initialLayout = VK_IMAGE_LAYOUT_UNDEFINED};
    VK_CHECK(vkCreateImage(r->dev, &ii, NULL, &t->image));
    VkMemoryRequirements req;
    vkGetImageMemoryRequirements(r->dev, t->image, &req);
    VkMemoryAllocateInfo ai = {.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
                               .allocationSize = req.size,
                               .memoryTypeIndex = find_memory(r, req.memoryTypeBits,
                                   VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)};
    VK_CHECK(vkAllocateMemory(r->dev, &ai, NULL, &t->mem));
    VK_CHECK(vkBindImageMemory(r->dev, t->image, t->mem, 0));
    VkImageViewCreateInfo vi = {.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO,
                                .image = t->image, .viewType = VK_IMAGE_VIEW_TYPE_2D,
                                .format = fmt,
                                .subresourceRange = {aspect, 0, levels, 0, 1}};
    VK_CHECK(vkCreateImageView(r->dev, &vi, NULL, &t->view));
    return true;
}

static void image_destroy(Vkr *r, Texture *t)
{
    if (t->view)
        vkDestroyImageView(r->dev, t->view, NULL);
    if (t->image)
        vkDestroyImage(r->dev, t->image, NULL);
    if (t->mem)
        vkFreeMemory(r->dev, t->mem, NULL);
    memset(t, 0, sizeof *t);
}

static void barrier(VkCommandBuffer cmd, VkImage img, VkImageAspectFlags aspect, uint32_t levels,
                    VkImageLayout from, VkImageLayout to,
                    VkPipelineStageFlags2 src_stage, VkAccessFlags2 src_access,
                    VkPipelineStageFlags2 dst_stage, VkAccessFlags2 dst_access)
{
    VkImageMemoryBarrier2 b = {.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2,
                               .srcStageMask = src_stage, .srcAccessMask = src_access,
                               .dstStageMask = dst_stage, .dstAccessMask = dst_access,
                               .oldLayout = from, .newLayout = to,
                               .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
                               .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
                               .image = img,
                               .subresourceRange = {aspect, 0, levels, 0, 1}};
    VkDependencyInfo di = {.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO,
                           .imageMemoryBarrierCount = 1, .pImageMemoryBarriers = &b};
    vkCmdPipelineBarrier2(cmd, &di);
}

/* ---- instance / device ------------------------------------------------------------- */

static bool create_instance(Vkr *r, bool validation)
{
    Uint32 n_sdl = 0;
    const char *const *sdl_ext = SDL_Vulkan_GetInstanceExtensions(&n_sdl);
    const char *ext[16];
    uint32_t n = 0;
    for (Uint32 i = 0; i < n_sdl && n < 15; i++)
        ext[n++] = sdl_ext[i];
    if (validation)
        ext[n++] = VK_EXT_DEBUG_UTILS_EXTENSION_NAME;

    const char *layers[] = {"VK_LAYER_KHRONOS_validation"};
    VkApplicationInfo app = {.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO,
                             .pApplicationName = "gpl-linux", .apiVersion = VK_API_VERSION_1_3};
    VkInstanceCreateInfo ci = {.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO,
                               .pApplicationInfo = &app,
                               .enabledExtensionCount = n, .ppEnabledExtensionNames = ext,
                               .enabledLayerCount = validation ? 1 : 0,
                               .ppEnabledLayerNames = layers};
    if (vkCreateInstance(&ci, NULL, &r->instance) != VK_SUCCESS) {
        if (!validation)
            return false;
        fprintf(stderr, "vulkan: validation layer unavailable, continuing without it\n");
        return create_instance(r, false);
    }
    if (validation) {
        PFN_vkCreateDebugUtilsMessengerEXT create =
            (PFN_vkCreateDebugUtilsMessengerEXT)vkGetInstanceProcAddr(
                r->instance, "vkCreateDebugUtilsMessengerEXT");
        VkDebugUtilsMessengerCreateInfoEXT mi = {
            .sType = VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT,
            .messageSeverity = VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT |
                               VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT,
            .messageType = VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT |
                           VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT,
            .pfnUserCallback = debug_cb};
        if (create)
            create(r->instance, &mi, NULL, &r->messenger);
    }
    return true;
}

static bool pick_device(Vkr *r)
{
    uint32_t n = 0;
    vkEnumeratePhysicalDevices(r->instance, &n, NULL);
    VkPhysicalDevice devs[16];
    if (n > 16)
        n = 16;
    vkEnumeratePhysicalDevices(r->instance, &n, devs);
    int best = -1, best_score = -1;
    uint32_t best_q = 0;
    for (uint32_t i = 0; i < n; i++) {
        VkPhysicalDeviceProperties p;
        vkGetPhysicalDeviceProperties(devs[i], &p);
        if (p.apiVersion < VK_API_VERSION_1_3)
            continue;
        uint32_t nq = 0;
        vkGetPhysicalDeviceQueueFamilyProperties(devs[i], &nq, NULL);
        VkQueueFamilyProperties qp[16];
        if (nq > 16)
            nq = 16;
        vkGetPhysicalDeviceQueueFamilyProperties(devs[i], &nq, qp);
        for (uint32_t q = 0; q < nq; q++) {
            VkBool32 present = VK_FALSE;
            vkGetPhysicalDeviceSurfaceSupportKHR(devs[i], q, r->surface, &present);
            if ((qp[q].queueFlags & VK_QUEUE_GRAPHICS_BIT) && present) {
                int score = p.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU ? 2 : 1;
                if (score > best_score) {
                    best = (int)i;
                    best_score = score;
                    best_q = q;
                }
                break;
            }
        }
    }
    if (best < 0) {
        fprintf(stderr, "vulkan: no Vulkan 1.3 device with graphics+present\n");
        return false;
    }
    r->phys = devs[best];
    r->qfamily = best_q;
    vkGetPhysicalDeviceProperties(r->phys, &r->props);
    vkGetPhysicalDeviceMemoryProperties(r->phys, &r->memprops);
    return true;
}

static bool create_device(Vkr *r)
{
    float prio = 1.0f;
    VkDeviceQueueCreateInfo qi = {.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO,
                                  .queueFamilyIndex = r->qfamily, .queueCount = 1,
                                  .pQueuePriorities = &prio};
    VkPhysicalDeviceVulkan13Features f13 = {
        .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES,
        .synchronization2 = VK_TRUE, .dynamicRendering = VK_TRUE,
        .shaderDemoteToHelperInvocation = VK_TRUE};
    VkPhysicalDeviceVulkan12Features f12 = {
        .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES, .pNext = &f13,
        .descriptorIndexing = VK_TRUE,
        .shaderSampledImageArrayNonUniformIndexing = VK_TRUE,
        .descriptorBindingSampledImageUpdateAfterBind = VK_TRUE,
        .descriptorBindingPartiallyBound = VK_TRUE,
        .descriptorBindingVariableDescriptorCount = VK_TRUE,
        .runtimeDescriptorArray = VK_TRUE};
    VkPhysicalDeviceFeatures2 f = {.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2,
                                   .pNext = &f12};
    f.features.samplerAnisotropy = VK_TRUE;

    /* hardware ray tracing, if the device has it (GPL_NO_RT=1 turns it off) */
    static const char *rt_ext[] = {VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME,
                                   VK_KHR_RAY_QUERY_EXTENSION_NAME,
                                   VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME};
    uint32_t next = 0, found = 0;
    vkEnumerateDeviceExtensionProperties(r->phys, NULL, &next, NULL);
    VkExtensionProperties *eprops = malloc(sizeof *eprops * (next ? next : 1));
    vkEnumerateDeviceExtensionProperties(r->phys, NULL, &next, eprops);
    for (uint32_t i = 0; i < next; i++)
        for (int k = 0; k < 3; k++)
            if (!strcmp(eprops[i].extensionName, rt_ext[k]))
                found |= 1u << k;
    free(eprops);
    VkPhysicalDeviceAccelerationStructureFeaturesKHR asf = {
        .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR};
    VkPhysicalDeviceRayQueryFeaturesKHR rqf = {
        .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR, .pNext = &asf};
    VkPhysicalDeviceVulkan12Features q12 = {
        .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES, .pNext = &rqf};
    VkPhysicalDeviceFeatures2 qf = {.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2,
                                    .pNext = &q12};
    vkGetPhysicalDeviceFeatures2(r->phys, &qf);
    const char *no_rt = getenv("GPL_NO_RT");
    r->rt = found == 7u && asf.accelerationStructure && rqf.rayQuery && q12.bufferDeviceAddress &&
            !(no_rt && atoi(no_rt));
    VkPhysicalDeviceAccelerationStructureFeaturesKHR as_on = {
        .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR,
        .accelerationStructure = VK_TRUE};
    VkPhysicalDeviceRayQueryFeaturesKHR rq_on = {
        .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR, .pNext = &as_on,
        .rayQuery = VK_TRUE};
    const char *ext[4] = {VK_KHR_SWAPCHAIN_EXTENSION_NAME};
    uint32_t n_ext = 1;
    if (r->rt) {
        f13.pNext = &rq_on;
        f12.bufferDeviceAddress = VK_TRUE;
        for (int k = 0; k < 3; k++)
            ext[n_ext++] = rt_ext[k];
        VkPhysicalDeviceAccelerationStructurePropertiesKHR asp = {
            .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_PROPERTIES_KHR};
        VkPhysicalDeviceProperties2 p2 = {.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2,
                                          .pNext = &asp};
        vkGetPhysicalDeviceProperties2(r->phys, &p2);
        r->scratch_align = asp.minAccelerationStructureScratchOffsetAlignment;
        if (r->scratch_align == 0)
            r->scratch_align = 256;
    }
    fprintf(stderr, "vulkan: hardware ray tracing %s\n", r->rt ? "on" : "not available");
    VkDeviceCreateInfo ci = {.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO, .pNext = &f,
                             .queueCreateInfoCount = 1, .pQueueCreateInfos = &qi,
                             .enabledExtensionCount = n_ext, .ppEnabledExtensionNames = ext};
    VK_CHECK(vkCreateDevice(r->phys, &ci, NULL, &r->dev));
    if (r->rt) {
#define LOAD(field, name) r->field = (void *)vkGetDeviceProcAddr(r->dev, name)
        LOAD(get_as_build_sizes, "vkGetAccelerationStructureBuildSizesKHR");
        LOAD(create_as, "vkCreateAccelerationStructureKHR");
        LOAD(destroy_as, "vkDestroyAccelerationStructureKHR");
        LOAD(cmd_build_as, "vkCmdBuildAccelerationStructuresKHR");
        LOAD(get_as_address, "vkGetAccelerationStructureDeviceAddressKHR");
        LOAD(get_buffer_address, "vkGetBufferDeviceAddress");
#undef LOAD
        if (!r->get_as_build_sizes || !r->create_as || !r->destroy_as || !r->cmd_build_as ||
            !r->get_as_address || !r->get_buffer_address)
            r->rt = false;
    }
    vkGetDeviceQueue(r->dev, r->qfamily, 0, &r->queue);
    VkCommandPoolCreateInfo pi = {.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO,
                                  .flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT,
                                  .queueFamilyIndex = r->qfamily};
    VK_CHECK(vkCreateCommandPool(r->dev, &pi, NULL, &r->pool));
    return true;
}

/* ---- render targets ------------------------------------------------------------------ */

static void destroy_targets(Vkr *r)
{
    image_destroy(r, &r->depth);
    image_destroy(r, &r->vis);
    image_destroy(r, &r->scene);
    for (int i = 0; i < GBUFFER_COUNT; i++)
        image_destroy(r, &r->gbuffer[i]);
}

static void write_frame_set(Vkr *r, Frame *f);

static bool create_targets(Vkr *r)
{
    uint32_t w = r->extent.width, h = r->extent.height;
    r->depth_format = VK_FORMAT_D32_SFLOAT;
    if (!image_create(r, &r->depth, w, h, 1, r->depth_format,
                      VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                      VK_IMAGE_ASPECT_DEPTH_BIT) ||
        !image_create(r, &r->vis, w, h, 1, VIS_FORMAT,
                      VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_STORAGE_BIT,
                      VK_IMAGE_ASPECT_COLOR_BIT) ||
        !image_create(r, &r->scene, w, h, 1, SCENE_FORMAT,
                      VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_STORAGE_BIT |
                          VK_IMAGE_USAGE_SAMPLED_BIT,
                      VK_IMAGE_ASPECT_COLOR_BIT))
        return false;
    for (int i = 0; i < GBUFFER_COUNT; i++)
        if (!image_create(r, &r->gbuffer[i], w, h, 1, gbuffer_formats[i], VK_IMAGE_USAGE_STORAGE_BIT,
                          VK_IMAGE_ASPECT_COLOR_BIT))
            return false;
    for (int i = 0; i < FRAMES_IN_FLIGHT; i++)
        if (r->frames[i].set)
            write_frame_set(r, &r->frames[i]);
    return true;
}

/* ---- swapchain ---------------------------------------------------------------------- */

static void destroy_swapchain(Vkr *r)
{
    for (uint32_t i = 0; i < r->nimages; i++) {
        vkDestroyImageView(r->dev, r->views[i], NULL);
        vkDestroySemaphore(r->dev, r->rendered[i], NULL);
    }
    r->nimages = 0;
    destroy_targets(r);
}

static bool create_swapchain(Vkr *r)
{
    VkSurfaceCapabilitiesKHR caps;
    VK_CHECK(vkGetPhysicalDeviceSurfaceCapabilitiesKHR(r->phys, r->surface, &caps));
    int w, h;
    SDL_GetWindowSizeInPixels(r->window, &w, &h);
    VkExtent2D ext = caps.currentExtent;
    if (ext.width == UINT32_MAX) {
        ext.width = (uint32_t)w;
        ext.height = (uint32_t)h;
    }
    if (ext.width == 0 || ext.height == 0)
        return false; /* minimised */

    uint32_t nf = 0;
    vkGetPhysicalDeviceSurfaceFormatsKHR(r->phys, r->surface, &nf, NULL);
    VkSurfaceFormatKHR formats[64];
    if (nf > 64)
        nf = 64;
    vkGetPhysicalDeviceSurfaceFormatsKHR(r->phys, r->surface, &nf, formats);
    VkSurfaceFormatKHR fmt = formats[0];
    for (uint32_t i = 0; i < nf; i++)
        if ((formats[i].format == VK_FORMAT_B8G8R8A8_UNORM ||
             formats[i].format == VK_FORMAT_R8G8B8A8_UNORM) &&
            formats[i].colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR) {
            fmt = formats[i]; /* UNORM: the original art is authored for non-linear output */
            break;
        }

    uint32_t count = caps.minImageCount + 1;
    if (caps.maxImageCount && count > caps.maxImageCount)
        count = caps.maxImageCount;
    VkSwapchainKHR old = r->swapchain;
    VkSwapchainCreateInfoKHR ci = {.sType = VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR,
                                   .surface = r->surface, .minImageCount = count,
                                   .imageFormat = fmt.format, .imageColorSpace = fmt.colorSpace,
                                   .imageExtent = ext, .imageArrayLayers = 1,
                                   .imageUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                                                 VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
                                   .imageSharingMode = VK_SHARING_MODE_EXCLUSIVE,
                                   .preTransform = caps.currentTransform,
                                   .compositeAlpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR,
                                   .presentMode = VK_PRESENT_MODE_FIFO_KHR, .clipped = VK_TRUE,
                                   .oldSwapchain = old};
    VK_CHECK(vkCreateSwapchainKHR(r->dev, &ci, NULL, &r->swapchain));
    if (old)
        vkDestroySwapchainKHR(r->dev, old, NULL);
    r->swap_format = fmt.format;
    r->extent = ext;

    vkGetSwapchainImagesKHR(r->dev, r->swapchain, &r->nimages, NULL);
    if (r->nimages > MAX_SWAP_IMAGES)
        r->nimages = MAX_SWAP_IMAGES;
    vkGetSwapchainImagesKHR(r->dev, r->swapchain, &r->nimages, r->images);
    for (uint32_t i = 0; i < r->nimages; i++) {
        VkImageViewCreateInfo vi = {.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO,
                                    .image = r->images[i], .viewType = VK_IMAGE_VIEW_TYPE_2D,
                                    .format = fmt.format,
                                    .subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1}};
        VK_CHECK(vkCreateImageView(r->dev, &vi, NULL, &r->views[i]));
        VkSemaphoreCreateInfo si = {.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
        VK_CHECK(vkCreateSemaphore(r->dev, &si, NULL, &r->rendered[i]));
    }
    if (!create_targets(r))
        return false;
    r->swap_dirty = false;
    return true;
}

static bool recreate_swapchain(Vkr *r)
{
    vkDeviceWaitIdle(r->dev);
    destroy_swapchain(r);
    return create_swapchain(r);
}

/* ---- pipelines / descriptors -------------------------------------------------------- */

static bool create_layouts(Vkr *r)
{
    /* set 0: bindless textures */
    VkDescriptorBindingFlags bflags = VK_DESCRIPTOR_BINDING_PARTIALLY_BOUND_BIT |
                                      VK_DESCRIPTOR_BINDING_UPDATE_AFTER_BIND_BIT;
    VkDescriptorSetLayoutBindingFlagsCreateInfo bfi = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_BINDING_FLAGS_CREATE_INFO,
        .bindingCount = 1, .pBindingFlags = &bflags};
    VkDescriptorSetLayoutBinding b = {.binding = 0,
                                      .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
                                      .descriptorCount = MAX_TEXTURES,
                                      .stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT |
                                                    VK_SHADER_STAGE_COMPUTE_BIT};
    VkDescriptorSetLayoutCreateInfo dli = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO, .pNext = &bfi,
        .flags = VK_DESCRIPTOR_SET_LAYOUT_CREATE_UPDATE_AFTER_BIND_POOL_BIT,
        .bindingCount = 1, .pBindings = &b};
    VK_CHECK(vkCreateDescriptorSetLayout(r->dev, &dli, NULL, &r->dsl));
    VkDescriptorPoolSize ps = {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, MAX_TEXTURES};
    VkDescriptorPoolCreateInfo dpi = {.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
                                      .flags = VK_DESCRIPTOR_POOL_CREATE_UPDATE_AFTER_BIND_BIT,
                                      .maxSets = 1, .poolSizeCount = 1, .pPoolSizes = &ps};
    VK_CHECK(vkCreateDescriptorPool(r->dev, &dpi, NULL, &r->dpool));
    VkDescriptorSetAllocateInfo dai = {.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
                                       .descriptorPool = r->dpool, .descriptorSetCount = 1,
                                       .pSetLayouts = &r->dsl};
    VK_CHECK(vkAllocateDescriptorSets(r->dev, &dai, &r->dset));

    /* set 1: per frame */
    VkShaderStageFlags all = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT |
                             VK_SHADER_STAGE_COMPUTE_BIT;
    VkDescriptorSetLayoutBinding fb[B_COUNT];
    uint32_t nfb = 0;
    for (int i = 0; i < B_COUNT; i++) {
        VkDescriptorType t = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
        if (i == B_TLAS) {
            if (!r->rt)
                continue; /* the shader variants without ray tracing don't use it */
            t = VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR;
        } else if (i == B_VERTICES || i == B_TEXFLAGS || i == B_SKY_STATE || i == B_SKY_DIST)
            t = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        else if (i == B_FRAME)
            t = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
        else if (i == B_DEPTH || i == B_SCENE_TEX || i == B_SKY_TEX)
            t = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        fb[nfb++] = (VkDescriptorSetLayoutBinding){.binding = (uint32_t)i, .descriptorType = t,
                                                   .descriptorCount = 1, .stageFlags = all};
    }
    VkDescriptorSetLayoutCreateInfo fli = {.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
                                           .bindingCount = nfb, .pBindings = fb};
    VK_CHECK(vkCreateDescriptorSetLayout(r->dev, &fli, NULL, &r->frame_dsl));
    VkDescriptorPoolSize fps[5] = {
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 4 * FRAMES_IN_FLIGHT},
        {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, FRAMES_IN_FLIGHT},
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 3 * FRAMES_IN_FLIGHT},
        {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, (3 + GBUFFER_COUNT) * FRAMES_IN_FLIGHT},
        {VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, FRAMES_IN_FLIGHT}};
    VkDescriptorPoolCreateInfo fpi = {.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
                                      .maxSets = FRAMES_IN_FLIGHT, .poolSizeCount = r->rt ? 5 : 4,
                                      .pPoolSizes = fps};
    VK_CHECK(vkCreateDescriptorPool(r->dev, &fpi, NULL, &r->frame_pool));

    VkSamplerCreateInfo si = {.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO,
                              .magFilter = VK_FILTER_LINEAR, .minFilter = VK_FILTER_LINEAR,
                              .mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR,
                              .addressModeU = VK_SAMPLER_ADDRESS_MODE_REPEAT,
                              .addressModeV = VK_SAMPLER_ADDRESS_MODE_REPEAT,
                              .addressModeW = VK_SAMPLER_ADDRESS_MODE_REPEAT,
                              .anisotropyEnable = VK_TRUE,
                              .maxAnisotropy = r->props.limits.maxSamplerAnisotropy,
                              .maxLod = VK_LOD_CLAMP_NONE};
    VK_CHECK(vkCreateSampler(r->dev, &si, NULL, &r->sampler));
    VkSamplerCreateInfo pi = {.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO,
                              .magFilter = VK_FILTER_NEAREST, .minFilter = VK_FILTER_NEAREST,
                              .addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE,
                              .addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE,
                              .addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE};
    VK_CHECK(vkCreateSampler(r->dev, &pi, NULL, &r->point_sampler));
    VkSamplerCreateInfo ci = pi;
    ci.magFilter = ci.minFilter = VK_FILTER_LINEAR;
    VK_CHECK(vkCreateSampler(r->dev, &ci, NULL, &r->clamp_sampler));

    VkDescriptorSetLayout sets[2] = {r->dsl, r->frame_dsl};
    VkPushConstantRange pcr = {all, 0, sizeof(PushConstants)};
    VkPipelineLayoutCreateInfo pli = {.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
                                      .setLayoutCount = 2, .pSetLayouts = sets,
                                      .pushConstantRangeCount = 1, .pPushConstantRanges = &pcr};
    VK_CHECK(vkCreatePipelineLayout(r->dev, &pli, NULL, &r->layout));
    return true;
}

static VkShaderModule shader_module(Vkr *r, const uint32_t *code, size_t size)
{
    VkShaderModuleCreateInfo smi = {.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO,
                                    .codeSize = size, .pCode = code};
    VkShaderModule m = VK_NULL_HANDLE;
    vkCreateShaderModule(r->dev, &smi, NULL, &m);
    return m;
}

typedef struct GfxDesc {
    const uint32_t *vs, *fs;
    size_t vs_size, fs_size;
    VkFormat color, depth;
    bool vertices; /* DrawVertex input */
    bool blend;
} GfxDesc;

static bool graphics_pipeline(Vkr *r, const GfxDesc *d, VkPipeline *out)
{
    VkShaderModule vs = shader_module(r, d->vs, d->vs_size), fs = shader_module(r, d->fs, d->fs_size);
    if (!vs || !fs)
        return false;
    VkPipelineShaderStageCreateInfo stages[2] = {
        {.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
         .stage = VK_SHADER_STAGE_VERTEX_BIT, .module = vs, .pName = "main"},
        {.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
         .stage = VK_SHADER_STAGE_FRAGMENT_BIT, .module = fs, .pName = "main"}};
    VkVertexInputBindingDescription vb = {0, sizeof(DrawVertex), VK_VERTEX_INPUT_RATE_VERTEX};
    VkVertexInputAttributeDescription va[4] = {
        {0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(DrawVertex, pos)},
        {1, 0, VK_FORMAT_R32G32_SFLOAT, offsetof(DrawVertex, uv)},
        {2, 0, VK_FORMAT_R8G8B8A8_UNORM, offsetof(DrawVertex, color)},
        {3, 0, VK_FORMAT_R32_UINT, offsetof(DrawVertex, tex)}};
    VkPipelineVertexInputStateCreateInfo vi = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
    if (d->vertices) {
        vi.vertexBindingDescriptionCount = 1;
        vi.pVertexBindingDescriptions = &vb;
        vi.vertexAttributeDescriptionCount = 4;
        vi.pVertexAttributeDescriptions = va;
    }
    VkPipelineInputAssemblyStateCreateInfo ia = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO,
        .topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST};
    VkPipelineViewportStateCreateInfo vps = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO,
        .viewportCount = 1, .scissorCount = 1};
    VkPipelineRasterizationStateCreateInfo rs = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO,
        .polygonMode = VK_POLYGON_MODE_FILL, .cullMode = VK_CULL_MODE_NONE,
        .frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE, .lineWidth = 1.0f};
    VkPipelineMultisampleStateCreateInfo ms = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO,
        .rasterizationSamples = VK_SAMPLE_COUNT_1_BIT};
    VkPipelineDepthStencilStateCreateInfo ds = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO,
        .depthCompareOp = VK_COMPARE_OP_LESS_OR_EQUAL};
    VkPipelineColorBlendAttachmentState cba = {
        .blendEnable = d->blend,
        .srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA,
        .dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA,
        .colorBlendOp = VK_BLEND_OP_ADD,
        .srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE,
        .dstAlphaBlendFactor = VK_BLEND_FACTOR_ZERO,
        .alphaBlendOp = VK_BLEND_OP_ADD,
        .colorWriteMask = d->color == VIS_FORMAT ? VK_COLOR_COMPONENT_R_BIT : 0xf};
    VkPipelineColorBlendStateCreateInfo cb = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO,
        .attachmentCount = 1, .pAttachments = &cba};
    VkDynamicState dyn[] = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR,
                            VK_DYNAMIC_STATE_DEPTH_TEST_ENABLE,
                            VK_DYNAMIC_STATE_DEPTH_WRITE_ENABLE,
                            VK_DYNAMIC_STATE_DEPTH_COMPARE_OP};
    VkPipelineDynamicStateCreateInfo dy = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO,
        .dynamicStateCount = sizeof dyn / sizeof *dyn, .pDynamicStates = dyn};
    VkPipelineRenderingCreateInfo rinfo = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO,
        .colorAttachmentCount = 1, .pColorAttachmentFormats = &d->color,
        .depthAttachmentFormat = d->depth};
    VkGraphicsPipelineCreateInfo gpi = {
        .sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO, .pNext = &rinfo,
        .stageCount = 2, .pStages = stages, .pVertexInputState = &vi,
        .pInputAssemblyState = &ia, .pViewportState = &vps, .pRasterizationState = &rs,
        .pMultisampleState = &ms, .pDepthStencilState = &ds, .pColorBlendState = &cb,
        .pDynamicState = &dy, .layout = r->layout};
    VkResult res = vkCreateGraphicsPipelines(r->dev, VK_NULL_HANDLE, 1, &gpi, NULL, out);
    vkDestroyShaderModule(r->dev, vs, NULL);
    vkDestroyShaderModule(r->dev, fs, NULL);
    VK_CHECK(res);
    return true;
}

static bool compute_pipeline(Vkr *r, const uint32_t *code, size_t size, VkPipeline *out)
{
    VkShaderModule cs = shader_module(r, code, size);
    if (!cs)
        return false;
    VkComputePipelineCreateInfo ci = {
        .sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO,
        .stage = {.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
                  .stage = VK_SHADER_STAGE_COMPUTE_BIT, .module = cs, .pName = "main"},
        .layout = r->layout};
    VkResult res = vkCreateComputePipelines(r->dev, VK_NULL_HANDLE, 1, &ci, NULL, out);
    vkDestroyShaderModule(r->dev, cs, NULL);
    VK_CHECK(res);
    return true;
}

static bool create_pipelines(Vkr *r)
{
    GfxDesc vis = {geom_vert_spv, vis_frag_spv, sizeof geom_vert_spv, sizeof vis_frag_spv,
                   VIS_FORMAT, r->depth_format, true, false};
    GfxDesc fwd = {geom_vert_spv, forward_frag_spv, sizeof geom_vert_spv, sizeof forward_frag_spv,
                   SCENE_FORMAT, r->depth_format, true, true};
    GfxDesc ovl = fwd;
    if (r->rt) {
        fwd.fs = forward_rt_frag_spv;
        fwd.fs_size = sizeof forward_rt_frag_spv;
    }
    ovl.color = r->swap_format;
    ovl.depth = VK_FORMAT_UNDEFINED;
    GfxDesc comp = {fullscreen_vert_spv, composite_frag_spv, sizeof fullscreen_vert_spv,
                    sizeof composite_frag_spv, r->swap_format, VK_FORMAT_UNDEFINED, false, false};
    return graphics_pipeline(r, &vis, &r->vis_pipeline) &&
           graphics_pipeline(r, &fwd, &r->forward_pipeline) &&
           graphics_pipeline(r, &ovl, &r->overlay_pipeline) &&
           graphics_pipeline(r, &comp, &r->composite_pipeline) &&
           compute_pipeline(r, resolve_comp_spv, sizeof resolve_comp_spv, &r->resolve_pipeline) &&
           (r->rt ? compute_pipeline(r, deferred_rt_comp_spv, sizeof deferred_rt_comp_spv,
                                     &r->deferred_pipeline)
                  : compute_pipeline(r, deferred_comp_spv, sizeof deferred_comp_spv,
                                     &r->deferred_pipeline)) &&
           compute_pipeline(r, sky_comp_spv, sizeof sky_comp_spv, &r->sky_pipeline) &&
           compute_pipeline(r, sky_dist_comp_spv, sizeof sky_dist_comp_spv, &r->sky_dist_pipeline);
}

/* Point the frame's descriptor set at its buffers and the current render targets. */
static void write_frame_set(Vkr *r, Frame *f)
{
    VkDescriptorBufferInfo bufs[3] = {{f->vbuf.buf, 0, VK_WHOLE_SIZE},
                                      {r->texflags.buf, 0, VK_WHOLE_SIZE},
                                      {f->ubo.buf, 0, VK_WHOLE_SIZE}};
    VkDescriptorBufferInfo sky_buf = {r->sky_state.buf, 0, VK_WHOLE_SIZE};
    VkDescriptorBufferInfo dist_buf = {r->sky_dist.buf, 0, VK_WHOLE_SIZE};
    VkWriteDescriptorSetAccelerationStructureKHR as_info = {
        .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET_ACCELERATION_STRUCTURE_KHR,
        .accelerationStructureCount = 1, .pAccelerationStructures = &f->tlas};
    VkDescriptorImageInfo imgs[B_COUNT];
    VkWriteDescriptorSet w[B_COUNT];
    int n = 0;
    for (int i = 0; i < B_COUNT; i++) {
        VkWriteDescriptorSet wr = {.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
                                   .dstSet = f->set, .dstBinding = (uint32_t)i, .descriptorCount = 1};
        if (i <= B_FRAME) {
            wr.descriptorType = i == B_FRAME ? VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER
                                             : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
            wr.pBufferInfo = &bufs[i];
        } else if (i == B_SKY_STATE || i == B_SKY_DIST) {
            wr.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
            wr.pBufferInfo = i == B_SKY_STATE ? &sky_buf : &dist_buf;
        } else if (i == B_TLAS) {
            if (!r->rt || !f->tlas)
                continue;
            wr.descriptorType = VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR;
            wr.pNext = &as_info;
        } else {
            VkDescriptorImageInfo *ii = &imgs[i];
            *ii = (VkDescriptorImageInfo){VK_NULL_HANDLE, VK_NULL_HANDLE, VK_IMAGE_LAYOUT_GENERAL};
            wr.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
            if (i == B_VIS)
                ii->imageView = r->vis.view;
            else if (i == B_DEPTH) {
                ii->imageView = r->depth.view;
                ii->sampler = r->point_sampler;
                ii->imageLayout = VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL;
                wr.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            } else if (i == B_SCENE)
                ii->imageView = r->scene.view;
            else if (i == B_SKY)
                ii->imageView = r->sky_lut.view;
            else if (i == B_SKY_TEX) {
                ii->imageView = r->sky_lut.view;
                ii->sampler = r->clamp_sampler;
                wr.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            }
            else if (i == B_SCENE_TEX) {
                ii->imageView = r->scene.view;
                ii->sampler = r->point_sampler;
                ii->imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                wr.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            } else
                ii->imageView = r->gbuffer[i - B_GBUFFER].view;
            if (!ii->imageView)
                continue;
            wr.pImageInfo = ii;
        }
        w[n++] = wr;
    }
    vkUpdateDescriptorSets(r->dev, (uint32_t)n, w, 0, NULL);
}

/* ---- ray tracing ---------------------------------------------------------------------- */

static void destroy_as(Vkr *r, VkAccelerationStructureKHR *as, Buffer *buf)
{
    if (*as)
        r->destroy_as(r->dev, *as, NULL);
    *as = VK_NULL_HANDLE;
    buffer_destroy(r, buf);
}

static bool create_as(Vkr *r, VkAccelerationStructureKHR *as, Buffer *buf, VkDeviceSize size,
                      VkAccelerationStructureTypeKHR type)
{
    if (!buffer_create_ex(r, buf, size,
                          VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR |
                              VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
                          false))
        return false;
    VkAccelerationStructureCreateInfoKHR ci = {
        .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR, .buffer = buf->buf,
        .size = size, .type = type};
    VK_CHECK(r->create_as(r->dev, &ci, NULL, as));
    return true;
}

static VkAccelerationStructureGeometryKHR tlas_geometry(Vkr *r, Frame *f)
{
    return (VkAccelerationStructureGeometryKHR){
        .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR,
        .geometryType = VK_GEOMETRY_TYPE_INSTANCES_KHR,
        .geometry.instances = {
            .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_INSTANCES_DATA_KHR,
            .data.deviceAddress = f->instances.buf ? buffer_address(r, &f->instances) : 0}};
}

/* The TLAS holds one instance (the frame's BLAS), so its size never changes. */
static bool create_tlas(Vkr *r, Frame *f)
{
    if (!buffer_create_ex(r, &f->instances, sizeof(VkAccelerationStructureInstanceKHR),
                          VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR |
                              VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
                          true))
        return false;
    VkAccelerationStructureGeometryKHR g = tlas_geometry(r, f);
    VkAccelerationStructureBuildGeometryInfoKHR bi = {
        .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR,
        .type = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR,
        .flags = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR,
        .mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR, .geometryCount = 1,
        .pGeometries = &g};
    uint32_t one = 1;
    VkAccelerationStructureBuildSizesInfoKHR sz = {
        .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR};
    r->get_as_build_sizes(r->dev, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR, &bi, &one, &sz);
    return create_as(r, &f->tlas, &f->tlas_buf, sz.accelerationStructureSize,
                     VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR);
}

static void as_barrier(VkCommandBuffer cmd, VkPipelineStageFlags2 dst_stage, VkAccessFlags2 dst)
{
    VkMemoryBarrier2 mb = {.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2,
                           .srcStageMask = VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
                           .srcAccessMask = VK_ACCESS_2_ACCELERATION_STRUCTURE_WRITE_BIT_KHR,
                           .dstStageMask = dst_stage, .dstAccessMask = dst};
    VkDependencyInfo di = {.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO, .memoryBarrierCount = 1,
                           .pMemoryBarriers = &mb};
    vkCmdPipelineBarrier2(cmd, &di);
}

/* Record the BLAS (world triangles first_vertex.., straight from the vertex buffer) and
 * TLAS builds. Polygons are non-opaque so the shaders can alpha-test cut-outs. */
static bool build_accel(Vkr *r, Frame *f, VkCommandBuffer cmd, uint32_t first_vertex,
                        uint32_t nverts)
{
    uint32_t prims = nverts / 3;
    if (!r->rt || prims == 0)
        return false;
    VkAccelerationStructureGeometryKHR g = {
        .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR,
        .geometryType = VK_GEOMETRY_TYPE_TRIANGLES_KHR,
        .flags = VK_GEOMETRY_NO_DUPLICATE_ANY_HIT_INVOCATION_BIT_KHR,
        .geometry.triangles = {
            .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_TRIANGLES_DATA_KHR,
            .vertexFormat = VK_FORMAT_R32G32B32_SFLOAT,
            .vertexData.deviceAddress = buffer_address(r, &f->vbuf),
            .vertexStride = sizeof(DrawVertex), .maxVertex = first_vertex + nverts - 1,
            .indexType = VK_INDEX_TYPE_NONE_KHR}};
    VkAccelerationStructureBuildGeometryInfoKHR bi = {
        .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR,
        .type = VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR,
        .flags = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_BUILD_BIT_KHR,
        .mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR, .geometryCount = 1,
        .pGeometries = &g};
    VkAccelerationStructureBuildSizesInfoKHR sz = {
        .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR};
    r->get_as_build_sizes(r->dev, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR, &bi, &prims, &sz);
    if (f->blas_buf.size < sz.accelerationStructureSize) {
        destroy_as(r, &f->blas, &f->blas_buf);
        if (!create_as(r, &f->blas, &f->blas_buf, sz.accelerationStructureSize * 3 / 2,
                       VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR))
            return false;
    }
    VkAccelerationStructureGeometryKHR tg = tlas_geometry(r, f);
    VkAccelerationStructureBuildGeometryInfoKHR tbi = {
        .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR,
        .type = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR,
        .flags = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR,
        .mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR, .geometryCount = 1,
        .pGeometries = &tg, .dstAccelerationStructure = f->tlas};
    uint32_t one = 1;
    VkAccelerationStructureBuildSizesInfoKHR tsz = {
        .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR};
    r->get_as_build_sizes(r->dev, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR, &tbi, &one, &tsz);

    VkDeviceSize a = r->scratch_align;
    VkDeviceSize blas_scratch = (sz.buildScratchSize + a - 1) / a * a;
    VkDeviceSize need = blas_scratch + tsz.buildScratchSize + a;
    if (f->scratch.size < need) {
        buffer_destroy(r, &f->scratch);
        if (!buffer_create_ex(r, &f->scratch, need * 3 / 2,
                              VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                                  VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
                              false))
            return false;
    }
    VkDeviceAddress scratch = (buffer_address(r, &f->scratch) + a - 1) / a * a;

    bi.dstAccelerationStructure = f->blas;
    bi.scratchData.deviceAddress = scratch;
    VkAccelerationStructureBuildRangeInfoKHR range = {.primitiveCount = prims,
                                                      .firstVertex = first_vertex};
    const VkAccelerationStructureBuildRangeInfoKHR *ranges = &range;
    r->cmd_build_as(cmd, 1, &bi, &ranges);
    as_barrier(cmd, VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
               VK_ACCESS_2_ACCELERATION_STRUCTURE_READ_BIT_KHR |
                   VK_ACCESS_2_ACCELERATION_STRUCTURE_WRITE_BIT_KHR);

    VkAccelerationStructureDeviceAddressInfoKHR dai = {
        .sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_DEVICE_ADDRESS_INFO_KHR,
        .accelerationStructure = f->blas};
    VkAccelerationStructureInstanceKHR inst = {
        .transform.matrix = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}},
        .mask = 0xff,
        .accelerationStructureReference = r->get_as_address(r->dev, &dai)};
    memcpy(f->instances.mapped, &inst, sizeof inst);
    tbi.scratchData.deviceAddress = scratch + blas_scratch;
    VkAccelerationStructureBuildRangeInfoKHR trange = {.primitiveCount = 1};
    const VkAccelerationStructureBuildRangeInfoKHR *tranges = &trange;
    r->cmd_build_as(cmd, 1, &tbi, &tranges);
    as_barrier(cmd, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
               VK_ACCESS_2_ACCELERATION_STRUCTURE_READ_BIT_KHR);
    return true;
}

static bool create_frames(Vkr *r)
{
    for (int i = 0; i < FRAMES_IN_FLIGHT; i++) {
        Frame *f = &r->frames[i];
        VkCommandBufferAllocateInfo ai = {.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
                                          .commandPool = r->pool,
                                          .level = VK_COMMAND_BUFFER_LEVEL_PRIMARY,
                                          .commandBufferCount = 1};
        VK_CHECK(vkAllocateCommandBuffers(r->dev, &ai, &f->cmd));
        VkSemaphoreCreateInfo si = {.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
        VK_CHECK(vkCreateSemaphore(r->dev, &si, NULL, &f->acquired));
        VkFenceCreateInfo fi = {.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO,
                                .flags = VK_FENCE_CREATE_SIGNALED_BIT};
        VK_CHECK(vkCreateFence(r->dev, &fi, NULL, &f->fence));
        if (!buffer_create_ex(r, &f->vbuf, 4u << 20, vbuf_usage(r), true) ||
            (r->rt && !create_tlas(r, f)) ||
            !buffer_create(r, &f->ubo, sizeof(FrameUBO), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT))
            return false;
        VkDescriptorSetAllocateInfo dai = {.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
                                           .descriptorPool = r->frame_pool, .descriptorSetCount = 1,
                                           .pSetLayouts = &r->frame_dsl};
        VK_CHECK(vkAllocateDescriptorSets(r->dev, &dai, &f->set));
        write_frame_set(r, f);
    }
    return true;
}

/* ---- textures ----------------------------------------------------------------------- */

static VkCommandBuffer begin_once(Vkr *r)
{
    VkCommandBufferAllocateInfo ai = {.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
                                      .commandPool = r->pool,
                                      .level = VK_COMMAND_BUFFER_LEVEL_PRIMARY,
                                      .commandBufferCount = 1};
    VkCommandBuffer cmd;
    vkAllocateCommandBuffers(r->dev, &ai, &cmd);
    VkCommandBufferBeginInfo bi = {.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
                                   .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT};
    vkBeginCommandBuffer(cmd, &bi);
    return cmd;
}

static void end_once(Vkr *r, VkCommandBuffer cmd)
{
    vkEndCommandBuffer(cmd);
    VkSubmitInfo si = {.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO, .commandBufferCount = 1,
                       .pCommandBuffers = &cmd};
    vkQueueSubmit(r->queue, 1, &si, VK_NULL_HANDLE);
    vkQueueWaitIdle(r->queue);
    vkFreeCommandBuffers(r->dev, r->pool, 1, &cmd);
}

uint32_t vkr_texture_create(Vkr *r, uint32_t width, uint32_t height, uint32_t levels,
                            const uint8_t *const *rgba_levels)
{
    if (r->ntextures >= MAX_TEXTURES || levels == 0)
        return 0;
    VkDeviceSize total = 0;
    for (uint32_t l = 0; l < levels; l++) {
        uint32_t w = width >> l ? width >> l : 1, h = height >> l ? height >> l : 1;
        total += (VkDeviceSize)w * h * 4;
    }
    Buffer staging;
    if (!buffer_create(r, &staging, total, VK_BUFFER_USAGE_TRANSFER_SRC_BIT))
        return 0;
    Texture t = {0};
    if (!image_create(r, &t, width, height, levels, VK_FORMAT_R8G8B8A8_UNORM,
                      VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT,
                      VK_IMAGE_ASPECT_COLOR_BIT)) {
        buffer_destroy(r, &staging);
        return 0;
    }
    /* alpha class: cut-out (0/1 only) or translucent (soft alpha: whole polygons forward) */
    uint32_t flags = 0;
    const uint8_t *px = rgba_levels[0];
    for (size_t i = 0, n = (size_t)width * height; i < n; i++) {
        uint8_t a = px[i * 4 + 3];
        if (a < 250)
            flags |= TEX_CUTOUT;
        if (a > 8 && a < 247) {
            flags |= TEX_TRANSLUCENT;
            break;
        }
    }
    VkBufferImageCopy regions[16];
    VkDeviceSize off = 0;
    for (uint32_t l = 0; l < levels && l < 16; l++) {
        uint32_t w = width >> l ? width >> l : 1, h = height >> l ? height >> l : 1;
        memcpy((uint8_t *)staging.mapped + off, rgba_levels[l], (size_t)w * h * 4);
        regions[l] = (VkBufferImageCopy){.bufferOffset = off,
                                         .imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, l, 0, 1},
                                         .imageExtent = {w, h, 1}};
        off += (VkDeviceSize)w * h * 4;
    }
    VkCommandBuffer cmd = begin_once(r);
    barrier(cmd, t.image, VK_IMAGE_ASPECT_COLOR_BIT, levels, VK_IMAGE_LAYOUT_UNDEFINED,
            VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_2_NONE, 0,
            VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);
    vkCmdCopyBufferToImage(cmd, staging.buf, t.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                           levels, regions);
    barrier(cmd, t.image, VK_IMAGE_ASPECT_COLOR_BIT, levels, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
            VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT,
            VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
            VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    end_once(r, cmd);
    buffer_destroy(r, &staging);

    uint32_t id = r->ntextures++;
    r->textures[id] = t;
    ((uint32_t *)r->texflags.mapped)[id] = flags;
    VkDescriptorImageInfo ii = {r->sampler, t.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkWriteDescriptorSet wr = {.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
                               .dstSet = r->dset, .dstBinding = 0, .dstArrayElement = id,
                               .descriptorCount = 1,
                               .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
                               .pImageInfo = &ii};
    vkUpdateDescriptorSets(r->dev, 1, &wr, 0, NULL);
    return id;
}

/* ---- public ------------------------------------------------------------------------- */

static bool init(Vkr *r, bool validation)
{
    if (!create_instance(r, validation))
        return false;
    if (!SDL_Vulkan_CreateSurface(r->window, r->instance, NULL, &r->surface)) {
        fprintf(stderr, "SDL_Vulkan_CreateSurface: %s\n", SDL_GetError());
        return false;
    }
    if (!pick_device(r) || !create_device(r) || !create_layouts(r) ||
        !buffer_create(r, &r->texflags, MAX_TEXTURES * sizeof(uint32_t),
                       VK_BUFFER_USAGE_STORAGE_BUFFER_BIT) ||
        !buffer_create(r, &r->sky_state, 256, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT) ||
        !buffer_create_ex(r, &r->sky_dist, SKY_DIST_SIZE, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, false) ||
        !image_create(r, &r->sky_lut, SKY_LUT_W, SKY_LUT_H, 1, SCENE_FORMAT,
                      VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                      VK_IMAGE_ASPECT_COLOR_BIT) ||
        !create_swapchain(r) || !create_pipelines(r) || !create_frames(r))
        return false;
    memset(r->texflags.mapped, 0, MAX_TEXTURES * sizeof(uint32_t));
    memset(r->sky_state.mapped, 0, 256);
    static const uint8_t white[4] = {255, 255, 255, 255};
    const uint8_t *lv[1] = {white};
    return vkr_texture_create(r, 1, 1, 1, lv) == 0 && r->ntextures == 1; /* white = id 0 */
}

Vkr *vkr_create(SDL_Window *window, bool validation)
{
    Vkr *r = calloc(1, sizeof *r);
    r->window = window;
    if (!init(r, validation)) {
        vkr_destroy(r);
        return NULL;
    }
    return r;
}

void vkr_destroy(Vkr *r)
{
    if (!r)
        return;
    if (r->dev) {
        vkDeviceWaitIdle(r->dev);
        for (int i = 0; i < FRAMES_IN_FLIGHT; i++) {
            Frame *f = &r->frames[i];
            buffer_destroy(r, &f->vbuf);
            buffer_destroy(r, &f->ubo);
            if (r->rt) {
                destroy_as(r, &f->blas, &f->blas_buf);
                destroy_as(r, &f->tlas, &f->tlas_buf);
                buffer_destroy(r, &f->scratch);
                buffer_destroy(r, &f->instances);
            }
            if (f->acquired)
                vkDestroySemaphore(r->dev, f->acquired, NULL);
            if (f->fence)
                vkDestroyFence(r->dev, f->fence, NULL);
        }
        for (uint32_t i = 0; i < r->ntextures; i++)
            image_destroy(r, &r->textures[i]);
        buffer_destroy(r, &r->texflags);
        buffer_destroy(r, &r->sky_state);
        buffer_destroy(r, &r->sky_dist);
        image_destroy(r, &r->sky_lut);
        destroy_swapchain(r);
        if (r->swapchain)
            vkDestroySwapchainKHR(r->dev, r->swapchain, NULL);
        VkPipeline pipes[] = {r->vis_pipeline, r->forward_pipeline, r->overlay_pipeline,
                              r->composite_pipeline, r->resolve_pipeline, r->deferred_pipeline,
                              r->sky_pipeline, r->sky_dist_pipeline};
        for (size_t i = 0; i < sizeof pipes / sizeof *pipes; i++)
            if (pipes[i])
                vkDestroyPipeline(r->dev, pipes[i], NULL);
        if (r->layout)
            vkDestroyPipelineLayout(r->dev, r->layout, NULL);
        if (r->sampler)
            vkDestroySampler(r->dev, r->sampler, NULL);
        if (r->point_sampler)
            vkDestroySampler(r->dev, r->point_sampler, NULL);
        if (r->clamp_sampler)
            vkDestroySampler(r->dev, r->clamp_sampler, NULL);
        if (r->dpool)
            vkDestroyDescriptorPool(r->dev, r->dpool, NULL);
        if (r->frame_pool)
            vkDestroyDescriptorPool(r->dev, r->frame_pool, NULL);
        if (r->dsl)
            vkDestroyDescriptorSetLayout(r->dev, r->dsl, NULL);
        if (r->frame_dsl)
            vkDestroyDescriptorSetLayout(r->dev, r->frame_dsl, NULL);
        if (r->pool)
            vkDestroyCommandPool(r->dev, r->pool, NULL);
        vkDestroyDevice(r->dev, NULL);
    }
    if (r->surface)
        SDL_Vulkan_DestroySurface(r->instance, r->surface, NULL);
    if (r->messenger) {
        PFN_vkDestroyDebugUtilsMessengerEXT destroy =
            (PFN_vkDestroyDebugUtilsMessengerEXT)vkGetInstanceProcAddr(
                r->instance, "vkDestroyDebugUtilsMessengerEXT");
        if (destroy)
            destroy(r->instance, r->messenger, NULL);
    }
    if (r->instance)
        vkDestroyInstance(r->instance, NULL);
    free(r);
}

const char *vkr_device_name(const Vkr *r) { return r->props.deviceName; }

/* General 4x4 inverse (column-major). */
static void mat4_inverse(const float *m, float *o)
{
    float inv[16];
    inv[0] = m[5] * m[10] * m[15] - m[5] * m[11] * m[14] - m[9] * m[6] * m[15] + m[9] * m[7] * m[14] + m[13] * m[6] * m[11] - m[13] * m[7] * m[10];
    inv[4] = -m[4] * m[10] * m[15] + m[4] * m[11] * m[14] + m[8] * m[6] * m[15] - m[8] * m[7] * m[14] - m[12] * m[6] * m[11] + m[12] * m[7] * m[10];
    inv[8] = m[4] * m[9] * m[15] - m[4] * m[11] * m[13] - m[8] * m[5] * m[15] + m[8] * m[7] * m[13] + m[12] * m[5] * m[11] - m[12] * m[7] * m[9];
    inv[12] = -m[4] * m[9] * m[14] + m[4] * m[10] * m[13] + m[8] * m[5] * m[14] - m[8] * m[6] * m[13] - m[12] * m[5] * m[10] + m[12] * m[6] * m[9];
    inv[1] = -m[1] * m[10] * m[15] + m[1] * m[11] * m[14] + m[9] * m[2] * m[15] - m[9] * m[3] * m[14] - m[13] * m[2] * m[11] + m[13] * m[3] * m[10];
    inv[5] = m[0] * m[10] * m[15] - m[0] * m[11] * m[14] - m[8] * m[2] * m[15] + m[8] * m[3] * m[14] + m[12] * m[2] * m[11] - m[12] * m[3] * m[10];
    inv[9] = -m[0] * m[9] * m[15] + m[0] * m[11] * m[13] + m[8] * m[1] * m[15] - m[8] * m[3] * m[13] - m[12] * m[1] * m[11] + m[12] * m[3] * m[9];
    inv[13] = m[0] * m[9] * m[14] - m[0] * m[10] * m[13] - m[8] * m[1] * m[14] + m[8] * m[2] * m[13] + m[12] * m[1] * m[10] - m[12] * m[2] * m[9];
    inv[2] = m[1] * m[6] * m[15] - m[1] * m[7] * m[14] - m[5] * m[2] * m[15] + m[5] * m[3] * m[14] + m[13] * m[2] * m[7] - m[13] * m[3] * m[6];
    inv[6] = -m[0] * m[6] * m[15] + m[0] * m[7] * m[14] + m[4] * m[2] * m[15] - m[4] * m[3] * m[14] - m[12] * m[2] * m[7] + m[12] * m[3] * m[6];
    inv[10] = m[0] * m[5] * m[15] - m[0] * m[7] * m[13] - m[4] * m[1] * m[15] + m[4] * m[3] * m[13] + m[12] * m[1] * m[7] - m[12] * m[3] * m[5];
    inv[14] = -m[0] * m[5] * m[14] + m[0] * m[6] * m[13] + m[4] * m[1] * m[14] - m[4] * m[2] * m[13] - m[12] * m[1] * m[6] + m[12] * m[2] * m[5];
    inv[3] = -m[1] * m[6] * m[11] + m[1] * m[7] * m[10] + m[5] * m[2] * m[11] - m[5] * m[3] * m[10] - m[9] * m[2] * m[7] + m[9] * m[3] * m[6];
    inv[7] = m[0] * m[6] * m[11] - m[0] * m[7] * m[10] - m[4] * m[2] * m[11] + m[4] * m[3] * m[10] + m[8] * m[2] * m[7] - m[8] * m[3] * m[6];
    inv[11] = -m[0] * m[5] * m[11] + m[0] * m[7] * m[9] + m[4] * m[1] * m[11] - m[4] * m[3] * m[9] - m[8] * m[1] * m[7] + m[8] * m[3] * m[5];
    inv[15] = m[0] * m[5] * m[10] - m[0] * m[6] * m[9] - m[4] * m[1] * m[10] + m[4] * m[2] * m[9] + m[8] * m[1] * m[6] - m[8] * m[2] * m[5];
    float det = m[0] * inv[0] + m[1] * inv[4] + m[2] * inv[8] + m[3] * inv[12];
    det = det != 0.0f ? 1.0f / det : 0.0f;
    for (int i = 0; i < 16; i++)
        o[i] = inv[i] * det;
}

static void fill_ubo(Vkr *r, const VkrFrame *fr, uint32_t count, FrameUBO *u)
{
    memset(u, 0, sizeof *u);
    memcpy(u->viewproj, fr->viewproj.m, sizeof u->viewproj);
    mat4_inverse(u->viewproj, u->inv_viewproj);
    u->camera[0] = fr->camera.x;
    u->camera[1] = fr->camera.y;
    u->camera[2] = fr->camera.z;
    u->camera[3] = fr->reverse_z ? 1.0f : 0.0f;
    memcpy(u->fog_color, fr->fog_color, sizeof fr->fog_color);
    u->fog_color[3] = fr->fog ? 1.0f : 0.0f;
    u->fog_params[0] = fr->fog_start;
    u->fog_params[1] = fr->fog_end;
    memcpy(u->clear_color, fr->clear, sizeof fr->clear);
    u->clear_color[3] = 1.0f;
    u->screen[0] = (float)r->extent.width;
    u->screen[1] = (float)r->extent.height;
    u->screen[2] = 1.0f / (float)r->extent.width;
    u->screen[3] = 1.0f / (float)r->extent.height;
    Vec3 sun = fr->sun_dir;
    if (sun.x == 0.0f && sun.y == 0.0f && sun.z == 0.0f)
        sun = v3(0.4f, -0.3f, 1.0f);
    sun = v3_norm(sun);
    u->sun_dir[0] = sun.x;
    u->sun_dir[1] = sun.y;
    u->sun_dir[2] = sun.z;
    bool sun_default = fr->sun_color[0] == 0.0f && fr->sun_color[1] == 0.0f && fr->sun_color[2] == 0.0f;
    for (int i = 0; i < 3; i++) {
        u->sun_color[i] = sun_default ? 3.0f : fr->sun_color[i];
        u->ambient[i] = sun_default ? 0.35f : fr->ambient[i];
    }
    u->options[0] = (uint32_t)fr->debug_view;
    u->options[1] = fr->lighting ? 1u : 0u;
    u->options[2] = fr->background_count < count ? fr->background_count : count;
    u->options[3] = fr->depth_test ? 0u : 1u;
    u->bias[0] = (float)fr->background_count;
    u->bias[1] = (float)(fr->overlay_start ? fr->overlay_start : count);
    u->bias[2] = fr->order_bias;
    u->sky[0] = fr->procedural_sky ? 1.0f : 0.0f;
    u->sky[1] = fr->sky_exposure > 0.0f ? fr->sky_exposure : 10.0f;
    u->sky[2] = fr->cloud_cover;
    u->sky[3] = fr->time;
    bool ground_default = fr->ground_albedo[0] == 0.0f && fr->ground_albedo[1] == 0.0f &&
                          fr->ground_albedo[2] == 0.0f;
    static const float grass[3] = {0.06f, 0.10f, 0.04f};
    for (int i = 0; i < 3; i++)
        u->ground_albedo[i] = ground_default ? grass[i] : fr->ground_albedo[i];
}

static void image_barrier(VkCommandBuffer cmd, VkImage img, VkImageAspectFlags aspect,
                          VkImageLayout from, VkImageLayout to)
{
    barrier(cmd, img, aspect, 1, from, to, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
            VK_ACCESS_2_MEMORY_WRITE_BIT, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
            VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT);
}

static void set_viewport(Vkr *r, VkCommandBuffer cmd)
{
    VkViewport vp = {0, 0, (float)r->extent.width, (float)r->extent.height, 0, 1};
    VkRect2D sc = {{0, 0}, r->extent};
    vkCmdSetViewport(cmd, 0, 1, &vp);
    vkCmdSetScissor(cmd, 0, 1, &sc);
}

static void push_mode(Vkr *r, VkCommandBuffer cmd, uint32_t mode)
{
    PushConstants pc = {mode};
    vkCmdPushConstants(cmd, r->layout, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT |
                                           VK_SHADER_STAGE_COMPUTE_BIT,
                       0, sizeof pc, &pc);
}

bool vkr_draw(Vkr *r, const VkrFrame *fr, const DrawVertex *verts, uint32_t count)
{
    if (r->swap_dirty && !recreate_swapchain(r))
        return true; /* minimised: skip the frame */

    Frame *f = &r->frames[r->frame_index];
    vkWaitForFences(r->dev, 1, &f->fence, VK_TRUE, UINT64_MAX);

    uint32_t img;
    VkResult acq = vkAcquireNextImageKHR(r->dev, r->swapchain, UINT64_MAX, f->acquired,
                                         VK_NULL_HANDLE, &img);
    if (acq == VK_ERROR_OUT_OF_DATE_KHR) {
        r->swap_dirty = true;
        return true;
    }
    if (acq != VK_SUCCESS && acq != VK_SUBOPTIMAL_KHR)
        return false;
    vkResetFences(r->dev, 1, &f->fence);

    VkDeviceSize need = (VkDeviceSize)count * sizeof(DrawVertex);
    if (need > f->vbuf.size) {
        VkDeviceSize size = f->vbuf.size;
        while (size < need)
            size *= 2;
        buffer_destroy(r, &f->vbuf);
        if (!buffer_create_ex(r, &f->vbuf, size, vbuf_usage(r), true))
            return false;
        write_frame_set(r, f);
    }
    if (count)
        memcpy(f->vbuf.mapped, verts, (size_t)need);
    uint32_t bg = fr->background_count < count ? fr->background_count : count;
    uint32_t end = fr->overlay_start && fr->overlay_start < count ? fr->overlay_start : count;
    if (end < bg)
        end = bg;
    /* bg..raster_end rasterised; bg..end (with the hidden parts) in the ray tracing BVH */
    uint32_t raster_end = fr->hidden_start > bg && fr->hidden_start < end ? fr->hidden_start : end;
    VkCompareOp depth_op = fr->reverse_z ? VK_COMPARE_OP_GREATER_OR_EQUAL : VK_COMPARE_OP_LESS_OR_EQUAL;

    VkCommandBuffer cmd = f->cmd;
    vkResetCommandBuffer(cmd, 0);
    VkCommandBufferBeginInfo bi = {.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
                                   .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT};
    vkBeginCommandBuffer(cmd, &bi);
    VkDescriptorSet sets[2] = {r->dset, f->set};
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, r->layout, 0, 2, sets, 0, NULL);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, r->layout, 0, 2, sets, 0, NULL);
    VkDeviceSize zero = 0;
    if (count)
        vkCmdBindVertexBuffers(cmd, 0, 1, &f->vbuf.buf, &zero);

    /* 0. sky-view LUT (procedural sky), used by the shading and forward passes */
    image_barrier(cmd, r->sky_lut.image, VK_IMAGE_ASPECT_COLOR_BIT,
                  r->sky_lut_ready ? VK_IMAGE_LAYOUT_GENERAL : VK_IMAGE_LAYOUT_UNDEFINED,
                  VK_IMAGE_LAYOUT_GENERAL);
    r->sky_lut_ready = true;
    VkMemoryBarrier2 smb = {.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2,
                            .srcStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                            .srcAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                            .dstStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
                            .dstAccessMask = VK_ACCESS_2_SHADER_READ_BIT};
    VkDependencyInfo sdi = {.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO,
                            .memoryBarrierCount = 1, .pMemoryBarriers = &smb};
    if (fr->procedural_sky || fr->lighting) {
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, r->sky_pipeline);
        vkCmdDispatch(cmd, (SKY_LUT_W + 7) / 8, (SKY_LUT_H + 7) / 8, 1);
        vkCmdPipelineBarrier2(cmd, &sdi);
    }
    if (fr->lighting) { /* importance sampling CDFs + irradiance from the new LUT */
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, r->sky_dist_pipeline);
        vkCmdDispatch(cmd, 1, 1, 1);
        vkCmdPipelineBarrier2(cmd, &sdi);
    }

    /* ray tracing: acceleration structures over this frame's world triangles */
    bool tlas_valid = fr->lighting && build_accel(r, f, cmd, bg, end - bg);
    fill_ubo(r, fr, count, f->ubo.mapped);
    {
        FrameUBO *u = f->ubo.mapped;
        u->rt[0] = r->frame_counter++;
        u->rt[1] = tlas_valid ? 1u : 0u;
        u->rt[2] = bg / 3;
    }

    /* 1. visibility buffer: triangle ids + depth */
    image_barrier(cmd, r->vis.image, VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_LAYOUT_UNDEFINED,
                  VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL);
    image_barrier(cmd, r->depth.image, VK_IMAGE_ASPECT_DEPTH_BIT, VK_IMAGE_LAYOUT_UNDEFINED,
                  VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL);
    {
        VkRenderingAttachmentInfo color = {
            .sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO, .imageView = r->vis.view,
            .imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
            .loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR, .storeOp = VK_ATTACHMENT_STORE_OP_STORE,
            .clearValue.color = {.uint32 = {0, 0, 0, 0}}};
        VkRenderingAttachmentInfo depth = {
            .sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO, .imageView = r->depth.view,
            .imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
            .loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR, .storeOp = VK_ATTACHMENT_STORE_OP_STORE,
            .clearValue.depthStencil = {fr->reverse_z ? 0.0f : 1.0f, 0}};
        VkRenderingInfo ri = {.sType = VK_STRUCTURE_TYPE_RENDERING_INFO,
                              .renderArea = {{0, 0}, r->extent}, .layerCount = 1,
                              .colorAttachmentCount = 1, .pColorAttachments = &color,
                              .pDepthAttachment = &depth};
        vkCmdBeginRendering(cmd, &ri);
        set_viewport(r, cmd);
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, r->vis_pipeline);
        push_mode(r, cmd, 0);
        if (bg) { /* sky, horizon: behind everything */
            vkCmdSetDepthTestEnable(cmd, VK_FALSE);
            vkCmdSetDepthWriteEnable(cmd, VK_FALSE);
            vkCmdSetDepthCompareOp(cmd, depth_op);
            vkCmdDraw(cmd, bg, 1, 0, 0);
        }
        if (raster_end > bg) {
            /* without depth testing (painter's order), still record the last depth drawn */
            vkCmdSetDepthTestEnable(cmd, VK_TRUE);
            vkCmdSetDepthWriteEnable(cmd, VK_TRUE);
            vkCmdSetDepthCompareOp(cmd, fr->depth_test ? depth_op : VK_COMPARE_OP_ALWAYS);
            vkCmdDraw(cmd, raster_end - bg, 1, bg, 0);
        }
        vkCmdEndRendering(cmd);
    }

    /* 2. G-buffer resolve */
    image_barrier(cmd, r->vis.image, VK_IMAGE_ASPECT_COLOR_BIT,
                  VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_GENERAL);
    image_barrier(cmd, r->depth.image, VK_IMAGE_ASPECT_DEPTH_BIT,
                  VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL);
    for (int i = 0; i < GBUFFER_COUNT; i++)
        image_barrier(cmd, r->gbuffer[i].image, VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_LAYOUT_UNDEFINED,
                      VK_IMAGE_LAYOUT_GENERAL);
    uint32_t gx = (r->extent.width + 7) / 8, gy = (r->extent.height + 7) / 8;
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, r->resolve_pipeline);
    vkCmdDispatch(cmd, gx, gy, 1);

    /* 3. deferred shading -> HDR scene colour */
    VkMemoryBarrier2 mb = {.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2,
                           .srcStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                           .srcAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                           .dstStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                           .dstAccessMask = VK_ACCESS_2_SHADER_STORAGE_READ_BIT};
    VkDependencyInfo di = {.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO, .memoryBarrierCount = 1,
                           .pMemoryBarriers = &mb};
    vkCmdPipelineBarrier2(cmd, &di);
    image_barrier(cmd, r->scene.image, VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_LAYOUT_UNDEFINED,
                  VK_IMAGE_LAYOUT_GENERAL);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, r->deferred_pipeline);
    vkCmdDispatch(cmd, gx, gy, 1);

    /* 4. translucent polygons, in submission order, over the shaded scene */
    image_barrier(cmd, r->scene.image, VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_LAYOUT_GENERAL,
                  VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL);
    {
        VkRenderingAttachmentInfo color = {
            .sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO, .imageView = r->scene.view,
            .imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
            .loadOp = VK_ATTACHMENT_LOAD_OP_LOAD, .storeOp = VK_ATTACHMENT_STORE_OP_STORE};
        VkRenderingAttachmentInfo depth = {
            .sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO, .imageView = r->depth.view,
            .imageLayout = VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
            .loadOp = VK_ATTACHMENT_LOAD_OP_LOAD, .storeOp = VK_ATTACHMENT_STORE_OP_NONE};
        VkRenderingInfo ri = {.sType = VK_STRUCTURE_TYPE_RENDERING_INFO,
                              .renderArea = {{0, 0}, r->extent}, .layerCount = 1,
                              .colorAttachmentCount = 1, .pColorAttachments = &color,
                              .pDepthAttachment = &depth};
        vkCmdBeginRendering(cmd, &ri);
        set_viewport(r, cmd);
        if (raster_end > bg) {
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, r->forward_pipeline);
            push_mode(r, cmd, 0);
            /* painter's mode: forward.frag compares submission order with the visibility id */
            vkCmdSetDepthTestEnable(cmd, fr->depth_test);
            vkCmdSetDepthWriteEnable(cmd, VK_FALSE);
            vkCmdSetDepthCompareOp(cmd, depth_op);
            vkCmdDraw(cmd, raster_end - bg, 1, bg, 0);
        }
        vkCmdEndRendering(cmd);
    }

    /* 5. composite to the swapchain, 6. 2D overlay */
    image_barrier(cmd, r->scene.image, VK_IMAGE_ASPECT_COLOR_BIT,
                  VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    barrier(cmd, r->images[img], VK_IMAGE_ASPECT_COLOR_BIT, 1, VK_IMAGE_LAYOUT_UNDEFINED,
            VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
            VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, 0,
            VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
            VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
    {
        VkRenderingAttachmentInfo color = {
            .sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO, .imageView = r->views[img],
            .imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
            .loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE, .storeOp = VK_ATTACHMENT_STORE_OP_STORE};
        VkRenderingInfo ri = {.sType = VK_STRUCTURE_TYPE_RENDERING_INFO,
                              .renderArea = {{0, 0}, r->extent}, .layerCount = 1,
                              .colorAttachmentCount = 1, .pColorAttachments = &color};
        vkCmdBeginRendering(cmd, &ri);
        set_viewport(r, cmd);
        vkCmdSetDepthTestEnable(cmd, VK_FALSE);
        vkCmdSetDepthWriteEnable(cmd, VK_FALSE);
        vkCmdSetDepthCompareOp(cmd, depth_op);
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, r->composite_pipeline);
        vkCmdDraw(cmd, 3, 1, 0, 0);
        if (end < count) {
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, r->overlay_pipeline);
            push_mode(r, cmd, 1);
            vkCmdDraw(cmd, count - end, 1, end, 0);
        }
        vkCmdEndRendering(cmd);
    }

    Buffer capture = {0};
    if (fr->capture_path &&
        buffer_create(r, &capture, (VkDeviceSize)r->extent.width * r->extent.height * 4,
                      VK_BUFFER_USAGE_TRANSFER_DST_BIT)) {
        barrier(cmd, r->images[img], VK_IMAGE_ASPECT_COLOR_BIT, 1,
                VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT, VK_PIPELINE_STAGE_2_COPY_BIT,
                VK_ACCESS_2_TRANSFER_READ_BIT);
        VkBufferImageCopy reg = {.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1},
                                 .imageExtent = {r->extent.width, r->extent.height, 1}};
        vkCmdCopyImageToBuffer(cmd, r->images[img], VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                               capture.buf, 1, &reg);
        barrier(cmd, r->images[img], VK_IMAGE_ASPECT_COLOR_BIT, 1,
                VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR,
                VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT,
                VK_PIPELINE_STAGE_2_NONE, 0);
    } else {
        barrier(cmd, r->images[img], VK_IMAGE_ASPECT_COLOR_BIT, 1,
                VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR,
                VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT, VK_PIPELINE_STAGE_2_NONE, 0);
    }
    vkEndCommandBuffer(cmd);

    VkPipelineStageFlags wait_stage = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    VkSubmitInfo si = {.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO, .waitSemaphoreCount = 1,
                       .pWaitSemaphores = &f->acquired, .pWaitDstStageMask = &wait_stage,
                       .commandBufferCount = 1, .pCommandBuffers = &cmd,
                       .signalSemaphoreCount = 1, .pSignalSemaphores = &r->rendered[img]};
    VK_CHECK(vkQueueSubmit(r->queue, 1, &si, f->fence));
    if (capture.buf) {
        vkWaitForFences(r->dev, 1, &f->fence, VK_TRUE, UINT64_MAX);
        uint8_t *px = capture.mapped;
        size_t n = (size_t)r->extent.width * r->extent.height;
        if (r->swap_format == VK_FORMAT_B8G8R8A8_UNORM || r->swap_format == VK_FORMAT_B8G8R8A8_SRGB)
            for (size_t i = 0; i < n; i++) {
                uint8_t t = px[i * 4];
                px[i * 4] = px[i * 4 + 2];
                px[i * 4 + 2] = t;
            }
        for (size_t i = 0; i < n; i++)
            px[i * 4 + 3] = 255;
        stbi_write_png(fr->capture_path, (int)r->extent.width, (int)r->extent.height, 4, px,
                       (int)r->extent.width * 4);
        buffer_destroy(r, &capture);
    }
    VkPresentInfoKHR pi = {.sType = VK_STRUCTURE_TYPE_PRESENT_INFO_KHR,
                           .waitSemaphoreCount = 1, .pWaitSemaphores = &r->rendered[img],
                           .swapchainCount = 1, .pSwapchains = &r->swapchain,
                           .pImageIndices = &img};
    VkResult pres = vkQueuePresentKHR(r->queue, &pi);
    if (pres == VK_ERROR_OUT_OF_DATE_KHR || pres == VK_SUBOPTIMAL_KHR)
        r->swap_dirty = true;
    else if (pres != VK_SUCCESS)
        return false;
    r->frame_index = (r->frame_index + 1) % FRAMES_IN_FLIGHT;
    return true;
}
