#include "vkr.h"

#include <SDL3/SDL_vulkan.h>
#include <vulkan/vulkan.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "third_party/stb_image_write.h"

#define FRAMES_IN_FLIGHT 2
#define MAX_TEXTURES 4096
#define MAX_SWAP_IMAGES 8

static const uint32_t poly_vert_spv[] =
#include "poly.vert.inc"
;
static const uint32_t poly_frag_spv[] =
#include "poly.frag.inc"
;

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

typedef struct Frame {
    VkCommandBuffer cmd;
    VkSemaphore acquired;
    VkFence fence;
    Buffer vbuf;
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
    Texture depth;
    VkFormat depth_format;
    bool swap_dirty;

    VkDescriptorSetLayout dsl;
    VkDescriptorPool dpool;
    VkDescriptorSet dset;
    VkPipelineLayout layout;
    VkPipeline pipeline;
    VkSampler sampler;

    Texture textures[MAX_TEXTURES];
    uint32_t ntextures;

    Frame frames[FRAMES_IN_FLIGHT];
    uint32_t frame_index;
};

typedef struct PushConstants {
    float viewproj[16];
    float camera[4];
    float fog_color[4];
    float fog_params[4];
    float bias[4]; /* x first vertex, y end vertex, z per-vertex depth scale */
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

static bool buffer_create(Vkr *r, Buffer *b, VkDeviceSize size, VkBufferUsageFlags usage)
{
    memset(b, 0, sizeof *b);
    VkBufferCreateInfo bi = {.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO,
                             .size = size, .usage = usage,
                             .sharingMode = VK_SHARING_MODE_EXCLUSIVE};
    VK_CHECK(vkCreateBuffer(r->dev, &bi, NULL, &b->buf));
    VkMemoryRequirements req;
    vkGetBufferMemoryRequirements(r->dev, b->buf, &req);
    VkMemoryAllocateInfo ai = {.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
                               .allocationSize = req.size,
                               .memoryTypeIndex = find_memory(r, req.memoryTypeBits,
                                   VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                                   VK_MEMORY_PROPERTY_HOST_COHERENT_BIT)};
    VK_CHECK(vkAllocateMemory(r->dev, &ai, NULL, &b->mem));
    VK_CHECK(vkBindBufferMemory(r->dev, b->buf, b->mem, 0));
    VK_CHECK(vkMapMemory(r->dev, b->mem, 0, size, 0, &b->mapped));
    b->size = size;
    return true;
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
    const char *ext[] = {VK_KHR_SWAPCHAIN_EXTENSION_NAME};
    VkDeviceCreateInfo ci = {.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO, .pNext = &f,
                             .queueCreateInfoCount = 1, .pQueueCreateInfos = &qi,
                             .enabledExtensionCount = 1, .ppEnabledExtensionNames = ext};
    VK_CHECK(vkCreateDevice(r->phys, &ci, NULL, &r->dev));
    vkGetDeviceQueue(r->dev, r->qfamily, 0, &r->queue);
    VkCommandPoolCreateInfo pi = {.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO,
                                  .flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT,
                                  .queueFamilyIndex = r->qfamily};
    VK_CHECK(vkCreateCommandPool(r->dev, &pi, NULL, &r->pool));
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
    image_destroy(r, &r->depth);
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
    r->depth_format = VK_FORMAT_D32_SFLOAT;
    if (!image_create(r, &r->depth, ext.width, ext.height, 1, r->depth_format,
                      VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, VK_IMAGE_ASPECT_DEPTH_BIT))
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

/* ---- pipeline / descriptors ----------------------------------------------------------- */

static bool create_pipeline(Vkr *r)
{
    VkDescriptorBindingFlags bflags = VK_DESCRIPTOR_BINDING_PARTIALLY_BOUND_BIT |
                                      VK_DESCRIPTOR_BINDING_UPDATE_AFTER_BIND_BIT;
    VkDescriptorSetLayoutBindingFlagsCreateInfo bfi = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_BINDING_FLAGS_CREATE_INFO,
        .bindingCount = 1, .pBindingFlags = &bflags};
    VkDescriptorSetLayoutBinding b = {.binding = 0,
                                      .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
                                      .descriptorCount = MAX_TEXTURES,
                                      .stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT};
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

    VkPushConstantRange pcr = {VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0,
                               sizeof(PushConstants)};
    VkPipelineLayoutCreateInfo pli = {.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
                                      .setLayoutCount = 1, .pSetLayouts = &r->dsl,
                                      .pushConstantRangeCount = 1, .pPushConstantRanges = &pcr};
    VK_CHECK(vkCreatePipelineLayout(r->dev, &pli, NULL, &r->layout));

    VkShaderModule vs, fs;
    VkShaderModuleCreateInfo smi = {.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO,
                                    .codeSize = sizeof poly_vert_spv, .pCode = poly_vert_spv};
    VK_CHECK(vkCreateShaderModule(r->dev, &smi, NULL, &vs));
    smi.codeSize = sizeof poly_frag_spv;
    smi.pCode = poly_frag_spv;
    VK_CHECK(vkCreateShaderModule(r->dev, &smi, NULL, &fs));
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
        .sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO,
        .vertexBindingDescriptionCount = 1, .pVertexBindingDescriptions = &vb,
        .vertexAttributeDescriptionCount = 4, .pVertexAttributeDescriptions = va};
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
        .depthTestEnable = VK_TRUE, .depthWriteEnable = VK_TRUE,
        .depthCompareOp = VK_COMPARE_OP_LESS_OR_EQUAL};
    VkPipelineColorBlendAttachmentState cba = {
        .blendEnable = VK_TRUE,
        .srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA,
        .dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA,
        .colorBlendOp = VK_BLEND_OP_ADD,
        .srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE,
        .dstAlphaBlendFactor = VK_BLEND_FACTOR_ZERO,
        .alphaBlendOp = VK_BLEND_OP_ADD,
        .colorWriteMask = 0xf};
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
        .colorAttachmentCount = 1, .pColorAttachmentFormats = &r->swap_format,
        .depthAttachmentFormat = r->depth_format};
    VkGraphicsPipelineCreateInfo gpi = {
        .sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO, .pNext = &rinfo,
        .stageCount = 2, .pStages = stages, .pVertexInputState = &vi,
        .pInputAssemblyState = &ia, .pViewportState = &vps, .pRasterizationState = &rs,
        .pMultisampleState = &ms, .pDepthStencilState = &ds, .pColorBlendState = &cb,
        .pDynamicState = &dy, .layout = r->layout};
    VkResult res = vkCreateGraphicsPipelines(r->dev, VK_NULL_HANDLE, 1, &gpi, NULL, &r->pipeline);
    vkDestroyShaderModule(r->dev, vs, NULL);
    vkDestroyShaderModule(r->dev, fs, NULL);
    VK_CHECK(res);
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
        if (!buffer_create(r, &f->vbuf, 4u << 20, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT))
            return false;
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
            VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
            VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    end_once(r, cmd);
    buffer_destroy(r, &staging);

    uint32_t id = r->ntextures++;
    r->textures[id] = t;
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
    if (!pick_device(r) || !create_device(r) || !create_swapchain(r) || !create_pipeline(r) ||
        !create_frames(r))
        return false;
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
            if (f->acquired)
                vkDestroySemaphore(r->dev, f->acquired, NULL);
            if (f->fence)
                vkDestroyFence(r->dev, f->fence, NULL);
        }
        for (uint32_t i = 0; i < r->ntextures; i++)
            image_destroy(r, &r->textures[i]);
        destroy_swapchain(r);
        if (r->swapchain)
            vkDestroySwapchainKHR(r->dev, r->swapchain, NULL);
        if (r->pipeline)
            vkDestroyPipeline(r->dev, r->pipeline, NULL);
        if (r->layout)
            vkDestroyPipelineLayout(r->dev, r->layout, NULL);
        if (r->sampler)
            vkDestroySampler(r->dev, r->sampler, NULL);
        if (r->dpool)
            vkDestroyDescriptorPool(r->dev, r->dpool, NULL);
        if (r->dsl)
            vkDestroyDescriptorSetLayout(r->dev, r->dsl, NULL);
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
        if (!buffer_create(r, &f->vbuf, size, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT))
            return false;
    }
    if (count)
        memcpy(f->vbuf.mapped, verts, (size_t)need);

    VkCommandBuffer cmd = f->cmd;
    vkResetCommandBuffer(cmd, 0);
    VkCommandBufferBeginInfo bi = {.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
                                   .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT};
    vkBeginCommandBuffer(cmd, &bi);

    barrier(cmd, r->images[img], VK_IMAGE_ASPECT_COLOR_BIT, 1, VK_IMAGE_LAYOUT_UNDEFINED,
            VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
            VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, 0,
            VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
            VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
    barrier(cmd, r->depth.image, VK_IMAGE_ASPECT_DEPTH_BIT, 1, VK_IMAGE_LAYOUT_UNDEFINED,
            VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
            VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
            VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
            VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
            VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);

    VkRenderingAttachmentInfo color = {
        .sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO, .imageView = r->views[img],
        .imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
        .loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR, .storeOp = VK_ATTACHMENT_STORE_OP_STORE,
        .clearValue.color = {{fr->clear[0], fr->clear[1], fr->clear[2], 1.0f}}};
    VkRenderingAttachmentInfo depth = {
        .sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO, .imageView = r->depth.view,
        .imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
        .loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR, .storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE,
        .clearValue.depthStencil = {fr->reverse_z ? 0.0f : 1.0f, 0}};
    VkRenderingInfo ri = {.sType = VK_STRUCTURE_TYPE_RENDERING_INFO,
                          .renderArea = {{0, 0}, r->extent}, .layerCount = 1,
                          .colorAttachmentCount = 1, .pColorAttachments = &color,
                          .pDepthAttachment = &depth};
    vkCmdBeginRendering(cmd, &ri);

    VkViewport vp = {0, 0, (float)r->extent.width, (float)r->extent.height, 0, 1};
    VkRect2D sc = {{0, 0}, r->extent};
    vkCmdSetViewport(cmd, 0, 1, &vp);
    vkCmdSetScissor(cmd, 0, 1, &sc);
    vkCmdSetDepthTestEnable(cmd, fr->depth_test);
    vkCmdSetDepthWriteEnable(cmd, fr->depth_test);
    VkCompareOp depth_op = fr->reverse_z ? VK_COMPARE_OP_GREATER_OR_EQUAL : VK_COMPARE_OP_LESS_OR_EQUAL;
    vkCmdSetDepthCompareOp(cmd, depth_op);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, r->pipeline);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, r->layout, 0, 1, &r->dset, 0,
                            NULL);
    PushConstants pc;
    memcpy(pc.viewproj, fr->viewproj.m, sizeof pc.viewproj);
    pc.camera[0] = fr->camera.x;
    pc.camera[1] = fr->camera.y;
    pc.camera[2] = fr->camera.z;
    pc.camera[3] = 0;
    pc.fog_color[0] = fr->fog_color[0];
    pc.fog_color[1] = fr->fog_color[1];
    pc.fog_color[2] = fr->fog_color[2];
    pc.fog_color[3] = fr->fog ? 1.0f : 0.0f;
    pc.fog_params[0] = fr->fog_start;
    pc.fog_params[1] = fr->fog_end;
    pc.fog_params[2] = pc.fog_params[3] = 0;
    pc.bias[0] = (float)fr->background_count;
    pc.bias[1] = (float)(fr->overlay_start ? fr->overlay_start : count);
    pc.bias[2] = fr->order_bias;
    pc.bias[3] = 0.0f;
    vkCmdPushConstants(cmd, r->layout, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                       0, sizeof pc, &pc);
    if (count) {
        VkDeviceSize zero = 0;
        vkCmdBindVertexBuffers(cmd, 0, 1, &f->vbuf.buf, &zero);
        uint32_t bg = fr->background_count < count ? fr->background_count : count;
        if (bg) {
            vkCmdSetDepthTestEnable(cmd, VK_FALSE);
            vkCmdSetDepthWriteEnable(cmd, VK_FALSE);
            vkCmdDraw(cmd, bg, 1, 0, 0);
            vkCmdSetDepthTestEnable(cmd, fr->depth_test);
            vkCmdSetDepthWriteEnable(cmd, fr->depth_test);
        }
        uint32_t end = fr->overlay_start && fr->overlay_start < count ? fr->overlay_start : count;
        if (end > bg)
            vkCmdDraw(cmd, end - bg, 1, bg, 0);
        if (end < count) { /* 2D overlay: identity transform, no depth, no fog */
            PushConstants op = pc;
            memset(op.viewproj, 0, sizeof op.viewproj);
            op.viewproj[0] = op.viewproj[5] = op.viewproj[10] = op.viewproj[15] = 1.0f;
            op.fog_color[3] = 0.0f;
            op.bias[2] = 0.0f;
            vkCmdPushConstants(cmd, r->layout, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                               0, sizeof op, &op);
            vkCmdSetDepthTestEnable(cmd, VK_FALSE);
            vkCmdSetDepthWriteEnable(cmd, VK_FALSE);
            vkCmdDraw(cmd, count - end, 1, end, 0);
        }
    }
    vkCmdEndRendering(cmd);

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
