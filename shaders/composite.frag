#version 450
/* HDR scene colour -> swapchain. The original art is authored for non-linear output and is
 * shown as is (exposure 1, no curve) until the lighting is physically based. */
layout(set = 1, binding = 6) uniform sampler2D scene_tex;
layout(location = 0) out vec4 out_color;

void main()
{
    vec3 c = texelFetch(scene_tex, ivec2(gl_FragCoord.xy), 0).rgb;
    out_color = vec4(clamp(c, 0.0, 1.0), 1.0);
}
