# Modernization guide

What we change compared with the 1998 game, what we must not change, and how each subsystem
should be built so it runs on current hardware and on every platform.

**Guiding rule:** the simulation is sacred, the presentation is free. The boundary is the
**sim interface**. Inputs go in (steering, throttle, brake, clutch, gear requests, at the
original resolution and filtering) and car/world state comes out each tick. Everything
outside that boundary may be modern. Everything inside reproduces the original.

## 1. Architecture target

```
            ┌──────────────── platform (SDL3) ─────────────────┐
 devices ─▶ │ input → control mapping (deadzones, curves, FFB) │
            └───────────────┬─────────────────────▲────────────┘
                            │ controls (per tick) │ FFB forces
                     ┌──────▼─────────────────────┴──────┐
                     │ race/ simulation: fixed tick,     │  ← faithful, deterministic,
                     │ physics, AI, rules, track model   │    no platform/GPU deps
                     └──────┬────────────────────────────┘
                            │ state snapshots (prev, cur)
       ┌────────────────────┼──────────────────────┐
  render/ (Vulkan)       audio/ (SDL audio)     ui/ (front-end)
  interpolates           engine synthesis       scalable layouts
```

* Main loop: accumulate real time and run as many fixed sim ticks as are due. Then render
  once, interpolating transforms between the last two snapshots. Sim rate and frame rate
  are independent: 36 fps lock-step is gone, and 144/240 Hz displays get smooth motion.
* The sim takes no input except through the per-tick control struct. That keeps replays and
  multiplayer deterministic.
* `gplcore` + `race/` must build with no SDL/Vulkan, so they can run headless for tests,
  differential checks, and replay tools.

## 2. Platforms

| Platform | Graphics | Notes |
|---|---|---|
| Linux x86-64/arm64 | Vulkan | dev platform, Wayland + X11 via SDL3 |
| Windows x86-64/arm64 | Vulkan | MSVC and MinGW should both build. No POSIX in shared code |
| macOS arm64/x86-64 | Vulkan via MoltenVK | enable `VK_KHR_portability_enumeration`/`portability_subset`. No 32-bit, so the i386 bootstrap/oracle (`src/sim`) never runs here |

Portability checklist for every change:
* File access only through `core/fs` (game-relative, case-insensitive, `\` or `/`). Original
  data uses DOS names in mixed case, so never `fopen` a game path directly.
* User data (settings, profiles, setups, replays written by us) goes in an SDL pref path
  (`SDL_GetPrefPath`), not in the game directory, unless we're writing original-format files
  the user wants next to the game (setups/replays). Make that a setting.
* No `long`-sized on-disk fields, no struct-cast parsing, explicit LE reads.
* Threads, timers, and dynamic loading go through SDL3.
* CMake: no Linux-only flags without a platform guard. (`-Wall -Wextra` is currently global.
  Wrap it for MSVC when adding Windows CI.)

## 3. Rendering (`src/render`, `src/scene`)

Today: Vulkan 1.3, the PRIM interpreter's triangle stream (bindless textures), with optional
depth test (reversed-Z plus a per-polygon order bias for coplanar decals), fog, LOD toggle.
The target is a fully physically based engine. The frame (`src/render/vkr.c`) is
deferred:

1. **Visibility buffer** (graphics): every opaque fragment writes its triangle index + 1
   (R32_UINT) and depth. Sky/horizon first without depth.
2. **G-buffer resolve** (compute, `resolve.comp`): per pixel, fetch the triangle's three
   vertices from the vertex buffer (bound as a storage buffer), compute perspective-correct
   barycentrics and their screen derivatives (`textureGrad`), and write a `GSurface`.
3. **Deferred shading** (compute, `deferred.comp`): G-buffer + depth → HDR (RGBA16F) scene
   colour. Applies fog and the debug views. Has a GGX/Smith/Schlick sun + ambient model,
   used for `SHADING_PBR` surfaces (and for everything with the PBR preview on).
4. **Forward pass**: fragments that need blending, in submission order, over the shaded
   scene: polygons with vertex alpha < 1 or soft-alpha textures, plus *partly covered
   fragments* of cut-out textures (filtered edges, distant fence mips), so they blend like
   the original instead of aliasing under an alpha test. `vis.frag` and `forward.frag`
   sample identically, so each fragment lands in exactly one pass. In painter's mode (no
   depth test) a forward fragment is hidden when the visibility id names a later polygon.
5. **Composite** to the swapchain (no tone curve yet: the original art is authored for
   non-linear output), then the 2D overlay.

**Procedural sky** (`shaders/sky.glsl`, `sky.comp`; `VkrFrame.procedural_sky`, on by
default in gpldrive/gplview, `K` toggles back to the track's `sky.3do`/`horiz.3do`). The
original sky is a flat-coloured dome plus an octagonal ring at 10 km carrying photographed
cloud panoramas (`page03*.mip`), a cap at 2 km (`skyindex.mip`) and a ground plane at
−200 m. It is replaced by:
* a single-scattering Earth atmosphere (Rayleigh, Mie, ozone; Hillaire 2020 constants)
  integrated each frame into a 192×108 sky-view LUT (square-root elevation mapping around
  the horizon, azimuth relative to the sun), with a planet ground of configurable albedo
  below the horizon and a crude isotropic multiple-scattering term;
* the sun: a disc of the true mean apparent radius (0.2666°, solid angle 6.80e-5 sr),
  radiance = transmitted illuminance / solid angle, limb-darkened with the linear law
  1 − u(1 − μ) (u = 0.50/0.58/0.72 for red/green/blue) and normalised by 1 − u/3 so the
  disc integrates exactly to the sun's irradiance; float-precise angle tests (asin of the
  cross product), anti-aliased edge;
* one procedural cloud layer (fBm, 1.8 km up, drifting with `VkrFrame.time`, coverage
  `cloud_cover`), lit by the sun transmittance and the zenith radiance;
* exposure + a soft shoulder + sRGB encoding to display values, because the rest of the frame
  is still display-referred. Moves to the composite pass once lighting is linear.
Fog takes the sky's horizon colour along the view azimuth, so distant scenery fades into
the sky behind it (deferred and forward passes). Sun direction: `VkrFrame.sun_dir`
(gpldrive `GPLDRIVE_SUN="az,el"`, gplview `--sun AZ EL`). Next: aerial perspective in place
of the linear fog, sky ambient for the PBR lighting.

**Lighting** (`VkrFrame.lighting`; gpldrive `L`, on by default; gplview `--lighting`/`R`,
which also turns the depth test on: in painter's order an overdrawn lower surface would be
shadowed by the one hiding it). Lambertian surfaces, albedo = texture × vertex colour
decoded from sRGB, lit by the procedural sky. `objdraw` then runs with
`DrawContext.unlit` (no fake per-vertex lighting) and emits vertex normals
(`DrawVertex.normal`, packed snorm 10:10:10, interpolated by the resolve pass). Per pixel,
the incoming light is split into the atmosphere (sky-view LUT) and the sun disc, with
one sample of each:
* **sun**: a direction in the disc drawn in proportion to its limb-darkened radiance
  (radial CDF inverted by Newton steps; `sample_sun`/`sun_pdf`), so the estimator is
  nearly constant (a uniform disc sample made sunlit areas noisy). Soft shadows follow from
  the disc's true size;
* **sky**: one direction, chosen by one-sample MIS (balance heuristic, 50/50) between
  importance sampling of the sky (`sky_dist.comp` builds a marginal/conditional CDF over
  the sky-view LUT texels each frame, weight = luminance × solid angle; `sky_sample` /
  `sky_pdf` in `sky.glsl`) and cosine sampling. Pure sky sampling leaves surfaces that face
  away from the bright sky with mostly wasted samples. Estimator
  `L·cos·V / (½p_sky + ½p_cos)`. When it lands in the sun's disc it also carries the sun.

The sun part therefore has two strategies, combined with the balance heuristic: each
sample adds `L_sun·cos·V / (p_sun + p_mix)`. Checked: the sunlit irradiance is unchanged
(the disc integrates to the same illuminance), the disc measures 7.5 px at 60°/900 px
(7.3 px expected).

Visibility uses **hardware ray tracing** (`VK_KHR_acceleration_structure` +
`VK_KHR_ray_query`): every frame a BLAS is built straight from the frame's vertex buffer
(world triangles, background and overlay excluded; prefer-fast-build) under a one-instance
TLAS. The original's camera-side plane tests (`P3_BSP_FRONT`/`_2`/`_3`/`_3B`) leave out
faces turned away from the camera (e.g. a tyre's far sidewall), which the sun still sees:
`objdraw` walks those skipped branches into `DrawContext.hidden`, and the front ends append
that list after the world (`VkrFrame.hidden_start`). It goes into the BVH only, never
rasterised, so the raster output stays the original's. Geometry is non-opaque, so `raytrace.glsl` alpha-tests cut-out and translucent
polygons (fences cast fence shadows) and skips the shading triangle itself. Ray origins
come from the exact view-ray/triangle-plane intersection, offset along the face normal.
Translucent polygons (forward pass) get the sun with a shadow ray plus the sky irradiance
(unshadowed; `sky_dist.comp` integrates it for up/down-facing surfaces). Devices without
ray queries (MoltenVK today, or `GPL_NO_RT=1`) use shader variants built without `USE_RT`
(`deferred.comp`/`forward.frag` compiled twice): the same lighting, no shadows. Light is
direct only (no bounces), so occluded sky samples are black. With one sample per pixel and
no accumulation or denoiser yet, the image is noisy in shade. Exposure default 10 for
sky and surfaces alike (`VkrFrame.sky_exposure`, `GPLDRIVE_EXPOSURE`). Next: temporal
accumulation + denoising, one bounce, materials beyond Lambert, albedo without the art's
baked lighting. Debug view 7 shows the lighting on a grey albedo.

**Changing the G-buffer:** the targets are listed once in `shaders/gbuffer_layout.h`
(X-macro used by both `vkr.c` and the GLSL). The packing lives only in
`shaders/gbuffer.glsl` (`gbuffer_store` / `gbuffer_load`), so edit the list, those two
functions and, if needed, the `GSurface` struct. Today: albedo+alpha (RGBA8), world normal +
shading model (RGBA16F), roughness/metallic/ao/specular (RGBA8), emissive (RGBA16F).

Current state is visual parity: the original art has its lighting baked into vertex
colours, so every surface is `SHADING_UNLIT` (albedo = texture × vertex colour) with a face
normal. Next steps: smooth normals in `DrawVertex` (3DO NORM data), unlit albedo from
`objdraw`, material assignment per texture, then real lighting and tone mapping.
Debug views (`VkrFrame.debug_view`, `G` in gpldrive): albedo, normal, material, depth,
triangle ids, shading model.

Keep faithful: geometry, textures, colours, colormaps, LOD switch semantics, animated
switches, and track cell visibility. These define what the track *is*.

Modernise (each behind a setting, with "original" available where it makes sense):
* Arbitrary resolution, HiDPI, uncapped/high refresh with vsync/mailbox, MSAA or
  alpha-to-coverage for the sprite/tree cards.
* Correct FOV for widescreen and triple screens (per-monitor view frustums), and a seat
  position/FOV calculator.
* Depth buffer instead of painter's sorting (already a toggle). Watch for coplanar decals
  (road markings, kerbs), which may need depth bias or keeping their submission order.
* Mip filtering/anisotropy, sRGB-correct blending, optional texture upscaling packs loaded
  by name.
* Later/optional: shadows, better sky, mirrors at full rate, VR (OpenXR).
* The original polygon types (flat/gouraud/textured ± additive specular) map onto one
  pipeline with flags. Keep the 2D blit path (UI, HUD, sprites) separate.

Performance target: the whole frame should take well under 1 ms of CPU at typical grid
sizes. Cache per-object transformed data where the PRIM semantics allow it (vertex cache
rules in `ARCHITECTURE.md`).

## 4. Input & force feedback (M6, `src/platform`)

The original reads joysticks through WINMM/DirectInput 5 with a handful of axes and
`*.ini` calibration. We use SDL3 Joystick/Gamepad + Haptic:
* Arbitrary devices: wheels (Logitech, Thrustmaster, Fanatec, Moza, Simucube…), separate
  pedal sets and shifters (H-pattern, sequential), handbrake/button boxes. Bind any axis or
  button from any device to any control. Keep the bindings in our own config file, keyed by
  device GUID.
* Per-axis calibration, deadzone, linearity curve, combined/split pedals, inverted axes.
* Gamepads: steering assist curves are a *mapping* feature (input side). They must not
  touch the physics. Document clearly that the sim is unchanged.
* **Map controls onto the original input domain.** Find out (from the decompilation) how
  the original quantises and filters steering/pedals, including any speed-sensitive
  steering, and feed the sim exactly that. `TODO(verify)` before M6.
* Force feedback: compute forces from sim state (self-aligning torque from front tyre
  forces, kerbs, collisions) at sim rate, and output them through SDL Haptic (constant +
  periodic + spring/damper) at the device's rate. Start from what the original FFB does,
  then offer a higher-fidelity mode. FFB is presentation, so it may improve.
* Hot-plug support, and never crash or stall when a device disappears.

## 5. Audio (M9, `src/audio`)

The original uses Miles Sound System: sample-based engine sounds pitch-shifted by RPM/load,
plus tyre, wind, crash, and crowd effects. Rebuild it on SDL3 audio streams with our own
mixer: per-car voices, distance attenuation, doppler, and stereo/surround panning. Read
original `sound/` samples and per-car sound settings. Sound is presentation, but keep the
*mapping* (which sample at what pitch for which RPM/throttle) faithful so cars sound right.

## 6. Front-end (M8, `src/ui`)

Original screens are `.lyt` layouts with `.pbf` art at 640×480. Render them faithfully
scaled (integer or aspect-correct with pillarboxing) first. Later, optionally add a
resolution-independent skin. Full mouse, keyboard, and gamepad navigation.

## 7. Multiplayer (M10)

Stay wire-compatible with the original UDP protocol so we can race Windows clients and
VROC. That requires lock-step determinism identical to the original, which is one more
reason the sim is untouchable. Use SDL_net or plain sockets behind `src/platform`.

## 8. Mods (M11)

The installed game (`..`) is heavily modded: GEM+ carsets 55/65/66/67/69/F2/GT/RX/TC,
`gplc*.exe` variants, extra tracks, and tools like GPLshift and pribluda. Support carsets
by data, not by exe patches. Where a mod exe changes behaviour, implement it as a
documented, selectable sim variant tied to the carset. Test against mod data regularly,
because it contains odd files the stock game never shipped.

## 9. Things that must never change silently

* Physics constants, integration order, tick rate, and floating-point rounding points.
* Tyre/suspension/engine/gearbox models and damage.
* AI behaviour and race rules (flags, penalties, pit logic).
* File formats we write in original formats (setups in `setups*/<track>/` with per-team extensions such as `.lo1`/`.fe1`, replays `.rpy`, player profiles).
  Original tools and Windows GPL must still read them.

Any deviation needs a setting (default = original), a doc entry here, and user sign-off.
