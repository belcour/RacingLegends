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

Today: Vulkan 1.3, one bindless draw of the PRIM interpreter's triangle stream, in the
original painter's order, with optional depth test, fog, LOD toggle.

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
