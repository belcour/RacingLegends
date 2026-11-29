# gpl-linux — full reimplementation plan

Goal: a cross-platform (Linux, Windows, macOS; x86-64 and arm64) reimplementation of Grand
Prix Legends v1.2.0.2 using SDL3 and Vulkan (MoltenVK on macOS). It runs on modern hardware
(GPU, wheels, gamepads, force feedback) and keeps the original simulation faithful. It needs
the user's original game data and contains no original code or assets. See
`docs/MODERNIZATION.md` for what may change and what may not.

## Principles

* **Behavioural fidelity first.** Physics, AI, and timing must match the original exactly so
  replays, setups, and lap times stay meaningful. Every gameplay function is reimplemented from
  the decompilation and **tested against the original**.
* **Vertical slices.** Each milestone produces something you can run and check visually.
* **Simulation sacred, presentation free.** The sim is deterministic, runs at a fixed tick,
  and has no platform/GPU dependencies. Rendering, input, audio, and UI are modern and
  interpolate or feed into it.
* **Portable from day one.** Shipped code is portable 64-bit C17. Platform code lives only in
  `src/platform/`.
* **Clean module boundaries** following the original layout (`psys/` system library, `race/`
  simulation, `gpl/` front-end).

## Milestones

| # | Milestone | Deliverable / test |
|---|-----------|--------------------|
| M0 ✅ | RE infrastructure | Ghidra project, full decompile export, function index, module map from asserts, CRT/Miles library code identified and excluded |
| M1 ✅ | Asset layer | `.dat` archive reader, PIFF parser, MIP/PBF/SRB → RGBA, 3DO → meshes, `.lyt` parser. `gpltool` CLI to list, extract, and convert (PNG/OBJ) (`.lyt` parser moved to M8) |
| M2 ✅ | Vulkan renderer + viewer | SDL3 window, Vulkan device, texture/mip upload, the 8 poly types, fog, 2D blits. `gplview` free-camera track and car viewer (2D blits, sprites (op 03), colormap colours, per-car texture slots still to do) |
| M3 | Track model | Track geometry/sections, surface types, `.lp` racing lines, cameras (`.cam`), trackside objects |
| M4 | Replay playback | Parse `.rpy`, play back car positions on the track. Exercises the track model and car rendering with no physics needed |
| M5 | Physics | Car model (`.ini`/`.pbf` car data, tyres, suspension, engine, gearbox), fixed timestep loop. **Differential tests**: original-vs-port results on recorded inputs. Clean rewrite in `src/race/` (`docs/SIM_DESIGN.md`) with a classic profile (original, oracle-tested) and an opt-in extended profile (higher step rates, new dynamics from the realism roadmap); `gplsim diff <module>` harness. Done: all car modules, whole car (`car.c`, diff car at float-rounding level per tick), scheduler (`sim.c`), clean Daytona track model + wheel probes, collision system, multi-car world, slipstream, damage, headless `gplcar --track`, and `gpldrive` on the clean engine (bootstrap kept behind `--bootstrap`), AI opponents as remote cars through a loopback session (`src/net`, `src/game`, clean AI driver `race/ai`). Next: the original's AI controller (RE), UDP transport + session handshake, race logic (laps, flags, results) |
| M6 | Input & driving | Keyboard/joystick/wheel via SDL3, force feedback via SDL haptics. First playable lap |
| M7 | AI & race logic | AI drivers on `.lp` lines, race weekend flow, flags, pits, damage |
| M8 | Front-end | Layout/widget toolkit, all menus, player profiles, setups, seasons |
| M9 | Sound | Engine-sample synthesis and effects mixing (replaces Miles), via SDL audio |
| M10 | Multiplayer | Original UDP protocol for compatibility with Windows clients (VROC) |
| M11 | Mod support | GEM+ carsets/exe variants (`gplc*.exe` behaviour), 1955–1971 mods |
| M12 | Platforms & release | Windows (MSVC/MinGW) and macOS (MoltenVK) builds, CI on all three, packaging, game-data locator |

## Differential testing

To prove fidelity in M5 and later, the **32-bit bootstrap host** doubles as the test harness:
`gplsim diff <name>` (`src/sim/diff/`) maps the original `gpl.exe` image (fixed base 0x400000),
calls individual translated original functions with controlled inputs, and compares the results
with the clean `src/race/` code compiled into the same process. It is used only during
development and never ships.

## Strategy: bootstrap, then reimplement

**Phase 1, bootstrap (current).** To get a first game running quickly, `src/sim/` recompiles
Ghidra's decompilation (`re/tools/decomp2c.py`) as i386 C. It runs against the original exe
image mapped at 0x400000 (`src/sim/gmem.c`), with native psys/Win32/rasterizer/Miles
stand-ins (`src/sim/psys.c`) that call our renderer, asset layer, and SDL3. The first
selection is the track physics module (0x45f400–0x467100), and selections grow until the
game boots and drives. Linux/i386 only, dev only, never released.

Status: the player's car (Lotus) drives on Daytona with the original physics, collision
system, engine and gearbox (`gplsim serve`), shown and driven live in `gpldrive` (Vulkan front
end, shared-memory link `src/sim/simlink.h`), with wheel and suspension animation. The
renderer is deferred (visibility buffer → configurable G-buffer → shading) with a
procedural atmosphere sky and ray-traced lighting (sun + sky, 1 spp), the base for
PBR (`docs/MODERNIZATION.md` §3). The clean `gplrace` modules are oracle-tested; `gpldrive`
now drives with them by default on Daytona (144/1152 Hz, collisions) against AI opponents that
reach it as remote cars (`--ai N`, LAN/internet latency on a loopback link), and `--bootstrap`
keeps the shared-memory link above for comparison. Not yet: driver animation, HUD, sound, race
logic, menus, PBR materials/lighting.

**Phase 2, reimplementation.** Module by module, the translated code is replaced by clean,
portable C (`src/race/`, `src/ui/`, …), diff-tested against the translated version, which
serves as the oracle above. The milestones below describe the end state of this phase.
Generated sources (`src/sim/gen/`) are regenerated from `re/out/` and are never committed. See `AGENTS.md` §6 and `docs/RE_WORKFLOW.md` §6.

## Layout

```
src/core     platform-independent utilities (fs with case-insensitive paths, log, ini)
src/assets   dat/piff/mip/pbf/srb/3do/lyt/rpy readers
src/render   Vulkan renderer
src/platform SDL3 window/input/haptics/audio (the only place for OS-specific code)
src/race     simulation (physics, AI, track)
src/ui       front-end
src/audio    mixer and engine-sound synthesis
src/sim      phase-1 bootstrap / oracle: runtime for decompiler-translated code (i386, not shipped)
tests/       CTest tests (tests/oracle/ for differential tests)
tools-src    gpltool (asset CLI), gplview (viewer)
re/          reverse-engineering scripts (Ghidra), notes. Generated output is git-ignored
docs/        architecture and format notes
```
