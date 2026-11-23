# gpl-linux — full reimplementation plan

Goal: a native Linux (x86-64) reimplementation of Grand Prix Legends v1.2.0.2 using SDL3 and
Vulkan. It needs the user's original game data and contains no original code or assets.

## Principles

* **Behavioural fidelity first.** Physics, AI, and timing must match the original exactly so
  replays, setups, and lap times stay meaningful. Every gameplay function is reimplemented from
  the decompilation and **tested against the original**.
* **Vertical slices.** Each milestone produces something you can run and check visually.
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
| M5 | Physics | Car model (`.ini`/`.pbf` car data, tyres, suspension, engine, gearbox), fixed timestep loop. **Differential tests**: original-vs-port results on recorded inputs |
| M6 | Input & driving | Keyboard/joystick/wheel via SDL3, force feedback via SDL haptics. First playable lap |
| M7 | AI & race logic | AI drivers on `.lp` lines, race weekend flow, flags, pits, damage |
| M8 | Front-end | Layout/widget toolkit, all menus, player profiles, setups, seasons |
| M9 | Sound | Engine-sample synthesis and effects mixing (replaces Miles), via SDL audio |
| M10 | Multiplayer | Original UDP protocol for compatibility with Windows clients (VROC) |
| M11 | Mod support | GEM+ carsets/exe variants (`gplc*.exe` behaviour), 1955–1971 mods |

## Differential testing

To prove fidelity in M5 and later, a small **32-bit test harness** (`tests/oracle/`) maps the
original `gpl.exe` code into memory (fixed base 0x400000) and calls individual original
functions with controlled inputs, without running the game. Then it compares the results with
the reimplemented function. It is used only during development and never ships.

## Layout

```
src/core     platform-independent utilities (fs with case-insensitive paths, log, ini)
src/assets   dat/piff/mip/pbf/srb/3do/lyt/rpy readers
src/render   Vulkan renderer
src/platform SDL3 window/input/audio
src/race     simulation (physics, AI, track)
src/ui       front-end
tools-src    gpltool (asset CLI), gplview (viewer)
re/          reverse-engineering scripts (Ghidra), notes. Generated output is git-ignored
docs/        architecture and format notes
```
