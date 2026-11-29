# gpl-linux

A cross-platform (Linux, Windows, macOS) reimplementation of **Grand Prix Legends**
(Papyrus/Sierra, 1998), v1.2.0.2, using SDL3 and Vulkan. The goal is a modern engine (GPU
rendering, high refresh rates, modern wheels/pedals/gamepads with force feedback) that keeps
the original's hard simulation exactly as it was. You need your own copy of the game. This
project contains no original code or data.

Status: **M2, Vulkan renderer and viewer**. Phase 1 (boot a prototype on recompiled original
logic, `src/sim/`) is in progress. Development currently happens on Linux.

Docs: `AGENTS.md` (contributor/agent guide, start here), `docs/PLAN.md` (milestones),
`docs/ARCHITECTURE.md` (original binary and formats), `docs/RE_WORKFLOW.md`
(reverse-engineering), `docs/MODERNIZATION.md` (what we modernise and what stays faithful).

## Build

```sh
cmake -S . -B build
cmake --build build
```

Requires SDL3, Vulkan 1.3 (headers, loader, `glslc`), and a C17 compiler.

## Viewer

```sh
cd /path/to/GPL
gplview --track daytona
gplview --car lotus            # cars/cars67/lotus
```

Right mouse drag = look, WASD = move, Q/E = down/up, Shift = fast, Z = depth buffer on/off
(off = the original painter's order), F = fog, L = LOD on/off, C = car/cockpit model,
P = screenshot (`gplview.png`). `--pos X Y Z --look YAW PITCH --frames N --capture out.png`
render a fixed view non-interactively; `--validation` enables the Vulkan validation layer.

## Tools

```sh
cd /path/to/GPL                        # the original game directory
gpltool dat tracks/daytona/daytona.dat               # list an archive
gpltool dat cars/cars67/lotus/lotus.dat extract out/ # extract it
gpltool piff objs/checkrd.3do                        # dump a PIFF chunk tree
gpltool png layout/mainmc67.pbf menu.png             # bitmap / mip / sprite -> PNG
gpltool 3do daytona.3do out.obj tracks/daytona/daytona.dat  # run PRIM, export OBJ
```

Paths are game-relative, and each component is matched case-insensitively.

## Clean simulation (headless)

```sh
gplcar                                   # Lotus on a flat plane, classic profile (36 Hz / 288 Hz)
gplcar --extended 144 1152               # extended profile: 144 Hz ticks, 1152 Hz physics
gplcar --extended 144 1152 --carry original --throttle 0.5 --steer 0.1 --time 20
gplcar --root .. --track daytona --time 12 --throttle 0.6
```

Scripted driver: idle, first gear, throttle with auto-shift, brake. The flat-plane cases need no
game data; `--track` loads the installed track and runs the car with the clean collision world
(road groups, walls, car hulls). See `docs/SIM_DESIGN.md` for the profiles.

The drivable Vulkan front end uses the clean engine by default (extended profile, 144 Hz ticks /
1152 Hz physics):

```sh
gpldrive --root ..                                      # keyboard driving on Daytona
gpldrive --root .. --demo --frames 3 --capture out.png  # scripted capture
gpldrive --root .. --bootstrap                          # original 36 Hz gplsim serve path
gpldrive --root .. --ai 9 --net internet                # 9 AI opponents, 60 ms ± 20 ms, 2 % loss
gpldrive --root .. --ai 0                               # alone
```

Opponents (`--ai N`, default 5) are AI cars run by a local host and seen by your game only as
remote cars over a loopback network link (`--net lan|internet`, or `--latency MS --jitter MS
--loss PERCENT`), the same way a LAN or internet race works. You start behind them (`--grid
STALL` to choose); the race starts after a short countdown (window title), then the title shows
your position. `--demo` lets the AI drive your car.

The bootstrap needs `build/sim32/gplsim` (see `docs/RE_WORKFLOW.md`); the clean path does not.

## Reverse-engineering setup

`tools/` (git-ignored) holds a portable JDK 25 and Ghidra 12.2. To regenerate the
decompilation export into `re/out/` (git-ignored):

See `docs/RE_WORKFLOW.md` for the full workflow.

```sh
JAVA_HOME=$PWD/tools/jdk tools/ghidra_12.2_PUBLIC/support/analyzeHeadless re/ghidra_proj gpl \
  -import ../gpl.exe -overwrite -scriptPath re/ghidra_scripts \
  -postScript ExportDecomp.java $PWD/re/out
```
