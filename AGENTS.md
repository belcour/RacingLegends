# AGENTS.md — working in gpl-linux

Read this first. It covers what the project is, the rules you must not break, where things
live, and how to build, run, and verify changes. Deeper references:

| Doc | Read it when |
|---|---|
| `docs/PLAN.md` | Choosing what to work on (milestones, status) |
| `docs/ARCHITECTURE.md` | Touching asset formats, 3DO/PRIM, the renderer interface, or original binary layout |
| `docs/RE_WORKFLOW.md` | Looking anything up in the original `gpl.exe` (Ghidra exports, decomp→C pipeline) |
| `docs/MODERNIZATION.md` | Working on rendering, input/force feedback, audio, platforms, or anything "modern" |
| `docs/SIM_DESIGN.md` | Working on the clean simulation in `src/race/` (profiles, rate independence, modules, realism roadmap) |

## 1. Mission

A from-scratch, **cross-platform** reimplementation of **Grand Prix Legends** (Papyrus/Sierra,
1998; target binary v1.2.0.2). It runs on the user's original game data with a modern engine:

1. **Faithful simulation.** Physics (tyres, suspension, engine, gearbox, aero, damage), AI,
   race rules, and timing must behave *exactly* like the original. Lap times, setups, and
   replays must stay meaningful. GPL is famous for its unforgiving physics, so never
   "simplify", "stabilise", or "make it more fun". If the original does something odd, we do
   the same odd thing.
2. **Modern hardware.** GPU rendering (Vulkan), high refresh rates and resolutions,
   widescreen/multi-monitor FOV, modern wheels/pedals/shifters/gamepads with force feedback
   (SDL3), modern audio output.
3. **Cross-platform.** Linux, Windows, and macOS (Vulkan through MoltenVK), on x86-64 and
   arm64. Linux is the development platform today, but no change may make the shipped code
   Linux-only.

The rule that decides most design questions: **the simulation is sacred, the presentation
is free.** Anything that affects the car's state follows the original bit for bit, as far as
practical. Anything the player only sees, hears, or uses as input (rendering, UI scaling,
input devices, audio mixing) may be modernised, as long as it feeds the same values into the
simulation.

## 2. Hard rules

* **No original data in git, and no derived code in releases.** Never commit game data
  (extracted assets, copyrighted art in docs) or raw Ghidra exports. Derived artefacts stay
  in git-ignored places: `re/out/`, `re/ghidra_proj/`, `out/`, `build/`, `tools/`.
  Machine-translated code (`src/sim/gen/`, git-ignored, regenerated from `re/out/`) is a
  temporary **dev-only bootstrap** (§6). **Never commit it** (no `git add -f`). It must never end up in a
  release build, and every piece of it is eventually replaced by clean code.
* **Clean reimplementation is the end state.** Read the decompilation to understand *behaviour*
  (algorithms, constants, data layouts, order of operations), then write idiomatic, named,
  commented C. Constants and data layouts are facts and may be reproduced. Cite the original
  address in a comment (`/* 0x4c7880 */`) so others can check your work.
* **Fidelity claims need evidence.** For simulation code, "matches the original" means
  checked against the original (differential test, replay, or a documented trace), not "looks
  right". Say which in the commit/PR. If you couldn't verify something, write that down
  (`TODO(verify): …`) and don't guess silently.
* **Portable shipped code.** In `src/` (except dev-only harnesses):
  C17, no compiler-specific extensions without a fallback, no POSIX/Win32 calls outside
  `src/platform/` (and `src/core/fs.c`, until it's split). Code must be 64-bit clean, with no
  assumptions that `long` or a pointer is 32 bits. Use fixed-width types for on-disk data, and
  parse files with explicit little-endian readers (`core/bytes.h`), never by casting structs.
* **Determinism.** The simulation must not depend on frame rate, wall clock, thread timing,
  or uninitialised memory. It advances in fixed ticks; rendering interpolates between ticks.
  Be deliberate about floating-point precision (see `docs/RE_WORKFLOW.md` §5).
* **Never modify the user's game install** (the parent directory `..`). Treat it as read-only.
  Write outputs to `out/` or `/tmp`.

## 3. Repository map

```
CMakeLists.txt        build (targets: gplcore, gplrace, gplgame, gplrender, gpltool, gplview, gplcar,
                      gpldrive, shaders)
src/core/             fs (case-insensitive game-relative paths), bytes.h (LE readers/writers), vecmath.h
src/assets/           piff, dat (libfile archives), bitmap (BMAP/MIP/SRB → RGBA), obj3d (3DO4), library (search path + cache)
src/scene/            objdraw: PRIM display-list interpreter → world-space triangles in painter's order
src/render/           vkr: Vulkan 1.3 deferred renderer (visibility buffer → G-buffer → shading;
                      docs/MODERNIZATION.md §3), shaders in /shaders
src/platform/         (empty) SDL3 window/input/haptics/audio glue goes here
src/race/             clean, portable simulation (gplrace): multibody, tyres, engine, driveline,
                      controls, setups, car assembly (docs/SIM_DESIGN.md)
src/sim/              dev-only bootstrap: i386 runtime for decompiler-translated code (see §6)
src/third_party/      vendored single-header libs (stb_image_write)
src/net/              network messages (LE) and transports (loopback with latency/jitter/loss)
src/game/             sessions (gplgame): host (AI cars, remote humans), client (player + remote
                      cars), remote-car trackers/proxies (docs/SIM_DESIGN.md §9)
src/sim/diff/         differential tests: src/race vs the translated original (gplsim diff <name>)
tests/                CTest tests, one executable per test_*.c (tests/test.h helpers): race/, net/, game/
tools-src/            gpltool (asset CLI), gplview (track/car viewer), gpldrive (drive the
                      bootstrap), gplcar (headless clean-simulation runner)
shaders/              GLSL → SPIR-V at build time (glslc), embedded as C arrays
re/ghidra_scripts/    Ghidra headless scripts (ours)
re/tools/             decomp2c.py (decompiler output → i386 C), gen_sim.py (regenerate src/sim/gen), reexport.sh
re/signatures.txt     hand-verified prototypes applied by ApplySignatures.java
re/select/            selection lists for decomp2c (sim.txt = current bootstrap selection)
re/out/               (ignored) Ghidra exports: gpl_all.c, gpl_rc.c, *.tsv
re/ghidra_proj/       (ignored) Ghidra project
tools/                (ignored) portable JDK + Ghidra
out/                  (ignored) scratch: extracted assets, screenshots
build/                (ignored) CMake build dir
docs/                 project docs (keep them current, see §9)
```

Planned modules (from `docs/PLAN.md`): `src/race/` (track model, physics, AI, race logic),
`src/ui/` (front-end), `src/audio/`, `tests/`, `tests/oracle/`.

## 4. Build & run

Dependencies: CMake ≥ 3.20, a C17 compiler, SDL3 (found via pkg-config), Vulkan 1.3 headers +
loader, `glslc` (shaderc). Python 3 for RE tooling. Java/Ghidra only for RE (already in `tools/`).

```sh
cmake -S . -B build            # default build type RelWithDebInfo
cmake --build build -j
```

`build/compile_commands.json` is generated for clangd. Warnings are `-Wall -Wextra`, so keep
new code warning-free.

**Game data.** This repo lives *inside* a GPL install: `..` is the game root (`gpl.exe`,
`tracks/`, `cars/cars67/`, `layout/`, …, plus many GEM+ mod files). Tools take game-relative
paths and resolve each path component case-insensitively. Run them from the game root:

```sh
cd ..                                              # game root
gpl-linux/build/gplview --track daytona
gpl-linux/build/gplview --car lotus
gpl-linux/build/gplview --track monza --pos X Y Z --look YAW PITCH --frames 3 --capture /tmp/v.png
gpl-linux/build/gpltool dat tracks/daytona/daytona.dat
gpl-linux/build/gpltool piff objs/checkrd.3do
gpl-linux/build/gpltool png layout/mainmc67.pbf /tmp/menu.png
gpl-linux/build/gpltool 3do daytona.3do /tmp/d.obj tracks/daytona/daytona.dat
```

**Headless visual checks:** use `gplview … --frames N --capture file.png`, then view the PNG
(agents can read images). Add `--validation` to catch Vulkan misuse. Any renderer change must
run clean under the validation layer.

## 5. Coding conventions

Follow the style of the existing code:

* C17, 4-space indent, braces on the same line except for function bodies (opening brace on
  its own line), ~100-column lines.
* Names: `module_verb_noun()` functions (`obj3d_parse`, `vkr_texture_create`, `lib_find`),
  `PascalCase` types (`Obj3D`, `DrawContext`), `UPPER_CASE` enums/macros with a module prefix
  (`P3_XFORM`, `MAT_TEXTURE`). Static file-local helpers can use short names.
* Each header starts with a comment explaining the module and, for formats, the on-disk
  layout. Public functions get a one-line comment. Explain *why* and *what the original
  does*. Put original addresses in comments (`/* 0x4cfbb0 */`).
* Error handling: return `bool`/NULL, and log to `stderr` with a `module:` prefix. Never
  `abort` on bad game data. Mods ship malformed files, so skip the bad data and carry on.
* Memory: plain `malloc`/`free`, with clear ownership noted in header comments.
* Dependencies: SDL3 and Vulkan only, plus single-header vendored libs in `src/third_party/`.
  Ask before adding anything else.
* Keep `gplcore` free of SDL/Vulkan so the simulation, assets, and tools build headless.

## 6. Two-phase strategy and `src/sim/` (read before touching it)

The project gets to a running game in two phases:

1. **Bootstrap (now): recompile to boot.** `re/tools/gen_sim.py` runs `decomp2c.py` on
   `re/select/sim.txt` and regenerates `src/sim/gen/`. That selection is the track module
   0x45f400–0x467100 plus call-graph closures of the track and player-car-physics entry
   points. Outputs: `sim_gen.c` + protos/missing tables, `gcall_table.inc`/`gcall_protos.h`
   (original address → function, for indirect calls), and `stubs.c` (stubs that abort
   loudly for functions referenced but not provided). The code builds only as i386 and runs
   against `gmem` (the user's `gpl.exe` image mapped at 0x400000), `psys.c` (native psys
   kernel: memAlloc, file/libfile, task timing, profile), `gcall.c`, and `runtime.c` (CRT
   helpers, stub reporting). The host is `gplsim` (`src/sim/main.c`, e.g.
   `gplsim --root .. trk daytona`). Native code (our renderer, SDL3 input/audio, asset layer)
   will replace the Win32/rasterizer/Miles layers underneath. The goal is a **first
   bootable, drivable prototype** on Linux/i386 that runs the original game logic.
2. **Reimplementation: replace module by module.** Each translated module is rewritten as
   native, portable, readable C in `src/race/` (or `src/ui/`, …). The translated version
   stays as the **oracle** the rewrite is diff-tested against. When a module is fully
   replaced and verified, it is dropped from the selection. The finished game contains no
   translated code and runs on every platform.

Constraints of the bootstrap code: it is i386-only (no macOS, no arm64) and uses Linux
`mmap` at fixed addresses. It is derived from the binary and unreadable. So it is never
the shipped product, and portable-code rules (§2) don't apply inside `src/sim/`.

Rules:
* Generated files (`src/sim/gen/*`) are git-ignored, never committed, and rebuilt from
  `re/out/`. Never hand-edit them. Put
  corrected or hand-written replacements in `src/sim/fix/`, using the original function name
  (decomp2c skips any function defined there).
* Implement entries of `*.missing.txt` either by widening the selection, in `src/sim/fix/`,
  or as a native service in `psys.c` (psys kernel, Win32, rasterizer, and Miles calls belong
  there, mapped onto our modules).
* `src/sim/CMakeLists.txt` is a separate i386 project (`-m32`, needs a multilib toolchain):
  `python3 re/tools/gen_sim.py && cmake -S src/sim -B build-sim && cmake --build build-sim`.
  If you hook it into the top-level build, do it as an optional external project. The
  portable targets (`gplcore`, `gplrender`, tools) must keep building as 64-bit without it.
* "called untranslated original function X" means a stub fired. Add X to the selection,
  `src/sim/fix/`, or `psys.c`, then regenerate.
* Bootstrap work may move fast, but record every RE fact you learn in `ARCHITECTURE.md`.
  That knowledge is what phase 2 uses.
* Keep the TODO(verify) markers in the docs until someone has actually checked them.

## 7. Verifying changes

* **Always**: `cmake --build build` with no new warnings, and `ctest --test-dir build` passes
  (tests needing game data skip unless `GPL_DIR` is set).
* **Clean simulation** (`src/race/`): unit tests in `tests/race/`, plus the differential test of
  the module against the translated original: `gplsim --root .. diff <name>` (build the i386
  harness with `cmake -S src/sim -B build/sim32 && cmake --build build/sim32`). Quote the
  reported max deviations in the commit message.
* **Assets/scene**: run the relevant `gpltool` command on several tracks/cars, including a
  mod carset/track from `..` (they stress odd files). Check nothing crashes or regresses.
* **Renderer**: capture before/after PNGs at a fixed `--pos/--look` and compare them. Run
  with `--validation`.
* **Simulation** (M5+): differential test against the original (oracle or replay) on recorded
  inputs. Report the max deviation per state variable. Add the case to `tests/` once it exists.

When you add the first tests, use CTest (`enable_testing()` / `add_test`). Tests that need
game data should be skipped with a message, not failed, when `GPL_DIR` isn't set.

## 8. Looking things up in the original (summary)

Full guide: `docs/RE_WORKFLOW.md`. Quick recipes (from the repo root):

```sh
grep -P '^004c9730\t' re/out/functions.tsv           # name, size, convention
grep -n '==== .* @ 004c9730 ====' re/out/gpl_all.c    # jump to decompiled body
awk -F'\t' '$1=="004c9730"' re/out/calls.tsv          # callees
awk -F'\t' '$3=="004c9730"' re/out/calls.tsv          # callers
grep -i 'track.c' re/out/strings_xrefs.tsv            # find code by assert path/string
awk -F'\t' '$3=="00953184"' re/out/datarefs.tsv       # who reads/writes a global
```

Write down what you learn. Formats and semantics go in `docs/ARCHITECTURE.md`, and naming
conventions for original functions in `docs/RE_WORKFLOW.md`.

## 9. Workflow expectations

* Work milestone by milestone (`docs/PLAN.md`). Each change should leave something runnable or
  checkable.
* Keep docs in sync **in the same commit**: update `ARCHITECTURE.md` when you learn a format
  fact, `PLAN.md` when a milestone item lands or slips, `README.md` when user-facing commands
  change, and this file when conventions/layout change.
* Commits: short imperative subject, prefixed with the milestone or area
  (`M3: parse .trk sections`, `render: fix fog`, `PLAN: …`, `docs: …`).
* Don't commit anything under the ignored paths. Check `git status` before committing.
* Ask the user before: large refactors, new dependencies, changing the sim-fidelity policy,
  or anything touching the game install.
