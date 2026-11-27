# Reverse-engineering workflow

How to get from "what does the original do?" to a clean reimplementation. Everything
generated here comes from the copyrighted `gpl.exe`, so it lives in git-ignored directories
and must never be committed (see `AGENTS.md` §2).

## 1. Inputs

* `../gpl.exe`: v1.2.0.2, PE32 i386, base 0x400000, no relocations, MSVC with a statically
  linked CRT and Miles Sound System. This is the reference binary.
* `../gplc*.exe` (GEM+ variants) are the same code plus `mod*` sections. Only look at them
  for mod-specific behaviour (M11).
* Rasterizer DLLs (`../rastOGL.dll`, `../rastd3d7.dll`, …) implement the 92-function raster
  interface described in `ARCHITECTURE.md`. `rastOGL.dll` is the reference for how
  polygons/fog/blits should look.

## 2. Tooling (in `tools/`, git-ignored)

Portable JDK 25 (`tools/jdk`) and Ghidra 12.2 (`tools/ghidra_12.2_PUBLIC`). The project is
`re/ghidra_proj/gpl.gpr`, program name `gpl.exe`. Headless invocation:

```sh
# fresh import + analysis
env JAVA_HOME=$PWD/tools/jdk tools/ghidra_12.2_PUBLIC/support/analyzeHeadless \
    re/ghidra_proj gpl -import ../gpl.exe -overwrite -scriptPath re/ghidra_scripts \
    -postScript ExportDecomp.java $PWD/re/out
# run scripts on the existing project
env JAVA_HOME=$PWD/tools/jdk tools/ghidra_12.2_PUBLIC/support/analyzeHeadless \
    re/ghidra_proj gpl -process gpl.exe -noanalysis -scriptPath re/ghidra_scripts \
    -postScript <Script>.java <args>
```

Only one Ghidra process can hold the project at a time (`gpl.lock`). A full re-export takes
minutes, so don't run it casually. Prefer the existing `re/out/` exports.

### Our scripts (`re/ghidra_scripts/`)

Database-fixing passes, run once after import, roughly in this order (the `re/out/pass*.log`
files are their logs):

| Script | Effect |
|---|---|
| `CreateMissingFunctions.java` | Creates functions at direct-call targets and at code pointers in data (vtables, callback tables) |
| `FixCrtSignatures.java` | Gives MSVC x87 helpers (`__ftol`, …) their real register signatures, then recommits callers |
| `FixThiscall.java` | Marks functions that read an unbound ECX as `__thiscall` (repeats until nothing changes) |
| `CommitParams.java` | Commits decompiler-recovered params/returns so call sites get real prototypes |
| `FixFtolTailcalls.java` | Functions ending in `jmp __ftol` get an int return (Ghidra types them void), then callers are recommitted |
| `ApplySignatures.java` | Applies hand-verified prototypes from `re/signatures.txt` (`addr<TAB>prototype`, `#` comments) and recommits callers. Add an entry there when the decompiler gets a signature wrong (e.g. hand-written x87 helpers near the multibody runtime at 0x4a7fc9) |

Exporters (argument: output dir, normally `$PWD/re/out`):

| Script | Output |
|---|---|
| `ExportDecomp.java` | `gpl_all.c` (plain decompilation of every function), `functions.tsv`, `prototypes.tsv`, `strings_xrefs.tsv` |
| `ExportDecompC.java [outdir] [addr]` | `gpl_rc.c`: decompilation with explicit bit-reinterpretation markers (`GH_RF/GH_TB/GH_RD/GH_TB8`) so it recompiles with the original semantics. With an address it exports one function (`gpl_rc_one.c`) |
| `ExportGraph.java` | `calls.tsv`, `datarefs.tsv` |
| `ExportGlobals.java` | `globals.tsv`, `func_globals.tsv` |
| `DumpTokens.java <addr>` | Debug: C token tree + p-code ops of one function |

If you change a script, note in this file what changed. If outputs change format, update
`re/tools/decomp2c.py`.

## 3. Export formats (`re/out/`, tab-separated, addresses as 8 lowercase hex digits)

| File | Columns |
|---|---|
| `functions.tsv` | addr, name, size, calling convention |
| `prototypes.tsv` | addr, C prototype |
| `calls.tsv` | caller addr, caller name, callee addr, callee name |
| `datarefs.tsv` | function addr, function name, global addr, `R`/`W` |
| `globals.tsv` | addr, size, data type, symbol |
| `func_globals.tsv` | function addr, symbol, global addr, type as used in that function, size |
| `strings_xrefs.tsv` | string addr, referencing insn addr, function, string text |
| `gpl_all.c` / `gpl_rc.c` | functions delimited by `/* ==== NAME @ ADDR ==== */` |

Recipes:

```sh
grep -n '@ 004c9730 ====' re/out/gpl_all.c                   # find a body
sed -n "$(grep -n '@ 004c9730 ====' re/out/gpl_all.c | cut -d: -f1),+200p" re/out/gpl_all.c
awk -F'\t' '$3=="004c9730"{print $1,$2}' re/out/calls.tsv     # callers
awk -F'\t' '$1=="004c9730"{print $3,$4}' re/out/calls.tsv     # callees
grep -iP '\\race\\|track\.c' re/out/strings_xrefs.tsv         # anchor by assert source path
awk -F'\t' '$3=="0058a178"' re/out/datarefs.tsv               # users of a global
awk -F'\t' '$1>="0045f400" && $1<"00467100"' re/out/functions.tsv   # functions in a range
```

**Finding things:** assert strings carry the original source paths (`G:\race\track.c`,
`G:\psys\graphics\obj3d.c`, …), which map address ranges to modules (`ARCHITECTURE.md`).
Error and ini-key strings (`strings_xrefs.tsv`) are the next best anchors. Code from the
same source file tends to be contiguous, so once you have one function, its neighbours are
likely in the same module.

## 4. Known address map (extend as you learn)

| Range / addr | What |
|---|---|
| 0x45f400–0x467100 | Track physics module (`.trk` loader, dlong/dlat ↔ world, surface queries), see `re/select/sim.txt` |
| 0x4a12e0, 0x4a2030, 0x4a4a20, 0x4a15a0 | Player car physics entry points (body setup, multibody build, per-tick integration, placement) |
| 0x4a7fc9… | hand-written x87 helpers next to the multibody runtime (`re/signatures.txt`) |
| 0x4c7880 | plane-side test used by PRIM BSP ops |
| 0x4c9730 | PRIM interpreter (jump table 0x570330) |
| 0x4c9e10 | 3DO loader (parse list 0x56ff28) |
| 0x4cc7b0 / 0x4cf1b0 / 0x4cf9a0 | PRIM op 05 length / insn length / op 11 length |
| 0x4cfbb0 | vertex-cache transform |
| 0x4d60d0 | texture name resolution |
| 0x4dc950 / 0x4dccc0 | `libfileOpenRead` / `.dat` directory reader |
| 0x4e21b0 | rasterizer DLL binder (92 imports) |

## 5. Floating point and fidelity notes

* The original is MSVC x87 code. Intermediates may be held in 80-bit registers and rounded
  to float/double only on store. Results that depend on this matter for physics replays.
  When porting a sim function, note where the original stores to memory (that's where it
  rounds) and reproduce it with explicit `float`/`double` temporaries.
* `__ftol` truncates toward zero. Check the FPU control word the game sets (precision and
  rounding mode) before assuming the defaults. `TODO(verify)`: record the control word here
  once it's known.
* Tick rates: `psys` background tasks advance at `taskGetRate()` ticks per second (the
  `src/sim/psys.c` stub returns 36). Graphics were traditionally locked to 36 fps. The
  physics integration step may be a subdivision of that. `TODO(verify)` from the
  decompilation before building M5, then record it in `ARCHITECTURE.md`.
* Never "fix" a physics quirk you find. Document it and reproduce it.

## 6. decomp→C translation (bootstrap / oracle pipeline)

`re/tools/decomp2c.py` makes `gpl_rc.c` compilable as i386 C against `src/sim/ghidra.h`:

Normal entry point: `python3 re/tools/gen_sim.py` regenerates everything in `src/sim/gen/`
from `re/select/sim.txt`. It adds `gcall_table.inc`, `gcall_protos.h`, and `stubs.c` on top
of the decomp2c outputs, and treats any original-named function defined in `src/sim/*.c` or
`src/sim/fix/*.c` as native. After fixing signatures in Ghidra, `re/tools/reexport.sh`
re-exports only the selection, its missing callees, and `signatures.txt` entries
(→ `re/out/gpl_rc_part.c`) instead of the whole binary. Direct use:

```sh
python3 re/tools/decomp2c.py --select re/select/sim.txt \
    --out src/sim/gen/sim_gen.c --overrides src/sim/fix [--stop addr,addr]
```

Selection lines: `004a38f0` (one function), `45f400-467100` (range),
`tree:<addr>[:stop1,stop2]` (call-graph closure), `-<addr>` (exclude), `#` comments.
Outputs: `<out>`, `<out>.protos.h`, `<out>.missing.txt` (called but not translated: implement
these in `src/sim/fix/` or `psys.c`, or widen the selection), and `<out>.gcall.inc`
(original-address → function table for indirect calls through `GCALL()`).

Runtime: `gmem_load("../gpl.exe")` maps the image at 0x400000 so globals and constant tables
are live at their original addresses. `psys.c` provides native memory, file/libfile, timing,
and profile services under their original export names. Build with `-m32` (needs a
multilib toolchain).

Purpose: phase 1 uses it to **boot a first prototype** on the original game logic. Phase 2
keeps it as the **oracle** for differential tests while each module is rewritten as clean,
portable code (`src/race/`, …), which is what ships. To grow the bootstrap, add ranges or `tree:` closures to `re/select/sim.txt` (with a comment
saying what they are), regenerate, then work through `sim_gen.c.missing.txt` and any stubs
that fire at runtime.

**Pitfall: values kept on the x87 stack.** Ghidra shows an operand that the original keeps in
an FPU register across a call (typically `__ftol`) as `extraout_ST0`/`extraout_ST1`, which the
translation turns into uninitialised locals. Known cases, both found by `gplsim diff engine`:
`FUN_0049f680` (drivetrain projection) loads its clutch argument and keeps it on the stack
across `ftol(gear)`, and `FUN_004a0ba0` (LSD capacity) computes `c < 0.9f ? τc : τe + τc`
before `ftol(gear)`, which the translation turns into a product of uninitialised values. The
running bootstrap then builds wrong drivetrain matrices (max deviation 2.3) and LSD capacities
(up to 2125 N·m off) without them. Such functions need hand-written replacements in
`src/sim/fix/` (these two: `src/sim/fix/driveline_fix.c`); grep the translation for
`extraout_ST` when a diff test disagrees.

## 7. Turning understanding into clean code

1. Find the function cluster, read it in `gpl_all.c`, and rename things in your notes
   (structure offsets → field names).
2. Write down the data structures and constants in `ARCHITECTURE.md` (layout tables like the
   existing ones).
3. Implement natively in the right module with real names. Comment with original addresses.
4. Verify: compare against the oracle or a recorded original trace on many inputs (edge
   cases: off-track, pit lane, start/finish wrap, mod tracks).
5. Commit code + docs together.
