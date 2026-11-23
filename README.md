# gpl-linux

A native Linux reimplementation of **Grand Prix Legends** (Papyrus, 1998), v1.2.0.2, using
SDL3 and Vulkan. You need your own copy of the game; this project contains no original code
or data.

Status: **M1, asset layer** (see `docs/PLAN.md`, `docs/ARCHITECTURE.md`).

## Build

```sh
cmake -S . -B build
cmake --build build
```

Requires SDL3, Vulkan headers and loader, and a C17 compiler.

## Tools

```sh
cd /path/to/GPL                        # the original game directory
gpltool dat tracks/daytona/daytona.dat               # list an archive
gpltool dat cars/cars67/lotus/lotus.dat extract out/ # extract it
gpltool piff objs/checkrd.3do                        # dump a PIFF chunk tree
gpltool png layout/mainmc67.pbf menu.png             # bitmap / mip / sprite -> PNG
```

Paths are game-relative, and each component is matched case-insensitively.

## Reverse-engineering setup

`tools/` (git-ignored) holds a portable JDK 25 and Ghidra 12.2. To regenerate the
decompilation export into `re/out/` (git-ignored):

```sh
JAVA_HOME=$PWD/tools/jdk tools/ghidra_12.2_PUBLIC/support/analyzeHeadless re/ghidra_proj gpl \
  -import ../gpl.exe -overwrite -scriptPath re/ghidra_scripts \
  -postScript ExportDecomp.java $PWD/re/out
```
