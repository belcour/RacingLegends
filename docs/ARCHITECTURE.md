# Grand Prix Legends — binary architecture notes

Target binary: `gpl.exe` v1.2.0.2 (PE32 i386, TimeDateStamp 990498042 / May 2001),
image base 0x400000, no relocations, MSVC (C++ mangled exports, statically linked CRT).
The GEM+ executables (`gplc*.exe`) are the same binary plus `mod*` sections.

## Original source layout (from embedded assert paths)

| Path | Contents |
|---|---|
| `G:\gpl\src\ui*.cpp` | GPL-specific UI screens (garage, replay, tracks, options, chat, weekend, sim) |
| `G:\race\` | race code: `track.c`, `debrisfx.c`, `plyrsts.cpp`, multiplayer UI (`uimpharn`, `uimphdev`) |
| `G:\psys\kernel\` | Papyrus system lib: `file.cpp`, `profile.cpp` (ini), `promgr.cpp`, `PDevice.cpp`, `lib.cpp` |
| `G:\psys\graphics\` | `obj3d.c` (3DO objects), `srb.c` (sprite/bitmap resources) |
| `G:\psys\task\` | cooperative fg/bg task system: `fgmsg.c`, `papythread.cpp`, `tasksupw.cpp` |
| `G:\psys\ui\` | widget toolkit: layout (`.lyt`), font, button, listbox, dialog, window manager… |
| `G:\psys\sound\` | `wavdata.c`; Miles Sound System (AIL) statically linked, output via WINMM waveOut |

## Win32 surface (237 imports)

KERNEL32 140, USER32 34, WINMM 32 (waveOut, mixer, joyGetPos, timers), WSOCK32 22,
DINPUT 1 (`DirectInputCreateA`), ADVAPI32 4, VERSION 3, GDI32 1. No DirectSound/DirectDraw/D3D
in the exe — all graphics go through the rasterizer plug-in.

## Rasterizer plug-in interface (version 0x20000)

Selected by `app.ini [Graphics] lastRasterizerDLL`. The exe `LoadLibrary`s it and binds 92
names with `GetProcAddress` into global slots (loader at 0x4e21b0, e.g. `rasterVersion` →
`[0x869ff0]`). All functions are `__cdecl`. `polyOverdraw` is used as a data pointer.
Optional: `polyStartShadow` / `polyEndShadow`.

Groups: `raster{Version,Begin,End,Suspend,Resume}`, `screen{Begin,End,Reset,Display,Displayed,
GetBackBuffer,GetCurrentMode,GetFirstMode,GetNextMode}`, `poly{Draw,SetDest,Overdraw,sDrawn}`,
`mip*`, `bitmap*`, `colormap*`, `stamp(s)*`, `fog{Enable,Disable,SetTable}`, `cursor*`,
`aa*` (antialiased edges), `draw{Pixel,Line,DebugText}`, `fillRect`, `readPixel`, `toolsUseBilinear`.

The plug-in calls back into the exe (via `GetModuleHandle(NULL)`+`GetProcAddress`) for:
`fileName/fileReadExact/fileReadInt32`, `memFree/_memAlloc/_memAllocTemp`,
`piff{StartChunk,EndChunk,ReadChunkHeader,PeekChunkHeader,ParseContainer,WriteChunk}`,
`ProfileGetOption`, `fg{Disable,Enable}BG`, `getBGCount`, `taskGetRate`, `bgIsRunning`,
`GetMainWindowHandle`.

### polyDraw

`polyDraw(int type, int nVerts, Vertex **verts, Mip *mip)` dispatches on `type` (0..7) — flat,
gouraud, textured, each with an optional second additive (`ONE,ONE`) "specular" pass.
Polygons are pre-transformed, clipped, lit and **depth-sorted by the game** (no Z buffer in
the reference OpenGL rasterizer; drawn as GL_POLYGON in submission order).

```c
struct Vertex {         /* screen space */
    float x, y;         /* +0x00 */
    float z;            /* +0x08 (unused by rastOGL) */
    float q;            /* +0x0C  1/w, perspective texcoords = (u*q, v*q, 0, q) */
    float u, v;         /* +0x10  v is flipped (1-v) when mip->flag@0x19 is set */
    uint8_t b, g, r, a; /* +0x18 diffuse */
    uint8_t sb, sg, sr; /* +0x1C specular / additive pass colour */
};
```

`polySetDest(Bitmap *dst)`: sets an ortho projection from the destination size, offset by
`dst+0x24 / +0x28` (x/y origin).

## Data formats

* **PIFF** (Papyrus IFF): `{u32 tag, u32 version, u32 size, payload}`, payload padded to 4 bytes.
  The tag is the LE u32 of an MSVC multi-char constant (file bytes `PAMB` = `'BMAP'`).
  Reader: `piffParseContainer` + a `piffParseList` table of `{tag, handler}`.
* **`.dat` archives** (psys "libfile", `libfileOpenRead` @ 0x4dc950, dir reader @ 0x4dccc0):
  `u16 count; {u8 unk(=5); u8 method; u32 size; u32 size2; char name[13]; u32 offset;}[count]`
  (27-byte packed records). Only method 0 (stored) is accepted; all shipped archives use it.
  Lookup is a case-insensitive name compare. `lib.cfg` can redirect to another drive (CD).
* **BMAP** (`.pbf`, MIP levels): `BMHD` = `u8 format, u32 w, u32 h, u32 stride, u8`, then `DATA`.
  Formats (all verified visually): 0 = 4-bit indexed (low nibble = left pixel), 1 = 8-bit indexed,
  2 = 4-bit indexed using the palette's alpha, 3 = RGB565, 5 = ARGB4444.
  Indexed formats use a `CMAP` chunk of u32 `0xAARRGGBB` entries, either in the MIP (shared by all
  levels) or in the BMAP.
* **MIP** (` MIP`): `MPHD` = `u8 format, u32 log2w, u32 log2h, …, levels`, optional `CMAP`, then
  one BMAP per level (each half the previous size).
* **SRB** (` SRB` sprite): `SRHD` (floats: scale/size), `SRH2`, followed by a ` MIP`.
* **3DO4** objects (`obj3d.c`, loader @ 0x4c9e10, parse list @ 0x56ff28): chunks `PREP`(skipped),
  `XYZS` vertices, `NORM` normals, `PLAN` planes, `TEXC`, `STRN` (NUL-separated texture names),
  `HAND` (attach points), `PRIM`.
  `PRIM` is a display-list tree: first u32 = self-relative root offset, then instructions whose
  first u32 has the opcode in the low byte (`0xff` ends the stream; high bit = visited flag).
  Instruction lengths (`FUN_004cf1b0`):

  | op | length | known meaning |
  |----|--------|---------------|
  | 01 | 4 | end/nop |
  | 03, 08 | 0x18 | 03 polygon/draw, 08 BSP 3-way (front/on/back children) |
  | 04, 17 | 8 + 4·n | 04 child list |
  | 05 | variable (`FUN_004cc7b0`) | sub-dispatch, 64 entries (table @ 0x570220) |
  | 06, 0e, 14 | 0x0c | 06 BSP "if front" child; 0e texture binding (resolved via `FUN_004d60d0`) |
  | 07, 0b, 15, 18 | 0x10 | 07 BSP front/back |
  | 09, 0a | 0x14 | |
  | 0c, 1b | 0x0c + 4·n | 1b polygon with BGRA colour + n vertex indices |
  | 0d, 13, 16 | 0x24 | |
  | 0f, 1a | 16·(n+4), n=dword 15 | |
  | 10 | 8 + 4·n | |
  | 11 | variable (`FUN_004cf9a0`) | |
  | 12 | 0x1c | |
  | 19 | 0x28 | |
  | 1c, 1d | 0x0c + 8·n | |
  | 1e | 12·(n+1) | |
  | 1f | 0x10 + 12·n | |
  | 20, 21 | 16·(n+1) | |
  | 22 | 0x10 + 20·n | |

  Interpreter: `FUN_004c9730` (dispatch via jump table @ 0x570330). Reimplemented in
  `src/scene/objdraw.c`. Instruction pointers are PRIM byte offsets (`-1` = none); children
  usually precede their parents and the root is last. Semantics, with `front` meaning
  `dot(plane.xyz, camera_in_object_space) + plane.w >= 0` (0x4c7880):

  | op | layout (dwords) | behaviour |
  |----|-----------------|-----------|
  | 04 | n, child[n] | draw children in order |
  | 05 | child, flags, … | material: flags 1 = texture (STRN name + ".mip"), 0x10 = n textures (animated), 0x20 = per-car texture slot, 2/4 = extra dword each (4 = mode), 8 = two dwords (e.g. 10, 0.45: specular). Field order: name(s)/slot, f2, f4, f8 |
  | 06 | plane, child | draw child if front (back-face / BSP cull) |
  | 07 | plane, a, b | front ? a : b |
  | 08 | plane, c2..c5 | back: c2,c4,c5; front: c5,c3,c2 |
  | 09 | plane, c2..c4 | back: c2,c4; front: c4,c3,c2 |
  | 0a | plane, c2..c4 | back: c2,c3,c4; front: c4,c3,c2 |
  | 0b | plane, a, b | back: a,b; front: b,a (painter's split) |
  | 0c | target, n, … | jump |
  | 0d/13/16 | tx,ty,tz, a,b,c, 1.0, child | transform: object→parent = T·Rz(a)·Ry(b)·Rx(c) (standard right-handed) |
  | 0e | STRN name, (runtime) | external object: load name + ".3do" and draw its root |
  | 0f | plane,cell ×4, cell, child, rt×4, n, {x,y,z,child}[n] | track cell: draws `child` (word 10) then entries sorted by distance (far first); the 4 planes clip children; linked cells form the track's spatial graph |
  | 10 | n, data[n] | data table (track-section lookup), not drawn |
  | 11 | src, arg, cmp, n, {float thr, child}[n] | switch: src 0 = distance to vertex `arg` (LOD), 3 = animation ticks/arg, 4 = variable; cmp 1 `<=`, 2 `>=`, 3 `==`, 5 = direct index |
  | 14 | var, value | set variable |
  | 17 | n, idx[n] | transform these vertices now (see vertex cache) |
  | 18 | vertex, radius, child | sphere visibility test |
  | 19 | v[8], child | bounding-box visibility test |
  | 1b–1e | colour, n, idx[n], [norm[n]], [bgra[n]] | flat / gouraud / lit / lit+gouraud polygon |
  | 1f–22 | ?, colour, n, uv[n]{f,f}, idx[n], [norm[n]], [bgra[n]] | textured variants |

  Polygon colour: if bit 0x800 of word 0 is set, the colour dword is literal 0xAARRGGBB;
  otherwise its top byte indexes the current colormap. Per-vertex colours modulate as
  `c * (m + 1) >> 8`. Textures combine with `GL_MODULATE`.

  **Vertex cache:** a vertex is transformed the first time a polygon uses it during an object's
  draw (0x4cfbb0 checks the XYZS runtime slot) and that result is reused. Geometry that spans
  transform frames (suspension arms between chassis and hub) depends on this.

  **HAND**: `{u32 STRN name, u32 PRIM node}` pairs, named nodes the game animates or enters:
  car `ptach`, `poilp`, `pfuel`, `pvoltage` (gauges), `rfwheel`/`rfhubframe`… (wheels),
  `head`, `arml`/`armr`, `steer`, `shifter`, and entry points `car`, `cockpit`, `shadow`.
  The car root just lays these out side by side (20 m offsets) for authoring.
  `shadow` is one quad (Lotus: x −1.665…2.6, y ±1.12, z −0.3 in the car frame, 2 cm above
  the tyre contact patch), textured with `<car>shad.mip` (black, soft alpha) and vertex
  alpha 0xde. The game has a "type of car shadows" option (`[Graphics] shadows`, global
  0x7745f8, default 2, registered at 0x486e00). TODO(verify): how each type places the
  card (car frame or projected onto the track). Our front ends don't draw it: fixed in the
  car frame, it tilts with the body and cuts into the track under depth testing. Shadows
  will come from the renderer's lighting.

* **Tracks**: `<track>.3do` (root = list of section groups + `0x10` lookup tables) plus
  `SKY.3DO` (5-vertex dome, ±50.8 km) and `HORIZ.3DO` (10 km textured ring), both centred on the
  camera and drawn first. External objects (`*.3do`) are placed with op 0x13.
  Units are meters; x/y is the ground plane, z is up.
* **`.trk`** (`TRAK`): track section/surface model used by physics. Track visuals are `<track>.3do`.
* **`.rpy`** (`RPLY` v2): `RPHD`, `WKNF` (weekend), `DRLS`/`DRNT` (drivers), `LPTB`/`LPRO` (laps),
  `RPTP` (telemetry stream).

## Player-car simulation (as run by the bootstrap)

Findings from getting the original car physics to run (`src/sim/`, `gplsim`). Addresses are
gpl.exe 1.2.0.2.

* **Timing.** The car is ticked at 36 Hz (`FUN_004a4a20`, called from the per-tick background
  update `FUN_00452480`) with 8 sub-steps of dt = 1/288 s (constants 0x559530 = dt,
  0x559538 = dt/2). Each sub-step is a Heun predictor/corrector: `FUN_004a38f0` (inputs,
  predictor), `FUN_004a41f0` (corrector), `FUN_004a41e0` (derivatives), `FUN_004a4220`
  (state copy).
* **Multibody model.** 12 bodies (chassis, fuel, hubs, wheels, engine, clutch, output shaft,
  head; table 0x547b68, 0x504 bytes each: mass +0x5c, inertia +0x60..0x68), 45 state values at
  0x78ac80 (chassis x, vx, y, vy, z, vz, quaternion x y z w, angular velocity, then hubs,
  wheels, drivetrain; engine speed is state[34], rpm = state[34] * 9.549). Hub/wheel masses
  come from the tyre/wheel records 0x5b1dc8.. (filled by static constructors 0x410ca0..).
* **Equation compiler.** The equations are "recorded" once (mode 2) and compiled to x87 code
  (`FUN_004ad250` builds an expression DAG, `FUN_004ae3a0`.. emit). Ops: 0 add, 1 add then
  `fprem` by 2π (signed remainder), 2 sub, 3 mul, 4 copy, 5 neg, 6 reciprocal (1.0 when
  (bits & 0x7f000000) == 0), 7 sqrt, 8 sin, 9 cos, 10 min(x, 0), 11 abs, 12 push cell address,
  13 push value, 14 call (eax = esp → argument block), 15 table lookup `0x4a7feb`
  {x0, 1/dx, n (int), ?, y[0..n]} (linear, extrapolating). Blocks: 0x7be7d8 predictor,
  0x7be72c derivatives, 0x7bedf0[4] per-wheel tyre/contact, 0x7bee40 drivetrain,
  0x7bee00 corrector, 0x7be894 state copy. The bootstrap replays a recorded tape instead.
* **Road contact goes through the collision system** (object 0x6cc098): the track's 3D model
  (`<track>.3do`, loaded by the papy loader `FUN_004c9990`) is indexed by its `T<collision`
  objects (`FUN_004650d0`), the broad phase asks the track for surfaces near each player part
  (`FUN_004650f0`, cached in a map at +0x3314), contacts are grouped by a flood fill over the
  contact graph (`FUN_00473070`, `FUN_004723d0`, `FUN_00472160`), and each wheel/surface
  contact calls `FUN_004708e0` (5 stack arguments), which runs the wheel's contact block via
  `FUN_0049e300` with the surface plane (normal, offset). Without it the car falls through
  the road.
* **Car on track.** The car object (0x6bf080 + i*0x608) must be in the running-order list
  (links car+4/+8, `FUN_0046bc90`); the pose tracker for the simulation side is
  0x6bbc40 + i*0x29c (+0x4c pose object given to the collision shapes, +0xe0 physics pose).
* **Engine and damage.** Per-tick engine model `FUN_0049b8e0` (car+0xc object): power fraction
  +0x80 (1 − damage), fuel (double) +0x60, oil/water, random failures from `rndUniform`.
  The papy RNG (0x949d78) is multiplicative: an unseeded (zero) state fails the engine at once.
* **Controls.** `FUN_004a2770`/`FUN_004a2c90` read control channels (float at
  0x76b2d8 + ch*8, analog flag 0x76c798 + ch*0x1d): 4 clutch, 5 throttle, 6 brake, 7/8 steer
  left/right, 0xb/0xc shift down/up, 0x18 starter (animation state machine 0x78adfc 5..7).
  They are only read when game state 0x5fca4c == 3, the controls-disabled flag 0x78ae14 is
  clear (`FUN_004a10e0(0)` when entering the car) and the view car (0x5fcc13+0xc) is the
  player's. Session phase 0x5fca54 == 1 holds the brakes. Gear 0x55d2ec: 0 R, 1 N, 2.. forward.
* **Setups.** Setup files are PIFF `STGP`; 1.2.0.2 parses versions 2–3 (`FUN_004892c0`).
  Without a file the car's default setup is used (`FUN_004889c0`); derived values (corner
  loads etc.) are computed at placement (`FUN_00489f70`).

## Game data layout expected

`cars\cars67\<team>\{<team>.3do,<team>.dat,*.mip,*.srb}`, `tracks\<name>\{<name>.dat,track.ini,*.lp,…}`,
`layout\` (UI: `.lyt` + `.pbf`), `sound\`, `font\`, `objs\`, `effects\`, `players\`, `replay\`.
