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

## Car physics model

Everything below was found by reading the decompilation and dumping constants from `gpl.exe`
1.2.0.2 (addresses are VAs). **Nothing has been differentially tested against the running
original yet**: treat formulas as strong readings, and every TODO(verify) as open.
Units are SI unless noted. Car frame: x forward, y left, z up.

The original uses **0.02538 m per inch** (not 0.0254) wherever it converts garage units, and
lb/in → N/m as **175**. Reproduce these; they change the numbers.

### Overview and timing

* The player car is ticked at 36 Hz (`FUN_004a4a20`, called from the per-tick background update
  `FUN_00452480`) with 8 sub-steps of dt = 1/288 s (0x559530 = dt, 0x559534 = 288,
  0x559538 = dt/2). `FUN_004a12e0` sets the sub-step count to round(288 / taskGetRate()).
* Per tick: controls `FUN_004a2770` (once), then per sub-step:
  1. `FUN_004a38f0`: inputs spread over the sub-steps, shift state machine, rev limiter,
     **predictor** (block 0x7be7d8), velocity solve (0x7be72c), state readout (`FUN_004af120`
     → 0x78ac80), pose to the collision world (`FUN_004a40e0`);
  2. collision contacts run the four per-wheel tyre blocks (0x7bedf0[i]);
  3. `FUN_004a41e0`: force block 0x7bee40;
  4. `FUN_004a41f0`: **corrector** (0x7bee00) and velocity solve again;
  5. contacts and forces again at the corrected state (they become F₀ of the next step);
  6. `FUN_004a4220`: commit (block 0x7be894).

  Then once per tick `FUN_004a4230` → engine housekeeping `FUN_0049b8e0` (dt = 1/36), and
  `FUN_004a2420` → tyre thermal model `FUN_004abbf0`.
* Integrator: Heun (explicit trapezoid, RK2) on positions and **spatial momenta**: predict
  q = q₀ + dt·v₀, h = h₀ + dt·F₀; correct q = q₀ + dt/2·(v₀+v₁), h = h₀ + dt/2·(F₀+F₁). The
  collision world's rigid bodies use the same scheme (`FUN_004e3ed0` predictor, `FUN_004e4140`
  corrector, `FUN_004e3e30` commit).

### Equation compiler (expression runtime 0x475xxx–0x477xxx, 0x4b0f10–0x4b12d0)

The equations are written once as generic code over *handles* (slot → float cell) and compiled.

* A handle is a **variable** if its cell lies in [0x79bd38, 0x79f3e8) (3,700 cells, test
  `FUN_00475ac0`), otherwise a **constant**. 0.0 and 1.0 are shared cells (0x703480, 0x559518;
  the cells from 0x559518 hold 1, −1, 2, 0.5, π, 2π).
* `FUN_00477010(mode)` swaps the operator vtables (`PTR_0055960c` binary, `PTR_00559610` unary):
  mode 0 = symbolic with constant folding (x·0 → 0, x·1 → x, x+0 → x; `FUN_004761c0`,
  `FUN_00475f00`), mode 1 = plain numeric, mode 2 = mode 0 plus emitting every op on a variable.
* Ops: 0 add, 1 add then `fprem` by 2π (signed remainder; the mode-0/1 versions loop into
  [0, 2π)), 2 sub, 3 mul, 4 copy, 5 neg, 6 reciprocal (1/0 = 1; the JIT tests
  `(bits & 0x7f000000) == 0`), 7 sqrt, 8 sin, 9 cos, `+=` (0x476490), 10 min(x, 0), 11 abs,
  12 push output cell, 13 push value, 14 native call (argument block 0x703400), 15 table lookup.
* `FUN_004af390` (from `FUN_004a2030`) sets the model up in mode 0, records in mode 2
  (`FUN_004af530`), then switches to mode 1. The original compiles the record to x87 code
  (`FUN_004ad250` builds an expression DAG, `FUN_004ae3a0`.. emit); the bootstrap replays a tape
  (`src/sim/fix/tape.c`).
* Effect: masses, inertias, joint axes and offsets are constants, so the generic 6×6 spatial
  algebra folds down to its non-zero terms. Masses become variables only when the template mass
  is negative (`FUN_004b0640`; fuel, hub/wheel masses set at runtime).
* **Fidelity consequence:** every recorded op rounds to a float cell and folding removes
  operations. Bit-exactness would require reproducing the folded sequence; a clean rewrite
  should aim for a measured tolerance against the oracle instead.
* **Table lookup** `0x4a7feb(table, x)`: table = `{float x0, float 1/dx, int32 n, ?, y[0..n]}`;
  f = (x − x0)/dx, i = round-to-nearest(f) clamped to [0, n], result `Y(i) + (Y(i+1) − Y(i))·(f − i)`
  with Y(i) = word i+3. Extrapolates linearly at both ends, using the forward difference even for
  negative fractions. Used for springs, dampers, engine torque and tyre curves.

### Bodies and joints (template table 0x547b68, 12 × 0x504 bytes, count 0x54b798)

Record: +0x00 name, +0x20 parent name, +0x40 joint flags, +0x44..4c joint origin in the parent,
+0x50..58 joint-frame Euler angles (deg, ZYX, `FUN_004b41d0`), +0x5c mass, +0x60..68 principal
inertias. Tree links +0x6c parent, +0x70 sibling, +0x74 first child (`FUN_004aee20`, matched by
name; parent "inertial" = root, list 0x7beb20).

Joint flags: 0x1/0x2/0x4 free translation along joint x/y/z; 0x18 → one free rotation about
axis ((f>>3)&3)−1; 0x20 free 3-D rotation (quaternion + ω, 7 states); (f>>7)&7 = 1..6 a
*prescribed* translation (1–3) or rotation (4–6) bound to one of 9 input cells 0x7be708..
(not a DOF); 0x40 rotation does not enter the geometry (identity matrix; spinning parts).
+0x78 free-DOF count, +0x7c list, +0x94 diagonal 6×6 locked-direction mask.

| # | body | parent | flags | origin (template) | mass | inertia | role |
|---|---|---|---|---|---|---|---|
| 0 | chassis | inertial | 0x27 | 0 | 584.8 | 39.6/324.1/324.0 | free 6-DOF sprung mass |
| 1 | fuel | chassis | 0 | (0.35, 0, 0.05) | 110.5 | 11.05 | welded; mass = fuel kg every tick (`FUN_0049fca0`) |
| 2/4 | lf/rfhub | chassis | 0x304 | (1.52, ±0.762, −0.022) | 18.13 | .35/.05/.35 | z slider (suspension) + prescribed z rotation (steering) |
| 3/5 | lf/rfwheel | hub | 0x50 | 0 | 0 | Iyy .55 | spin about y (mass carried by the hub) |
| 6/7 | lr/rrwheel | chassis | 0x54 | (−0.893, ±0.762, 0.013) | 31.6 | .44/.68/.44 | z slider + spin (no separate rear upright) |
| 8 | engine | chassis | 0x48 | 0 | 0 | Ixx .05 | crank about x (torque reaction rolls the car) |
| 9 | clutch | chassis | 0x48 | 0 | 0 | Ixx .03 | gearbox input shaft |
| 10 | outshaft | chassis | 0x48 | 0 | 0 | Ixx .04 | gearbox output shaft |
| 11 | head | chassis | 0x07 | (0.05, 0, 0.41) | 3 | 0 | driver's head on 3-axis springs |

`FUN_004a12e0` refuses the model unless it has 45 states. Per-car values overwrite the template
in `FUN_0049e990` (see "Chassis, suspension, steering, aero").

**State vector** (45 floats at 0x78ac80; order from the depth-first walk `FUN_004af140`):

| idx | meaning |
|---|---|
| 0–5 | chassis x, vx, y, vy, z, vz (world position, **world-frame** velocity) |
| 6–9 | chassis quaternion x, y, z, w (body → world) |
| 10–12 | chassis angular velocity, **body frame** |
| 13, 14 | LF suspension travel and rate (slider coordinate) |
| 15, 16 | LF steer angle (prescribed) and its rate (TODO(verify): stays 0) |
| 17, 18 | LF wheel spin angle (wrapped to 2π) and rate |
| 19–24 | RF: travel, rate, steer, steer rate, spin angle, spin rate |
| 25–28 | LR: travel, rate, spin angle, spin rate |
| 29–32 | RR: same |
| 33, 34 | engine angle, speed (rpm = ω·9.5493) |
| 35, 36 | clutch shaft angle, speed |
| 37, 38 | output shaft angle, speed |
| 39–44 | head x, vx, y, vy, z, vz relative to the chassis |

Inputs (0x78abf8.., copied to 0x7be708.. by `FUN_004af000`): 0/1 LF/RF steer angle, 2 throttle,
3 brake, 4 clutch engagement, 5 gear (float), 6–8 TODO(verify).

### Multibody dynamics (momentum-based articulated-body algorithm)

* Spatial vectors are [linear; angular]. The linear part is in the **joint frame** (parent
  orientation × fixed joint rotation, before the joint's own rotation), the angular part in the
  **body frame**. X (+0x3e4) = [[E₁, 0], [r̃E₁, E₂]] maps forces/momenta child → parent; Xᵀ maps
  velocities parent → child (Featherstone). For the root the joint frame is the world, hence
  world linear and body angular chassis velocities.
* The integrated quantity is each body's spatial momentum h. After every position update h is
  re-expressed in the new frames (linear part × R_jointᵀ(new)·R_joint(old), angular part ×
  R_bodyᵀ(new)·R_body(old), `FUN_004b3bd0`). This co-rotation produces the gyroscopic −ω×h terms
  (including wheel gyroscopics under steering) without computing them (inference, strong).
* Quaternion update q ← normalize(q + q⊗(½·dt·ω, 0)) (Hamilton product, body ω), renormalised at
  every stage (`FUN_004b4c80`, `FUN_004b4ba0`).
* Velocity solve (block 0x7be72c): inward pass `FUN_004af690` (children first: zero the force
  accumulator +0x39c, I_A = I, push X·(M·I_A)·Xᵀ and X·M·(h − I_A·q̇) into the parent, M = locked
  mask); outward pass `FUN_004af870`/`FUN_004afd90` (v = Xᵀ·v_parent, rhs = (1−M)(h − I_A·v),
  q̇ = rhs/D for one DOF; for the chassis an in-place LDLᵀ/Crout of the selected block
  `FUN_004af980` + substitution `FUN_004afbd0`). O(n), no global mass matrix. The diagonal mask
  instead of the full projection is exact only because every non-root articulated inertia is
  diagonal in its joint axes in this tree (inference). At the end `FUN_0049e4f0`/`FUN_0049e4c0`
  reset the per-wheel accumulators (0x78a7f0, 0x78a7a8..b4).
* Body working fields: +0x124 spatial inertia diag(m,m,m,I), +0x2cc joint translation, +0x2d8
  joint rotation, +0x2fc/+0x308 joint frame in world, +0x32c/+0x338 body pose in world, +0x35c
  joint quaternion/angle, +0x36c momentum, +0x384 joint rates, +0x39c force accumulator, +0x3cc
  spatial velocity, +0x3e4 X, +0x474 articulated inertia. Saved at step start (commit block):
  +0x1e4..+0x2b4, with h₀ = I·v rebuilt from the solved velocity.

### Applied forces (block 0x7bee40 = `FUN_0049f330` + `FUN_0049fcf0`)

Each element adds a wrench to a body's accumulator (+0x39c) and subtracts X·f from its parent.
**The order matters for float results:**

1. drivetrain projection `FUN_0049f330` (velocity level, see "Drivetrain");
2. external collision wrench from the pose object (+0x158/+0x164, `FUN_004a0020`/`FUN_004a14f0`);
3. gravity m·(0, 0, −9.80665) (0x55d0d0) rotated into the joint frame, on chassis, fuel, both
   front hubs and both rear wheels (`FUN_0049fd80`); head, front wheels and shafts get none
   (TODO(verify): whether `FUN_004a4d50`'s m·9.8 also reaches the player through the collision
   proxy);
4. aero `FUN_0049fe30`;
5. front anti-roll bar, LF and RF spring/damper, rear anti-roll bar, LR and RR spring/damper;
6. engine torque (`FUN_004a03a0` → native `FUN_004a0460`), gearbox drag `FUN_004a0490`, clutch
   `FUN_004a0520`;
7. brakes ×4 `FUN_004a0780`, limited-slip differential `FUN_004a0970`, head `FUN_004a0c10`.

**Implicit Coulomb friction** (`FUN_004a0710`; clutch, brakes, LSD): the torque that would null
the relative speed within one step, `T_req = I·ω/dt + τ_current`, is clamped to ±capacity and
applied with a minus sign. It sticks when |T_req| ≤ capacity and slides otherwise; it can stop a
wheel but never reverse it. This explicit dt is the main step-size-dependent element.

### Tyres and road contact

**Call chain.** For each wheel/surface contact the collision system calls `FUN_004708e0`, which
takes the surface plane (n, d) and kind (`surface[1] & 0x3fffffff`) and calls `FUN_0049e300`.
That writes the plane into cells (0x78aaf8.., 0x78aa54), the contact's anchor point into
0x78aa30.., the kind into tyre state +0x98, and runs the wheel block 0x7bedf0[i] (recorded by
`FUN_0049da40`). The block returns `|F[1]| + 0.25·|F[0]|`; `FUN_004708e0` multiplies it by the
surface hardness 0x55b8b8[kind] and compares with 20000 for impacts and damage. **The tyre force
law is native C** (`FUN_004ab2e0`, via the op-14 thunks 0x55b900[i] = `FUN_0049d900/950/9a0/9f0`).

**Wheel geometry** (`FUN_0049da40`):
* Camber = (camber cell + gain·travel [+ steer camber (car +0x84)·steer, fronts]) × side
  (0x55d0a8 = −1, +1, −1, +1); toe = (bump steer·travel + toe) × side (0x55d098 = +1, −1, +1, −1);
  bump steer is 0 for every 1967 car.
* Contact frame `long = normalize(axle × n)`, `lat = normalize(n × long)`; sγ = axle·n,
  cγ = axle·lat.
* With h = n·wheelCentre + d, rim radius Rr = record+0x04 (0.202 m), sidewall height H =
  record+0x18 (0.108 m F / 0.135 m R): `rimPen = min(0, h − Rr(cγ + |sγ|))`,
  `defl = min(0, h − (Rr(cγ+|sγ|) + H·cγ²)) − rimPen` (bounded to [−H·cγ², 0]), loaded radius
  `Re = Rr + cγ·(Rr|sγ| + H·cγ² + defl)`, ωR = ω·Re.
* Contact-point velocity without spin, split into Vx, Vy, Vn. Stiction anchor displacement
  D = contact − anchor, Dx = D·long − ωR·dt, Dy = D·lat.
* `FUN_004ab2e0(&Fstick, &Fx, &Fy, &Fz | Vx, Vy, Vn, ωR, defl, rimPen, sγ, Dx, Dy)`; then
  F = Fx·long + Fy·lat + Fz·n (+ Fstick·long), clamped to ±20000 N local x and ±50000 N local z
  in the wheel frame (`FUN_0049e270`, TODO(verify) axes), force and r × F added to the wheel.

**Tyre state** (0x79b8d0 + i·0x111, `FUN_004a1740`/`FUN_004a1b10`); +0x00..0x40 copied from the
tyre record (+0x20..+0x60), chosen per wheel through 0x54cd08[car tyre type]:

| off | value | meaning |
|---|---|---|
| +00 | setup pressure (default 20/28) | cold pressure, psi |
| +04 | 24 F / 26 R | optimum hot pressure |
| +08, +0c | 450/650, 7700/9100 | tread / carcass heat capacity, J/K |
| +10, +14 | class tables 0x55d330.. | μx0, μy0 |
| +18 | −8.5e-5 /N | friction load sensitivity k |
| +1c | −μx0/(2k) | friction load cap (≈6.8–9.3 kN) |
| +20, +24 | 19.0…20.4, −0.0014…−0.0015 | Cα = a·F + b·F² (per rad) |
| +28 | 6785.7 = −a/(2b) | stiffness load cap |
| +2c | 1.13 | Cκ/Cα |
| +30, +34 | 6.67e-6, 6.67e-4 | unused by the tyre functions (wear? TODO(verify)) |
| +38 | 250 W/K | tread ↔ carcass conductance |
| +3c, +40 | 400 K, 505 K | optimum tread temperature, clamp |
| +50 | 1.0 | grip scale (wear/damage hook?) |
| +54, +58, +5c | computed | grip factor, μx, μy |
| +60..74 | 295 K at start | 3 tread + 3 carcass temperatures |
| +78, +7c, +80 | computed | pf = 0.25 + P_hot/32, hot pressure, Kz = K11[kind]·pf |
| +94.. | per step | sγ, kind, c_rr, F_rr, abs ωR, sliding/rolling power, Fx, Fy, 1−g, slips |

Tyre records (6 at 0x5b1dc8 + r·0x68, static constructors 0x410ca0..0x4118f0; r0–1 front, r2–5
rear): free radius 0.31725 / 0.34263 m, rim radius 0.202, tread width 0.102…0.165 m, wheel mass
17.5, 18, 29, 29.7, 30.5, 31.6 kg (copied to the wheel bodies), tread area, sidewall area, camber
stiffness ratio 1/11 F, 1/14 R. Class μ tables: front μx0 {1.16, 1.22, 1.40, 1.52}, μy0 {1.10,
1.20, 1.35, 1.45}; rear μx0 {1.16, 1.26, 1.45, 1.58}, μy0 {1.10, 1.24, 1.41, 1.53} (index = car
class; TODO(verify) which carset).

**Force law** `FUN_004ab2e0` (in contact, defl < 0):
```
den = max(|Vx|, 6)
α   = atan2(−Vy, den)              κ' = atan2(ωR − Vx, den)       (slips as angles)
F   = Kz·defl                      vertical: linear spring, no damping
Fs  = min(F, 6785.7);  Cα = (a·Fs + b·Fs²)·pf;  Cκ = 1.13·Cα
F ≥ cap: F = cap, μ = μ0/2         else μ = μ0 + k·F                (x and y)
μ  *= grip(+54) · camberGrip[i](sγ)
rimPen < 0: Fz += D10·Vn + K10·rimPen;  μ *= 0.22
sy = Cα·α/(F·μy);  sx = Cκ·κ'/(F·μx);  s = √(sx² + sy²)
f  = T_F(s);  g = T_G(s);  fc = T_F(−camberRatio·Cα·sγ/(F·μy))
u  = ((Cα·μx)/(Cκ·μy)·g + (1 − g))·(−Vy);  w = ωR − Vx;  L = √(u² + w²)
Fy = (g·fc + f·u/L)·F·μy;   Fx = f·w/L·F·μx
```
* T_F (0x55bf78): x0 −31.4, dx 0.2, 314 points, odd: 0.22 @0.2, 0.66 @1, 0.917 @2, **peak 1.0 at
  s ≈ 3–3.4**, 0.96 @6, 0.887 @10, 0.76 @20, 0.71 @31.4. Hand-tabulated.
* T_G (0x55c470): filled by `FUN_0049e530` with cos²(πs/12.4) for |s| < 6.2, else 0. It blends
  the force direction from the normalized-slip vector (adhesion) to the sliding velocity.
* Camber grip (0x55b910 F, 0x55b9c0 R, `FUN_0049e8c0`): 0.8 + 0.2·2^(−(sγ/γ0)²), γ0 = 3° F / 4° R,
  domain ±0.2 rad.
* Rolling resistance F_rr = c_rr·F; torque radius·F_rr is added to 0x78a7a8[i], which the brake
  routine treats as Coulomb friction on the wheel.
* Front aligning moment `Mz = (0.11929·T_T(s) − 0.02538)·Fy` (T_T 0x55ba80: −1.2 at s = 0, peak
  0.23 near s ≈ 6, 0.12 at 31.4), accumulated by `FUN_004a4640` into 0x78ae38.. for steering.
* Low-speed stiction when |Vy| + |ωR−Vx| + |ωR| < 1.3 m/s: d < 1 cm → `Fy −= 2000·Vy + 140000·Dy`,
  `Fstick += (−140000·Dx + 2000·(ωR−Vx))·brake` (*0x7be714, TODO(verify) brake pedal); d < 1.5 cm
  → the same with d scaled to 1 cm and the anchor dragged; otherwise the anchor resets. The mode
  goes to 0x78a828.
* Not in contact: zero, except rim-only contact (rimPen < 0): stiff damped rim spring, viscous
  friction V10 limited by MU10·Fz, sparks above 150 N.

Real-tyre reading: a normalized-slip ("similarity") combined-slip model with a friction ellipse,
brush-like peak at 3μF/Cα (≈10° at 3 kN, bias-ply-like), post-peak fall-off, degressive load
sensitivity of friction and cornering stiffness, and no relaxation length.

**Thermal model** `FUN_004abbf0` (per tick):
* `c_rr = min(1, rr0[kind] + rr2[kind]·ωR²)/pf`; `P_hot = P_cold·mean(T_carcass)/295`;
  `pf = 0.25 + P_hot/32`; `Kz = K11[kind]·pf`.
* Sliding power `|(Fx(1−g)(ωR−Vx), Fy(1−g)(−Vy))|` goes into the tread zones with weights
  {1 ∓ 3.58γ', (pf+1)/2, 1 ± 3.58γ'} (edges ÷ (pf+1)/2, ±8° clip; γ' = sγ, sign-flipped for left
  wheels); rolling power F_rr·|ωR| into the carcass; both × surface heat factor 0x558e88.
* `Ts += (w·Ps − 250(Ts−Tc))/C_t·dt`; `Tc += (Pr + 250(Ts−Tc))/C_c·dt`; cooling
  `−(T−295)·area·12·√(v+2)·dt/C` (v = car+0x4f8); lateral carcass conduction 0.03; clamp 505 K.
* Grip factor = grip[kind]·(+50)·(1 − (P_hot − P_opt)²/1280)·(1 − 1e-5·(max Ts − 400)²).
* Effects: skid marks/smoke when Ps/C_t > 55 K/s on kinds 1–7 (0x56c3c0), dust on 5–7, squeal.

**Surface materials** (18 kinds; material-pair tables, rows 0x10 metal and 0x11 tyre):

| kind | grip 0x558e40 | K11 (N/m) | rr0 | heat | bumps | probable surface |
|---|---|---|---|---|---|---|
| 1 / 2 / 3 | 1.00 / 0.96 / 0.90 | 1.4e5 | .01 | 1.0 / .9 / .6 | profile | asphalt variants |
| 4 / 5 | 0.58 / 0.65 | 9e4 / 1.1e5 | .04 / .02 | 0 | grid | grass, dirt |
| 6 / 7 | 0.80 | 2.5e4 / 3e4 | .45 / .30 | 0 | grid | sand, gravel |
| 8 | 0.10 | 1.5e3 | .01 | 0 | – | very soft (hay bales?) |
| 9 | 0.90 | 1.4e5 | .01 | 0.7 | – | concrete/pit? |
| 10–15 | 1.0, .45, .7, .4, .4, .8 | 3e4…1.2e5 | | | – | barriers/objects |
| 16 / 17 | 0.9 / 1.0 | 1.4e5 | | | – | car metal / tyre (car-to-car) |

rr2 = 4e-6 on asphalt (1.6e-5 grass, 6e-5 sand). Rim row on tarmac: K10 = −1.1e6, D10 = −1.3e4,
V10 = −2000.

**Track surface** (`.trk`, module 0x45f400–0x467100): `TRAK` v3000; header, sections,
sections×strips×0x20 records, 32-bit binary angles. Runtime sections (0x5a0 bytes,
`FUN_00460da0`) are straights or arcs. `FUN_004649a0` maps world (x, y) to (t, dlat) and the
lateral strip (boundaries linear in t); the strip's first word is the surface kind. Strip height
is a ruled cubic patch `z = Z0(t) + u·ΔZ(t)` (`FUN_00465d00`); the normal is normalized with a
table rsqrt (0x697a10) + one Newton step. Bumps (`FUN_00461f40`): kinds 1–3 use a 1-D profile
every 0.2 m along the track from recursive Hermite midpoint subdivision with Gaussian offsets
(σ = L·0.013·0.01, `rndSeed(1)`, deterministic per track; `FUN_00460e60/00460f20`); kinds 4–7 a
tiled 16×16 grid, 0.2 m pitch, −8.5…+8.8 mm (0x558a40). The broad phase `FUN_004650f0` turns
track queries into composite surface objects cached at cs+0x3314.

### Engine

* Engine object at car+0xc (`FUN_0049b200`), initialised by `FUN_0049b750(engine, car, type,
  durability)` → `FUN_0049b230`. Fields: +0x10 redline, +0x1c ambient 20 °C, +0x20 speed, +0x24
  rpm, +0x28 throttle, +0x2c/+0x30 gross/friction torque, +0x34/+0x38 gross/friction power,
  +0x3c/+0x40 water/oil quantity, +0x44/+0x50 oil/water °C, +0x4c/+0x58 oil/fuel pressure, +0x60
  fuel kg (double), +0x80 power fraction, +0x84 failure-time accumulator, +0x88 durability, +0x94
  forward gears, +0x98..+0xb8 default ratios and final drive, +0xc0/+0x1d0 gross/friction torque
  tables `{0, 0.005, 63, y[65]}` (0..12800 rpm in 200 rpm steps).
* **10 engine specs** (`PTR_DAT_00547ad8`, 0x68 bytes, names 0x547b00): 0 Repco V8, 1 BRM H16,
  2 Maserati V12, 3 Weslake V12, 4 Ferrari V12, 5 Honda V12, 6 Ford DFV, 7 "2.0L street",
  8 "2.0L race", 9 "2.5L race". Car spec +4 picks the engine (Lotus → 6); class ≠ 3 cars use
  engine class+7. Spec: +0/+4 low rpm & BMEP (psi), +8/+0xc peak-torque rpm & BMEP, +0x10/+0x14
  peak-power rpm & BMEP, +0x18 stroke (in), +0x1c displacement (in³), +0x20 cylinders, +0x24
  intake valves/cyl, +0x28 valve diameter (in), +0x2c redline, +0x30/+0x34 oil/water quantity,
  +0x38/+0x3c cooling coefficients, +0x40 forward gears, +0x44..+0x60 ratios R, N, 1–6, +0x64
  final drive. DFV: 78@0, 215@7300, 187@9300 psi; 2.55 in; 183 in³; V8; 2 valves; 1.34 in;
  redline 9400; R −2.733, 2.5/1.8/1.435/1.24/1.074, FD 3.4375.
* **Torque tables** (torque = MEP·V/4π): BMEP is a cubic through the three spec points with zero
  slope at peak torque (`FUN_0049b430`); friction MEP (`FUN_0049b370`, psi, Up = rpm·stroke/6
  ft/min) = `12.964 + 0.0030476·Up + 6.5476e-7·Up² + (1.1 + 60f²)·1.0593288e-7·rpm²` with
  f = `disp/(ncyl·61162.992)` / `(π/4·dia²·nvalves·0.00064516)`. Gross table = (BMEP + FMEP)·disp
  ·0.008987795 (`FUN_0049b6e0`), friction table = FMEP·disp·0.008987795 (`FUN_0049b320`). Friction
  does not depend on oil temperature.
* **Torque** `FUN_0049b7f0` (rpm = ω·9.5493): `Tg = gross(rpm)·pf`, `Tidle = 26·pf·1000/max(rpm, 1000)`,
  `T = max(Tg − Tidle, 0)·throttle + Tidle`, out = T − friction(rpm) (friction negated for
  rpm < 0). Idle settles at ≈1070 rpm (DFV); a healthy engine never stalls; engine braking
  ≈ −100 N·m at 9000 rpm. DFV 353.6 N·m @7300, 406 hp @8900, 399 hp @9400; Repco 352 hp, BRM 431,
  Maserati 388, Weslake 416, Ferrari 414, Honda 439.
* **Throttle path:** pedal (channel 5) → keyboard ramp (+1/18, −1/6 per tick) and traction aid
  (`FUN_004a1180`) → **squared** (`FUN_004a2770`), spread over the 8 sub-steps → shift overrides
  (`FUN_004a3bc0`) → **rev limiter** (`FUN_004a38f0`): `throttle *= 200/(rpm + 200 − redline)`
  above redline (the idle term is not limited).
* **Housekeeping** `FUN_0049b8e0` (per tick):
  * power fraction pf = 1 − d1 (d1 = engine damage, damage record +0xc & 0x3f, /63); for
    0.05 < d1 < 0.95, pf = 1 − d1/2 with probability d1; a second damage value d2 is subtracted;
  * fuel −= dt·P·240/3.6e9 kg (240 g/kWh indicated); empty → pf = 0 and an out-of-fuel event;
    fuel pressure 5.45·min(fuel/5, 1), below 1.09 a random ×0.65 starvation;
  * oil pressure 5.45·min(oil/(0.75·cap), 1)·min(rpm/(0.35·redline), 1); when < 3.27 above
    0.35·redline pf is multiplied by p/(0.6·p_nom), which is **1/0.6 = 1.67** in that branch
    (0x49bbd4; an original bug — keep it);
  * `Toil += dt·Pf/(oil·9200)`, `Twater += dt·P/(water·15000)`, each relaxing to 20 °C at
    k·(√v + 1); damage leaks reduce oil, water, fuel;
  * failure hazard (player, every ≥ 0.2 s over accumulated t): L = clamp(((P+Pf)·4e-6)², 0.3, 1);
    hazard = L·t/72000 + d1·t/900 (d1 > 0.05, rpm > 0.6·redline) + overheat (water > 100 °C,
    oil > 115 °C) + over-rev 10·t·(L·x)³ (x from 100 + 0.995·redline to 1.12·redline) + low oil
    pressure + flagged damage; **fails if rnd·durability < m·hazard**, m ∈ {0, 0.15, 0.6, 1.0}
    (option 0x5f8e88); a failure adds 0.6–1.0 to d1.
* The papy RNG (0x949d78) is multiplicative: an unseeded (zero) state fails the engine at once.

### Drivetrain, brakes, shifting, controls

* **Clutch** `FUN_004a0520`: engagement c = 1 − pedal, rate-limited (falls 10/s, rises 4/s, 1/s
  at low speed; `FUN_004a4010`); capacity 500·c N·m (0x55d250), implicit Coulomb between engine
  and clutch shaft; c ≥ 0.9 (0x53aad8) locks the two shafts in the projection. Auto-disengages
  when the engine is dead, or (manual) when slow with throttle < 0.2.
* **Gearbox drag** `FUN_004a0490`: −0.03·ω on the clutch shaft (0x55d248).
* **Projection** `FUN_0049f330`: Δω = P·ω on (engine, clutch, outshaft, LR, RR); the chassis gets
  −I·Δω·288 about x and y. P (0x55d1b8) is rebuilt by `FUN_0049f680` when the gear or clutch
  state changes: the inertia-weighted projection −M⁻¹Jᵀ(JM⁻¹Jᵀ)⁻¹J for ω_clutch = r·ω_out
  (r = 0x7755db[gear], neutral r = 0), ω_out = F·(ω_LR + ω_RR)/2 (F = 0x7755fb;
  **open-differential kinematics**), and ω_engine = ω_clutch when c ≥ 0.9.
* **Limited-slip differential** `FUN_004a0970`/`FUN_004a0ba0`: input torque
  T = (c < 0.9 ? τ_clutch : τ_clutch + τ_engine)·F·r; locking capacity |T|·k with k = setup+0x18a
  for T < 0 and +0x18e for T ≥ 0, k = cos(ramp)·(plates+1)·0.05 (`FUN_00489f70`); implicit
  Coulomb driving LR and RR to their mean. A ramp (Salisbury/ZF) LSD without preload.
  TODO(verify): which ramp is the power side.
* **Brakes** `FUN_004a0780`: per-wheel capacity `brake·Kb + 4 + 1e-4·ω² + roll_i` (0x55d118,
  0x55d11c; roll_i = tyre rolling-resistance torque); brake = pedal² spread over the sub-steps;
  reaction into the hub (front) or chassis (rear). Kb = T·bias front, T·(1−bias) rear, with
  T = μx0[class]/1.52 · car spec +0x100 (Lotus 1320 N·m), bias = setup % · 0.01. Aids: slip
  limiter `FUN_004a32a0`, hold ≥ 0.36 when stopped, full brake when driving is not allowed.
* **Gears** (0x55d2ec: 0 R, 1 N, 2.. forward; sequential channels 0xb/0xc or H-pattern
  0xd..0x14): upshift = 0.13 s hand travel, neutral 2 × 0.09 s, new gear (no clutch; auto-shift
  cuts throttle); downshift = 0.13 s (0.02 s if the hand is still on the lever), neutral,
  automatic blip 0.5 for 0.2 s if rpm > 1800, clutch forced open 0.15 s. Auto-shift
  `FUN_004a3680` predicts rpm with an effective radius 0.93·r and upshifts at
  {.75, .80, .85, .87, .87, .90}·redline. 0x78adfc is the arm animation state (1–4 shift, 5–7
  starter); the starter produces no torque (TODO(verify) stalling/restart).
* **Controls** `FUN_004a2770`/`FUN_004a2c90` read channels (float 0x76b2d8 + ch·8, analog flag
  0x76c798 + ch·0x1d): 4 clutch, 5 throttle, 6 brake, 7/8 steer left/right, 0xb/0xc shift
  down/up, 0x18 starter. Read only when game state 0x5fca4c == 3, the controls-disabled flag
  0x78ae14 is clear (`FUN_004a10e0(0)` on entering the car) and the view car (0x5fcc13+0xc) is
  the player's. Session phase 0x5fca54 == 1 holds the brakes.

### Chassis, suspension, steering, aero

* **Car spec table** `PTR_DAT_00546b58[type]` (7 × 0x108 bytes at 0x546420; names 0x546178:
  0 brabham, 1 brm, 2 coventry (Cooper), 3 eagle, 4 ferrari, 5 lotus, 6 murasama (Honda)). The
  car files under `cars/cars67/` hold no physics data.

  | off | meaning | brab | brm | cov | eagle | ferr | lotus | honda |
  |---|---|---|---|---|---|---|---|---|
  | +08 | dry mass kg (+77 kg driver in code) | 500 | 625 | 557 | 527 | 511 | 500 | 594 |
  | +0C/10/14 | inertia factor k (I = (m+77)·k) roll/pitch/yaw | .07/.56/.56 | = | = | = | = | = | = |
  | +18/1C | extra unsprung mass F/R | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
  | +20 | fuel capacity kg | 121 | 142 | 130 | 130 | 130 | 130 | 142 |
  | +24 | fuel inertia factor | 0.1 | = | = | = | = | = | = |
  | +28/2C/30 | fuel position from CG | .3, 0, .05 | = | = | = | = | = | = |
  | +34 | wheelbase m | 2.373 | 2.386 | 2.494 | 2.449 | 2.398 | 2.411 | 2.398 |
  | +38/3C | track F/R m | 1.345/1.409 | 1.491/1.523 | 1.523 | 1.523 | 1.51/1.516 | 1.523 | 1.459/1.44 |
  | +44 | rear weight fraction of m+77 | .60 | .64 | .60 | .61 | .61 | .62 | .64 |
  | +48..54 | tyre type LF RF LR RR | 0,0,2,2 | 1,1,4,4 | 1,1,4,4 | 1,1,4,4 | 0,0,3,3 | 1,1,5,5 | 1,1,4,4 |
  | +58 | CG height m | .311 | .330 | .330 | .330 | .330 | .330 | .345 |
  | +5C/60 | chassis reference height F/R | .222 | .228 | .228 | .228 | .228 | .228 | .244 |
  | +64/68 | roll-centre height F/R | .051/.063 | .038/.046 | .061 | .038/.044 | .025/.051 | .089 | .051/.076 |
  | +6C/70 | anti-dive F / anti-squat R | 0/.10 | .15/.20 | .10/.20 | .10/.20 | .05/.15 | .10/.20 | .20/.25 |
  | +74/78 | camber gain rad/m of bump | −.524 | −.449 | −.394 | −.548 | −.599 | −.327 | −.394 |
  | +7C/80 | bump steer | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
  | +84 | camber per rad of steer | 0 | −.03 | −.02 | −.025 | +.01 | −.02 | −.035 |
  | +88 | aero c = −½·CdA (m²) | −.22 | −.255 | −.26 | −.235 | −.25 | −.25 | −.25 |
  | +8C | engine durability | 1.5 | 1.0 | 0.9 | 0.6 | 1.0 | 0.7 | 1.0 |

  +4 engine type, +0x100 brake torque (Lotus 1320 N·m); +40, +90..+FC unknown (TODO(verify)).
* **Per-car overrides** (`FUN_0049e990`): chassis mass = (m+77) − 4 wheel masses − extra
  unsprung; chassis inertia = **(m+77)**·k (total, not sprung mass); front axle at
  a = ((m+77)·wr − rear unsprung)·wb / M_chassis ahead of the sprung CG, rear at −(wb − a),
  y = ±track/2, z = −slider rest offset. **Sliding pillars**: side-view tilt front
  `atan(antidive·h_cg/a)`, rear `−atan(antisquat·h_cg/b)`; front-view tilt `∓atan(h_rc/(track/2))`
  (a fixed kinematic roll centre; the front wheel counter-rotates to stay upright, the rear adds
  it to the camber cell). Rear toe is a fixed mount yaw. Air density 1.29 (0x78a9a8).
* **Spring + bump rubber** (`FUN_004a0150`; tables per wheel at 0x55c9e8 + i·0x60 built by
  `FUN_0049e590`, x0 0, dx 0.01 m): `F(q) = k·q + (q > qc ? Kbr·((q−qc)/L)³ : 0)`, k = −175·wheel
  rate (lb/in), Kbr = −800 N (setup+0x27f, fixed), L = bump rubber length·0.02538,
  qc = z0 + 0.54·S − L (S = 7 in travel, fixed). A wheel rate (no motion ratio) with a cubic bump
  rubber. Damage scales the spring by (1 − d) (`FUN_0049e740`). TODO(verify): sign convention
  (q = compression from free length).
* **Dampers** (`FUN_0049e5f0`): base curve 0x55cb78 (0, 270, 400, 530, 700, 990, 1350, 1610, 1800,
  1920, 2000, 2080 … 2760; x0 0, dx 0.01); per-wheel table x0 −0.35 m/s, dx 0.01, 70 points:
  rebound (v < 0) `+0.7·Cr·base(0.7|v|)`, bump `−0.35·Cb·base(0.7v)`, C = 0.15 + 0.08·clicks.
  Digressive (knee ≈ 0.13 m/s), rebound 2× bump at equal clicks. Damage × max(1 − d, 0.05).
* **Anti-roll bars** (`FUN_004a0290`): F = −175·ARB·(qL − qR), opposite signs on the two sliders
  (cells 0x78a960/64). Axle roll stiffness = (k + 2·Karb)·t²/2.
* **Gravity inconsistency:** `FUN_00489f70` uses g = **9.807839** (0x775400) for static loads, the
  dynamics 9.80665. Keep both.
* **Aero** (`FUN_0049fe30`): drag only, along the velocity, F = ρ·c·(Vair²/|v|)·v⃗, applied at
  (−0.15, 0, +0.05) (0x55c978), plus rotational damping ρ·c·|ω|·ω. No lift. TODO(verify): frame of
  the velocity. Vair = car+0x4f8, reduced by the slipstream.
* **Slipstream** (`FUN_004aadb0`, player only; cars within 64.5 m along the track and
  |Δlat| < 1.9035 m): wake length Lw = 4.3 + 0.0037160495·v²; longitudinal factor (g − 2.15)/2.15
  for 2.15 ≤ g < 4.3, (Lw² − (g − 4.3)²)/Lw² for 4.3 ≤ g ≤ Lw (TODO(verify): Lw vs 4.3 + Lw);
  lateral 1 − (d/1.9035)²; cars ahead ΔV += V_lead·s·0.15625 (Σs ≤ 1.2), cars behind
  ΔV += V_self·s'·0.078125 (Σs' ≤ 0.15); Vair = max(0, |v| − ΔV). A full tow cuts drag ≈34 %.
* **Head** (`FUN_004a0c10`): 3-axis spring/damper tables (K 0x55d128: x0 −0.2, dx 0.04; 900, 500,
  300, 140, 70, 0, −70 …; C 0x55d160: 40, 20, 10, 5, 2.5, 0 …), ≈3.8 Hz, reacting on the chassis.
* **Steering:** road-wheel angle δ = input·π/ratio (±1 input = ±180° at the wheel), the target
  spread over the sub-steps. Low-speed override (profile "steer_ratio", 0x55d318, default on):
  7:1 below 11.16 m/s rising linearly to the garage ratio at 31.27 m/s (`FUN_004a4790`).
  On-centre compliance term in `FUN_004a38f0` (|δ| ≤ 2.4°, driven by the averaged aligning
  moment 0x78ae24). Final angles **LF = δ' − toe_f/2, RF = δ' + toe_f/2** (parallel steer, no
  Ackermann; toe in inches·0.04 rad). Caster only appears as camber-with-steer (+0x84). Damage:
  toe ±0.16·d random, camber ±15°·d.
* **Derived at placement** (`FUN_00489f70`): sprung corner masses from the weight distribution
  and fuel position (fuel 0.3 m ahead of the CG, so burning fuel moves weight rearward; the
  cross-weight term setup+0x2d7 is always 0); static deflections per axle from
  `k0x0 + a(x0 − x1) = W0, k1x1 + a(x1 − x0) = W1`; tyre deflection Fz/((0.25 + p/32)·140000);
  **slider rest offset** +0x156 = ride·0.02538 + |x_static| + Href − (R − δt) (the car always
  sits at the garage ride height); **camber cell** +0x166 = camber·π/180 + gain·x_static; brake
  bias +0x186; LSD +0x18a/+0x18e. Lotus default setup, full tank: sprung corner loads
  125/125/179/179 kg, static compression 0.100/0.118 m, ride frequency ≈1.6/1.45 Hz, roll
  stiffness ≈58 % front.

### Setup (STGP)

Three setup objects (ctor 0x4887a0): 0x775408 live (read by the physics), 0x774e40 (copied on
session type 7), 0x775120 (copy/restore). Default setup `FUN_004889c0(type, level)`: full tank,
default ratios snapped to the nearest tooth pair, rear ARB by driver level (1 → 0, 2 → 40,
3 → 60, else 70). STGP versions 2–3 (`FUN_004892c0`; written as v3 by `FUN_00489510`; GEM+ v4
files are rejected).

| setup off | field | unit | ctor default (F/R) | garage range / step |
|---|---|---|---|---|
| 0x1d3 [9]f | ratios R(neg), N, 1–6, final | – | from index | – |
| 0x1f7 [9]i | indices into tooth-pair table 0x53a240 (90 pairs; FD 31/7…31/10) | – | 4,0,4,17,42,54,71,83,88 | slot ranges 0x53a138/160 |
| 0x21b [2]f | diff ramp angles | deg | 85, 60 | list |
| 0x223 i | diff clutch plates | – | 5 | 1–6 |
| 0x227 f | fuel | US gal (kg·0.3524) | full | – |
| 0x22b f | steering ratio | :1 | 18 | 7–20 / 1 |
| 0x22f [4]f | cold tyre pressure | psi | 17/21 | 16–30 / 1 |
| 0x23f [4]f | wheel rate | lb/in | 70/85 | F 50–100, R 70–120 / 5 |
| 0x24f [4]i | bump clicks | – | 2/1 | 1–5 |
| 0x25f [4]i | rebound clicks | – | 2/4 | 1–5 |
| 0x26f [4]f | static camber | deg | −1.0/−0.75 | −5…+2 / 0.25 |
| 0x27f [4]f | bump rubber force | N | 800 | fixed |
| 0x28f [4]f | suspension travel | in | 7.0 | fixed |
| 0x29f [4]f | bump rubber length | in | 1.75 | 1.0–2.5 / 0.25 |
| 0x2af [2]f | toe F/R | in | 0/0.175 | ±0.5 / 0.025 |
| 0x2b7 [2]f | anti-roll bar F/R | lb/in | 120/70 | 0 or 40–200 / 10 |
| 0x2bf [2]f | static ride height F/R | in | 3/3 | 2.5–5 / 0.25 |
| 0x2cb i | brake bias | % front | 60 | 0–100 |
| 0x1d2 u8 | v3 flag | – | 1 | – |

File order: `ratios[9]f, idx[9]i, ramp[2]f, pressure[4]f, wheelRate[4]f, bump[4]i,
rebound[4]i, camber[4]f, bumpRubberK[4]f, travel[4]f, bumpRubberLen[4]f, toe[2]f, arb[2]f,
ride[2]f, plates i, fuel f, steerRatio f, brakeBias i, (v3) flag u8` (v2 248 bytes, v3 249).
Lotus default ratios: R −35/13, 38/15, 31/17, 26/18, 31/25, 27/25, FD 31/9.

### Bootstrap wiring (needed to run the original physics in `gplsim`)

* **Road contact goes through the collision system** (object 0x6cc098): the track's
  `<track>.3do` (papy loader `FUN_004c9990`) is indexed by its `T<collision` objects
  (`FUN_004650d0`); the broad phase asks the track for surfaces near each part (`FUN_004650f0`);
  contacts are grouped by a flood fill (`FUN_00473070`, `FUN_004723d0`, `FUN_00472160`); each
  wheel/surface pair calls `FUN_004708e0`. Without it the car falls through the road.
* **Car on track.** The car object (0x6bf080 + i·0x608) must be in the running-order list (links
  car+4/+8, `FUN_0046bc90`); the pose tracker is 0x6bbc40 + i·0x29c (+0x4c pose object given to
  the collision shapes, +0xe0 physics pose).
* **Setups.** Without a setup file the car's default setup is used (`FUN_004889c0`); derived
  values are computed at placement (`FUN_00489f70`).

## Game data layout expected

`cars\cars67\<team>\{<team>.3do,<team>.dat,*.mip,*.srb}`, `tracks\<name>\{<name>.dat,track.ini,*.lp,…}`,
`layout\` (UI: `.lyt` + `.pbf`), `sound\`, `font\`, `objs\`, `effects\`, `players\`, `replay\`.
