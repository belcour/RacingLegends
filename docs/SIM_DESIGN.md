# Clean simulation rewrite (`src/race/`) — design

The bootstrap (`src/sim/`) runs the decompiled car physics as i386 code. This document describes
its replacement: native, portable, readable C in `src/race/` that (1) reproduces the original
car model, (2) can run at higher step rates, and (3) can grow more detailed dynamics. The model
itself (what the original computes) is documented in `ARCHITECTURE.md` → "Car physics model";
this file is about how the rewrite is organised. Read both before changing `src/race/`.

## 1. Profiles: classic and extended

`MODERNIZATION.md` §9 requires that any deviation from the original is a setting, defaults to the
original, and is signed off by the user. The user asked for higher simulation rates and for
richer dynamics (2026-11), so the rewrite has two profiles:

| | **classic** (default) | **extended** (opt-in) |
|---|---|---|
| Purpose | the original GPL car; oracle-tested; replays, multiplayer, lap-time tables | smoother/lower-latency simulation and new physics |
| Control tick | 36 Hz | configurable (e.g. 120/180/360 Hz) |
| Physics step | 1/288 s (8 per tick) | configurable, any integer steps per tick (e.g. 720–1440 Hz) |
| Controls | read once per tick, spread linearly over the sub-steps (as the original) | sampled every tick, optionally per step |
| Slow models (engine housekeeping, tyre heat) | once per tick, dt = 1/36 | their own fixed clock (default 36 Hz, so random failures do not depend on the step rate) |
| Models | the original only | the original plus switchable extensions (§5) |

Extended mode with every extension off and a 36 Hz tick / 288 Hz step **is** classic mode; that
identity is a test (§6). Replays and online races record the profile and refuse to mix them.

## 2. Rate independence rules

The original hard-codes its rates in several places. In `src/race/`:

* **Every model takes dt.** No constant may mean "per tick" or "per sub-step". Convert the
  original's per-tick constants to per-second ones once, at the definition, with a comment
  (`/* 0x...: 1/18 per 36 Hz tick */ #define KEY_THROTTLE_UP (36.0 / 18.0)`). Timers are seconds.
  The original counts sub-steps with `ftol(t/dt)`; classic mode reproduces that rounding, other
  rates round the same way at their dt.
* **Velocity-level friction uses the current dt.** The original's implicit Coulomb rule
  (`T = I·ω/dt + τ`, clamped to the capacity; clutch, brakes, LSD) and the drivetrain projection's
  reaction (`I·Δω/dt`) are rate-correct when written with the actual step. Do not replace them by
  smooth (tanh/viscous) approximations: they are stiff and dt-dependent.
* **Per-tick inputs are interpolated.** The original spreads each tick's control target linearly
  over its sub-steps; at higher rates the same interpolation runs over more steps.
* **Random numbers belong to the slow clock.** The papy RNG is consumed by engine failures and
  damage; tying draws to the slow model clock keeps failure statistics independent of the step.
* **Stiffness budget.** The original's 6 m/s slip floor and undamped tyre spring are tuned for
  288 Hz Heun. Higher rates are always at least as stable for the original model; extended
  models that add stiff states (carcass springs, half-shafts) state their minimum rate.

## 3. Numerics and fidelity targets

* The rewrite computes in **double**. The original records every operation into float cells and
  its equation compiler removes folded operations (x·1, x+0), so a bit-exact port of the
  multibody would have to replay its folded op sequence. We do not attempt that. Fidelity is
  **measured**: differential tests compare against the translated original and report the
  maximum deviation per output; tolerances are stated in each test.
* Pure functions (tyre force law, engine tables, setup-derived values, lookup tables) should
  match to float rounding (relative 1e-5 or better).
* The whole car is compared per tick from identical states (one-step error), and over short
  runs (divergence growth). Long runs diverge in any case (the car is chaotic near the limit).
* Integration is the original's scheme: Heun predictor/corrector on positions and spatial
  momenta, with the force evaluation at the corrected state reused as the next step's start
  ("first same as last").
* **The original is first order for articulated bodies.** Its corrector projects the step-start
  momenta onto the joints of the corrected configuration, so the velocity-product term of the
  generalised momenta only sees the start velocities (a single free body stays second order).
  Classic keeps this. The extended profile has `MBSystem.second_order_carry` (default on in
  extended, off in classic): the corrector adds (J_c − J_0)ᵀ·y with y = ½·M·(v_p − v_0) −
  ½·dt·F_0, turning that term into a trapezoid. Measured on a chassis + spinning wheel + sprung
  hub (`test_mbody`): error at 1/1152 s drops from 0.155 to 0.005, and halving dt divides it by
  4.1–4.2 instead of 2.0.

## 4. Module layout

All of `src/race/` is portable C17, links only `gplcore`, and is also compiled 32-bit into the
oracle harness (`gplsim diff`). Ownership notes and on-disk/original layouts go in each header.

| Module | Responsibility | Original |
|---|---|---|
| `rmath.h` | double vectors, 3×3 matrices, quaternions; unit constants (0.02538 m/in, 175 N/m per lb/in) | – |
| `rtable.[ch]` | the original 1-D lookup table semantics | 0x4a7feb |
| `carspec.[ch]` | per-car-type data (mass, geometry, roll centres, anti-dive, aero, …) | 0x546420 |
| `setup.[ch]` | setup struct, STGP v2/v3 read/write, defaults, derived values, suspension tables | 0x4889c0, 0x4892c0, 0x489f70, 0x49e590, 0x49e5f0 |
| `engine.[ch]` | engine specs, MEP torque tables, torque, fuel/heat/failures | 0x49b200–0x49bfff |
| `driveline.[ch]` | clutch, gearbox projection, LSD, brakes (implicit Coulomb) | 0x49f330, 0x49f680, 0x4a0520–0x4a0ba0 |
| `controls.[ch]` | pedal filtering, squaring, shifting state machine, auto-shift, steering ratio | 0x4a2770, 0x4a3110–0x4a4790 |
| `rng.[ch]` | the papy multiplicative RNG | 0x949d78 users |
| `tyre.[ch]` | tyre force law, thermal model, surface materials, wheel contact geometry | 0x4ab2e0, 0x4abbf0, 0x49da40 |
| `mbody.[ch]` | generic articulated multibody (momentum ABA, Heun) | 0x4af000–0x4b4fff |
| `car.[ch]` | assembles one car: bodies, force elements, drivetrain, contacts; `car_step(dt)` | 0x49e990, 0x49fcf0, 0x4a4a20 |
| `track.[ch]`, `track_contact.c`, `track_data.c` | `.trk` geometry, locate/point, bumps, road groups and probe contacts, `RaceSurface` | 0x45f400–0x467100, 0x4650f0 |
| `collide.[ch]` | car shapes, sphere/box tests, penalty contacts, proxy bodies, impact events, `CollideWorld` + `CollideRaceLink` | 0x46f9f0–0x474ee0, 0x4e3db0–0x4e4d10 |
| `track_collide.[ch]` | the track as `CollideGeomFn` for car bodies (road groups + wall solids) | 0x4650f0, 0x462f40 |
| `world.[ch]` | multi-car tick, running order, slipstream, collision hook | 0x452480, 0x46bed0, 0x4a4a20 |
| `damage.[ch]` | impact → suspension/body/engine/leak damage, fire delay | 0x44fac0, 0x450690 |
| `remote.[ch]` | pose tracker of a car simulated elsewhere: derivatives from samples, dead reckoning, ride-height clamp, hardness | 0x499140, 0x498ce0, 0x499300 |
| `ai.[ch]` | clean AI driver (not the original's): speed plan from curvature/bank, pure pursuit + yaw-rate loop, traffic, launch, recovery | – |
| `sim.[ch]` | profiles, tick/step scheduler, integer slow clock, snapshots for interpolation | – |
| `options.h` | `RaceModelOptions`: extended-profile model switches (zero = classic) | – |
| `surface.h` | road query interface (plane + surface kind at a point, chassis-fixed wheel probes) | 0x4708e0 |

The road is an interface (`surface.h`) so the car can run on a flat test plane, on the clean
track model once M3 lands, or — inside `gplsim` — on the original's translated track module for
whole-car differential tests.

## 5. Extension points

* **Model options.** One `RaceModelOptions` struct selects every extension; zero-initialised =
  classic. Each option names its model and its source (paper, data).
* **Tyre model interface.** The car talks to tyres through a small vtable (force, thermal
  update, state for telemetry). The original law is one implementation; transient
  (relaxation-length / contact-patch spring) or brush/Magic-Formula models plug in beside it.
* **Force elements.** Chassis forces are an ordered list of elements (gravity, aero, springs,
  anti-roll bars, head, …). Order is part of the classic model; extensions append elements
  (aero lift, tyre damping, wind) or replace one (e.g. kinematic suspension).
* **Bodies from a description.** `mbody` builds any tree from body/joint records (free, slider,
  hinge, prescribed, welded). New degrees of freedom — rear uprights, half-shaft torsion,
  chassis torsion, fuel slosh mass — are new records, not new solver code.
* **Data, not code, for parameters.** Classic data comes from the original's tables (cited
  addresses). Extended parameters (caster, KPI, brake disc masses, lift coefficients) live in
  per-car parameter records with documented sources and can later be loaded from files (mods).

## 6. Verification

* **Unit tests** (`tests/race/test_*.c`, CTest): table semantics, engine curve facts (DFV peak
  torque/power), tyre symmetries, multibody conservation (free body, spinning wheel), car
  settling at the garage ride height, rate convergence (extended at 4× rate stays close to
  classic over a short run).
* **Differential tests** (`gplsim diff <name>`, `src/sim/diff/`): each clean module against the
  translated original on random and recorded inputs. Each prints max deviation per output.
* **Identity test:** extended profile with classic parameters reproduces classic exactly.
* Per `AGENTS.md` §2, commits that claim fidelity say which test shows it and with what
  deviation.

## 7. Status (2026-11-29)

All modules above exist and pass their unit tests and differential tests. The whole car
(`gplsim diff car`, Lotus at Daytona, contact planes recorded from the original) matches the
original per tick at float-rounding level (position 1.8e-4 m at ~600 m, engine 5e-7 relative)
and stays within 5e-4 m over 250 free-running ticks on the original's inputs. The clean car also
runs on the clean Daytona model through `RaceSurface.query_probe` (fourth `diff car` case:
position ≤ 1.9e-4 m over 359 ticks; a larger drivetrain tolerance of 0.02 rad/s absorbs the
original's float road-plane offsets). `gplsim diff track` compares the loader, geometry, locate,
bumps and wheel contacts over 100000 random points; `gplsim diff collide` and `diff damage` are
described in `ARCHITECTURE.md`.

`gplcar --track daytona` runs the clean car on the clean track with the collision world attached
(road groups and wall solids for body spheres, tyre planes from `RaceSurface`). Collisions with
walls and cars, slipstream, damage events and multi-car `RaceWorld` ticks are unit-tested.
Extended-profile fix: the driving aids read the tyres' mean slip of the last tick; with the slow
models on a slower clock than the ticks the sums were not yet averaged (the traction aid cut the
throttle until the engine bogged down at 144 Hz). `car_controls_tick` now averages itself when
the slow update has not run (classic unchanged: it runs every tick).
`gpldrive` now drives with this engine by default (extended profile, 144 Hz ticks / 1152 Hz
physics, wall-clock paced through `race_world_advance()`); `--bootstrap` keeps the old 36 Hz
`gplsim serve` path for comparison. The remaining work is the AI controller and automatic
other-car proxy bodies.

Rate findings: classic vs 4× steps differ by 2 cm over 2 s of cornering (error against a 16×
reference 2.5 cm at 1×, 0.45 cm at 4×). In the whole car the second-order carry-over changes
little (0.07 %): tyre and friction step-size effects dominate. Neutral coasting at 288 Hz shows a
step-to-step rear-wheel oscillation (≈600 N mean drag) that vanishes at 4× (ARCHITECTURE.md,
"Bootstrap wiring").

## 8. Realism roadmap (extended profile)

Ranked by impact on a 1967 F1 car against cost. Sources: research notes (2026-11) summarised
here; numbers marked *est* are engineering estimates that need a primary source.

| # | Element | Model | Key parameters | References |
|---|---|---|---|---|
| 1 | Steering torque from geometry (FFB; presentation, allowed in classic too) | rack force = Σ Fy·(pneumatic + caster trail) + KPI/scrub jacking + Fx·scrub, through the steering ratio | Lotus 49: caster 3°, KPI 9°, scrub 60 mm | Milliken RCVD ch. 19 |
| 2 | Tyre transient (relaxation length) | contact-patch spring–damper per direction feeding the original slip curve; removes the 6 m/s floor | cross-ply σα ≈ 0.3–0.45 m, cy ≈ 100–180 kN/m *est* | Pacejka, *Tyre and Vehicle Dynamics* ch. 5, 7 |
| 3 | Brake temperature and fade | lumped disc heat capacity + convective/radiative cooling + pad μ(T) | 305 mm Girling discs (front vented 30 mm, rear solid 10 mm), ≈7/3 kg *est*, Ferodo DS11 μ(T) | Limpert; PMC10779514 |
| 4 | Air density (altitude, temperature) | ρ = p/(R·T) per track/session scaling engine power and aero | Mexico City 2240 m ≈ −20 % power and drag | SAE J1349, ISA |
| 5 | Aero lift and ride-height/pitch sensitivity | CL front/rear vs ride height, pitch, yaw | 1960s cars lifted; placeholder CL +0.1…+0.3 front-biased *est* | Katz; Hucho; Bearman 1981; MIRA 1967 |
| 6 | Tyre vertical damping | parallel damper or Maxwell element on the tyre spring | cz ≈ 1 kN·s/m *est* | Kaemmer (iRacing NTM notes) |
| 7 | Half-shaft torsion and engine stall/starter | torsional spring–damper per half-shaft; engine allowed to stop; push/external start | k ≈ 5–15 kN·m/rad *est*; needs ≥ 576 Hz | – |
| 8 | Double-wishbone kinematics, Ackermann | hardpoint suspension replacing the sliding pillar; camber/RC migration, bump steer | Lotus 49 VSAL 2.06 m F, RC 39 mm, anti-dive 3° | Milliken RCVD ch. 17 |
| 9 | Tyre wear, graining, track rubber | wear ∝ sliding energy (temperature-scaled); track μ vs laps | – | rF2 TGM docs |
| 10 | Gear dogs, missed shifts | engagement window on Δω, dog backlash | ZF 5DS12 / Hewland | – |
| 11 | Per-tank fuel positions, slosh | tank CG list; damped pendulum per tank | Lotus 49 side tanks 2×10.8 + seat 10 imp gal | Haynes Lotus 49 manual |
| 12 | Chassis torsional flex | one torsion DOF between front and rear | 1967 stiffness unknown | – |
| 13 | Wind, rain, flat spots, torque pulsation, engine heat on power | – | – | – |

Reference data for validating the classic tables (Lotus 49, Haynes manual via Classic Team
Lotus): wheelbase 2413 mm, track 1524/1529 mm, 500 kg dry, ≈35/65 F/R with fuel and driver,
rolling radius 305/337 mm, brake balance 53:47, DFV 408 bhp @ 9000 and 366 N·m @ 7000 rpm. GPL's
values (2411 mm, 1523 mm, 62 % rear without fuel, 0.317/0.343 m, DFV 406 hp @ 8900, 354 N·m @
7300) are close; differences are not bugs — classic keeps the original's numbers.

Physics rates of other simulators, for context: iRacing 360 Hz with two force evaluations per
step (same lineage as GPL's 288 Hz Heun), Assetto Corsa 333 Hz, rFactor ≈400 Hz, Project
CARS/AMS2 600 Hz.

## 9. Sessions: remote cars and AI opponents (`src/net/`, `src/game/`)

A race is a set of machines, each simulating its own cars and seeing the others' as remote cars,
like the original (pose trackers, ARCHITECTURE "Remote/AI cars on the client"). The same code path
serves single player, LAN and internet:

* `net/net.[ch]`: little-endian messages (`NET_MSG_CAR`: id, type, gear, flags, 36 Hz tick,
  position, quaternion, plus presentation fields) and a datagram `NetTransport`. The loopback
  transport delivers inside one process with latency, jitter (reordering) and loss from a seed;
  a UDP transport will live in `src/platform/`.
* `game/remotes.[ch]`: remote cars from samples → `RemoteTracker` → passive hulls in the local
  `CollideWorld` (local cars hit them; their own spheres are skipped, `CollideCar.passive`),
  advanced over the sub-steps with the tracker velocity; on contact a proxy rigid body takes
  over (client) until 0.6 s without car contact; their track position and speed feed the local
  slipstream (`RaceWorld.extra`).
* `game/host.[ch]`: the server. AI cars are full clean cars (classic 36/288 Hz) driven by
  `race/ai`; human players are remote cars there. Samples of every AI car go out every tick
  (36 Hz). Wrecked/stuck AI cars are re-placed on the racing line once the road behind is clear
  (`NET_CAR_RESET`, repeated so a lost sample does not look like a jump).
* `game/client.[ch]`: the player's car (any profile) plus remote cars; sends the player's sample
  once per session tick; optional autopilot (`race/ai`) for tests and `gpldrive --demo`.

Clocks: every machine runs the session clock in its own ticks; samples carry 36 Hz ticks; the
tracker accepts fractional ticks so a 144 Hz client dead-reckons at its own rate. Verified by
`tests/game/test_session.c` (three AI + autopilot over the internet preset, 150 s: every car
laps; client view of the AI 0.31 m mean / 0.96 m max with 2 % loss) and `tests/race/test_remote.c`.
TODO: clock synchronisation and a join/handshake for real networks; the original's AI and its
rigid-body car model; AI pace (Daytona laps ≈ 75 s, below what a good human does).
