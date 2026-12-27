---
title: "Interactive 3D demos"
weight: 50
---

# Interactive 3D demos

All four demos in [`examples/demos/`](https://github.com/NimbleTerminal/ntbox3d/tree/main/examples/demos) are [Bubble Tea](https://github.com/charmbracelet/bubbletea) applications using `nt3d/widget` for 3D rendering, camera orbiting, and ray picking. They run natively in Kitty-capable terminals (Kitty, Ghostty, WezTerm, with half-block/wireframe fallbacks elsewhere) and compile unchanged to WebAssembly in the **[live browser gallery](https://nimbleterminal.github.io/ntbox3d/)** via [Booba](https://github.com/NimbleTerminal/booba).

Every demo shares common viewport and diagnostic controls:

- **3D debug overlay (`DebugDrawer`)**: press `o` to cycle `off` → `joints & contacts` → `collision shapes, AABBs, joints & contacts`.
- **Simulation & render backends**: `a` pause/resume, `.` single-step `1/60 s`, `x` reset, `d` toggle distance fog, `1` WebGPU, `2` CPU software rasterizer, `3` terminal wireframe, `q` quit.
- **Mouse camera & 3D picking**: drag to orbit, `Shift`-drag to pan, scroll wheel to zoom, and click any dynamic body in the 3D scene (`Space.BindingForAncestor`) to apply a localized impulse.
- **Keyboard camera**: arrow keys orbit, `+` / `-` zoom, `z` fit the scene, `r` toggle auto-rotate, `i` toggle perspective/orthographic projection, `t` toggle glyph rendering. The demos configure `nt3d/widget` with a custom `nt3dwidget.KeyMap` (`nt3dwidget.WithKeyMap`) containing only these bindings, leaving `h`/`j`/`k`/`l`, `c`, `o`, and `g` free for steering, movement, spawning, gravity presets, and the debug overlay.
- **Game controllers (`ntgamepad`)**: connect any standard USB/Bluetooth gamepad (DualSense, Xbox, Switch 2 Pro Controller) natively or in the browser (press a button once in the browser so `navigator.getGamepads()` reveals it). Across all four demos: **Right stick** aims/orbits the 3D camera (standard uninverted 3D look), **Left stick** aims vehicles and characters in **screen/camera-relative** directions, **D-pad Up/Down** zooms, **R3** fits the scene (`z`), **Select/Back** cycles the 3D debug overlay (`o`), **L3** pauses/resumes (`a`), **D-pad Right** single-steps `1/60 s` (`.`), and **D-pad Left** resets (`x`). Idle connected controllers never disturb default autopilots or keyboard controls.

## 1. Wave Harbor (`task harbor`)

<img class="poster" src="../../posters/harbor.png" alt="Wave Harbor demo: an orange patrol boat, moored channel buoys, and floating cargo crates riding teal Gerstner waves between a sandy shore and a wooden pier">

[**Open Wave Harbor in your browser ↗**](https://nimbleterminal.github.io/ntbox3d/harbor/) · Native terminal: `task harbor`

A 4-probe `BuoyantHull` patrol boat rides animated Gerstner wave tiles alongside spring-moored (`ConnectDistance`) channel buoys and wind-blown (`Shape.ApplyWind`) cargo crates between a Z-up heightfield beach and a static timber pier. The boat and buoys float on hand-placed hull probes, which give the boat its keel-like drag and planing lift; the crates float on Box3D shape buoyancy (`Binding.AttachShapeBuoyancy`), which clips each box exactly against the wave under it, so they tumble and settle corner-down the way a floating cube does:

- **Throttle & steering**: `w` / `s` forward/reverse throttle, `j` / `l` rudder steer, `k` center rudder, `Space` toggle the figure-8 autopilot (it follows a lemniscate between the two channel buoys, slowing for the bends), `b` wave-jump boost (gamepad: **Left stick** screen-relative helm & thrust, **`R2` / `L2`** forward/reverse throttle, **Start** autopilot, **South** boost, **East** all-stop, **West** drop crate, **North** sea state).
- **Sea states, wind & cargo**: `u` cycles calm swell, harbor chop, and storm surge wave & wind spectra; `n` air-drops a new buoyant crate into the harbor.

## 2. Terrain Playground (`task playground`)

<img class="poster" src="../../posters/playground.png" alt="Terrain Playground demo: crates, spheres, capsules, and Quickhull cones tumbling down a sky-chute past a motorized paddle spinner onto a heightfield valley">

[**Open Terrain Playground in your browser ↗**](https://nimbleterminal.github.io/ntbox3d/playground/) · Native terminal: `task playground`

A multi-primitive rigid-body sandbox showcasing `ntbox3d` geometry converters, articulated motors, `Space.Explode`, and `Space.InterpolateScene`:

- **Static, kinematic & motorized world**: A contoured Z-up `BindHeightField` valley, a concave `BindGeometryMesh` sky-chute, a motorized `ConnectRevolute` paddle spinner, and a `Kinematic` oscillating elevator platform.
- **Spawning & shockwaves**: `b` crate, `m` marble sphere, `p` capsule, `h` non-uniformly scaled Quickhull cone (`BindHull`), `v` 8-body mixed rain burst, `e` (or `Space`) radial `Space.Explode` shockwave (scaled with gravity, at most one every 0.5 s), `g` cycle gravity presets (gamepad: **South / `R2`** shockwave, **West** rain ×8, **East** hull cone, **North** gravity, **`L1` / `R1` / Start** crate / marble / capsule).

## 3. Off-Road Rover (`task rover`)

<img class="poster" src="../../posters/rover.png" alt="Off-Road Rover demo: a 4-wheel suspension rover crossing an articulated 4-plank timber bridge toward a sandstone compound archway and yellow hazard gate">

[**Open Off-Road Rover in your browser ↗**](https://nimbleterminal.github.io/ntbox3d/rover/) · Native terminal: `task rover`

A 4-wheel 3D vehicle and structural-joints showcase over a multi-material canyon track:

- **4WD vehicle on tires**: The rover is one rigid body. Its four wheels are `ntbox3d.Tire`s (`Binding.AttachTire`): each step they are cast against the canyon from their mounts and held up by Box3D `TireJoint`s to whatever they land on, including the loose bridge planks and boulders. Each wheel motor pushes toward its own target speed with `Tire.SetDriveForce`, the parking brake is `Tire.SetBrakeForce`, the front wheels steer with Ackermann geometry via `Tire.SetSteer`, and grip follows the surface under each wheel (`Tire.GroundMaterialID`): asphalt, sand, or timber. Balls on the chassis at the wheel positions take the hits the tires cannot.
- **Multi-material terrain, suspension bridge & `Compound` archway**: High-grip asphalt and sandy desert materials assigned per cell via `BindHeightFieldWithOptions`, a flexing 4-plank `ConnectRevolute` suspension bridge, a `CompoundFromParts` → `Compound.Bytes()` → `LoadCompoundFromBytes` → `BindCompound` archway, faceted `box3d.NewRockHull` boulders, and a breakable `ForceThreshold` `ConnectWeld` hazard gate monitored via `World.JointEvents()`.
- **Controls**: `w` / `s` 4WD drive/reverse, `j` / `l` steer front wheels, `k` center steering, `Space` toggle canyon-loop autopilot (pure-pursuit steering along the oval with an electronic differential, slowing for the turns and swerving around loose boulders; re-engaging picks up the course at the nearest point), `b` hydraulic jump + turbo boost, `f` flip upright in-place (also auto-rights after turtling on terrain, while `x` resets the full course), `n` drop a procedural rock boulder ahead of the rover (gamepad: **Left stick** screen-relative 4WD aim & drive, **`R2` / `L2`** forward/reverse pedals, **Start** autopilot, **South** jump + turbo, **East** brake, **West** boulder, **North** flip upright).

## 4. Character & Replay Arena (`task arena`)

<img class="poster" src="../../posters/arena.png" alt="Character and Replay Arena demo: a teal 3D capsule explorer climbing ramps and stairs past a compound gate, motorized turnstile, kinematic sky-bridge, and colorful pushable crates">

[**Open Character & Replay Arena in your browser ↗**](https://nimbleterminal.github.io/ntbox3d/arena/) · Native terminal: `task arena`

Combines `ntbox3d.CharacterMover` obstacle traversal with live deterministic `'B3RC'` recording and 3D time-scrubbing:

- **3D capsule `CharacterMover`**: Climbs a sloped ramp onto a mezzanine, auto-steps up `0.32 m` stair risers onto an upper tower, pushes dynamic crates and spheres, dodges a motorized `ConnectRevolute` turnstile, and rides a `Kinematic` sky-bridge while emitting tagged `RaycastClosest` lidar probes.
- **Deterministic `'B3RC'` replay scrubber**: Press `v` at any time to finalize the in-memory `box3d.Recording`, verify bit-exact 2-worker determinism with `box3d.ValidateReplay`, and switch into `box3d.RecPlayer` + `DebugDrawer.UpdateReplay`; press `[` and `]` to scrub backward and forward through 3D physics history (while freely orbiting the camera with the mouse or arrow keys!), then press `v` again to return to live play.
- **Controls**: `w` / `s` / `j` / `l` move N/S/W/E, `Space` jump, `m` toggle obstacle-course patrol, `c` spawn pushable prop, `e` radial shockwave (at most one every 0.5 s), `v` toggle `'B3RC'` replay, `[` / `]` scrub recorded frames (gamepad: **Left stick** camera-relative 360° analog walk, **South** jump, **Start** patrol, **West** prop, **East / `R2`** shockwave, **North** toggle `'B3RC'` replay, **`L1` / `R1` / triggers** scrub 3D replay backward and forward).

## Running and serving locally

From a local checkout (with [Go Task](https://taskfile.dev)):

```sh
task harbor                                     # launch Wave Harbor natively
task playground                                 # launch Terrain Playground natively
task rover                                      # launch Off-Road Rover natively
task arena                                      # launch Character & Replay Arena natively
task rover -- --render-mode software            # force CPU software rasterizer
task previews                                   # re-render 960x640 PNG cards into web/assets/
task build-site && task serve                   # build WASM gallery + /docs/ and serve on :8080
```
