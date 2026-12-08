---
title: "Interactive 3D demos"
weight: 50
---

# Interactive 3D demos

Both demos in [`examples/demos/`](https://github.com/NimbleTerminal/ntbox3d/tree/main/examples/demos) are [Bubble Tea](https://github.com/charmbracelet/bubbletea) applications using `nt3d/widget` for 3D rendering, camera orbiting, and ray picking. They run natively in Kitty-capable terminals (Kitty, Ghostty, WezTerm, with half-block/wireframe fallbacks elsewhere) and compile unchanged to WebAssembly in the **[live browser gallery](https://nimbleterminal.github.io/ntbox3d/)** via [Booba](https://github.com/NimbleTerminal/booba).

## 1. Wave Harbor (`task harbor`)

<img class="poster" src="../../posters/harbor.png" alt="Wave Harbor demo: an orange patrol boat and floating cargo crates riding teal Gerstner waves between a sandy shore and a wooden pier">

[**Open Wave Harbor in your browser ↗**](https://nimbleterminal.github.io/ntbox3d/harbor/) · Native terminal: `task harbor`

A 4-probe `BuoyantHull` patrol boat rides animated Gerstner wave tiles alongside floating cargo crates and moored channel buoys between a Z-up heightfield beach and a static timber pier:

- **Throttle & steering**: `w` / `s` forward/reverse throttle, `j` / `l` rudder steer, `k` center rudder, `Space` toggle figure-8 autopilot, `b` wave-jump boost.
- **Sea states & cargo**: `u` cycles calm, harbor chop, and storm swell wave spectra; `n` air-drops a new buoyant crate into the harbor.
- **Simulation, picking & renderers**: `a` pause/resume, `.` single-step `1/60 s`, `x` reset, `d` toggle fog, `1` (WebGPU), `2` (software), `3` (wireframe), `q` quit; drag to orbit, scroll to zoom, and click any floating crate or boat to apply an upward splash impulse.

## 2. Terrain Playground (`task playground`)

<img class="poster" src="../../posters/playground.png" alt="Terrain Playground demo: crates, spheres, capsules, and Quickhull cones tumbling down a sky-chute onto a heightfield valley">

[**Open Terrain Playground in your browser ↗**](https://nimbleterminal.github.io/ntbox3d/playground/) · Native terminal: `task playground`

A multi-primitive rigid-body sandbox showcasing every `ntbox3d` geometry converter and `Space.InterpolateScene`:

- **Static & kinematic world**: A contoured Z-up `BindHeightField` valley, a concave `BindGeometryMesh` sky-chute with smooth edge classification, and a `Kinematic` oscillating elevator platform driving `SetTargetTransform`.
- **Spawning & impulses**: Press `b` (crate), `m` (marble sphere), `p` (capsule), `h` (non-uniformly scaled Quickhull cone via `BindHull`), or `v` (8-body mixed rain burst); press `e` (or `Space`) for a radial shockwave blast, or `g` to cycle gravity presets.
- **Simulation, picking & renderers**: `a` pause/resume, `.` single-step `1/60 s`, `x` reset, `d` toggle fog, `1`/`2`/`3` switch WebGPU/software/wireframe, `q` quit; click any rigid body in the 3D scene to apply a localized impulse.

## Running and serving locally

From a local checkout (with [Go Task](https://taskfile.dev)):

```sh
task harbor                                     # launch Wave Harbor natively
task playground                                 # launch Terrain Playground natively
task harbor -- --render-mode software           # force CPU software rasterizer
task previews                                   # re-render 960x640 PNG cards into web/assets/
task build-site && task serve                   # build WASM gallery + /docs/ and serve on :8080
```
