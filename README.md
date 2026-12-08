# ntbox3d — Box3D 3D rigid-body physics and Gerstner wave buoyancy for nt3d

<p>
    <a href="https://nimbleterminal.github.io/ntbox3d/"><img src="https://img.shields.io/badge/Live%20Demos-E24F36" alt="Live Demos"></a>
    <a href="https://nimbleterminal.github.io/ntbox3d/docs/"><img src="https://img.shields.io/badge/User%20Guide-6B2DAD" alt="User Guide"></a>
    <a href="https://github.com/NimbleTerminal/ntbox3d/tags"><img src="https://img.shields.io/github/tag/NimbleTerminal/ntbox3d.svg" alt="Latest Release"></a>
    <a href="https://pkg.go.dev/nimbleterminal.dev/ntbox3d"><img src="https://pkg.go.dev/badge/nimbleterminal.dev/ntbox3d.svg" alt="Go Reference"></a>
    <a href="https://github.com/NimbleTerminal/ntbox3d/actions/workflows/go.yml"><img src="https://github.com/NimbleTerminal/ntbox3d/actions/workflows/go.yml/badge.svg" alt="CI"></a>
    <a href="./LICENSE.txt"><img src="https://img.shields.io/badge/license-MIT-blue.svg" alt="License: MIT"></a>
    <a href="./CODE_OF_CONDUCT.md"><img src="https://img.shields.io/badge/Contributor%20Covenant-2.1-4baaaa.svg" alt="Code Of Conduct"></a>
</p>

Connect Erin Catto's [Box3D](https://github.com/erincatto/box3d) rigid-body physics engine ([`box3d-go`](https://github.com/NimbleTerminal/box3d-go)) to [`nt3d`](https://github.com/NimbleTerminal/nt3d) 3D scenes and `nt3d/water` Gerstner wave surfaces—natively in Kitty-capable terminals and as WebAssembly in the browser.

Bind named `nt3d.Scene` nodes as static, kinematic, or dynamic rigid bodies in shared right-handed Z-up SI coordinates, build convex hulls, BVH triangle meshes, and Z-up terrain height fields directly from `nt3d` geometry, attach multi-probe Archimedes watercraft hulls (`nt3dwater.BuoyantHull`), and render smooth variable-rate frames with `Space.InterpolateScene`.

**[Try the live browser demos →](https://nimbleterminal.github.io/ntbox3d/)** · **[Read the user guide →](https://nimbleterminal.github.io/ntbox3d/docs/)** · **[Getting started](https://nimbleterminal.github.io/ntbox3d/docs/guide/getting-started/)** · **[Go reference](https://pkg.go.dev/nimbleterminal.dev/ntbox3d)**

<p>
  <a href="https://nimbleterminal.github.io/ntbox3d/"><img src="web/assets/harbor.png" alt="An orange patrol boat and floating cargo crates riding teal Gerstner waves between a sandy shore and a timber pier — click to open the live demo gallery" width="480"></a>
</p>

## Quickstart

```sh
go get nimbleterminal.dev/ntbox3d@latest
```

Requires Go 1.26 or later (plus a C17 compiler for native `box3d-go` builds).

```go
scene := nt3d.NewScene()
cube, _ := nt3d.BuildCuboid(nt3d.Cuboid{Size: nt3dmath.Vec3{X: 1, Y: 1, Z: 1}})
crateNode, _ := scene.SetGeometry("crate", cube)
_ = scene.SetTransform(crateNode, nt3dmath.Translation(nt3dmath.Vec3{Z: 4}))

space, _ := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig()) // Z-up gravity (0, 0, -9.81)
defer space.Close()

_, _, _ = space.BindBox(crateNode, ntbox3d.Dynamic, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 0.5, Y: 0.5, Z: 0.5})
_ = space.Step() // advances Box3D and syncs dynamic poses back into scene
```

See [Getting started](https://nimbleterminal.github.io/ntbox3d/docs/guide/getting-started/) and [`examples/floating-hull`](./examples/floating-hull) (`task example`) for complete Z-up rigid-body and Gerstner wave buoyancy programs.

## What's inside

- **Shared Z-up SI coordinates & scale preservation** — Uses `nt3d` and `nt3d/water`'s right-handed Z-up frame (`Gravity = (0, 0, -9.81)` m/s²) and SI units directly with zero Y/Z axis swaps. Positive per-axis visual scale on `nt3d.Scene` nodes is decomposed at bind time and preserved when writing rigid poses back to the scene.
- **Static, kinematic & zero-alloc dynamic node bindings** — `Static` copies the node's world pose once; `Kinematic` reads `nt3d.Scene` transforms each fixed tick and drives `Body.SetTargetTransform` with solver velocity; `Dynamic` pulls all updated rigid-body poses in a single zero-allocation batched `World.Transforms` call per step while honoring parent hierarchies and `float64` `NodeOrigin` offsets.
- **Sub-tick render interpolation** — `Space.Step()` advances numbered fixed ticks (`Space.Tick()`), while `Space.InterpolateScene(alpha)` blends `PreviousTransform` and `CurrentTransform` (linear position + shortest-arc quaternion `Slerp`) for smooth display-rate rendering without mutating physics state or corrupting kinematic targets.
- **`nt3d/water` Gerstner wave buoyancy adapter** — `WaterBodyState`, `ApplyBuoyantHull`, and `Binding.AttachBuoyantHull` evaluate `nt3dwater.BuoyantHull` (Archimedes buoyancy, water drag, and planing forces) against any `nt3dwater.Surface` about the body's true `WorldCenterOfMass()`, recording `Binding.LastWaterForces()` each tick while Box3D resolves inertia and collisions with docks, buoys, and terrain.
- **`nt3d` → Box3D geometry & terrain converters** — `BindBox`, `BindSphere`, `BindCapsule`, Quickhull `HullFromGeometry` / `BindGeometryHull` (automatically baking per-node non-uniform visual scale), edge-classified static BVH `MeshFromGeometry` / `BindGeometryMesh`, and Z-up `HeightFieldFromNT` / `BindHeightField` matching `nt3d.Heightfield` vertices, quad diagonals, and `+Z` normals.

## Demos

Every demo in the **[live browser gallery](https://nimbleterminal.github.io/ntbox3d/)** is the exact same Go [Bubble Tea](https://github.com/charmbracelet/bubbletea) + `nt3d/widget` program you can run natively in your terminal, compiled to WebAssembly with [Booba](https://github.com/NimbleTerminal/booba). Press `1` for WebGPU, `2` for software, or `3` for wireframe, drag to orbit, and click any rigid body to apply an impulse.

| Browser demo | Terminal | What it shows |
| :--- | :--- | :--- |
| **[Wave harbor ↗](https://nimbleterminal.github.io/ntbox3d/harbor/)** | `task harbor` | 4-probe `BuoyantHull` patrol boat with figure-8 autopilot and throttle/rudder controls (`w`/`s`, `j`/`l`, `b` boost) over Gerstner wave tiles, colliding with floating crates (`n` air-drop), buoys, a timber pier, and a heightfield beach |
| **[Terrain playground ↗](https://nimbleterminal.github.io/ntbox3d/playground/)** | `task playground` | Crates, spheres, capsules, and non-uniformly scaled Quickhull cones tumbling down a concave static triangle-mesh sky-chute and riding a kinematic elevator over a Z-up heightfield valley |
| — | `task example` | Headless CLI simulation of a buoyant watercraft riding Gerstner waves into a static dock (`./examples/floating-hull`) |

To run demos natively or serve the browser gallery and user guide from a local checkout (using [Go Task](https://taskfile.dev)):

```sh
task harbor                   # run 3D Wave Harbor natively in your terminal
task playground               # run 3D Terrain Playground natively in your terminal
task ci                       # fmt:check, vet (native & js/wasm), race tests, Node js/wasm tests, and builds
task build-site && task serve # serve the browser gallery and /docs/ guide on http://127.0.0.1:8080
```

## User Guide

The **[ntbox3d User Guide](https://nimbleterminal.github.io/ntbox3d/docs/)** walks through scene binding, terrain & mesh collision, wave buoyancy, and the 3D demos:

- **Core integration**: [Getting started](https://nimbleterminal.github.io/ntbox3d/docs/guide/getting-started/) · [Scene bindings & interpolation](https://nimbleterminal.github.io/ntbox3d/docs/guide/bindings-and-interpolation/) · [Geometry, hulls, meshes & terrain](https://nimbleterminal.github.io/ntbox3d/docs/guide/geometry-and-terrain/)
- **Waves, demos & development**: [Gerstner water & buoyancy](https://nimbleterminal.github.io/ntbox3d/docs/guide/water-and-buoyancy/) · [Interactive 3D demos](https://nimbleterminal.github.io/ntbox3d/docs/guide/demos/) · [Architecture & development](https://nimbleterminal.github.io/ntbox3d/docs/guide/architecture-and-development/)

The guide's Markdown source lives in [`docs/hugo/content/guide/`](./docs/hugo/content/guide/). To preview it locally, initialize the theme submodule (`git submodule update --init`) and run `task docs:hugo:serve` (requires [Hugo](https://gohugo.io/) extended).

## Open Collaboration

Run `task ci` before submitting changes. [Architecture & development](./docs/hugo/content/guide/architecture-and-development.md) maps the package layout, native CGo and Node.js WebAssembly test suites, and sibling-checkout development setup.

Contributions and feedback are welcome. Please adhere to our [Code of Conduct](./CODE_OF_CONDUCT.md).

- [Report an issue](https://github.com/NimbleTerminal/ntbox3d/issues)
- [Submit a pull request](https://github.com/NimbleTerminal/ntbox3d/pulls)

## Acknowledgements

`ntbox3d` connects Erin Catto's [Box3D](https://github.com/erincatto/box3d) via [`box3d-go`](https://github.com/NimbleTerminal/box3d-go) to [`nt3d`](https://github.com/NimbleTerminal/nt3d) (`nt3d/water`, `nt3d/widget`), [`ntpicture`](https://github.com/NimbleTerminal/ntpicture), [`ntcanvas`](https://github.com/NimbleTerminal/ntcanvas), and [Booba](https://github.com/NimbleTerminal/booba).

Thanks to **Erin Catto** for Box3D, [Charm](https://charm.land) for [Bubble Tea](https://github.com/charmbracelet/bubbletea) and Lip Gloss, the [GoGPU organization](https://gogpu.io) for [`gogpu/wgpu`](https://github.com/gogpu/wgpu), and the [Kitty](https://sw.kovidgoyal.net/kitty/) and [Ghostty](https://ghostty.org) terminal projects.

The user guide uses the [hugo-book](https://github.com/alex-shpak/hugo-book) theme (MIT) and [Open Sans](https://fonts.google.com/specimen/Open+Sans) fonts ([SIL Open Font License](./docs/hugo/static/fonts/OFL.txt)).

## License

Released under the [MIT License](./LICENSE.txt).

Copyright (c) 2026 [Neomantra Corp](https://www.neomantra.com).

----
Made with :heart: and :fire: by the team behind [Nimble Terminal](https://nimbleterminal.dev).
