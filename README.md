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

Bind named `nt3d.Scene` nodes as static, kinematic, or dynamic rigid bodies in shared right-handed Z-up SI coordinates, connect articulated world-space joints and 4WD vehicles, drive 3D capsule character controllers, build convex hulls, multi-material BVH meshes, hole-enabled Z-up height fields, and byte-serialized static compounds from `nt3d` geometry, overlay live `World.Draw` and `'B3RC'` replay wireframes in 3D, and simulate multi-probe Archimedes watercraft hulls (`nt3dwater.BuoyantHull`).

**[Try the live browser demos →](https://nimbleterminal.github.io/ntbox3d/)** · **[Read the user guide →](https://nimbleterminal.github.io/ntbox3d/docs/)** · **[Getting started](https://nimbleterminal.github.io/ntbox3d/docs/guide/getting-started/)** · **[Go reference](https://pkg.go.dev/nimbleterminal.dev/ntbox3d)**

<p>
  <a href="https://nimbleterminal.github.io/ntbox3d/"><img src="web/assets/harbor.png" alt="An orange patrol boat and floating cargo crates riding teal Gerstner waves between a sandy shore and a timber pier — click to open the live demo gallery" width="480"></a>
</p>

## Quickstart

```sh
go get nimbleterminal.dev/ntbox3d@latest
```

`v0.2.0` adds tires and shape buoyancy. It is built on `box3d-go` `v0.2.0`, which wraps Box3D `main` at commit
`804557e` because Box3D has not released its own `0.2.0` yet. `DebugOptions.DrawFrictionForces` is gone, because Box3D no longer draws them.
If you also call `box3d-go` yourself, its [changelog](https://github.com/NimbleTerminal/box3d-go/blob/main/CHANGELOG.md)
lists what changed from `v0.1.0`.

Requires Go 1.27 or later (plus a C17 compiler for native `box3d-go` builds; on native Linux, pass `-tags=goffi_cgo_dl` to `go build` / `go test` so `goffi` links its dynamic loader through CGo alongside `box3d-go`).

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

- **Shared Z-up SI coordinates, scale preservation & `-tags=box3d_double`** — Uses `nt3d` and `nt3d/water`'s right-handed Z-up frame (`Gravity = (0, 0, -9.81)` m/s²) directly with zero Y/Z axis swaps. Positive per-axis visual scale is decomposed at bind time and preserved on pose writeback, and `-tags=box3d_double` cancels `float64` world coordinates against `Scene.NodeOrigin` before `float32` GPU conversion for jitter-free planetary-scale worlds.
- **Static, kinematic & zero-alloc dynamic bindings + O(1) lookups** — `Static` copies the node pose once; `Kinematic` drives `Body.SetTargetTransform` with solver velocity; `Dynamic` pulls all simulated poses in a single zero-allocation `World.Transforms` call per step. `BindingForBody`, `BindingForShape`, `BindingForAncestor`, `Binding.SetMode`, `RaycastClosest`, and `Space.Explode` connect 3D picking and events directly to scene nodes.
- **Sub-tick render interpolation** — `Space.Step()` advances numbered fixed ticks (`Space.Tick()`), while `Space.InterpolateScene(alpha)` and `CharacterMover.Interpolate(alpha)` blend `PreviousTransform` and `CurrentTransform` (`Slerp` rotation + `float64` linear position) without mutating physics state or corrupting kinematic targets.
- **World-space articulated joints** — `ConnectDistance`, `ConnectRevolute`, `ConnectPrismatic`, `ConnectSpherical`, `ConnectWeld` (with automatic `Static`-first ordering and `ForceThreshold` break events), `ConnectWheel` (suspension + steering + spin motors), `ConnectParallel`, `ConnectMotor`, and `DisableCollision` convert world anchors and axes directly into unscaled body-local frames.
- **Vehicles on tires, with no wheel bodies** — `Binding.AttachTire` casts each wheel against the world every `Space.Step()` and keeps a Box3D `TireJoint` to whatever it stands on (static terrain or moving bodies), giving suspension, bump stops, and side and rolling grip. `Tire.SetSteer`, `SetDriveForce`, and `SetBrakeForce` drive it, and an optional wheel node under the chassis is posed with the suspension, steering, and roll.
- **`nt3d` → Box3D hulls, multi-material meshes, terrain & compounds** — `BindBox`, `BindSphere`, `BindCapsule`, Quickhull `HullFromGeometry` / `BindGeometryHull` (baking non-uniform node scale), `MeshFromGeometryWithMaterials`, `BindHeightFieldWithOptions` (with per-cell materials and `box3d.HeightFieldHole` cutouts), and byte-serializable `CompoundFromParts` / `BindCompound`.
- **3D capsule `CharacterMover` & `DebugDrawer` (`World.Draw` + `'B3RC'` replay)** — `CharacterMover` wraps Box3D's `AppendCollideMover`, `SolvePlanes`, `ClipVector`, and `CastMover` with slope stability, stair auto-stepping, and dynamic crate pushing; `DebugDrawer` renders live `World.Draw` wireframes, joints, contacts, AABBs, and deterministic `'B3RC'` `RecPlayer` replays into an unlit `nt3d.Scene` overlay node.
- **`nt3d/water` Gerstner wave buoyancy, two ways** — `WaterBodyState`, `ApplyBuoyantHull`, and `Binding.AttachBuoyantHull` evaluate `nt3dwater.BuoyantHull` probes (per-axis drag, planing lift) about the body's `WorldCenter()`, recording `Binding.LastWaterForces()` each tick. `Binding.AttachShapeBuoyancy` instead floats a body's sphere, capsule, and hull shapes on Box3D's own buoyancy, clipped exactly against the wave under each shape with nothing to author.

## Demos

Every demo in the **[live browser gallery](https://nimbleterminal.github.io/ntbox3d/)** is the exact same Go [Bubble Tea](https://github.com/charmbracelet/bubbletea) + `nt3d/widget` + [`ntgamepad`](https://github.com/NimbleTerminal/ntgamepad) program you can run natively in your terminal, compiled to WebAssembly with [Booba](https://github.com/NimbleTerminal/booba). Press `1` for WebGPU, `2` for software, `3` for wireframe, or `o` for live 3D Box3D debug wireframes, drag or use a gamepad's right stick to orbit, drive/sail/walk/scrub `'B3RC'` replays with analog sticks and triggers, and click any rigid body to apply an impulse.

| Browser demo | Terminal | What it shows |
| :--- | :--- | :--- |
| **[Wave harbor ↗](https://nimbleterminal.github.io/ntbox3d/harbor/)** | `task harbor` | 4-probe `BuoyantHull` patrol boat over Gerstner wave tiles alongside spring-moored `ConnectDistance` channel buoys, wind-blown (`Shape.ApplyWind`) cargo crates tumbling on `AttachShapeBuoyancy`, a timber pier, and a heightfield beach |
| **[Terrain playground ↗](https://nimbleterminal.github.io/ntbox3d/playground/)** | `task playground` | Crates, spheres, capsules, and scaled Quickhull cones tumbling down a concave static triangle-mesh sky-chute past a motorized `ConnectRevolute` spinner and kinematic elevator with `Space.Explode` shockwaves |
| **[Off-road rover ↗](https://nimbleterminal.github.io/ntbox3d/rover/)** | `task rover` | 4WD vehicle on four `AttachTire` wheels (no wheel bodies) with front steering crossing a multi-material `BindHeightFieldWithOptions` canyon track, a 4-plank `ConnectRevolute` suspension bridge, a byte-serialized `BindCompound` archway, `NewRockHull` boulders, and a breakable `ConnectWeld` gate |
| **[Character & replay arena ↗](https://nimbleterminal.github.io/ntbox3d/arena/)** | `task arena` | 3D capsule `CharacterMover` climbing ramps and stairs, riding a kinematic sky-bridge, and pushing crates—with live `'B3RC'` `Recording`, 2-worker `ValidateReplay`, and interactive `[`/`]` 3D time-scrubbing via `DebugDrawer.UpdateReplay` |
| — | `task example` | Headless CLI simulation of a buoyant watercraft riding Gerstner waves into a static dock (`./examples/floating-hull`) |

To run demos natively or serve the browser gallery and user guide from a local checkout (using [Go Task](https://taskfile.dev)):

```sh
task harbor                   # run 3D Wave Harbor natively in your terminal
task playground               # run 3D Terrain Playground natively in your terminal
task rover                    # run 3D Off-Road Rover natively in your terminal
task arena                    # run 3D Character & Replay Arena natively in your terminal
task ci                       # fmt:check, vet, single & box3d_double race + Node js/wasm tests, builds
task build-site && task serve # serve the browser gallery and /docs/ guide on http://127.0.0.1:8080
```

## User Guide

The **[ntbox3d User Guide](https://nimbleterminal.github.io/ntbox3d/docs/)** walks through scene binding, terrain & compound collision, joints, character movement, 3D debug & `'B3RC'` replay, wave buoyancy, and the 3D demos:

- **Core integration**: [Getting started](https://nimbleterminal.github.io/ntbox3d/docs/guide/getting-started/) · [Scene bindings & interpolation](https://nimbleterminal.github.io/ntbox3d/docs/guide/bindings-and-interpolation/) · [Geometry, hulls, meshes & terrain](https://nimbleterminal.github.io/ntbox3d/docs/guide/geometry-and-terrain/) · [Joints, CharacterMover & 3D debug](https://nimbleterminal.github.io/ntbox3d/docs/guide/joints-mover-and-debug/)
- **Waves, demos & development**: [Gerstner water & buoyancy](https://nimbleterminal.github.io/ntbox3d/docs/guide/water-and-buoyancy/) · [Interactive 3D demos](https://nimbleterminal.github.io/ntbox3d/docs/guide/demos/) · [Architecture & development](https://nimbleterminal.github.io/ntbox3d/docs/guide/architecture-and-development/)

The guide's Markdown source lives in [`docs/hugo/content/guide/`](./docs/hugo/content/guide/). To preview it locally, initialize the theme submodule (`git submodule update --init`) and run `task docs:hugo:serve` (requires [Hugo](https://gohugo.io/) `>= 0.170` and Dart Sass).

## Open Collaboration

Run `task ci` before submitting changes. [Architecture & development](./docs/hugo/content/guide/architecture-and-development.md) maps the package layout, single- and double-precision native CGo and Node.js WebAssembly test suites, and sibling-checkout development setup.

Contributions and feedback are welcome. Please adhere to our [Code of Conduct](./CODE_OF_CONDUCT.md).

- [Report an issue](https://github.com/NimbleTerminal/ntbox3d/issues)
- [Submit a pull request](https://github.com/NimbleTerminal/ntbox3d/pulls)

## Acknowledgements

`ntbox3d` connects Erin Catto's [Box3D](https://github.com/erincatto/box3d) via [`box3d-go`](https://github.com/NimbleTerminal/box3d-go) to [`nt3d`](https://github.com/NimbleTerminal/nt3d) (`nt3d/water`, `nt3d/widget`), [`ntgamepad`](https://github.com/NimbleTerminal/ntgamepad), [`ntpicture`](https://github.com/NimbleTerminal/ntpicture), [`ntcanvas`](https://github.com/NimbleTerminal/ntcanvas), and [Booba](https://github.com/NimbleTerminal/booba).

Thanks to **Erin Catto** for Box3D, [Charm](https://charm.land) for [Bubble Tea](https://github.com/charmbracelet/bubbletea) and Lip Gloss, the [GoGPU organization](https://gogpu.io) for [`gogpu/wgpu`](https://github.com/gogpu/wgpu), and the [Kitty](https://sw.kovidgoyal.net/kitty/) and [Ghostty](https://ghostty.org) terminal projects.

The user guide uses the [hugo-book](https://github.com/alex-shpak/hugo-book) theme (MIT) and [Open Sans](https://fonts.google.com/specimen/Open+Sans) fonts ([SIL Open Font License](./docs/hugo/static/fonts/OFL.txt)).

## License

Released under the [MIT License](./LICENSE.txt).

Copyright (c) 2026 [Neomantra Corp](https://www.neomantra.com).

----
Made with :heart: and :fire: by the team behind [Nimble Terminal](https://nimbleterminal.dev).
