---
title: "Architecture & development"
weight: 60
---

# Architecture & development

## Package file map

`nimbleterminal.dev/ntbox3d` is a single, focused package at the repository root, with interactive Bubble Tea + Booba demos isolated in `examples/demos/go.mod`:

```text
ntbox3d/
├── doc.go              # package overview and Z-up MKS conventions
├── errors.go           # sentinel errors (ErrNilScene, ErrNonRigidTransform, ErrNotDynamic, ...)
├── math.go             # Vec3/Pos/Posd/Quat conversions, ComposeMat4d, float64 TRS decomposition, Slerp
├── space.go            # Space, Config, Mode, Binding, O(1) lookups, RaycastClosest, Explode, two-phase Step()
├── geometry.go         # Hull, multi-material Mesh, Z-up HeightField + holes, CompoundFromParts, Bind* helpers
├── joints.go           # LocalFrameAtWorld, WheelFrameQuat, OrderStaticFirst, Connect* world-space joint builders
├── mover.go            # MoverConfig and 3D capsule CharacterMover (CollideMover + SolvePlanes + CastMover)
├── debug.go            # CreateDebugShape, DebugOptions, and DebugDrawer (World.Draw + 'B3RC' RecPlayer -> Scene)
├── water.go            # WaterBodyState, ApplyBuoyantHull, Binding.AttachBuoyantHull
├── buoyancy.go         # ShapeBuoyancy, ApplyShapeBuoyancy, Binding.AttachShapeBuoyancy (Box3D per-shape buoyancy)
├── tire.go             # TireConfig, Tire, Binding.AttachTire (wheel casts + Box3D TireJoint upkeep)
├── examples/
│   ├── floating-hull/  # headless CLI Gerstner wave + dock collision simulation
│   └── demos/          # isolated Go module for harbor, playground, rover & arena 3D Booba/nt3dwidget apps
└── web/                # browser gallery landing page, CSS, and 960x640 preview PNGs
```

## Two-phase `Space.Step()` invariants

To guarantee that an invalid scene matrix (such as a NaN or zero-scale singular transform accidentally written to a `Kinematic` node) never leaves the physics world half-stepped:

1. **Phase 1 — Validate & stage**: `Space.Step()` inspects every `Kinematic` node's `Scene.NodeWorldTransform` (decomposing rigid pose + positive visual scale into `pendingTarget` / `pendingScale`) and evaluates every attached `BuoyantHull` into `pendingWaterLoads` and samples the water plane under every shape with shape buoyancy **before** mutating Box3D state. If any check fails, `Step()` returns the error with `Tick()` and the Box3D world un-stepped (water forces already applied in this call are rolled back).
2. **Phase 2 — Apply, solve & batch-pull**: Validated kinematic velocity targets (`Body.SetTargetTransform`) and water forces/torques are applied, every `Tire` is cast and its `TireJoint` and drive force brought up to date, shape buoyancy is applied last (Box3D adds it straight into the body, so it is the one load a failed step cannot take back), `PreviousTransform` snapshots advance, `World.Step(dt, subSteps)` executes, and all active transforms are pulled in a **single zero-allocation `World.Transforms` call** and written back into `nt3d.Scene` (cancelling `Scene.NodeOrigin` in `float64` before `float32` conversion). Once `World.Step` has run, `Tick()` always advances with it: if the Scene rejects a write-back, the remaining bindings are still written and `Step()` returns the first error naming the node.

## Testing across single & `box3d_double` (native CGo and Node.js WebAssembly)

`task ci` verifies formatting, `go vet` on both native and `GOOS=js GOARCH=wasm` (in default `float32` and `-tags=box3d_double`), race-enabled native unit and demo tests, and the full unit test suite running inside Node.js against `box3d-go`'s embedded `box3d.wasm` and `box3d_double.wasm` reactors:

```sh
task ci                     # fmt:check, vet, single & box3d_double -race + Node js/wasm tests, builds
task test:double            # run native CGo tests with -tags=box3d_double -race
task test:wasm              # run single-precision ntbox3d tests under GOOS=js GOARCH=wasm in Node.js
task test:wasm:double       # run double-precision ntbox3d tests under BOX3D_WASM_DOUBLE=1 in Node.js
task build-web              # build dist/web/ (harbor, playground, rover, arena WASM apps + box3d.wasm)
task build-site             # build-web + Hugo user guide at dist/web/docs/
task docs:hugo:serve        # live-reload the Hugo user guide during editing
```

## Local workspace & GitHub Actions CI / Pages

- For local cross-repo development against sibling checkouts (`../box3d-go`, `../nt3d`), create an untracked `go.work` (already listed in `.gitignore`) with `go work init . ./examples/demos ../box3d-go ../nt3d` rather than committing local-path `replace` directives to `go.mod`.
- **`.github/workflows/go.yml`** runs `task ci` across Linux (GCC C17) and macOS (`arm64` Clang C17), including single- and double-precision race tests (root package and `examples/demos`) and Node.js WebAssembly verification.
- **`.github/workflows/pages.yml`** checks out `ntbox3d` (with the `hugo-book` submodule), runs `task test:wasm` and `task test:wasm:double` against the pinned `box3d-go` WebAssembly reactors, and runs `task build-site` (with Hugo `0.172.0` and Dart Sass `1.109.0`) to deploy the exact tested `box3d.wasm` reactor, the four-demo browser gallery at `/`, and this User Guide at `/docs/`.
