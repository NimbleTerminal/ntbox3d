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
├── math.go             # Vec3/Pos/Quat conversions, RigidMat4, Slerp, float64 TRS decomposition
├── space.go            # Space, Config, Mode, Binding, two-phase Step(), InterpolateScene()
├── geometry.go         # HullFromGeometry, MeshFromGeometry, HeightFieldFromNT, Bind* helpers
├── water.go            # WaterBodyState, ApplyBuoyantHull, Binding.AttachBuoyantHull
├── examples/
│   ├── floating-hull/  # headless CLI Gerstner wave + dock collision simulation
│   └── demos/          # isolated Go module for harbor & playground 3D Booba/nt3dwidget apps
└── web/                # browser gallery landing page, CSS, and 960x640 preview PNGs
```

## Two-phase `Space.Step()` invariants

To guarantee that an invalid scene matrix (such as a NaN or zero-scale singular transform accidentally written to a `Kinematic` node) never leaves the physics world half-stepped:

1. **Phase 1 — Validate & stage**: `Space.Step()` inspects every `Kinematic` node's `Scene.NodeWorldTransform` (decomposing rigid pose + positive visual scale into `pendingTarget` / `pendingScale`) and evaluates every attached `BuoyantHull` into `pendingWaterLoads` **before** mutating Box3D state. If any check fails, `Step()` returns the error with `Tick()` and Box3D untouched.
2. **Phase 2 — Apply, solve & batch-pull**: Validated kinematic velocity targets (`Body.SetTargetTransform`) and water forces/torques are applied, `PreviousTransform` snapshots advance, `World.Step(dt, subSteps)` executes, and all active transforms are pulled in a **single zero-allocation `World.Transforms` call** and written back into `nt3d.Scene`.

## Testing across native CGo and Node.js WebAssembly

`task ci` verifies formatting, `go vet` on both native and `GOOS=js GOARCH=wasm`, race-enabled native unit tests, and the full unit test suite running inside Node.js against `box3d-go`'s embedded `box3d.wasm` reactor:

```sh
task ci                     # fmt:check, vet (native & js/wasm), -race tests, Node js/wasm, builds
task test:wasm              # run ntbox3d tests under GOOS=js GOARCH=wasm in Node.js
task build-web              # build dist/web/ (harbor/app.wasm, playground/app.wasm, box3d.wasm)
task build-site             # build-web + Hugo user guide at dist/web/docs/
task docs:hugo:serve        # live-reload the Hugo user guide during editing
```

## GitHub Actions CI & Pages

- **`.github/workflows/go.yml`** runs `task ci` across Linux (GCC C17) and macOS (`arm64` Clang C17) plus Node.js WebAssembly verification.
- **`.github/workflows/pages.yml`** checks out `ntbox3d` (with the `hugo-book` submodule), builds `box3d.wasm` with Zig, runs `task test:wasm`, and runs `task build-site` (with Hugo Extended) to deploy the browser demo gallery at `/` and this User Guide at `/docs/`.
