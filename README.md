# ntbox3d

`nimbleterminal.dev/ntbox3d` connects Erin Catto's **Box3D** rigid-body physics engine (`nimbleterminal.dev/box3d-go`) to **NT3D** scenes (`nimbleterminal.dev/nt3d`) and water force providers (`nimbleterminal.dev/nt3d/water`).

## Conventions

- **Right-handed Z-up** coordinates matching `nt3d` and `nt3dwater` directly (default gravity is `(0, 0, -9.81)` m/s², with no Y/Z axis conversion).
- **SI units:** meters, kilograms, seconds, newtons, newton-meters, and radians.
- **`float32` simulation state** matching Box3D and `nimbleterminal.dev/nt3d/math`, while honoring `nt3d.Scene` parent hierarchies and `float64` `NodeOrigin` offsets.
- **Scale preservation:** Box3D bodies and `nt3dwater.BodyState` require rigid (unscaled, un-sheared) poses. `ntbox3d` decomposes and preserves positive per-axis visual scale from `nt3d.Scene` nodes at bind time and re-applies it when writing current or interpolated transforms back to the scene.

## Features

- **Scene node binding modes (`Static`, `Kinematic`, `Dynamic`):**
  - `Static`: copies the `nt3d.Scene` node's world pose once at bind time.
  - `Kinematic`: reads the node's `nt3d.Scene` transform each fixed tick and drives the Box3D body via `Body.SetTargetTransform` with proper solver velocity.
  - `Dynamic`: steps in Box3D and pulls all updated transforms in a **single zero-allocation batched CGo call** (`World.Transforms`) per tick.
- **Numbered fixed ticks & render interpolation:**
  - `Space.Step()` advances by `Config.TimeStep` (default `1/60 s`, `4` Soft Step substeps) and increments `Space.Tick()`.
  - `Space.InterpolateScene(alpha)` blends between `PreviousTransform` and `CurrentTransform` (linear translation + shortest-arc quaternion `Slerp`) for smooth variable-rate rendering without mutating physics state or corrupting subsequent kinematic target reads.
- **`nt3dwater.BuoyantHull` water adapter:**
  - `WaterBodyState` and `ApplyBuoyantHull` evaluate `nt3dwater.BuoyantHull` against any `nt3dwater.Surface` (such as `*nt3dwater.WaveSurface` with Gerstner waves and wakes) about the body's true `WorldCenterOfMass()`.
  - `Binding.AttachBuoyantHull` runs water force evaluation automatically each fixed tick and records `Binding.LastWaterForces()` for HUD/telemetry inspection, while Box3D handles integration, inertia, and rigid-body collisions with docks, shore, and other craft.
- **NT3D → Box3D collision geometry converters:**
  - Primitives: `BindBox`, `BindSphere`, and `BindCapsule`.
  - Convex hulls: `HullFromGeometry`, `BindHull`, and `BindGeometryHull` convert `nt3d.Geometry` (indexed vertices and procedural `Boxes`) into simplified Quickhull convex hulls, automatically baking each `nt3d.Scene` node's non-uniform visual scale into its collision hull.
  - Static triangle meshes: `MeshFromGeometry`, `MeshFromGeometryWithDef`, `BindMesh`, and `BindGeometryMesh` build edge-classified static BVH meshes from `nt3d.Geometry` with automatic per-node visual scale.
  - Z-up terrain height fields: `HeightFieldFromNT` and `BindHeightField` convert `nt3d.Heightfield` grids (`Heights` or `Sampler`) into compressed Box3D height fields aligned to NT3D's Z-up vertices, quad diagonals, and `+Z` surface normals without altering the node's `Scene` render transform.

## Interactive 3D Demos & Browser Gallery

Two interactive 3D `nt3dwidget` + [Booba](https://github.com/NimbleTerminal/booba) demos live in `examples/demos/` and run identically in native Kitty-capable terminals (CGo + WebGPU/software/wireframe) and in the browser (WebAssembly + Ghostty-web):

- **Wave Harbor (`task harbor`):** 4-probe `BuoyantHull` patrol boat with figure-8 autopilot and manual throttle/rudder controls (`w`/`s`, `j`/`l`, `b` boost) over animated 3D Gerstner wave tiles, colliding physically with floating cargo crates (`n` air-drop), channel buoys, a wooden pier, and a heightfield sandy shore.
- **Terrain Playground (`task playground`):** Crates, polished spheres, capsules, and non-uniformly scaled Quickhull cones tumbling down a concave static triangle-mesh sky-chute and riding a moving kinematic elevator over a contoured Z-up heightfield valley, with sub-tick `InterpolateScene` smoothing and click-to-impulse 3D picking.

```sh
task harbor        # Run 3D Wave Harbor natively in the terminal
task playground    # Run 3D Terrain Playground natively in the terminal
task build-web     # Build consolidated WebAssembly demo gallery into dist/web/
task serve         # Serve dist/web locally on http://127.0.0.1:8080
task previews      # Re-render 960x640 PNG gallery cards in web/assets/
```

`.github/workflows/pages.yml` builds and deploys `dist/web` automatically on pushes to `main` once **Settings → Pages → Source: GitHub Actions** is enabled (note: the CI workflow checks out `NimbleTerminal/box3d-go` and `NimbleTerminal/nt3d` alongside `ntbox3d` while local relative `replace` directives are active).

## Development Tasks

Requires [Task](https://taskfile.dev), Go 1.26+, a C17 compiler (for native `box3d-go`), and sibling checkouts of `../box3d-go` and `../nt3d` while local `replace` pins are active in `go.mod`.

```sh
task check       # Run formatting check, go vet (native & js/wasm), and race-enabled unit tests
task test        # Run full native and Node.js js/wasm test suites
task test:wasm   # Run ntbox3d unit tests under GOOS=js GOARCH=wasm in Node.js
task example     # Run the CLI Z-up Gerstner-wave floating hull + dock collision example
```
