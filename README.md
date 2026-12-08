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

## Development Tasks

Requires [Task](https://taskfile.dev), Go 1.26+, a C17 compiler (for `box3d-go`), and sibling checkouts of `../box3d-go` and `../nt3d` while local `replace` pins are active in `go.mod`.

```sh
task check     # Run formatting check, go vet, and race-enabled unit tests
task test      # Run full test suite
task example   # Run the Z-up Gerstner-wave floating hull + dock collision demo
```
