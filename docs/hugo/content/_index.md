---
title: "ntbox3d"
type: docs
bookToC: false
---

# ntbox3d

Connect Erin Catto's [Box3D](https://github.com/erincatto/box3d) rigid-body physics engine ([`box3d-go`](https://github.com/NimbleTerminal/box3d-go)) to [`nt3d`](https://github.com/NimbleTerminal/nt3d) 3D scenes and `nt3d/water` Gerstner wave surfaces—natively in Kitty-capable terminals and as WebAssembly in the browser.

<img class="poster" src="posters/harbor.png" alt="An orange patrol boat and floating cargo crates riding teal Gerstner waves between a sandy shore and a timber pier">

[**Try the 3D physics demos in your browser →**](https://nimbleterminal.github.io/ntbox3d/) Every demo in the gallery is the same Go Bubble Tea + `nt3d/widget` program you can run natively in your terminal.

## A first look

```go
scene := nt3d.NewScene()
cube, _ := nt3d.BuildCuboid(nt3d.Cuboid{Size: nt3dmath.Vec3{X: 1, Y: 1, Z: 1}})
crateNode, _ := scene.SetGeometry("crate", cube)
_ = scene.SetTransform(crateNode, nt3dmath.Translation(nt3dmath.Vec3{Z: 4}))

space, _ := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig()) // Z-up gravity (0, 0, -9.81)
defer space.Close()

_, _, _ = space.BindBox(crateNode, ntbox3d.Dynamic, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 0.5, Y: 0.5, Z: 0.5})
_ = space.Step()
```

[Getting started](guide/getting-started/) turns that into a complete Z-up scene simulation.

## What it does

- **Shared Z-up SI coordinates**: Matches `nt3d` and `nt3d/water` directly (`Gravity = (0, 0, -9.81)` m/s², meters/kilograms/seconds/newtons) with zero Y/Z axis swaps, while preserving positive per-axis visual scale on `nt3d.Scene` nodes.
- **Static, kinematic & zero-alloc dynamic bindings**: `Static` copies the node pose once; `Kinematic` converts animated `nt3d.Scene` transforms into Box3D velocity targets (`SetTargetTransform`); `Dynamic` pulls all simulated poses in one zero-allocation batched `World.Transforms` call per tick, honoring parent transforms and `float64` `NodeOrigin` offsets.
- **Sub-tick render interpolation**: `Space.InterpolateScene(alpha)` blends between `PreviousTransform` and `CurrentTransform` (`Slerp` rotation + linear position) for smooth variable-rate displays without mutating physics state or corrupting kinematic targets.
- **`nt3d/water` Gerstner wave buoyancy**: `Binding.AttachBuoyantHull` and `ApplyBuoyantHull` evaluate multi-probe Archimedes buoyancy, water drag, and planing forces against any `nt3dwater.Surface` about the body's true `WorldCenterOfMass()`.
- **`nt3d` → Box3D geometry & terrain converters**: `BindBox`, `BindSphere`, `BindCapsule`, Quickhull `HullFromGeometry` / `BindGeometryHull` (with automatic visual-scale baking), static BVH `MeshFromGeometry` / `BindGeometryMesh`, and Z-up `HeightFieldFromNT` / `BindHeightField`.

## Where to look

- **[Guide](guide/)**: from a first bound scene through interpolation, mesh & terrain converters, Gerstner wave buoyancy, and the interactive 3D demos.
- **[box3d-go User Guide](https://nimbleterminal.github.io/box3d-go/docs/)**: underlying Box3D `v0.1.0` worlds, bodies, shapes, post-step events, contacts, sensors, and raycasting.
- **[nt3d User Guide](https://nimbleterminal.github.io/nt3d/docs/)**: 3D scene graph, materials, Gerstner water, and the `nt3d/widget` Bubble Tea viewport.

## Source

`ntbox3d` is MIT-licensed, copyright Neomantra Corp. Source and issues are on [GitHub](https://github.com/NimbleTerminal/ntbox3d).
