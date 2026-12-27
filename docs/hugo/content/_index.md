---
title: "ntbox3d"
type: docs
bookToC: false
---

# ntbox3d

Connect Erin Catto's [Box3D](https://github.com/erincatto/box3d) rigid-body physics engine ([`box3d-go`](https://github.com/NimbleTerminal/box3d-go)) to [`nt3d`](https://github.com/NimbleTerminal/nt3d) 3D scenes and `nt3d/water` Gerstner wave surfaces—natively in Kitty-capable terminals and as WebAssembly in the browser.

<img class="poster" src="posters/harbor.png" alt="An orange patrol boat and floating cargo crates riding teal Gerstner waves between a sandy shore and a timber pier">

[**Try the four 3D physics demos in your browser →**](https://nimbleterminal.github.io/ntbox3d/) Every demo in the gallery is the same Go Bubble Tea + `nt3d/widget` program you can run natively in your terminal.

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

- **Shared Z-up SI coordinates & `-tags=box3d_double` large worlds**: Matches `nt3d` and `nt3d/water` directly (`Gravity = (0, 0, -9.81)` m/s², meters/kilograms/seconds/newtons) with zero Y/Z axis swaps, preserves per-axis visual scale, and cancels `float64` world translations against `Scene.NodeOrigin` before `float32` GPU upload.
- **Static, kinematic & zero-alloc dynamic bindings**: `Static` copies the node pose once; `Kinematic` converts animated `nt3d.Scene` transforms into Box3D velocity targets (`SetTargetTransform`); `Dynamic` pulls all simulated poses in one zero-allocation batched `World.Transforms` call per tick, with O(1) `BindingForBody` / `BindingForShape` / `BindingForAncestor` lookups.
- **Sub-tick render interpolation**: `Space.InterpolateScene(alpha)` and `CharacterMover.Interpolate(alpha)` blend between `PreviousTransform` and `CurrentTransform` (`Slerp` rotation + linear position) without mutating physics state or corrupting kinematic targets.
- **World-space joints, vehicles on tires & `CharacterMover`**: `ConnectDistance`, `ConnectRevolute`, `ConnectPrismatic`, `ConnectSpherical`, `ConnectWeld`, `ConnectWheel`, `ConnectParallel`, `ConnectMotor`, and `DisableCollision` assemble mechanisms in world coordinates, `Binding.AttachTire` holds a vehicle up on Box3D `TireJoint`s with no wheel bodies, and `CharacterMover` wraps `CollideMover`, `SolvePlanes`, `ClipVector`, and `CastMover` with stair auto-stepping and crate pushing.
- **`nt3d` → Box3D geometry, terrain & compounds**: `BindBox`, `BindSphere`, `BindCapsule`, Quickhull `HullFromGeometry` / `BindGeometryHull`, `MeshFromGeometryWithMaterials`, `BindHeightFieldWithOptions` (per-cell materials & `HeightFieldHole`), and byte-serializable `CompoundFromParts` / `BindCompound`.
- **3D `DebugDrawer`, `'B3RC'` replay & Gerstner wave buoyancy**: `DebugDrawer` renders `World.Draw` and `RecPlayer` replays into an unlit `nt3d.Scene` overlay node, `Binding.AttachBuoyantHull` evaluates multi-probe Archimedes buoyancy, drag, and planing forces on `nt3dwater.Surface` waves, and `Binding.AttachShapeBuoyancy` floats collision shapes on Box3D's own buoyancy against the same waves.

## Where to look

- **[Guide](guide/)**: from a first bound scene through interpolation, mesh/terrain/compound converters, world-space joints, `CharacterMover`, `DebugDrawer` & `'B3RC'` replay, Gerstner wave buoyancy, and the four interactive 3D demos.
- **[box3d-go User Guide](https://nimbleterminal.github.io/box3d-go/docs/)**: underlying Box3D `0.2.0`-dev worlds, bodies, shapes, joints, events, character movers, and deterministic `'B3RC'` recordings.
- **[nt3d User Guide](https://nimbleterminal.github.io/nt3d/docs/)**: 3D scene graph, materials, Gerstner water, and the `nt3d/widget` Bubble Tea viewport.

## Source

`ntbox3d` is MIT-licensed, copyright Neomantra Corp. Source and issues are on [GitHub](https://github.com/NimbleTerminal/ntbox3d).
