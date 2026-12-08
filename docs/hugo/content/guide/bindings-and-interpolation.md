---
title: "Scene bindings & interpolation"
weight: 20
---

# Scene bindings & interpolation

## The three binding modes

Each bound `nt3d.NodeID` has a `ntbox3d.Mode` governing data flow between `nt3d.Scene` and Box3D:

| Mode | Box3D `BodyType` | Synchronization on `Space.Step()` |
| :--- | :--- | :--- |
| `ntbox3d.Static` | `box3d.StaticBody` | Reads the node's world pose once at `Bind*` time; never rewritten during `Step()`. |
| `ntbox3d.Kinematic` | `box3d.KinematicBody` | Reads the node's current `nt3d.Scene` world transform before solving and calls `Body.SetTargetTransform(target, dt, true)` so moving platforms impart true solver velocity and friction. |
| `ntbox3d.Dynamic` | `box3d.DynamicBody` | Simulates forces, gravity, buoyancy, and collisions in Box3D, then pulls updated poses in one batched `World.Transforms` call and writes them back to `nt3d.Scene`. |

Use `space.BindWithDef(node, mode, bodyDef)` when you need custom `BodyDef` properties (linear/angular damping, `MotionLocks`, `IsBullet`, sleep threshold, or initial velocities) while still taking initial world position and rotation from the `nt3d.Scene` node.

## Visual scale decomposition & parent hierarchies

Box3D rigid bodies and `nt3dwater.BodyState` operate strictly on rigid (`SO(3)` unscaled, un-sheared) transforms, whereas `nt3d.Scene` nodes frequently carry visual scale (for example, scaling a unit mesh into an elongated beam or flattened cone).

At `Bind*` time, `ntbox3d` decomposes the node's `float64` world matrix (`Scene.NodeWorldTransform`, including any parent transforms and `NodeOrigin` geographic offsets):

1. Positive per-axis scale `(sx, sy, sz)` is extracted and stored on `binding.Scale()` (sheared, singular, or negatively determinant transforms return `ErrNonRigidTransform`).
2. The orthonormal rotation quaternion and world translation initialize the Box3D `Body`.
3. Whenever `Space.Step()`, `Binding.Teleport(xf)`, or `Space.InterpolateScene(alpha)` writes a rigid pose back into `nt3d.Scene`, `ntbox3d` re-applies `binding.Scale()` and converts back into the node's parent-local coordinate space.

## Fixed-timestep loop & `InterpolateScene`

Physics solvers perform best at a constant `TimeStep` (`1/60 s` by default), while terminals and browser `requestAnimationFrame` callbacks may render at `60 Hz`, `120 Hz`, or variable intervals. Drive `Space` with an accumulator and blend visual transforms with `Space.InterpolateScene(alpha)`:

```go
const fixedDT = 1.0 / 60.0
const maxFrameDT = 0.1 // clamp spiral of death after a paused tab

accumulator += min(frameElapsedSeconds, maxFrameDT)
for accumulator >= fixedDT {
	// Update any Kinematic scene nodes (elevators, paddles) for the new tick here:
	_ = scene.SetTransform(elevatorNode, elevatorPoseAt(space.Time()+fixedDT))

	if err := space.Step(); err != nil {
		return err
	}
	accumulator -= fixedDT
}

// Blend visual scene poses between PreviousTransform and CurrentTransform:
alpha := float32(accumulator / fixedDT)
if err := space.InterpolateScene(alpha); err != nil {
	return err
}
```

### Safe kinematic interpolation

`InterpolateScene(alpha)` interpolates both `Dynamic` and `Kinematic` nodes (using linear translation interpolation and shortest-arc quaternion `Slerp`), yet **never corrupts subsequent physics ticks**:

- `ntbox3d` remembers the true uninterpolated local matrix (`trueLocal`) and the most recently written interpolated matrix (`lastWrittenLocal`) on each `Kinematic` binding.
- If the next render frame does not advance a physics tick, or if the caller leaves a `Kinematic` node untouched on the next `Step()`, `ntbox3d` reads `trueLocal` rather than feeding the mid-frame interpolated pose back into `SetTargetTransform`.
- If caller code explicitly updates the `Kinematic` node via `scene.SetTransform(node, newLocal)`, `ntbox3d` detects that `snap.Local != lastWrittenLocal` and adopts `newLocal` immediately.

## Teleporting and unbinding

- **`binding.Teleport(xf)`** repositions a body immediately, resets **both** `PreviousTransform()` and `CurrentTransform()` to `xf` (preventing a one-frame interpolation streak across the screen), and updates the `nt3d.Scene` node while preserving `binding.Scale()`.
- **`space.Unbind(node)`** destroys the Box3D rigid body (restoring any interpolated `Kinematic` node's true local matrix first) while leaving the visual node intact in `nt3d.Scene`.
