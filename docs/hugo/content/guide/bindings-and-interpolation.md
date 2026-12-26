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
| `ntbox3d.Kinematic` | `box3d.KinematicBody` | Reads the node's current `nt3d.Scene` world transform before solving. When it differs at all from the previous tick's target, the body is woken and `Body.SetTargetTransform(target, dt, true)` is called so moving platforms impart true solver velocity and friction; an untouched node lets the body fall asleep. The node itself is never rewritten by `Step()` or `InterpolateScene()`. |
| `ntbox3d.Dynamic` | `box3d.DynamicBody` | Simulates forces, gravity, buoyancy, and collisions in Box3D, then pulls updated poses in one batched `World.Transforms` call and writes them back to `nt3d.Scene`. |

Use `space.BindWithDef(node, mode, bodyDef)` when you need custom `BodyDef` properties (linear/angular damping, `FixedRotation`, `IsBullet`, sleep threshold, or initial velocities) while still taking initial world position and rotation from the `nt3d.Scene` node.

You can switch a live binding between `Static`, `Kinematic`, and `Dynamic` at runtime with **`binding.SetMode(newMode)`** (bodies carrying static-only `Mesh`, `HeightField`, or `Compound` shapes reject non-static transitions with `box3d.ErrStaticBodyRequired`).

## O(1) handle lookups, 3D picking, raycasts & explosions

By default, `Bind` and `BindWithDef` store the `*ntbox3d.Binding` in `Body.UserData()` (when `def.UserData == nil`) and copy the `nt3d.Scene` node's name into `Body.Name()` (when `def.Name == ""`). If you pass a non-nil `def.UserData` or non-empty `def.Name` to `BindWithDef`, `ntbox3d` preserves your values (`Space.BindingForBody` resolves bindings via an internal map regardless of `Body.UserData()`). `Space` also provides direct lookups and spatial helpers:

- **`space.Binding(node)`** / **`space.Bindings()`** — look up a binding by `nt3d.NodeID` or iterate all active bindings in creation order.
- **`space.BindingForBody(body)`** / **`space.BindingForShape(shape)`** — resolve Box3D event or contact handles back to their `*Binding` in `O(1)` time.
- **`space.BindingForAncestor(hitNode)`** — walk up the `nt3d.Scene` parent chain from a picked child visual mesh (such as a watercraft cabin or wheel hubcap) to its nearest bound rigid-body ancestor.
- **`space.RaycastClosest(origin, translation, filter)`** (and `RaycastClosestD` for `float64` origins) — cast a finite ray and receive the hit `*Binding`, `nt3d.NodeID`, `Shape`, normal, fraction, and `UserMaterialID`.
- **`space.Explode(pos, radius, impulsePerArea)`** (and `ExplodeD` / `ExplodeWithDef`) — trigger a radial Box3D impulse shockwave across nearby dynamic bodies.

## Visual scale decomposition, parent hierarchies & `-tags=box3d_double`

Box3D rigid bodies and `nt3dwater.BodyState` operate strictly on rigid (`SO(3)` unscaled, un-sheared) transforms, whereas `nt3d.Scene` nodes frequently carry visual scale.

At `Bind*` time, `ntbox3d` decomposes the node's `float64` world matrix (`Scene.NodeWorldTransform`, including any parent transforms and `NodeOrigin` geographic offsets):

1. Positive per-axis scale `(sx, sy, sz)` is extracted and stored on `binding.Scale()` (sheared, singular, or negatively determinant transforms return `ErrNonRigidTransform`).
2. The orthonormal rotation quaternion and world translation initialize the Box3D `Body`.
3. Whenever `Space.Step()`, `Binding.Teleport(xf)`, or `Space.InterpolateScene(alpha)` writes a rigid pose back into `nt3d.Scene`, `ntbox3d` composes the world matrix in `float64` (`ComposeMat4d`), multiplies by the inverse parent world matrix, and **subtracts `Scene.NodeOrigin(node)` in `float64` before converting the small local residual to `float32`**.

When compiled with **`-tags=box3d_double`**, Box3D widens `box3d.Pos` to `float64` (`HugeCoord = 10^9 m = 1,000,000 km`). Pairing `-tags=box3d_double` with `scene.SetNodeOrigin(node, sectorOrigin)` preserves sub-millimeter simulation and render precision tens of thousands of kilometers from `(0, 0, 0)`.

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

### Kinematic nodes are scene-authoritative

`InterpolateScene(alpha)` interpolates `Dynamic` nodes only (using `float64` linear translation interpolation and shortest-arc quaternion `Slerp`). `Kinematic` nodes are owned by your code:

- Neither `Step()` nor `InterpolateScene()` ever writes a `Kinematic` node, so reading the node and writing back a relative change (`local[12] += speed * dt`) always builds on the true pose and moves the platform at the same speed at every render phase.
- Any change to the node, however small, is picked up on the next `Step()`; changes below Box3D's sleep threshold are not dropped.
- A `Kinematic` node therefore renders at its current target, up to one fixed tick ahead of the interpolated `Dynamic` bodies around it. If that matters for a fast platform, compute a blended pose yourself with `ntbox3d.InterpolateTransform(b.PreviousTransform(), b.CurrentTransform(), alpha)` and apply it to a separate visual child node.
- Bodies at rest are not rewritten: a fully idle world leaves `Scene.Revision()` unchanged across `Step()` and `InterpolateScene()`.

## Teleporting and unbinding

- **`binding.Teleport(xf)`** repositions a body immediately, resets **both** `PreviousTransform()` and `CurrentTransform()` to `xf` (preventing a one-frame interpolation streak across the screen), and updates the `nt3d.Scene` node while preserving `binding.Scale()`. If the Scene rejects the new pose, `Teleport` returns the error with the body, the binding, and the node unchanged.
- **`space.Unbind(node)`** destroys the Box3D rigid body (restoring any interpolated node's true local matrix first) while leaving the visual node intact in `nt3d.Scene`.
