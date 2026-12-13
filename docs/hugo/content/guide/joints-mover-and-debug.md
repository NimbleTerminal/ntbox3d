---
title: "Joints, CharacterMover & 3D debug"
weight: 35
---

# Joints, CharacterMover & 3D debug

## World-space articulated joints

Box3D joint definitions express anchors and constraint axes as body-local `box3d.LocalTransform` frames relative to each body's unscaled rigid origin. `ntbox3d` provides world-space builders on `*Space` (plus `*D` `float64` variants for `-tags=box3d_double` large worlds) that compute both bodies' local frames automatically:

| Builder | Box3D joint & world axis mapping |
| :--- | :--- |
| `ConnectDistance(nodeA, nodeB, anchorA, anchorB, cfg)` | Point-to-point `DistanceJoint` (`def.Length` initialized to `\|anchorB - anchorA\|`), with optional spring, length limits, and linear motor. |
| `ConnectRevolute(nodeA, nodeB, anchor, hingeAxis, cfg)` | 1-DOF hinge `RevoluteJoint` rotating around `hingeAxis` (mapped to local `+Z`). |
| `ConnectPrismatic(nodeA, nodeB, anchor, slideAxis, cfg)` | 1-DOF slider `PrismaticJoint` along `slideAxis` (mapped to local `+X`), automatically placing any `Static` node in `BodyA`. |
| `ConnectSpherical(nodeA, nodeB, anchor, coneAxis, cfg)` | 3-DOF ball-and-socket `SphericalJoint` with swing-cone and twist limits centered on `coneAxis` (local `+Z`). |
| `ConnectWeld(nodeA, nodeB, anchor, cfg)` | Rigid or soft 6-DOF `WeldJoint` (auto-ordering `Static` into `BodyA`); set `def.Base.ForceThreshold` to snap breakable latches via `World.JointEvents()`. |
| `ConnectWheel(chassis, wheel, anchor, suspAxis, axleAxis, cfg)` | Vehicle `WheelJoint` with suspension & steering along `suspAxis` (local `+X`), spin motor around `axleAxis` (local `+Z`), and forward travel along `axleAxis × suspAxis`. |
| `ConnectParallel(nodeA, nodeB, worldAxis, cfg)` | Angular-alignment `ParallelJoint` keeping `worldAxis` aligned without restricting translation. |
| `ConnectMotor(nodeA, nodeB, cfg)` | 6-DOF relative velocity and pose-spring `MotorJoint` initialized to the bodies' current relative pose. |
| `DisableCollision(nodeA, nodeB)` | Non-physical `FilterJoint` disabling contact generation between `nodeA` and `nodeB`. |

```go
// 4WD steered front wheel attached in Z-up world coordinates:
wj, err := space.ConnectWheel(
	chassisNode,
	frontLeftWheelNode,
	nt3dmath.Vec3{X: 0.8, Y: 0.7, Z: 0.45}, // wheel center in world space
	nt3dmath.Vec3{Z: 1},                    // vertical suspension & steering axis
	nt3dmath.Vec3{Y: 1},                    // wheel spin axle (+spin drives toward +X)
	func(def *box3d.WheelJointDef) {
		def.SuspensionHertz = 5.2
		def.SuspensionDampingRatio = 0.75
		def.EnableSpinMotor = true
		def.MaxSpinTorque = 320
		def.SpinSpeed = 12.0
		def.EnableSteering = true
		def.EnableSteeringLimit = true
		def.LowerSteeringLimit = -0.45
		def.UpperSteeringLimit = 0.45
	},
)
```

For custom joint setups, `LocalFrameAtWorld`, `AxisAlignedQuat`, `WheelFrameQuat`, `space.LocalFrames`, and `space.OrderStaticFirst` are also exported directly.

## 3D capsule `CharacterMover`

For responsive player and NPC movement without rigid-body tipping or snagging on triangle seams, `ntbox3d.CharacterMover` drives an `nt3d.Scene` node using Box3D's geometric capsule solver (`World.AppendCollideMover`, `SolvePlanes`, `ClipVector`, and `World.CastMover`):

```go
mcfg := ntbox3d.DefaultMoverConfig()
mcfg.Radius = 0.35
mcfg.Height = 1.70
mcfg.MaxStepHeight = 0.42                   // auto-climb stair risers <= 0.42 m
mcfg.VisualOffset = nt3dmath.Vec3{Z: 0.85}  // if render mesh is centered vertically

mover, err := ntbox3d.NewCharacterMover(space, avatarNode, mcfg)
if err != nil {
	return err
}

// Inside your fixed-timestep loop (before space.Step()):
if err := mover.Move(nt3dmath.Vec3{X: moveX, Y: moveY}, jumpSpeed, space.TimeStep()); err != nil {
	return err
}
if err := space.Step(); err != nil {
	return err
}

// Inside your render loop alongside space.InterpolateScene(alpha):
_ = mover.Interpolate(alpha)
```

A node can be driven by one `CharacterMover` or one `Binding`, never both: `NewCharacterMover` and the `Bind*` functions return `ErrNodeAlreadyBound` for a node that is already claimed, and `mover.Close()` releases it. `CharacterMover` reuses internal collision-plane buffers with zero steady-state allocations, prevents downhill creep when standing idle on walkable ramps, imparts horizontal push impulses to `Dynamic` crates and props, and preserves `float64` `Scene.NodeOrigin` precision under `-tags=box3d_double`.

## 3D `DebugDrawer` & deterministic `'B3RC'` replay

`NewSpace` automatically installs `ntbox3d.CreateDebugShape` and `ntbox3d.DestroyDebugShape` when `Config.WorldDef.CreateDebugShape` is `nil`. Attach an `ntbox3d.DebugDrawer` to overlay Box3D collision shapes, joint frames, contact normals, islands, and broad-phase AABBs directly into an unlit `nt3d.Scene` node (supported across WebGPU, CPU software, and terminal wireframe renderers):

```go
opts := ntbox3d.DefaultDebugOptions()
opts.DrawShapes = true
opts.DrawAABBs = true

drawer, err := ntbox3d.NewDebugDrawer(scene, "physics-debug", opts)
if err != nil {
	return err
}

// After stepping (or toggle at runtime with drawer.SetEnabled(on)):
_ = drawer.Update(space)
```

`NewDebugDrawer` excludes its overlay node from `Scene.Bounds()` by default (`scene.SetNodeBoundsExcluded(drawer.Node(), true)`), so broad-phase AABBs, world-origin axes, and invisible containment colliders remain visible without inflating camera auto-fit (`nt3dwidget.Model.Fit`). Standalone replay viewers where the debug drawer is the only visible geometry can re-include it via `scene.SetNodeBoundsExcluded(drawer.Node(), false)`.

### Scrubbing `'B3RC'` recordings in 3D

`DebugDrawer.UpdateReplay(player)` renders any frame of a deterministic Box3D `'B3RC'` `box3d.RecPlayer`—including spatial queries (`CastRay`, `OverlapAABB`, `CastMover`) captured on that frame—into your 3D `nt3d.Scene`:

```go
rec, _ := box3d.NewRecording(64 * 1024)
defer rec.Destroy()
_ = space.World().StartRecording(rec)

// ... build bodies/joints and run space.Step() ...

_ = space.World().StopRecording()
data, _ := rec.Bytes()
ok, _ := box3d.ValidateReplay(data, 2) // bit-exact FNV-1a hash check across 2 workers

player, _ := box3d.NewRecPlayer(data, 1)
defer player.Destroy()
_ = player.SetKeyframePolicy(4*1024*1024, 15)
_ = player.SetDebugShapeCallbacks(ntbox3d.CreateDebugShape, ntbox3d.DestroyDebugShape)

_ = player.SeekFrame(42)
_ = drawer.UpdateReplay(player) // draws 3D world + recorded queries at frame 42 into scene
```
