package ntbox3d_test

import (
	"errors"
	"fmt"
	"math"
	"runtime"
	"testing"

	box3d "nimbleterminal.dev/box3d-go"
	"nimbleterminal.dev/nt3d"
	nt3dmath "nimbleterminal.dev/nt3d/math"
	nt3dwater "nimbleterminal.dev/nt3d/water"
	"nimbleterminal.dev/ntbox3d"
)

func TestNestedBindingsChildBoundBeforeParentSyncAndZeroAllocs(t *testing.T) {
	scene := nt3d.NewScene()
	cfg := ntbox3d.DefaultConfig()
	cfg.Gravity = nt3dmath.Vec3{}
	space, err := ntbox3d.NewSpace(scene, cfg)
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer space.Close()

	parent, err := scene.SetGeometry("nested-parent", mustCuboid(t, 1, 1, 1))
	if err != nil {
		t.Fatalf("SetGeometry(parent): %v", err)
	}
	_ = scene.SetTransform(parent, nt3dmath.Translation(nt3dmath.Vec3{X: 2.0}))

	child, err := scene.SetGeometry("nested-child", mustCuboid(t, 0.5, 0.5, 0.5))
	if err != nil {
		t.Fatalf("SetGeometry(child): %v", err)
	}
	if err := scene.Reparent(child, parent); err != nil {
		t.Fatalf("Reparent(child, parent): %v", err)
	}
	_ = scene.SetTransform(child, nt3dmath.Translation(nt3dmath.Vec3{X: 3.0, Z: 2.0}))

	// Bind child BEFORE parent so bind order is child-first while hierarchy is parent-first.
	noDamp := box3d.DefaultBodyDef()
	noDamp.LinearDamping = 0
	noDamp.AngularDamping = 0
	sdef := box3d.DefaultShapeDef()

	childBind, err := space.BindWithDef(child, ntbox3d.Dynamic, noDamp)
	if err != nil {
		t.Fatalf("BindWithDef(child): %v", err)
	}
	if _, err := childBind.Body().CreateBoxShape(sdef, box3d.NewBox(0.25, 0.25, 0.25)); err != nil {
		t.Fatalf("CreateBoxShape(child): %v", err)
	}
	parentBind, err := space.BindWithDef(parent, ntbox3d.Dynamic, noDamp)
	if err != nil {
		t.Fatalf("BindWithDef(parent): %v", err)
	}
	if _, err := parentBind.Body().CreateBoxShape(sdef, box3d.NewBox(0.5, 0.5, 0.5)); err != nil {
		t.Fatalf("CreateBoxShape(parent): %v", err)
	}

	_ = parentBind.Body().SetLinearVelocity(box3d.Vec3{X: 6.0})
	_ = childBind.Body().SetLinearVelocity(box3d.Vec3{X: 6.0})

	for step := range 60 {
		if err := space.Step(); err != nil {
			t.Fatalf("Step(%d): %v", step, err)
		}
		childWorld, _ := scene.NodeWorldPosition(child)
		bodyXF := childBind.CurrentTransform()
		if math.Abs(childWorld[0]-float64(bodyXF.P.X)) > 1e-4 {
			t.Fatalf("step %d nested child X desynced: scene=%.6f vs body=%.6f", step, childWorld[0], bodyXF.P.X)
		}
		if err := space.InterpolateScene(0.5); err != nil {
			t.Fatalf("InterpolateScene(0.5): %v", err)
		}
		interpChildWorld, _ := scene.NodeWorldPosition(child)
		wantMidX := 0.5 * (float64(childBind.PreviousTransform().P.X) + float64(childBind.CurrentTransform().P.X))
		if math.Abs(interpChildWorld[0]-wantMidX) > 1e-4 {
			t.Fatalf("step %d nested child InterpolateScene(0.5) X: got %.6f, want %.6f", step, interpChildWorld[0], wantMidX)
		}
	}

	// Verify 200 nested bindings (children bound before parents) perform 0 steady-state heap
	// allocations per Step + InterpolateScene (no per-step Scene.Node Children slice clones or O(n^2) sorts).
	scaleScene := nt3d.NewScene()
	scaleSpace, err := ntbox3d.NewSpace(scaleScene, cfg)
	if err != nil {
		t.Fatalf("NewSpace(scale): %v", err)
	}
	defer scaleSpace.Close()

	cube := mustCuboid(t, 0.4, 0.4, 0.4)
	const pairs = 100
	for i := range pairs {
		pNode, err := scaleScene.SetGeometry(fmt.Sprintf("p-%d", i), cube)
		if err != nil {
			t.Fatalf("SetGeometry(p): %v", err)
		}
		_ = scaleScene.SetTransform(pNode, nt3dmath.Translation(nt3dmath.Vec3{X: float32(i) * 2.5}))
		cNode, err := scaleScene.SetGeometry(fmt.Sprintf("c-%d", i), cube)
		if err != nil {
			t.Fatalf("SetGeometry(c): %v", err)
		}
		_ = scaleScene.Reparent(cNode, pNode)
		_ = scaleScene.SetTransform(cNode, nt3dmath.Translation(nt3dmath.Vec3{Z: 1.5}))

		// Bind child BEFORE parent.
		cb, _, err := scaleSpace.BindBox(cNode, ntbox3d.Dynamic, sdef, nt3dmath.Vec3{X: 0.2, Y: 0.2, Z: 0.2})
		if err != nil {
			t.Fatalf("BindBox(c): %v", err)
		}
		pb, _, err := scaleSpace.BindBox(pNode, ntbox3d.Dynamic, sdef, nt3dmath.Vec3{X: 0.2, Y: 0.2, Z: 0.2})
		if err != nil {
			t.Fatalf("BindBox(p): %v", err)
		}
		_ = cb.Body().SetLinearVelocity(box3d.Vec3{Y: 1.0})
		_ = pb.Body().SetLinearVelocity(box3d.Vec3{Y: 1.0})
	}
	if err := scaleSpace.Step(); err != nil {
		t.Fatalf("warm-up scaleSpace.Step: %v", err)
	}
	allocs := testing.AllocsPerRun(10, func() {
		if err := scaleSpace.Step(); err != nil {
			t.Fatalf("scaleSpace.Step: %v", err)
		}
		if err := scaleSpace.InterpolateScene(0.5); err != nil {
			t.Fatalf("scaleSpace.InterpolateScene: %v", err)
		}
	})
	if !raceEnabled && runtime.GOOS != "js" && allocs > 0 {
		t.Fatalf("expected 0 steady-state allocations for 200 nested bindings, got %.1f", allocs)
	}
}

func TestSleepingKinematicBodyPreservesIncrementalSlowMicroMotion(t *testing.T) {
	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer space.Close()

	platNode, err := scene.SetGeometry("slow-platform", mustCuboid(t, 4, 4, 0.4))
	if err != nil {
		t.Fatalf("SetGeometry(platform): %v", err)
	}
	bdef := box3d.DefaultBodyDef()
	bdef.IsAwake = false
	platBind, err := space.BindWithDef(platNode, ntbox3d.Kinematic, bdef)
	if err != nil {
		t.Fatalf("BindWithDef(platform): %v", err)
	}
	sdef := box3d.DefaultShapeDef()
	sdef.Friction = 1.0
	if _, err := platBind.Body().CreateBoxShape(sdef, box3d.NewBox(2, 2, 0.2)); err != nil {
		t.Fatalf("CreateBoxShape(platform): %v", err)
	}

	// Read back the node's current Scene transform on EVERY tick and add a relative 0.02 * dt
	// delta (0.02 m/s < 0.05 m/s sleep threshold). If Step ever overwrote the Scene node with
	// an unmoved sleeping body pose, curPos[0] would reset to 0 each tick and stay at 0 forever!
	dt := float64(space.TimeStep())
	stepDelta := float32(0.02 * dt)
	for step := range 600 {
		if step%50 == 0 {
			_ = platBind.Body().SetAwake(false)
		}
		curPos, _ := scene.NodeWorldPosition(platNode)
		nextX := float32(curPos[0]) + stepDelta
		if err := scene.SetTransform(platNode, nt3dmath.Translation(nt3dmath.Vec3{X: nextX})); err != nil {
			t.Fatalf("SetTransform: %v", err)
		}
		if err := space.Step(); err != nil {
			t.Fatalf("Step(%d): %v", step, err)
		}
		wantX := float64(step+1) * float64(stepDelta)
		afterScene, _ := scene.NodeWorldPosition(platNode)
		bodyXF, _ := platBind.Body().Transform()
		if math.Abs(afterScene[0]-wantX) > 2e-3 || math.Abs(float64(bodyXF.P.X)-wantX) > 2e-3 {
			t.Fatalf("tick %d slow kinematic motion swallowed: scene=%.6f body=%.6f want=%.6f",
				step+1, afterScene[0], bodyXF.P.X, wantX)
		}
	}
}

func TestRotatedKinematicBodySleepsWhenStationary(t *testing.T) {
	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer space.Close()

	platNode, _ := scene.SetGeometry("rotated-kinematic", mustCuboid(t, 6, 6, 0.4))
	// Initial non-trivial rotation around Z and X so float64 decomposition and float32
	// quaternion integration differ by 1-2 ULPs after a rotation target move.
	_ = scene.SetTransform(platNode, nt3dmath.RotationZ(0.42).Mul(nt3dmath.RotationX(0.05)))
	platDef := box3d.DefaultShapeDef()
	platDef.Friction = 0.9
	platBind, _, err := space.BindBox(platNode, ntbox3d.Kinematic, platDef, nt3dmath.Vec3{X: 3, Y: 3, Z: 0.2})
	if err != nil {
		t.Fatalf("BindBox(platform): %v", err)
	}

	boxNode, _ := scene.SetGeometry("resting-box", mustCuboid(t, 0.8, 0.8, 0.8))
	_ = scene.SetTransform(boxNode, nt3dmath.Translation(nt3dmath.Vec3{Z: 0.62}))
	boxBind, _, err := space.BindBox(boxNode, ntbox3d.Dynamic, platDef, nt3dmath.Vec3{X: 0.4, Y: 0.4, Z: 0.4})
	if err != nil {
		t.Fatalf("BindBox(resting-box): %v", err)
	}

	// Rotate the kinematic platform once on tick 1, then leave it completely untouched for 300 steps.
	_ = scene.SetTransform(platNode, nt3dmath.RotationZ(0.68).Mul(nt3dmath.RotationX(0.04)))

	awakeSteps := 0
	for step := range 300 {
		if err := space.Step(); err != nil {
			t.Fatalf("Step(%d): %v", step, err)
		}
		if step%2 == 0 {
			if err := space.InterpolateScene(0.5); err != nil {
				t.Fatalf("InterpolateScene: %v", err)
			}
		}
		if awake, _ := platBind.Body().IsAwake(); awake {
			awakeSteps++
		}
	}

	platAwake, _ := platBind.Body().IsAwake()
	boxAwake, _ := boxBind.Body().IsAwake()
	if platAwake || boxAwake {
		t.Fatalf("rotated stationary Kinematic platform or resting box never slept: platAwake=%v boxAwake=%v (awakeSteps=%d/300)",
			platAwake, boxAwake, awakeSteps)
	}
	if awakeSteps > 90 {
		t.Fatalf("rotated stationary Kinematic platform stayed awake %d/300 steps, want <= 90", awakeSteps)
	}
}

func TestHeightFieldCurrentTransformAndTeleportPreserveZUpFrame(t *testing.T) {
	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer space.Close()

	hfSpec := nt3d.Heightfield{
		NX:      9,
		NY:      9,
		MinX:    -4.0,
		MaxX:    4.0,
		MinY:    -3.0,
		MaxY:    5.0,
		Sampler: func(x, _ float32) float32 { return 0.25*x + 0.5 },
	}
	hfGeom, err := nt3d.BuildHeightfield(hfSpec)
	if err != nil {
		t.Fatalf("BuildHeightfield: %v", err)
	}
	hfNode, err := scene.SetGeometry("sloped-hf", hfGeom)
	if err != nil {
		t.Fatalf("SetGeometry: %v", err)
	}
	initLocal := nt3dmath.Translation(nt3dmath.Vec3{X: 2.0, Y: -1.0, Z: 0.5}).
		Mul(nt3dmath.Scaling(nt3dmath.Vec3{X: 1.5, Y: 1.0, Z: 2.0}))
	if err := scene.SetTransform(hfNode, initLocal); err != nil {
		t.Fatalf("SetTransform: %v", err)
	}

	hfBind, _, err := space.BindHeightField(hfNode, box3d.DefaultShapeDef(), hfSpec)
	if err != nil {
		t.Fatalf("BindHeightField: %v", err)
	}

	cur := hfBind.CurrentTransform()
	if math.Abs(float64(cur.Q.W-1.0)) > 1e-4 {
		t.Fatalf("HeightField CurrentTransform leaked internal axis permutation: got Q=%+v, want identity", cur.Q)
	}

	if err := hfBind.Teleport(hfBind.CurrentTransform()); err != nil {
		t.Fatalf("Teleport(CurrentTransform): %v", err)
	}
	snap, _ := scene.Node(hfNode)
	for i := range 16 {
		if math.Abs(float64(snap.Local[i]-initLocal[i])) > 1e-4 {
			t.Fatalf("Teleport(CurrentTransform) corrupted HeightField node matrix: got %v, want %v", snap.Local, initLocal)
		}
	}

	qf := box3d.DefaultQueryFilter()
	hit, err := space.RaycastClosest(nt3dmath.Vec3{X: 2.0, Y: 0.0, Z: 10.0}, nt3dmath.Vec3{Z: -20.0}, qf)
	if err != nil || !hit.Hit || hit.Node != hfNode {
		t.Fatalf("raycast after Teleport(CurrentTransform): hit=%+v err=%v", hit, err)
	}
	if math.Abs(float64(hit.Point.Z-1.5)) > 0.03 || hit.Normal.Z < 0.85 {
		t.Fatalf("expected upright Z=1.5 hit after Teleport(CurrentTransform), got point=%+v normal=%+v", hit.Point, hit.Normal)
	}

	moved := cur
	moved.P.X += 20.0
	if err := hfBind.Teleport(moved); err != nil {
		t.Fatalf("Teleport(+20m X): %v", err)
	}
	hitMoved, err := space.RaycastClosest(nt3dmath.Vec3{X: 22.0, Y: 0.0, Z: 10.0}, nt3dmath.Vec3{Z: -20.0}, qf)
	if err != nil || !hitMoved.Hit || math.Abs(float64(hitMoved.Point.Z-1.5)) > 0.03 {
		t.Fatalf("raycast after Teleport(+20m X): hit=%+v err=%v", hitMoved, err)
	}
}

func TestCompoundDebugWireframeCleanedWithoutDrawing(t *testing.T) {
	baseline := ntbox3d.CompoundDebugWireCount()

	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	parts := []ntbox3d.CompoundPart{
		{Geometry: mustCuboid(t, 1, 1, 1), AsHull: true},
		{Geometry: mustCuboid(t, 1, 1, 1), Transform: nt3dmath.Translation(nt3dmath.Vec3{X: 2}), AsHull: false},
	}

	n1, _ := scene.SetGeometry("comp-1", mustCuboid(t, 1, 1, 1))
	if _, _, err := space.BindCompoundParts(n1, box3d.DefaultShapeDef(), parts); err != nil {
		t.Fatalf("BindCompoundParts(n1): %v", err)
	}
	n2, _ := scene.SetGeometry("comp-2", mustCuboid(t, 1, 1, 1))
	if _, _, err := space.BindCompoundParts(n2, box3d.DefaultShapeDef(), parts); err != nil {
		t.Fatalf("BindCompoundParts(n2): %v", err)
	}
	if got := ntbox3d.CompoundDebugWireCount(); got != baseline+2 {
		t.Fatalf("CompoundDebugWireCount after 2 binds: got %d, want %d", got, baseline+2)
	}

	if err := space.Unbind(n1); err != nil {
		t.Fatalf("Unbind(n1): %v", err)
	}
	if got := ntbox3d.CompoundDebugWireCount(); got != baseline+1 {
		t.Fatalf("CompoundDebugWireCount after Unbind: got %d, want %d", got, baseline+1)
	}

	if err := space.Close(); err != nil {
		t.Fatalf("Close: %v", err)
	}
	if got := ntbox3d.CompoundDebugWireCount(); got != baseline {
		t.Fatalf("CompoundDebugWireCount leaked after Space.Close: got %d, want %d", got, baseline)
	}
}

func TestIdleGroundedCharacterMoverWallPushContactPlaneFilterAndGroundThreshold(t *testing.T) {
	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer space.Close()

	realFloor, _ := scene.SetGeometry("real-floor", mustCuboid(t, 20, 20, 1))
	_ = scene.SetTransform(realFloor, nt3dmath.Translation(nt3dmath.Vec3{Z: -0.5}))
	if _, _, err := space.BindBox(realFloor, ntbox3d.Static, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 10, Y: 10, Z: 0.5}); err != nil {
		t.Fatalf("BindBox(real-floor): %v", err)
	}

	// Elevated deck at top Z = 1.50 excluded ONLY by MoverConfig.FilterFcn.
	// Without contact-plane filtering in AppendCollideMover, spawning at Z = 1.501 reports
	// Grounded() == true (ContactPlaneCount() == 1) and SolvePlanes holds the mover at Z = 1.50 forever!
	ghostDeck, _ := scene.SetGeometry("ghost-deck", mustCuboid(t, 6, 6, 0.4))
	_ = scene.SetTransform(ghostDeck, nt3dmath.Translation(nt3dmath.Vec3{Z: 1.30}))
	_, ghostDeckShape, err := space.BindBox(ghostDeck, ntbox3d.Static, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 3, Y: 3, Z: 0.2})
	if err != nil {
		t.Fatalf("BindBox(ghost-deck): %v", err)
	}

	wall, _ := scene.SetGeometry("push-wall", mustCuboid(t, 0.6, 4.0, 2.4))
	_ = scene.SetTransform(wall, nt3dmath.Translation(nt3dmath.Vec3{X: -1.2, Z: 1.2}))
	if _, _, err := space.BindBox(wall, ntbox3d.Kinematic, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 0.3, Y: 2.0, Z: 1.2}); err != nil {
		t.Fatalf("BindBox(wall): %v", err)
	}

	avatar, _ := scene.SetGeometry("idle-avatar", mustCuboid(t, 0.7, 0.7, 1.7))
	_ = scene.SetTransform(avatar, nt3dmath.Translation(nt3dmath.Vec3{X: 0, Z: 1.501}))
	mcfg := ntbox3d.DefaultMoverConfig()
	mcfg.FilterFcn = func(s box3d.Shape) bool { return s != ghostDeckShape }
	mover, err := ntbox3d.NewCharacterMover(space, avatar, mcfg)
	if err != nil {
		t.Fatalf("NewCharacterMover: %v", err)
	}

	// 1. Strict contact-plane FilterFcn assertion: standing directly on ghostDeck must produce 0 planes and Grounded() == false.
	if mover.ContactPlaneCount() != 0 || mover.Grounded() {
		t.Fatalf("FilterFcn failed to filter AppendCollideMover contact planes: planes=%d grounded=%v",
			mover.ContactPlaneCount(), mover.Grounded())
	}

	dt := space.TimeStep()
	for range 45 {
		if err := mover.Move(nt3dmath.Vec3{}, 0, dt); err != nil {
			t.Fatalf("Move(fall through ghostDeck): %v", err)
		}
		if err := space.Step(); err != nil {
			t.Fatalf("Step(fall): %v", err)
		}
	}
	if mover.Position().Z > 0.05 || !mover.Grounded() {
		t.Fatalf("expected mover to fall through FilterFcn-excluded deck onto realFloor (Z<=0.05, Grounded=true), got Z=%.4f grounded=%v",
			mover.Position().Z, mover.Grounded())
	}

	// 2. Hovering clear of realFloor vs resting contact: Box3D's AppendCollideMover only emits planes
	// for touching/overlapping shapes (distance <= radius), so hovering 1.5 cm above the floor yields
	// zero contact planes and Grounded() == false, whereas landing yields Grounded() == true.
	if err := mover.Teleport(nt3dmath.Vec3d{X: 0, Y: 0, Z: 0.015}, 0); err != nil {
		t.Fatalf("Teleport(0.015m): %v", err)
	}
	if mover.ContactPlaneCount() != 0 || mover.Grounded() {
		t.Fatalf("expected mover hovering 1.5 cm in mid-air to have 0 contact planes and Grounded()=false, got planes=%d grounded=%v",
			mover.ContactPlaneCount(), mover.Grounded())
	}
	// Settle back onto realFloor before wall push.
	for range 10 {
		_ = mover.Move(nt3dmath.Vec3{}, 0, dt)
	}
	if !mover.Grounded() {
		t.Fatalf("expected mover to land and become grounded")
	}

	// 3. Sweep kinematic wall across idle grounded character: character must be pushed ahead, never penetrated.
	for step := range 90 {
		wx := float32(-1.2) + float32(step+1)*(3.0/90.0)
		_ = scene.SetTransform(wall, nt3dmath.Translation(nt3dmath.Vec3{X: wx, Z: 1.2}))
		if err := space.Step(); err != nil {
			t.Fatalf("Step(%d): %v", step, err)
		}
		if err := mover.Move(nt3dmath.Vec3{}, 0, dt); err != nil {
			t.Fatalf("Move(%d): %v", step, err)
		}
	}
	if mover.Position().X < 2.38 {
		t.Fatalf("moving wall passed through idle grounded CharacterMover: mover.X=%.3f, want >= 2.38", mover.Position().X)
	}
}

type sabotageBodySurface struct {
	victim box3d.Body
}

func (s *sabotageBodySurface) AtWorld(_, _, _ float64) (nt3dwater.WaveSample, error) {
	if s.victim.IsValid() {
		_ = s.victim.Destroy()
	}
	return nt3dwater.WaveSample{
		Position: nt3dmath.Vec3{Z: 0.5},
		Normal:   nt3dmath.Vec3{Z: 1.0},
	}, nil
}

func TestModeTransitionsDebugDefaultsBindWithDefAndPhase3bWaterRollback(t *testing.T) {
	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer space.Close()

	// 1. BindWithDef must preserve caller-supplied UserData and Name.
	customTag := "caller-owned-tag"
	bdef := box3d.DefaultBodyDef()
	bdef.UserData = customTag
	bdef.Name = "custom-body-name"
	n1, _ := scene.SetGeometry("scene-name-1", mustCuboid(t, 1, 1, 1))
	_ = scene.SetTransform(n1, nt3dmath.Translation(nt3dmath.Vec3{Z: 4.0}))
	b1, err := space.BindWithDef(n1, ntbox3d.Dynamic, bdef)
	if err != nil {
		t.Fatalf("BindWithDef: %v", err)
	}
	if _, err := b1.Body().CreateBoxShape(box3d.DefaultShapeDef(), box3d.NewBox(0.5, 0.5, 0.5)); err != nil {
		t.Fatalf("CreateBoxShape: %v", err)
	}
	if ud, err := b1.Body().UserData(); err != nil || ud != customTag {
		t.Fatalf("BindWithDef overwrote def.UserData: got %v (err=%v), want %q", ud, err, customTag)
	}
	if nm, err := b1.Body().Name(); err != nil || nm != "custom-body-name" {
		t.Fatalf("BindWithDef overwrote def.Name: got %q (err=%v), want %q", nm, err, "custom-body-name")
	}

	// 2. SetMode(Static) after InterpolateScene(0.25) must restore CurrentTransform, not leave blended pose.
	_ = b1.Body().SetLinearVelocity(box3d.Vec3{X: 12.0})
	if err := space.Step(); err != nil {
		t.Fatalf("Step: %v", err)
	}
	currX := float64(b1.CurrentTransform().P.X)
	if err := space.InterpolateScene(0.25); err != nil {
		t.Fatalf("InterpolateScene(0.25): %v", err)
	}
	blendedPos, _ := scene.NodeWorldPosition(n1)
	if math.Abs(blendedPos[0]-currX) < 0.05 {
		t.Fatalf("expected blended X to differ from currX: blended=%.4f curr=%.4f", blendedPos[0], currX)
	}
	if err := b1.SetMode(ntbox3d.Static); err != nil {
		t.Fatalf("SetMode(Static): %v", err)
	}
	restoredPos, _ := scene.NodeWorldPosition(n1)
	if math.Abs(restoredPos[0]-currX) > 1e-4 {
		t.Fatalf("SetMode(Static) left node at blended pose: got X=%.5f, want CurrentTransform X=%.5f", restoredPos[0], currX)
	}
	if err := b1.SetMode(ntbox3d.Kinematic); err != nil {
		t.Fatalf("SetMode(Kinematic): %v", err)
	}
	if err := b1.SetMode(ntbox3d.Dynamic); err != nil {
		t.Fatalf("SetMode(Dynamic): %v", err)
	}

	// 3. NewDebugDrawer must reject taking over an existing Scene node, and SetOptions must default JointScale.
	if _, err := ntbox3d.NewDebugDrawer(scene, "scene-name-1", ntbox3d.DefaultDebugOptions()); !errors.Is(err, ntbox3d.ErrInvalidConfig) {
		t.Fatalf("NewDebugDrawer on existing node name: got %v, want ErrInvalidConfig", err)
	}
	n2, _ := scene.SetGeometry("joint-peer", mustCuboid(t, 1, 1, 1))
	_ = scene.SetTransform(n2, nt3dmath.Translation(nt3dmath.Vec3{X: 2.0, Z: 4.0}))
	if _, _, err := space.BindSphere(n2, ntbox3d.Dynamic, box3d.DefaultShapeDef(), 0.5); err != nil {
		t.Fatalf("BindSphere(n2): %v", err)
	}
	if _, err := space.ConnectRevolute(n1, n2, nt3dmath.Vec3{X: 1.0, Z: 4.0}, nt3dmath.Vec3{Z: 1}, nil); err != nil {
		t.Fatalf("ConnectRevolute: %v", err)
	}
	dd, err := ntbox3d.NewDebugDrawer(scene, "test-debug-overlay", ntbox3d.DefaultDebugOptions())
	if err != nil {
		t.Fatalf("NewDebugDrawer: %v", err)
	}
	dd.SetOptions(ntbox3d.DebugOptions{DrawJoints: true, DrawJointExtras: true})
	if dd.Options().JointScale <= 0 {
		t.Fatalf("SetOptions failed to default JointScale: got %v", dd.Options().JointScale)
	}
	if err := dd.Update(space); err != nil {
		t.Fatalf("dd.Update: %v", err)
	}
	if dd.SegmentCount() < 4 {
		t.Fatalf("expected revolute joint gizmo segments after SetOptions, got %d", dd.SegmentCount())
	}
	if b := scene.Bounds(); !b.IsValid() || b.Max.Z-4.0 < 0.3 {
		t.Fatalf("expected non-collapsed JointScale gizmo extent above Z=4.0, got bounds=%+v", b)
	}

	// 4. Joint error paths: unbound node, identical endpoints, and collinear WheelFrameQuat.
	unboundNode, _ := scene.Add(nt3d.Root, "unbound")
	if _, err := space.ConnectWeld(n1, unboundNode, nt3dmath.Vec3{}, nil); !errors.Is(err, ntbox3d.ErrNodeNotBound) {
		t.Fatalf("ConnectWeld(unbound): got %v, want ErrNodeNotBound", err)
	}
	if _, err := space.ConnectRevolute(n1, n1, nt3dmath.Vec3{}, nt3dmath.Vec3{Z: 1}, nil); !errors.Is(err, ntbox3d.ErrInvalidConfig) {
		t.Fatalf("ConnectRevolute(same node): got %v, want ErrInvalidConfig", err)
	}
	if _, err := ntbox3d.WheelFrameQuat(nt3dmath.Vec3{Z: 1}, nt3dmath.Vec3{Z: -2}); !errors.Is(err, ntbox3d.ErrInvalidConfig) {
		t.Fatalf("WheelFrameQuat(collinear): got %v, want ErrInvalidConfig", err)
	}

	// 5. Phase 3b water-force rollback test:
	// Build a clean reference Space and a sabotaged Space where boat1's water loads ARE applied in
	// Phase 3b, and boat2's body fails ApplyForceToCenter in Phase 3b (because sabotageBodySurface
	// destroyed boat2.Body() during Phase 2 after WorldCenterOfMass was read). Without rollbackWaterLoads,
	// retrying Step() after unbinding boat2 applies boat1's water force TWICE!
	flatWater, _ := nt3dwater.NewWaveSurface(nil, 9.81)
	hull := newTestHull80kg(t)
	boatDef := box3d.DefaultShapeDef()
	boatDef.Density = float32(80.0 / (1.5 * 0.7 * 0.23))

	refScene := nt3d.NewScene()
	refSpace, _ := ntbox3d.NewSpace(refScene, ntbox3d.DefaultConfig())
	defer refSpace.Close()
	refBoatNode, _ := refScene.SetGeometry("ref-boat", mustCuboid(t, 1.5, 0.7, 0.23))
	refBoatBind, _, _ := refSpace.BindBox(refBoatNode, ntbox3d.Dynamic, boatDef, nt3dmath.Vec3{X: 0.75, Y: 0.35, Z: 0.115})
	_ = refBoatBind.AttachBuoyantHull(hull, flatWater)
	if err := refSpace.Step(); err != nil {
		t.Fatalf("refSpace.Step: %v", err)
	}
	wantVel, _ := refBoatBind.Body().LinearVelocity()

	rbScene := nt3d.NewScene()
	rbSpace, _ := ntbox3d.NewSpace(rbScene, ntbox3d.DefaultConfig())
	defer rbSpace.Close()
	boat1Node, _ := rbScene.SetGeometry("boat-1", mustCuboid(t, 1.5, 0.7, 0.23))
	boat1Bind, _, _ := rbSpace.BindBox(boat1Node, ntbox3d.Dynamic, boatDef, nt3dmath.Vec3{X: 0.75, Y: 0.35, Z: 0.115})
	_ = boat1Bind.AttachBuoyantHull(hull, flatWater)
	if err := boat1Bind.Body().SetAwake(false); err != nil {
		t.Fatalf("SetAwake(false): %v", err)
	}

	boat2Node, _ := rbScene.SetGeometry("boat-2", mustCuboid(t, 1.5, 0.7, 0.23))
	_ = rbScene.SetTransform(boat2Node, nt3dmath.Translation(nt3dmath.Vec3{Y: 5.0}))
	boat2Bind, _, _ := rbSpace.BindBox(boat2Node, ntbox3d.Dynamic, boatDef, nt3dmath.Vec3{X: 0.75, Y: 0.35, Z: 0.115})
	_ = boat2Bind.AttachBuoyantHull(hull, &sabotageBodySurface{victim: boat2Bind.Body()})

	if err := rbSpace.Step(); !errors.Is(err, box3d.ErrInvalidBody) {
		t.Fatalf("expected Phase 3b ErrInvalidBody on sabotaged boat2, got %v", err)
	}
	if awake, _ := boat1Bind.Body().IsAwake(); awake {
		t.Fatalf("rolled-back Phase 3b Step left previously sleeping boat1 awake")
	}
	_ = rbSpace.Unbind(boat2Node)
	if err := rbSpace.Step(); err != nil {
		t.Fatalf("retry Step after unbinding sabotaged boat2: %v", err)
	}
	gotVel, _ := boat1Bind.Body().LinearVelocity()
	if math.Abs(float64(gotVel.Z-wantVel.Z)) > 1e-4 {
		t.Fatalf("Phase 3b rollback failed (water force double-applied on retry): got vel.Z=%.6f, want %.6f",
			gotVel.Z, wantVel.Z)
	}
}
