package ntbox3d_test

import (
	"errors"
	"fmt"
	"math"
	"runtime"
	"strings"
	"testing"

	box3d "nimbleterminal.dev/box3d-go"
	"nimbleterminal.dev/nt3d"
	nt3dmath "nimbleterminal.dev/nt3d/math"
	nt3dwater "nimbleterminal.dev/nt3d/water"
	"nimbleterminal.dev/ntbox3d"
)

func newZeroGravitySpace(t *testing.T) (*nt3d.Scene, *ntbox3d.Space) {
	t.Helper()
	scene := nt3d.NewScene()
	cfg := ntbox3d.DefaultConfig()
	cfg.Gravity = nt3dmath.Vec3{}
	space, err := ntbox3d.NewSpace(scene, cfg)
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	t.Cleanup(func() { _ = space.Close() })
	return scene, space
}

func undampedBodyDef() box3d.BodyDef {
	def := box3d.DefaultBodyDef()
	def.LinearDamping = 0
	def.AngularDamping = 0
	return def
}

func bindUndampedBox(t *testing.T, space *ntbox3d.Space, node nt3d.NodeID, mode ntbox3d.Mode) *ntbox3d.Binding {
	t.Helper()
	b, err := space.BindWithDef(node, mode, undampedBodyDef())
	if err != nil {
		t.Fatalf("BindWithDef(%d): %v", node, err)
	}
	if _, err := b.Body().CreateBoxShape(box3d.DefaultShapeDef(), box3d.NewBox(0.25, 0.25, 0.25)); err != nil {
		t.Fatalf("CreateBoxShape(%d): %v", node, err)
	}
	return b
}

func yawOf(q box3d.Quat) float64 {
	fwd := q.RotateVector(box3d.Vec3{X: 1})
	return math.Atan2(float64(fwd.Y), float64(fwd.X))
}

// A Kinematic node rotated far below Box3D's sleep threshold must still be tracked:
// no change, however small, may be dropped and never made up.
func TestSlowKinematicRotationIsTracked(t *testing.T) {
	scene, space := newZeroGravitySpace(t)
	node, err := scene.SetGeometry("slow-spinner", mustCuboid(t, 2, 2, 0.4))
	if err != nil {
		t.Fatalf("SetGeometry: %v", err)
	}
	bind := bindUndampedBox(t, space, node, ntbox3d.Kinematic)

	for range 120 { // let the untouched body settle to sleep first
		if err := space.Step(); err != nil {
			t.Fatalf("Step(idle): %v", err)
		}
	}

	const rate = 5e-5 // rad/s
	dt := float64(space.TimeStep())
	const steps = 6000
	for step := 1; step <= steps; step++ {
		if err := scene.SetTransform(node, nt3dmath.RotationZ(rate*dt*float64(step))); err != nil {
			t.Fatalf("SetTransform: %v", err)
		}
		if err := space.Step(); err != nil {
			t.Fatalf("Step(%d): %v", step, err)
		}
	}
	want := rate * dt * steps
	xf, err := bind.Body().Transform()
	if err != nil {
		t.Fatalf("Transform: %v", err)
	}
	if got := yawOf(xf.Q); math.Abs(got-want) > 0.1*want {
		t.Fatalf("slow kinematic rotation swallowed: body yaw %.6f rad, scene yaw %.6f rad", got, want)
	}
}

// InterpolateScene must never change a Kinematic node, so a caller that reads the node and
// writes back a relative change moves the platform at the same speed at every render phase.
func TestInterpolateSceneLeavesKinematicNodesAuthoritative(t *testing.T) {
	for _, alpha := range []float32{0, 0.25, 0.5, 1} {
		scene, space := newZeroGravitySpace(t)
		node, err := scene.SetGeometry("rmw-platform", mustCuboid(t, 2, 2, 0.4))
		if err != nil {
			t.Fatalf("SetGeometry: %v", err)
		}
		bind := bindUndampedBox(t, space, node, ntbox3d.Kinematic)

		dt := float64(space.TimeStep())
		delta := float32(0.02 * dt)
		const steps = 600
		for step := range steps {
			snap, _ := scene.Node(node)
			local := snap.Local
			local[12] += delta
			if err := scene.SetTransform(node, local); err != nil {
				t.Fatalf("SetTransform: %v", err)
			}
			if err := space.Step(); err != nil {
				t.Fatalf("Step(%d): %v", step, err)
			}
			if err := space.InterpolateScene(alpha); err != nil {
				t.Fatalf("InterpolateScene(%g): %v", alpha, err)
			}
			after, _ := scene.Node(node)
			if after.Local != local {
				t.Fatalf("alpha %g step %d: InterpolateScene rewrote a Kinematic node: %v -> %v", alpha, step, local[12], after.Local[12])
			}
		}
		want := float64(delta) * steps
		xf, _ := bind.Body().Transform()
		if math.Abs(float64(xf.P.X)-want) > 0.02*want {
			t.Fatalf("alpha %g: kinematic body X = %.5f, want %.5f", alpha, xf.P.X, want)
		}
		// A blended pose stays available without touching the Scene.
		if _, err := ntbox3d.InterpolateTransform(bind.PreviousTransform(), bind.CurrentTransform(), 0.5); err != nil {
			t.Fatalf("InterpolateTransform: %v", err)
		}
	}
}

// Reparenting a Static-bound node (with a Dynamic child) under a deep moving Dynamic
// ancestor must still write the ancestor before the child.
func TestDepthOrderSurvivesReparentOfStaticBoundAncestor(t *testing.T) {
	scene, space := newZeroGravitySpace(t)
	cube := mustCuboid(t, 0.5, 0.5, 0.5)

	// Bind the child first so bind order disagrees with hierarchy order.
	staticNode, _ := scene.SetGeometry("static-mid", cube)
	childNode, _ := scene.SetGeometry("dyn-child", cube)
	if err := scene.Reparent(childNode, staticNode); err != nil {
		t.Fatalf("Reparent(child): %v", err)
	}
	_ = scene.SetTransform(childNode, nt3dmath.Translation(nt3dmath.Vec3{Y: 5}))
	child := bindUndampedBox(t, space, childNode, ntbox3d.Dynamic)
	bindUndampedBox(t, space, staticNode, ntbox3d.Static)

	parent := nt3d.Root
	for _, name := range []string{"g1", "g2", "g3", "g4"} {
		g, err := scene.Add(parent, name)
		if err != nil {
			t.Fatalf("Add(%s): %v", name, err)
		}
		parent = g
	}
	moverNode, _ := scene.SetGeometry("deep-mover", cube)
	if err := scene.Reparent(moverNode, parent); err != nil {
		t.Fatalf("Reparent(mover): %v", err)
	}
	_ = scene.SetTransform(moverNode, nt3dmath.Translation(nt3dmath.Vec3{Y: -5}))
	mover := bindUndampedBox(t, space, moverNode, ntbox3d.Dynamic)
	_ = mover.Body().SetLinearVelocity(box3d.Vec3{X: 6})

	if err := space.Step(); err != nil {
		t.Fatalf("Step(before reparent): %v", err)
	}
	if err := scene.Reparent(staticNode, moverNode); err != nil {
		t.Fatalf("Reparent(static under mover): %v", err)
	}
	for step := range 30 {
		if err := space.Step(); err != nil {
			t.Fatalf("Step(%d): %v", step, err)
		}
		world, _ := scene.NodeWorldPosition(childNode)
		body := child.CurrentTransform()
		if math.Abs(world[0]-float64(body.P.X)) > 1e-4 {
			t.Fatalf("step %d: child written before its moving ancestor: scene X %.5f, body X %.5f", step, world[0], body.P.X)
		}
	}
}

// Once Box3D has stepped, Tick() advances with it even when a Scene write-back is rejected,
// and the failure of one binding does not stop the others from being written.
func TestLateStepErrorStillAdvancesTickAndOtherBindings(t *testing.T) {
	scene, space := newZeroGravitySpace(t)
	cube := mustCuboid(t, 0.5, 0.5, 0.5)

	// Two nested groups whose combined scale (set after binding) is invertible in float64,
	// so Step's pre-validation passes, but makes the node's float32 local transform
	// unrepresentable, so the Scene rejects the write-back after Box3D has stepped.
	g1, _ := scene.Add(nt3d.Root, "tiny-1")
	g2, _ := scene.Add(g1, "tiny-2")
	badNode, _ := scene.SetGeometry("overflowing", cube)
	if err := scene.Reparent(badNode, g2); err != nil {
		t.Fatalf("Reparent: %v", err)
	}
	_ = scene.SetTransform(badNode, nt3dmath.Translation(nt3dmath.Vec3{X: 100}))
	bindUndampedBox(t, space, badNode, ntbox3d.Dynamic)
	tiny := nt3dmath.Scaling(nt3dmath.Vec3{X: 1e-19, Y: 1e-19, Z: 1e-19})
	if err := scene.SetTransform(g1, tiny); err != nil {
		t.Fatalf("SetTransform(g1): %v", err)
	}
	if err := scene.SetTransform(g2, tiny); err != nil {
		t.Fatalf("SetTransform(g2): %v", err)
	}

	goodNode, _ := scene.SetGeometry("healthy", cube)
	_ = scene.SetTransform(goodNode, nt3dmath.Translation(nt3dmath.Vec3{Y: 20}))
	good := bindUndampedBox(t, space, goodNode, ntbox3d.Dynamic)
	_ = good.Body().SetLinearVelocity(box3d.Vec3{X: 6})

	for step := 1; step <= 3; step++ {
		err := space.Step()
		if err == nil {
			t.Fatal("Step succeeded; the Scene accepted an unrepresentable local transform")
		}
		if !strings.Contains(err.Error(), "node") {
			t.Fatalf("late Step error does not name the node: %v", err)
		}
		if got := space.Tick(); got != uint64(step) {
			t.Fatalf("after %d stepped worlds Tick() = %d", step, got)
		}
		world, _ := scene.NodeWorldPosition(goodNode)
		body := good.CurrentTransform()
		if body.P.X <= 0 || math.Abs(world[0]-float64(body.P.X)) > 1e-4 {
			t.Fatalf("step %d: healthy binding not written after another binding failed: scene X %.5f, body X %.5f", step, world[0], body.P.X)
		}
	}
}

// A world at rest must not dirty the Scene every Step, while a resting child of a moving
// parent must still receive a fresh local transform.
func TestIdleBodiesDoNotDirtySceneButNestedRestingChildrenStaySynced(t *testing.T) {
	scene, space := newZeroGravitySpace(t)
	cube := mustCuboid(t, 0.5, 0.5, 0.5)

	restNode, _ := scene.SetGeometry("resting", cube)
	bindUndampedBox(t, space, restNode, ntbox3d.Dynamic)
	if err := space.Step(); err != nil {
		t.Fatalf("Step(warm-up): %v", err)
	}
	rev := scene.Revision()
	for step := range 10 {
		if err := space.Step(); err != nil {
			t.Fatalf("Step(%d): %v", step, err)
		}
		if err := space.InterpolateScene(0.5); err != nil {
			t.Fatalf("InterpolateScene(%d): %v", step, err)
		}
	}
	if got := scene.Revision(); got != rev {
		t.Fatalf("idle world advanced Scene.Revision() by %d over 10 Steps", got-rev)
	}

	// Child bound first, at rest in world space, under a parent that moves.
	parentNode, _ := scene.SetGeometry("moving-parent", cube)
	_ = scene.SetTransform(parentNode, nt3dmath.Translation(nt3dmath.Vec3{Y: 10}))
	childNode, _ := scene.SetGeometry("resting-child", cube)
	if err := scene.Reparent(childNode, parentNode); err != nil {
		t.Fatalf("Reparent: %v", err)
	}
	_ = scene.SetTransform(childNode, nt3dmath.Translation(nt3dmath.Vec3{Z: 5}))
	child := bindUndampedBox(t, space, childNode, ntbox3d.Dynamic)
	parent := bindUndampedBox(t, space, parentNode, ntbox3d.Dynamic)
	_ = parent.Body().SetLinearVelocity(box3d.Vec3{X: 6})

	for step := range 30 {
		if err := space.Step(); err != nil {
			t.Fatalf("Step(nested %d): %v", step, err)
		}
		world, _ := scene.NodeWorldPosition(childNode)
		body := child.CurrentTransform()
		if math.Abs(world[0]-float64(body.P.X)) > 1e-4 {
			t.Fatalf("step %d: resting child drifted with its parent: scene X %.5f, body X %.5f", step, world[0], body.P.X)
		}
		if err := space.InterpolateScene(0.5); err != nil {
			t.Fatalf("InterpolateScene(nested %d): %v", step, err)
		}
		world, _ = scene.NodeWorldPosition(childNode)
		if math.Abs(world[0]-float64(body.P.X)) > 1e-4 {
			t.Fatalf("step %d: resting child drifted with its interpolated parent: scene X %.5f, body X %.5f", step, world[0], body.P.X)
		}
	}
}

// A Teleport whose Scene write is rejected must leave the body where it was.
func TestTeleportRejectedBySceneLeavesBodyUntouched(t *testing.T) {
	scene, space := newZeroGravitySpace(t)
	g1, _ := scene.Add(nt3d.Root, "t1")
	g2, _ := scene.Add(g1, "t2")
	node, _ := scene.SetGeometry("teleported", mustCuboid(t, 0.5, 0.5, 0.5))
	if err := scene.Reparent(node, g2); err != nil {
		t.Fatalf("Reparent: %v", err)
	}
	bind := bindUndampedBox(t, space, node, ntbox3d.Dynamic)
	// Scale the parents after binding so the node's float32 local becomes unrepresentable.
	tiny := nt3dmath.Scaling(nt3dmath.Vec3{X: 1e-19, Y: 1e-19, Z: 1e-19})
	if err := scene.SetTransform(g1, tiny); err != nil {
		t.Fatalf("SetTransform(g1): %v", err)
	}
	if err := scene.SetTransform(g2, tiny); err != nil {
		t.Fatalf("SetTransform(g2): %v", err)
	}
	before, _ := bind.Body().Transform()
	beforeNode, _ := scene.Node(node)

	target := box3d.Transform{P: box3d.Pos{X: 9e4, Y: 9e4, Z: 9e4}, Q: box3d.IdentityQuat()}
	if err := bind.Teleport(target); err == nil {
		t.Fatal("Teleport succeeded; the Scene accepted an unrepresentable local transform")
	}
	after, _ := bind.Body().Transform()
	if after != before {
		t.Fatalf("rejected Teleport moved the body: %v -> %v", before.P, after.P)
	}
	if bind.CurrentTransform().P != before.P {
		t.Fatalf("rejected Teleport changed CurrentTransform: %v", bind.CurrentTransform().P)
	}
	if afterNode, _ := scene.Node(node); afterNode.Local != beforeNode.Local {
		t.Fatalf("rejected Teleport changed the Scene node")
	}
}

func TestExternallyDestroyedBodyIsReportedWithNodeAndUnbindsCleanly(t *testing.T) {
	scene, space := newZeroGravitySpace(t)
	node, _ := scene.SetGeometry("destroyed", mustCuboid(t, 0.5, 0.5, 0.5))
	bind := bindUndampedBox(t, space, node, ntbox3d.Dynamic)
	if err := bind.Body().Destroy(); err != nil {
		t.Fatalf("Destroy: %v", err)
	}
	err := space.Step()
	if !errors.Is(err, box3d.ErrInvalidBody) {
		t.Fatalf("Step: got %v, want ErrInvalidBody", err)
	}
	if err == box3d.ErrInvalidBody || !strings.Contains(err.Error(), "node") {
		t.Fatalf("Step error does not identify the node: %v", err)
	}
	if err := space.Unbind(node); err != nil {
		t.Fatalf("Unbind of an externally destroyed body: %v", err)
	}
	if err := space.Step(); err != nil {
		t.Fatalf("Step after Unbind: %v", err)
	}
}

func TestZeroAxisQuatHelpersShareErrInvalidConfig(t *testing.T) {
	_, err := ntbox3d.AxisAlignedQuat(nt3dmath.Vec3{}, nt3dmath.Vec3{Z: 1})
	if !errors.Is(err, ntbox3d.ErrInvalidConfig) || !errors.Is(err, box3d.ErrInvalidRotation) {
		t.Fatalf("AxisAlignedQuat(zero): got %v, want ErrInvalidConfig wrapping ErrInvalidRotation", err)
	}
	if _, err := ntbox3d.WheelFrameQuat(nt3dmath.Vec3{}, nt3dmath.Vec3{Z: 1}); !errors.Is(err, ntbox3d.ErrInvalidConfig) {
		t.Fatalf("WheelFrameQuat(zero): got %v, want ErrInvalidConfig", err)
	}
}

func TestCharacterMoverOwnsItsNodeAndSurvivesRejectedWrites(t *testing.T) {
	scene, space := newZeroGravitySpace(t)
	node, _ := scene.SetGeometry("avatar", mustCuboid(t, 0.5, 0.5, 1.5))
	_ = scene.SetTransform(node, nt3dmath.Translation(nt3dmath.Vec3{Z: 0.8}))

	mcfg := ntbox3d.DefaultMoverConfig()
	mover, err := ntbox3d.NewCharacterMover(space, node, mcfg)
	if err != nil {
		t.Fatalf("NewCharacterMover: %v", err)
	}
	if _, err := ntbox3d.NewCharacterMover(space, node, mcfg); !errors.Is(err, ntbox3d.ErrNodeAlreadyBound) {
		t.Fatalf("second mover on one node: got %v, want ErrNodeAlreadyBound", err)
	}
	if _, err := space.Bind(node, ntbox3d.Dynamic); !errors.Is(err, ntbox3d.ErrNodeAlreadyBound) {
		t.Fatalf("Bind on a mover-driven node: got %v, want ErrNodeAlreadyBound", err)
	}
	if _, _, err := space.BindBox(node, ntbox3d.Dynamic, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 0.2, Y: 0.2, Z: 0.2}); !errors.Is(err, ntbox3d.ErrNodeAlreadyBound) {
		t.Fatalf("BindBox on a mover-driven node: got %v, want ErrNodeAlreadyBound", err)
	}

	// A write rejected by the Scene (the node is gone) must leave the mover where it was.
	if err := scene.Remove(node); err != nil {
		t.Fatalf("Remove: %v", err)
	}
	before := mover.PositionD()
	if err := mover.Teleport(nt3dmath.Vec3d{X: 50, Y: 50, Z: 50}, 1); err == nil {
		t.Fatal("Teleport on a removed node succeeded")
	}
	if got := mover.PositionD(); got != before {
		t.Fatalf("rejected Teleport moved the mover: %v -> %v", before, got)
	}
	mover.SetVelocity(nt3dmath.Vec3{Z: 3})
	if err := mover.Move(nt3dmath.Vec3{X: 4}, 0, 1.0/60); err == nil {
		t.Fatal("Move on a removed node succeeded")
	}
	if got := mover.PositionD(); got != before {
		t.Fatalf("rejected Move moved the mover: %v -> %v", before, got)
	}

	// Close releases the node for reuse and is idempotent.
	mover.Close()
	mover.Close()
	if err := mover.Move(nt3dmath.Vec3{}, 0, 1.0/60); !errors.Is(err, ntbox3d.ErrClosed) {
		t.Fatalf("Move after Close: got %v, want ErrClosed", err)
	}
	node2, _ := scene.SetGeometry("avatar-2", mustCuboid(t, 0.5, 0.5, 1.5))
	m2, err := ntbox3d.NewCharacterMover(space, node2, mcfg)
	if err != nil {
		t.Fatalf("NewCharacterMover(node2): %v", err)
	}
	m2.Close()
	if _, err := space.Bind(node2, ntbox3d.Dynamic); err != nil {
		t.Fatalf("Bind after mover Close: %v", err)
	}
}

func TestExternalSceneMutationZeroAllocsOnNestedBindings(t *testing.T) {
	scene, space := newZeroGravitySpace(t)
	cube := mustCuboid(t, 0.6, 0.6, 0.6)

	// External unrelated scene node mutated between every Step and InterpolateScene call,
	// forcing Space down the extMutated (Scene.Revision() != lastOwnSceneRev) code path.
	marker, err := scene.SetGeometry("hud-marker", cube)
	if err != nil {
		t.Fatalf("SetGeometry(marker): %v", err)
	}

	// Also attach a CharacterMover whose node owns child visual meshes so Move/Interpolate
	// exercise writeNodeWorldPose on a parent node with non-empty Children.
	avatar, _ := scene.SetGeometry("mover-parent", cube)
	visor, _ := scene.SetGeometry("mover-visor", cube)
	if err := scene.Reparent(visor, avatar); err != nil {
		t.Fatalf("Reparent(visor): %v", err)
	}
	mover, err := ntbox3d.NewCharacterMover(space, avatar, ntbox3d.DefaultMoverConfig())
	if err != nil {
		t.Fatalf("NewCharacterMover: %v", err)
	}

	// Build 120 nested bindings (60 parent/child pairs, children bound BEFORE parents,
	// with half placed under unbound intermediate Scene groups).
	const pairs = 60
	var lastLeaf nt3d.NodeID
	for i := range pairs {
		rootAnchor := nt3d.Root
		if i%2 == 1 {
			gOuter, _ := scene.Add(nt3d.Root, fmt.Sprintf("grp-outer-%d", i))
			gInner, _ := scene.Add(gOuter, fmt.Sprintf("grp-inner-%d", i))
			rootAnchor = gInner
		}
		pNode, _ := scene.SetGeometry(fmt.Sprintf("ext-parent-%d", i), cube)
		if rootAnchor != nt3d.Root {
			_ = scene.Reparent(pNode, rootAnchor)
		}
		_ = scene.SetTransform(pNode, nt3dmath.Translation(nt3dmath.Vec3{Y: float32(i) * 3.0}))

		cNode, _ := scene.SetGeometry(fmt.Sprintf("ext-child-%d", i), cube)
		_ = scene.Reparent(cNode, pNode)
		_ = scene.SetTransform(cNode, nt3dmath.Translation(nt3dmath.Vec3{Z: 2.0}))
		leafMesh, _ := scene.SetGeometry(fmt.Sprintf("ext-leaf-%d", i), cube)
		_ = scene.Reparent(leafMesh, cNode)
		lastLeaf = leafMesh

		cb := bindUndampedBox(t, space, cNode, ntbox3d.Dynamic)
		pb := bindUndampedBox(t, space, pNode, ntbox3d.Dynamic)
		_ = pb.Body().SetLinearVelocity(box3d.Vec3{X: 2.0})
		_ = cb.Body().SetLinearVelocity(box3d.Vec3{X: 2.0})
	}

	// Warm up internal scratch caches across one mutated cycle.
	dt := space.TimeStep()
	_ = scene.SetTransform(marker, nt3dmath.Translation(nt3dmath.Vec3{X: 1}))
	if err := mover.Move(nt3dmath.Vec3{X: 1.0}, 0, dt); err != nil {
		t.Fatalf("warm mover.Move: %v", err)
	}
	if err := space.Step(); err != nil {
		t.Fatalf("warm Step: %v", err)
	}
	if err := space.InterpolateScene(0.5); err != nil {
		t.Fatalf("warm InterpolateScene: %v", err)
	}

	stepNum := float32(1)
	allocs := testing.AllocsPerRun(20, func() {
		stepNum++
		_ = scene.SetTransform(marker, nt3dmath.Translation(nt3dmath.Vec3{X: stepNum * 0.01}))
		if err := space.Step(); err != nil {
			t.Fatalf("Step: %v", err)
		}
		_ = scene.SetTransform(marker, nt3dmath.Translation(nt3dmath.Vec3{Y: stepNum * 0.01}))
		if err := space.InterpolateScene(0.5); err != nil {
			t.Fatalf("InterpolateScene: %v", err)
		}
		if err := mover.Interpolate(0.5); err != nil {
			t.Fatalf("mover.Interpolate: %v", err)
		}
		if _, ok := space.BindingForAncestor(lastLeaf); !ok {
			t.Fatalf("BindingForAncestor failed")
		}
	})
	if !raceEnabled && runtime.GOOS != "js" && allocs != 0 {
		t.Fatalf("external Scene mutations caused %.1f heap allocations/step across %d nested bindings, want 0",
			allocs, pairs*2)
	}

	// Also verify zero allocations when external code mutates Scene topology (Reparent) every step.
	hudGroup, err := scene.Add(nt3d.Root, "hud-reparent-group")
	if err != nil {
		t.Fatalf("Add(hudGroup): %v", err)
	}
	toggle := false
	topoAllocs := testing.AllocsPerRun(20, func() {
		toggle = !toggle
		if toggle {
			_ = scene.Reparent(marker, hudGroup)
		} else {
			_ = scene.Reparent(marker, nt3d.Root)
		}
		if err := space.Step(); err != nil {
			t.Fatalf("Step(topo): %v", err)
		}
		if err := space.InterpolateScene(0.5); err != nil {
			t.Fatalf("InterpolateScene(topo): %v", err)
		}
	})
	if !raceEnabled && runtime.GOOS != "js" && topoAllocs != 0 {
		t.Fatalf("external Scene topology mutations caused %.1f heap allocations/step, want 0", topoAllocs)
	}
}

func TestWaterRollbackPreservesSleepingMultiBodyIsland(t *testing.T) {
	flatWater, err := nt3dwater.NewWaveSurface(nil, 9.81)
	if err != nil {
		t.Fatalf("NewWaveSurface: %v", err)
	}
	hull := newTestHull80kg(t)
	boatDef := box3d.DefaultShapeDef()
	boatDef.Density = float32(80.0 / (1.5 * 0.7 * 0.23))

	// Reference world without sabotaged body: two touching boats wake and rise one step together.
	refScene := nt3d.NewScene()
	refSpace, _ := ntbox3d.NewSpace(refScene, ntbox3d.DefaultConfig())
	defer refSpace.Close()
	rA, _ := refScene.SetGeometry("ref-a", mustCuboid(t, 1.5, 0.7, 0.23))
	rB, _ := refScene.SetGeometry("ref-b", mustCuboid(t, 1.5, 0.7, 0.23))
	_ = refScene.SetTransform(rB, nt3dmath.Translation(nt3dmath.Vec3{Z: 0.23}))
	rbA, _, _ := refSpace.BindBox(rA, ntbox3d.Dynamic, boatDef, nt3dmath.Vec3{X: 0.75, Y: 0.35, Z: 0.115})
	rbB, _, _ := refSpace.BindBox(rB, ntbox3d.Dynamic, boatDef, nt3dmath.Vec3{X: 0.75, Y: 0.35, Z: 0.115})
	_, _ = refSpace.ConnectDistance(rA, rB, nt3dmath.Vec3{}, nt3dmath.Vec3{Z: 0.23}, nil)
	_ = rbA.AttachBuoyantHull(hull, flatWater)
	_ = rbB.AttachBuoyantHull(hull, flatWater)
	if err := refSpace.Step(); err != nil {
		t.Fatalf("refSpace.Step: %v", err)
	}
	wantVelA, _ := rbA.Body().LinearVelocity()
	wantVelB, _ := rbB.Body().LinearVelocity()

	// Rollback world: two joint-coupled boats share ONE sleeping island before sabotaged boat C fails Phase 3b.
	scene := nt3d.NewScene()
	space, _ := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	defer space.Close()
	nA, _ := scene.SetGeometry("island-a", mustCuboid(t, 1.5, 0.7, 0.23))
	nB, _ := scene.SetGeometry("island-b", mustCuboid(t, 1.5, 0.7, 0.23))
	_ = scene.SetTransform(nB, nt3dmath.Translation(nt3dmath.Vec3{Z: 0.23}))
	bA, _, _ := space.BindBox(nA, ntbox3d.Dynamic, boatDef, nt3dmath.Vec3{X: 0.75, Y: 0.35, Z: 0.115})
	bB, _, _ := space.BindBox(nB, ntbox3d.Dynamic, boatDef, nt3dmath.Vec3{X: 0.75, Y: 0.35, Z: 0.115})
	_, _ = space.ConnectDistance(nA, nB, nt3dmath.Vec3{}, nt3dmath.Vec3{Z: 0.23}, nil)
	_ = bA.AttachBuoyantHull(hull, flatWater)
	_ = bB.AttachBuoyantHull(hull, flatWater)

	// Also include a sleeping Kinematic platform whose Scene pose moved on the failed tick.
	kNode, _ := scene.SetGeometry("kin-plat", mustCuboid(t, 2, 2, 0.4))
	_ = scene.SetTransform(kNode, nt3dmath.Translation(nt3dmath.Vec3{Y: -8}))
	kBind, _, _ := space.BindBox(kNode, ntbox3d.Kinematic, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 1, Y: 1, Z: 0.2})

	_ = bA.Body().SetAwake(false)
	_ = bB.Body().SetAwake(false)
	_ = kBind.Body().SetAwake(false)

	nC, _ := scene.SetGeometry("sabotage-c", mustCuboid(t, 1.5, 0.7, 0.23))
	_ = scene.SetTransform(nC, nt3dmath.Translation(nt3dmath.Vec3{Y: 8}))
	bC, _, _ := space.BindBox(nC, ntbox3d.Dynamic, boatDef, nt3dmath.Vec3{X: 0.75, Y: 0.35, Z: 0.115})
	_ = bC.AttachBuoyantHull(hull, &sabotageBodySurface{victim: bC.Body()})

	_ = scene.SetTransform(kNode, nt3dmath.Translation(nt3dmath.Vec3{X: 1.5, Y: -8}))
	if err := space.Step(); !errors.Is(err, box3d.ErrInvalidBody) {
		t.Fatalf("expected ErrInvalidBody on sabotaged boat C, got %v", err)
	}
	if awakeA, _ := bA.Body().IsAwake(); awakeA {
		t.Fatalf("rolled-back Step left island boat A awake")
	}
	if awakeB, _ := bB.Body().IsAwake(); awakeB {
		t.Fatalf("rolled-back Step left island boat B awake")
	}
	if awakeK, _ := kBind.Body().IsAwake(); awakeK {
		t.Fatalf("rolled-back Step left sleeping Kinematic platform awake")
	}

	// After unbinding sabotaged boat C, retrying Step must match reference single-step velocities
	// on BOTH coupled boats (proving forces were undone before re-sleeping the shared island).
	_ = space.Unbind(nC)
	if err := space.Step(); err != nil {
		t.Fatalf("retry Step: %v", err)
	}
	gotVelA, _ := bA.Body().LinearVelocity()
	gotVelB, _ := bB.Body().LinearVelocity()
	if math.Abs(float64(gotVelA.Z-wantVelA.Z)) > 1e-4 || math.Abs(float64(gotVelB.Z-wantVelB.Z)) > 1e-4 {
		t.Fatalf("multi-body island water rollback left residual force: got (%.6f, %.6f), want (%.6f, %.6f)",
			gotVelA.Z, gotVelB.Z, wantVelA.Z, wantVelB.Z)
	}
}

func BenchmarkNestedBindingsExternalSceneMutation(b *testing.B) {
	cube, err := nt3d.BuildCuboid(nt3d.Cuboid{Size: nt3dmath.Vec3{X: 0.6, Y: 0.6, Z: 0.6}})
	if err != nil {
		b.Fatalf("BuildCuboid: %v", err)
	}
	for _, total := range []int{500, 2000, 8000} {
		for _, mutateExternal := range []bool{false, true} {
			b.Run(fmt.Sprintf("bindings=%d/extMutate=%v", total, mutateExternal), func(b *testing.B) {
				scene := nt3d.NewScene()
				cfg := ntbox3d.DefaultConfig()
				cfg.Gravity = nt3dmath.Vec3{}
				space, err := ntbox3d.NewSpace(scene, cfg)
				if err != nil {
					b.Fatalf("NewSpace: %v", err)
				}
				defer space.Close()

				marker, _ := scene.SetGeometry("bench-marker", cube)
				pairs := total / 2
				def := undampedBodyDef()
				sdef := box3d.DefaultShapeDef()
				boxShape := box3d.NewBox(0.25, 0.25, 0.25)
				for i := range pairs {
					pNode, _ := scene.SetGeometry(fmt.Sprintf("bp-%d", i), cube)
					_ = scene.SetTransform(pNode, nt3dmath.Translation(nt3dmath.Vec3{Y: float32(i) * 4.0}))
					cNode, _ := scene.SetGeometry(fmt.Sprintf("bc-%d", i), cube)
					_ = scene.Reparent(cNode, pNode)
					_ = scene.SetTransform(cNode, nt3dmath.Translation(nt3dmath.Vec3{Z: 2.0}))

					cb, _ := space.BindWithDef(cNode, ntbox3d.Dynamic, def)
					_, _ = cb.Body().CreateBoxShape(sdef, boxShape)
					pb, _ := space.BindWithDef(pNode, ntbox3d.Dynamic, def)
					_, _ = pb.Body().CreateBoxShape(sdef, boxShape)
					_ = pb.Body().SetLinearVelocity(box3d.Vec3{X: 1.0})
					_ = cb.Body().SetLinearVelocity(box3d.Vec3{X: 1.0})
				}
				_ = space.Step()
				b.ReportAllocs()
				step := float32(0)
				for b.Loop() {
					if mutateExternal {
						step++
						_ = scene.SetTransform(marker, nt3dmath.Translation(nt3dmath.Vec3{X: step * 0.001}))
					}
					if err := space.Step(); err != nil {
						b.Fatalf("Step: %v", err)
					}
				}
			})
		}
	}
}
