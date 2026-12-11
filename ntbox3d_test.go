package ntbox3d_test

import (
	"errors"
	"math"
	"runtime"
	"testing"

	box3d "nimbleterminal.dev/box3d-go"
	"nimbleterminal.dev/nt3d"
	nt3dmath "nimbleterminal.dev/nt3d/math"
	nt3dwater "nimbleterminal.dev/nt3d/water"
	"nimbleterminal.dev/ntbox3d"
)

type failingSurface struct{}

func (failingSurface) AtWorld(_, _, _ float64) (nt3dwater.WaveSample, error) {
	return nt3dwater.WaveSample{}, errors.New("synthetic surface failure")
}

func mustCuboid(t *testing.T, sx, sy, sz float32) nt3d.Geometry {
	t.Helper()
	g, err := nt3d.BuildCuboid(nt3d.Cuboid{Size: nt3dmath.Vec3{X: sx, Y: sy, Z: sz}})
	if err != nil {
		t.Fatalf("BuildCuboid(%g,%g,%g): %v", sx, sy, sz, err)
	}
	return g
}

func newTestHull80kg(t *testing.T) *nt3dwater.BuoyantHull {
	t.Helper()
	// Matches nt3d's reference 1.5 x 0.7 x 0.23 m, 80 kg 4-probe water craft.
	probeOffsets := []nt3dmath.Vec3{
		{X: 0.55, Y: 0.24, Z: 0},
		{X: 0.55, Y: -0.24, Z: 0},
		{X: -0.55, Y: 0.24, Z: 0},
		{X: -0.55, Y: -0.24, Z: 0},
	}
	cfg := nt3dwater.BuoyantHullConfig{
		Density:            1000,
		Gravity:            9.81,
		DragArea:           nt3dmath.Vec3{X: 0.10, Y: 0.35, Z: 1.05},
		DragCoefficient:    nt3dmath.Vec3{X: 0.55, Y: 1.20, Z: 1.20},
		LinearDrag:         nt3dmath.Vec3{X: 20, Y: 120, Z: 3500},
		PlaningCoefficient: 0.35,
		PlaningSpeed:       2.0,
	}
	cellVol := float32(1.5 * 0.7 * 0.23 / 4.0)
	for _, p := range probeOffsets {
		cfg.Points = append(cfg.Points, nt3dwater.BuoyancyPoint{
			Position:    p,
			Volume:      cellVol,
			Height:      0.23,
			PlaningArea: 0.20,
		})
	}
	hull, err := nt3dwater.NewBuoyantHull(cfg)
	if err != nil {
		t.Fatalf("NewBuoyantHull: %v", err)
	}
	return hull
}

func TestDynamicFallingBoxPreservesScaleHierarchyAndOrigin(t *testing.T) {
	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer func() {
		if err := space.Close(); err != nil {
			t.Fatalf("Close: %v", err)
		}
	}()

	// Static ground slab: top surface at Z = 0 (center at Z = -0.5, half-extent Z = 0.5).
	groundNode, err := scene.SetGeometry("ground", mustCuboid(t, 20, 20, 1))
	if err != nil {
		t.Fatalf("SetGeometry(ground): %v", err)
	}
	if err := scene.SetTransform(groundNode, nt3dmath.Translation(nt3dmath.Vec3{Z: -0.5})); err != nil {
		t.Fatalf("SetTransform(ground): %v", err)
	}
	if _, _, err := space.BindBox(groundNode, ntbox3d.Static, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 10, Y: 10, Z: 0.5}); err != nil {
		t.Fatalf("BindBox(ground): %v", err)
	}

	// Place the dynamic node under a translated + rotated parent group AND give the child
	// a float64 NodeOrigin + non-uniform visual scale (2.0, 1.5, 0.5) on a 1x1x1 unit cube.
	// Physical dimensions in world space are 2.0 x 1.5 x 0.5 m (half-extents 1.0, 0.75, 0.25),
	// so resting center Z on the Z=0 ground plane must be +0.25 m.
	group, err := scene.Add(nt3d.Root, "rig")
	if err != nil {
		t.Fatalf("scene.Add(rig): %v", err)
	}
	groupTransform := nt3dmath.Translation(nt3dmath.Vec3{X: 3, Y: -2, Z: 1}).Mul(nt3dmath.RotationZ(0.6))
	if err := scene.SetTransform(group, groupTransform); err != nil {
		t.Fatalf("SetTransform(group): %v", err)
	}

	boxNode, err := scene.SetGeometry("crate", mustCuboid(t, 1, 1, 1))
	if err != nil {
		t.Fatalf("SetGeometry(crate): %v", err)
	}
	if err := scene.Reparent(boxNode, group); err != nil {
		t.Fatalf("Reparent(crate): %v", err)
	}
	if err := scene.SetNodeOrigin(boxNode, [3]float64{1.25, -0.75, 0.5}); err != nil {
		t.Fatalf("SetNodeOrigin(crate): %v", err)
	}

	wantScale := nt3dmath.Vec3{X: 2.0, Y: 1.5, Z: 0.5}
	localStart := nt3dmath.TRS(nt3dmath.Vec3{X: 0, Y: 0, Z: 3.0}, nt3dmath.QuatIdentity(), wantScale)
	if err := scene.SetTransform(boxNode, localStart); err != nil {
		t.Fatalf("SetTransform(crate): %v", err)
	}

	binding, _, err := space.BindBox(boxNode, ntbox3d.Dynamic, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 1.0, Y: 0.75, Z: 0.25})
	if err != nil {
		t.Fatalf("BindBox(crate): %v", err)
	}

	for range 240 {
		if err := space.Step(); err != nil {
			t.Fatalf("Step: %v", err)
		}
	}
	if space.Tick() != 240 {
		t.Fatalf("Tick: got %d, want 240", space.Tick())
	}

	world64, ok := scene.NodeWorldTransform(boxNode)
	if !ok {
		t.Fatalf("NodeWorldTransform(crate) missing")
	}
	xf, gotScale, err := ntbox3d.DecomposeMat4(world64.Mat4())
	if err != nil {
		t.Fatalf("DecomposeMat4(crate world): %v", err)
	}
	if math.Abs(float64(xf.P.Z)-0.25) > 0.01 {
		t.Fatalf("resting world Z: got %f, want ~0.25", xf.P.Z)
	}
	if math.Abs(float64(gotScale.X-wantScale.X)) > 1e-3 ||
		math.Abs(float64(gotScale.Y-wantScale.Y)) > 1e-3 ||
		math.Abs(float64(gotScale.Z-wantScale.Z)) > 1e-3 {
		t.Fatalf("visual scale drifted: got %+v, want %+v", gotScale, wantScale)
	}
	if math.Abs(float64(binding.CurrentTransform().P.Z)-0.25) > 0.01 {
		t.Fatalf("binding.CurrentTransform().P.Z: got %f, want ~0.25", binding.CurrentTransform().P.Z)
	}

	// Verify nt3d.Scene can build a valid render StillFrame after synced steps.
	frame, err := scene.StillFrame(nt3d.DefaultCamera(), 320, 200)
	if err != nil {
		t.Fatalf("StillFrame: %v", err)
	}
	if len(frame.Draws) < 2 {
		t.Fatalf("expected >= 2 draw calls in StillFrame, got %d", len(frame.Draws))
	}
}

func TestKinematicPlatformCarriesDynamicRiderWithInterpolation(t *testing.T) {
	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer space.Close()

	// Kinematic platform centered at Z = 0, top surface at Z = +0.25.
	platNode, err := scene.SetGeometry("platform", mustCuboid(t, 4, 4, 0.5))
	if err != nil {
		t.Fatalf("SetGeometry(platform): %v", err)
	}
	platDef := box3d.DefaultShapeDef()
	platDef.Friction = 0.9
	if _, _, err := space.BindBox(platNode, ntbox3d.Kinematic, platDef, nt3dmath.Vec3{X: 2, Y: 2, Z: 0.25}); err != nil {
		t.Fatalf("BindBox(platform): %v", err)
	}

	// Dynamic rider resting on top of the platform at Z = 0.25 + 0.25 = 0.50.
	riderNode, err := scene.SetGeometry("rider", mustCuboid(t, 0.5, 0.5, 0.5))
	if err != nil {
		t.Fatalf("SetGeometry(rider): %v", err)
	}
	if err := scene.SetTransform(riderNode, nt3dmath.Translation(nt3dmath.Vec3{Z: 0.5})); err != nil {
		t.Fatalf("SetTransform(rider): %v", err)
	}
	riderDef := box3d.DefaultShapeDef()
	riderDef.Friction = 0.9
	if _, _, err := space.BindBox(riderNode, ntbox3d.Dynamic, riderDef, nt3dmath.Vec3{X: 0.25, Y: 0.25, Z: 0.25}); err != nil {
		t.Fatalf("BindBox(rider): %v", err)
	}

	// Let rider settle onto platform for 30 ticks.
	for range 30 {
		if err := space.Step(); err != nil {
			t.Fatalf("settle Step: %v", err)
		}
	}

	// Move platform smoothly to (X = 1.8, Z = 1.2) over 90 ticks (1.5 s), calling
	// InterpolateScene(0.35) after every tick to verify render interpolation never
	// interferes with kinematic target tracking.
	const moveTicks = 90
	for i := 1; i <= moveTicks; i++ {
		u := float32(i) / float32(moveTicks)
		// Smoothstep velocity profile so rider isn't launched off at stop.
		s := u * u * (3 - 2*u)
		target := nt3dmath.Translation(nt3dmath.Vec3{X: 1.8 * s, Y: 0, Z: 1.2 * s})
		if err := scene.SetTransform(platNode, target); err != nil {
			t.Fatalf("SetTransform(platform tick %d): %v", i, err)
		}
		if err := space.Step(); err != nil {
			t.Fatalf("move Step(%d): %v", i, err)
		}
		if err := space.InterpolateScene(0.35); err != nil {
			t.Fatalf("InterpolateScene(0.35): %v", err)
		}
	}

	// Now STOP calling scene.SetTransform(platNode, ...) for 30 more ticks right after
	// InterpolateScene(0.35)! The platform must remain at (1.8, 0, 1.2) instead of
	// snapping back to the alpha=0.35 interpolated pose.
	for range 30 {
		if err := space.Step(); err != nil {
			t.Fatalf("hold Step: %v", err)
		}
	}

	platPos, _ := scene.NodeWorldPosition(platNode)
	if math.Abs(platPos[0]-1.8) > 1e-3 || math.Abs(platPos[2]-1.2) > 1e-3 {
		t.Fatalf("platform drifted after stop: got (%.4f, %.4f, %.4f), want (1.8, 0, 1.2)", platPos[0], platPos[1], platPos[2])
	}

	riderPos, _ := scene.NodeWorldPosition(riderNode)
	if riderPos[0] < 1.3 || math.Abs(riderPos[2]-1.70) > 0.03 {
		t.Fatalf("rider was not carried to elevated platform: got (%.4f, %.4f, %.4f), want X>1.3, Z≈1.70", riderPos[0], riderPos[1], riderPos[2])
	}
}

func TestInterpolateSceneAndTeleport(t *testing.T) {
	scene := nt3d.NewScene()
	cfg := ntbox3d.DefaultConfig()
	cfg.Gravity = nt3dmath.Vec3{} // zero gravity for exact constant-velocity check
	space, err := ntbox3d.NewSpace(scene, cfg)
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer space.Close()

	node, err := scene.SetGeometry("spinner", mustCuboid(t, 1, 1, 1))
	if err != nil {
		t.Fatalf("SetGeometry: %v", err)
	}
	def := box3d.DefaultBodyDef()
	def.LinearVelocity = box3d.Vec3{X: 60, Y: -30, Z: 12}      // 1.0, -0.5, 0.2 m per 1/60s tick
	def.AngularVelocity = box3d.Vec3{Z: float32(math.Pi) * 15} // pi/4 rad (45 deg) per 1/60s tick
	binding, err := space.BindWithDef(node, ntbox3d.Dynamic, def)
	if err != nil {
		t.Fatalf("BindWithDef: %v", err)
	}
	if _, err := binding.Body().CreateBoxShape(box3d.DefaultShapeDef(), box3d.NewCube(0.5)); err != nil {
		t.Fatalf("CreateBoxShape: %v", err)
	}

	if err := space.Step(); err != nil {
		t.Fatalf("Step: %v", err)
	}

	prev := binding.PreviousTransform()
	curr := binding.CurrentTransform()

	// alpha = 0 reproduces prev in Scene without altering Box3D body pose.
	if err := space.InterpolateScene(0); err != nil {
		t.Fatalf("InterpolateScene(0): %v", err)
	}
	pos0, _ := scene.NodeWorldPosition(node)
	if math.Abs(pos0[0]-float64(prev.P.X)) > 1e-4 || math.Abs(pos0[1]-float64(prev.P.Y)) > 1e-4 {
		t.Fatalf("alpha=0 pos mismatch: got %v, want %+v", pos0, prev.P)
	}

	// alpha = 0.5 produces midpoint position and 45-degree Slerp orientation.
	if err := space.InterpolateScene(0.5); err != nil {
		t.Fatalf("InterpolateScene(0.5): %v", err)
	}
	snapHalf, _ := scene.Node(node)
	xfHalf, _, err := ntbox3d.DecomposeMat4(snapHalf.World)
	if err != nil {
		t.Fatalf("DecomposeMat4(alpha=0.5): %v", err)
	}
	wantMidX := 0.5 * float64(prev.P.X+curr.P.X)
	if math.Abs(float64(xfHalf.P.X)-wantMidX) > 1e-3 {
		t.Fatalf("alpha=0.5 midpoint X: got %f, want %f", xfHalf.P.X, wantMidX)
	}
	// Halfway between 0 and ~45 deg around Z is ~22.5 deg (half-angle pi/16),
	// matching Slerp(prev.Q, curr.Q, 0.5).
	wantMidQ := ntbox3d.ToNTQuat(prev.Q).Slerp(ntbox3d.ToNTQuat(curr.Q), 0.5)
	dotMid := math.Abs(float64(xfHalf.Q.X*wantMidQ.X + xfHalf.Q.Y*wantMidQ.Y + xfHalf.Q.Z*wantMidQ.Z + xfHalf.Q.W*wantMidQ.W))
	if dotMid < 0.9999 {
		t.Fatalf("alpha=0.5 Slerp mismatch: got %+v, want %+v (|dot|=%f)", xfHalf.Q, wantMidQ, dotMid)
	}
	if math.Abs(math.Abs(float64(xfHalf.Q.Z))-math.Sin(math.Pi/16)) > 0.01 {
		t.Fatalf("alpha=0.5 Slerp Q.Z: got %f, want ±%.4f", xfHalf.Q.Z, math.Sin(math.Pi/16))
	}

	// Underlying Box3D body must still be at curr, untouched by InterpolateScene.
	bodyXF, err := binding.Body().Transform()
	if err != nil {
		t.Fatalf("Body.Transform: %v", err)
	}
	if bodyXF != curr {
		t.Fatalf("InterpolateScene mutated Box3D body: got %+v, want %+v", bodyXF, curr)
	}

	// Teleport resets both prev and curr so InterpolateScene(0.5) stays at destination.
	destRot, err := box3d.QuatFromAxisAngle(box3d.Vec3{Y: 1}, 0.5)
	if err != nil {
		t.Fatalf("QuatFromAxisAngle: %v", err)
	}
	dest := box3d.Transform{P: box3d.Pos{X: -10, Y: 20, Z: 5}, Q: destRot}
	if err := binding.Teleport(dest); err != nil {
		t.Fatalf("Teleport: %v", err)
	}
	if err := space.InterpolateScene(0.5); err != nil {
		t.Fatalf("InterpolateScene(0.5) after Teleport: %v", err)
	}
	posTeleport, _ := scene.NodeWorldPosition(node)
	if math.Abs(posTeleport[0]-(-10)) > 1e-4 || math.Abs(posTeleport[1]-20) > 1e-4 || math.Abs(posTeleport[2]-5) > 1e-4 {
		t.Fatalf("unexpected streak after Teleport: got %v, want (-10, 20, 5)", posTeleport)
	}
}

func TestBuoyantHullArchimedesEquilibriumAndOffsetCoM(t *testing.T) {
	flatWater, err := nt3dwater.NewWaveSurface(nil, 9.81)
	if err != nil {
		t.Fatalf("NewWaveSurface(flat): %v", err)
	}
	hull := newTestHull80kg(t)

	// Exact analytical Archimedes equilibrium CoM height for the 80 kg, 1.5 x 0.7 x 0.23 m
	// 4-probe craft on 1000 kg/m^3 water:
	//   z = 0.23 * (0.5 - 80 / (1000 * 1.5 * 0.7 * 0.23)) ≈ +0.03880952 m.
	const (
		hullMass       = 80.0
		hullVol        = 1.5 * 0.7 * 0.23
		wantRestCoMZ   = 0.23 * (0.5 - hullMass/(1000.0*hullVol))
		wantRestForceZ = hullMass * 9.81
	)

	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer space.Close()
	space.SetWaterSurface(flatWater)

	// Craft 1: centered collision shape dropped from Z = +0.40 m.
	craftNode, err := scene.SetGeometry("craft-centered", mustCuboid(t, 1.5, 0.7, 0.23))
	if err != nil {
		t.Fatalf("SetGeometry(craft-centered): %v", err)
	}
	if err := scene.SetTransform(craftNode, nt3dmath.Translation(nt3dmath.Vec3{Z: 0.40})); err != nil {
		t.Fatalf("SetTransform(craft-centered): %v", err)
	}

	sdef := box3d.DefaultShapeDef()
	sdef.Density = float32(hullMass / hullVol)
	craft1, _, err := space.BindBox(craftNode, ntbox3d.Dynamic, sdef, nt3dmath.Vec3{X: 0.75, Y: 0.35, Z: 0.115})
	if err != nil {
		t.Fatalf("BindBox(craft-centered): %v", err)
	}
	if err := craft1.AttachBuoyantHull(hull, nil); err != nil {
		t.Fatalf("AttachBuoyantHull(craft1): %v", err)
	}

	// Craft 2: shape shifted by local Center = (0, 0, +0.25) relative to body origin
	// (placed away at Y = 5 m so the two hulls don't touch). WorldCenterOfMass().Z must
	// still settle to wantRestCoMZ, which places body origin at wantRestCoMZ - 0.25.
	offsetNode, err := scene.SetGeometry("craft-offset", mustCuboid(t, 1.5, 0.7, 0.23))
	if err != nil {
		t.Fatalf("SetGeometry(craft-offset): %v", err)
	}
	if err := scene.SetTransform(offsetNode, nt3dmath.Translation(nt3dmath.Vec3{Y: 5.0, Z: 0.15})); err != nil {
		t.Fatalf("SetTransform(craft-offset): %v", err)
	}
	craft2, err := space.Bind(offsetNode, ntbox3d.Dynamic)
	if err != nil {
		t.Fatalf("Bind(craft-offset): %v", err)
	}
	offsetBox := box3d.NewBox(0.75, 0.35, 0.115)
	offsetBox.Center = box3d.Vec3{Z: 0.25}
	if _, err := craft2.Body().CreateBoxShape(sdef, offsetBox); err != nil {
		t.Fatalf("CreateBoxShape(offset): %v", err)
	}
	if err := craft2.AttachBuoyantHull(hull, nil); err != nil {
		t.Fatalf("AttachBuoyantHull(craft2): %v", err)
	}

	for range 360 {
		if err := space.Step(); err != nil {
			t.Fatalf("Step: %v", err)
		}
	}

	pos1, _ := scene.NodeWorldPosition(craftNode)
	if math.Abs(pos1[2]-wantRestCoMZ) > 0.002 {
		t.Fatalf("centered craft equilibrium Z: got %.6f, want %.6f", pos1[2], wantRestCoMZ)
	}
	loads1 := craft1.LastWaterForces()
	if loads1.WetPoints != 4 {
		t.Fatalf("WetPoints: got %d, want 4", loads1.WetPoints)
	}
	if math.Abs(float64(loads1.Force.Z)-wantRestForceZ) > 2.0 {
		t.Fatalf("equilibrium upward buoyancy Force.Z: got %.2f N, want %.2f N", loads1.Force.Z, wantRestForceZ)
	}

	com2, err := craft2.Body().WorldCenterOfMass()
	if err != nil {
		t.Fatalf("craft2.WorldCenterOfMass: %v", err)
	}
	if math.Abs(float64(com2.Z)-wantRestCoMZ) > 0.002 {
		t.Fatalf("offset-shape craft CoM equilibrium Z: got %.6f, want %.6f", com2.Z, wantRestCoMZ)
	}
	pos2, _ := scene.NodeWorldPosition(offsetNode)
	if math.Abs(pos2[2]-(wantRestCoMZ-0.25)) > 0.002 {
		t.Fatalf("offset-shape craft body origin Z: got %.6f, want %.6f", pos2[2], wantRestCoMZ-0.25)
	}
}

func TestBuoyantHullGerstnerWavesAndDockCollision(t *testing.T) {
	waves, err := nt3dwater.NewWaveSurface([]nt3dwater.GerstnerWave{
		{Direction: nt3dmath.Vec3{X: 1, Y: 0.3}, Wavelength: 4.5, Amplitude: 0.20},
		{Direction: nt3dmath.Vec3{X: -0.3, Y: 1}, Wavelength: 2.7, Amplitude: 0.09, Phase: 1.1},
		{Direction: nt3dmath.Vec3{X: 0.7, Y: -1}, Wavelength: 1.4, Amplitude: 0.035, Phase: 2.4},
	}, 9.81)
	if err != nil {
		t.Fatalf("NewWaveSurface: %v", err)
	}
	hull := newTestHull80kg(t)

	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer space.Close()
	space.SetWaterSurface(waves)

	// Static wooden dock wall spanning X = [3.0, 4.0], Y = [-3, 3], Z = [-1.5, 1.5].
	dockNode, err := scene.SetGeometry("dock", mustCuboid(t, 1.0, 6.0, 3.0))
	if err != nil {
		t.Fatalf("SetGeometry(dock): %v", err)
	}
	if err := scene.SetTransform(dockNode, nt3dmath.Translation(nt3dmath.Vec3{X: 3.5})); err != nil {
		t.Fatalf("SetTransform(dock): %v", err)
	}
	dockShape := box3d.DefaultShapeDef()
	dockShape.Restitution = 0.35
	dockShape.Friction = 0.4
	if _, _, err := space.BindBox(dockNode, ntbox3d.Static, dockShape, nt3dmath.Vec3{X: 0.5, Y: 3.0, Z: 1.5}); err != nil {
		t.Fatalf("BindBox(dock): %v", err)
	}

	// Dynamic boat starting at X = 0 moving +X toward the dock on active Gerstner waves.
	boatNode, err := scene.SetGeometry("boat", mustCuboid(t, 1.5, 0.7, 0.23))
	if err != nil {
		t.Fatalf("SetGeometry(boat): %v", err)
	}
	if err := scene.SetTransform(boatNode, nt3dmath.Translation(nt3dmath.Vec3{Z: 0.15})); err != nil {
		t.Fatalf("SetTransform(boat): %v", err)
	}
	boatShape := box3d.DefaultShapeDef()
	boatShape.Density = float32(80.0 / (1.5 * 0.7 * 0.23))
	boatShape.Restitution = 0.35
	boat, _, err := space.BindBox(boatNode, ntbox3d.Dynamic, boatShape, nt3dmath.Vec3{X: 0.75, Y: 0.35, Z: 0.115})
	if err != nil {
		t.Fatalf("BindBox(boat): %v", err)
	}
	if err := boat.AttachBuoyantHull(hull, nil); err != nil {
		t.Fatalf("AttachBuoyantHull: %v", err)
	}

	maxX := -1e9
	sawWet := false
	sawWaveTilt := false
	sawRebound := false

	for tick := range 240 {
		// Apply forward jet thrust for the first 120 ticks to drive into the dock at X = 3.0.
		if tick < 120 {
			if err := boat.Body().ApplyForceToCenter(box3d.Vec3{X: 280}, true); err != nil {
				t.Fatalf("ApplyForceToCenter: %v", err)
			}
		}
		if err := space.Step(); err != nil {
			t.Fatalf("Step(%d): %v", tick, err)
		}

		xf := boat.CurrentTransform()
		if float64(xf.P.X) > maxX {
			maxX = float64(xf.P.X)
		}
		// Dock face is at X = 3.0 and boat half-length is 0.75, so boat center X must
		// be stopped by Box3D contact near X <= 2.26 m without penetrating into X = 3.5.
		if xf.P.X > 2.35 {
			t.Fatalf("boat penetrated static dock at tick %d: P.X = %.4f", tick, xf.P.X)
		}
		if boat.LastWaterForces().WetPoints > 0 {
			sawWet = true
		}
		if math.Abs(float64(xf.Q.X)) > 0.01 || math.Abs(float64(xf.Q.Y)) > 0.01 {
			sawWaveTilt = true
		}
		linVel, err := boat.Body().LinearVelocity()
		if err != nil {
			t.Fatalf("LinearVelocity: %v", err)
		}
		if maxX > 2.15 && linVel.X < -0.05 {
			sawRebound = true
		}
	}

	if !sawWet {
		t.Fatalf("expected positive WetPoints on Gerstner wave surface")
	}
	if !sawWaveTilt {
		t.Fatalf("expected non-zero pitch/roll response to 3D Gerstner waves")
	}
	if maxX < 2.15 {
		t.Fatalf("boat never reached dock: maxX = %.4f", maxX)
	}
	if !sawRebound {
		t.Fatalf("expected physical rebound velocity off static dock")
	}
}

func TestValidationLifecycleAndZeroSteadyStateAllocs(t *testing.T) {
	if _, err := ntbox3d.NewSpace(nil, ntbox3d.DefaultConfig()); !errors.Is(err, ntbox3d.ErrNilScene) {
		t.Fatalf("NewSpace(nil): got %v, want ErrNilScene", err)
	}

	scene := nt3d.NewScene()
	if _, err := ntbox3d.NewSpace(scene, ntbox3d.Config{}); !errors.Is(err, box3d.ErrUninitializedDef) {
		t.Fatalf("NewSpace(uninitialized Config): got %v, want ErrUninitializedDef", err)
	}

	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}

	if _, err := space.Bind(nt3d.Root, ntbox3d.Static); !errors.Is(err, ntbox3d.ErrRootNode) {
		t.Fatalf("Bind(Root): got %v, want ErrRootNode", err)
	}
	if _, err := space.Bind(nt3d.NodeID(999999), ntbox3d.Dynamic); !errors.Is(err, ntbox3d.ErrUnknownNode) {
		t.Fatalf("Bind(unknown): got %v, want ErrUnknownNode", err)
	}
	if _, err := space.Bind(nt3d.NodeID(999999), ntbox3d.Mode(42)); !errors.Is(err, ntbox3d.ErrInvalidMode) {
		t.Fatalf("Bind(bad mode): got %v, want ErrInvalidMode", err)
	}

	// Sheared matrix must be rejected by DecomposeMat4 and Bind.
	sheared := nt3dmath.Identity()
	sheared[4] = 0.5 // X-shear along Y
	if _, _, err := ntbox3d.DecomposeMat4(sheared); !errors.Is(err, ntbox3d.ErrNonRigidTransform) {
		t.Fatalf("DecomposeMat4(sheared): got %v, want ErrNonRigidTransform", err)
	}
	reflected := nt3dmath.Scaling(nt3dmath.Vec3{X: -1, Y: 1, Z: 1})
	if _, _, err := ntbox3d.DecomposeMat4(reflected); !errors.Is(err, ntbox3d.ErrNonRigidTransform) {
		t.Fatalf("DecomposeMat4(reflected): got %v, want ErrNonRigidTransform", err)
	}
	nanMat := nt3dmath.Identity()
	nanMat[12] = float32(math.NaN())
	if _, _, err := ntbox3d.DecomposeMat4(nanMat); !errors.Is(err, box3d.ErrNonFinite) {
		t.Fatalf("DecomposeMat4(NaN): got %v, want ErrNonFinite", err)
	}

	shearNode, err := scene.Add(nt3d.Root, "sheared-node")
	if err != nil {
		t.Fatalf("scene.Add: %v", err)
	}
	if err := scene.SetTransform(shearNode, sheared); err != nil {
		t.Fatalf("SetTransform(sheared): %v", err)
	}
	if _, err := space.Bind(shearNode, ntbox3d.Dynamic); !errors.Is(err, ntbox3d.ErrNonRigidTransform) {
		t.Fatalf("Bind(sheared node): got %v, want ErrNonRigidTransform", err)
	}

	// Valid nodes for duplicate-bind, water error checks, unbind, and alloc test.
	staticNode, err := scene.SetGeometry("floor", mustCuboid(t, 10, 10, 1))
	if err != nil {
		t.Fatalf("SetGeometry(floor): %v", err)
	}
	if err := scene.SetTransform(staticNode, nt3dmath.Translation(nt3dmath.Vec3{Z: -0.5})); err != nil {
		t.Fatalf("SetTransform(floor): %v", err)
	}
	staticBind, _, err := space.BindBox(staticNode, ntbox3d.Static, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 5, Y: 5, Z: 0.5})
	if err != nil {
		t.Fatalf("BindBox(floor): %v", err)
	}
	if _, err := space.Bind(staticNode, ntbox3d.Static); !errors.Is(err, ntbox3d.ErrNodeAlreadyBound) {
		t.Fatalf("duplicate Bind: got %v, want ErrNodeAlreadyBound", err)
	}
	if err := staticBind.AttachBuoyantHull(newTestHull80kg(t), nil); !errors.Is(err, ntbox3d.ErrNotDynamic) {
		t.Fatalf("AttachBuoyantHull on Static: got %v, want ErrNotDynamic", err)
	}

	dynNode, err := scene.SetGeometry("ball", mustCuboid(t, 1, 1, 1))
	if err != nil {
		t.Fatalf("SetGeometry(ball): %v", err)
	}
	if err := scene.SetTransform(dynNode, nt3dmath.Translation(nt3dmath.Vec3{Z: 2})); err != nil {
		t.Fatalf("SetTransform(ball): %v", err)
	}
	dynBind, _, err := space.BindSphere(dynNode, ntbox3d.Dynamic, box3d.DefaultShapeDef(), 0.5)
	if err != nil {
		t.Fatalf("BindSphere(ball): %v", err)
	}
	if err := dynBind.AttachBuoyantHull(nil, nil); !errors.Is(err, ntbox3d.ErrNilHull) {
		t.Fatalf("AttachBuoyantHull(nil): got %v, want ErrNilHull", err)
	}

	// Attaching a hull with neither per-binding nor Space water surface must fail cleanly on Step.
	if err := dynBind.AttachBuoyantHull(newTestHull80kg(t), nil); err != nil {
		t.Fatalf("AttachBuoyantHull: %v", err)
	}
	if err := space.Step(); !errors.Is(err, ntbox3d.ErrNilSurface) {
		t.Fatalf("Step without water surface: got %v, want ErrNilSurface", err)
	}
	dynBind.DetachBuoyantHull()

	// Invalid interpolation alpha checks.
	if err := space.InterpolateScene(-0.1); !errors.Is(err, ntbox3d.ErrInvalidAlpha) {
		t.Fatalf("InterpolateScene(-0.1): got %v, want ErrInvalidAlpha", err)
	}
	if err := space.InterpolateScene(1.1); !errors.Is(err, ntbox3d.ErrInvalidAlpha) {
		t.Fatalf("InterpolateScene(1.1): got %v, want ErrInvalidAlpha", err)
	}
	if err := space.InterpolateScene(float32(math.NaN())); !errors.Is(err, box3d.ErrNonFinite) {
		t.Fatalf("InterpolateScene(NaN): got %v, want ErrNonFinite", err)
	}

	// Steady-state Space.Step() should perform zero heap allocations when not running under -race.
	if err := space.Step(); err != nil {
		t.Fatalf("warm-up Step: %v", err)
	}
	allocs := testing.AllocsPerRun(20, func() {
		if err := space.Step(); err != nil {
			t.Fatalf("Step in alloc check: %v", err)
		}
	})
	if !raceEnabled {
		maxAllocs := 0.0
		if runtime.GOOS == "js" {
			// syscall/js vararg bridge calls box up to 4 JS arguments per Step on js/wasm.
			maxAllocs = 8.0
		}
		if allocs > maxAllocs {
			t.Fatalf("expected <= %.0f steady-state heap allocations per Space.Step() on %s, got %.1f",
				maxAllocs, runtime.GOOS, allocs)
		}
	}

	// Verify atomic failure on Step: if a second buoyant binding fails Surface evaluation,
	// neither Tick nor an earlier binding's PreviousTransform / force accumulator is mutated.
	flatWater, err := nt3dwater.NewWaveSurface(nil, 9.81)
	if err != nil {
		t.Fatalf("NewWaveSurface: %v", err)
	}
	hull := newTestHull80kg(t)
	if err := dynBind.AttachBuoyantHull(hull, flatWater); err != nil {
		t.Fatalf("AttachBuoyantHull(good): %v", err)
	}
	badNode, err := scene.SetGeometry("bad-boat", mustCuboid(t, 1, 1, 1))
	if err != nil {
		t.Fatalf("SetGeometry(bad-boat): %v", err)
	}
	badBind, _, err := space.BindBox(badNode, ntbox3d.Dynamic, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 0.5, Y: 0.5, Z: 0.5})
	if err != nil {
		t.Fatalf("BindBox(bad-boat): %v", err)
	}
	if err := badBind.AttachBuoyantHull(hull, failingSurface{}); err != nil {
		t.Fatalf("AttachBuoyantHull(failing): %v", err)
	}
	prevBefore := dynBind.PreviousTransform()
	tickBefore := space.Tick()
	if err := space.Step(); err == nil {
		t.Fatalf("expected error from failingSurface on Step")
	}
	if space.Tick() != tickBefore {
		t.Fatalf("Tick advanced on failed Step: got %d, want %d", space.Tick(), tickBefore)
	}
	if dynBind.PreviousTransform() != prevBefore {
		t.Fatalf("PreviousTransform mutated on failed Step: got %+v, want %+v", dynBind.PreviousTransform(), prevBefore)
	}
	dynBind.DetachBuoyantHull()
	if err := space.Unbind(badNode); err != nil {
		t.Fatalf("Unbind(badNode): %v", err)
	}

	// Unbind removes binding and destroys body; second Unbind returns ErrNodeNotBound.
	if err := space.Unbind(dynNode); err != nil {
		t.Fatalf("Unbind: %v", err)
	}
	if dynBind.IsValid() {
		t.Fatalf("expected unbound Binding.IsValid() == false")
	}
	if err := space.Unbind(dynNode); !errors.Is(err, ntbox3d.ErrNodeNotBound) {
		t.Fatalf("second Unbind: got %v, want ErrNodeNotBound", err)
	}

	// Close is idempotent, and post-Close operations return ErrClosed.
	if err := space.Close(); err != nil {
		t.Fatalf("first Close: %v", err)
	}
	if err := space.Close(); err != nil {
		t.Fatalf("second Close: %v", err)
	}
	if err := space.Step(); !errors.Is(err, ntbox3d.ErrClosed) {
		t.Fatalf("Step after Close: got %v, want ErrClosed", err)
	}
}
