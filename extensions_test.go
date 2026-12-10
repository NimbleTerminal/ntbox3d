package ntbox3d_test

import (
	"errors"
	"math"
	"testing"

	box3d "nimbleterminal.dev/box3d-go"
	"nimbleterminal.dev/nt3d"
	nt3dmath "nimbleterminal.dev/nt3d/math"
	"nimbleterminal.dev/ntbox3d"
)

func TestSpaceLookupsSetModeRaycastAndExplode(t *testing.T) {
	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer space.Close()

	ground, err := scene.SetGeometry("arena-floor", mustCuboid(t, 30, 30, 1))
	if err != nil {
		t.Fatalf("SetGeometry(floor): %v", err)
	}
	_ = scene.SetTransform(ground, nt3dmath.Translation(nt3dmath.Vec3{Z: -0.5}))

	floorShapeDef := box3d.DefaultShapeDef()
	floorShapeDef.UserMaterialID = 42
	floorBind, floorShape, err := space.BindBox(ground, ntbox3d.Static, floorShapeDef, nt3dmath.Vec3{X: 15, Y: 15, Z: 0.5})
	if err != nil {
		t.Fatalf("BindBox(floor): %v", err)
	}

	// Bound parent node with a child visual mesh to test BindingForAncestor.
	crateRoot, err := scene.Add(nt3d.Root, "cargo-crate")
	if err != nil {
		t.Fatalf("scene.Add(cargo-crate): %v", err)
	}
	_ = scene.SetTransform(crateRoot, nt3dmath.Translation(nt3dmath.Vec3{X: 2.0, Y: 0, Z: 0.5}))
	crateVisual, err := scene.SetGeometry("cargo-crate-lid", mustCuboid(t, 1, 1, 0.2))
	if err != nil {
		t.Fatalf("SetGeometry(lid): %v", err)
	}
	_ = scene.Reparent(crateVisual, crateRoot)

	crateBind, crateShape, err := space.BindBox(crateRoot, ntbox3d.Dynamic, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 0.5, Y: 0.5, Z: 0.5})
	if err != nil {
		t.Fatalf("BindBox(crate): %v", err)
	}

	// Verify automatic Body.Name, Body.UserData, and O(1) Body/Shape/Ancestor lookups.
	if name, err := crateBind.Body().Name(); err != nil || name != "cargo-crate" {
		t.Fatalf("Body.Name: got (%q, %v), want %q", name, err, "cargo-crate")
	}
	if ud, err := crateBind.Body().UserData(); err != nil || ud != crateBind {
		t.Fatalf("Body.UserData: got (%v, %v), want crateBind", ud, err)
	}
	if got, ok := space.BindingForBody(crateBind.Body()); !ok || got != crateBind {
		t.Fatalf("BindingForBody failed: got (%v, %v)", got, ok)
	}
	if got, ok := space.BindingForShape(floorShape); !ok || got != floorBind {
		t.Fatalf("BindingForShape(floor) failed: got (%v, %v)", got, ok)
	}
	if got, ok := space.BindingForShape(crateShape); !ok || got != crateBind {
		t.Fatalf("BindingForShape(crate) failed: got (%v, %v)", got, ok)
	}
	if got, ok := space.BindingForAncestor(crateVisual); !ok || got != crateBind {
		t.Fatalf("BindingForAncestor(child visual) failed: got (%v, %v)", got, ok)
	}
	if len(space.Bindings()) != 2 {
		t.Fatalf("Space.Bindings len: got %d, want 2", len(space.Bindings()))
	}

	// RaycastClosest should resolve both the hit Binding/Node and UserMaterialID.
	hit, err := space.RaycastClosest(nt3dmath.Vec3{X: -3, Y: 0, Z: 4}, nt3dmath.Vec3{Z: -10}, box3d.DefaultQueryFilter())
	if err != nil || !hit.Hit {
		t.Fatalf("RaycastClosest(floor): hit=%+v err=%v", hit, err)
	}
	if hit.Binding != floorBind || hit.Node != ground || hit.UserMaterialID != 42 {
		t.Fatalf("RaycastClosest metadata mismatch: %+v", hit)
	}

	// SetMode transitions: Dynamic -> Static freezes body in mid-air; back to Dynamic resumes falling.
	if err := crateBind.Teleport(box3d.Transform{P: box3d.Pos{X: 2.0, Z: 3.0}, Q: box3d.IdentityQuat()}); err != nil {
		t.Fatalf("Teleport: %v", err)
	}
	if err := crateBind.SetMode(ntbox3d.Static); err != nil {
		t.Fatalf("SetMode(Static): %v", err)
	}
	for range 15 {
		if err := space.Step(); err != nil {
			t.Fatalf("Step(while Static): %v", err)
		}
	}
	posStatic, _ := scene.NodeWorldPosition(crateRoot)
	if math.Abs(posStatic[2]-3.0) > 1e-4 {
		t.Fatalf("Static crate moved during Step: got Z=%.4f, want 3.0", posStatic[2])
	}

	if err := crateBind.SetMode(ntbox3d.Dynamic); err != nil {
		t.Fatalf("SetMode(Dynamic): %v", err)
	}
	for range 90 {
		if err := space.Step(); err != nil {
			t.Fatalf("Step(resumed Dynamic): %v", err)
		}
	}
	posLanded, _ := scene.NodeWorldPosition(crateRoot)
	if math.Abs(posLanded[2]-0.5) > 0.03 {
		t.Fatalf("resumed Dynamic crate resting Z: got %.4f, want ~0.50", posLanded[2])
	}

	// Static-only Mesh body must reject SetMode(Dynamic) with box3d.ErrStaticBodyRequired.
	meshNode, _ := scene.SetGeometry("static-mesh", mustCuboid(t, 2, 2, 0.5))
	_ = scene.SetTransform(meshNode, nt3dmath.Translation(nt3dmath.Vec3{X: -8, Z: 0.25}))
	meshBind, _, err := space.BindGeometryMesh(meshNode, box3d.DefaultShapeDef(), mustCuboid(t, 2, 2, 0.5))
	if err != nil {
		t.Fatalf("BindGeometryMesh: %v", err)
	}
	if err := meshBind.SetMode(ntbox3d.Dynamic); !errors.Is(err, box3d.ErrStaticBodyRequired) {
		t.Fatalf("SetMode(Dynamic) on Mesh body: got %v, want ErrStaticBodyRequired", err)
	}

	// Space.Explode at origin should blast the crate at X=+2 further along +X.
	if err := space.Explode(nt3dmath.Vec3{X: 0, Y: 0, Z: 0.4}, 6.0, 2500.0); err != nil {
		t.Fatalf("Explode: %v", err)
	}
	for range 20 {
		if err := space.Step(); err != nil {
			t.Fatalf("Step(after Explode): %v", err)
		}
	}
	posBlasted, _ := scene.NodeWorldPosition(crateRoot)
	if posBlasted[0] <= 2.2 {
		t.Fatalf("expected Explode to push crate past X=2.2, got X=%.4f", posBlasted[0])
	}
}

func TestWorldSpaceJointHelpers(t *testing.T) {
	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer space.Close()

	floor, _ := scene.SetGeometry("floor", mustCuboid(t, 60, 30, 1))
	_ = scene.SetTransform(floor, nt3dmath.Translation(nt3dmath.Vec3{Z: -0.5}))
	floorDef := box3d.DefaultShapeDef()
	floorDef.Friction = 1.2
	if _, _, err := space.BindBox(floor, ntbox3d.Static, floorDef, nt3dmath.Vec3{X: 30, Y: 15, Z: 0.5}); err != nil {
		t.Fatalf("BindBox(floor): %v", err)
	}

	sdef := box3d.DefaultShapeDef()
	sdef.Density = 120

	// 1. Motorized RevoluteJoint arm rotating around world +Y.
	arm, _ := scene.SetGeometry("rotor-arm", mustCuboid(t, 2.0, 0.3, 0.3))
	_ = scene.SetTransform(arm, nt3dmath.Translation(nt3dmath.Vec3{X: -12, Z: 3.5}))
	if _, _, err := space.BindBox(arm, ntbox3d.Dynamic, sdef, nt3dmath.Vec3{X: 1.0, Y: 0.15, Z: 0.15}); err != nil {
		t.Fatalf("BindBox(arm): %v", err)
	}
	revJoint, err := space.ConnectRevolute(floor, arm, nt3dmath.Vec3{X: -12, Z: 3.5}, nt3dmath.Vec3{Y: 1}, func(def *box3d.RevoluteJointDef) {
		def.EnableMotor = true
		def.MotorSpeed = 3.0
		def.MaxMotorTorque = 2000
	})
	if err != nil {
		t.Fatalf("ConnectRevolute: %v", err)
	}

	// 2. PrismaticJoint with Dynamic passed FIRST and Static passed SECOND (testing OrderStaticFirst!).
	slider, _ := scene.SetGeometry("slider", mustCuboid(t, 0.8, 0.8, 0.8))
	_ = scene.SetTransform(slider, nt3dmath.Translation(nt3dmath.Vec3{X: -6, Z: 2.5}))
	if _, _, err := space.BindBox(slider, ntbox3d.Dynamic, sdef, nt3dmath.Vec3{X: 0.4, Y: 0.4, Z: 0.4}); err != nil {
		t.Fatalf("BindBox(slider): %v", err)
	}
	prisJoint, err := space.ConnectPrismatic(slider, floor, nt3dmath.Vec3{X: -6, Z: 2.5}, nt3dmath.Vec3{X: 1}, func(def *box3d.PrismaticJointDef) {
		def.EnableMotor = true
		def.MotorSpeed = 2.0
		def.MaxMotorForce = 1500
		def.EnableLimit = true
		def.LowerTranslation = -0.5
		def.UpperTranslation = 1.5
	})
	if err != nil {
		t.Fatalf("ConnectPrismatic(dynamic first, static second): %v", err)
	}

	// 3. Spring DistanceJoint + cone-limited SphericalJoint chain.
	anchorBob, _ := scene.SetGeometry("dist-bob", mustCuboid(t, 0.5, 0.5, 0.5))
	_ = scene.SetTransform(anchorBob, nt3dmath.Translation(nt3dmath.Vec3{X: 0, Z: 4.0}))
	if _, _, err := space.BindSphere(anchorBob, ntbox3d.Dynamic, sdef, 0.25); err != nil {
		t.Fatalf("BindSphere(dist-bob): %v", err)
	}
	if _, err := space.ConnectDistance(floor, anchorBob, nt3dmath.Vec3{X: 0, Z: 5.5}, nt3dmath.Vec3{X: 0, Z: 4.0}, func(def *box3d.DistanceJointDef) {
		def.EnableSpring = true
		def.Hertz = 3.0
		def.DampingRatio = 0.4
	}); err != nil {
		t.Fatalf("ConnectDistance: %v", err)
	}
	pendBob, _ := scene.SetGeometry("sph-bob", mustCuboid(t, 0.5, 0.5, 0.5))
	_ = scene.SetTransform(pendBob, nt3dmath.Translation(nt3dmath.Vec3{X: 0.2, Z: 3.0}))
	if _, _, err := space.BindSphere(pendBob, ntbox3d.Dynamic, sdef, 0.25); err != nil {
		t.Fatalf("BindSphere(sph-bob): %v", err)
	}
	if _, err := space.ConnectSpherical(anchorBob, pendBob, nt3dmath.Vec3{X: 0, Z: 3.5}, nt3dmath.Vec3{Z: -1}, func(def *box3d.SphericalJointDef) {
		def.EnableConeLimit = true
		def.ConeAngle = 0.4 * math.Pi
	}); err != nil {
		t.Fatalf("ConnectSpherical: %v", err)
	}

	// 4. Breakable WeldJoint (Dynamic passed FIRST, Static SECOND) with ForceThreshold -> JointEvents!
	heavyDef := box3d.DefaultShapeDef()
	heavyDef.Density = 800
	latched, _ := scene.SetGeometry("latched-weight", mustCuboid(t, 1, 1, 1))
	_ = scene.SetTransform(latched, nt3dmath.Translation(nt3dmath.Vec3{X: 4, Z: 3.5}))
	if _, _, err := space.BindBox(latched, ntbox3d.Dynamic, heavyDef, nt3dmath.Vec3{X: 0.5, Y: 0.5, Z: 0.5}); err != nil {
		t.Fatalf("BindBox(latched): %v", err)
	}
	if _, err := space.ConnectWeld(latched, floor, nt3dmath.Vec3{X: 4, Z: 4.0}, func(def *box3d.WeldJointDef) {
		def.Base.ForceThreshold = 100.0
		def.Base.UserData = "breakable-latch"
	}); err != nil {
		t.Fatalf("ConnectWeld: %v", err)
	}

	// 5. Chassis + 2 motorized WheelJoints driving forward along +X.
	chassis, _ := scene.SetGeometry("chassis", mustCuboid(t, 2.0, 1.0, 0.4))
	_ = scene.SetTransform(chassis, nt3dmath.Translation(nt3dmath.Vec3{X: 9.0, Z: 1.1}))
	if _, _, err := space.BindBox(chassis, ntbox3d.Dynamic, sdef, nt3dmath.Vec3{X: 1.0, Y: 0.5, Z: 0.2}); err != nil {
		t.Fatalf("BindBox(chassis): %v", err)
	}
	wheelDef := box3d.DefaultShapeDef()
	wheelDef.Density = 150
	wheelDef.Friction = 1.4
	for i, ox := range []float32{-0.7, 0.7} {
		wn, _ := scene.SetGeometry("wheel-"+string(rune('0'+i)), mustCuboid(t, 0.8, 0.8, 0.8))
		anchor := nt3dmath.Vec3{X: 9.0 + ox, Y: 0, Z: 0.45}
		_ = scene.SetTransform(wn, nt3dmath.Translation(anchor))
		if _, _, err := space.BindSphere(wn, ntbox3d.Dynamic, wheelDef, 0.42); err != nil {
			t.Fatalf("BindSphere(wheel): %v", err)
		}
		if _, err := space.ConnectWheel(chassis, wn, anchor, nt3dmath.Vec3{Z: 1}, nt3dmath.Vec3{Y: 1}, func(def *box3d.WheelJointDef) {
			def.SuspensionHertz = 5.0
			def.SuspensionDampingRatio = 0.7
			def.EnableSpinMotor = true
			def.SpinSpeed = 10.0
			def.MaxSpinTorque = 300.0
		}); err != nil {
			t.Fatalf("ConnectWheel(%d): %v", i, err)
		}
	}

	// 6. ParallelJoint, MotorJoint, and DisableCollision (FilterJoint).
	upright, _ := scene.SetGeometry("upright", mustCuboid(t, 0.4, 0.4, 1.2))
	_ = scene.SetTransform(upright, nt3dmath.Translation(nt3dmath.Vec3{X: 16, Z: 1.2}))
	if _, _, err := space.BindBox(upright, ntbox3d.Dynamic, sdef, nt3dmath.Vec3{X: 0.2, Y: 0.2, Z: 0.6}); err != nil {
		t.Fatalf("BindBox(upright): %v", err)
	}
	if _, err := space.ConnectParallel(floor, upright, nt3dmath.Vec3{Z: 1}, func(def *box3d.ParallelJointDef) {
		def.Hertz = 8.0
		def.DampingRatio = 1.0
	}); err != nil {
		t.Fatalf("ConnectParallel: %v", err)
	}

	drone, _ := scene.SetGeometry("motor-drone", mustCuboid(t, 0.5, 0.5, 0.5))
	_ = scene.SetTransform(drone, nt3dmath.Translation(nt3dmath.Vec3{X: 20, Z: 2.5}))
	if _, _, err := space.BindBox(drone, ntbox3d.Dynamic, sdef, nt3dmath.Vec3{X: 0.25, Y: 0.25, Z: 0.25}); err != nil {
		t.Fatalf("BindBox(drone): %v", err)
	}
	if _, err := space.ConnectMotor(floor, drone, func(def *box3d.MotorJointDef) {
		def.LinearHertz = 6.0
		def.LinearDampingRatio = 1.0
		def.MaxSpringForce = 5000
		def.AngularHertz = 6.0
		def.AngularDampingRatio = 1.0
		def.MaxSpringTorque = 2000
	}); err != nil {
		t.Fatalf("ConnectMotor: %v", err)
	}

	ghostA, _ := scene.SetGeometry("ghost-a", mustCuboid(t, 0.6, 0.6, 0.6))
	ghostB, _ := scene.SetGeometry("ghost-b", mustCuboid(t, 0.6, 0.6, 0.6))
	_ = scene.SetTransform(ghostA, nt3dmath.Translation(nt3dmath.Vec3{X: 23, Z: 0.35}))
	_ = scene.SetTransform(ghostB, nt3dmath.Translation(nt3dmath.Vec3{X: 23, Z: 1.5}))
	if _, _, err := space.BindSphere(ghostA, ntbox3d.Static, sdef, 0.35); err != nil {
		t.Fatalf("BindSphere(ghostA): %v", err)
	}
	if _, _, err := space.BindSphere(ghostB, ntbox3d.Dynamic, sdef, 0.35); err != nil {
		t.Fatalf("BindSphere(ghostB): %v", err)
	}
	if _, err := space.DisableCollision(ghostA, ghostB); err != nil {
		t.Fatalf("DisableCollision: %v", err)
	}

	weldSnapped := false
	for range 60 {
		if err := space.Step(); err != nil {
			t.Fatalf("Step: %v", err)
		}
		evs, err := space.World().JointEvents()
		if err != nil {
			t.Fatalf("JointEvents: %v", err)
		}
		for _, ev := range evs.Events {
			if ev.UserData == "breakable-latch" && ev.Joint.IsValid() {
				_ = ev.Joint.Destroy(true)
				weldSnapped = true
			}
		}
	}

	if !weldSnapped {
		t.Fatalf("expected breakable WeldJoint ForceThreshold to trigger JointEvents and snap")
	}
	if ang, err := revJoint.RevoluteAngle(); err != nil || math.Abs(float64(ang)) < 0.3 {
		t.Fatalf("expected motorized RevoluteJoint to rotate, got angle=%.3f err=%v", ang, err)
	}
	if tr, err := prisJoint.PrismaticTranslation(); err != nil || tr < 0.4 {
		t.Fatalf("expected motorized PrismaticJoint to slide along +X, got %.3f err=%v", tr, err)
	}
	chassisPos, _ := scene.NodeWorldPosition(chassis)
	if chassisPos[0] < 10.0 {
		t.Fatalf("expected 2-wheel rover chassis to drive forward past X=10.0, got X=%.3f", chassisPos[0])
	}
	ghostBPos, _ := scene.NodeWorldPosition(ghostB)
	if ghostBPos[2] > 0.45 {
		t.Fatalf("expected DisableCollision sphere to pass through ghostA onto floor (Z≈0.35), got Z=%.3f", ghostBPos[2])
	}
}

func TestCompoundAndMultiMaterialTerrain(t *testing.T) {
	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer space.Close()

	// 1. CompoundFromParts combining scaled convex Hull pillars + a 2-material Mesh bridge deck,
	// round-tripped through Compound.Bytes() and LoadCompoundFromBytes!
	unitCube := mustCuboid(t, 1, 1, 1)
	deckQuad := nt3d.Geometry{
		Vertices: []nt3d.Vertex{
			{Position: nt3dmath.Vec3{X: -2, Y: -1, Z: 0}},
			{Position: nt3dmath.Vec3{X: 0, Y: -1, Z: 0}},
			{Position: nt3dmath.Vec3{X: 0, Y: 1, Z: 0}},
			{Position: nt3dmath.Vec3{X: -2, Y: 1, Z: 0}},
			{Position: nt3dmath.Vec3{X: 2, Y: -1, Z: 0}},
			{Position: nt3dmath.Vec3{X: 2, Y: 1, Z: 0}},
		},
		Indices: []uint32{
			0, 1, 2, 0, 2, 3, // left half: material slot 0
			1, 4, 5, 1, 5, 2, // right half: material slot 1
		},
	}
	mat0 := box3d.DefaultSurfaceMaterial()
	mat0.UserMaterialID = 501
	mat1 := box3d.DefaultSurfaceMaterial()
	mat1.UserMaterialID = 502

	parts := []ntbox3d.CompoundPart{
		{
			Geometry:  unitCube,
			Transform: nt3dmath.TRS(nt3dmath.Vec3{X: -2.2, Z: 1.0}, nt3dmath.QuatIdentity(), nt3dmath.Vec3{X: 0.4, Y: 0.4, Z: 2.0}),
			AsHull:    true,
			Materials: []box3d.SurfaceMaterial{mat0},
		},
		{
			Geometry:  unitCube,
			Transform: nt3dmath.TRS(nt3dmath.Vec3{X: 2.2, Z: 1.0}, nt3dmath.QuatIdentity(), nt3dmath.Vec3{X: 0.4, Y: 0.4, Z: 2.0}),
			AsHull:    true,
			Materials: []box3d.SurfaceMaterial{mat0},
		},
		{
			Geometry:        deckQuad,
			Transform:       nt3dmath.Translation(nt3dmath.Vec3{Z: 2.0}),
			AsHull:          false,
			MaterialIndices: []uint8{0, 0, 1, 1},
			Materials:       []box3d.SurfaceMaterial{mat0, mat1},
		},
	}
	rawComp, err := ntbox3d.CompoundFromParts(parts)
	if err != nil {
		t.Fatalf("CompoundFromParts: %v", err)
	}
	blob, err := rawComp.Bytes()
	_ = rawComp.Destroy()
	if err != nil {
		t.Fatalf("Compound.Bytes: %v", err)
	}
	loadedComp, err := box3d.LoadCompoundFromBytes(blob)
	if err != nil {
		t.Fatalf("LoadCompoundFromBytes: %v", err)
	}
	defer loadedComp.Destroy()

	gateNode, _ := scene.SetGeometry("compound-gate", unitCube)
	if _, _, err := space.BindCompound(gateNode, box3d.DefaultShapeDef(), loadedComp); err != nil {
		t.Fatalf("BindCompound: %v", err)
	}

	// Non-unit scale on a BindCompound node must fail explicitly rather than mismatch render scale.
	badScaleNode, _ := scene.SetGeometry("bad-compound-scale", unitCube)
	_ = scene.SetTransform(badScaleNode, nt3dmath.Scaling(nt3dmath.Vec3{X: 2, Y: 2, Z: 2}))
	if _, _, err := space.BindCompound(badScaleNode, box3d.DefaultShapeDef(), loadedComp); !errors.Is(err, ntbox3d.ErrInvalidConfig) {
		t.Fatalf("BindCompound(non-unit scale): got %v, want ErrInvalidConfig", err)
	}

	qf := box3d.DefaultQueryFilter()
	hitLeft, err := space.RaycastClosest(nt3dmath.Vec3{X: -1.0, Y: 0, Z: 5.0}, nt3dmath.Vec3{Z: -6.0}, qf)
	if err != nil || !hitLeft.Hit || hitLeft.UserMaterialID != 501 {
		t.Fatalf("compound left deck raycast: hit=%+v err=%v, want UserMaterialID=501", hitLeft, err)
	}
	hitRight, err := space.RaycastClosest(nt3dmath.Vec3{X: 1.0, Y: 0, Z: 5.0}, nt3dmath.Vec3{Z: -6.0}, qf)
	if err != nil || !hitRight.Hit || hitRight.UserMaterialID != 502 {
		t.Fatalf("compound right deck raycast: hit=%+v err=%v, want UserMaterialID=502", hitRight, err)
	}

	// 2. Multi-material Z-up HeightField with a box3d.HeightFieldHole pit cell at (cx=2, cy=1).
	// Grid: NX=5 (4 X cells spanning [10, 14], dx=1), NY=4 (3 Y cells spanning [-1.5, +1.5], dy=1).
	// Cell (cx=2, cy=1) spans X in [12, 13], Y in [-0.5, +0.5].
	hfSpec := nt3d.Heightfield{
		NX:      5,
		NY:      4,
		MinX:    10.0,
		MaxX:    14.0,
		MinY:    -1.5,
		MaxY:    1.5,
		Sampler: func(_, _ float32) float32 { return 0 },
	}
	hfRender, err := nt3d.BuildHeightfield(hfSpec)
	if err != nil {
		t.Fatalf("BuildHeightfield: %v", err)
	}
	hfNode, _ := scene.SetGeometry("terrain-with-hole", hfRender)

	hfMat0 := box3d.DefaultSurfaceMaterial()
	hfMat0.UserMaterialID = 101
	hfMat1 := box3d.DefaultSurfaceMaterial()
	hfMat1.UserMaterialID = 202
	hfShapeDef := box3d.DefaultShapeDef()
	hfShapeDef.Materials = []box3d.SurfaceMaterial{hfMat0, hfMat1}

	_, _, err = space.BindHeightFieldWithOptions(hfNode, hfShapeDef, hfSpec, ntbox3d.HeightFieldOptions{
		CellMaterial: func(cx, cy int) uint8 {
			if cx == 2 && cy == 1 {
				return box3d.HeightFieldHole
			}
			if cx < 2 {
				return 0
			}
			return 1
		},
	})
	if err != nil {
		t.Fatalf("BindHeightFieldWithOptions: %v", err)
	}

	// Ray over cell (cx=0, cy=1) at (10.5, 0) hits material 101; cell (cx=3, cy=1) at (13.5, 0) hits material 202;
	// hole cell (cx=2, cy=1) at (12.5, 0) misses completely!
	hitMat0, err := space.RaycastClosest(nt3dmath.Vec3{X: 10.5, Y: 0, Z: 3}, nt3dmath.Vec3{Z: -6}, qf)
	if err != nil || !hitMat0.Hit || hitMat0.UserMaterialID != 101 {
		t.Fatalf("HF left cell raycast: hit=%+v err=%v, want UserMaterialID=101", hitMat0, err)
	}
	hitMat1, err := space.RaycastClosest(nt3dmath.Vec3{X: 13.5, Y: 0, Z: 3}, nt3dmath.Vec3{Z: -6}, qf)
	if err != nil || !hitMat1.Hit || hitMat1.UserMaterialID != 202 {
		t.Fatalf("HF right cell raycast: hit=%+v err=%v, want UserMaterialID=202", hitMat1, err)
	}
	hitHole, err := space.RaycastClosest(nt3dmath.Vec3{X: 12.5, Y: 0, Z: 3}, nt3dmath.Vec3{Z: -6}, qf)
	if err != nil || hitHole.Hit {
		t.Fatalf("expected ray through HeightFieldHole at (12.5, 0) to miss, got hit=%+v err=%v", hitHole, err)
	}

	// Small dynamic ball dropped over the hole falls cleanly below Z = -1.0 m!
	ballNode, _ := scene.SetGeometry("pit-ball", unitCube)
	_ = scene.SetTransform(ballNode, nt3dmath.Translation(nt3dmath.Vec3{X: 12.5, Y: 0, Z: 1.0}))
	if _, _, err := space.BindSphere(ballNode, ntbox3d.Dynamic, box3d.DefaultShapeDef(), 0.2); err != nil {
		t.Fatalf("BindSphere(pit-ball): %v", err)
	}
	for range 60 {
		if err := space.Step(); err != nil {
			t.Fatalf("Step: %v", err)
		}
	}
	ballPos, _ := scene.NodeWorldPosition(ballNode)
	if ballPos[2] > -1.0 {
		t.Fatalf("expected ball to fall through HeightFieldHole below Z=-1.0, got Z=%.3f", ballPos[2])
	}
}

func TestCharacterMoverObstacleCourse(t *testing.T) {
	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer space.Close()

	// Static obstacle course: ground slab (Z=0), ~19-deg ramp, deck (Z=0.90), and 0.36 m stair step (top Z=1.26).
	courseNode, _ := scene.SetGeometry("course", mustCuboid(t, 40, 12, 1))
	_ = scene.SetTransform(courseNode, nt3dmath.Translation(nt3dmath.Vec3{Z: -0.5}))
	courseBind, _, err := space.BindBox(courseNode, ntbox3d.Static, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 20, Y: 6, Z: 0.5})
	if err != nil {
		t.Fatalf("BindBox(course): %v", err)
	}
	sdef := box3d.DefaultShapeDef()
	sdef.Friction = 0.7
	qRamp, err := box3d.QuatFromAxisAngle(box3d.Vec3{Y: 1}, -0.34)
	if err != nil {
		t.Fatalf("QuatFromAxisAngle: %v", err)
	}
	// Note: courseBind body origin is at Z = -0.5, so local Z offsets are +0.5 higher than world Z!
	extraBoxes := []box3d.Box{
		{Center: box3d.Vec3{X: 2.2, Z: 0.92}, HalfExtents: box3d.Vec3{X: 1.5, Y: 2, Z: 0.12}, Rotation: qRamp},
		{Center: box3d.Vec3{X: 4.8, Z: 0.95}, HalfExtents: box3d.Vec3{X: 1.3, Y: 2, Z: 0.45}, Rotation: box3d.IdentityQuat()},
		{Center: box3d.Vec3{X: 7.2, Z: 1.13}, HalfExtents: box3d.Vec3{X: 1.6, Y: 2, Z: 0.63}, Rotation: box3d.IdentityQuat()},
	}
	for _, bx := range extraBoxes {
		if _, err := courseBind.Body().CreateBoxShape(sdef, bx); err != nil {
			t.Fatalf("CreateBoxShape(course): %v", err)
		}
	}

	// Pushable dynamic crate on the upper stair tier (top of tier is world Z = 1.26).
	crateNode, _ := scene.SetGeometry("push-crate", mustCuboid(t, 0.8, 0.8, 0.8))
	_ = scene.SetTransform(crateNode, nt3dmath.Translation(nt3dmath.Vec3{X: 7.4, Z: 1.70}))
	crateDef := box3d.DefaultShapeDef()
	crateDef.Density = 20
	crateDef.Friction = 0.4
	if _, _, err := space.BindBox(crateNode, ntbox3d.Dynamic, crateDef, nt3dmath.Vec3{X: 0.4, Y: 0.4, Z: 0.4}); err != nil {
		t.Fatalf("BindBox(crate): %v", err)
	}

	// Character visual mesh centered vertically (height 1.50 m -> VisualOffset.Z = 0.75 m).
	avatarGeom, _ := nt3d.BuildCylinder(nt3d.Cylinder{BottomRadius: 0.35, TopRadius: 0.35, Height: 1.50})
	avatarNode, _ := scene.SetGeometry("avatar", avatarGeom)
	_ = scene.SetTransform(avatarNode, nt3dmath.Translation(nt3dmath.Vec3{X: 0, Z: 0.80}))

	mcfg := ntbox3d.DefaultMoverConfig()
	mcfg.Height = 1.50
	mcfg.Radius = 0.35
	mcfg.MaxStepHeight = 0.42
	mcfg.VisualOffset = nt3dmath.Vec3{Z: 0.75}

	mover, err := ntbox3d.NewCharacterMover(space, avatarNode, mcfg)
	if err != nil {
		t.Fatalf("NewCharacterMover: %v", err)
	}

	dt := space.TimeStep()

	// Run along +X up the ramp, across the deck, up the 0.36 m stair riser, and push the crate!
	for range 120 {
		if err := mover.Move(nt3dmath.Vec3{X: 4.5}, 0, dt); err != nil {
			t.Fatalf("mover.Move: %v", err)
		}
		if err := space.Step(); err != nil {
			t.Fatalf("space.Step: %v", err)
		}
	}

	if mover.Position().X < 6.8 || mover.Position().Z < 1.20 {
		t.Fatalf("expected mover to climb ramp + 0.36m stair onto upper tier (X>6.8, Z>=1.20), got pos=%+v", mover.Position())
	}
	if !mover.Grounded() {
		t.Fatalf("expected mover to be Grounded() on upper tier")
	}
	cratePos, _ := scene.NodeWorldPosition(crateNode)
	if cratePos[0] <= 7.65 {
		t.Fatalf("expected mover to push dynamic crate past X=7.65, got X=%.3f", cratePos[0])
	}

	// Test Interpolate(0.5) after a jump!
	beforeJump := mover.Position()
	if err := mover.Move(nt3dmath.Vec3{X: 2.0}, 6.0, dt); err != nil {
		t.Fatalf("mover.Move(jump): %v", err)
	}
	afterJump := mover.Position()
	if afterJump.Z <= beforeJump.Z {
		t.Fatalf("expected jump to lift mover Z: before=%.4f after=%.4f", beforeJump.Z, afterJump.Z)
	}
	if err := mover.Interpolate(0.5); err != nil {
		t.Fatalf("mover.Interpolate(0.5): %v", err)
	}
	midVisual, _ := scene.NodeWorldPosition(avatarNode)
	wantMidZ := float64(0.5*(beforeJump.Z+afterJump.Z) + mcfg.VisualOffset.Z)
	if math.Abs(midVisual[2]-wantMidZ) > 0.02 {
		t.Fatalf("mover.Interpolate(0.5) visual Z: got %.4f, want ~%.4f", midVisual[2], wantMidZ)
	}

	// Teleport onto the ~19-deg ramp and verify zero idle downhill sliding over 30 ticks.
	if err := mover.Teleport(nt3dmath.Vec3d{X: 2.2, Y: 0, Z: 0.62}, 0); err != nil {
		t.Fatalf("mover.Teleport: %v", err)
	}
	for range 15 {
		_ = mover.Move(nt3dmath.Vec3{}, 0, dt)
	}
	settledRampX := mover.Position().X
	for range 30 {
		if err := mover.Move(nt3dmath.Vec3{}, 0, dt); err != nil {
			t.Fatalf("mover.Move(idle on ramp): %v", err)
		}
	}
	if math.Abs(float64(mover.Position().X-settledRampX)) > 1e-3 {
		t.Fatalf("mover crept downhill while idle on walkable ramp: startX=%.4f endX=%.4f", settledRampX, mover.Position().X)
	}
}

func TestDebugDrawerLiveAndB3RCReplay(t *testing.T) {
	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer space.Close()

	rec, err := box3d.NewRecording(32 * 1024)
	if err != nil {
		t.Fatalf("NewRecording: %v", err)
	}
	defer rec.Destroy()
	if err := space.World().StartRecording(rec); err != nil {
		t.Fatalf("StartRecording: %v", err)
	}

	// Populate diverse shape types + joint while recording so both live World.Draw and RecPlayer exercise them.
	floor, _ := scene.SetGeometry("debug-floor", mustCuboid(t, 20, 20, 1))
	_ = scene.SetTransform(floor, nt3dmath.Translation(nt3dmath.Vec3{Z: -0.5}))
	if _, _, err := space.BindBox(floor, ntbox3d.Static, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 10, Y: 10, Z: 0.5}); err != nil {
		t.Fatalf("BindBox(floor): %v", err)
	}

	gateNode, _ := scene.SetGeometry("debug-compound", mustCuboid(t, 1, 1, 1))
	if _, _, err := space.BindCompoundParts(gateNode, box3d.DefaultShapeDef(), []ntbox3d.CompoundPart{
		{Geometry: mustCuboid(t, 0.5, 0.5, 2.0), Transform: nt3dmath.Translation(nt3dmath.Vec3{X: -2, Z: 1.0}), AsHull: true},
		{Geometry: mustCuboid(t, 0.5, 0.5, 2.0), Transform: nt3dmath.Translation(nt3dmath.Vec3{X: 2, Z: 1.0}), AsHull: false},
	}); err != nil {
		t.Fatalf("BindCompoundParts: %v", err)
	}

	ball, _ := scene.SetGeometry("named-sphere", mustCuboid(t, 0.8, 0.8, 0.8))
	_ = scene.SetTransform(ball, nt3dmath.Translation(nt3dmath.Vec3{X: 0, Z: 1.2}))
	if _, _, err := space.BindSphere(ball, ntbox3d.Dynamic, box3d.DefaultShapeDef(), 0.4); err != nil {
		t.Fatalf("BindSphere: %v", err)
	}

	caps, _ := scene.SetGeometry("named-capsule", mustCuboid(t, 0.6, 0.6, 1.2))
	_ = scene.SetTransform(caps, nt3dmath.Translation(nt3dmath.Vec3{X: 1.2, Z: 1.5}))
	if _, _, err := space.BindCapsule(caps, ntbox3d.Dynamic, box3d.DefaultShapeDef(), box3d.NewCapsuleZ(0.3, 0.25)); err != nil {
		t.Fatalf("BindCapsule: %v", err)
	}

	if _, err := space.ConnectDistance(ball, caps, nt3dmath.Vec3{X: 0, Z: 1.2}, nt3dmath.Vec3{X: 1.2, Z: 1.5}, nil); err != nil {
		t.Fatalf("ConnectDistance: %v", err)
	}

	qf := box3d.DefaultQueryFilter()
	qf.ID = 1
	qf.Name = "probe"
	for step := range 20 {
		if step == 10 {
			_, _ = space.RaycastClosest(nt3dmath.Vec3{Z: 5}, nt3dmath.Vec3{Z: -6}, qf)
		}
		if err := space.Step(); err != nil {
			t.Fatalf("Step: %v", err)
		}
	}

	opts := ntbox3d.DefaultDebugOptions()
	opts.DrawShapes = true
	opts.DrawAABBs = true
	opts.DrawBodyNames = true
	drawer, err := ntbox3d.NewDebugDrawer(scene, "", opts)
	if err != nil {
		t.Fatalf("NewDebugDrawer: %v", err)
	}
	if err := drawer.Update(space); err != nil {
		t.Fatalf("drawer.Update: %v", err)
	}
	if drawer.SegmentCount() < 50 {
		t.Fatalf("expected >= 50 debug segments from shapes+joints+AABBs+contacts, got %d", drawer.SegmentCount())
	}
	if len(drawer.Labels()) == 0 {
		t.Fatalf("expected non-empty DebugDrawer.Labels() when DrawBodyNames=true")
	}
	snap, ok := scene.Node(drawer.Node())
	if !ok || !snap.Visible || !scene.Bounds().IsValid() {
		t.Fatalf("scene debug node mismatch: ok=%v visible=%v bounds=%+v", ok, snap.Visible, scene.Bounds())
	}

	if err := space.World().StopRecording(); err != nil {
		t.Fatalf("StopRecording: %v", err)
	}
	recBytes, err := rec.Bytes()
	if err != nil {
		t.Fatalf("rec.Bytes: %v", err)
	}
	if valid, err := box3d.ValidateReplay(recBytes, 2); err != nil || !valid {
		t.Fatalf("ValidateReplay(2 workers) = %v, err=%v", valid, err)
	}

	player, err := box3d.NewRecPlayer(recBytes, 1)
	if err != nil {
		t.Fatalf("NewRecPlayer: %v", err)
	}
	defer player.Destroy()
	_ = player.SetKeyframePolicy(1024*1024, 5)
	if err := player.SetDebugShapeCallbacks(ntbox3d.CreateDebugShape, ntbox3d.DestroyDebugShape); err != nil {
		t.Fatalf("SetDebugShapeCallbacks: %v", err)
	}

	for _, frame := range []int{18, 10, 5} {
		if err := player.SeekFrame(frame); err != nil {
			t.Fatalf("SeekFrame(%d): %v", frame, err)
		}
		if err := drawer.UpdateReplay(player); err != nil {
			t.Fatalf("UpdateReplay(%d): %v", frame, err)
		}
		if drawer.SegmentCount() < 30 {
			t.Fatalf("frame %d UpdateReplay segment count too low: %d", frame, drawer.SegmentCount())
		}
	}

	if err := drawer.SetEnabled(false); err != nil {
		t.Fatalf("SetEnabled(false): %v", err)
	}
	if err := drawer.Clear(); err != nil {
		t.Fatalf("Clear: %v", err)
	}
	if err := drawer.Close(); err != nil {
		t.Fatalf("Close: %v", err)
	}
}
