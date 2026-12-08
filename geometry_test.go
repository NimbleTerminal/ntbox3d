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

func TestBindCapsuleInScene(t *testing.T) {
	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer space.Close()

	ground, err := scene.SetGeometry("ground", mustCuboid(t, 20, 20, 1))
	if err != nil {
		t.Fatalf("SetGeometry(ground): %v", err)
	}
	if err := scene.SetTransform(ground, nt3dmath.Translation(nt3dmath.Vec3{Z: -0.5})); err != nil {
		t.Fatalf("SetTransform(ground): %v", err)
	}
	if _, _, err := space.BindBox(ground, ntbox3d.Static, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 10, Y: 10, Z: 0.5}); err != nil {
		t.Fatalf("BindBox(ground): %v", err)
	}

	cylMesh, err := nt3d.BuildCylinder(nt3d.Cylinder{BottomRadius: 0.25, TopRadius: 0.25, Height: 1.3})
	if err != nil {
		t.Fatalf("BuildCylinder: %v", err)
	}
	moverNode, err := scene.SetGeometry("mover", cylMesh)
	if err != nil {
		t.Fatalf("SetGeometry(mover): %v", err)
	}
	if err := scene.SetTransform(moverNode, nt3dmath.Translation(nt3dmath.Vec3{Z: 2.0})); err != nil {
		t.Fatalf("SetTransform(mover): %v", err)
	}

	// Bind upright capsule (halfSegment=0.4, radius=0.25 -> total half-height 0.65 m) with X/Y tilt locked.
	bdef := box3d.DefaultBodyDef()
	bdef.MotionLocks.AngularX = true
	bdef.MotionLocks.AngularY = true
	b, err := space.BindWithDef(moverNode, ntbox3d.Dynamic, bdef)
	if err != nil {
		t.Fatalf("BindWithDef: %v", err)
	}
	if _, err := b.Body().CreateCapsuleShape(box3d.DefaultShapeDef(), box3d.NewCapsuleZ(0.4, 0.25)); err != nil {
		t.Fatalf("CreateCapsuleShape: %v", err)
	}

	// Also exercise Space.BindCapsule directly on a second dynamic buoy capsule.
	buoyNode, err := scene.SetGeometry("buoy", cylMesh)
	if err != nil {
		t.Fatalf("SetGeometry(buoy): %v", err)
	}
	if err := scene.SetTransform(buoyNode, nt3dmath.Translation(nt3dmath.Vec3{X: 3, Z: 1.5})); err != nil {
		t.Fatalf("SetTransform(buoy): %v", err)
	}
	if _, shape, err := space.BindCapsule(buoyNode, ntbox3d.Dynamic, box3d.DefaultShapeDef(), box3d.NewCapsuleZ(0.4, 0.25)); err != nil {
		t.Fatalf("BindCapsule: %v", err)
	} else if st, err := shape.Type(); err != nil || st != box3d.CapsuleShape {
		t.Fatalf("BindCapsule shape.Type: got (%v, %v), want CapsuleShape", st, err)
	}

	for range 180 {
		if err := space.Step(); err != nil {
			t.Fatalf("Step: %v", err)
		}
	}

	pos, _ := scene.NodeWorldPosition(moverNode)
	if math.Abs(pos[2]-0.65) > 0.015 {
		t.Fatalf("upright capsule resting Z: got %.4f, want ~0.65", pos[2])
	}
}

func TestHullFromGeometryAndScaledBindHull(t *testing.T) {
	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer space.Close()

	ground, err := scene.SetGeometry("ground", mustCuboid(t, 30, 30, 1))
	if err != nil {
		t.Fatalf("SetGeometry(ground): %v", err)
	}
	if err := scene.SetTransform(ground, nt3dmath.Translation(nt3dmath.Vec3{Z: -0.5})); err != nil {
		t.Fatalf("SetTransform(ground): %v", err)
	}
	if _, _, err := space.BindBox(ground, ntbox3d.Static, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 15, Y: 15, Z: 0.5}); err != nil {
		t.Fatalf("BindBox(ground): %v", err)
	}

	// 1. Wide-base cone (spans Z in [-0.5, +0.5], base radius 0.8 at Z = -0.5, CoM at Z = -0.25 -> stable upright).
	coneGeom, err := nt3d.BuildCylinder(nt3d.Cylinder{BottomRadius: 0.8, TopRadius: 0.0, Height: 1.0, Segments: 24})
	if err != nil {
		t.Fatalf("BuildCylinder(cone): %v", err)
	}
	coneHull, err := ntbox3d.HullFromGeometry(coneGeom, 0)
	if err != nil {
		t.Fatalf("HullFromGeometry(cone): %v", err)
	}
	defer coneHull.Destroy()

	cone1, err := scene.SetGeometry("cone-unit", coneGeom)
	if err != nil {
		t.Fatalf("SetGeometry(cone-unit): %v", err)
	}
	if err := scene.SetTransform(cone1, nt3dmath.Translation(nt3dmath.Vec3{X: -3, Z: 1.5})); err != nil {
		t.Fatalf("SetTransform(cone-unit): %v", err)
	}
	if _, _, err := space.BindHull(cone1, ntbox3d.Dynamic, box3d.DefaultShapeDef(), coneHull); err != nil {
		t.Fatalf("BindHull(cone-unit): %v", err)
	}

	// Second cone scaled by (1.5, 1.5, 2.0) in Scene -> base sits at local Z = -1.0 m,
	// so BindHull must bake the 2x vertical scale into the collision hull and settle at Z ≈ 1.0 m!
	cone2, err := scene.SetGeometry("cone-scaled", coneGeom)
	if err != nil {
		t.Fatalf("SetGeometry(cone-scaled): %v", err)
	}
	wantScale := nt3dmath.Vec3{X: 1.5, Y: 1.5, Z: 2.0}
	if err := scene.SetTransform(cone2, nt3dmath.TRS(nt3dmath.Vec3{X: 0, Z: 2.5}, nt3dmath.QuatIdentity(), wantScale)); err != nil {
		t.Fatalf("SetTransform(cone-scaled): %v", err)
	}
	bCone2, _, err := space.BindHull(cone2, ntbox3d.Dynamic, box3d.DefaultShapeDef(), coneHull)
	if err != nil {
		t.Fatalf("BindHull(cone-scaled): %v", err)
	}

	// 2. Dense 512-vertex UV sphere simplified automatically via BindGeometryHull,
	// plus procedural Geometry{Boxes: ...} hull conversion.
	sphereGeom, err := nt3d.BuildSphere(nt3d.Sphere{Radius: 0.5, Segments: 32, Rings: 16})
	if err != nil {
		t.Fatalf("BuildSphere: %v", err)
	}
	sphereNode, err := scene.SetGeometry("hull-sphere", sphereGeom)
	if err != nil {
		t.Fatalf("SetGeometry(hull-sphere): %v", err)
	}
	if err := scene.SetTransform(sphereNode, nt3dmath.Translation(nt3dmath.Vec3{X: 3, Z: 1.5})); err != nil {
		t.Fatalf("SetTransform(hull-sphere): %v", err)
	}
	if _, _, err := space.BindGeometryHull(sphereNode, ntbox3d.Dynamic, box3d.DefaultShapeDef(), sphereGeom, 0); err != nil {
		t.Fatalf("BindGeometryHull(sphere): %v", err)
	}

	boxOnlyGeom := nt3d.Geometry{
		Boxes: []nt3d.Box{
			{Min: nt3dmath.Vec3{X: -0.5, Y: -0.5, Z: -0.25}, Size: nt3dmath.Vec3{X: 1.0, Y: 1.0, Z: 0.5}},
		},
	}
	boxPropNode, err := scene.SetGeometry("box-prop", boxOnlyGeom)
	if err != nil {
		t.Fatalf("SetGeometry(box-prop): %v", err)
	}
	if err := scene.SetTransform(boxPropNode, nt3dmath.Translation(nt3dmath.Vec3{X: 6, Z: 1.5})); err != nil {
		t.Fatalf("SetTransform(box-prop): %v", err)
	}
	if _, _, err := space.BindGeometryHull(boxPropNode, ntbox3d.Dynamic, box3d.DefaultShapeDef(), boxOnlyGeom, 0); err != nil {
		t.Fatalf("BindGeometryHull(box-prop): %v", err)
	}

	for range 240 {
		if err := space.Step(); err != nil {
			t.Fatalf("Step: %v", err)
		}
	}

	pCone1, _ := scene.NodeWorldPosition(cone1)
	if math.Abs(pCone1[2]-0.50) > 0.02 {
		t.Fatalf("unit cone resting Z: got %.4f, want ~0.50", pCone1[2])
	}
	pCone2, _ := scene.NodeWorldPosition(cone2)
	if math.Abs(pCone2[2]-1.00) > 0.02 {
		t.Fatalf("2x-Z scaled cone resting Z: got %.4f, want ~1.00", pCone2[2])
	}
	if bCone2.Scale() != wantScale {
		t.Fatalf("scaled cone visual scale lost: got %+v, want %+v", bCone2.Scale(), wantScale)
	}
	pSphere, _ := scene.NodeWorldPosition(sphereNode)
	if pSphere[2] < 0.44 || pSphere[2] > 0.53 {
		t.Fatalf("simplified sphere hull resting Z: got %.4f, want ~0.48", pSphere[2])
	}
	pBoxProp, _ := scene.NodeWorldPosition(boxPropNode)
	if math.Abs(pBoxProp[2]-0.25) > 0.02 {
		t.Fatalf("procedural Boxes hull resting Z: got %.4f, want ~0.25", pBoxProp[2])
	}
}

func TestMeshFromGeometryAndScaledBindGeometryMesh(t *testing.T) {
	// Malformed geometry checks.
	badIdxGeom := nt3d.Geometry{
		Vertices: []nt3d.Vertex{{Position: nt3dmath.Vec3{}}, {Position: nt3dmath.Vec3{X: 1}}, {Position: nt3dmath.Vec3{Y: 1}}},
		Indices:  []uint32{0, 1, 9},
	}
	if _, err := ntbox3d.MeshFromGeometry(badIdxGeom); !errors.Is(err, box3d.ErrInvalidGeometry) {
		t.Fatalf("MeshFromGeometry(out-of-range index): got %v, want ErrInvalidGeometry", err)
	}
	negBoxGeom := nt3d.Geometry{
		Boxes: []nt3d.Box{{Size: nt3dmath.Vec3{X: -1, Y: 1, Z: 1}}},
	}
	if _, err := ntbox3d.HullFromGeometry(negBoxGeom, 0); !errors.Is(err, box3d.ErrInvalidGeometry) {
		t.Fatalf("HullFromGeometry(negative box): got %v, want ErrInvalidGeometry", err)
	}

	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer space.Close()

	// Concave torus ring (MajorRadius = 2.0, MinorRadius = 0.5 -> hole of radius 1.5 at origin,
	// ring tube top at Z = +0.5 at radius 2.0), scaled in Scene by (1.5, 1.5, 2.0) ->
	// scaled ring radius = 3.0, scaled tube top at Z = +1.0, central hole remains open!
	torusGeom, err := nt3d.BuildTorus(nt3d.Torus{MajorRadius: 2.0, MinorRadius: 0.5, Segments: 32, Sides: 16})
	if err != nil {
		t.Fatalf("BuildTorus: %v", err)
	}
	torusNode, err := scene.SetGeometry("torus", torusGeom)
	if err != nil {
		t.Fatalf("SetGeometry(torus): %v", err)
	}
	if err := scene.SetTransform(torusNode, nt3dmath.Scaling(nt3dmath.Vec3{X: 1.5, Y: 1.5, Z: 2.0})); err != nil {
		t.Fatalf("SetTransform(torus): %v", err)
	}
	if _, _, err := space.BindGeometryMesh(torusNode, box3d.DefaultShapeDef(), torusGeom); err != nil {
		t.Fatalf("BindGeometryMesh(torus): %v", err)
	}

	// Ray through the torus hole at (0, 0) must miss (proving true concave mesh, not convex hull!).
	centerRay, err := space.World().CastRayClosest(box3d.Pos{Z: 5}, box3d.Vec3{Z: -10}, box3d.DefaultQueryFilter())
	if err != nil {
		t.Fatalf("CastRayClosest(center): %v", err)
	}
	if centerRay.Hit {
		t.Fatalf("expected ray through concave torus center hole to miss, got hit=%+v", centerRay)
	}

	// Ray onto scaled torus crest at (X = 3.0, Y = 0) must hit Z ≈ +1.0!
	crestRay, err := space.World().CastRayClosest(box3d.Pos{X: 3.0, Y: 0, Z: 5}, box3d.Vec3{Z: -10}, box3d.DefaultQueryFilter())
	if err != nil || !crestRay.Hit {
		t.Fatalf("CastRayClosest(crest): hit=%+v, err=%v", crestRay, err)
	}
	if math.Abs(float64(crestRay.Point.Z)-1.0) > 0.03 {
		t.Fatalf("scaled torus crest Z: got %.4f, want ~1.00", crestRay.Point.Z)
	}

	// Procedural Geometry{Boxes: ...} static platform below the torus hole at Z = -2.0 (top at Z = -1.5)
	// catches a dynamic sphere falling straight through the torus hole!
	catcherGeom := nt3d.Geometry{
		Boxes: []nt3d.Box{
			{Min: nt3dmath.Vec3{X: -2, Y: -2, Z: -0.5}, Size: nt3dmath.Vec3{X: 4, Y: 4, Z: 1.0}},
		},
	}
	catcherNode, err := scene.SetGeometry("catcher", catcherGeom)
	if err != nil {
		t.Fatalf("SetGeometry(catcher): %v", err)
	}
	if err := scene.SetTransform(catcherNode, nt3dmath.Translation(nt3dmath.Vec3{Z: -2.0})); err != nil {
		t.Fatalf("SetTransform(catcher): %v", err)
	}
	if _, _, err := space.BindGeometryMesh(catcherNode, box3d.DefaultShapeDef(), catcherGeom); err != nil {
		t.Fatalf("BindGeometryMesh(catcher): %v", err)
	}

	ballNode, err := scene.SetGeometry("ball", mustCuboid(t, 0.8, 0.8, 0.8))
	if err != nil {
		t.Fatalf("SetGeometry(ball): %v", err)
	}
	if err := scene.SetTransform(ballNode, nt3dmath.Translation(nt3dmath.Vec3{Z: 2.0})); err != nil {
		t.Fatalf("SetTransform(ball): %v", err)
	}
	if _, _, err := space.BindSphere(ballNode, ntbox3d.Dynamic, box3d.DefaultShapeDef(), 0.4); err != nil {
		t.Fatalf("BindSphere(ball): %v", err)
	}

	for range 180 {
		if err := space.Step(); err != nil {
			t.Fatalf("Step: %v", err)
		}
	}
	ballPos, _ := scene.NodeWorldPosition(ballNode)
	// Ball falls cleanly through the Z=0 torus hole onto catcher top (Z = -1.5) + radius 0.4 = -1.1 m!
	if math.Abs(ballPos[2]-(-1.1)) > 0.02 {
		t.Fatalf("ball Z after falling through concave torus hole onto catcher: got %.4f, want ~-1.10", ballPos[2])
	}
}

func TestBindHeightFieldParityWithNT3DBuildHeightfield(t *testing.T) {
	// Asymmetric XY dimensions (NX != NY, dx != dy) and asymmetric non-planar saddle+bowl function
	// so any swapped X/Y axis, sign flip, or mismatched quad diagonal split is caught immediately.
	hfSpec := nt3d.Heightfield{
		NX:   17,
		NY:   11,
		MinX: -8.0,
		MaxX: 8.0,
		MinY: -5.0,
		MaxY: 5.0,
		Sampler: func(x, y float32) float32 {
			return 0.18*x - 0.12*y + 0.04*(x*x+y*y) + 0.07*x*y
		},
	}
	renderGeom, err := nt3d.BuildHeightfield(hfSpec)
	if err != nil {
		t.Fatalf("nt3d.BuildHeightfield: %v", err)
	}

	// Build two separate worlds with identical transformed node pose (translated + rotated + scaled)
	// — one bound with Space.BindHeightField(hfSpec), the other bound with Space.BindGeometryMesh(renderGeom) —
	// and verify downward ray casts agree at 25 interior off-grid coordinates!
	nodeTransform := nt3dmath.TRS(
		nt3dmath.Vec3{X: 12.0, Y: -7.5, Z: 1.25},
		nt3dmath.RotationZ(0.45).Rotation(),
		nt3dmath.Vec3{X: 1.25, Y: 0.8, Z: 1.5},
	)

	sceneHF := nt3d.NewScene()
	spaceHF, err := ntbox3d.NewSpace(sceneHF, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace(HF): %v", err)
	}
	defer spaceHF.Close()
	nodeHF, err := sceneHF.SetGeometry("terrain-hf", renderGeom)
	if err != nil {
		t.Fatalf("SetGeometry(HF): %v", err)
	}
	if err := sceneHF.SetTransform(nodeHF, nodeTransform); err != nil {
		t.Fatalf("SetTransform(HF): %v", err)
	}
	if _, _, err := spaceHF.BindHeightField(nodeHF, box3d.DefaultShapeDef(), hfSpec); err != nil {
		t.Fatalf("BindHeightField: %v", err)
	}

	// Ensure BindHeightField did NOT overwrite the Scene node's own render transform!
	snapHF, _ := sceneHF.Node(nodeHF)
	if snapHF.Local != nodeTransform {
		t.Fatalf("BindHeightField altered Scene node Local transform")
	}

	sceneMesh := nt3d.NewScene()
	spaceMesh, err := ntbox3d.NewSpace(sceneMesh, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace(Mesh): %v", err)
	}
	defer spaceMesh.Close()
	nodeMesh, err := sceneMesh.SetGeometry("terrain-mesh", renderGeom)
	if err != nil {
		t.Fatalf("SetGeometry(Mesh): %v", err)
	}
	if err := sceneMesh.SetTransform(nodeMesh, nodeTransform); err != nil {
		t.Fatalf("SetTransform(Mesh): %v", err)
	}
	if _, _, err := spaceMesh.BindGeometryMesh(nodeMesh, box3d.DefaultShapeDef(), renderGeom); err != nil {
		t.Fatalf("BindGeometryMesh: %v", err)
	}

	// Probe 25 interior points (choosing fractional cell coordinates like 0.31, 0.73 to test both triangles per quad).
	qf := box3d.DefaultQueryFilter()
	for ix := range 5 {
		lx := -6.2 + float32(ix)*3.13
		for iy := range 5 {
			ly := -3.7 + float32(iy)*1.87
			wp := nodeTransform.Point(nt3dmath.Vec3{X: lx, Y: ly, Z: 0})
			origin := box3d.Pos{X: box3d.PosScalar(wp.X), Y: box3d.PosScalar(wp.Y), Z: 25}
			ray := box3d.Vec3{Z: -50}

			hitHF, err := spaceHF.World().CastRayClosest(origin, ray, qf)
			if err != nil || !hitHF.Hit {
				t.Fatalf("HF ray miss at (%g,%g): hit=%+v err=%v", wp.X, wp.Y, hitHF, err)
			}
			hitMesh, err := spaceMesh.World().CastRayClosest(origin, ray, qf)
			if err != nil || !hitMesh.Hit {
				t.Fatalf("Mesh ray miss at (%g,%g): hit=%+v err=%v", wp.X, wp.Y, hitMesh, err)
			}

			// uint16 height quantization over ~10 m vertical range has step ~1.5e-4 m.
			if math.Abs(float64(hitHF.Point.Z-hitMesh.Point.Z)) > 1e-3 {
				t.Fatalf("HF vs BuildHeightfield Z mismatch at local (%g,%g): hf=%.5f mesh=%.5f",
					lx, ly, hitHF.Point.Z, hitMesh.Point.Z)
			}
			if hitHF.Normal.Z <= 0 || hitHF.Normal.Dot(hitMesh.Normal) < 0.999 {
				t.Fatalf("HF vs BuildHeightfield normal mismatch at local (%g,%g): hf=%+v mesh=%+v",
					lx, ly, hitHF.Normal, hitMesh.Normal)
			}
		}
	}

	// Drop a dynamic sphere onto the sloped heightfield and verify it rolls downhill cleanly.
	ballNode, err := sceneHF.SetGeometry("ball", mustCuboid(t, 0.6, 0.6, 0.6))
	if err != nil {
		t.Fatalf("SetGeometry(ball): %v", err)
	}
	dropWorld := nodeTransform.Point(nt3dmath.Vec3{X: 4.0, Y: 2.0, Z: 4.0})
	if err := sceneHF.SetTransform(ballNode, nt3dmath.Translation(dropWorld)); err != nil {
		t.Fatalf("SetTransform(ball): %v", err)
	}
	ballDef := box3d.DefaultBodyDef()
	ballDef.LinearDamping = 1.5
	ballBind, err := spaceHF.BindWithDef(ballNode, ntbox3d.Dynamic, ballDef)
	if err != nil {
		t.Fatalf("BindWithDef(ball): %v", err)
	}
	if _, err := ballBind.Body().CreateSphereShape(box3d.DefaultShapeDef(), box3d.NewSphere(0.3)); err != nil {
		t.Fatalf("CreateSphereShape(ball): %v", err)
	}

	for range 240 {
		if err := spaceHF.Step(); err != nil {
			t.Fatalf("spaceHF.Step: %v", err)
		}
	}
	endPos, _ := sceneHF.NodeWorldPosition(ballNode)
	if !(endPos[2] < float64(dropWorld.Z)-2.0 && endPos[2] > 0.0) {
		t.Fatalf("unexpected ball resting Z on terrain bowl: start=%.3f end=%.3f", dropWorld.Z, endPos[2])
	}
}
