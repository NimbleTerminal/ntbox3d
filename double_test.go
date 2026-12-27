//go:build box3d_double

package ntbox3d_test

import (
	"math"
	"testing"

	box3d "nimbleterminal.dev/box3d-go"
	"nimbleterminal.dev/nt3d"
	nt3dmath "nimbleterminal.dev/nt3d/math"
	nt3dwater "nimbleterminal.dev/nt3d/water"
	"nimbleterminal.dev/ntbox3d"
)

func TestLargeWorldDoublePrecisionWithNodeOrigin(t *testing.T) {
	if !box3d.IsDoublePrecision() {
		t.Fatalf("expected box3d.IsDoublePrecision() == true under -tags=box3d_double")
	}

	// Place the scene 25,000 km along +X and -14,000 km along -Y (2.5e7, -1.4e7, 0 m),
	// well past single-precision's 100 km HugeCoord and where float32 ULP spacing is 2.0 m!
	sectorOrigin := [3]float64{2.5e7, -1.4e7, 0.0}

	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer space.Close()

	floor, err := scene.SetGeometry("planetary-floor", mustCuboid(t, 40, 40, 1))
	if err != nil {
		t.Fatalf("SetGeometry(floor): %v", err)
	}
	if err := scene.SetNodeOrigin(floor, sectorOrigin); err != nil {
		t.Fatalf("SetNodeOrigin(floor): %v", err)
	}
	if err := scene.SetTransform(floor, nt3dmath.Translation(nt3dmath.Vec3{Z: -0.5})); err != nil {
		t.Fatalf("SetTransform(floor): %v", err)
	}
	if _, _, err := space.BindBox(floor, ntbox3d.Static, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 20, Y: 20, Z: 0.5}); err != nil {
		t.Fatalf("BindBox(floor): %v", err)
	}

	// Dynamic 1m cube offset by (+1.375 m, -0.625 m, +2.0 m) from sectorOrigin.
	// In float32 without NodeOrigin cancellation, 2.5e7 + 1.375 rounds to 25000002.0 (0.625 m error!).
	crate, err := scene.SetGeometry("planetary-crate", mustCuboid(t, 1, 1, 1))
	if err != nil {
		t.Fatalf("SetGeometry(crate): %v", err)
	}
	if err := scene.SetNodeOrigin(crate, sectorOrigin); err != nil {
		t.Fatalf("SetNodeOrigin(crate): %v", err)
	}
	if err := scene.SetTransform(crate, nt3dmath.Translation(nt3dmath.Vec3{X: 1.375, Y: -0.625, Z: 2.0})); err != nil {
		t.Fatalf("SetTransform(crate): %v", err)
	}
	crateBind, _, err := space.BindBox(crate, ntbox3d.Dynamic, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 0.5, Y: 0.5, Z: 0.5})
	if err != nil {
		t.Fatalf("BindBox(crate): %v", err)
	}

	// RevoluteJoint pendulum anchored via float64 ConnectRevoluteD at sectorOrigin + (-3.25, 0, 3.0).
	bob, _ := scene.SetGeometry("planetary-bob", mustCuboid(t, 0.5, 0.5, 0.5))
	_ = scene.SetNodeOrigin(bob, sectorOrigin)
	_ = scene.SetTransform(bob, nt3dmath.Translation(nt3dmath.Vec3{X: -2.25, Y: 0, Z: 3.0}))
	if _, _, err := space.BindSphere(bob, ntbox3d.Dynamic, box3d.DefaultShapeDef(), 0.25); err != nil {
		t.Fatalf("BindSphere(bob): %v", err)
	}
	hingeWorld := nt3dmath.Vec3d{X: sectorOrigin[0] - 3.25, Y: sectorOrigin[1], Z: 3.0}
	if _, err := space.ConnectRevoluteD(floor, bob, hingeWorld, nt3dmath.Vec3{Y: 1}, nil); err != nil {
		t.Fatalf("ConnectRevoluteD: %v", err)
	}

	// CharacterMover walking at sectorOrigin + (-5.0, +2.125, 0.05).
	avatar, _ := scene.SetGeometry("planetary-mover", mustCuboid(t, 0.7, 0.7, 1.5))
	_ = scene.SetNodeOrigin(avatar, sectorOrigin)
	_ = scene.SetTransform(avatar, nt3dmath.Translation(nt3dmath.Vec3{X: -5.0, Y: 2.125, Z: 0.80}))
	mcfg := ntbox3d.DefaultMoverConfig()
	mcfg.Height = 1.50
	mcfg.VisualOffset = nt3dmath.Vec3{Z: 0.75}
	mover, err := ntbox3d.NewCharacterMover(space, avatar, mcfg)
	if err != nil {
		t.Fatalf("NewCharacterMover: %v", err)
	}

	// DebugDrawer centered on sectorOrigin so emitted vertices stay near (0,0,0) in float32.
	dopts := ntbox3d.DefaultDebugOptions()
	dopts.Origin = sectorOrigin
	dopts.DrawShapes = true
	dopts.DrawingBounds = box3d.AABB{
		LowerBound: box3d.Vec3{X: float32(sectorOrigin[0] - 100), Y: float32(sectorOrigin[1] - 100), Z: -50},
		UpperBound: box3d.Vec3{X: float32(sectorOrigin[0] + 100), Y: float32(sectorOrigin[1] + 100), Z: 50},
	}
	drawer, err := ntbox3d.NewDebugDrawer(scene, "", dopts)
	if err != nil {
		t.Fatalf("NewDebugDrawer: %v", err)
	}

	dt := space.TimeStep()
	for range 120 {
		if err := mover.Move(nt3dmath.Vec3{X: 2.0}, 0, dt); err != nil {
			t.Fatalf("mover.Move: %v", err)
		}
		if err := space.Step(); err != nil {
			t.Fatalf("space.Step: %v", err)
		}
	}

	// Verify sub-centimeter physical settling AND sub-10-micrometer NodeOrigin float64 bridge fidelity
	// on crate at 25,000 km (where raw float32 ULP spacing would be 2.0 meters!).
	crateWorld, _ := scene.NodeWorldPosition(crate)
	boxPos := crateBind.CurrentTransform().P
	bridgeErrX := math.Abs(crateWorld[0] - float64(boxPos.X))
	bridgeErrY := math.Abs(crateWorld[1] - float64(boxPos.Y))
	bridgeErrZ := math.Abs(crateWorld[2] - float64(boxPos.Z))
	if bridgeErrX > 1e-5 || bridgeErrY > 1e-5 || bridgeErrZ > 1e-5 {
		t.Fatalf("25,000 km NodeOrigin bridge error: (%.8f, %.8f, %.8f), want < 1e-5 m", bridgeErrX, bridgeErrY, bridgeErrZ)
	}

	dx := crateWorld[0] - (sectorOrigin[0] + 1.375)
	dy := crateWorld[1] - (sectorOrigin[1] - 0.625)
	dz := crateWorld[2] - 0.50
	if math.Abs(dx) > 0.01 || math.Abs(dy) > 0.01 || math.Abs(dz) > 0.02 {
		t.Fatalf("25,000 km crate physical drift: delta=(%.6f, %.6f, %.6f), want ~(0, 0, 0)", dx, dy, dz)
	}

	crateSnap, _ := scene.Node(crate)
	wantLocalX := float64(boxPos.X) - sectorOrigin[0]
	wantLocalY := float64(boxPos.Y) - sectorOrigin[1]
	if math.Abs(float64(crateSnap.Local[12])-wantLocalX) > 1e-5 || math.Abs(float64(crateSnap.Local[13])-wantLocalY) > 1e-5 {
		t.Fatalf("crate Local float32 residual not cancelled against NodeOrigin: got (%f, %f), want (%f, %f)",
			crateSnap.Local[12], crateSnap.Local[13], wantLocalX, wantLocalY)
	}

	// Verify InterpolateScene(0.5) and mover.Interpolate(0.5) also preserve sub-millimeter precision.
	if err := space.InterpolateScene(0.5); err != nil {
		t.Fatalf("InterpolateScene(0.5): %v", err)
	}
	if err := mover.Interpolate(0.5); err != nil {
		t.Fatalf("mover.Interpolate(0.5): %v", err)
	}
	moverPosD := mover.PositionD()
	if math.Abs(moverPosD.Y-(sectorOrigin[1]+2.125)) > 1e-3 || moverPosD.X <= sectorOrigin[0]-4.0 {
		t.Fatalf("25,000 km CharacterMover precision/advance mismatch: got %+v", moverPosD)
	}

	// Verify RaycastClosestD hits the crate with sub-millimeter float64 PointD precision!
	rayOrigin := nt3dmath.Vec3d{X: sectorOrigin[0] + 1.375, Y: sectorOrigin[1] - 0.625, Z: 5.0}
	hit, err := space.RaycastClosestD(rayOrigin, nt3dmath.Vec3{Z: -10.0}, box3d.DefaultQueryFilter())
	if err != nil || !hit.Hit || hit.Node != crate {
		t.Fatalf("RaycastClosestD at 25,000 km: hit=%+v err=%v", hit, err)
	}
	if math.Abs(hit.PointD.X-rayOrigin.X) > 1e-3 || math.Abs(hit.PointD.Z-1.0) > 0.02 {
		t.Fatalf("RaycastClosestD PointD mismatch: got %+v", hit.PointD)
	}

	if err := drawer.Update(space); err != nil {
		t.Fatalf("drawer.Update: %v", err)
	}
	if drawer.SegmentCount() < 20 {
		t.Fatalf("expected DebugDrawer segments at 25,000 km, got %d", drawer.SegmentCount())
	}
}

func TestLargeWorldBuoyancyWaveTorqueAt25000Km(t *testing.T) {
	// Wavelength 4.0 m along +X and 4.0 m along +Y divides 25,000,000 m and -14,000,000 m evenly,
	// so Gerstner wave elevation and slope at (2.5e7, -1.4e7) match (0, 0) unless float32 quantizes
	// the hull's 4 probe coordinates onto a single 2 m ULP grid point!
	waves, err := nt3dwater.NewWaveSurface([]nt3dwater.GerstnerWave{
		{Direction: nt3dmath.Vec3{X: 1, Y: 0}, Wavelength: 4.0, Amplitude: 0.24, Phase: 0.6},
		{Direction: nt3dmath.Vec3{X: 0, Y: 1}, Wavelength: 4.0, Amplitude: 0.16, Phase: 1.3},
	}, 9.81)
	if err != nil {
		t.Fatalf("NewWaveSurface: %v", err)
	}
	hull := newTestHull80kg(t)

	evalAtOrigin := func(origin [3]float64) (nt3dwater.Forces, box3d.Vec3) {
		t.Helper()
		sc := nt3d.NewScene()
		sp, err := ntbox3d.NewSpace(sc, ntbox3d.DefaultConfig())
		if err != nil {
			t.Fatalf("NewSpace: %v", err)
		}
		defer sp.Close()
		sp.SetWaterSurface(waves)

		boat, _ := sc.SetGeometry("boat", mustCuboid(t, 1.5, 0.7, 0.23))
		if err := sc.SetNodeOrigin(boat, origin); err != nil {
			t.Fatalf("SetNodeOrigin: %v", err)
		}
		_ = sc.SetTransform(boat, nt3dmath.Translation(nt3dmath.Vec3{Z: 0.02}))
		sdef := box3d.DefaultShapeDef()
		sdef.Density = float32(80.0 / (1.5 * 0.7 * 0.23))
		bind, _, err := sp.BindBox(boat, ntbox3d.Dynamic, sdef, nt3dmath.Vec3{X: 0.75, Y: 0.35, Z: 0.115})
		if err != nil {
			t.Fatalf("BindBox: %v", err)
		}
		if err := bind.AttachBuoyantHull(hull, nil); err != nil {
			t.Fatalf("AttachBuoyantHull: %v", err)
		}
		for range 15 {
			if err := sp.Step(); err != nil {
				t.Fatalf("Step: %v", err)
			}
		}
		angVel, err := bind.Body().AngularVelocity()
		if err != nil {
			t.Fatalf("AngularVelocity: %v", err)
		}
		return bind.LastWaterForces(), angVel
	}

	nearLoads, nearAngVel := evalAtOrigin([3]float64{0, 0, 0})
	farLoads, farAngVel := evalAtOrigin([3]float64{2.5e7, -1.4e7, 0})

	nearTorqueMag := math.Sqrt(float64(nearLoads.Torque.Dot(nearLoads.Torque)))
	farTorqueMag := math.Sqrt(float64(farLoads.Torque.Dot(farLoads.Torque)))
	if nearTorqueMag < 5.0 || farTorqueMag < 5.0 {
		t.Fatalf("expected non-zero Gerstner wave pitch/roll torque at 25,000 km: near=%.3f N·m, far=%.3f N·m",
			nearTorqueMag, farTorqueMag)
	}
	if math.Abs(farTorqueMag-nearTorqueMag) > 0.02*nearTorqueMag {
		t.Fatalf("25,000 km wave torque diverged from origin: near=%+v, far=%+v", nearLoads.Torque, farLoads.Torque)
	}
	if farAngVel.Length() < 0.05 || math.Abs(float64(farAngVel.X-nearAngVel.X)) > 1e-3 || math.Abs(float64(farAngVel.Y-nearAngVel.Y)) > 1e-3 {
		t.Fatalf("25,000 km angular response diverged from origin: near=%+v, far=%+v", nearAngVel, farAngVel)
	}

	// Also verify standalone WaterBodyState + BuoyantHull.Forces against oblique multi-wave
	// Gerstner dispersion at 25,000 km (exercising BodyState.Origin and ULP-scaled WaveSurface.AtWorld).
	obliqueWaves, err := nt3dwater.NewWaveSurface([]nt3dwater.GerstnerWave{
		{Direction: nt3dmath.Vec3{X: 1, Y: 0.35}, Wavelength: 5.2, Amplitude: 0.22, Phase: 0.4},
		{Direction: nt3dmath.Vec3{X: -0.4, Y: 1}, Wavelength: 3.1, Amplitude: 0.14, Phase: 1.7},
	}, 9.81)
	if err != nil {
		t.Fatalf("NewWaveSurface(oblique): %v", err)
	}
	sc := nt3d.NewScene()
	sp, err := ntbox3d.NewSpace(sc, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer sp.Close()
	boat, _ := sc.SetGeometry("standalone-boat", mustCuboid(t, 1.5, 0.7, 0.23))
	_ = sc.SetNodeOrigin(boat, [3]float64{2.5e7, -1.4e7, 0})
	_ = sc.SetTransform(boat, nt3dmath.Translation(nt3dmath.Vec3{X: 0.375, Y: -0.125, Z: 0.01}))
	bind, _, err := sp.BindBox(boat, ntbox3d.Dynamic, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 0.75, Y: 0.35, Z: 0.115})
	if err != nil {
		t.Fatalf("BindBox(standalone-boat): %v", err)
	}
	state, err := ntbox3d.WaterBodyState(bind.Body())
	if err != nil {
		t.Fatalf("WaterBodyState: %v", err)
	}
	if math.Abs(state.Origin[0]-(2.5e7+0.375)) > 1e-6 || math.Abs(state.Origin[1]-(-1.4e7-0.125)) > 1e-6 {
		t.Fatalf("WaterBodyState.Origin lost float64 precision: got %v", state.Origin)
	}
	if state.Transform[12] != 0 || state.Transform[13] != 0 || state.Transform[14] != 0 {
		t.Fatalf("expected zero-translation Transform alongside BodyState.Origin, got (%f, %f, %f)",
			state.Transform[12], state.Transform[13], state.Transform[14])
	}
	directLoads, err := hull.Forces(obliqueWaves, state, 1.25)
	if err != nil {
		t.Fatalf("hull.Forces(obliqueWaves) at 25,000 km: %v", err)
	}
	if directLoads.WetPoints == 0 || directLoads.Torque.Dot(directLoads.Torque) < 1.0 {
		t.Fatalf("expected wet probes and wave torque from standalone WaterBodyState at 25,000 km, got %+v", directLoads)
	}
}

// Shape buoyancy samples the water under each shape's float64 world position, so a slab 25,000 km
// from the origin still finds its analytic draft.
func TestLargeWorldShapeBuoyancy(t *testing.T) {
	sectorOrigin := [3]float64{2.5e7, -1.4e7, 0.0}
	scene, space, _ := newWaterSpace(t, nil)

	slabNode, err := scene.SetGeometry("planetary-slab", mustCuboid(t, 1, 1, 0.4))
	if err != nil {
		t.Fatalf("SetGeometry: %v", err)
	}
	if err := scene.SetNodeOrigin(slabNode, sectorOrigin); err != nil {
		t.Fatalf("SetNodeOrigin: %v", err)
	}
	if err := scene.SetTransform(slabNode, nt3dmath.Translation(nt3dmath.Vec3{X: 1.375, Y: -0.625, Z: 0.5})); err != nil {
		t.Fatalf("SetTransform: %v", err)
	}
	slab, _, err := space.BindBox(slabNode, ntbox3d.Dynamic, densityDef(400), nt3dmath.Vec3{X: 0.5, Y: 0.5, Z: 0.2})
	if err != nil {
		t.Fatalf("BindBox: %v", err)
	}
	cfg := ntbox3d.DefaultShapeBuoyancy()
	cfg.LinearDrag = 3
	if err := slab.AttachShapeBuoyancy(cfg, nil); err != nil {
		t.Fatalf("AttachShapeBuoyancy: %v", err)
	}
	stepN(t, space, 900)

	xf := slab.CurrentTransform()
	if math.Abs(float64(xf.P.Z)-0.04) > 0.004 {
		t.Fatalf("planetary slab rest height: got %.4f, want 0.0400", xf.P.Z)
	}
	if dx, dy := float64(xf.P.X)-(sectorOrigin[0]+1.375), float64(xf.P.Y)-(sectorOrigin[1]-0.625); math.Abs(dx) > 1e-3 || math.Abs(dy) > 1e-3 {
		t.Fatalf("planetary slab drifted sideways by (%.6f, %.6f) m", dx, dy)
	}
}

// A car on tires 25,000 km from the origin: the wheel casts, contact points and joint frames all
// work in float64 world positions, so it stands, drives and brakes exactly as it does at the origin.
func TestLargeWorldTires(t *testing.T) {
	sectorOrigin := [3]float64{2.5e7, -1.4e7, 0.0}
	scene, space := newTireSpace(t)

	groundNode, err := scene.SetGeometry("planetary-ground", mustCuboid(t, 400, 400, 1))
	if err != nil {
		t.Fatalf("SetGeometry(ground): %v", err)
	}
	if err := scene.SetNodeOrigin(groundNode, sectorOrigin); err != nil {
		t.Fatalf("SetNodeOrigin(ground): %v", err)
	}
	if err := scene.SetTransform(groundNode, nt3dmath.Translation(nt3dmath.Vec3{Z: -0.5})); err != nil {
		t.Fatalf("SetTransform(ground): %v", err)
	}
	if _, _, err := space.BindBox(groundNode, ntbox3d.Static, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 200, Y: 200, Z: 0.5}); err != nil {
		t.Fatalf("BindBox(ground): %v", err)
	}

	carNode, err := scene.SetGeometry("planetary-car", mustCuboid(t, 2, 1, 0.4))
	if err != nil {
		t.Fatalf("SetGeometry(car): %v", err)
	}
	if err := scene.SetNodeOrigin(carNode, sectorOrigin); err != nil {
		t.Fatalf("SetNodeOrigin(car): %v", err)
	}
	if err := scene.SetTransform(carNode, nt3dmath.Translation(nt3dmath.Vec3{X: 1.375, Y: -0.625, Z: 0.75})); err != nil {
		t.Fatalf("SetTransform(car): %v", err)
	}
	car, _, err := space.BindBox(carNode, ntbox3d.Dynamic, densityDef(500), nt3dmath.Vec3{X: 1.0, Y: 0.5, Z: 0.2})
	if err != nil {
		t.Fatalf("BindBox(car): %v", err)
	}
	var tires []*ntbox3d.Tire
	for i, m := range testCarMounts {
		cfg := ntbox3d.DefaultTireConfig()
		cfg.Mount = nt3dmath.Vec3{X: m[0], Y: m[1], Z: -0.1}
		tire, err := car.AttachTire(cfg)
		if err != nil {
			t.Fatalf("AttachTire(%d): %v", i, err)
		}
		tires = append(tires, tire)
	}

	stepN(t, space, 240)
	var load float64
	for i, tire := range tires {
		if !tire.Grounded() {
			t.Fatalf("tire %d found no ground at planetary coordinates", i)
		}
		cp := tire.ContactPoint()
		wantX := sectorOrigin[0] + 1.375 + float64(testCarMounts[i][0])
		wantY := sectorOrigin[1] - 0.625 + float64(testCarMounts[i][1])
		if math.Abs(cp.X-wantX) > 0.01 || math.Abs(cp.Y-wantY) > 0.01 || math.Abs(cp.Z) > 0.002 {
			t.Fatalf("tire %d contact at (%.3f, %.3f, %.4f), want (%.3f, %.3f, 0)", i, cp.X, cp.Y, cp.Z, wantX, wantY)
		}
		load += float64(tire.NormalForce())
	}
	if want := 400 * 9.81; math.Abs(load-want) > 0.01*want {
		t.Fatalf("tires carry %.0f N at planetary coordinates, want %.0f N", load, want)
	}
	parked := car.CurrentTransform().P
	if dx, dy := float64(parked.X)-(sectorOrigin[0]+1.375), float64(parked.Y)-(sectorOrigin[1]-0.625); math.Abs(dx) > 0.01 || math.Abs(dy) > 0.01 {
		t.Fatalf("parked planetary car crept by (%.4f, %.4f) m", dx, dy)
	}

	for _, tire := range tires {
		_ = tire.SetDriveForce(300)
	}
	stepN(t, space, 120)
	v, _ := car.Body().LinearVelocity()
	if want := 2 * (3 - 0.02*9.81); math.Abs(float64(v.X)-want) > 0.05*want || math.Abs(float64(v.Y)) > 0.02 {
		t.Fatalf("planetary car velocity after 2 s of drive: %+v, want about %.2f m/s along +X", v, want)
	}
}
