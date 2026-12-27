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

func newWaterSpace(t *testing.T, waves []nt3dwater.GerstnerWave) (*nt3d.Scene, *ntbox3d.Space, *nt3dwater.WaveSurface) {
	t.Helper()
	surface, err := nt3dwater.NewWaveSurface(waves, 9.81)
	if err != nil {
		t.Fatalf("NewWaveSurface: %v", err)
	}
	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	t.Cleanup(func() { _ = space.Close() })
	space.SetWaterSurface(surface)
	return scene, space, surface
}

func addNodeAt(t *testing.T, scene *nt3d.Scene, name string, pos nt3dmath.Vec3) nt3d.NodeID {
	t.Helper()
	node, err := scene.SetGeometry(name, mustCuboid(t, 0.2, 0.2, 0.2))
	if err != nil {
		t.Fatalf("SetGeometry(%s): %v", name, err)
	}
	if err := scene.SetTransform(node, nt3dmath.Translation(pos)); err != nil {
		t.Fatalf("SetTransform(%s): %v", name, err)
	}
	return node
}

func stepN(t *testing.T, space *ntbox3d.Space, n int) {
	t.Helper()
	for i := range n {
		if err := space.Step(); err != nil {
			t.Fatalf("Step %d: %v", i, err)
		}
	}
}

func densityDef(density float32) box3d.ShapeDef {
	def := box3d.DefaultShapeDef()
	def.Density = density
	return def
}

// Each supported shape type must settle at its analytic Archimedes draft in still water, which
// only happens if Box3D receives the right plane and the right centre of buoyancy.
func TestShapeBuoyancyArchimedesEquilibrium(t *testing.T) {
	scene, space, _ := newWaterSpace(t, nil)
	cfg := ntbox3d.DefaultShapeBuoyancy()
	cfg.LinearDrag = 3
	cfg.AngularDrag = 3

	// A 1 x 1 x 0.4 m slab at 400 kg/m^3 sinks 40% of its height: centre at 0.2 - 0.16 = +0.04 m.
	slabNode := addNodeAt(t, scene, "slab", nt3dmath.Vec3{Z: 0.5})
	slab, _, err := space.BindBox(slabNode, ntbox3d.Dynamic, densityDef(400), nt3dmath.Vec3{X: 0.5, Y: 0.5, Z: 0.2})
	if err != nil {
		t.Fatalf("BindBox: %v", err)
	}

	// A sphere and a level capsule at half the water's density float exactly half submerged.
	sphereNode := addNodeAt(t, scene, "sphere", nt3dmath.Vec3{X: 4, Z: 0.5})
	sphere, _, err := space.BindSphere(sphereNode, ntbox3d.Dynamic, densityDef(500), 0.3)
	if err != nil {
		t.Fatalf("BindSphere: %v", err)
	}
	capsuleNode := addNodeAt(t, scene, "capsule", nt3dmath.Vec3{X: 8, Z: 0.5})
	capsule, _, err := space.BindCapsule(capsuleNode, ntbox3d.Dynamic, densityDef(500), box3d.Capsule{
		Center1: box3d.Vec3{X: -0.4}, Center2: box3d.Vec3{X: 0.4}, Radius: 0.2,
	})
	if err != nil {
		t.Fatalf("BindCapsule: %v", err)
	}

	// The same slab as a shape offset 0.25 m above its body origin: the shape, not the body
	// origin, must find the waterline.
	offsetNode := addNodeAt(t, scene, "offset-slab", nt3dmath.Vec3{X: 12, Z: 0.3})
	offset, err := space.Bind(offsetNode, ntbox3d.Dynamic)
	if err != nil {
		t.Fatalf("Bind: %v", err)
	}
	offsetBox := box3d.NewBox(0.5, 0.5, 0.2)
	offsetBox.Center = box3d.Vec3{Z: 0.25}
	if _, err := offset.Body().CreateBoxShape(densityDef(400), offsetBox); err != nil {
		t.Fatalf("CreateBoxShape: %v", err)
	}

	for _, b := range []*ntbox3d.Binding{slab, sphere, capsule, offset} {
		if err := b.AttachShapeBuoyancy(cfg, nil); err != nil {
			t.Fatalf("AttachShapeBuoyancy: %v", err)
		}
	}
	if got, ok := slab.ShapeBuoyancy(); !ok || got != cfg {
		t.Fatalf("ShapeBuoyancy() = %+v, %v; want %+v, true", got, ok, cfg)
	}

	stepN(t, space, 900)

	for _, tc := range []struct {
		name  string
		bind  *ntbox3d.Binding
		wantZ float64
	}{
		{"slab", slab, 0.04},
		{"sphere", sphere, 0},
		{"capsule", capsule, 0},
		{"offset slab", offset, 0.04 - 0.25},
	} {
		xf := tc.bind.CurrentTransform()
		if math.Abs(float64(xf.P.Z)-tc.wantZ) > 0.004 {
			t.Errorf("%s rest height: got %.4f, want %.4f", tc.name, xf.P.Z, tc.wantZ)
		}
		if up := xf.Q.RotateVector(box3d.Vec3{Z: 1}); up.Z < 0.999 {
			t.Errorf("%s did not float level: up=%+v", tc.name, up)
		}
		if v, _ := tc.bind.Body().LinearVelocity(); v.Length() > 0.01 {
			t.Errorf("%s still moving at rest: v=%+v", tc.name, v)
		}
	}

	// Detaching removes the lift: the slab sinks.
	slab.DetachShapeBuoyancy()
	if _, ok := slab.ShapeBuoyancy(); ok {
		t.Fatalf("ShapeBuoyancy() still reports a config after DetachShapeBuoyancy")
	}
	stepN(t, space, 120)
	if z := slab.CurrentTransform().P.Z; z > -1.0 {
		t.Fatalf("detached slab did not sink: Z=%.3f", z)
	}
}

// On a travelling swell a floating body must ride the local surface, not the mean water level.
func TestShapeBuoyancyFollowsWaves(t *testing.T) {
	scene, space, surface := newWaterSpace(t, []nt3dwater.GerstnerWave{
		{Direction: nt3dmath.Vec3{X: 1}, Wavelength: 14, Amplitude: 0.35},
	})
	node := addNodeAt(t, scene, "float", nt3dmath.Vec3{Z: 0.2})
	bind, _, err := space.BindBox(node, ntbox3d.Dynamic, densityDef(300), nt3dmath.Vec3{X: 0.3, Y: 0.3, Z: 0.15})
	if err != nil {
		t.Fatalf("BindBox: %v", err)
	}
	cfg := ntbox3d.DefaultShapeBuoyancy()
	cfg.LinearDrag = 4
	if err := bind.AttachShapeBuoyancy(cfg, nil); err != nil {
		t.Fatalf("AttachShapeBuoyancy: %v", err)
	}

	stepN(t, space, 240) // settle onto the swell
	var sumErr, lowZ, highZ float64
	lowZ, highZ = math.Inf(1), math.Inf(-1)
	const samples = 900
	for range samples {
		stepN(t, space, 1)
		p := bind.CurrentTransform().P
		ws, err := surface.AtWorld(float64(p.X), float64(p.Y), space.Time())
		if err != nil {
			t.Fatalf("AtWorld: %v", err)
		}
		sumErr += math.Abs(float64(p.Z) - float64(ws.Position.Z))
		lowZ, highZ = math.Min(lowZ, float64(p.Z)), math.Max(highZ, float64(p.Z))
	}
	if mean := sumErr / samples; mean > 0.08 {
		t.Fatalf("float strayed from the wave surface: mean |dz| = %.3f m, want <= 0.08 m", mean)
	}
	if heave := highZ - lowZ; heave < 0.45 {
		t.Fatalf("float barely heaved on a 0.70 m swell: Z range %.3f m, want >= 0.45 m", heave)
	}
}

// Current is added to the surface's own fluid velocity, so drag carries a float downstream.
func TestShapeBuoyancyCurrentAndSleep(t *testing.T) {
	scene, space, _ := newWaterSpace(t, nil)

	drifterNode := addNodeAt(t, scene, "drifter", nt3dmath.Vec3{})
	drifter, _, err := space.BindSphere(drifterNode, ntbox3d.Dynamic, densityDef(500), 0.3)
	if err != nil {
		t.Fatalf("BindSphere: %v", err)
	}
	flow := ntbox3d.DefaultShapeBuoyancy()
	flow.Current = nt3dmath.Vec3{X: 1.5}
	if err := drifter.AttachShapeBuoyancy(flow, nil); err != nil {
		t.Fatalf("AttachShapeBuoyancy: %v", err)
	}

	// Two identical slabs in still water: only the one that allows sleep may fall asleep.
	awakeNode := addNodeAt(t, scene, "awake", nt3dmath.Vec3{Y: 5, Z: 0.04})
	awake, _, err := space.BindBox(awakeNode, ntbox3d.Dynamic, densityDef(400), nt3dmath.Vec3{X: 0.5, Y: 0.5, Z: 0.2})
	if err != nil {
		t.Fatalf("BindBox: %v", err)
	}
	if err := awake.AttachShapeBuoyancy(ntbox3d.DefaultShapeBuoyancy(), nil); err != nil {
		t.Fatalf("AttachShapeBuoyancy: %v", err)
	}
	sleepyNode := addNodeAt(t, scene, "sleepy", nt3dmath.Vec3{Y: 10, Z: 0.04})
	sleepy, _, err := space.BindBox(sleepyNode, ntbox3d.Dynamic, densityDef(400), nt3dmath.Vec3{X: 0.5, Y: 0.5, Z: 0.2})
	if err != nil {
		t.Fatalf("BindBox: %v", err)
	}
	still := ntbox3d.DefaultShapeBuoyancy()
	still.AllowSleep = true
	if err := sleepy.AttachShapeBuoyancy(still, nil); err != nil {
		t.Fatalf("AttachShapeBuoyancy: %v", err)
	}

	stepN(t, space, 600)

	v, _ := drifter.Body().LinearVelocity()
	if v.X < 1.2 || v.X > 1.55 || math.Abs(float64(v.Y)) > 0.05 {
		t.Fatalf("drifter did not take up the 1.5 m/s current: v=%+v", v)
	}
	if x := drifter.CurrentTransform().P.X; x < 8 {
		t.Fatalf("drifter only moved %.2f m downstream in 10 s", x)
	}
	if isAwake, _ := awake.Body().IsAwake(); !isAwake {
		t.Fatalf("a wet body fell asleep without AllowSleep")
	}
	if isAwake, _ := sleepy.Body().IsAwake(); isAwake {
		t.Fatalf("a resting body with AllowSleep never fell asleep")
	}
	// A sleeping body rests wherever its last bob left it, so allow it a centimetre.
	if dz := math.Abs(float64(awake.CurrentTransform().P.Z - sleepy.CurrentTransform().P.Z)); dz > 0.01 {
		t.Fatalf("AllowSleep changed the rest height by %.4f m", dz)
	}
}

func TestShapeBuoyancyShapeChangesAndUnsupportedShapes(t *testing.T) {
	scene, space, _ := newWaterSpace(t, nil)
	cfg := ntbox3d.DefaultShapeBuoyancy()
	cfg.LinearDrag = 3

	// Attach before the body has any shape: shapes created later must be picked up.
	node := addNodeAt(t, scene, "late", nt3dmath.Vec3{Z: 0.3})
	bind, err := space.Bind(node, ntbox3d.Dynamic)
	if err != nil {
		t.Fatalf("Bind: %v", err)
	}
	if err := bind.AttachShapeBuoyancy(cfg, nil); err != nil {
		t.Fatalf("AttachShapeBuoyancy: %v", err)
	}
	stepN(t, space, 5)
	slab, err := bind.Body().CreateBoxShape(densityDef(400), box3d.NewBox(0.5, 0.5, 0.2))
	if err != nil {
		t.Fatalf("CreateBoxShape: %v", err)
	}
	// A big sensor on the same body must not add lift.
	sensorDef := densityDef(0)
	sensorDef.IsSensor = true
	if _, err := bind.Body().CreateSphereShape(sensorDef, box3d.NewSphere(2)); err != nil {
		t.Fatalf("CreateSphereShape(sensor): %v", err)
	}
	stepN(t, space, 600)
	if z := bind.CurrentTransform().P.Z; math.Abs(float64(z)-0.04) > 0.004 {
		t.Fatalf("late-added slab rest height: got %.4f, want 0.0400", z)
	}

	// Swap the slab for a denser one mid-flight: the destroyed shape is dropped, the new one found.
	if err := slab.Destroy(true); err != nil {
		t.Fatalf("Destroy(slab): %v", err)
	}
	if _, err := bind.Body().CreateBoxShape(densityDef(800), box3d.NewBox(0.5, 0.5, 0.2)); err != nil {
		t.Fatalf("CreateBoxShape(dense): %v", err)
	}
	stepN(t, space, 900)
	// 80% submerged: centre at 0.2 - 0.32 = -0.12 m.
	if z := bind.CurrentTransform().P.Z; math.Abs(float64(z)+0.12) > 0.004 {
		t.Fatalf("replacement slab rest height: got %.4f, want -0.1200", z)
	}

	// Mesh, height-field and compound shapes cannot float.
	hfNode := addNodeAt(t, scene, "seabed", nt3dmath.Vec3{Z: -30})
	_, hfShape, err := space.BindHeightField(hfNode, box3d.DefaultShapeDef(), nt3d.Heightfield{
		NX: 3, NY: 3, MinX: -1, MaxX: 1, MinY: -1, MaxY: 1,
		Sampler: func(_, _ float32) float32 { return 0 },
	})
	if err != nil {
		t.Fatalf("BindHeightField: %v", err)
	}
	if err := ntbox3d.ApplyShapeBuoyancy(hfShape, space.WaterSurface(), space.Time(), cfg); !errors.Is(err, box3d.ErrShapeTypeMismatch) {
		t.Fatalf("ApplyShapeBuoyancy(height field): got %v, want ErrShapeTypeMismatch", err)
	}
}

// ApplyShapeBuoyancy drives a plain box3d.World to the same draft as an attached binding.
func TestApplyShapeBuoyancyStandalone(t *testing.T) {
	scene, space, surface := newWaterSpace(t, nil)
	node := addNodeAt(t, scene, "manual", nt3dmath.Vec3{Z: 0.5})
	bind, shape, err := space.BindBox(node, ntbox3d.Dynamic, densityDef(400), nt3dmath.Vec3{X: 0.5, Y: 0.5, Z: 0.2})
	if err != nil {
		t.Fatalf("BindBox: %v", err)
	}
	cfg := ntbox3d.DefaultShapeBuoyancy()
	cfg.LinearDrag = 3
	for i := range 900 {
		if err := ntbox3d.ApplyShapeBuoyancy(shape, surface, space.Time(), cfg); err != nil {
			t.Fatalf("ApplyShapeBuoyancy %d: %v", i, err)
		}
		stepN(t, space, 1)
	}
	if z := bind.CurrentTransform().P.Z; math.Abs(float64(z)-0.04) > 0.004 {
		t.Fatalf("standalone rest height: got %.4f, want 0.0400", z)
	}

	if err := ntbox3d.ApplyShapeBuoyancy(shape, nil, 0, cfg); !errors.Is(err, ntbox3d.ErrNilSurface) {
		t.Fatalf("nil surface: got %v, want ErrNilSurface", err)
	}
	if err := ntbox3d.ApplyShapeBuoyancy(shape, surface, math.NaN(), cfg); !errors.Is(err, box3d.ErrNonFinite) {
		t.Fatalf("NaN time: got %v, want ErrNonFinite", err)
	}
	if err := ntbox3d.ApplyShapeBuoyancy(shape, failingSurface{}, 0, cfg); err == nil {
		t.Fatalf("failing surface: expected an error")
	}
	if err := ntbox3d.ApplyShapeBuoyancy(box3d.Shape{}, surface, 0, cfg); err == nil {
		t.Fatalf("zero shape: expected an error")
	}
}

type tiltedDownSurface struct{}

func (tiltedDownSurface) AtWorld(_, _, _ float64) (nt3dwater.WaveSample, error) {
	return nt3dwater.WaveSample{Normal: nt3dmath.Vec3{Z: -1}}, nil
}

func TestShapeBuoyancyValidationAndAtomicStep(t *testing.T) {
	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	defer space.Close()
	flat, err := nt3dwater.NewWaveSurface(nil, 9.81)
	if err != nil {
		t.Fatalf("NewWaveSurface: %v", err)
	}
	good := ntbox3d.DefaultShapeBuoyancy()

	staticNode := addNodeAt(t, scene, "pier", nt3dmath.Vec3{X: -20})
	staticBind, _, err := space.BindBox(staticNode, ntbox3d.Static, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 1, Y: 1, Z: 1})
	if err != nil {
		t.Fatalf("BindBox(static): %v", err)
	}
	if err := staticBind.AttachShapeBuoyancy(good, flat); !errors.Is(err, ntbox3d.ErrNotDynamic) {
		t.Fatalf("AttachShapeBuoyancy on Static: got %v, want ErrNotDynamic", err)
	}

	node := addNodeAt(t, scene, "crate", nt3dmath.Vec3{Z: 0.04})
	bind, _, err := space.BindBox(node, ntbox3d.Dynamic, densityDef(400), nt3dmath.Vec3{X: 0.5, Y: 0.5, Z: 0.2})
	if err != nil {
		t.Fatalf("BindBox: %v", err)
	}
	nan := float32(math.NaN())
	for name, tc := range map[string]struct {
		mutate func(*ntbox3d.ShapeBuoyancy)
		want   error
	}{
		"negative density":   {func(c *ntbox3d.ShapeBuoyancy) { c.Density = -1 }, ntbox3d.ErrInvalidConfig},
		"NaN density":        {func(c *ntbox3d.ShapeBuoyancy) { c.Density = nan }, box3d.ErrNonFinite},
		"negative drag":      {func(c *ntbox3d.ShapeBuoyancy) { c.LinearDrag = -0.1 }, ntbox3d.ErrInvalidConfig},
		"huge angular drag":  {func(c *ntbox3d.ShapeBuoyancy) { c.AngularDrag = 1e9 }, ntbox3d.ErrInvalidConfig},
		"infinite current":   {func(c *ntbox3d.ShapeBuoyancy) { c.Current.Y = float32(math.Inf(1)) }, box3d.ErrNonFinite},
		"supersonic current": {func(c *ntbox3d.ShapeBuoyancy) { c.Current.X = 1e7 }, ntbox3d.ErrInvalidConfig},
	} {
		cfg := good
		tc.mutate(&cfg)
		if err := bind.AttachShapeBuoyancy(cfg, flat); !errors.Is(err, tc.want) {
			t.Errorf("%s: got %v, want %v", name, err, tc.want)
		}
	}
	if _, ok := bind.ShapeBuoyancy(); ok {
		t.Fatalf("a rejected config was attached")
	}

	// No surface on the binding or the Space: Step fails before anything moves.
	if err := bind.AttachShapeBuoyancy(good, nil); err != nil {
		t.Fatalf("AttachShapeBuoyancy: %v", err)
	}
	if err := space.Step(); !errors.Is(err, ntbox3d.ErrNilSurface) {
		t.Fatalf("Step without a surface: got %v, want ErrNilSurface", err)
	}
	if space.Tick() != 0 {
		t.Fatalf("Tick advanced on a failed Step: %d", space.Tick())
	}
	space.SetWaterSurface(flat)
	stepN(t, space, 30)

	// A second binding whose surface fails, or returns a normal pointing down, aborts the Step
	// without advancing the tick or the first binding's interpolation state.
	badNode := addNodeAt(t, scene, "bad", nt3dmath.Vec3{X: 6})
	badBind, _, err := space.BindBox(badNode, ntbox3d.Dynamic, densityDef(400), nt3dmath.Vec3{X: 0.5, Y: 0.5, Z: 0.2})
	if err != nil {
		t.Fatalf("BindBox(bad): %v", err)
	}
	for name, surface := range map[string]nt3dwater.Surface{
		"failing": failingSurface{},
		"upside":  tiltedDownSurface{},
	} {
		if err := badBind.AttachShapeBuoyancy(good, surface); err != nil {
			t.Fatalf("AttachShapeBuoyancy(%s): %v", name, err)
		}
		tick, prev, curr := space.Tick(), bind.PreviousTransform(), bind.CurrentTransform()
		if err := space.Step(); err == nil {
			t.Fatalf("%s surface: expected Step to fail", name)
		}
		if space.Tick() != tick || bind.PreviousTransform() != prev || bind.CurrentTransform() != curr {
			t.Fatalf("%s surface: failed Step changed tick or poses", name)
		}
	}
	badBind.DetachShapeBuoyancy()
	stepN(t, space, 5)

	// Steady state makes no heap allocations.
	allocs := testing.AllocsPerRun(20, func() {
		if err := space.Step(); err != nil {
			t.Fatalf("Step in alloc check: %v", err)
		}
	})
	if !raceEnabled {
		maxAllocs := 0.0
		if runtime.GOOS == "js" {
			maxAllocs = 24.0 // syscall/js boxes the arguments of every call into the WASM module
		}
		if allocs > maxAllocs {
			t.Fatalf("expected <= %.0f steady-state allocations per Step with shape buoyancy on %s, got %.1f",
				maxAllocs, runtime.GOOS, allocs)
		}
	}

	// Unbinding drops the attachment; a closed binding refuses a new one.
	if err := space.Unbind(node); err != nil {
		t.Fatalf("Unbind: %v", err)
	}
	if _, ok := bind.ShapeBuoyancy(); ok {
		t.Fatalf("Unbind left shape buoyancy attached")
	}
	if err := bind.AttachShapeBuoyancy(good, flat); !errors.Is(err, ntbox3d.ErrClosed) {
		t.Fatalf("AttachShapeBuoyancy after Unbind: got %v, want ErrClosed", err)
	}
	var nilBind *ntbox3d.Binding
	nilBind.DetachShapeBuoyancy()
	if _, ok := nilBind.ShapeBuoyancy(); ok {
		t.Fatalf("nil binding reports shape buoyancy")
	}
}
