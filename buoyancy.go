package ntbox3d

import (
	"fmt"
	"math"
	"slices"

	box3d "nimbleterminal.dev/box3d-go"
	nt3dmath "nimbleterminal.dev/nt3d/math"
	nt3dwater "nimbleterminal.dev/nt3d/water"
)

// maxWaterSpeed bounds the fluid velocity handed to Box3D (m/s). It sits well inside Box3D's own
// input limit so a surface that passes validation here can never be rejected mid-Step.
const maxWaterSpeed = 1.0e5

// ShapeBuoyancy configures Box3D's built-in buoyancy (box3d.Shape.ApplyBuoyancy) for the collision
// shapes of a Dynamic binding. Where a BuoyantHull approximates a hull with hand-placed probes,
// shape buoyancy clips each sphere, capsule, and hull shape exactly against the water, so it needs
// no authoring and stays correct at any orientation. It has no planing lift, no per-axis drag, and
// no load telemetry; use a BuoyantHull where a craft needs those.
type ShapeBuoyancy struct {
	// Density is the fluid density in kg/m^3 (about 1000 for fresh water, 1025 for sea water).
	// A shape floats when its own density is lower. Lower it to make a shape behave as porous.
	Density float32

	// LinearDrag and AngularDrag are drag coefficients in 1/s, scaled by the displaced mass.
	// Box3D clamps both internally so drag never reverses a velocity within one step.
	LinearDrag  float32
	AngularDrag float32

	// Current is a world-space flow velocity (m/s) added to the surface's own fluid velocity.
	Current nt3dmath.Vec3

	// AllowSleep lets a floating body that has come to rest fall asleep and stay asleep. By default
	// a wet shape keeps its body awake, matching BuoyantHull, so a rising swell always moves it.
	// Set it for still water; wake the bodies yourself when the water changes.
	AllowSleep bool
}

// DefaultShapeBuoyancy returns fresh-water buoyancy with moderate drag.
func DefaultShapeBuoyancy() ShapeBuoyancy {
	return ShapeBuoyancy{Density: 1000, LinearDrag: 1.0, AngularDrag: 1.0}
}

func validateShapeBuoyancy(cfg ShapeBuoyancy) error {
	if !isFinite32(cfg.Density) || !isFinite32(cfg.LinearDrag) || !isFinite32(cfg.AngularDrag) || !isFiniteNTVec3(cfg.Current) {
		return box3d.ErrNonFinite
	}
	if cfg.Density < 0 || cfg.Density > 1.0e9 || cfg.LinearDrag < 0 || cfg.LinearDrag > 1.0e6 ||
		cfg.AngularDrag < 0 || cfg.AngularDrag > 1.0e6 {
		return fmt.Errorf("%w: shape buoyancy density or drag out of range", ErrInvalidConfig)
	}
	if math.Abs(float64(cfg.Current.X)) > maxWaterSpeed || math.Abs(float64(cfg.Current.Y)) > maxWaterSpeed ||
		math.Abs(float64(cfg.Current.Z)) > maxWaterSpeed {
		return fmt.Errorf("%w: shape buoyancy current too fast", ErrInvalidConfig)
	}
	return nil
}

// waterPlane is the local tangent plane of a water surface under one shape, plus the fluid velocity there.
type waterPlane struct {
	normal   box3d.Vec3
	point    box3d.Pos
	velocity box3d.Vec3
}

// sampleWaterPlane evaluates surface under the world point at and returns its tangent plane there.
// Box3D's buoyancy works against a plane, so a wave surface is approximated per shape by the plane
// touching it directly above (or below) the shape's centroid.
func sampleWaterPlane(surface nt3dwater.Surface, at box3d.Pos, time float64, current nt3dmath.Vec3) (waterPlane, error) {
	x, y := float64(at.X), float64(at.Y)
	sample, err := surface.AtWorld(x, y, time)
	if err != nil {
		return waterPlane{}, err
	}
	n := sample.Normal
	vel := sample.Velocity.Add(current)
	if !isFiniteNTVec3(n) || !isFiniteNTVec3(vel) || !isFinite32(sample.Position.Z) {
		return waterPlane{}, box3d.ErrNonFinite
	}
	lenSq := float64(n.X)*float64(n.X) + float64(n.Y)*float64(n.Y) + float64(n.Z)*float64(n.Z)
	if lenSq < 1.0e-8 || lenSq > 1.0e8 || n.Z <= 0 {
		return waterPlane{}, fmt.Errorf("%w: water surface normal must point up", ErrInvalidConfig)
	}
	if math.Abs(float64(vel.X)) > maxWaterSpeed || math.Abs(float64(vel.Y)) > maxWaterSpeed || math.Abs(float64(vel.Z)) > maxWaterSpeed {
		return waterPlane{}, fmt.Errorf("%w: water surface velocity too fast", ErrInvalidConfig)
	}
	inv := float32(1 / math.Sqrt(lenSq))
	return waterPlane{
		normal: box3d.Vec3{X: n.X * inv, Y: n.Y * inv, Z: n.Z * inv},
		// Keep the caller's full-precision XY (float64 under -tags=box3d_double); only the wave
		// height comes from the float32 sample, and it is small next to the mean water level.
		point:    box3d.Pos{X: at.X, Y: at.Y, Z: box3d.PosScalar(sample.Position.Z)},
		velocity: ToBoxVec3(vel),
	}, nil
}

// buoyantShapeType reports whether Box3D can compute a submerged volume for t.
func buoyantShapeType(t box3d.ShapeType) bool {
	return t == box3d.SphereShape || t == box3d.CapsuleShape || t == box3d.HullShape
}

// ApplyShapeBuoyancy applies cfg to one shape against surface at time (in seconds), for callers
// that manage a box3d.World without a Space. Call it once per step for every shape that should
// float. It samples surface under the shape's centroid and hands Box3D the tangent plane there.
//
// Only sphere, capsule, and hull shapes float; any other type returns box3d.ErrShapeTypeMismatch.
// Box3D applies nothing before the world's first step, to a body that is not an enabled
// DynamicBody, or to a shape that is entirely above the water.
func ApplyShapeBuoyancy(shape box3d.Shape, surface nt3dwater.Surface, time float64, cfg ShapeBuoyancy) error {
	if surface == nil {
		return ErrNilSurface
	}
	if err := validateShapeBuoyancy(cfg); err != nil {
		return err
	}
	if !isFinite64(time) {
		return box3d.ErrNonFinite
	}
	shapeType, err := shape.Type()
	if err != nil {
		return err
	}
	if !buoyantShapeType(shapeType) {
		return box3d.ErrShapeTypeMismatch
	}
	body, err := shape.Body()
	if err != nil {
		return err
	}
	mass, err := shape.ComputeMassData()
	if err != nil {
		return err
	}
	at, err := body.WorldPoint(mass.Center)
	if err != nil {
		return err
	}
	plane, err := sampleWaterPlane(surface, at, time, cfg.Current)
	if err != nil {
		return err
	}
	return shape.ApplyBuoyancy(plane.normal, plane.point, cfg.Density, plane.velocity, cfg.LinearDrag, cfg.AngularDrag, !cfg.AllowSleep)
}

// buoyantShape is one floating shape of a binding: its handle, its centroid in the body frame,
// and the water plane evaluated for the step in progress.
type buoyantShape struct {
	shape box3d.Shape
	local box3d.Vec3
	plane waterPlane
}

// shapeBuoyancyState is a binding's attached shape buoyancy.
type shapeBuoyancyState struct {
	cfg     ShapeBuoyancy
	surface nt3dwater.Surface

	// shapes caches the body's floating shapes and their centroids. all is the body's complete
	// shape list as of the last scan; shapes is rebuilt whenever the live list differs from it.
	shapes  []buoyantShape
	all     []box3d.Shape
	scratch []box3d.Shape
	scanned bool

	// pending is how many of shapes carry a plane for the step in progress (zero when skipped).
	pending int
}

func (st *shapeBuoyancyState) effectiveSurface(space *Space) nt3dwater.Surface {
	if st.surface != nil {
		return st.surface
	}
	if space != nil {
		return space.waterSurface
	}
	return nil
}

// refresh rebuilds the cached floating-shape list when body's shapes changed since the last scan.
// Listing the shapes is the one Box3D query here that never allocates, so it runs every step.
func (st *shapeBuoyancyState) refresh(body box3d.Body) error {
	var err error
	st.scratch, err = body.AppendShapes(st.scratch[:0])
	if err != nil {
		return err
	}
	if st.scanned && slices.Equal(st.scratch, st.all) {
		return nil
	}
	st.shapes = st.shapes[:0]
	for _, shape := range st.scratch {
		shapeType, err := shape.Type()
		if err != nil {
			return err
		}
		if !buoyantShapeType(shapeType) {
			continue
		}
		if sensor, err := shape.IsSensor(); err != nil {
			return err
		} else if sensor {
			continue
		}
		mass, err := shape.ComputeMassData()
		if err != nil {
			return err
		}
		st.shapes = append(st.shapes, buoyantShape{shape: shape, local: mass.Center})
	}
	st.all = append(st.all[:0], st.scratch...)
	st.scanned = true
	return nil
}

// evaluate samples the water under every floating shape of body, posed at xf, without touching
// Box3D state, so a failing surface aborts Step before anything is applied.
func (st *shapeBuoyancyState) evaluate(space *Space, body box3d.Body, xf box3d.Transform, time float64) error {
	st.pending = 0
	surface := st.effectiveSurface(space)
	if surface == nil {
		return ErrNilSurface
	}
	if err := st.refresh(body); err != nil {
		return err
	}
	for i := range st.shapes {
		plane, err := sampleWaterPlane(surface, xf.TransformPoint(st.shapes[i].local), time, st.cfg.Current)
		if err != nil {
			return err
		}
		st.shapes[i].plane = plane
	}
	st.pending = len(st.shapes)
	return nil
}

// apply hands the planes from evaluate to Box3D.
func (st *shapeBuoyancyState) apply() error {
	for i := range st.pending {
		bs := &st.shapes[i]
		if err := bs.shape.ApplyBuoyancy(bs.plane.normal, bs.plane.point, st.cfg.Density, bs.plane.velocity,
			st.cfg.LinearDrag, st.cfg.AngularDrag, !st.cfg.AllowSleep); err != nil {
			return err
		}
	}
	return nil
}

// AttachShapeBuoyancy makes every sphere, capsule, and hull shape on a Dynamic binding float:
// each Space.Step() clips those shapes against the water and applies Box3D's buoyancy and drag.
// Box and rock hulls count as hull shapes; sensors and mesh, height-field, and compound shapes are
// ignored. Shapes added to or removed from the body later are picked up automatically.
// If surface is nil, Space.WaterSurface() is used on each step.
//
// A wave surface is flattened per shape to the plane touching it over that shape's centroid, so a
// body spanning several wave crests should be built from several shapes. Shape buoyancy and a
// BuoyantHull may be attached to the same binding; their loads add, so let only one of them carry
// the weight. Box3D applies no buoyancy on the first Step of a new world.
//
// Step validates every sampled plane before it changes anything, but Box3D adds buoyancy straight
// into a body's force accumulator, so unlike BuoyantHull loads it cannot be taken back if a later
// part of the same Step fails.
func (b *Binding) AttachShapeBuoyancy(cfg ShapeBuoyancy, surface nt3dwater.Surface) error {
	if !b.IsValid() {
		return ErrClosed
	}
	if b.mode != Dynamic {
		return ErrNotDynamic
	}
	if err := validateShapeBuoyancy(cfg); err != nil {
		return err
	}
	b.shapeBuoyancy = &shapeBuoyancyState{cfg: cfg, surface: surface}
	return nil
}

// DetachShapeBuoyancy removes any shape buoyancy previously attached to b.
func (b *Binding) DetachShapeBuoyancy() {
	if b == nil {
		return
	}
	b.shapeBuoyancy = nil
}

// ShapeBuoyancy returns the shape buoyancy attached to b and whether there is one.
func (b *Binding) ShapeBuoyancy() (ShapeBuoyancy, bool) {
	if b == nil || b.shapeBuoyancy == nil {
		return ShapeBuoyancy{}, false
	}
	return b.shapeBuoyancy.cfg, true
}
