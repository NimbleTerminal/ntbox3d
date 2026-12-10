package ntbox3d

import (
	"fmt"
	"slices"

	box3d "nimbleterminal.dev/box3d-go"
	"nimbleterminal.dev/nt3d"
	nt3dmath "nimbleterminal.dev/nt3d/math"
	nt3dwater "nimbleterminal.dev/nt3d/water"
)

// Mode controls how a bound nt3d.Scene node synchronizes with its Box3D rigid body.
type Mode uint8

const (
	// Static sets the Box3D body pose once from the Scene node at bind time.
	Static Mode = iota
	// Kinematic pushes the Scene node's world pose into Box3D as a velocity target each fixed tick.
	Kinematic
	// Dynamic simulates the body in Box3D and writes its pose back into the Scene node.
	Dynamic
)

// String returns a human-readable name for m.
func (m Mode) String() string {
	switch m {
	case Static:
		return "Static"
	case Kinematic:
		return "Kinematic"
	case Dynamic:
		return "Dynamic"
	default:
		return fmt.Sprintf("Mode(%d)", uint8(m))
	}
}

// BodyType returns the corresponding box3d.BodyType for m.
func (m Mode) BodyType() (box3d.BodyType, error) {
	switch m {
	case Static:
		return box3d.StaticBody, nil
	case Kinematic:
		return box3d.KinematicBody, nil
	case Dynamic:
		return box3d.DynamicBody, nil
	default:
		return 0, ErrInvalidMode
	}
}

// Config configures a Space. Always start from DefaultConfig().
type Config struct {
	// Gravity in m/s^2. DefaultConfig sets Z-up Earth gravity (0, 0, -9.81).
	Gravity nt3dmath.Vec3

	// TimeStep is the fixed physics step duration in seconds (default 1/60).
	TimeStep float32

	// SubSteps is the Box3D Soft Step solver substep count per fixed tick (default 4).
	SubSteps int

	// WorkerCount sets Box3D's internal worker count (default 1, clamped to box3d.MaxWorkers).
	WorkerCount int

	// WorldDef holds underlying Box3D world parameters (ContactHertz, MaximumLinearSpeed,
	// EnableSleep, etc.). Gravity and WorkerCount on Config override WorldDef.Gravity and
	// WorldDef.WorkerCount when NewSpace is called.
	WorldDef box3d.WorldDef

	initialized bool
}

// DefaultConfig returns standard Z-up MKS configuration (60 Hz fixed tick, 4 substeps,
// gravity (0, 0, -9.81) m/s^2).
func DefaultConfig() Config {
	wdef := box3d.DefaultWorldDef()
	gravity := nt3dmath.Vec3{X: 0, Y: 0, Z: -9.81}
	wdef.Gravity = ToBoxVec3(gravity)
	wdef.WorkerCount = 1
	return Config{
		Gravity:     gravity,
		TimeStep:    1.0 / 60.0,
		SubSteps:    4,
		WorkerCount: 1,
		WorldDef:    wdef,
		initialized: true,
	}
}

// Binding links a single nt3d.NodeID in a Scene to a Box3D rigid body.
type Binding struct {
	space *Space
	node  nt3d.NodeID
	body  box3d.Body
	mode  Mode

	scale    nt3dmath.Vec3
	prevPose box3d.Transform
	currPose box3d.Transform

	// Kinematic interpolation bookkeeping so InterpolateScene(alpha) never
	// corrupts subsequent fixed-step kinematic target reads when the caller
	// leaves a kinematic node untouched on the next tick.
	trueLocal        nt3dmath.Mat4
	lastWrittenLocal nt3dmath.Mat4
	isInterpolated   bool

	// Per-step scratch fields used during two-phase validation before mutating Box3D state.
	pendingTarget     box3d.Transform
	pendingScale      nt3dmath.Vec3
	pendingWaterLoads nt3dwater.Forces

	// Optional attached water force provider (Dynamic bindings only).
	hull            *nt3dwater.BuoyantHull
	waterSurface    nt3dwater.Surface
	lastWaterForces nt3dwater.Forces

	unbound bool
}

// Node returns the bound nt3d.Scene NodeID.
func (b *Binding) Node() nt3d.NodeID { return b.node }

// Body returns the underlying box3d.Body handle.
func (b *Binding) Body() box3d.Body { return b.body }

// Mode returns the binding's synchronization mode (Static, Kinematic, or Dynamic).
func (b *Binding) Mode() Mode { return b.mode }

// Scale returns the node's preserved positive per-axis visual scale.
func (b *Binding) Scale() nt3dmath.Vec3 { return b.scale }

// PreviousTransform returns the body's world-space rigid pose prior to the most recent Step.
func (b *Binding) PreviousTransform() box3d.Transform { return b.prevPose }

// CurrentTransform returns the body's world-space rigid pose as of the most recent Step (or Bind/Teleport).
func (b *Binding) CurrentTransform() box3d.Transform { return b.currPose }

// IsValid reports whether b is still bound in an open Space with a live Box3D body.
func (b *Binding) IsValid() bool {
	return b != nil && !b.unbound && b.space != nil && !b.space.closed && b.body.IsValid()
}

// SetMode changes b's synchronization Mode and updates its underlying Box3D BodyType
// (Static, Kinematic, or Dynamic). Bodies carrying static-only shapes (Mesh, HeightField,
// Compound) reject Kinematic/Dynamic transitions with box3d.ErrStaticBodyRequired.
func (b *Binding) SetMode(mode Mode) error {
	if !b.IsValid() {
		return ErrClosed
	}
	bodyType, err := mode.BodyType()
	if err != nil {
		return err
	}
	if b.mode == mode {
		return nil
	}
	if err := b.body.SetType(bodyType); err != nil {
		return err
	}

	s := b.space
	if b.mode == Kinematic && b.isInterpolated {
		if snap, exists := s.scene.Node(b.node); exists && snap.Local == b.lastWrittenLocal {
			_ = s.scene.SetTransform(b.node, b.trueLocal)
		}
		b.isInterpolated = false
	}

	wasActive := b.mode == Kinematic || b.mode == Dynamic
	nowActive := mode == Kinematic || mode == Dynamic
	b.mode = mode

	if wasActive && !nowActive {
		if idx := slices.Index(s.activeBindings, b); idx >= 0 {
			s.activeBindings = slices.Delete(s.activeBindings, idx, idx+1)
			s.activeBodies = slices.Delete(s.activeBodies, idx, idx+1)
			s.activeTransforms = slices.Delete(s.activeTransforms, idx, idx+1)
		}
	} else if !wasActive && nowActive {
		if xf, err := b.body.Transform(); err == nil {
			b.prevPose = xf
			b.currPose = xf
		}
		s.activeBindings = append(s.activeBindings, b)
		s.activeBodies = append(s.activeBodies, b.body)
		s.activeTransforms = append(s.activeTransforms, b.currPose)
	}
	return nil
}

// Teleport immediately repositions the bound body to xf, resets both interpolation
// states (PreviousTransform and CurrentTransform) to xf so no one-frame interpolation
// streak occurs, and writes the new pose (preserving visual scale) into the Scene.
func (b *Binding) Teleport(xf box3d.Transform) error {
	if !b.IsValid() {
		return ErrClosed
	}
	if err := b.body.SetTransform(xf.P, xf.Q); err != nil {
		return err
	}
	b.prevPose = xf
	b.currPose = xf
	b.isInterpolated = false
	_, err := b.space.writeNodeWorldPose(b.node, xf, b.scale)
	return err
}

// Space owns a Box3D physics world synchronized to an nt3d.Scene on numbered fixed ticks.
// Like nt3d.Scene, a Space must be mutated and stepped from a single goroutine.
type Space struct {
	scene    *nt3d.Scene
	world    box3d.World
	dt       float32
	subSteps int
	tick     uint64

	waterSurface nt3dwater.Surface

	bindings map[nt3d.NodeID]*Binding
	byBody   map[box3d.Body]*Binding
	ordered  []*Binding

	// Dense ordered slices of active (Kinematic + Dynamic) bindings so Step()
	// pulls all updated transforms in a single zero-allocation CGo call.
	activeBindings   []*Binding
	activeBodies     []box3d.Body
	activeTransforms []box3d.Transform

	closed bool
}

// NewSpace creates a Box3D world bound to scene using cfg.
// Callers must call Space.Close when finished to release native C memory.
func NewSpace(scene *nt3d.Scene, cfg Config) (*Space, error) {
	if scene == nil {
		return nil, ErrNilScene
	}
	if !cfg.initialized {
		return nil, box3d.ErrUninitializedDef
	}
	if !isFiniteNTVec3(cfg.Gravity) || !isFinite32(cfg.TimeStep) {
		return nil, box3d.ErrNonFinite
	}
	if cfg.TimeStep < 1.0e-6 || cfg.SubSteps < 1 || cfg.SubSteps > box3d.MaxSubsteps {
		return nil, ErrInvalidConfig
	}
	if cfg.WorkerCount < 0 || cfg.WorkerCount > box3d.MaxWorkers {
		return nil, ErrInvalidConfig
	}

	wdef := cfg.WorldDef
	wdef.Gravity = ToBoxVec3(cfg.Gravity)
	wdef.WorkerCount = cfg.WorkerCount
	if wdef.CreateDebugShape == nil {
		wdef.CreateDebugShape = CreateDebugShape
		if wdef.DestroyDebugShape == nil {
			wdef.DestroyDebugShape = DestroyDebugShape
		}
	}

	world, err := box3d.NewWorld(wdef)
	if err != nil {
		return nil, err
	}

	return &Space{
		scene:    scene,
		world:    world,
		dt:       cfg.TimeStep,
		subSteps: cfg.SubSteps,
		bindings: make(map[nt3d.NodeID]*Binding),
		byBody:   make(map[box3d.Body]*Binding),
	}, nil
}

// Close destroys the underlying Box3D world and invalidates all bindings.
// Calling Close more than once is a safe no-op.
func (s *Space) Close() error {
	if s == nil || s.closed {
		return nil
	}
	s.closed = true
	for _, b := range s.ordered {
		b.unbound = true
		b.hull = nil
		b.waterSurface = nil
	}
	s.bindings = nil
	s.byBody = nil
	s.ordered = nil
	s.activeBindings = nil
	s.activeBodies = nil
	s.activeTransforms = nil
	return s.world.Destroy()
}

// IsClosed reports whether Close has been called on s.
func (s *Space) IsClosed() bool { return s == nil || s.closed }

// Scene returns the nt3d.Scene associated with s.
func (s *Space) Scene() *nt3d.Scene { return s.scene }

// World returns the underlying box3d.World handle.
func (s *Space) World() box3d.World { return s.world }

// TimeStep returns the fixed step duration in seconds.
func (s *Space) TimeStep() float32 { return s.dt }

// SubSteps returns the solver substep count per fixed step.
func (s *Space) SubSteps() int { return s.subSteps }

// Tick returns the number of completed fixed simulation steps since NewSpace.
func (s *Space) Tick() uint64 { return s.tick }

// Time returns the elapsed simulation time in seconds (Tick() * TimeStep()).
func (s *Space) Time() float64 { return float64(s.tick) * float64(s.dt) }

// SetWaterSurface sets the default water surface used by Dynamic bindings with
// an attached BuoyantHull that did not specify a per-binding surface override.
func (s *Space) SetWaterSurface(surface nt3dwater.Surface) {
	s.waterSurface = surface
}

// WaterSurface returns the default water surface configured on s, or nil.
func (s *Space) WaterSurface() nt3dwater.Surface {
	return s.waterSurface
}

// BindingCount returns the number of currently bound Scene nodes.
func (s *Space) BindingCount() int { return len(s.ordered) }

// Bindings returns a snapshot slice of all currently bound nodes in creation order.
func (s *Space) Bindings() []*Binding {
	if s.closed {
		return nil
	}
	return slices.Clone(s.ordered)
}

// Binding looks up the Binding for node, if currently bound.
func (s *Space) Binding(node nt3d.NodeID) (*Binding, bool) {
	if s.closed {
		return nil, false
	}
	b, ok := s.bindings[node]
	return b, ok
}

// BindingForBody resolves a Box3D Body handle back to its bound Scene Binding in O(1) time.
func (s *Space) BindingForBody(body box3d.Body) (*Binding, bool) {
	if s.closed {
		return nil, false
	}
	b, ok := s.byBody[body]
	if !ok || !b.IsValid() {
		return nil, false
	}
	return b, true
}

// BindingForShape resolves a Box3D Shape handle back to its parent Body's Scene Binding.
func (s *Space) BindingForShape(shape box3d.Shape) (*Binding, bool) {
	if s.closed || !shape.IsValid() {
		return nil, false
	}
	body, err := shape.Body()
	if err != nil {
		return nil, false
	}
	return s.BindingForBody(body)
}

// BindingForAncestor returns the Binding for node or its nearest bound ancestor
// in Scene (useful when 3D picking hits a child visual mesh under a bound parent node).
func (s *Space) BindingForAncestor(node nt3d.NodeID) (*Binding, bool) {
	if s.closed {
		return nil, false
	}
	cur := node
	for cur != nt3d.Root {
		if b, ok := s.bindings[cur]; ok && b.IsValid() {
			return b, true
		}
		snap, ok := s.scene.Node(cur)
		if !ok {
			return nil, false
		}
		cur = snap.Parent
	}
	return nil, false
}

// RaycastHit describes the closest intersection from Space.RaycastClosest or Space.RaycastClosestD.
type RaycastHit struct {
	Hit            bool
	Binding        *Binding
	Node           nt3d.NodeID
	Shape          box3d.Shape
	Point          nt3dmath.Vec3
	PointD         nt3dmath.Vec3d
	Normal         nt3dmath.Vec3
	Fraction       float32
	UserMaterialID uint64
	TriangleIndex  int32
	ChildIndex     int32
}

// RaycastClosest casts a finite ray from origin to origin + translation against the
// Space's physics world and resolves any hit Shape back to its Scene Binding and NodeID.
func (s *Space) RaycastClosest(origin, translation nt3dmath.Vec3, filter box3d.QueryFilter) (RaycastHit, error) {
	return s.RaycastClosestD(origin.D(), translation, filter)
}

// RaycastClosestD casts a finite ray from a float64 world origin (for large-world
// -tags=box3d_double scenes) along translation and resolves any hit Shape back to its Binding.
func (s *Space) RaycastClosestD(origin nt3dmath.Vec3d, translation nt3dmath.Vec3, filter box3d.QueryFilter) (RaycastHit, error) {
	if s.closed {
		return RaycastHit{}, ErrClosed
	}
	res, err := s.world.CastRayClosest(ToBoxPosd(origin), ToBoxVec3(translation), filter)
	if err != nil || !res.Hit {
		return RaycastHit{}, err
	}
	hit := RaycastHit{
		Hit:            true,
		Shape:          res.Shape,
		Point:          ToNTVec3FromPos(res.Point),
		PointD:         ToNTVec3dFromPos(res.Point),
		Normal:         ToNTVec3(res.Normal),
		Fraction:       res.Fraction,
		UserMaterialID: res.UserMaterialID,
		TriangleIndex:  res.TriangleIndex,
		ChildIndex:     res.ChildIndex,
	}
	if b, ok := s.BindingForShape(res.Shape); ok {
		hit.Binding = b
		hit.Node = b.node
	}
	return hit, nil
}

// Explode applies a radial impulse explosion at position affecting dynamic bodies within radius.
func (s *Space) Explode(position nt3dmath.Vec3, radius, impulsePerArea float32) error {
	return s.ExplodeD(position.D(), radius, impulsePerArea)
}

// ExplodeD applies a radial impulse explosion at a float64 world position (for large-world
// -tags=box3d_double scenes) affecting dynamic bodies within radius.
func (s *Space) ExplodeD(position nt3dmath.Vec3d, radius, impulsePerArea float32) error {
	def := box3d.DefaultExplosionDef()
	def.Position = ToBoxPosd(position)
	def.Radius = radius
	def.ImpulsePerArea = impulsePerArea
	return s.ExplodeWithDef(def)
}

// ExplodeWithDef applies a radial impulse explosion configured via box3d.DefaultExplosionDef().
func (s *Space) ExplodeWithDef(def box3d.ExplosionDef) error {
	if s.closed {
		return ErrClosed
	}
	return s.world.Explode(def)
}

// Bind creates a Box3D rigid body with default BodyDef parameters at node's
// current Scene world pose (stripping and preserving node's positive visual scale).
// Attach collision shapes to the returned Binding's Body(), or use BindBox / BindSphere.
func (s *Space) Bind(node nt3d.NodeID, mode Mode) (*Binding, error) {
	return s.BindWithDef(node, mode, box3d.DefaultBodyDef())
}

// BindWithDef creates a Box3D rigid body using def (damping, motion locks, bullet,
// sleep settings, initial velocities) while setting Type from mode and Position/Rotation
// from node's current Scene world transform.
func (s *Space) BindWithDef(node nt3d.NodeID, mode Mode, def box3d.BodyDef) (*Binding, error) {
	if s.closed {
		return nil, ErrClosed
	}
	if node == nt3d.Root {
		return nil, ErrRootNode
	}
	bodyType, err := mode.BodyType()
	if err != nil {
		return nil, err
	}
	if _, exists := s.bindings[node]; exists {
		return nil, fmt.Errorf("%w: node %d", ErrNodeAlreadyBound, node)
	}

	world64, ok := s.scene.NodeWorldTransform(node)
	if !ok {
		return nil, fmt.Errorf("%w: node %d", ErrUnknownNode, node)
	}
	snap, _ := s.scene.Node(node)

	xf, scale, err := decomposeMat4d(world64)
	if err != nil {
		return nil, err
	}

	def.Type = bodyType
	def.Position = xf.P
	def.Rotation = xf.Q

	body, err := s.world.CreateBody(def)
	if err != nil {
		return nil, err
	}

	b := &Binding{
		space:     s,
		node:      node,
		body:      body,
		mode:      mode,
		scale:     scale,
		prevPose:  xf,
		currPose:  xf,
		trueLocal: snap.Local,
	}
	s.bindings[node] = b
	s.byBody[body] = b
	s.ordered = append(s.ordered, b)
	_ = body.SetUserData(b)
	if snap.Name != "" {
		_ = body.SetName(snap.Name)
	}
	if mode == Kinematic || mode == Dynamic {
		s.activeBindings = append(s.activeBindings, b)
		s.activeBodies = append(s.activeBodies, body)
		s.activeTransforms = append(s.activeTransforms, xf)
	}
	return b, nil
}

// BindBox binds node and attaches a centered box collision shape with the given
// unscaled halfExtents (in meters). Note that halfExtents are explicit physical
// dimensions; if you scaled a unit render cube in Scene, pass the physical half-extents
// matching that world size.
func (s *Space) BindBox(node nt3d.NodeID, mode Mode, shapeDef box3d.ShapeDef, halfExtents nt3dmath.Vec3) (*Binding, box3d.Shape, error) {
	b, err := s.Bind(node, mode)
	if err != nil {
		return nil, box3d.Shape{}, err
	}
	shape, err := b.body.CreateBoxShape(shapeDef, box3d.NewBox(halfExtents.X, halfExtents.Y, halfExtents.Z))
	if err != nil {
		_ = s.Unbind(node)
		return nil, box3d.Shape{}, err
	}
	return b, shape, nil
}

// BindSphere binds node and attaches a centered sphere collision shape of radius meters.
func (s *Space) BindSphere(node nt3d.NodeID, mode Mode, shapeDef box3d.ShapeDef, radius float32) (*Binding, box3d.Shape, error) {
	b, err := s.Bind(node, mode)
	if err != nil {
		return nil, box3d.Shape{}, err
	}
	shape, err := b.body.CreateSphereShape(shapeDef, box3d.NewSphere(radius))
	if err != nil {
		_ = s.Unbind(node)
		return nil, box3d.Shape{}, err
	}
	return b, shape, nil
}

// Unbind destroys the Box3D rigid body bound to node and removes its binding from s,
// leaving the node itself in the nt3d.Scene.
func (s *Space) Unbind(node nt3d.NodeID) error {
	if s.closed {
		return ErrClosed
	}
	b, ok := s.bindings[node]
	if !ok {
		return fmt.Errorf("%w: node %d", ErrNodeNotBound, node)
	}

	// If a Kinematic node is currently displaying an interpolated render pose,
	// restore its uninterpolated local transform before detaching.
	if b.mode == Kinematic && b.isInterpolated {
		if snap, exists := s.scene.Node(node); exists && snap.Local == b.lastWrittenLocal {
			_ = s.scene.SetTransform(node, b.trueLocal)
		}
	}

	b.unbound = true
	b.hull = nil
	b.waterSurface = nil
	delete(s.bindings, node)
	delete(s.byBody, b.body)

	if idx := slices.Index(s.ordered, b); idx >= 0 {
		s.ordered = slices.Delete(s.ordered, idx, idx+1)
	}
	if idx := slices.Index(s.activeBindings, b); idx >= 0 {
		s.activeBindings = slices.Delete(s.activeBindings, idx, idx+1)
		s.activeBodies = slices.Delete(s.activeBodies, idx, idx+1)
		s.activeTransforms = slices.Delete(s.activeTransforms, idx, idx+1)
	}

	return b.body.Destroy()
}

// Step advances the physics world by one fixed TimeStep:
//  1. Reads Kinematic node transforms from Scene and sets their Box3D velocity targets.
//  2. Evaluates attached BuoyantHull water loads at Space.Time() and applies forces/torques.
//  3. Steps Box3D by (TimeStep, SubSteps) and increments Tick().
//  4. Pulls all active transforms in one batched CGo call and writes poses back to Scene.
func (s *Space) Step() error {
	if s.closed {
		return ErrClosed
	}

	// Phase 1: Validate all active nodes exist in Scene and decompose Kinematic targets
	// before mutating simulation state.
	for _, b := range s.activeBindings {
		if b.mode != Kinematic {
			if _, ok := s.scene.NodeWorldPosition(b.node); !ok {
				return fmt.Errorf("%w: node %d", ErrUnknownNode, b.node)
			}
			continue
		}
		snap, ok := s.scene.Node(b.node)
		if !ok {
			return fmt.Errorf("%w: node %d", ErrUnknownNode, b.node)
		}
		if b.isInterpolated {
			if snap.Local == b.lastWrittenLocal {
				if err := s.scene.SetTransform(b.node, b.trueLocal); err != nil {
					return err
				}
			}
			b.isInterpolated = false
		}
		world64, ok := s.scene.NodeWorldTransform(b.node)
		if !ok {
			return fmt.Errorf("%w: node %d", ErrUnknownNode, b.node)
		}
		target, scale, err := decomposeMat4d(world64)
		if err != nil {
			return fmt.Errorf("kinematic node %d: %w", b.node, err)
		}
		b.pendingTarget = target
		b.pendingScale = scale
	}

	// Phase 2: Evaluate all BuoyantHull water loads before mutating Box3D state
	// so any surface error aborts Step atomically with no partial force accumulation.
	simTime := s.Time()
	for _, b := range s.activeBindings {
		if b.mode != Dynamic || b.hull == nil {
			continue
		}
		loads, err := evaluateBuoyantHull(b.body, b.hull, b.effectiveSurface(), simTime)
		if err != nil {
			return fmt.Errorf("node %d water forces: %w", b.node, err)
		}
		b.pendingWaterLoads = loads
	}

	// Phase 3: Snapshot previous poses and push Kinematic targets + pre-evaluated water loads.
	for _, b := range s.activeBindings {
		b.prevPose = b.currPose
		if b.mode == Kinematic {
			b.scale = b.pendingScale
			if err := b.body.SetTargetTransform(b.pendingTarget, s.dt, true); err != nil {
				return err
			}
			continue
		}
		if b.mode == Dynamic && b.hull != nil {
			if err := applyEvaluatedWaterLoads(b.body, b.pendingWaterLoads); err != nil {
				return fmt.Errorf("node %d water forces: %w", b.node, err)
			}
			b.lastWaterForces = b.pendingWaterLoads
		}
	}

	// Phase 4: Step Box3D and advance fixed tick counter.
	if err := s.world.Step(s.dt, s.subSteps); err != nil {
		return err
	}
	s.tick++

	// Phase 5: Single batched CGo transform pull across all active bodies.
	if len(s.activeBodies) == 0 {
		return nil
	}
	if err := s.world.Transforms(s.activeBodies, s.activeTransforms); err != nil {
		return err
	}

	// Phase 6: Write updated world poses back into nt3d.Scene, preserving scale and hierarchy.
	for i, b := range s.activeBindings {
		b.currPose = s.activeTransforms[i]
		writtenLocal, err := s.writeNodeWorldPose(b.node, b.currPose, b.scale)
		if err != nil {
			return err
		}
		b.trueLocal = writtenLocal
		b.lastWrittenLocal = writtenLocal
		b.isInterpolated = false
	}

	return nil
}

// InterpolateScene writes blended poses between PreviousTransform (alpha=0) and
// CurrentTransform (alpha=1) into nt3d.Scene for smooth variable-rate rendering
// between fixed physics ticks, without modifying Box3D simulation state.
func (s *Space) InterpolateScene(alpha float32) error {
	if s.closed {
		return ErrClosed
	}
	if !isFinite32(alpha) {
		return box3d.ErrNonFinite
	}
	if alpha < 0 || alpha > 1 {
		return ErrInvalidAlpha
	}

	for _, b := range s.activeBindings {
		snap, ok := s.scene.Node(b.node)
		if !ok {
			return fmt.Errorf("%w: node %d", ErrUnknownNode, b.node)
		}
		if b.mode == Kinematic {
			if !b.isInterpolated {
				b.trueLocal = snap.Local
			} else if snap.Local != b.lastWrittenLocal {
				// Caller explicitly modified this kinematic node since the last
				// interpolation pass; preserve their new transform for the next Step.
				b.trueLocal = snap.Local
				b.isInterpolated = false
				continue
			}
		}

		pose := interpolateTransformUnchecked(b.prevPose, b.currPose, alpha)
		writtenLocal, err := s.writeNodeWorldPose(b.node, pose, b.scale)
		if err != nil {
			return err
		}
		b.lastWrittenLocal = writtenLocal
		b.isInterpolated = alpha < 1
	}
	return nil
}

// writeNodeWorldPose converts a world-space rigid pose + visual scale into node's
// local Scene space (accounting for parent world transforms and any float64 NodeOrigin)
// and applies it via Scene.SetTransform.
func (s *Space) writeNodeWorldPose(node nt3d.NodeID, xf box3d.Transform, scale nt3dmath.Vec3) (nt3dmath.Mat4, error) {
	snap, ok := s.scene.Node(node)
	if !ok {
		return nt3dmath.Mat4{}, fmt.Errorf("%w: node %d", ErrUnknownNode, node)
	}

	worldMat64 := ComposeMat4d(xf, scale)
	origin, err := s.scene.NodeOrigin(node)
	if err != nil {
		return nt3dmath.Mat4{}, err
	}

	parentWorld, ok := s.scene.NodeWorldTransform(snap.Parent)
	if !ok {
		return nt3dmath.Mat4{}, fmt.Errorf("%w: parent node %d", ErrUnknownNode, snap.Parent)
	}

	local64 := worldMat64
	if parentWorld != nt3dmath.IdentityD() {
		invParent, ok := parentWorld.InverseAffine()
		if !ok {
			return nt3dmath.Mat4{}, ErrNonRigidTransform
		}
		local64 = invParent.Mul(worldMat64)
	}
	local64[12] -= origin[0]
	local64[13] -= origin[1]
	local64[14] -= origin[2]
	localMat := local64.Mat4()

	if err := s.scene.SetTransform(node, localMat); err != nil {
		return nt3dmath.Mat4{}, err
	}
	return localMat, nil
}
