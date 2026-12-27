package ntbox3d

import (
	"cmp"
	"fmt"
	"math"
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

	// WorkerCount sets Box3D's internal worker count (default 1; values <= 1 run single-threaded,
	// and negative values or values > box3d.MaxWorkers return ErrInvalidConfig).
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

	// Optional rigid offset from the Scene node's Z-up world frame to Box3D's body frame
	// (used by HeightField bindings so CurrentTransform and Teleport operate in node frame).
	hasBodyOffset   bool
	bodyLocalOffset box3d.Transform

	// Optional Compound shape registered in compoundDebugWires for deterministic cleanup
	// on Unbind and Space.Close even when DebugDrawer never drew the shape.
	compoundShape box3d.Shape

	// Render interpolation bookkeeping so InterpolateScene(alpha) never corrupts
	// subsequent fixed-step target reads, parent-child decomposition, SetMode, or Unbind.
	trueLocal           nt3dmath.Mat4
	lastWrittenLocal    nt3dmath.Mat4
	lastParentWorld     nt3dmath.Mat4d
	lastWrittenOrigin   [3]float64
	lastWrittenParent   nt3d.NodeID
	lastKinematicTarget box3d.Transform
	isInterpolated      bool
	writeFailed         bool

	// Cached Scene hierarchy metadata refreshed lazily whenever Scene.Revision() changes
	// externally, avoiding per-step Scene.Node slice clones and O(n^2) re-sorting.
	cachedParent nt3d.NodeID
	cachedDepth  int
	skipInterp   bool

	// Per-step scratch fields used during two-phase validation before mutating Box3D state.
	pendingTarget           box3d.Transform
	pendingScale            nt3dmath.Vec3
	pendingLocal            nt3dmath.Mat4
	pendingWaterLoads       nt3dwater.Forces
	pendingLinVel           box3d.Vec3
	pendingAngVel           box3d.Vec3
	pendingWasAwake         bool
	pendingKinematicTouched bool

	// Optional attached water force provider (Dynamic bindings only).
	hull            *nt3dwater.BuoyantHull
	waterSurface    nt3dwater.Surface
	lastWaterForces nt3dwater.Forces

	// Optional Box3D per-shape buoyancy (Dynamic bindings only).
	shapeBuoyancy *shapeBuoyancyState

	// Optional wheels held up by TireJoints (Dynamic bindings only). tireShapes is the body's
	// shape list for the step in progress, which the wheel casts skip.
	tires       []*Tire
	tireShapes  []box3d.Shape
	tiresActive bool

	unbound bool
}

func (b *Binding) bodyTransformForNodePose(nodeXF box3d.Transform) box3d.Transform {
	if !b.hasBodyOffset {
		return nodeXF
	}
	return composeRigidTransforms(nodeXF, b.bodyLocalOffset)
}

func (b *Binding) nodePoseFromBodyTransform(bodyXF box3d.Transform) box3d.Transform {
	if !b.hasBodyOffset {
		return bodyXF
	}
	return stripRigidLocalOffset(bodyXF, b.bodyLocalOffset)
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
	s.restoreInterpolatedPose(b)

	wasActive := b.mode == Kinematic || b.mode == Dynamic
	nowActive := mode == Kinematic || mode == Dynamic
	b.mode = mode

	if wasActive && !nowActive {
		if idx := slices.Index(s.activeBindings, b); idx >= 0 {
			s.activeBindings = slices.Delete(s.activeBindings, idx, idx+1)
			s.activeBodies = slices.Delete(s.activeBodies, idx, idx+1)
			s.activeTransforms = slices.Delete(s.activeTransforms, idx, idx+1)
		}
		s.hierarchyDirty = true
	} else if !wasActive && nowActive {
		if xf, err := b.body.Transform(); err == nil {
			nodeXF := b.nodePoseFromBodyTransform(xf)
			b.prevPose = nodeXF
			b.currPose = nodeXF
			b.lastKinematicTarget = nodeXF
		}
		if local, exists := s.scene.NodeTransform(b.node); exists {
			parent, _ := s.scene.NodeParent(b.node)
			orig, _ := s.scene.NodeOrigin(b.node)
			pw, _ := s.scene.NodeWorldTransform(parent)
			b.trueLocal = local
			b.lastWrittenLocal = local
			b.cachedParent = parent
			b.lastWrittenParent = parent
			b.lastWrittenOrigin = orig
			b.lastParentWorld = pw
			b.writeFailed = false
		}
		s.activeBindings = append(s.activeBindings, b)
		s.activeBodies = append(s.activeBodies, b.body)
		s.activeTransforms = append(s.activeTransforms, b.bodyTransformForNodePose(b.currPose))
		s.hierarchyDirty = true
	}
	return nil
}

// Teleport immediately repositions the bound body to xf (expressed in the Scene node's
// Z-up world rigid frame), resets both interpolation states (PreviousTransform and
// CurrentTransform) to xf so no one-frame interpolation streak occurs, and writes the
// new pose (preserving visual scale) into the Scene.
func (b *Binding) Teleport(xf box3d.Transform) error {
	if !b.IsValid() {
		return ErrClosed
	}
	if !isFiniteBoxTransform(xf) {
		return box3d.ErrNonFinite
	}
	limit := float64(box3d.HugeCoord)
	if math.Abs(float64(xf.P.X)) > limit || math.Abs(float64(xf.P.Y)) > limit || math.Abs(float64(xf.P.Z)) > limit {
		return fmt.Errorf("%w: position exceeds Box3D coordinate limit", ErrInvalidConfig)
	}
	if !xf.Q.IsNormalized() {
		return box3d.ErrInvalidRotation
	}
	parent, ok := b.space.scene.NodeParent(b.node)
	if !ok {
		return fmt.Errorf("%w: node %d", ErrUnknownNode, b.node)
	}
	prevLocal, _ := b.space.scene.NodeTransform(b.node)
	if b.cachedParent != parent {
		b.cachedParent = parent
		b.space.hierarchyDirty = true
	}
	// Write the fallible Scene transform first so a rejected write (for example a
	// non-invertible parent chain) leaves the body, the binding, and the Scene untouched.
	writtenLocal, err := b.space.writeBindingWorldPose(b, xf, b.scale)
	if err != nil {
		return err
	}
	bodyXF := b.bodyTransformForNodePose(xf)
	if err := b.body.SetTransform(bodyXF.P, bodyXF.Q); err != nil {
		_ = b.space.scene.SetTransform(b.node, prevLocal)
		return err
	}
	b.prevPose = xf
	b.currPose = xf
	b.lastKinematicTarget = xf
	b.trueLocal = writtenLocal
	b.lastWrittenLocal = writtenLocal
	b.isInterpolated = false
	b.writeFailed = false
	return nil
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
	movers   map[nt3d.NodeID]*CharacterMover

	// Bindings with at least one Tire attached, in attach order.
	tireBindings []*Binding

	// Dense depth-ordered slices of active (Kinematic + Dynamic) bindings so Step()
	// pulls all updated transforms in a single zero-allocation CGo call and writes
	// parent poses before child poses in O(n) steady-state time.
	activeBindings      []*Binding
	activeBodies        []box3d.Body
	activeTransforms    []box3d.Transform
	unboundParents      map[nt3d.NodeID]nt3d.NodeID
	lastOwnSceneRev     uint64
	lastSceneTopoRev    uint64
	depthRefreshes      uint64
	hierarchyDirty      bool
	hasUnboundAncestors bool
	pendingSceneResync  bool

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
		if !b.compoundShape.IsZero() {
			unregisterCompoundDebugWire(b.compoundShape)
			b.compoundShape = box3d.Shape{}
		}
		b.unbound = true
		b.hull = nil
		b.waterSurface = nil
		b.shapeBuoyancy = nil
		for _, t := range b.tires {
			t.detached = true
		}
		b.tires = nil
	}
	s.tireBindings = nil
	s.bindings = nil
	s.byBody = nil
	s.movers = nil
	s.ordered = nil
	s.activeBindings = nil
	s.activeBodies = nil
	s.activeTransforms = nil
	s.unboundParents = nil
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
		parent, ok := s.scene.NodeParent(cur)
		if !ok {
			return nil, false
		}
		cur = parent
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
//
// If def.UserData is nil, BindWithDef stores the returned *Binding as the body's user data;
// if def.Name is empty and the Scene node is named, it copies the node's name onto the body.
// Non-nil def.UserData and non-empty def.Name values are preserved (Space.BindingForBody
// resolves bindings via an internal map regardless of Body.UserData).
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
	if _, exists := s.movers[node]; exists {
		return nil, fmt.Errorf("%w: node %d is driven by a CharacterMover", ErrNodeAlreadyBound, node)
	}

	world64, ok := s.scene.NodeWorldTransform(node)
	if !ok {
		return nil, fmt.Errorf("%w: node %d", ErrUnknownNode, node)
	}
	local, _ := s.scene.NodeTransform(node)
	parent, _ := s.scene.NodeParent(node)
	name, _ := s.scene.NodeName(node)
	orig, _ := s.scene.NodeOrigin(node)
	pw, _ := s.scene.NodeWorldTransform(parent)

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
		space:               s,
		node:                node,
		body:                body,
		mode:                mode,
		scale:               scale,
		prevPose:            xf,
		currPose:            xf,
		lastKinematicTarget: xf,
		trueLocal:           local,
		lastWrittenLocal:    local,
		lastParentWorld:     pw,
		lastWrittenOrigin:   orig,
		lastWrittenParent:   parent,
		cachedParent:        parent,
	}
	s.bindings[node] = b
	s.byBody[body] = b
	s.ordered = append(s.ordered, b)
	if def.UserData == nil {
		_ = body.SetUserData(b)
	}
	if def.Name == "" && name != "" {
		_ = body.SetName(name)
	}
	if mode == Kinematic || mode == Dynamic {
		s.activeBindings = append(s.activeBindings, b)
		s.activeBodies = append(s.activeBodies, body)
		s.activeTransforms = append(s.activeTransforms, xf)
		s.hierarchyDirty = true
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

	// If the node is currently displaying an interpolated render pose,
	// rewrite its uninterpolated current pose against its live parent before detaching.
	s.restoreInterpolatedPose(b)

	if !b.compoundShape.IsZero() {
		unregisterCompoundDebugWire(b.compoundShape)
		b.compoundShape = box3d.Shape{}
	}
	b.unbound = true
	b.hull = nil
	b.waterSurface = nil
	b.shapeBuoyancy = nil
	s.releaseTires(b)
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
	s.hierarchyDirty = true

	if !b.body.IsValid() {
		// The body was already destroyed directly through Box3D; the binding is gone either way.
		return nil
	}
	return b.body.Destroy()
}

func (s *Space) resolveCachedDepth(b *Binding) int {
	if b.cachedDepth > 0 {
		return b.cachedDepth
	}
	if b.cachedParent == nt3d.Root {
		b.cachedDepth = 1
		return 1
	}
	// Walk ancestor chain using bound parents' already-fetched cachedParent first,
	// falling back to s.unboundParents memoization only for unbound intermediate groups.
	depth := 1
	cur := b.cachedParent
	for cur != nt3d.Root && depth <= 4096 {
		// Only active (Kinematic/Dynamic) bindings have cachedParent/cachedDepth refreshed each
		// pass; Static-bound ancestors are resolved through the Scene like unbound groups.
		if pb, ok := s.bindings[cur]; ok && !pb.unbound && pb.mode != Static {
			if pb.cachedDepth > 0 {
				depth += pb.cachedDepth
				break
			}
			depth++
			cur = pb.cachedParent
			continue
		}
		s.hasUnboundAncestors = true
		depth++
		if s.unboundParents != nil {
			if nextP, ok := s.unboundParents[cur]; ok {
				cur = nextP
				continue
			}
		}
		parent, ok := s.scene.NodeParent(cur)
		if !ok {
			break
		}
		if s.unboundParents == nil {
			s.unboundParents = make(map[nt3d.NodeID]nt3d.NodeID)
		}
		s.unboundParents[cur] = parent
		cur = parent
	}
	b.cachedDepth = depth
	return depth
}

func (s *Space) sortActiveBindingsByDepthIfNeeded() {
	n := len(s.activeBindings)
	sorted := true
	for i := 1; i < n; i++ {
		if s.activeBindings[i-1].cachedDepth > s.activeBindings[i].cachedDepth {
			sorted = false
			break
		}
	}
	if !sorted {
		slices.SortStableFunc(s.activeBindings, func(a, b *Binding) int {
			return cmp.Compare(a.cachedDepth, b.cachedDepth)
		})
		for i, b := range s.activeBindings {
			s.activeBodies[i] = b.body
			s.activeTransforms[i] = b.bodyTransformForNodePose(b.currPose)
		}
	}
}

func (s *Space) rollbackPreStep(kinematicLimit, waterLimit int) {
	// Undo accumulated forces/torques and velocity targets first while any woken islands
	// are still in Box3D's awake solver set, then put previously sleeping islands back to sleep.
	for i := range waterLimit {
		b := s.activeBindings[i]
		if b.mode == Dynamic && b.hull != nil && b.body.IsValid() {
			undoEvaluatedWaterLoads(b.body, b.pendingWaterLoads)
		}
	}
	for i := range kinematicLimit {
		b := s.activeBindings[i]
		if b.mode == Kinematic && b.pendingKinematicTouched && b.body.IsValid() {
			_ = b.body.SetLinearVelocity(b.pendingLinVel)
			_ = b.body.SetAngularVelocity(b.pendingAngVel)
		}
	}
	for i := range waterLimit {
		b := s.activeBindings[i]
		if b.mode == Dynamic && b.hull != nil && b.body.IsValid() && !b.pendingWasAwake {
			_ = b.body.SetAwake(false)
		}
	}
	for i := range kinematicLimit {
		b := s.activeBindings[i]
		if b.mode == Kinematic && b.pendingKinematicTouched && b.body.IsValid() && !b.pendingWasAwake {
			_ = b.body.SetAwake(false)
		}
	}
}

func (s *Space) restoreInterpolatedPose(b *Binding) {
	if !b.isInterpolated {
		return
	}
	prevRev := s.scene.Revision()
	wasOwn := !s.pendingSceneResync && prevRev == s.lastOwnSceneRev
	if local, exists := s.scene.NodeTransform(b.node); exists && local == b.lastWrittenLocal {
		if parent, ok := s.scene.NodeParent(b.node); ok {
			b.cachedParent = parent
			if written, err := s.writeBindingWorldPose(b, b.currPose, b.scale); err == nil {
				b.trueLocal = written
				b.lastWrittenLocal = written
				b.writeFailed = false
			}
		}
	}
	b.isInterpolated = false
	if wasOwn {
		s.lastOwnSceneRev = s.scene.Revision()
	} else {
		s.pendingSceneResync = true
	}
}

func (s *Space) dynamicSceneInSync(b *Binding, fastIdle bool) bool {
	if b.isInterpolated || b.writeFailed || b.currPose != b.prevPose {
		return false
	}
	if fastIdle {
		return true
	}
	if b.cachedParent != b.lastWrittenParent {
		return false
	}
	local, ok := s.scene.NodeTransform(b.node)
	if !ok || local != b.lastWrittenLocal {
		return false
	}
	orig, err := s.scene.NodeOrigin(b.node)
	if err != nil || orig != b.lastWrittenOrigin {
		return false
	}
	pw, ok := s.scene.NodeWorldTransform(b.cachedParent)
	return ok && pw == b.lastParentWorld
}

// Step advances the physics world by one fixed TimeStep:
//  1. Restores any interpolated Scene poses, reads Kinematic node transforms from Scene, and sets velocity targets.
//  2. Evaluates attached BuoyantHull and shape-buoyancy water loads at Space.Time() and applies them.
//  3. Steps Box3D by (TimeStep, SubSteps) and increments Tick().
//  4. Pulls all active transforms in one batched CGo call and writes Dynamic poses back to Scene in parent-first depth order.
//
// Wheels attached with Binding.AttachTire are cast against the world just before the solver runs
// and their Scene nodes are posed just after the Dynamic poses are written.
func (s *Space) Step() error {
	if s.closed {
		return ErrClosed
	}

	topoRev := s.scene.TopologyRevision()
	topoMutated := s.hierarchyDirty || topoRev != s.lastSceneTopoRev
	extMutated := topoMutated || s.scene.Revision() != s.lastOwnSceneRev
	needResync := extMutated || s.pendingSceneResync
	if !needResync {
		for _, b := range s.activeBindings {
			if !b.body.IsValid() {
				return fmt.Errorf("node %d: %w", b.node, box3d.ErrInvalidBody)
			}
			b.skipInterp = false
			if b.isInterpolated {
				if err := s.scene.SetTransform(b.node, b.trueLocal); err != nil {
					return err
				}
				b.isInterpolated = false
			}
			b.pendingLocal = b.trueLocal
		}
	} else {
		if topoMutated {
			needDepthRefresh := s.hierarchyDirty || s.hasUnboundAncestors
			for _, b := range s.activeBindings {
				if !b.body.IsValid() {
					return fmt.Errorf("node %d: %w", b.node, box3d.ErrInvalidBody)
				}
				parent, ok := s.scene.NodeParent(b.node)
				if !ok {
					return fmt.Errorf("%w: node %d", ErrUnknownNode, b.node)
				}
				if parent != b.cachedParent {
					b.cachedParent = parent
					needDepthRefresh = true
				}
			}
			if needDepthRefresh {
				s.depthRefreshes++
				if s.unboundParents != nil {
					clear(s.unboundParents)
				}
				s.hasUnboundAncestors = false
				for _, b := range s.activeBindings {
					b.cachedDepth = 0
				}
				for _, b := range s.activeBindings {
					s.resolveCachedDepth(b)
				}
				s.sortActiveBindingsByDepthIfNeeded()
				s.hierarchyDirty = false
			}
			s.lastSceneTopoRev = topoRev
		}
		for _, b := range s.activeBindings {
			if !b.body.IsValid() {
				return fmt.Errorf("node %d: %w", b.node, box3d.ErrInvalidBody)
			}
			b.skipInterp = false
			if b.mode == Kinematic {
				local, ok := s.scene.NodeTransform(b.node)
				if !ok {
					return fmt.Errorf("%w: node %d", ErrUnknownNode, b.node)
				}
				b.pendingLocal = local
			} else {
				if _, ok := s.scene.NodeParent(b.node); !ok {
					return fmt.Errorf("%w: node %d", ErrUnknownNode, b.node)
				}
				if b.isInterpolated {
					// Recompute uninterpolated Dynamic pose in parent-first depth order against
					// the live parent chain so any Kinematic descendant reads an exact parent pose.
					if written, err := s.writeBindingWorldPose(b, b.currPose, b.scale); err == nil {
						b.trueLocal = written
						b.lastWrittenLocal = written
						b.writeFailed = false
					} else {
						b.writeFailed = true
					}
					b.isInterpolated = false
				}
				b.pendingLocal = b.trueLocal
			}
		}
	}

	// Phase 1b: Decompose Kinematic world targets and pre-validate Dynamic parent transforms
	// before mutating Box3D state or stepping the C solver.
	for _, b := range s.activeBindings {
		if b.mode == Dynamic {
			if b.cachedParent != nt3d.Root {
				pw, ok := s.scene.NodeWorldTransform(b.cachedParent)
				if !ok {
					return fmt.Errorf("%w: parent node %d", ErrUnknownNode, b.cachedParent)
				}
				if pw != nt3dmath.IdentityD() {
					if _, ok := pw.InverseAffine(); !ok {
						return ErrNonRigidTransform
					}
				}
			}
			continue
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
		if b.mode != Dynamic {
			continue
		}
		if b.shapeBuoyancy != nil {
			if err := b.shapeBuoyancy.evaluate(s, b.body, b.bodyTransformForNodePose(b.currPose), simTime); err != nil {
				return fmt.Errorf("node %d shape buoyancy: %w", b.node, err)
			}
		}
		if b.hull == nil {
			continue
		}
		loads, err := evaluateBuoyantHull(b.body, b.hull, b.effectiveSurface(), simTime)
		if err != nil {
			return fmt.Errorf("node %d water forces: %w", b.node, err)
		}
		b.pendingWaterLoads = loads
	}

	// Phase 3a: Push Kinematic velocity targets. Compare pendingTarget against lastKinematicTarget
	// (both derived from Scene decomposition) so untouched rotated kinematic platforms settle to
	// sleep naturally while deliberate sub-threshold micro-motions wake and advance immediately.
	for i, b := range s.activeBindings {
		if b.mode != Kinematic {
			continue
		}
		b.pendingKinematicTouched = false
		targetBodyXF := b.bodyTransformForNodePose(b.pendingTarget)
		// Exact comparison: both values come from the same deterministic Scene decomposition,
		// so an untouched node compares equal while any deliberate change, however small, is pushed.
		changed := b.lastKinematicTarget != b.pendingTarget
		if changed {
			b.pendingWasAwake, _ = b.body.IsAwake()
			b.pendingLinVel, _ = b.body.LinearVelocity()
			b.pendingAngVel, _ = b.body.AngularVelocity()
			b.pendingKinematicTouched = true
			if err := b.body.SetAwake(true); err != nil {
				s.rollbackPreStep(i+1, 0)
				return err
			}
			if err := b.body.SetTargetTransform(targetBodyXF, s.dt, true); err != nil {
				s.rollbackPreStep(i+1, 0)
				return err
			}
		} else if awake, err := b.body.IsAwake(); err == nil && awake {
			b.pendingWasAwake = true
			b.pendingLinVel, _ = b.body.LinearVelocity()
			b.pendingAngVel, _ = b.body.AngularVelocity()
			b.pendingKinematicTouched = true
			if err := b.body.SetTargetTransform(targetBodyXF, s.dt, false); err != nil {
				s.rollbackPreStep(i+1, 0)
				return err
			}
		}
	}

	// Phase 3b: Apply pre-evaluated water loads with atomic rollback (including wake/sleep state) on error.
	for i, b := range s.activeBindings {
		if b.mode != Dynamic || b.hull == nil {
			continue
		}
		b.pendingWasAwake, _ = b.body.IsAwake()
		if err := applyEvaluatedWaterLoads(b.body, b.pendingWaterLoads); err != nil {
			s.rollbackPreStep(len(s.activeBindings), i)
			return fmt.Errorf("node %d water forces: %w", b.node, err)
		}
	}

	// Phase 3c: Cast every wheel, bring its TireJoint up to date, and apply its drive force.
	if len(s.tireBindings) > 0 {
		if err := s.preStepTires(); err != nil {
			s.undoTireForces()
			s.rollbackPreStep(len(s.activeBindings), len(s.activeBindings))
			return err
		}
	}

	// Phase 3d: Apply pre-validated shape buoyancy last. Box3D adds it straight into each body's
	// force accumulator, so it cannot be rolled back; everything fallible ran in Phase 2.
	for _, b := range s.activeBindings {
		if b.mode != Dynamic || b.shapeBuoyancy == nil {
			continue
		}
		if err := b.shapeBuoyancy.apply(); err != nil {
			s.undoTireForces()
			s.rollbackPreStep(len(s.activeBindings), len(s.activeBindings))
			return fmt.Errorf("node %d shape buoyancy: %w", b.node, err)
		}
	}

	// Phase 4: Step Box3D.
	if err := s.world.Step(s.dt, s.subSteps); err != nil {
		s.undoTireForces()
		s.rollbackPreStep(len(s.activeBindings), len(s.activeBindings))
		return err
	}

	for _, b := range s.activeBindings {
		b.prevPose = b.currPose
		if b.mode == Kinematic {
			b.scale = b.pendingScale
			b.lastKinematicTarget = b.pendingTarget
		} else if b.mode == Dynamic && b.hull != nil {
			b.lastWaterForces = b.pendingWaterLoads
		}
	}

	// From here on Box3D has advanced, so Tick() always advances with it: a late
	// Scene write-back failure is reported but never leaves Tick() behind the world.
	s.tick++

	// Phase 5: Single batched CGo transform pull across all active bodies.
	if len(s.activeBodies) == 0 {
		s.pendingSceneResync = false
		s.lastOwnSceneRev = s.scene.Revision()
		return nil
	}
	if err := s.world.Transforms(s.activeBodies, s.activeTransforms); err != nil {
		s.pendingSceneResync = true
		s.lastOwnSceneRev = s.scene.Revision()
		return err
	}
	for i, b := range s.activeBindings {
		b.currPose = b.nodePoseFromBodyTransform(s.activeTransforms[i])
	}

	// Phase 6: Write Dynamic world poses back into nt3d.Scene in parent-first depth order,
	// preserving scale and hierarchy while leaving authoritative Kinematic Scene nodes untouched.
	// A body that did not move (asleep or at rest) and whose node, origin, and parent world
	// transform still match its last write is skipped so idle worlds and unrelated HUD/mover
	// updates do not rewrite resting rigid bodies.
	var firstErr error
	wroteAny := false
	for _, b := range s.activeBindings {
		if b.mode == Kinematic {
			b.trueLocal = b.pendingLocal
			b.lastWrittenLocal = b.pendingLocal
			b.isInterpolated = false
			if b.currPose != b.prevPose {
				wroteAny = true // children of a moving Kinematic parent need fresh locals
			}
			continue
		}
		if s.dynamicSceneInSync(b, !needResync && (b.cachedParent == nt3d.Root || !wroteAny)) {
			continue
		}
		wroteAny = true
		writtenLocal, err := s.writeBindingWorldPose(b, b.currPose, b.scale)
		if err != nil {
			b.writeFailed = true
			if firstErr == nil {
				firstErr = fmt.Errorf("node %d: %w", b.node, err)
			}
			continue
		}
		b.trueLocal = writtenLocal
		b.lastWrittenLocal = writtenLocal
		b.isInterpolated = false
		b.writeFailed = false
	}

	// Phase 7: Read back every wheel's suspension and pose its Scene node under the chassis.
	if len(s.tireBindings) > 0 {
		if err := s.postStepTires(); err != nil && firstErr == nil {
			firstErr = err
		}
	}

	s.pendingSceneResync = firstErr != nil
	s.lastOwnSceneRev = s.scene.Revision()
	return firstErr
}

// InterpolateScene writes blended poses between PreviousTransform (alpha=0) and
// CurrentTransform (alpha=1) into the nt3d.Scene nodes of Dynamic bindings in parent-first
// depth order for smooth variable-rate rendering between fixed physics ticks, without
// modifying Box3D simulation state. Kinematic nodes are left exactly as the caller set them:
// the Scene is authoritative for them, so reading a Kinematic node and writing back a
// relative change always builds on the true pose. Use InterpolateTransform with
// Binding.PreviousTransform and Binding.CurrentTransform to obtain a blended Kinematic
// pose for custom rendering.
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

	topoRev := s.scene.TopologyRevision()
	topoMutated := s.hierarchyDirty || topoRev != s.lastSceneTopoRev
	extMutated := topoMutated || s.scene.Revision() != s.lastOwnSceneRev
	if extMutated {
		// Record that an external Scene mutation occurred before this render pass so the next
		// Step reconciles any resting Dynamic bindings even if InterpolateScene updates Revision.
		s.pendingSceneResync = true
	}
	if extMutated && !topoMutated {
		for _, b := range s.activeBindings {
			if b.mode == Kinematic {
				local, ok := s.scene.NodeTransform(b.node)
				if !ok {
					return fmt.Errorf("%w: node %d", ErrUnknownNode, b.node)
				}
				b.trueLocal = local
				b.isInterpolated = false
			} else {
				if _, ok := s.scene.NodeTransform(b.node); !ok {
					return fmt.Errorf("%w: node %d", ErrUnknownNode, b.node)
				}
				if !b.isInterpolated {
					b.skipInterp = false
				}
			}
		}
	} else if topoMutated {
		needDepthRefresh := s.hierarchyDirty || s.hasUnboundAncestors
		for _, b := range s.activeBindings {
			parent, ok := s.scene.NodeParent(b.node)
			if !ok {
				return fmt.Errorf("%w: node %d", ErrUnknownNode, b.node)
			}
			if parent != b.cachedParent {
				b.cachedParent = parent
				needDepthRefresh = true
			}
			if b.mode == Kinematic {
				local, _ := s.scene.NodeTransform(b.node)
				b.trueLocal = local
				b.isInterpolated = false
			} else if !b.isInterpolated {
				b.skipInterp = false
			}
		}
		if needDepthRefresh {
			if s.unboundParents != nil {
				clear(s.unboundParents)
			}
			s.hasUnboundAncestors = false
			for _, b := range s.activeBindings {
				b.cachedDepth = 0
			}
			for _, b := range s.activeBindings {
				s.resolveCachedDepth(b)
			}
			s.sortActiveBindingsByDepthIfNeeded()
			s.hierarchyDirty = false
		}
		s.lastSceneTopoRev = topoRev
	}

	var firstErr error
	wroteAny := false
	for _, b := range s.activeBindings {
		// Kinematic nodes are authoritative in the Scene: the caller owns their transform,
		// so a blended pose is never written into them (read-modify-write stays exact).
		if b.mode == Kinematic || b.skipInterp {
			continue
		}
		// A body at rest whose node, origin, and parent world transform already match its true
		// pose needs no write, leaving Scene.Revision() unchanged in an idle world.
		if s.dynamicSceneInSync(b, !extMutated && !s.pendingSceneResync && (b.cachedParent == nt3d.Root || !wroteAny)) {
			continue
		}
		wroteAny = true
		pose := interpolateTransformUnchecked(b.prevPose, b.currPose, alpha)
		writtenLocal, err := s.writeBindingWorldPose(b, pose, b.scale)
		if err != nil {
			b.writeFailed = true
			if firstErr == nil {
				firstErr = fmt.Errorf("node %d: %w", b.node, err)
			}
			continue
		}
		b.lastWrittenLocal = writtenLocal
		if alpha >= 1 {
			b.trueLocal = writtenLocal
			b.writeFailed = false
		}
		b.isInterpolated = alpha < 1
	}
	if firstErr != nil {
		s.pendingSceneResync = true
	}
	s.lastOwnSceneRev = s.scene.Revision()
	return firstErr
}

func (s *Space) writeBindingWorldPose(b *Binding, xf box3d.Transform, scale nt3dmath.Vec3) (nt3dmath.Mat4, error) {
	localMat, orig, pw, err := s.writeNodeWorldPoseDetailed(b.node, b.cachedParent, xf, scale)
	if err != nil {
		return nt3dmath.Mat4{}, err
	}
	b.lastParentWorld = pw
	b.lastWrittenOrigin = orig
	b.lastWrittenParent = b.cachedParent
	return localMat, nil
}

// writeNodeWorldPose converts a world-space rigid pose + visual scale into node's
// local Scene space (accounting for parent world transforms and any float64 NodeOrigin)
// and applies it via Scene.SetTransform.
func (s *Space) writeNodeWorldPose(node nt3d.NodeID, xf box3d.Transform, scale nt3dmath.Vec3) (nt3dmath.Mat4, error) {
	parent, ok := s.scene.NodeParent(node)
	if !ok {
		return nt3dmath.Mat4{}, fmt.Errorf("%w: node %d", ErrUnknownNode, node)
	}
	localMat, _, _, err := s.writeNodeWorldPoseDetailed(node, parent, xf, scale)
	return localMat, err
}

func (s *Space) writeNodeWorldPoseDetailed(node, parent nt3d.NodeID, xf box3d.Transform, scale nt3dmath.Vec3) (nt3dmath.Mat4, [3]float64, nt3dmath.Mat4d, error) {
	worldMat64 := ComposeMat4d(xf, scale)
	origin, err := s.scene.NodeOrigin(node)
	if err != nil {
		return nt3dmath.Mat4{}, [3]float64{}, nt3dmath.Mat4d{}, err
	}

	parentWorld, ok := s.scene.NodeWorldTransform(parent)
	if !ok {
		return nt3dmath.Mat4{}, [3]float64{}, nt3dmath.Mat4d{}, fmt.Errorf("%w: parent node %d", ErrUnknownNode, parent)
	}

	local64 := worldMat64
	if parentWorld != nt3dmath.IdentityD() {
		invParent, ok := parentWorld.InverseAffine()
		if !ok {
			return nt3dmath.Mat4{}, [3]float64{}, nt3dmath.Mat4d{}, ErrNonRigidTransform
		}
		local64 = invParent.Mul(worldMat64)
	}
	local64[12] -= origin[0]
	local64[13] -= origin[1]
	local64[14] -= origin[2]
	localMat := local64.Mat4()

	if err := s.scene.SetTransform(node, localMat); err != nil {
		return nt3dmath.Mat4{}, [3]float64{}, nt3dmath.Mat4d{}, err
	}
	return localMat, origin, parentWorld, nil
}
