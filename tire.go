package ntbox3d

import (
	"fmt"
	"math"
	"slices"

	box3d "nimbleterminal.dev/box3d-go"
	"nimbleterminal.dev/nt3d"
	nt3dmath "nimbleterminal.dev/nt3d/math"
)

// tireRingCount is the number of points on the cast wheel's rim.
const tireRingCount = 24

// TireConfig describes one wheel of a vehicle that has no wheel bodies. Each Space.Step() casts
// the wheel against the world from its mount on the chassis and keeps a Box3D TireJoint between
// the chassis and whatever the wheel stands on: the joint carries the suspension spring, the bump
// stop, and the tire's side and rolling grip.
//
// All vectors are in the chassis body's local frame. Lengths are in metres, forces in newtons.
type TireConfig struct {
	// Mount is where the hub sits at full compression. The hub hangs below it along
	// SuspensionAxis by the current suspension length.
	Mount nt3dmath.Vec3

	// SuspensionAxis points up into the chassis and is also the steering axis (zero means +Z).
	// AxleAxis is the axle the wheel spins on (zero means +Y); it is squared up against
	// SuspensionAxis. The wheel rolls forward along AxleAxis x SuspensionAxis.
	SuspensionAxis nt3dmath.Vec3
	AxleAxis       nt3dmath.Vec3

	// Radius is the wheel radius and HalfWidth half the tread width (0 <= HalfWidth <= Radius).
	Radius    float32
	HalfWidth float32

	// Travel is how far the hub can hang below Mount before the spring lets go. RestLength is the
	// spring's rest length; set it longer than Travel to preload the spring. Where the vehicle
	// settles between the two depends on its mass and where the wheels sit: check
	// Tire.SuspensionLength at rest and move RestLength until it leaves room both ways.
	Travel     float32
	RestLength float32

	// SuspensionHertz is the spring stiffness. SuspensionDampingRatio damps the spring while it
	// extends and BumpDampingRatio while it compresses; light bump damping with heavier rebound
	// takes an edge without throwing the chassis and still settles quickly.
	SuspensionHertz        float32
	SuspensionDampingRatio float32
	BumpDampingRatio       float32

	// MaxSuspensionForce caps the spring force (zero means no cap).
	MaxSuspensionForce float32

	// BumpStopHertz is the stiffness of the stop at full compression; zero makes it rigid.
	BumpStopHertz        float32
	BumpStopDampingRatio float32

	// LateralFriction is the grip along the axle and RollingFriction the grip along the rolling
	// direction, which also limits the drive force. RollingResistance turns a fraction of the
	// wheel load into a force that resists rolling.
	LateralFriction   float32
	RollingFriction   float32
	RollingResistance float32

	// TireForceHeight lifts the point where the tire forces act on the chassis from the contact
	// toward the hub. Zero is physical; raising it reduces body roll and pitch under grip.
	TireForceHeight float32

	// MaxGroundAngle is the steepest surface, in radians from SuspensionAxis, that the wheel
	// treats as ground. Anything steeper is a wall for the chassis to hit (zero means 85 degrees).
	MaxGroundAngle float32

	// Filter selects what the wheel cast can hit (the zero value means everything). The chassis's
	// own shapes are always skipped.
	Filter box3d.QueryFilter

	// WheelNode, if not zero, is a Scene node posed each Step at the hub with the current steering
	// and spin. It must be a child of the chassis node, modelled with its axle along AxleAxis.
	WheelNode nt3d.NodeID
}

// DefaultTireConfig returns a soft, well damped road-car wheel 0.35 m in radius whose suspension
// settles about a third of the way into its travel under a compact chassis. Set Mount.
func DefaultTireConfig() TireConfig {
	return TireConfig{
		SuspensionAxis:         nt3dmath.Vec3{Z: 1},
		AxleAxis:               nt3dmath.Vec3{Y: 1},
		Radius:                 0.35,
		HalfWidth:              0.10,
		Travel:                 0.20,
		RestLength:             0.22,
		SuspensionHertz:        2.0,
		SuspensionDampingRatio: 1.0,
		BumpDampingRatio:       0.4,
		BumpStopHertz:          0,
		BumpStopDampingRatio:   1.0,
		LateralFriction:        1.0,
		RollingFriction:        1.0,
		RollingResistance:      0.02,
		MaxGroundAngle:         85 * math.Pi / 180,
		Filter:                 box3d.DefaultQueryFilter(),
	}
}

// Tire is one wheel attached to a Dynamic binding with Binding.AttachTire. Its commands
// (SetSteer, SetBrakeForce, SetDriveForce) take effect on the next Space.Step(), and its readings
// describe the most recent one.
type Tire struct {
	bind *Binding
	cfg  TireConfig

	// Chassis-local unit frame derived from cfg, and the joint frame at zero steering.
	mount, up, axle, forward box3d.Vec3
	baseQ                    box3d.Quat
	minUpDot                 float32
	slop                     float32
	filter                   box3d.QueryFilter

	steer, brake, drive float32
	commandChanged      bool
	configChanged       bool

	joint         box3d.Joint
	ground        box3d.Body
	groundDynamic bool
	jointSteer    float32
	jointBrake    float32

	grounded       bool
	groundShape    box3d.Shape
	groundMaterial uint64
	contactPoint   box3d.Pos
	contactNormal  box3d.Vec3
	suspension     float32
	normalForce    float32
	appliedDrive   float32
	spinAngle      float32
	spinSpeed      float32

	// Drive force applied in the pre-step in progress, kept so a failed Step can take it back.
	undoForce box3d.Vec3
	undoPoint box3d.Pos
	undoSet   bool

	ring    [tireRingCount]box3d.Vec3
	castFn  box3d.CastResultFcn
	castHit box3d.CastHit
	castHas bool

	wheelLocal nt3dmath.Mat4
	wheelSet   bool

	detached bool
}

func validateTireConfig(cfg TireConfig) error {
	for _, v := range []float32{
		cfg.Radius, cfg.HalfWidth, cfg.Travel, cfg.RestLength, cfg.SuspensionHertz, cfg.SuspensionDampingRatio,
		cfg.BumpDampingRatio, cfg.MaxSuspensionForce, cfg.BumpStopHertz, cfg.BumpStopDampingRatio,
		cfg.LateralFriction, cfg.RollingFriction, cfg.RollingResistance, cfg.MaxGroundAngle,
	} {
		if !isFinite32(v) {
			return box3d.ErrNonFinite
		}
		if v < 0 {
			return fmt.Errorf("%w: tire settings cannot be negative", ErrInvalidConfig)
		}
	}
	if !isFiniteNTVec3(cfg.Mount) || !isFiniteNTVec3(cfg.SuspensionAxis) || !isFiniteNTVec3(cfg.AxleAxis) || !isFinite32(cfg.TireForceHeight) {
		return box3d.ErrNonFinite
	}
	if cfg.Radius <= 0 || cfg.HalfWidth > cfg.Radius {
		return fmt.Errorf("%w: tire needs Radius > 0 and HalfWidth <= Radius", ErrInvalidConfig)
	}
	if cfg.MaxGroundAngle > 0.5*math.Pi {
		return fmt.Errorf("%w: tire MaxGroundAngle exceeds 90 degrees", ErrInvalidConfig)
	}
	return nil
}

// applyConfig validates cfg and derives t's chassis-local frame from it.
func (t *Tire) applyConfig(cfg TireConfig) error {
	if err := validateTireConfig(cfg); err != nil {
		return err
	}
	up := ToBoxVec3(cfg.SuspensionAxis)
	if up == (box3d.Vec3{}) {
		up = box3d.Vec3{Z: 1}
	}
	axle := ToBoxVec3(cfg.AxleAxis)
	if axle == (box3d.Vec3{}) {
		axle = box3d.Vec3{Y: 1}
	}
	up = up.Normalize()
	axle = axle.Normalize()
	if !up.IsNormalized() || !axle.IsNormalized() {
		return fmt.Errorf("%w: zero-length tire axis", ErrInvalidConfig)
	}
	forward := axle.Cross(up)
	if forward.LengthSquared() < 1e-6 {
		return fmt.Errorf("%w: tire suspension and axle axes cannot be collinear", ErrInvalidConfig)
	}
	forward = forward.Normalize()
	axle = up.Cross(forward).Normalize()

	if cfg.WheelNode != nt3d.Root {
		parent, ok := t.bind.space.scene.NodeParent(cfg.WheelNode)
		if !ok {
			return fmt.Errorf("%w: wheel node %d", ErrUnknownNode, cfg.WheelNode)
		}
		if parent != t.bind.node {
			return fmt.Errorf("%w: wheel node %d must be a child of the chassis node", ErrInvalidConfig, cfg.WheelNode)
		}
	}

	maxAngle := cfg.MaxGroundAngle
	if maxAngle == 0 {
		maxAngle = 85 * math.Pi / 180
	}
	filter := cfg.Filter
	if filter == (box3d.QueryFilter{}) {
		filter = box3d.DefaultQueryFilter()
	}

	t.cfg = cfg
	t.mount = ToBoxVec3(cfg.Mount)
	t.up, t.axle, t.forward = up, axle, forward
	// Joint frame B: X up the suspension, Z along the axle, Y the rolling direction.
	t.baseQ = box3d.QuatFromMatrix(box3d.Matrix3{CX: up, CY: forward, CZ: axle})
	t.minUpDot = float32(math.Cos(float64(maxAngle)))
	t.slop = 0.005 * box3d.GetLengthUnitsPerMeter()
	t.filter = filter
	t.configChanged = true
	t.wheelSet = false
	return nil
}

// AttachTire adds a wheel to a Dynamic binding. From the next Space.Step() on, the wheel holds
// the chassis up on its suspension wherever it finds ground under its mount. Steer it with
// Tire.SetSteer, and drive and brake it with Tire.SetDriveForce and Tire.SetBrakeForce.
//
// The joint does no collision of its own, so keep a collision shape on the chassis near each
// wheel as the hard stop behind the suspension. A wheel with no brake and no drive rolls freely:
// set a brake force to hold a parked vehicle on a slope.
func (b *Binding) AttachTire(cfg TireConfig) (*Tire, error) {
	if !b.IsValid() {
		return nil, ErrClosed
	}
	if b.mode != Dynamic {
		return nil, ErrNotDynamic
	}
	t := &Tire{bind: b}
	if err := t.applyConfig(cfg); err != nil {
		return nil, err
	}
	t.castFn = t.onCastHit
	t.suspension = cfg.Travel
	if len(b.tires) == 0 {
		b.space.tireBindings = append(b.space.tireBindings, b)
	}
	b.tires = append(b.tires, t)
	return t, nil
}

// Tires returns the wheels attached to b in the order they were attached.
func (b *Binding) Tires() []*Tire {
	if b == nil {
		return nil
	}
	return slices.Clone(b.tires)
}

// IsValid reports whether t is still attached to a live binding.
func (t *Tire) IsValid() bool {
	return t != nil && !t.detached && t.bind.IsValid()
}

// Detach removes t from its chassis and destroys its joint.
func (t *Tire) Detach() {
	if t == nil || t.detached {
		return
	}
	t.detached = true
	t.dropJoint()
	t.grounded = false
	b := t.bind
	if idx := slices.Index(b.tires, t); idx >= 0 {
		b.tires = slices.Delete(b.tires, idx, idx+1)
	}
	if len(b.tires) == 0 && b.space != nil {
		if idx := slices.Index(b.space.tireBindings, b); idx >= 0 {
			b.space.tireBindings = slices.Delete(b.space.tireBindings, idx, idx+1)
		}
	}
}

// Config returns t's current configuration.
func (t *Tire) Config() TireConfig { return t.cfg }

// SetConfig retunes t. The joint is rebuilt on the next Step, keeping its impulses so the chassis
// does not drop.
func (t *Tire) SetConfig(cfg TireConfig) error {
	if !t.IsValid() {
		return ErrClosed
	}
	if err := t.applyConfig(cfg); err != nil {
		return err
	}
	t.commandChanged = true
	return nil
}

// SetSteer turns the wheel about its suspension axis by angle radians; positive steers left for
// the default axes. A change wakes a sleeping chassis on the next Step.
func (t *Tire) SetSteer(angle float32) error {
	if !isFinite32(angle) {
		return box3d.ErrNonFinite
	}
	if math.Abs(float64(angle)) > math.Pi {
		return fmt.Errorf("%w: tire steer angle beyond half a turn", ErrInvalidConfig)
	}
	if angle != t.steer {
		t.steer = angle
		t.commandChanged = true
	}
	return nil
}

// Steer returns the commanded steering angle in radians.
func (t *Tire) Steer() float32 { return t.steer }

// SetBrakeForce sets the brake force in newtons. The brake only resists rolling, up to the tire's
// grip, so it also holds a parked vehicle. A change wakes a sleeping chassis on the next Step.
func (t *Tire) SetBrakeForce(force float32) error {
	if !isFinite32(force) {
		return box3d.ErrNonFinite
	}
	if force < 0 {
		return fmt.Errorf("%w: tire brake force cannot be negative", ErrInvalidConfig)
	}
	if force != t.brake {
		t.brake = force
		t.commandChanged = true
	}
	return nil
}

// BrakeForce returns the commanded brake force in newtons.
func (t *Tire) BrakeForce() float32 { return t.brake }

// SetDriveForce sets the force in newtons that the wheel pushes the chassis forward with
// (negative pushes backward). While the wheel is grounded each Step applies it at the contact,
// limited to RollingFriction times the wheel load, and pushes a dynamic ground body back equally.
// A non-zero drive force keeps the chassis awake.
func (t *Tire) SetDriveForce(force float32) error {
	if !isFinite32(force) {
		return box3d.ErrNonFinite
	}
	if math.Abs(float64(force)) > 1.0e12 {
		return fmt.Errorf("%w: tire drive force too large", ErrInvalidConfig)
	}
	t.drive = force
	return nil
}

// DriveForce returns the commanded drive force in newtons.
func (t *Tire) DriveForce() float32 { return t.drive }

// AppliedDriveForce returns the drive force the last Step actually applied after the grip limit
// (zero while airborne).
func (t *Tire) AppliedDriveForce() float32 { return t.appliedDrive }

// Grounded reports whether the last Step found ground under the wheel.
func (t *Tire) Grounded() bool { return t.grounded }

// GroundBody returns the body the wheel stands on (the zero Body while airborne).
func (t *Tire) GroundBody() box3d.Body {
	if !t.grounded {
		return box3d.Body{}
	}
	return t.ground
}

// GroundShape returns the shape the wheel stands on (the zero Shape while airborne).
func (t *Tire) GroundShape() box3d.Shape {
	if !t.grounded {
		return box3d.Shape{}
	}
	return t.groundShape
}

// GroundMaterialID returns the UserMaterialID of the surface under the wheel, including the
// per-triangle material of a mesh or height field (zero while airborne). Use it to change the
// tire's grip with the surface via SetConfig.
func (t *Tire) GroundMaterialID() uint64 {
	if !t.grounded {
		return 0
	}
	return t.groundMaterial
}

// ContactPoint returns the world-space point where the wheel met the ground in the last Step.
func (t *Tire) ContactPoint() nt3dmath.Vec3d { return ToNTVec3dFromPos(t.contactPoint) }

// ContactNormal returns the world-space ground normal under the wheel from the last Step.
func (t *Tire) ContactNormal() nt3dmath.Vec3 { return ToNTVec3(t.contactNormal) }

// SuspensionLength returns how far the hub hangs below its mount, from 0 at full compression to
// Travel at full droop (and Travel while airborne).
func (t *Tire) SuspensionLength() float32 { return t.suspension }

// NormalForce returns the load the wheel carried in the last Step, in newtons.
func (t *Tire) NormalForce() float32 { return t.normalForce }

// LateralForce returns the tire's side force from the last Step, in newtons.
func (t *Tire) LateralForce() float32 {
	if !t.joint.IsValid() {
		return 0
	}
	f, _ := t.joint.TireLateralForce()
	return f
}

// RollingForce returns the brake and rolling-resistance force from the last Step, in newtons.
// It does not include the drive force; see AppliedDriveForce.
func (t *Tire) RollingForce() float32 {
	if !t.joint.IsValid() {
		return 0
	}
	f, _ := t.joint.TireRollingForce()
	return f
}

// Saturated reports whether the tire was sliding at the limit of its grip in the last Step.
func (t *Tire) Saturated() bool {
	if !t.joint.IsValid() {
		return false
	}
	s, _ := t.joint.TireIsSaturated()
	return s
}

// SpinSpeed returns the wheel's rolling speed in radians per second, positive when rolling forward.
func (t *Tire) SpinSpeed() float32 { return t.spinSpeed }

// SpinAngle returns the wheel's accumulated roll angle in radians, wrapped to (-pi, pi].
func (t *Tire) SpinAngle() float32 { return t.spinAngle }

// Joint returns the Box3D TireJoint currently holding the wheel (invalid while airborne). The Space
// replaces it whenever the wheel moves onto another body.
func (t *Tire) Joint() box3d.Joint { return t.joint }

// HubLocal returns the hub position in the chassis body's local frame for the last Step.
func (t *Tire) HubLocal() nt3dmath.Vec3 {
	return ToNTVec3(t.mount.MulSub(t.suspension, t.up))
}

func (t *Tire) steerQuat() box3d.Quat {
	if t.steer == 0 {
		return box3d.IdentityQuat()
	}
	q, err := box3d.QuatFromAxisAngle(t.up, t.steer)
	if err != nil {
		return box3d.IdentityQuat()
	}
	return q
}

func (t *Tire) onCastHit(hit box3d.CastHit) float32 {
	if slices.Contains(t.bind.tireShapes, hit.Shape) {
		return -1
	}
	t.castHit = hit
	t.castHas = true
	return hit.Fraction
}

func (t *Tire) dropJoint() {
	if t.joint.IsValid() {
		_ = t.joint.Destroy(false)
	}
	t.joint = box3d.Joint{}
	t.ground = box3d.Body{}
	t.groundDynamic = false
}

type tireContact struct {
	hit      bool
	ground   box3d.Body
	shape    box3d.Shape
	material uint64
	point    box3d.Pos
	normal   box3d.Vec3
}

// castWheel finds the ground under the wheel for a chassis posed at xf. The wheel is cast as a
// ring in the wheel plane rounded by the tread half width, so it meets a kerb or rock ahead of the
// hub with a tilted normal and climbs it instead of snapping up.
//
// The ring is a polygon, so against an edge its normal snaps to the facet that touched; with
// tireRingCount sides that is at most 7.5 degrees out. Against a face, which is nearly every
// contact on terrain, the cast normal is exact, so it is used as it comes. Rebuilding the normal
// from the contact toward the hub would be exact on edges instead, but on a face it follows the
// chassis: a parked vehicle sitting nose down would then be pushed along the level ground.
func (t *Tire) castWheel(world box3d.World, xf box3d.Transform, steerQ box3d.Quat) (tireContact, error) {
	upW := xf.Q.RotateVector(t.up)
	fwdW := xf.Q.RotateVector(steerQ.RotateVector(t.forward))
	axleW := xf.Q.RotateVector(steerQ.RotateVector(t.axle))

	ringRadius := t.cfg.Radius - t.cfg.HalfWidth
	for i := range t.ring {
		angle := 2 * math.Pi * float64(i) / tireRingCount
		c, s := float32(math.Cos(angle)), float32(math.Sin(angle))
		t.ring[i] = upW.Scale(ringRadius*c).MulAdd(ringRadius*s, fwdW)
	}
	proxy := box3d.ShapeProxy{Points: t.ring[:], Radius: t.cfg.HalfWidth}
	if ringRadius <= 1e-4*t.cfg.Radius {
		// A tread as wide as the wheel is tall makes the wheel a ball: one point, not a ring.
		t.ring[0] = box3d.Vec3{}
		proxy.Points = t.ring[:1]
	}

	// Start above the mount so a wheel pressed past full compression still begins outside the
	// ground, and reach a little past full droop so a landing wheel gets its joint a step early.
	lift := 0.5 * t.cfg.Radius
	reach := lift + t.cfg.Travel + 0.05
	origin := xf.TransformPoint(t.mount.MulAdd(lift, t.up))

	t.castHas = false
	if _, err := world.CastShape(origin, proxy, upW.Scale(-reach), t.filter, t.castFn); err != nil {
		return tireContact{}, err
	}
	if !t.castHas {
		return tireContact{}, nil
	}
	hit := t.castHit
	normal, point := hit.Normal.Normalize(), hit.Point
	overlapped := hit.Fraction <= 0 || !normal.IsNormalized()
	if !overlapped {
		// The joint treats the wheel as the cast shape, a ring rounded by the tread half width,
		// so a normal leaning along the axle meets the wheel closer to the hub than its radius.
		// Place the contact where that shape touches at the cast pose, so the joint sees no false
		// compression. The cast stops a hair inside the surface (Box3D's linear slop) for a wheel
		// with any tread width and a hair short of it for a thin disc; allow for that gap too.
		hub := origin.Offset(upW.Scale(-hit.Fraction * reach))
		lean := normal.Dot(axleW)
		upright := float32(math.Sqrt(math.Max(0, float64(1-lean*lean))))
		contactRadius := ringRadius*upright + t.cfg.HalfWidth
		gap := max(t.slop-t.cfg.HalfWidth, -t.slop)
		point = hub.Offset(normal.Scale(-(contactRadius + gap)))
	}
	if !overlapped && normal.Dot(upW) >= t.minUpDot {
		return t.finishContact(hit, point, normal)
	}

	// The ring started inside something or brushed a wall, so its normal is no use. A ray from
	// higher up finds the surface under the hub; the joint then clamps the wheel to full
	// compression and the bump stop pushes the chassis out.
	rayOrigin := xf.TransformPoint(t.mount.MulAdd(lift+t.cfg.Radius, t.up))
	t.castHas = false
	if _, err := world.CastRay(rayOrigin, upW.Scale(-(reach + 2*t.cfg.Radius)), t.filter, t.castFn); err != nil {
		return tireContact{}, err
	}
	if t.castHas && t.castHit.Fraction > 0 && t.castHit.Normal.Dot(upW) >= t.minUpDot {
		return t.finishContact(t.castHit, t.castHit.Point, t.castHit.Normal)
	}
	return tireContact{}, nil
}

func (t *Tire) finishContact(hit box3d.CastHit, point box3d.Pos, normal box3d.Vec3) (tireContact, error) {
	normal = normal.Normalize()
	if !normal.IsNormalized() {
		return tireContact{}, nil
	}
	// The wheel usually stands on the same shape as last step, whose body is already known.
	ground := t.ground
	if hit.Shape != t.groundShape || ground == (box3d.Body{}) {
		var err error
		if ground, err = hit.Shape.Body(); err != nil {
			return tireContact{}, err
		}
	}
	return tireContact{hit: true, ground: ground, shape: hit.Shape, material: hit.UserMaterialID, point: point, normal: normal}, nil
}

// groundLocalPoint converts a world point into ground's local frame, using the Space's cached pose
// for bound bodies.
func (s *Space) groundLocalPoint(ground box3d.Body, point box3d.Pos) (box3d.Vec3, error) {
	if gb, ok := s.byBody[ground]; ok {
		return gb.bodyTransformForNodePose(gb.currPose).InvTransformPoint(point), nil
	}
	return ground.LocalPoint(point)
}

// updateJoint points t's TireJoint at contact, replacing it when the ground body changed.
func (t *Tire) updateJoint(s *Space, contact tireContact, steerQ box3d.Quat) error {
	localPoint, err := s.groundLocalPoint(contact.ground, contact.point)
	if err != nil {
		return err
	}
	frameB := box3d.LocalTransform{P: t.mount, Q: steerQ.Mul(t.baseQ).Normalize()}

	valid := t.joint.IsValid()
	if valid && !t.configChanged && t.ground == contact.ground {
		if err := t.joint.TireSetContact(localPoint, contact.normal); err != nil {
			return err
		}
		if t.jointSteer != t.steer {
			if err := t.joint.SetLocalFrameB(frameB); err != nil {
				return err
			}
			t.jointSteer = t.steer
		}
		if t.jointBrake != t.brake {
			if err := t.joint.TireSetBrakeForce(t.brake); err != nil {
				return err
			}
			t.jointBrake = t.brake
		}
		return nil
	}

	// A new ground body needs a new joint. The impulses carry over so the wheel does not drop.
	def := box3d.DefaultTireJointDef()
	if valid {
		def.SuspensionImpulse, _ = t.joint.TireSuspensionImpulse()
		def.StopImpulse, _ = t.joint.TireStopImpulse()
		def.LateralImpulse, _ = t.joint.TireLateralImpulse()
		def.RollingImpulse, _ = t.joint.TireRollingImpulse()
	}
	t.dropJoint()

	def.Base.BodyA = contact.ground
	def.Base.BodyB = t.bind.body
	def.Base.LocalFrameA.P = localPoint
	def.Base.LocalFrameB = frameB
	def.Base.CollideConnected = true // the chassis still collides with the ground under it
	def.Normal = contact.normal
	def.Radius = t.cfg.Radius
	def.HalfWidth = t.cfg.HalfWidth
	def.MaxSuspensionLength = t.cfg.Travel
	def.RestLength = t.cfg.RestLength
	def.SuspensionHertz = t.cfg.SuspensionHertz
	def.SuspensionDampingRatio = t.cfg.SuspensionDampingRatio
	def.BumpDampingRatio = t.cfg.BumpDampingRatio
	if t.cfg.MaxSuspensionForce > 0 {
		def.MaxSuspensionForce = t.cfg.MaxSuspensionForce
	}
	def.BumpStopHertz = t.cfg.BumpStopHertz
	def.BumpStopDampingRatio = t.cfg.BumpStopDampingRatio
	def.LateralFriction = t.cfg.LateralFriction
	def.RollingFriction = t.cfg.RollingFriction
	def.RollingResistance = t.cfg.RollingResistance
	def.BrakeForce = t.brake
	def.TireForceHeight = t.cfg.TireForceHeight

	joint, err := s.world.CreateTireJoint(def)
	if err != nil && (def.SuspensionImpulse != 0 || def.StopImpulse != 0 || def.LateralImpulse != 0 || def.RollingImpulse != 0) {
		// Box3D refuses carried impulses that are too large for a lighter new ground body.
		def.SuspensionImpulse, def.StopImpulse, def.LateralImpulse, def.RollingImpulse = 0, 0, 0, 0
		joint, err = s.world.CreateTireJoint(def)
	}
	if err != nil {
		return err
	}
	groundType, err := contact.ground.Type()
	if err != nil {
		_ = joint.Destroy(false)
		return err
	}
	t.joint = joint
	t.ground = contact.ground
	t.groundDynamic = groundType == box3d.DynamicBody
	t.jointSteer = t.steer
	t.jointBrake = t.brake
	t.configChanged = false
	t.normalForce, _ = joint.TireNormalForce()
	return nil
}

// applyDrive pushes the chassis along the wheel's rolling direction at the contact, limited by
// the grip the wheel load allows, and pushes a dynamic ground body back.
func (t *Tire) applyDrive(contact tireContact, axleW box3d.Vec3) error {
	t.appliedDrive = 0
	if t.drive == 0 {
		return nil
	}
	maxDrive := t.cfg.RollingFriction * t.normalForce
	if maxDrive <= 0 {
		return nil
	}
	lateral := axleW.MulSub(axleW.Dot(contact.normal), contact.normal)
	lateral, length := lateral.LengthAndNormalize()
	if length < 0.1 {
		return nil
	}
	force := max(-maxDrive, min(maxDrive, t.drive))
	push := lateral.Cross(contact.normal).Scale(force)
	point := contact.point.Offset(contact.normal.Scale(t.cfg.TireForceHeight))
	if err := t.bind.body.ApplyForce(push, point, true); err != nil {
		return err
	}
	t.undoForce, t.undoPoint, t.undoSet = push, point, true
	if t.groundDynamic {
		if err := t.ground.ApplyForce(push.Neg(), contact.point, true); err != nil {
			return err
		}
	}
	t.appliedDrive = force
	return nil
}

// undoDrive takes back the drive force of a pre-step whose Step then failed.
func (t *Tire) undoDrive() {
	if !t.undoSet {
		return
	}
	t.undoSet = false
	if t.bind.body.IsValid() {
		_ = t.bind.body.ApplyForce(t.undoForce.Neg(), t.undoPoint, false)
	}
	if t.groundDynamic && t.ground.IsValid() {
		_ = t.ground.ApplyForce(t.undoForce, t.contactPoint, false)
	}
}

// preStepTires casts every wheel and brings its joint and drive force up to date.
func (s *Space) preStepTires() error {
	for _, b := range s.tireBindings {
		for _, t := range b.tires {
			t.undoSet = false
		}
		b.tiresActive = false
		if b.mode != Dynamic || !b.body.IsValid() {
			for _, t := range b.tires {
				t.dropJoint()
				t.grounded = false
			}
			continue
		}
		awake, err := b.body.IsAwake()
		if err != nil {
			return fmt.Errorf("node %d tires: %w", b.node, err)
		}
		if !awake {
			// A parked vehicle costs nothing. Only a new command wakes it.
			wake := false
			for _, t := range b.tires {
				if t.commandChanged || t.drive != 0 {
					wake = true
					break
				}
			}
			if !wake {
				continue
			}
			if err := b.body.SetAwake(true); err != nil {
				return fmt.Errorf("node %d tires: %w", b.node, err)
			}
		}
		b.tiresActive = true
		b.tireShapes, err = b.body.AppendShapes(b.tireShapes[:0])
		if err != nil {
			return fmt.Errorf("node %d tires: %w", b.node, err)
		}
		xf := b.bodyTransformForNodePose(b.currPose)
		for _, t := range b.tires {
			t.commandChanged = false
			steerQ := t.steerQuat()
			contact, err := t.castWheel(s.world, xf, steerQ)
			if err != nil {
				return fmt.Errorf("node %d tire cast: %w", b.node, err)
			}
			t.grounded = contact.hit
			if !contact.hit {
				t.dropJoint()
				t.appliedDrive = 0
				continue
			}
			t.contactPoint, t.contactNormal = contact.point, contact.normal
			t.groundShape, t.groundMaterial = contact.shape, contact.material
			if err := t.updateJoint(s, contact, steerQ); err != nil {
				return fmt.Errorf("node %d tire joint: %w", b.node, err)
			}
			axleW := xf.Q.RotateVector(steerQ.RotateVector(t.axle))
			if err := t.applyDrive(contact, axleW); err != nil {
				return fmt.Errorf("node %d tire drive: %w", b.node, err)
			}
		}
	}
	return nil
}

// releaseTires invalidates b's wheels when b is unbound; their joints die with the body.
func (s *Space) releaseTires(b *Binding) {
	if len(b.tires) == 0 {
		return
	}
	for _, t := range b.tires {
		t.detached = true
		t.grounded = false
		t.joint, t.ground = box3d.Joint{}, box3d.Body{}
	}
	b.tires = nil
	if idx := slices.Index(s.tireBindings, b); idx >= 0 {
		s.tireBindings = slices.Delete(s.tireBindings, idx, idx+1)
	}
}

func (s *Space) undoTireForces() {
	for _, b := range s.tireBindings {
		for _, t := range b.tires {
			t.undoDrive()
		}
	}
}

// postStepTires reads each wheel's suspension and load after the solver ran, rolls the wheel by
// the distance its hub travelled, and poses its Scene node.
func (s *Space) postStepTires() error {
	var firstErr error
	for _, b := range s.tireBindings {
		if !b.tiresActive {
			for _, t := range b.tires {
				t.spinSpeed = 0
			}
			continue
		}
		prevXF := b.bodyTransformForNodePose(b.prevPose)
		currXF := b.bodyTransformForNodePose(b.currPose)
		for _, t := range b.tires {
			if t.joint.IsValid() {
				length, _ := t.joint.TireSuspensionLength()
				t.suspension = max(0, min(t.cfg.Travel, length))
				t.normalForce, _ = t.joint.TireNormalForce()
			} else {
				if t.grounded {
					// The ground body was destroyed during the step.
					t.joint, t.ground, t.groundDynamic = box3d.Joint{}, box3d.Body{}, false
					t.grounded = false
				}
				t.suspension = t.cfg.Travel
				t.normalForce = 0
				t.appliedDrive = 0
			}

			steerQ := t.steerQuat()
			if t.grounded {
				// The wheel turns at the ground speed under its hub.
				hubLocal := t.mount.MulSub(t.suspension, t.up)
				travel := currXF.TransformPoint(hubLocal).Sub(prevXF.TransformPoint(hubLocal))
				fwdW := currXF.Q.RotateVector(steerQ.RotateVector(t.forward))
				t.spinSpeed = travel.Dot(fwdW) / (t.cfg.Radius * s.dt)
			}
			angle := float64(t.spinAngle) + float64(t.spinSpeed)*float64(s.dt)
			t.spinAngle = float32(math.Remainder(angle, 2*math.Pi))

			if t.cfg.WheelNode == nt3d.Root {
				continue
			}
			spinQ, err := box3d.QuatFromAxisAngle(t.axle, t.spinAngle)
			if err != nil {
				spinQ = box3d.IdentityQuat()
			}
			hub := t.mount.MulSub(t.suspension, t.up)
			local := nt3dmath.TRS(
				nt3dmath.Vec3{X: hub.X / b.scale.X, Y: hub.Y / b.scale.Y, Z: hub.Z / b.scale.Z},
				ToNTQuat(steerQ.Mul(spinQ).Normalize()),
				nt3dmath.Vec3{X: 1, Y: 1, Z: 1},
			)
			if t.wheelSet && local == t.wheelLocal {
				continue
			}
			if err := s.scene.SetTransform(t.cfg.WheelNode, local); err != nil {
				if firstErr == nil {
					firstErr = fmt.Errorf("node %d wheel node %d: %w", b.node, t.cfg.WheelNode, err)
				}
				continue
			}
			t.wheelLocal, t.wheelSet = local, true
		}
	}
	return firstErr
}
