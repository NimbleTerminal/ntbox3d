package ntbox3d

import (
	"fmt"
	"math"

	box3d "nimbleterminal.dev/box3d-go"
	"nimbleterminal.dev/nt3d"
	nt3dmath "nimbleterminal.dev/nt3d/math"
)

// MoverConfig configures a 3D capsule CharacterMover. Always start from DefaultMoverConfig().
type MoverConfig struct {
	// Radius is the capsule hemisphere radius in meters (default 0.35).
	Radius float32

	// Height is the total vertical height of the character capsule in meters from the
	// bottom of the lower hemisphere (local Z = 0) to the top of the upper hemisphere
	// (local Z = Height; must exceed 2*Radius; default 1.70).
	Height float32

	// MaxStepHeight is the maximum stair riser height in meters that a grounded mover
	// will automatically step up when blocked horizontally (0 disables auto-step; default 0.42).
	MaxStepHeight float32

	// MinGroundNormalZ is the minimum upward normal Z component in (0, 1] for a contact
	// plane to count as walkable ground (default 0.55, ~56 degrees max slope).
	MinGroundNormalZ float32

	// Gravity is the vertical Z acceleration in m/s^2 applied during Move (default -18.0).
	Gravity float32

	// PushImpulseScale scales impulses applied to DynamicBody obstacles when the character
	// walks into them horizontally (0 disables dynamic body pushing; default 2.2).
	PushImpulseScale float32

	// VisualOffset is added to the capsule base position PositionD() when writing poses
	// to the bound nt3d.Scene node (for example, set Vec3{Z: Height * 0.5} when rendering
	// a centered cylinder/capsule mesh rather than a feet-at-origin rig).
	VisualOffset nt3dmath.Vec3

	// AlignYawToMotion rotates the Scene node around +Z to face horizontal travel direction.
	AlignYawToMotion bool

	// Filter controls which collision categories the mover collides against.
	Filter box3d.QueryFilter

	// FilterFcn optionally filters individual shapes during contact-plane gathering and World.CastMover sweeps.
	FilterFcn box3d.MoverFilterFcn

	initialized bool
}

// DefaultMoverConfig returns standard Z-up 3D character controller parameters
// (0.35 m radius, 1.70 m total height, 0.42 m stair step, 56° walkable slope).
func DefaultMoverConfig() MoverConfig {
	return MoverConfig{
		Radius:           0.35,
		Height:           1.70,
		MaxStepHeight:    0.42,
		MinGroundNormalZ: 0.55,
		Gravity:          -18.0,
		PushImpulseScale: 2.2,
		AlignYawToMotion: true,
		Filter:           box3d.DefaultQueryFilter(),
		initialized:      true,
	}
}

func validateMoverConfig(cfg MoverConfig) (box3d.Capsule, error) {
	if !cfg.initialized {
		return box3d.Capsule{}, box3d.ErrUninitializedDef
	}
	if !isFinite32(cfg.Radius) || !isFinite32(cfg.Height) || !isFinite32(cfg.MaxStepHeight) ||
		!isFinite32(cfg.MinGroundNormalZ) || !isFinite32(cfg.Gravity) || !isFinite32(cfg.PushImpulseScale) ||
		!isFiniteNTVec3(cfg.VisualOffset) {
		return box3d.Capsule{}, box3d.ErrNonFinite
	}
	minR := 2.0 * box3d.MinBoxHalfExtent
	if cfg.Radius < minR || cfg.Height < 2.0*cfg.Radius+minR ||
		cfg.MaxStepHeight < 0 || cfg.MinGroundNormalZ <= 0 || cfg.MinGroundNormalZ > 1.0 ||
		cfg.PushImpulseScale < 0 {
		return box3d.Capsule{}, ErrInvalidConfig
	}
	return box3d.Capsule{
		Center1: box3d.Vec3{Z: cfg.Radius},
		Center2: box3d.Vec3{Z: cfg.Height - cfg.Radius},
		Radius:  cfg.Radius,
	}, nil
}

type moverPush struct {
	body    box3d.Body
	impulse box3d.Vec3
}

// CharacterMover drives an nt3d.Scene node using Box3D's Quake/Source-style geometric
// capsule controller (World.AppendCollideMover, SolvePlanes, ClipVector, and World.CastMover)
// with ramp sliding, stair auto-stepping, dynamic obstacle pushing, float64 large-world
// NodeOrigin precision, and variable-rate render interpolation.
type CharacterMover struct {
	space   *Space
	node    nt3d.NodeID
	cfg     MoverConfig
	capsule box3d.Capsule

	scale    nt3dmath.Vec3
	pos      box3d.Pos
	vel      box3d.Vec3
	yaw      float32
	rot      box3d.Quat
	prevPose box3d.Transform
	currPose box3d.Transform

	grounded      bool
	groundNormal  nt3dmath.Vec3
	contactPlanes int

	rawPlanes     []box3d.BodyPlaneResult
	stepPlanes    []box3d.BodyPlaneResult
	cPlanes       []box3d.CollisionPlane
	pendingPushes []moverPush
}

// NewCharacterMover attaches a geometric capsule CharacterMover to an unbound Scene node
// in space, initializing the capsule base position to node's current world position minus
// cfg.VisualOffset and preserving node's positive visual scale.
func NewCharacterMover(space *Space, node nt3d.NodeID, cfg MoverConfig) (*CharacterMover, error) {
	if space == nil || space.IsClosed() {
		return nil, ErrClosed
	}
	capsule, err := validateMoverConfig(cfg)
	if err != nil {
		return nil, err
	}
	if node == nt3d.Root {
		return nil, ErrRootNode
	}
	if _, exists := space.bindings[node]; exists {
		return nil, fmt.Errorf("%w: node %d", ErrNodeAlreadyBound, node)
	}
	if _, exists := space.movers[node]; exists {
		return nil, fmt.Errorf("%w: node %d already has a CharacterMover", ErrNodeAlreadyBound, node)
	}
	world64, ok := space.scene.NodeWorldTransform(node)
	if !ok {
		return nil, fmt.Errorf("%w: node %d", ErrUnknownNode, node)
	}
	xf, scale, err := decomposeMat4d(world64)
	if err != nil {
		return nil, err
	}

	basePos := xf.P.Offset(ToBoxVec3(cfg.VisualOffset.Scale(-1)))
	fwd := xf.Q.RotateVector(box3d.Vec3{X: 1})
	yaw := float32(math.Atan2(float64(fwd.Y), float64(fwd.X)))

	m := &CharacterMover{
		space:        space,
		node:         node,
		cfg:          cfg,
		capsule:      capsule,
		scale:        scale,
		pos:          basePos,
		yaw:          yaw,
		rot:          xf.Q,
		prevPose:     xf,
		currPose:     xf,
		groundNormal: nt3dmath.Vec3{Z: 1},
	}
	m.refreshContacts()
	if space.movers == nil {
		space.movers = make(map[nt3d.NodeID]*CharacterMover)
	}
	space.movers[node] = m
	return m, nil
}

// Node returns the nt3d.Scene NodeID controlled by m.
func (m *CharacterMover) Node() nt3d.NodeID { return m.node }

// Capsule returns m's origin-relative Box3D capsule primitive (base at local Z = 0).
func (m *CharacterMover) Capsule() box3d.Capsule { return m.capsule }

// Config returns a copy of m's current MoverConfig.
func (m *CharacterMover) Config() MoverConfig { return m.cfg }

// SetConfig updates m's MoverConfig after validating capsule dimensions and parameters.
func (m *CharacterMover) SetConfig(cfg MoverConfig) error {
	if m == nil || m.space == nil || m.space.IsClosed() {
		return ErrClosed
	}
	capShape, err := validateMoverConfig(cfg)
	if err != nil {
		return err
	}
	m.cfg = cfg
	m.capsule = capShape
	return nil
}

// Position returns the world position of the capsule's bottom point (feet) in float32 meters.
func (m *CharacterMover) Position() nt3dmath.Vec3 {
	return ToNTVec3FromPos(m.pos)
}

// PositionD returns the world position of the capsule's bottom point (feet) in float64 meters,
// preserving full precision under -tags=box3d_double.
func (m *CharacterMover) PositionD() nt3dmath.Vec3d {
	return ToNTVec3dFromPos(m.pos)
}

// Yaw returns m's current heading angle around +Z in radians.
func (m *CharacterMover) Yaw() float32 { return m.yaw }

// Rotation returns m's current world orientation.
func (m *CharacterMover) Rotation() nt3dmath.Quat { return ToNTQuat(m.rot) }

// Velocity returns m's current linear velocity in m/s.
func (m *CharacterMover) Velocity() nt3dmath.Vec3 { return ToNTVec3(m.vel) }

// SetVelocity overrides m's current linear velocity in m/s.
func (m *CharacterMover) SetVelocity(v nt3dmath.Vec3) {
	if isFiniteNTVec3(v) {
		m.vel = ToBoxVec3(v)
	}
}

// Grounded reports whether the character is resting on a walkable surface (Normal.Z >= MinGroundNormalZ).
func (m *CharacterMover) Grounded() bool { return m.grounded }

// GroundNormal returns the steepest walkable support normal from the most recent Move (or (0,0,1) when airborne).
func (m *CharacterMover) GroundNormal() nt3dmath.Vec3 { return m.groundNormal }

// ContactPlaneCount returns the number of collision planes gathered during the most recent Move.
func (m *CharacterMover) ContactPlaneCount() int { return m.contactPlanes }

// Teleport immediately moves the capsule base (feet) to pos with heading yaw (radians around +Z),
// zeros velocity, resets interpolation history so no streak occurs, and writes the Scene transform.
func (m *CharacterMover) Teleport(pos nt3dmath.Vec3d, yaw float32) error {
	if m == nil || m.space == nil || m.space.IsClosed() {
		return ErrClosed
	}
	if !pos.IsFinite() || !isFinite32(yaw) {
		return box3d.ErrNonFinite
	}
	q, err := box3d.QuatFromAxisAngle(box3d.Vec3{Z: 1}, yaw)
	if err != nil {
		q = box3d.IdentityQuat()
	}
	newPos := ToBoxPosd(pos)
	pose := box3d.Transform{
		P: newPos.Offset(ToBoxVec3(m.cfg.VisualOffset)),
		Q: q,
	}
	// Write the fallible Scene transform first so a rejected write leaves the mover unmoved.
	if _, err := m.space.writeNodeWorldPose(m.node, pose, m.scale); err != nil {
		return err
	}
	m.pos = newPos
	m.vel = box3d.Vec3{}
	m.yaw = yaw
	m.rot = q
	m.currPose = pose
	m.prevPose = pose
	m.refreshContacts()
	return nil
}

// Close detaches the mover from its Space so the node can be bound or given a new
// CharacterMover. The Scene node itself is left in place. Close is idempotent.
func (m *CharacterMover) Close() {
	if m == nil || m.space == nil {
		return
	}
	if m.space.movers[m.node] == m {
		delete(m.space.movers, m.node)
	}
	m.space = nil
}

func (m *CharacterMover) appendCollidePlanes(dst []box3d.BodyPlaneResult, pos box3d.Pos) ([]box3d.BodyPlaneResult, error) {
	planes, err := m.space.world.AppendCollideMover(dst[:0], pos, m.capsule, m.cfg.Filter)
	if err != nil || m.cfg.FilterFcn == nil {
		return planes, err
	}
	out := planes[:0]
	for _, bp := range planes {
		if m.cfg.FilterFcn(bp.Shape) {
			out = append(out, bp)
		}
	}
	return out, nil
}

func (m *CharacterMover) refreshContacts() {
	if m.space == nil || m.space.IsClosed() {
		return
	}
	var err error
	m.rawPlanes, err = m.appendCollidePlanes(m.rawPlanes, m.pos)
	if err != nil {
		return
	}
	m.contactPlanes = len(m.rawPlanes)
	m.grounded = false
	m.groundNormal = nt3dmath.Vec3{Z: 1}
	bestZ := float32(-1)
	for _, bp := range m.rawPlanes {
		n := bp.Result.Plane.Normal
		if n.Z >= m.cfg.MinGroundNormalZ {
			m.grounded = true
			if n.Z > bestZ {
				bestZ = n.Z
				m.groundNormal = ToNTVec3(n)
			}
		}
	}
}

// Move advances the character controller by dt seconds using desiredHorizontalVel (XY velocity
// in m/s) and optional jumpSpeed (applied upward when > 0 and Grounded() is true), pushing any
// touched DynamicBody obstacles and writing the updated world pose into Scene.
func (m *CharacterMover) Move(desiredHorizontalVel nt3dmath.Vec3, jumpSpeed, dt float32) error {
	if m == nil || m.space == nil || m.space.IsClosed() {
		return ErrClosed
	}
	if !isFiniteNTVec3(desiredHorizontalVel) || !isFinite32(jumpSpeed) || !isFinite32(dt) {
		return box3d.ErrNonFinite
	}
	if dt <= 0 || dt > 1.0 {
		return ErrInvalidConfig
	}

	w := m.space.world
	saved := *m
	restore := func() {
		raw, step, planes, pushes := m.rawPlanes, m.stepPlanes, m.cPlanes, m.pendingPushes
		*m = saved
		m.rawPlanes, m.stepPlanes, m.cPlanes, m.pendingPushes = raw, step, planes, pushes[:0]
	}
	m.prevPose = m.currPose

	var err error
	m.rawPlanes, err = m.appendCollidePlanes(m.rawPlanes, m.pos)
	if err != nil {
		restore()
		return err
	}

	grounded := false
	bestGroundZ := float32(-1)
	groundNormal := nt3dmath.Vec3{Z: 1}
	for _, bp := range m.rawPlanes {
		n := bp.Result.Plane.Normal
		if n.Z >= m.cfg.MinGroundNormalZ {
			grounded = true
			if n.Z > bestGroundZ {
				bestGroundZ = n.Z
				groundNormal = ToNTVec3(n)
			}
		}
	}

	m.vel.X = desiredHorizontalVel.X
	m.vel.Y = desiredHorizontalVel.Y
	idleHoriz := math.Abs(float64(desiredHorizontalVel.X)) < 1e-4 && math.Abs(float64(desiredHorizontalVel.Y)) < 1e-4

	if grounded && jumpSpeed > 0 {
		m.vel.Z = jumpSpeed
		grounded = false
	} else if grounded && idleHoriz && m.vel.Z <= 0 {
		// Prevent idle downhill creep on walkable slopes while still letting SolvePlanes push out overlap.
		m.vel.Z = 0
	} else {
		m.vel.Z += m.cfg.Gravity * dt
		if m.vel.Z < -80.0 {
			m.vel.Z = -80.0
		}
	}

	m.cPlanes = m.cPlanes[:0]
	m.pendingPushes = m.pendingPushes[:0]
	for _, bp := range m.rawPlanes {
		n := bp.Result.Plane.Normal
		clipVel := true
		if m.cfg.PushImpulseScale > 0 && n.Z < m.cfg.MinGroundNormalZ {
			intoPlane := desiredHorizontalVel.X*n.X + desiredHorizontalVel.Y*n.Y
			if intoPlane < -0.05 {
				if body, err := bp.Shape.Body(); err == nil && body.IsValid() {
					if bt, _ := body.Type(); bt == box3d.DynamicBody {
						mass, _ := body.Mass()
						effMass := min(max(mass, float32(1.0)), float32(150.0))
						mag := -intoPlane * effMass * m.cfg.PushImpulseScale * min(dt*30.0, float32(1.0))
						m.pendingPushes = append(m.pendingPushes, moverPush{
							body: body,
							impulse: box3d.Vec3{
								X: -n.X * mag,
								Y: -n.Y * mag,
								Z: effMass * 0.08 * min(dt*30.0, float32(1.0)),
							},
						})
						clipVel = false
					}
				}
			}
		}
		m.cPlanes = append(m.cPlanes, box3d.CollisionPlane{
			Plane:        bp.Result.Plane,
			PushLimit:    math.MaxFloat32,
			ClipVelocity: clipVel,
		})
	}

	delta := m.vel.Scale(dt)
	if len(m.cPlanes) > 0 {
		solved, err := box3d.SolvePlanes(delta, m.cPlanes)
		if err != nil {
			restore()
			return err
		}
		delta = solved.Delta
		m.vel, err = box3d.ClipVector(m.vel, m.cPlanes)
		if err != nil {
			restore()
			return err
		}
	}

	frac, err := w.CastMover(m.pos, m.capsule, delta, m.cfg.Filter, m.cfg.FilterFcn)
	if err != nil {
		restore()
		return err
	}
	move := delta.Scale(frac)

	// Grounded stair auto-step-up when horizontal progress is blocked by a riser <= MaxStepHeight
	// (either mid-sweep in CastMover or while already touching the riser in CollideMover/SolvePlanes).
	intendedHoriz := box3d.Vec3{X: desiredHorizontalVel.X * dt, Y: desiredHorizontalVel.Y * dt}
	intendedSq := intendedHoriz.LengthSquared()
	actualProgress := float32(0)
	if intendedSq > 1e-8 {
		actualProgress = (move.X*intendedHoriz.X + move.Y*intendedHoriz.Y) / intendedSq
	}
	if grounded && m.cfg.MaxStepHeight > 0 && intendedSq > 1e-8 && actualProgress < 0.65 {
		stepH := m.cfg.MaxStepHeight
		if upFrac, err := w.CastMover(m.pos, m.capsule, box3d.Vec3{Z: stepH}, m.cfg.Filter, m.cfg.FilterFcn); err == nil {
			lift := stepH * upFrac
			if lift > 0.02 {
				upPos := m.pos.Offset(box3d.Vec3{Z: lift})
				if fwdFrac, err := w.CastMover(upPos, m.capsule, intendedHoriz, m.cfg.Filter, m.cfg.FilterFcn); err == nil && fwdFrac > max(actualProgress, float32(0))+0.15 {
					stepPos := upPos.Offset(intendedHoriz.Scale(fwdFrac))
					downDist := lift + 0.04
					if downFrac, err := w.CastMover(stepPos, m.capsule, box3d.Vec3{Z: -downDist}, m.cfg.Filter, m.cfg.FilterFcn); err == nil {
						landedPos := stepPos.Offset(box3d.Vec3{Z: -downDist * downFrac})
						m.stepPlanes, _ = m.appendCollidePlanes(m.stepPlanes, landedPos)
						walkable := false
						for _, sp := range m.stepPlanes {
							if sp.Result.Plane.Normal.Z >= m.cfg.MinGroundNormalZ {
								walkable = true
								break
							}
						}
						if walkable {
							m.pos = landedPos
							move = box3d.Vec3{}
							if m.vel.Z < 0 {
								m.vel.Z = 0
							}
						}
					}
				}
			}
		}
	}

	m.pos = m.pos.Offset(move)

	// Refresh post-move grounded & contact plane count so landing is reflected immediately.
	m.grounded = grounded
	m.groundNormal = groundNormal
	m.contactPlanes = len(m.cPlanes)
	m.refreshContacts()
	if m.grounded && m.vel.Z < 0 {
		m.vel.Z = 0
	}

	if m.cfg.AlignYawToMotion {
		hSpeed := math.Hypot(float64(desiredHorizontalVel.X), float64(desiredHorizontalVel.Y))
		if hSpeed > 0.10 {
			m.yaw = float32(math.Atan2(float64(desiredHorizontalVel.Y), float64(desiredHorizontalVel.X)))
			if q, err := box3d.QuatFromAxisAngle(box3d.Vec3{Z: 1}, m.yaw); err == nil {
				m.rot = q
			}
		}
	}

	m.currPose = box3d.Transform{
		P: m.pos.Offset(ToBoxVec3(m.cfg.VisualOffset)),
		Q: m.rot,
	}
	if _, err := m.space.writeNodeWorldPose(m.node, m.currPose, m.scale); err != nil {
		// The Scene rejected the pose (node removed, non-invertible parent chain): put the
		// mover back where it was without pushing any Dynamic bodies. Scratch buffers are kept.
		restore()
		return err
	}
	for _, p := range m.pendingPushes {
		if p.body.IsValid() {
			_ = p.body.ApplyLinearImpulseToCenter(p.impulse, true)
		}
	}
	m.pendingPushes = m.pendingPushes[:0]
	return nil
}

// Interpolate writes a blended visual pose between the previous fixed step (alpha=0) and
// the most recent Move (alpha=1) into Scene for smooth variable-rate rendering.
func (m *CharacterMover) Interpolate(alpha float32) error {
	if m == nil || m.space == nil || m.space.IsClosed() {
		return ErrClosed
	}
	if !isFinite32(alpha) {
		return box3d.ErrNonFinite
	}
	if alpha < 0 || alpha > 1 {
		return ErrInvalidAlpha
	}
	pose := interpolateTransformUnchecked(m.prevPose, m.currPose, alpha)
	_, err := m.space.writeNodeWorldPose(m.node, pose, m.scale)
	return err
}
