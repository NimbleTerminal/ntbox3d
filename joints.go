package ntbox3d

import (
	"fmt"
	"math"

	box3d "nimbleterminal.dev/box3d-go"
	"nimbleterminal.dev/nt3d"
	nt3dmath "nimbleterminal.dev/nt3d/math"
)

func normalizeWorldQuat(q box3d.Quat) (box3d.Quat, error) {
	if !isFinite32(q.X) || !isFinite32(q.Y) || !isFinite32(q.Z) || !isFinite32(q.W) {
		return box3d.Quat{}, box3d.ErrNonFinite
	}
	if q.X == 0 && q.Y == 0 && q.Z == 0 && q.W == 0 {
		return box3d.IdentityQuat(), nil
	}
	lenSq := float64(q.X)*float64(q.X) + float64(q.Y)*float64(q.Y) + float64(q.Z)*float64(q.Z) + float64(q.W)*float64(q.W)
	if !(lenSq > 1e-24) || math.IsInf(lenSq, 0) {
		return box3d.Quat{}, box3d.ErrInvalidRotation
	}
	return q.Normalize(), nil
}

// LocalFrameAtWorld expresses a world-space anchor point and world-space frame
// orientation in body's unscaled rigid local coordinate system (preserving full
// float64 world anchor precision when built with -tags=box3d_double).
func LocalFrameAtWorld(body box3d.Body, worldAnchor nt3dmath.Vec3d, worldRot box3d.Quat) (box3d.LocalTransform, error) {
	if !body.IsValid() {
		return box3d.LocalTransform{}, box3d.ErrInvalidBody
	}
	if !worldAnchor.IsFinite() {
		return box3d.LocalTransform{}, box3d.ErrNonFinite
	}
	wRot, err := normalizeWorldQuat(worldRot)
	if err != nil {
		return box3d.LocalTransform{}, err
	}
	localP, err := body.LocalPoint(ToBoxPosd(worldAnchor))
	if err != nil {
		return box3d.LocalTransform{}, err
	}
	bxf, err := body.Transform()
	if err != nil {
		return box3d.LocalTransform{}, err
	}
	localQ := bxf.Q.InvMul(wRot).Normalize()
	return box3d.LocalTransform{P: localP, Q: localQ}, nil
}

// AxisAlignedQuat returns a unit world-space quaternion that rotates localAxis
// onto worldAxis (for example, aligning local +Z to a world hinge axis or local +X
// to a world prismatic slider axis).
func AxisAlignedQuat(localAxis, worldAxis nt3dmath.Vec3) (box3d.Quat, error) {
	if !isFiniteNTVec3(localAxis) || !isFiniteNTVec3(worldAxis) {
		return box3d.Quat{}, box3d.ErrNonFinite
	}
	u1 := ToBoxVec3(localAxis).Normalize()
	u2 := ToBoxVec3(worldAxis).Normalize()
	if !u1.IsNormalized() || !u2.IsNormalized() {
		// Matches WheelFrameQuat (ErrInvalidConfig) and stays errors.Is-compatible with
		// the box3d.ErrInvalidRotation this function returned previously.
		return box3d.Quat{}, fmt.Errorf("%w: zero-length axis (%w)", ErrInvalidConfig, box3d.ErrInvalidRotation)
	}
	return box3d.QuatBetweenUnitVectors(u1, u2)
}

// WheelFrameQuat builds a right-handed world-space orientation for a Box3D WheelJoint
// where local +X is the suspension and steering axis, local +Z is the wheel spin axle,
// and local +Y = (local +Z × local +X) is the forward travel direction.
func WheelFrameQuat(worldSuspensionAxis, worldAxleAxis nt3dmath.Vec3) (box3d.Quat, error) {
	if !isFiniteNTVec3(worldSuspensionAxis) || !isFiniteNTVec3(worldAxleAxis) {
		return box3d.Quat{}, box3d.ErrNonFinite
	}
	susp := ToBoxVec3(worldSuspensionAxis).Normalize()
	axleRaw := ToBoxVec3(worldAxleAxis).Normalize()
	if !susp.IsNormalized() || !axleRaw.IsNormalized() {
		return box3d.Quat{}, fmt.Errorf("%w: zero-length axis", ErrInvalidConfig)
	}
	fwd := axleRaw.Cross(susp)
	if fwd.LengthSquared() < 1e-6 {
		return box3d.Quat{}, fmt.Errorf("%w: wheel suspension and spin axle axes cannot be collinear", ErrInvalidConfig)
	}
	fwd = fwd.Normalize()
	axle := susp.Cross(fwd).Normalize()
	return box3d.QuatFromMatrix(box3d.Matrix3{
		CX: susp,
		CY: fwd,
		CZ: axle,
	}), nil
}

func (s *Space) resolveJointPair(nodeA, nodeB nt3d.NodeID) (*Binding, *Binding, error) {
	if s.IsClosed() {
		return nil, nil, ErrClosed
	}
	bA, ok := s.bindings[nodeA]
	if !ok || !bA.IsValid() {
		return nil, nil, fmt.Errorf("%w: node %d", ErrNodeNotBound, nodeA)
	}
	bB, ok := s.bindings[nodeB]
	if !ok || !bB.IsValid() {
		return nil, nil, fmt.Errorf("%w: node %d", ErrNodeNotBound, nodeB)
	}
	if nodeA == nodeB {
		return nil, nil, fmt.Errorf("%w: joint endpoints must be distinct bound nodes", ErrInvalidConfig)
	}
	return bA, bB, nil
}

// OrderStaticFirst resolves nodeA and nodeB to their active Bindings and swaps them
// when nodeB is Static and nodeA is non-Static (matching Box3D's BodyA-static
// requirement on PrismaticJoint and WeldJoint).
func (s *Space) OrderStaticFirst(nodeA, nodeB nt3d.NodeID) (first, second *Binding, swapped bool, err error) {
	bA, bB, err := s.resolveJointPair(nodeA, nodeB)
	if err != nil {
		return nil, nil, false, err
	}
	if bB.mode == Static && bA.mode != Static {
		return bB, bA, true, nil
	}
	return bA, bB, false, nil
}

// LocalFrames resolves nodeA and nodeB to their Box3D bodies and computes matching
// unscaled body-local frames placed at worldAnchor with world orientation worldFrameRot.
func (s *Space) LocalFrames(nodeA, nodeB nt3d.NodeID, worldAnchor nt3dmath.Vec3, worldFrameRot box3d.Quat) (bodyA, bodyB box3d.Body, frameA, frameB box3d.LocalTransform, err error) {
	return s.LocalFramesD(nodeA, nodeB, worldAnchor.D(), worldFrameRot)
}

// LocalFramesD is the float64 world-anchor variant of LocalFrames for -tags=box3d_double worlds.
func (s *Space) LocalFramesD(nodeA, nodeB nt3d.NodeID, worldAnchor nt3dmath.Vec3d, worldFrameRot box3d.Quat) (bodyA, bodyB box3d.Body, frameA, frameB box3d.LocalTransform, err error) {
	bA, bB, err := s.resolveJointPair(nodeA, nodeB)
	if err != nil {
		return box3d.Body{}, box3d.Body{}, box3d.LocalTransform{}, box3d.LocalTransform{}, err
	}
	fA, err := LocalFrameAtWorld(bA.body, worldAnchor, worldFrameRot)
	if err != nil {
		return box3d.Body{}, box3d.Body{}, box3d.LocalTransform{}, box3d.LocalTransform{}, err
	}
	fB, err := LocalFrameAtWorld(bB.body, worldAnchor, worldFrameRot)
	if err != nil {
		return box3d.Body{}, box3d.Body{}, box3d.LocalTransform{}, box3d.LocalTransform{}, err
	}
	return bA.body, bB.body, fA, fB, nil
}

// ConnectDistance creates a DistanceJoint between worldAnchorA on nodeA and worldAnchorB
// on nodeB, initializing def.Length to the Euclidean distance between the two world anchors
// (when > 1e-4 m) before invoking optional configure.
func (s *Space) ConnectDistance(nodeA, nodeB nt3d.NodeID, worldAnchorA, worldAnchorB nt3dmath.Vec3, configure func(*box3d.DistanceJointDef)) (box3d.Joint, error) {
	return s.ConnectDistanceD(nodeA, nodeB, worldAnchorA.D(), worldAnchorB.D(), configure)
}

// ConnectDistanceD is the float64 world-anchor variant of ConnectDistance.
func (s *Space) ConnectDistanceD(nodeA, nodeB nt3d.NodeID, worldAnchorA, worldAnchorB nt3dmath.Vec3d, configure func(*box3d.DistanceJointDef)) (box3d.Joint, error) {
	bA, bB, err := s.resolveJointPair(nodeA, nodeB)
	if err != nil {
		return box3d.Joint{}, err
	}
	fA, err := LocalFrameAtWorld(bA.body, worldAnchorA, box3d.IdentityQuat())
	if err != nil {
		return box3d.Joint{}, err
	}
	fB, err := LocalFrameAtWorld(bB.body, worldAnchorB, box3d.IdentityQuat())
	if err != nil {
		return box3d.Joint{}, err
	}
	def := box3d.DefaultDistanceJointDef()
	def.Base.BodyA = bA.body
	def.Base.BodyB = bB.body
	def.Base.LocalFrameA = fA
	def.Base.LocalFrameB = fB
	if dist := float32(worldAnchorB.Dist(worldAnchorA)); dist > 1e-4 {
		def.Length = dist
	}
	if configure != nil {
		configure(&def)
	}
	return s.world.CreateDistanceJoint(def)
}

// ConnectRevolute creates a 1-DOF hinge RevoluteJoint at worldAnchor rotating around
// worldHingeAxis (mapped to Box3D's local +Z hinge axis).
func (s *Space) ConnectRevolute(nodeA, nodeB nt3d.NodeID, worldAnchor, worldHingeAxis nt3dmath.Vec3, configure func(*box3d.RevoluteJointDef)) (box3d.Joint, error) {
	return s.ConnectRevoluteD(nodeA, nodeB, worldAnchor.D(), worldHingeAxis, configure)
}

// ConnectRevoluteD is the float64 world-anchor variant of ConnectRevolute.
func (s *Space) ConnectRevoluteD(nodeA, nodeB nt3d.NodeID, worldAnchor nt3dmath.Vec3d, worldHingeAxis nt3dmath.Vec3, configure func(*box3d.RevoluteJointDef)) (box3d.Joint, error) {
	q, err := AxisAlignedQuat(nt3dmath.Vec3{Z: 1}, worldHingeAxis)
	if err != nil {
		return box3d.Joint{}, err
	}
	bodyA, bodyB, frameA, frameB, err := s.LocalFramesD(nodeA, nodeB, worldAnchor, q)
	if err != nil {
		return box3d.Joint{}, err
	}
	def := box3d.DefaultRevoluteJointDef()
	def.Base.BodyA = bodyA
	def.Base.BodyB = bodyB
	def.Base.LocalFrameA = frameA
	def.Base.LocalFrameB = frameB
	if configure != nil {
		configure(&def)
	}
	return s.world.CreateRevoluteJoint(def)
}

// ConnectPrismatic creates a 1-DOF linear slider PrismaticJoint at worldAnchor sliding
// along worldSlideAxis (mapped to Box3D's local +X slider axis). If either node is Static,
// it is automatically assigned to BodyA so the moving body slides along +worldSlideAxis.
func (s *Space) ConnectPrismatic(nodeA, nodeB nt3d.NodeID, worldAnchor, worldSlideAxis nt3dmath.Vec3, configure func(*box3d.PrismaticJointDef)) (box3d.Joint, error) {
	return s.ConnectPrismaticD(nodeA, nodeB, worldAnchor.D(), worldSlideAxis, configure)
}

// ConnectPrismaticD is the float64 world-anchor variant of ConnectPrismatic.
func (s *Space) ConnectPrismaticD(nodeA, nodeB nt3d.NodeID, worldAnchor nt3dmath.Vec3d, worldSlideAxis nt3dmath.Vec3, configure func(*box3d.PrismaticJointDef)) (box3d.Joint, error) {
	first, second, _, err := s.OrderStaticFirst(nodeA, nodeB)
	if err != nil {
		return box3d.Joint{}, err
	}
	q, err := AxisAlignedQuat(nt3dmath.Vec3{X: 1}, worldSlideAxis)
	if err != nil {
		return box3d.Joint{}, err
	}
	fA, err := LocalFrameAtWorld(first.body, worldAnchor, q)
	if err != nil {
		return box3d.Joint{}, err
	}
	fB, err := LocalFrameAtWorld(second.body, worldAnchor, q)
	if err != nil {
		return box3d.Joint{}, err
	}
	def := box3d.DefaultPrismaticJointDef()
	def.Base.BodyA = first.body
	def.Base.BodyB = second.body
	def.Base.LocalFrameA = fA
	def.Base.LocalFrameB = fB
	if configure != nil {
		configure(&def)
	}
	return s.world.CreatePrismaticJoint(def)
}

// ConnectSpherical creates a 3-DOF ball-and-socket SphericalJoint at worldAnchor with
// swing cone and twist limits centered on worldConeAxis (mapped to local +Z; zero vector defaults to +Z).
func (s *Space) ConnectSpherical(nodeA, nodeB nt3d.NodeID, worldAnchor, worldConeAxis nt3dmath.Vec3, configure func(*box3d.SphericalJointDef)) (box3d.Joint, error) {
	return s.ConnectSphericalD(nodeA, nodeB, worldAnchor.D(), worldConeAxis, configure)
}

// ConnectSphericalD is the float64 world-anchor variant of ConnectSpherical.
func (s *Space) ConnectSphericalD(nodeA, nodeB nt3d.NodeID, worldAnchor nt3dmath.Vec3d, worldConeAxis nt3dmath.Vec3, configure func(*box3d.SphericalJointDef)) (box3d.Joint, error) {
	if worldConeAxis == (nt3dmath.Vec3{}) {
		worldConeAxis = nt3dmath.Vec3{Z: 1}
	}
	q, err := AxisAlignedQuat(nt3dmath.Vec3{Z: 1}, worldConeAxis)
	if err != nil {
		return box3d.Joint{}, err
	}
	bodyA, bodyB, frameA, frameB, err := s.LocalFramesD(nodeA, nodeB, worldAnchor, q)
	if err != nil {
		return box3d.Joint{}, err
	}
	def := box3d.DefaultSphericalJointDef()
	def.Base.BodyA = bodyA
	def.Base.BodyB = bodyB
	def.Base.LocalFrameA = frameA
	def.Base.LocalFrameB = frameB
	if configure != nil {
		configure(&def)
	}
	return s.world.CreateSphericalJoint(def)
}

// ConnectWeld creates a rigid or soft 6-DOF WeldJoint locking nodeA and nodeB together
// at worldAnchor. If either node is Static, it is automatically placed in BodyA.
func (s *Space) ConnectWeld(nodeA, nodeB nt3d.NodeID, worldAnchor nt3dmath.Vec3, configure func(*box3d.WeldJointDef)) (box3d.Joint, error) {
	return s.ConnectWeldD(nodeA, nodeB, worldAnchor.D(), configure)
}

// ConnectWeldD is the float64 world-anchor variant of ConnectWeld.
func (s *Space) ConnectWeldD(nodeA, nodeB nt3d.NodeID, worldAnchor nt3dmath.Vec3d, configure func(*box3d.WeldJointDef)) (box3d.Joint, error) {
	first, second, _, err := s.OrderStaticFirst(nodeA, nodeB)
	if err != nil {
		return box3d.Joint{}, err
	}
	fA, err := LocalFrameAtWorld(first.body, worldAnchor, box3d.IdentityQuat())
	if err != nil {
		return box3d.Joint{}, err
	}
	fB, err := LocalFrameAtWorld(second.body, worldAnchor, box3d.IdentityQuat())
	if err != nil {
		return box3d.Joint{}, err
	}
	def := box3d.DefaultWeldJointDef()
	def.Base.BodyA = first.body
	def.Base.BodyB = second.body
	def.Base.LocalFrameA = fA
	def.Base.LocalFrameB = fB
	if configure != nil {
		configure(&def)
	}
	return s.world.CreateWeldJoint(def)
}

// ConnectWheel creates a vehicle WheelJoint attaching wheelNode (BodyB) to chassisNode
// (BodyA) at worldWheelAnchor, with suspension/steering along worldSuspensionAxis (local +X)
// and wheel spin around worldAxleAxis (local +Z).
func (s *Space) ConnectWheel(chassisNode, wheelNode nt3d.NodeID, worldWheelAnchor, worldSuspensionAxis, worldAxleAxis nt3dmath.Vec3, configure func(*box3d.WheelJointDef)) (box3d.Joint, error) {
	return s.ConnectWheelD(chassisNode, wheelNode, worldWheelAnchor.D(), worldSuspensionAxis, worldAxleAxis, configure)
}

// ConnectWheelD is the float64 world-anchor variant of ConnectWheel.
func (s *Space) ConnectWheelD(chassisNode, wheelNode nt3d.NodeID, worldWheelAnchor nt3dmath.Vec3d, worldSuspensionAxis, worldAxleAxis nt3dmath.Vec3, configure func(*box3d.WheelJointDef)) (box3d.Joint, error) {
	q, err := WheelFrameQuat(worldSuspensionAxis, worldAxleAxis)
	if err != nil {
		return box3d.Joint{}, err
	}
	bodyA, bodyB, frameA, frameB, err := s.LocalFramesD(chassisNode, wheelNode, worldWheelAnchor, q)
	if err != nil {
		return box3d.Joint{}, err
	}
	def := box3d.DefaultWheelJointDef()
	def.Base.BodyA = bodyA
	def.Base.BodyB = bodyB
	def.Base.LocalFrameA = frameA
	def.Base.LocalFrameB = frameB
	if configure != nil {
		configure(&def)
	}
	return s.world.CreateWheelJoint(def)
}

// ConnectParallel creates an angular-alignment ParallelJoint constraining the angle
// between worldAxis on nodeA and worldAxis on nodeB without restricting translation.
func (s *Space) ConnectParallel(nodeA, nodeB nt3d.NodeID, worldAxis nt3dmath.Vec3, configure func(*box3d.ParallelJointDef)) (box3d.Joint, error) {
	bA, bB, err := s.resolveJointPair(nodeA, nodeB)
	if err != nil {
		return box3d.Joint{}, err
	}
	q, err := AxisAlignedQuat(nt3dmath.Vec3{Z: 1}, worldAxis)
	if err != nil {
		return box3d.Joint{}, err
	}
	xfA, err := bA.body.Transform()
	if err != nil {
		return box3d.Joint{}, err
	}
	xfB, err := bB.body.Transform()
	if err != nil {
		return box3d.Joint{}, err
	}
	def := box3d.DefaultParallelJointDef()
	def.Base.BodyA = bA.body
	def.Base.BodyB = bB.body
	def.Base.LocalFrameA = box3d.LocalTransform{Q: xfA.Q.InvMul(q).Normalize()}
	def.Base.LocalFrameB = box3d.LocalTransform{Q: xfB.Q.InvMul(q).Normalize()}
	if configure != nil {
		configure(&def)
	}
	return s.world.CreateParallelJoint(def)
}

// ConnectMotor creates a 6-DOF relative velocity and pose-spring MotorJoint between
// nodeA and nodeB whose zero-error rest pose matches the bodies' current relative transform.
func (s *Space) ConnectMotor(nodeA, nodeB nt3d.NodeID, configure func(*box3d.MotorJointDef)) (box3d.Joint, error) {
	bA, bB, err := s.resolveJointPair(nodeA, nodeB)
	if err != nil {
		return box3d.Joint{}, err
	}
	xfB, err := bB.body.Transform()
	if err != nil {
		return box3d.Joint{}, err
	}
	fA, err := LocalFrameAtWorld(bA.body, ToNTVec3dFromPos(xfB.P), xfB.Q)
	if err != nil {
		return box3d.Joint{}, err
	}
	def := box3d.DefaultMotorJointDef()
	def.Base.BodyA = bA.body
	def.Base.BodyB = bB.body
	def.Base.LocalFrameA = fA
	def.Base.LocalFrameB = box3d.IdentityLocalTransform()
	if configure != nil {
		configure(&def)
	}
	return s.world.CreateMotorJoint(def)
}

// DisableCollision creates a non-physical FilterJoint that suppresses contact generation
// between nodeA and nodeB while leaving both free to collide with the rest of the world.
func (s *Space) DisableCollision(nodeA, nodeB nt3d.NodeID) (box3d.Joint, error) {
	bA, bB, err := s.resolveJointPair(nodeA, nodeB)
	if err != nil {
		return box3d.Joint{}, err
	}
	def := box3d.DefaultFilterJointDef()
	def.Base.BodyA = bA.body
	def.Base.BodyB = bB.body
	return s.world.CreateFilterJoint(def)
}
