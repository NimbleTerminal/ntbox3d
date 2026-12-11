package ntbox3d

import (
	"fmt"
	"math"

	box3d "nimbleterminal.dev/box3d-go"
	nt3dmath "nimbleterminal.dev/nt3d/math"
)

const (
	minRigidScale  = 1.0e-6
	maxRigidScale  = 1.0e6
	orthoTolerance = 1.0e-4
)

func isFinite32(x float32) bool {
	f := float64(x)
	return !math.IsNaN(f) && !math.IsInf(f, 0)
}

func isFinite64(x float64) bool {
	return !math.IsNaN(x) && !math.IsInf(x, 0)
}

func isFiniteNTVec3(v nt3dmath.Vec3) bool {
	return isFinite32(v.X) && isFinite32(v.Y) && isFinite32(v.Z)
}

// ToBoxVec3 converts an nt3dmath.Vec3 to a box3d.Vec3.
func ToBoxVec3(v nt3dmath.Vec3) box3d.Vec3 {
	return box3d.Vec3{X: v.X, Y: v.Y, Z: v.Z}
}

// ToNTVec3 converts a box3d.Vec3 to an nt3dmath.Vec3.
func ToNTVec3(v box3d.Vec3) nt3dmath.Vec3 {
	return nt3dmath.Vec3{X: v.X, Y: v.Y, Z: v.Z}
}

// ToBoxPos converts an nt3dmath.Vec3 world position to a box3d.Pos.
func ToBoxPos(v nt3dmath.Vec3) box3d.Pos {
	return box3d.Pos{
		X: box3d.PosScalar(v.X),
		Y: box3d.PosScalar(v.Y),
		Z: box3d.PosScalar(v.Z),
	}
}

// ToBoxPosd converts a float64 nt3dmath.Vec3d world position to a box3d.Pos,
// preserving full double precision when built with -tags=box3d_double.
func ToBoxPosd(v nt3dmath.Vec3d) box3d.Pos {
	return box3d.Pos{
		X: box3d.PosScalar(v.X),
		Y: box3d.PosScalar(v.Y),
		Z: box3d.PosScalar(v.Z),
	}
}

// ToNTVec3FromPos converts a box3d.Pos world position to an nt3dmath.Vec3.
func ToNTVec3FromPos(p box3d.Pos) nt3dmath.Vec3 {
	return nt3dmath.Vec3{
		X: float32(p.X),
		Y: float32(p.Y),
		Z: float32(p.Z),
	}
}

// ToNTVec3dFromPos converts a box3d.Pos world position to a float64 nt3dmath.Vec3d,
// preserving full double precision when built with -tags=box3d_double.
func ToNTVec3dFromPos(p box3d.Pos) nt3dmath.Vec3d {
	return nt3dmath.Vec3d{
		X: float64(p.X),
		Y: float64(p.Y),
		Z: float64(p.Z),
	}
}

// ToBoxQuat converts an nt3dmath.Quat to a box3d.Quat.
func ToBoxQuat(q nt3dmath.Quat) box3d.Quat {
	return box3d.Quat{X: q.X, Y: q.Y, Z: q.Z, W: q.W}
}

// ToNTQuat converts a box3d.Quat to an nt3dmath.Quat.
func ToNTQuat(q box3d.Quat) nt3dmath.Quat {
	return nt3dmath.Quat{X: q.X, Y: q.Y, Z: q.Z, W: q.W}
}

// ComposeMat4 builds a column-major nt3dmath.Mat4 from a rigid Box3D transform
// and a per-axis visual scale.
func ComposeMat4(xf box3d.Transform, scale nt3dmath.Vec3) nt3dmath.Mat4 {
	return nt3dmath.TRS(ToNTVec3FromPos(xf.P), ToNTQuat(xf.Q), scale)
}

// ComposeMat4d builds a float64 column-major nt3dmath.Mat4d from a rigid Box3D
// transform and a per-axis visual scale, preserving full double-precision world
// translations under -tags=box3d_double.
func ComposeMat4d(xf box3d.Transform, scale nt3dmath.Vec3) nt3dmath.Mat4d {
	return nt3dmath.TRSd(
		ToNTVec3dFromPos(xf.P),
		nt3dmath.Quatd{
			X: float64(xf.Q.X),
			Y: float64(xf.Q.Y),
			Z: float64(xf.Q.Z),
			W: float64(xf.Q.W),
		},
		scale.D(),
	)
}

// RigidMat4 builds an unscaled rigid column-major nt3dmath.Mat4 from a Box3D
// world position and unit orientation (suitable for nt3dwater.BodyState.Transform).
func RigidMat4(pos box3d.Pos, rot box3d.Quat) nt3dmath.Mat4 {
	return nt3dmath.TRS(ToNTVec3FromPos(pos), ToNTQuat(rot), nt3dmath.Vec3{X: 1, Y: 1, Z: 1})
}

// DecomposeMat4 decomposes an affine, un-sheared, right-handed nt3dmath.Mat4
// into a rigid Box3D transform (position and unit quaternion) plus positive
// per-axis visual scale. Non-finite elements return box3d.ErrNonFinite;
// shear, reflection, singular scale, or perspective terms return ErrNonRigidTransform.
func DecomposeMat4(m nt3dmath.Mat4) (box3d.Transform, nt3dmath.Vec3, error) {
	return decomposeMat4d(m.D())
}

// DecomposeMat4d decomposes a float64 affine, un-sheared, right-handed nt3dmath.Mat4d
// (such as Scene.NodeWorldTransform) into a rigid Box3D transform and positive
// per-axis visual scale without truncating large translations through float32.
func DecomposeMat4d(m nt3dmath.Mat4d) (box3d.Transform, nt3dmath.Vec3, error) {
	return decomposeMat4d(m)
}

func decomposeMat4d(m nt3dmath.Mat4d) (box3d.Transform, nt3dmath.Vec3, error) {
	if !m.IsFinite() {
		return box3d.Transform{}, nt3dmath.Vec3{}, box3d.ErrNonFinite
	}
	if m[3] != 0 || m[7] != 0 || m[11] != 0 || m[15] != 1 {
		return box3d.Transform{}, nt3dmath.Vec3{}, ErrNonRigidTransform
	}

	tx, ty, tz := m[12], m[13], m[14]
	if !isFinite64(tx) || !isFinite64(ty) || !isFinite64(tz) {
		return box3d.Transform{}, nt3dmath.Vec3{}, box3d.ErrNonFinite
	}
	limit := float64(box3d.HugeCoord)
	if math.Abs(tx) > limit || math.Abs(ty) > limit || math.Abs(tz) > limit {
		return box3d.Transform{}, nt3dmath.Vec3{}, fmt.Errorf("%w: position exceeds Box3D coordinate limit", ErrInvalidConfig)
	}

	sx := math.Sqrt(m[0]*m[0] + m[1]*m[1] + m[2]*m[2])
	sy := math.Sqrt(m[4]*m[4] + m[5]*m[5] + m[6]*m[6])
	sz := math.Sqrt(m[8]*m[8] + m[9]*m[9] + m[10]*m[10])
	if sx < minRigidScale || sy < minRigidScale || sz < minRigidScale ||
		sx > maxRigidScale || sy > maxRigidScale || sz > maxRigidScale {
		return box3d.Transform{}, nt3dmath.Vec3{}, ErrNonRigidTransform
	}

	r00, r10, r20 := m[0]/sx, m[1]/sx, m[2]/sx
	r01, r11, r21 := m[4]/sy, m[5]/sy, m[6]/sy
	r02, r12, r22 := m[8]/sz, m[9]/sz, m[10]/sz

	dotXY := r00*r01 + r10*r11 + r20*r21
	dotYZ := r01*r02 + r11*r12 + r21*r22
	dotZX := r02*r00 + r12*r10 + r22*r20
	if math.Abs(dotXY) > orthoTolerance || math.Abs(dotYZ) > orthoTolerance || math.Abs(dotZX) > orthoTolerance {
		return box3d.Transform{}, nt3dmath.Vec3{}, ErrNonRigidTransform
	}

	// Cross(col0, col1) · col2 must be +1 (proper right-handed rotation, no reflection).
	cx := r10*r21 - r20*r11
	cy := r20*r01 - r00*r21
	cz := r00*r11 - r10*r01
	handedness := cx*r02 + cy*r12 + cz*r22
	if handedness < 1.0-orthoTolerance {
		return box3d.Transform{}, nt3dmath.Vec3{}, ErrNonRigidTransform
	}

	var qx, qy, qz, qw float64
	tr := r00 + r11 + r22
	switch {
	case tr > 0:
		s := 2.0 * math.Sqrt(tr+1.0)
		qx = (r21 - r12) / s
		qy = (r02 - r20) / s
		qz = (r10 - r01) / s
		qw = 0.25 * s
	case r00 >= r11 && r00 >= r22:
		s := 2.0 * math.Sqrt(1.0+r00-r11-r22)
		qx = 0.25 * s
		qy = (r01 + r10) / s
		qz = (r02 + r20) / s
		qw = (r21 - r12) / s
	case r11 > r22:
		s := 2.0 * math.Sqrt(1.0+r11-r00-r22)
		qx = (r01 + r10) / s
		qy = 0.25 * s
		qz = (r12 + r21) / s
		qw = (r02 - r20) / s
	default:
		s := 2.0 * math.Sqrt(1.0+r22-r00-r11)
		qx = (r02 + r20) / s
		qy = (r12 + r21) / s
		qz = 0.25 * s
		qw = (r10 - r01) / s
	}

	qNorm := math.Sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
	if qNorm == 0 || math.IsNaN(qNorm) || math.IsInf(qNorm, 0) {
		return box3d.Transform{}, nt3dmath.Vec3{}, ErrNonRigidTransform
	}
	invNorm := 1.0 / qNorm

	xf := box3d.Transform{
		P: box3d.Pos{
			X: box3d.PosScalar(tx),
			Y: box3d.PosScalar(ty),
			Z: box3d.PosScalar(tz),
		},
		Q: box3d.Quat{
			X: float32(qx * invNorm),
			Y: float32(qy * invNorm),
			Z: float32(qz * invNorm),
			W: float32(qw * invNorm),
		},
	}
	scale := nt3dmath.Vec3{
		X: float32(sx),
		Y: float32(sy),
		Z: float32(sz),
	}
	return xf, scale, nil
}

func isFiniteBoxTransform(xf box3d.Transform) bool {
	return isFinite64(float64(xf.P.X)) &&
		isFinite64(float64(xf.P.Y)) &&
		isFinite64(float64(xf.P.Z)) &&
		isFinite32(xf.Q.X) &&
		isFinite32(xf.Q.Y) &&
		isFinite32(xf.Q.Z) &&
		isFinite32(xf.Q.W)
}

func mulQuat64(a, b box3d.Quat) box3d.Quat {
	ax, ay, az, aw := float64(a.X), float64(a.Y), float64(a.Z), float64(a.W)
	bx, by, bz, bw := float64(b.X), float64(b.Y), float64(b.Z), float64(b.W)
	qx := aw*bx + ax*bw + ay*bz - az*by
	qy := aw*by - ax*bz + ay*bw + az*bx
	qz := aw*bz + ax*by - ay*bx + az*bw
	qw := aw*bw - ax*bx - ay*by - az*bz
	n := math.Sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
	if n == 0 || math.IsNaN(n) || math.IsInf(n, 0) {
		return box3d.IdentityQuat()
	}
	inv := 1.0 / n
	return box3d.Quat{
		X: float32(qx * inv),
		Y: float32(qy * inv),
		Z: float32(qz * inv),
		W: float32(qw * inv),
	}
}

func rotateVec64(q box3d.Quat, vx, vy, vz float64) (float64, float64, float64) {
	qx, qy, qz, qw := float64(q.X), float64(q.Y), float64(q.Z), float64(q.W)
	n := math.Sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
	if n > 0 && !math.IsNaN(n) && !math.IsInf(n, 0) {
		inv := 1.0 / n
		qx *= inv
		qy *= inv
		qz *= inv
		qw *= inv
	}
	tx := 2.0 * (qy*vz - qz*vy)
	ty := 2.0 * (qz*vx - qx*vz)
	tz := 2.0 * (qx*vy - qy*vx)
	return vx + qw*tx + (qy*tz - qz*ty),
		vy + qw*ty + (qz*tx - qx*tz),
		vz + qw*tz + (qx*ty - qy*tx)
}

func composeRigidTransforms(base, localOffset box3d.Transform) box3d.Transform {
	ox, oy, oz := rotateVec64(base.Q, float64(localOffset.P.X), float64(localOffset.P.Y), float64(localOffset.P.Z))
	return box3d.Transform{
		P: box3d.Pos{
			X: box3d.PosScalar(float64(base.P.X) + ox),
			Y: box3d.PosScalar(float64(base.P.Y) + oy),
			Z: box3d.PosScalar(float64(base.P.Z) + oz),
		},
		Q: mulQuat64(base.Q, localOffset.Q),
	}
}

func stripRigidLocalOffset(bodyXF, localOffset box3d.Transform) box3d.Transform {
	invLocalQ := box3d.Quat{
		X: -localOffset.Q.X,
		Y: -localOffset.Q.Y,
		Z: -localOffset.Q.Z,
		W: localOffset.Q.W,
	}
	nodeQ := mulQuat64(bodyXF.Q, invLocalQ)
	ox, oy, oz := rotateVec64(nodeQ, float64(localOffset.P.X), float64(localOffset.P.Y), float64(localOffset.P.Z))
	return box3d.Transform{
		P: box3d.Pos{
			X: box3d.PosScalar(float64(bodyXF.P.X) - ox),
			Y: box3d.PosScalar(float64(bodyXF.P.Y) - oy),
			Z: box3d.PosScalar(float64(bodyXF.P.Z) - oz),
		},
		Q: nodeQ,
	}
}

// InterpolateTransform blends linearly between prev.P and curr.P and spherically
// (shortest-arc Slerp) between prev.Q and curr.Q for alpha in [0, 1].
func InterpolateTransform(prev, curr box3d.Transform, alpha float32) (box3d.Transform, error) {
	if !isFinite32(alpha) || !isFiniteBoxTransform(prev) || !isFiniteBoxTransform(curr) {
		return box3d.Transform{}, box3d.ErrNonFinite
	}
	if alpha < 0 || alpha > 1 {
		return box3d.Transform{}, ErrInvalidAlpha
	}
	return interpolateTransformUnchecked(prev, curr, alpha), nil
}

func interpolateTransformUnchecked(prev, curr box3d.Transform, alpha float32) box3d.Transform {
	if alpha <= 0 {
		return prev
	}
	if alpha >= 1 {
		return curr
	}
	u := float64(alpha)
	oneMinus := 1.0 - u
	pos := box3d.Pos{
		X: box3d.PosScalar(oneMinus*float64(prev.P.X) + u*float64(curr.P.X)),
		Y: box3d.PosScalar(oneMinus*float64(prev.P.Y) + u*float64(curr.P.Y)),
		Z: box3d.PosScalar(oneMinus*float64(prev.P.Z) + u*float64(curr.P.Z)),
	}
	q := ToNTQuat(prev.Q).Slerp(ToNTQuat(curr.Q), alpha)
	return box3d.Transform{
		P: pos,
		Q: ToBoxQuat(q),
	}
}
