package ntbox3d

import (
	box3d "nimbleterminal.dev/box3d-go"
	nt3dmath "nimbleterminal.dev/nt3d/math"
	nt3dwater "nimbleterminal.dev/nt3d/water"
	"sync"
)

// WaterBodyState builds an nt3dwater.BodyState from body's world-space center of mass,
// unit orientation, linear velocity, and angular velocity.
// Because it uses body.WorldCenterOfMass(), hull probe offsets relative to the center
// of mass remain accurate even when collision shapes are offset from body origin.
func WaterBodyState(body box3d.Body) (nt3dwater.BodyState, error) {
	com, err := body.WorldCenterOfMass()
	if err != nil {
		return nt3dwater.BodyState{}, err
	}
	rot, err := body.Rotation()
	if err != nil {
		return nt3dwater.BodyState{}, err
	}
	linVel, err := body.LinearVelocity()
	if err != nil {
		return nt3dwater.BodyState{}, err
	}
	angVel, err := body.AngularVelocity()
	if err != nil {
		return nt3dwater.BodyState{}, err
	}
	return nt3dwater.BodyState{
		Transform:       RigidMat4(com, rot),
		LinearVelocity:  ToNTVec3(linVel),
		AngularVelocity: ToNTVec3(angVel),
	}, nil
}

// comRelativeSurface shifts world-space wave queries by a float64 center-of-mass
// origin (ox, oy, oz) so BuoyantHull probe positions and vertical immersion checks
// retain sub-micrometer precision even at 25,000+ km coordinates under -tags=box3d_double.
type comRelativeSurface struct {
	base       nt3dwater.Surface
	ox, oy, oz float64
}

// comRelativeSurfacePool recycles scratch wrappers for the standalone ApplyBuoyantHull
// path, which has no per-Binding scratch to reuse.
var comRelativeSurfacePool = sync.Pool{New: func() any { return new(comRelativeSurface) }}

func (s *comRelativeSurface) AtWorld(x, y, time float64) (nt3dwater.WaveSample, error) {
	sample, err := s.base.AtWorld(s.ox+x, s.oy+y, time)
	if err != nil {
		return nt3dwater.WaveSample{}, err
	}
	sample.Position.Z = float32(float64(sample.Position.Z) - s.oz)
	return sample, nil
}

func evaluateBuoyantHull(body box3d.Body, hull *nt3dwater.BuoyantHull, surface nt3dwater.Surface, time float64, scratch *comRelativeSurface) (nt3dwater.Forces, error) {
	if hull == nil {
		return nt3dwater.Forces{}, ErrNilHull
	}
	if surface == nil {
		return nt3dwater.Forces{}, ErrNilSurface
	}
	bodyType, err := body.Type()
	if err != nil {
		return nt3dwater.Forces{}, err
	}
	if bodyType != box3d.DynamicBody {
		return nt3dwater.Forces{}, ErrNotDynamic
	}

	com, err := body.WorldCenterOfMass()
	if err != nil {
		return nt3dwater.Forces{}, err
	}
	rot, err := body.Rotation()
	if err != nil {
		return nt3dwater.Forces{}, err
	}
	linVel, err := body.LinearVelocity()
	if err != nil {
		return nt3dwater.Forces{}, err
	}
	angVel, err := body.AngularVelocity()
	if err != nil {
		return nt3dwater.Forces{}, err
	}

	relState := nt3dwater.BodyState{
		Transform:       RigidMat4(box3d.Pos{}, rot),
		LinearVelocity:  ToNTVec3(linVel),
		AngularVelocity: ToNTVec3(angVel),
	}
	rs := scratch
	if rs == nil {
		rs = comRelativeSurfacePool.Get().(*comRelativeSurface)
		defer comRelativeSurfacePool.Put(rs)
	}
	rs.base = surface
	rs.ox = float64(com.X)
	rs.oy = float64(com.Y)
	rs.oz = float64(com.Z)
	loads, err := hull.Forces(rs, relState, time)
	rs.base = nil
	if err != nil {
		return nt3dwater.Forces{}, err
	}
	if !isFiniteNTVec3(loads.Force) || !isFiniteNTVec3(loads.Torque) {
		return nt3dwater.Forces{}, box3d.ErrNonFinite
	}
	return loads, nil
}

func applyEvaluatedWaterLoads(body box3d.Body, loads nt3dwater.Forces) error {
	var zero nt3dmath.Vec3
	wasAwake, _ := body.IsAwake()
	if loads.Force != zero {
		if err := body.ApplyForceToCenter(ToBoxVec3(loads.Force), true); err != nil {
			return err
		}
	}
	if loads.Torque != zero {
		if err := body.ApplyTorque(ToBoxVec3(loads.Torque), true); err != nil {
			if loads.Force != zero {
				_ = body.ApplyForceToCenter(ToBoxVec3(loads.Force.Scale(-1)), false)
				if !wasAwake {
					_ = body.SetAwake(false)
				}
			}
			return err
		}
	}
	return nil
}

func undoEvaluatedWaterLoads(body box3d.Body, loads nt3dwater.Forces) {
	var zero nt3dmath.Vec3
	if loads.Force != zero {
		_ = body.ApplyForceToCenter(ToBoxVec3(loads.Force.Scale(-1)), false)
	}
	if loads.Torque != zero {
		_ = body.ApplyTorque(ToBoxVec3(loads.Torque.Scale(-1)), false)
	}
}

// ApplyBuoyantHull evaluates hull against surface at time (in seconds) using body's
// current center-of-mass rigid pose and velocities (preserving full float64 world
// probe coordinates under -tags=box3d_double), applies any resulting world-space
// Force and Torque about the center of mass, and returns the full nt3dwater.Forces
// breakdown for HUD/telemetry inspection.
//
// Gravity is intentionally excluded from water loads because Box3D integrates world
// gravity on dynamic bodies directly. When both Force and Torque are zero (a completely
// dry hull), sleeping bodies are left asleep until water reaches at least one probe.
func ApplyBuoyantHull(body box3d.Body, hull *nt3dwater.BuoyantHull, surface nt3dwater.Surface, time float64) (nt3dwater.Forces, error) {
	loads, err := evaluateBuoyantHull(body, hull, surface, time, nil)
	if err != nil {
		return nt3dwater.Forces{}, err
	}
	if err := applyEvaluatedWaterLoads(body, loads); err != nil {
		return nt3dwater.Forces{}, err
	}
	return loads, nil
}

func (b *Binding) effectiveSurface() nt3dwater.Surface {
	if b.waterSurface != nil {
		return b.waterSurface
	}
	if b.space != nil {
		return b.space.waterSurface
	}
	return nil
}

// AttachBuoyantHull attaches hull to a Dynamic binding so Space.Step() automatically
// evaluates and applies water forces and torques each fixed tick.
// If surface is nil, Space.WaterSurface() is used on each step.
func (b *Binding) AttachBuoyantHull(hull *nt3dwater.BuoyantHull, surface nt3dwater.Surface) error {
	if !b.IsValid() {
		return ErrClosed
	}
	if b.mode != Dynamic {
		return ErrNotDynamic
	}
	if hull == nil {
		return ErrNilHull
	}
	b.hull = hull
	b.waterSurface = surface
	b.lastWaterForces = nt3dwater.Forces{}
	return nil
}

// DetachBuoyantHull removes any BuoyantHull previously attached to b.
func (b *Binding) DetachBuoyantHull() {
	if b == nil {
		return
	}
	b.hull = nil
	b.waterSurface = nil
	b.lastWaterForces = nt3dwater.Forces{}
}

// BuoyantHull returns the BuoyantHull currently attached to b, or nil.
func (b *Binding) BuoyantHull() *nt3dwater.BuoyantHull {
	if b == nil {
		return nil
	}
	return b.hull
}

// LastWaterForces returns the nt3dwater.Forces evaluated on b during the most recent
// Space.Step() (zero if no BuoyantHull is attached or Step has not yet run).
func (b *Binding) LastWaterForces() nt3dwater.Forces {
	if b == nil {
		return nt3dwater.Forces{}
	}
	return b.lastWaterForces
}
