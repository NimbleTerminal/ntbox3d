package ntbox3d

import "errors"

var (
	// ErrNilScene indicates a nil *nt3d.Scene was passed to NewSpace.
	ErrNilScene = errors.New("ntbox3d: nil scene")

	// ErrClosed indicates an operation was attempted on a closed Space or unbound Binding.
	ErrClosed = errors.New("ntbox3d: space is closed")

	// ErrInvalidConfig indicates an uninitialized or out-of-range Space Config.
	ErrInvalidConfig = errors.New("ntbox3d: invalid configuration")

	// ErrInvalidMode indicates an unrecognized binding Mode.
	ErrInvalidMode = errors.New("ntbox3d: invalid binding mode")

	// ErrInvalidAlpha indicates an interpolation factor outside [0, 1].
	ErrInvalidAlpha = errors.New("ntbox3d: interpolation alpha must be in [0, 1]")

	// ErrRootNode indicates an attempt to bind nt3d.Root as a rigid body.
	ErrRootNode = errors.New("ntbox3d: cannot bind scene root node")

	// ErrUnknownNode indicates a NodeID does not exist in the bound nt3d.Scene.
	ErrUnknownNode = errors.New("ntbox3d: unknown scene node")

	// ErrNodeAlreadyBound indicates a NodeID is already bound in this Space.
	ErrNodeAlreadyBound = errors.New("ntbox3d: scene node is already bound")

	// ErrNodeNotBound indicates a NodeID is not currently bound in this Space.
	ErrNodeNotBound = errors.New("ntbox3d: scene node is not bound")

	// ErrNonRigidTransform indicates a Scene transform has shear, reflection,
	// singular scale, or non-affine components that cannot represent a rigid pose.
	ErrNonRigidTransform = errors.New("ntbox3d: transform must be affine, un-sheared, and orientation-preserving")

	// ErrNilHull indicates a nil *nt3dwater.BuoyantHull was provided.
	ErrNilHull = errors.New("ntbox3d: nil buoyant hull")

	// ErrNilSurface indicates no nt3dwater.Surface was provided on the binding or space.
	ErrNilSurface = errors.New("ntbox3d: nil water surface")

	// ErrNotDynamic indicates a dynamic-only operation (such as attaching a BuoyantHull)
	// was attempted on a Static or Kinematic body.
	ErrNotDynamic = errors.New("ntbox3d: body must be dynamic")
)
