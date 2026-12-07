// Package ntbox3d integrates Box3D rigid-body physics (nimbleterminal.dev/box3d-go)
// with NT3D scenes (nimbleterminal.dev/nt3d) and water force providers
// (nimbleterminal.dev/nt3d/water).
//
// Conventions match NT3D and nt3dwater directly with no axis conversion:
//   - Right-handed Z-up world coordinates (default gravity is (0, 0, -9.81) m/s^2)
//   - Meters, kilograms, seconds, newtons, newton-meters, and radians
//   - float32 simulation state matching Box3D and nimbleterminal.dev/nt3d/math
//
// Scene nodes bound to a Space run in one of three modes:
//   - Static: world pose read once from Scene at bind time
//   - Kinematic: world pose pushed from Scene to Box3D via SetTargetTransform each fixed tick
//   - Dynamic: simulated by Box3D and pulled back into Scene in a single batched CGo call per tick
//
// Positive per-axis visual scale on Scene nodes is stripped when creating or
// updating Box3D rigid bodies (which require unscaled rigid transforms) and
// re-applied when writing current or interpolated poses back to Scene.
package ntbox3d
