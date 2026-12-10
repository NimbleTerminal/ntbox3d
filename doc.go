// Package ntbox3d integrates Box3D rigid-body physics (nimbleterminal.dev/box3d-go)
// with NT3D scenes (nimbleterminal.dev/nt3d) and water force providers
// (nimbleterminal.dev/nt3d/water).
//
// Conventions match NT3D and nt3dwater directly with no axis conversion:
//   - Right-handed Z-up world coordinates (default gravity is (0, 0, -9.81) m/s^2)
//   - Meters, kilograms, seconds, newtons, newton-meters, and radians
//   - Single-precision (float32) world coordinates by default, or full double-precision
//     (float64) world coordinates with -tags=box3d_double paired with nt3d.Scene.SetNodeOrigin
//
// Scene nodes bound to a Space run in one of three modes:
//   - Static: world pose read once from Scene at bind time
//   - Kinematic: world pose pushed from Scene to Box3D via SetTargetTransform each fixed tick
//   - Dynamic: simulated by Box3D and pulled back into Scene in a single batched CGo call per tick
//
// Positive per-axis visual scale on Scene nodes is stripped when creating or
// updating Box3D rigid bodies (which require unscaled rigid transforms) and
// re-applied when writing current or interpolated poses back to Scene.
//
// Beyond rigid-body scene synchronization and Gerstner-wave buoyancy, ntbox3d provides:
//   - World-space joint builders (ConnectDistance, ConnectRevolute, ConnectPrismatic,
//     ConnectSpherical, ConnectWeld, ConnectWheel, ConnectParallel, ConnectMotor, DisableCollision)
//   - Convex Hull, multi-material static Mesh, multi-material/hole-enabled Z-up HeightField,
//     and byte-serializable static Compound converters
//   - CharacterMover wrapping Box3D's CollideMover, SolvePlanes, ClipVector, and CastMover
//   - DebugDrawer rendering World.Draw and deterministic 'B3RC' RecPlayer frames into an unlit
//     nt3d.Scene overlay node
package ntbox3d
