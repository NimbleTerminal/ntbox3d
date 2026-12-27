package ntbox3d_test

import (
	"errors"
	"fmt"
	"math"
	"testing"

	box3d "nimbleterminal.dev/box3d-go"
	"nimbleterminal.dev/nt3d"
	nt3dmath "nimbleterminal.dev/nt3d/math"
	"nimbleterminal.dev/ntbox3d"
)

// testCar is a 400 kg box on four tires.
type testCar struct {
	scene *nt3d.Scene
	space *ntbox3d.Space
	node  nt3d.NodeID
	bind  *ntbox3d.Binding
	tires []*ntbox3d.Tire
}

var testCarMounts = [4][2]float32{{0.7, 0.55}, {0.7, -0.55}, {-0.7, 0.55}, {-0.7, -0.55}}

func newTireSpace(t *testing.T) (*nt3d.Scene, *ntbox3d.Space) {
	t.Helper()
	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		t.Fatalf("NewSpace: %v", err)
	}
	t.Cleanup(func() { _ = space.Close() })
	return scene, space
}

func addSlab(t *testing.T, scene *nt3d.Scene, space *ntbox3d.Space, name string, mode ntbox3d.Mode, center, half nt3dmath.Vec3, def box3d.ShapeDef) *ntbox3d.Binding {
	t.Helper()
	node := addNodeAt(t, scene, name, center)
	bind, _, err := space.BindBox(node, mode, def, half)
	if err != nil {
		t.Fatalf("BindBox(%s): %v", name, err)
	}
	return bind
}

func newTestCar(t *testing.T, scene *nt3d.Scene, space *ntbox3d.Space, pos nt3dmath.Vec3, configure func(i int, cfg *ntbox3d.TireConfig)) *testCar {
	t.Helper()
	car := &testCar{scene: scene, space: space}
	car.node = addNodeAt(t, scene, "car", pos)
	bind, _, err := space.BindBox(car.node, ntbox3d.Dynamic, densityDef(500), nt3dmath.Vec3{X: 1.0, Y: 0.5, Z: 0.2})
	if err != nil {
		t.Fatalf("BindBox(car): %v", err)
	}
	car.bind = bind
	for i, m := range testCarMounts {
		cfg := ntbox3d.DefaultTireConfig()
		cfg.Mount = nt3dmath.Vec3{X: m[0], Y: m[1], Z: -0.1}
		if configure != nil {
			configure(i, &cfg)
		}
		tire, err := bind.AttachTire(cfg)
		if err != nil {
			t.Fatalf("AttachTire(%d): %v", i, err)
		}
		car.tires = append(car.tires, tire)
	}
	return car
}

func (c *testCar) drive(force float32) {
	for _, tire := range c.tires {
		_ = tire.SetDriveForce(force)
	}
}

func (c *testCar) brake(force float32) {
	for _, tire := range c.tires {
		_ = tire.SetBrakeForce(force)
	}
}

func (c *testCar) steerFront(angle float32) {
	_ = c.tires[0].SetSteer(angle)
	_ = c.tires[1].SetSteer(angle)
}

func (c *testCar) forwardSpeed() float64 {
	v, _ := c.bind.Body().LinearVelocity()
	fwd := c.bind.CurrentTransform().Q.RotateVector(box3d.Vec3{X: 1})
	return float64(v.Dot(fwd))
}

func (c *testCar) totalLoad() float64 {
	var sum float64
	for _, tire := range c.tires {
		sum += float64(tire.NormalForce())
	}
	return sum
}

func flatGround(t *testing.T, scene *nt3d.Scene, space *ntbox3d.Space) *ntbox3d.Binding {
	t.Helper()
	return addSlab(t, scene, space, "ground", ntbox3d.Static, nt3dmath.Vec3{Z: -0.5}, nt3dmath.Vec3{X: 200, Y: 200, Z: 0.5}, box3d.DefaultShapeDef())
}

// A chassis with no wheel bodies must stand on its four tires, carry exactly its weight on them,
// fall asleep when parked, and accelerate and brake as its drive and brake forces say.
func TestTiresCarryDriveAndBrake(t *testing.T) {
	scene, space := newTireSpace(t)
	ground := flatGround(t, scene, space)
	car := newTestCar(t, scene, space, nt3dmath.Vec3{Z: 1.0}, nil)
	const weight = 400 * 9.81

	stepN(t, space, 240)
	xf := car.bind.CurrentTransform()
	if up := xf.Q.RotateVector(box3d.Vec3{Z: 1}); up.Z < 0.9999 {
		t.Fatalf("parked car is not level: up=%+v", up)
	}
	if math.Abs(float64(xf.P.X)) > 0.01 || math.Abs(float64(xf.P.Y)) > 0.01 {
		t.Fatalf("parked car crept to (%.3f, %.3f)", xf.P.X, xf.P.Y)
	}
	if load := car.totalLoad(); math.Abs(load-weight) > 0.01*weight {
		t.Fatalf("tires carry %.0f N, want the car's weight %.0f N", load, weight)
	}
	for i, tire := range car.tires {
		if !tire.Grounded() || !tire.Joint().IsValid() || tire.GroundBody() != ground.Body() {
			t.Fatalf("tire %d: grounded=%v joint=%v ground=%v", i, tire.Grounded(), tire.Joint().IsValid(), tire.GroundBody())
		}
		// The default suspension settles inside its travel, with room both ways.
		if l := tire.SuspensionLength(); l < 0.06 || l > 0.18 {
			t.Fatalf("tire %d rests at suspension length %.3f, want inside (0.06, 0.18) of its 0.20 travel", i, l)
		}
		if n := tire.ContactNormal(); n.Z < 0.999 {
			t.Fatalf("tire %d ground normal %+v, want straight up", i, n)
		}
		// The body origin sits Mount.Z above the mount, the hub hangs below it, the contact a radius below that.
		wantZ := float64(xf.P.Z) - 0.1 - float64(tire.SuspensionLength()) - 0.35
		if cz := tire.ContactPoint().Z; math.Abs(cz-wantZ) > 0.002 || math.Abs(cz) > 0.002 {
			t.Fatalf("tire %d contact at Z=%.4f, want %.4f on the ground", i, cz, wantZ)
		}
	}
	if awake, _ := car.bind.Body().IsAwake(); awake {
		t.Fatalf("parked car never fell asleep")
	}

	// 4 x 300 N on 400 kg is 3 m/s^2, less 0.02 g of rolling resistance.
	car.drive(300)
	stepN(t, space, 120)
	wantSpeed := 2 * (3 - 0.02*9.81)
	if v := car.forwardSpeed(); math.Abs(v-wantSpeed) > 0.05*wantSpeed {
		t.Fatalf("speed after 2 s of drive: got %.2f m/s, want %.2f m/s", v, wantSpeed)
	}
	for i, tire := range car.tires {
		if got := tire.AppliedDriveForce(); got != 300 {
			t.Fatalf("tire %d applied %.1f N of drive, want 300", i, got)
		}
		if spin, want := float64(tire.SpinSpeed()), car.forwardSpeed()/0.35; math.Abs(spin-want) > 0.03*want {
			t.Fatalf("tire %d spins at %.2f rad/s, want %.2f for its ground speed", i, spin, want)
		}
	}

	// More drive than the tires can hold is cut to RollingFriction times the wheel load. The load
	// shifts rearward under power, so check the limit across all four wheels.
	car.drive(1.0e6)
	stepN(t, space, 2)
	var applied float64
	for i, tire := range car.tires {
		got := tire.AppliedDriveForce()
		if got <= 300 || got > tire.Config().RollingFriction*weight {
			t.Fatalf("tire %d applied %.0f N of a 1 MN command", i, got)
		}
		applied += float64(got)
	}
	if limit := float64(car.tires[0].Config().RollingFriction) * weight; math.Abs(applied-limit) > 0.10*limit {
		t.Fatalf("tires applied %.0f N of a 4 MN command, want their grip limit of about %.0f N", applied, limit)
	}

	// Brakes stop the car and hold it; a locked wheel reports saturation.
	car.drive(0)
	car.brake(4000)
	stepN(t, space, 3)
	saturated := 0
	for _, tire := range car.tires {
		if tire.Saturated() && tire.RollingForce() != 0 {
			saturated++
		}
	}
	if saturated == 0 {
		t.Fatalf("no tire reports sliding under a hard brake")
	}
	stepN(t, space, 240)
	if v := car.forwardSpeed(); math.Abs(v) > 0.01 {
		t.Fatalf("braked car still moving at %.3f m/s", v)
	}
	if awake, _ := car.bind.Body().IsAwake(); awake {
		t.Fatalf("braked car never fell asleep")
	}
}

// The wheel is cast as a ring rounded by its tread: a thin disc, an ordinary tire, and a ball all
// have to meet the ground exactly at their radius.
func TestTireWheelShapes(t *testing.T) {
	for _, halfWidth := range []float32{0, 0.004, 0.10, 0.35} {
		scene, space := newTireSpace(t)
		flatGround(t, scene, space)
		car := newTestCar(t, scene, space, nt3dmath.Vec3{Z: 0.75}, func(_ int, cfg *ntbox3d.TireConfig) {
			cfg.HalfWidth = halfWidth
		})
		stepN(t, space, 240)
		if load := car.totalLoad(); math.Abs(load-400*9.81) > 0.01*400*9.81 {
			t.Fatalf("half width %.3f: tires carry %.0f N, want the car's weight", halfWidth, load)
		}
		chassisZ := float64(car.bind.CurrentTransform().P.Z)
		for i, tire := range car.tires {
			if cz := tire.ContactPoint().Z; math.Abs(cz) > 0.002 {
				t.Fatalf("half width %.3f: tire %d contact at Z=%.4f, want the ground at 0", halfWidth, i, cz)
			}
			// Hub height above the ground is the wheel radius.
			if hub := chassisZ - 0.1 - float64(tire.SuspensionLength()); math.Abs(hub-0.35) > 0.004 {
				t.Fatalf("half width %.3f: tire %d hub rides %.4f m above the ground, want its 0.35 m radius", halfWidth, i, hub)
			}
		}
		car.drive(300)
		stepN(t, space, 60)
		if v := car.forwardSpeed(); v < 2.5 {
			t.Fatalf("half width %.3f: car reached only %.2f m/s after 1 s of drive", halfWidth, v)
		}
	}
}

func TestTiresSteerSleepAndWheelNodes(t *testing.T) {
	scene, space := newTireSpace(t)
	flatGround(t, scene, space)

	var wheelNodes [4]nt3d.NodeID
	carNode := nt3d.NodeID(0)
	car := (*testCar)(nil)
	{
		// Wheel nodes must exist under the chassis node before the tires are attached.
		c := &testCar{scene: scene, space: space}
		c.node = addNodeAt(t, scene, "car", nt3dmath.Vec3{Z: 0.75})
		carNode = c.node
		bind, _, err := space.BindBox(c.node, ntbox3d.Dynamic, densityDef(500), nt3dmath.Vec3{X: 1.0, Y: 0.5, Z: 0.2})
		if err != nil {
			t.Fatalf("BindBox: %v", err)
		}
		c.bind = bind
		for i, m := range testCarMounts {
			wheel := addNodeAt(t, scene, fmt.Sprintf("wheel-%d", i), nt3dmath.Vec3{})
			cfg := ntbox3d.DefaultTireConfig()
			cfg.Mount = nt3dmath.Vec3{X: m[0], Y: m[1], Z: -0.1}
			cfg.WheelNode = wheel
			if _, err := bind.AttachTire(cfg); !errors.Is(err, ntbox3d.ErrInvalidConfig) {
				t.Fatalf("AttachTire with a wheel node outside the chassis: got %v, want ErrInvalidConfig", err)
			}
			if err := scene.Reparent(wheel, c.node); err != nil {
				t.Fatalf("Reparent: %v", err)
			}
			tire, err := bind.AttachTire(cfg)
			if err != nil {
				t.Fatalf("AttachTire(%d): %v", i, err)
			}
			c.tires = append(c.tires, tire)
			wheelNodes[i] = wheel
		}
		car = c
	}
	if got := car.bind.Tires(); len(got) != 4 || got[0] != car.tires[0] {
		t.Fatalf("Binding.Tires() = %d tires", len(got))
	}

	stepN(t, space, 240)
	if awake, _ := car.bind.Body().IsAwake(); awake {
		t.Fatalf("parked car never fell asleep")
	}
	// Each wheel node sits at its hub under the chassis node.
	for i, tire := range car.tires {
		local, ok := scene.NodeTransform(wheelNodes[i])
		if !ok {
			t.Fatalf("wheel node %d vanished", i)
		}
		hub := tire.HubLocal()
		if math.Abs(float64(local[12]-hub.X)) > 1e-5 || math.Abs(float64(local[13]-hub.Y)) > 1e-5 || math.Abs(float64(local[14]-hub.Z)) > 1e-5 {
			t.Fatalf("wheel node %d at (%.3f, %.3f, %.3f), want its hub %+v", i, local[12], local[13], local[14], hub)
		}
		if want := -0.1 - tire.SuspensionLength(); math.Abs(float64(hub.Z-want)) > 1e-5 {
			t.Fatalf("tire %d hub Z %.4f, want %.4f", i, hub.Z, want)
		}
	}

	// A sleeping car is left alone: no Scene writes, and repeating the same command does not wake it.
	rev := scene.Revision()
	car.steerFront(0)
	car.brake(0)
	stepN(t, space, 30)
	if awake, _ := car.bind.Body().IsAwake(); awake {
		t.Fatalf("an unchanged command woke the parked car")
	}
	if scene.Revision() != rev {
		t.Fatalf("a sleeping car rewrote its Scene nodes")
	}
	// A new steering angle wakes it, and the steered wheel nodes turn with it.
	car.steerFront(0.3)
	stepN(t, space, 1)
	if awake, _ := car.bind.Body().IsAwake(); !awake {
		t.Fatalf("steering did not wake the parked car")
	}
	if car.tires[0].Steer() != 0.3 || car.tires[2].Steer() != 0 {
		t.Fatalf("Steer() = %.2f front, %.2f rear", car.tires[0].Steer(), car.tires[2].Steer())
	}
	frontLocal, _ := scene.NodeTransform(wheelNodes[0])
	rearLocal, _ := scene.NodeTransform(wheelNodes[2])
	if yaw := math.Atan2(float64(frontLocal[1]), float64(frontLocal[0])); math.Abs(yaw-0.3) > 1e-3 {
		t.Fatalf("steered wheel node yaw %.3f rad, want 0.300", yaw)
	}
	if yaw := math.Atan2(float64(rearLocal[1]), float64(rearLocal[0])); math.Abs(yaw) > 1e-3 {
		t.Fatalf("rear wheel node yaw %.3f rad, want 0", yaw)
	}

	// Driving with left lock turns the car left on a circle set by its wheelbase, and rolls the wheels.
	car.drive(250)
	spin0 := car.tires[2].SpinAngle()
	stepN(t, space, 45)
	if car.tires[2].SpinAngle() == spin0 || car.tires[2].SpinSpeed() <= 0 {
		t.Fatalf("rear wheel did not roll forward: angle %.3f -> %.3f, speed %.3f", spin0, car.tires[2].SpinAngle(), car.tires[2].SpinSpeed())
	}
	car.drive(60)
	stepN(t, space, 240)
	w, _ := car.bind.Body().AngularVelocity()
	speed := car.forwardSpeed()
	if w.Z <= 0.1 {
		t.Fatalf("left lock did not turn the car left: yaw rate %.3f rad/s at %.2f m/s", w.Z, speed)
	}
	// Bicycle model: yaw rate = v tan(steer) / wheelbase, here 1.4 m.
	if want := speed * math.Tan(0.3) / 1.4; math.Abs(float64(w.Z)-want) > 0.2*want {
		t.Fatalf("yaw rate %.3f rad/s at %.2f m/s, want about %.3f", w.Z, speed, want)
	}
	if up := car.bind.CurrentTransform().Q.RotateVector(box3d.Vec3{Z: 1}); up.Z < 0.97 {
		t.Fatalf("car rolled over in a gentle turn: up=%+v", up)
	}

	// Unbinding the chassis invalidates its tires and leaves the wheel nodes in the Scene.
	if err := space.Unbind(carNode); err != nil {
		t.Fatalf("Unbind: %v", err)
	}
	for i, tire := range car.tires {
		if tire.IsValid() || tire.Grounded() || tire.Joint().IsValid() {
			t.Fatalf("tire %d survived its chassis", i)
		}
		if err := tire.SetConfig(tire.Config()); !errors.Is(err, ntbox3d.ErrClosed) {
			t.Fatalf("SetConfig on a dead tire: got %v, want ErrClosed", err)
		}
	}
	if len(car.bind.Tires()) != 0 {
		t.Fatalf("an unbound chassis still lists tires")
	}
	stepN(t, space, 5)
}

// Wheels must change joints as they roll from one body to the next, including onto bodies that
// move, without dropping or kicking the chassis, and push a loose ground body back as they drive.
func TestTiresFollowChangingGround(t *testing.T) {
	scene, space := newTireSpace(t)
	// Two static slabs butted together at X = 5, then a heavy loose plate resting on a third.
	first := addSlab(t, scene, space, "first", ntbox3d.Static, nt3dmath.Vec3{X: -5, Z: -0.5}, nt3dmath.Vec3{X: 10, Y: 5, Z: 0.5}, box3d.DefaultShapeDef())
	second := addSlab(t, scene, space, "second", ntbox3d.Static, nt3dmath.Vec3{X: 10, Z: -0.5}, nt3dmath.Vec3{X: 5, Y: 5, Z: 0.5}, box3d.DefaultShapeDef())
	addSlab(t, scene, space, "bed", ntbox3d.Static, nt3dmath.Vec3{X: 55, Z: -0.7}, nt3dmath.Vec3{X: 40, Y: 5, Z: 0.5}, box3d.DefaultShapeDef())
	plateDef := densityDef(50) // 1600 kg on a frictionless bed, so the tires can shove it
	plateDef.Friction = 0
	plate := addSlab(t, scene, space, "plate", ntbox3d.Dynamic, nt3dmath.Vec3{X: 25, Z: -0.1}, nt3dmath.Vec3{X: 10, Y: 4, Z: 0.1}, plateDef)

	car := newTestCar(t, scene, space, nt3dmath.Vec3{Z: 0.75}, nil)
	stepN(t, space, 120)
	for i, tire := range car.tires {
		if tire.GroundBody() != first.Body() {
			t.Fatalf("tire %d did not start on the first slab", i)
		}
	}
	restZ := car.bind.CurrentTransform().P.Z

	car.drive(250)
	seenSecond, seenPlate := false, false
	var worstDrop, worstKick float64
	for range 600 {
		stepN(t, space, 1)
		x := float64(car.bind.CurrentTransform().P.X)
		front := car.tires[0].GroundBody()
		seenSecond = seenSecond || front == second.Body()
		seenPlate = seenPlate || front == plate.Body()
		if x < 12 { // still clear of the seam onto the plate
			dz := float64(car.bind.CurrentTransform().P.Z - restZ)
			worstDrop, worstKick = math.Min(worstDrop, dz), math.Max(worstKick, dz)
		}
		if x > 18 {
			break
		}
	}
	if !seenSecond || !seenPlate {
		t.Fatalf("front tire never changed ground: second=%v plate=%v at X=%.2f", seenSecond, seenPlate, car.bind.CurrentTransform().P.X)
	}
	if worstDrop < -0.01 || worstKick > 0.01 {
		t.Fatalf("chassis jolted crossing between static slabs: dz in [%.4f, %.4f] m", worstDrop, worstKick)
	}
	for i, tire := range car.tires {
		if tire.GroundBody() != plate.Body() || !tire.Joint().IsValid() {
			t.Fatalf("tire %d is not standing on the loose plate", i)
		}
	}
	if load := car.totalLoad(); math.Abs(load-400*9.81) > 0.05*400*9.81 {
		t.Fatalf("tires carry %.0f N on the plate, want the car's weight", load)
	}
	// Drive is a force between the tire and its ground: reversing hard on the loose plate shoves
	// the plate forward. (The slab behind it blocks the plate the other way.)
	plateV0, _ := plate.Body().LinearVelocity()
	car.drive(-250)
	stepN(t, space, 60)
	plateV1, _ := plate.Body().LinearVelocity()
	// 1000 N on the 1600 kg plate for a second is 0.625 m/s.
	if dv := float64(plateV1.X - plateV0.X); dv < 0.5 || dv > 0.8 {
		t.Fatalf("reversing on the loose plate changed its speed by %.3f m/s, want about +0.63", dv)
	}

	// Removing the body under the wheels drops them: no joint, no ground, full droop.
	car.drive(0)
	car.brake(4000)
	if err := space.Unbind(plate.Node()); err != nil {
		t.Fatalf("Unbind(plate): %v", err)
	}
	stepN(t, space, 2)
	for i, tire := range car.tires {
		if tire.Grounded() || tire.Joint().IsValid() || tire.GroundBody() != (box3d.Body{}) {
			t.Fatalf("tire %d still grounded after its ground was removed", i)
		}
		if tire.SuspensionLength() != tire.Config().Travel || tire.NormalForce() != 0 || tire.AppliedDriveForce() != 0 {
			t.Fatalf("airborne tire %d: length %.3f load %.1f drive %.1f", i, tire.SuspensionLength(), tire.NormalForce(), tire.AppliedDriveForce())
		}
	}
	// It lands on the bed below, brakes to a stop, and stands on its tires again.
	stepN(t, space, 300)
	if v := car.forwardSpeed(); math.Abs(v) > 0.01 {
		t.Fatalf("car still moving at %.2f m/s after landing on its brakes", v)
	}
	if load := car.totalLoad(); math.Abs(load-400*9.81) > 0.05*400*9.81 {
		t.Fatalf("tires carry %.0f N after landing, want the car's weight", load)
	}
}

func TestTiresHoldASlopeAndIgnoreWalls(t *testing.T) {
	scene, space := newTireSpace(t)
	// A 15 degree ramp rising along +X.
	slope := 15 * math.Pi / 180
	rampNode := addNodeAt(t, scene, "ramp", nt3dmath.Vec3{})
	if err := scene.SetTransform(rampNode, nt3dmath.RotationY(-slope)); err != nil {
		t.Fatalf("SetTransform: %v", err)
	}
	ramp, _, err := space.BindBox(rampNode, ntbox3d.Static, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 30, Y: 10, Z: 0.5})
	if err != nil {
		t.Fatalf("BindBox(ramp): %v", err)
	}
	_ = ramp

	// Park the car on the ramp, nose uphill, 0.75 m above its surface.
	q, err := box3d.QuatFromAxisAngle(box3d.Vec3{Y: 1}, float32(-slope))
	if err != nil {
		t.Fatalf("QuatFromAxisAngle: %v", err)
	}
	normal := q.RotateVector(box3d.Vec3{Z: 1})
	car := newTestCar(t, scene, space, nt3dmath.Vec3{}, nil)
	if err := car.bind.Teleport(box3d.Transform{P: box3d.Pos{}.Offset(normal.Scale(0.5 + 0.75)), Q: q}); err != nil {
		t.Fatalf("Teleport: %v", err)
	}
	car.brake(3000)
	stepN(t, space, 300)
	parked := car.bind.CurrentTransform().P
	stepN(t, space, 300)
	held := car.bind.CurrentTransform().P
	if d := held.Sub(parked).Length(); d > 0.005 {
		t.Fatalf("braked car slid %.4f m down a 15 degree ramp in 5 s", d)
	}
	for i, tire := range car.tires {
		if n := tire.ContactNormal(); math.Abs(float64(n.X-normal.X)) > 0.01 || math.Abs(float64(n.Z-normal.Z)) > 0.01 {
			t.Fatalf("tire %d ground normal %+v, want the ramp normal %+v", i, n, normal)
		}
	}

	// Brakes off: it rolls back down the ramp.
	car.brake(0)
	stepN(t, space, 120)
	if v := car.forwardSpeed(); v > -1.0 {
		t.Fatalf("unbraked car on a ramp rolls at %.2f m/s, want it running backward", v)
	}
}

func TestTireValidationAndLifecycle(t *testing.T) {
	scene, space := newTireSpace(t)
	ground := flatGround(t, scene, space)
	good := ntbox3d.DefaultTireConfig()

	if _, err := ground.AttachTire(good); !errors.Is(err, ntbox3d.ErrNotDynamic) {
		t.Fatalf("AttachTire on Static: got %v, want ErrNotDynamic", err)
	}
	car := newTestCar(t, scene, space, nt3dmath.Vec3{Z: 0.75}, nil)
	nan := float32(math.NaN())
	for name, tc := range map[string]struct {
		mutate func(*ntbox3d.TireConfig)
		want   error
	}{
		"zero value":        {func(c *ntbox3d.TireConfig) { *c = ntbox3d.TireConfig{} }, ntbox3d.ErrInvalidConfig},
		"zero radius":       {func(c *ntbox3d.TireConfig) { c.Radius = 0 }, ntbox3d.ErrInvalidConfig},
		"wide tread":        {func(c *ntbox3d.TireConfig) { c.HalfWidth = 0.5 }, ntbox3d.ErrInvalidConfig},
		"negative travel":   {func(c *ntbox3d.TireConfig) { c.Travel = -0.1 }, ntbox3d.ErrInvalidConfig},
		"NaN hertz":         {func(c *ntbox3d.TireConfig) { c.SuspensionHertz = nan }, box3d.ErrNonFinite},
		"NaN mount":         {func(c *ntbox3d.TireConfig) { c.Mount.X = nan }, box3d.ErrNonFinite},
		"collinear axes":    {func(c *ntbox3d.TireConfig) { c.AxleAxis = nt3dmath.Vec3{Z: 2} }, ntbox3d.ErrInvalidConfig},
		"overhanging walls": {func(c *ntbox3d.TireConfig) { c.MaxGroundAngle = 2 }, ntbox3d.ErrInvalidConfig},
		"unknown node":      {func(c *ntbox3d.TireConfig) { c.WheelNode = 99999 }, ntbox3d.ErrUnknownNode},
	} {
		cfg := good
		tc.mutate(&cfg)
		if _, err := car.bind.AttachTire(cfg); !errors.Is(err, tc.want) {
			t.Errorf("%s: got %v, want %v", name, err, tc.want)
		}
	}
	if len(car.bind.Tires()) != 4 {
		t.Fatalf("a rejected config attached a tire: %d tires", len(car.bind.Tires()))
	}

	tire := car.tires[0]
	if err := tire.SetSteer(nan); !errors.Is(err, box3d.ErrNonFinite) {
		t.Fatalf("SetSteer(NaN): got %v", err)
	}
	if err := tire.SetSteer(4); !errors.Is(err, ntbox3d.ErrInvalidConfig) {
		t.Fatalf("SetSteer(4): got %v", err)
	}
	if err := tire.SetBrakeForce(-1); !errors.Is(err, ntbox3d.ErrInvalidConfig) {
		t.Fatalf("SetBrakeForce(-1): got %v", err)
	}
	if err := tire.SetDriveForce(float32(math.Inf(1))); !errors.Is(err, box3d.ErrNonFinite) {
		t.Fatalf("SetDriveForce(+Inf): got %v", err)
	}
	if tire.Steer() != 0 || tire.BrakeForce() != 0 || tire.DriveForce() != 0 {
		t.Fatalf("a rejected command was kept")
	}

	stepN(t, space, 240)
	restLength := tire.SuspensionLength()

	// Retuning rebuilds the joint without dropping the car, and a stiffer spring rides higher.
	stiff := tire.Config()
	stiff.SuspensionHertz = 4
	for _, tr := range car.tires {
		if err := tr.SetConfig(stiff); err != nil {
			t.Fatalf("SetConfig: %v", err)
		}
	}
	stepN(t, space, 1)
	if v, _ := car.bind.Body().LinearVelocity(); v.Z < -0.05 {
		t.Fatalf("retuning dropped the car: vz=%.3f m/s", v.Z)
	}
	stepN(t, space, 240)
	if l := tire.SuspensionLength(); l <= restLength+0.02 {
		t.Fatalf("a stiffer spring did not raise the car: length %.3f -> %.3f", restLength, l)
	}

	// A detached wheel stops carrying: the car sags onto the other three.
	tire.Detach()
	tire.Detach() // idempotent
	if tire.IsValid() || tire.Joint().IsValid() || len(car.bind.Tires()) != 3 {
		t.Fatalf("Detach left the tire attached")
	}
	stepN(t, space, 240)
	if up := car.bind.CurrentTransform().Q.RotateVector(box3d.Vec3{Z: 1}); up.Z > 0.9995 {
		t.Fatalf("car stayed level with a wheel removed: up=%+v", up)
	}

	// A chassis switched to Static releases its joints; switched back, it stands up again.
	if err := car.bind.SetMode(ntbox3d.Static); err != nil {
		t.Fatalf("SetMode(Static): %v", err)
	}
	stepN(t, space, 2)
	if car.tires[1].Grounded() || car.tires[1].Joint().IsValid() {
		t.Fatalf("a static chassis kept its tire joints")
	}
	if err := car.bind.SetMode(ntbox3d.Dynamic); err != nil {
		t.Fatalf("SetMode(Dynamic): %v", err)
	}
	stepN(t, space, 60)
	if !car.tires[1].Grounded() {
		t.Fatalf("tires did not come back with the Dynamic chassis")
	}

	// Closing the Space invalidates every tire.
	if err := space.Close(); err != nil {
		t.Fatalf("Close: %v", err)
	}
	if car.tires[1].IsValid() {
		t.Fatalf("a tire outlived its Space")
	}
	var nilTire *ntbox3d.Tire
	nilTire.Detach()
	if nilTire.IsValid() {
		t.Fatalf("nil tire reports valid")
	}
}
