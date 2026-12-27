package demo

import (
	"fmt"
	"image"
	"image/color"
	"math"

	"charm.land/bubbles/v2/key"
	box3d "nimbleterminal.dev/box3d-go"
	"nimbleterminal.dev/nt3d"
	nt3dmath "nimbleterminal.dev/nt3d/math"
	nt3dwidget "nimbleterminal.dev/nt3d/widget"
	"nimbleterminal.dev/ntbox3d"
)

// RunRover launches the interactive 3D Off-Road Rover vehicle, compound, and joints demo.
//
// The rover has no wheel bodies. Each wheel is an ntbox3d.Tire: every step it is cast against the
// canyon from its mount on the chassis and held up by a Box3D TireJoint to whatever it lands on.
func RunRover() {
	runDemo(&roverCtrl{autopilot: true, throttle: 0.82})
}

type roverRock struct {
	node nt3d.NodeID
	bind *ntbox3d.Binding
}

// wheelLocalOffsets are the hubs at ride height in the chassis frame (front-left, front-right,
// rear-left, rear-right).
var wheelLocalOffsets = [4][3]float32{
	{0.78, 0.72, -0.50},
	{0.78, -0.72, -0.50},
	{-0.78, 0.72, -0.50},
	{-0.78, -0.72, -0.50},
}

type roverCtrl struct {
	chassisNode nt3d.NodeID
	chassisBind *ntbox3d.Binding
	tires       [4]*ntbox3d.Tire
	tireSurface [4]uint64 // surface material each tire's grip is currently set for
	steerOut    float32   // steering angle sent to the front tires, slewed toward the command

	archCompound    box3d.Compound
	gateBroken      bool
	rollRecovering  bool
	upsideDownTicks int
	stuckTicks      int
	reverseTicks    int
	reverseCount    int
	watchTicks      int
	reverseSteer    float32
	contactScratch  []box3d.ContactData

	autopilot bool
	throttle  float32
	steer     float32
	rocks     []roverRock
	rockSeq   int
	rng       uint32

	// Autopilot course tracking: trackS is the chassis's nearest arc-length parameter on the
	// oval centre line, progress the signed metres driven along it (laps = progress / length).
	trackS        float64
	trackSValid   bool
	progress      float64
	watchProgress float64

	laneOffset float64 // smoothed lateral offset from the centre line used to pass boulders

	// Previous tick's wheel commands, so a parked rover is only woken when they change.
	prevCmdThrottle float32
	prevCmdSteer    float32
	padDriving      bool
	padAim          nt3dmath.Vec3
	padStickMag     float32
	padTrig         float32

	// lastEvent is surfaced in telemetry() for eventTicks ticks after it happens.
	lastEvent    string
	eventTicks   int
	recoverCount int // watchdog teleports back onto the course
	reverseTotal int // autopilot reverse-unstuck manoeuvres
	rightCount   int // automatic turtle resets
}

const (
	roverManualMaxSteer = 0.46 // rad, j/l keys
	roverAutoMaxSteer   = 0.75 // rad, autopilot
	roverWheelbase      = 1.56 // m between front and rear axles
	roverSpinPerUnit    = 14.5 // rad/s wheel speed at 100% throttle
	roverTireRadius     = 0.40
	roverTireHalfWidth  = 0.14
	roverEventTicks     = 300 // 5 s of telemetry visibility per event

	// Suspension: the hub hangs up to roverTravel below its mount, and rides roverMountRise below
	// it at rest, which puts the wheels at wheelLocalOffsets.
	roverTravel    = 0.30
	roverMountRise = 0.22

	// Each wheel motor pushes with up to roverMaxDrive newtons toward its target speed, and the
	// parking brake holds each wheel with roverParkBrake newtons whenever the throttle is zero.
	roverMaxDrive   = 800.0
	roverDriveGain  = 650.0 // N per m/s of wheel speed error
	roverParkBrake  = 500.0
	roverSteerSlew  = 4.0 / 60.0 // rad per tick the front wheels can turn
	roverWheelMass  = 41.6       // kg of unsprung wheel folded into the chassis mass at each hub
	roverSurfaceTar = 1          // UserMaterialID of the asphalt track
	roverSurfaceSnd = 2          // UserMaterialID of the sand

	roverRestLength      = 0.30 // suspension spring rest length
	roverTireForceHeight = 0.10 // tire forces act this far above the contact, easing body roll

	// Stadium-oval centre line: two straights of half-length 4.8 m at Y=0 and Y=5.2 joined by
	// semicircles of radius 2.6 m around (±4.8, 2.6). Driven counter-clockwise (east on Y=0).
	roverTrackHalfLen = 4.8
	roverTrackRadius  = 2.6
	roverTrackCenterY = 2.6
)

var roverTrackLength = 4*roverTrackHalfLen + 2*math.Pi*roverTrackRadius

// roverTrackParam returns the arc-length parameter in [0, roverTrackLength) of the centre-line
// point nearest (x, y). s=0 is the west end of the southern (bridge) straight.
func roverTrackParam(x, y float64) float64 {
	const hl, rad = roverTrackHalfLen, roverTrackRadius
	switch {
	case x > hl:
		th := math.Atan2(y-roverTrackCenterY, x-hl) // -π/2 (south) .. +π/2 (north)
		return 2*hl + rad*(th+math.Pi/2)
	case x < -hl:
		ph := math.Atan2(y-roverTrackCenterY, x+hl)
		if ph < 0 {
			ph += 2 * math.Pi
		}
		return 4*hl + math.Pi*rad + rad*(ph-math.Pi/2) // π/2 (north) .. 3π/2 (south)
	case y < roverTrackCenterY:
		return x + hl
	default:
		return 2*hl + math.Pi*rad + (hl - x)
	}
}

// roverTrackPoint returns the centre-line position and travel heading at arc length s.
func roverTrackPoint(s float64) (x, y, heading float64) {
	const hl, rad = roverTrackHalfLen, roverTrackRadius
	s = math.Mod(s, roverTrackLength)
	if s < 0 {
		s += roverTrackLength
	}
	arc := math.Pi * rad
	switch {
	case s < 2*hl:
		return -hl + s, 0, 0
	case s < 2*hl+arc:
		th := (s-2*hl)/rad - math.Pi/2
		return hl + rad*math.Cos(th), roverTrackCenterY + rad*math.Sin(th), th + math.Pi/2
	case s < 4*hl+arc:
		return hl - (s - 2*hl - arc), 2 * roverTrackCenterY, math.Pi
	default:
		ph := (s-4*hl-arc)/rad + math.Pi/2
		return -hl + rad*math.Cos(ph), roverTrackCenterY + rad*math.Sin(ph), ph + math.Pi/2
	}
}

// roverTrackCurved reports whether arc length s lies on one of the two semicircular turns.
func roverTrackCurved(s float64) bool {
	const hl = roverTrackHalfLen
	s = math.Mod(s, roverTrackLength)
	if s < 0 {
		s += roverTrackLength
	}
	arc := math.Pi * roverTrackRadius
	return (s >= 2*hl && s < 2*hl+arc) || s >= 4*hl+arc
}

// roverWheelSpeedScale is the rover's electronic differential: per-wheel spin-speed factors
// (front-left, front-right, rear-left, rear-right) for a front steering angle, following each
// wheel's distance from the turn centre. Driving all four motors at one speed instead makes
// the 4WD fight its own steering and more than doubles the turn radius.
func roverWheelSpeedScale(steer float32) [4]float32 {
	if math.Abs(float64(steer)) < 0.01 {
		return [4]float32{1, 1, 1, 1}
	}
	// Signed distance from the rear-axle midpoint to the turn centre (positive = to the left).
	rc := roverWheelbase / math.Tan(float64(steer))
	var out [4]float32
	for i, off := range wheelLocalOffsets {
		lat := rc - float64(off[1])
		if i < 2 {
			out[i] = float32(math.Hypot(roverWheelbase, lat) / math.Abs(rc))
		} else {
			out[i] = float32(math.Abs(lat) / math.Abs(rc))
		}
	}
	return out
}

func (r *roverCtrl) noteEvent(ev string) {
	r.lastEvent = ev
	r.eventTicks = roverEventTicks
}

// laps returns the number of complete autopilot circuits driven since setup.
func (r *roverCtrl) laps() int {
	if r.progress <= 0 {
		return 0
	}
	return int(math.Floor(r.progress / roverTrackLength))
}

func (r *roverCtrl) resetAutopilotState() {
	r.stuckTicks = 0
	r.reverseTicks = 0
	r.reverseCount = 0
	r.watchTicks = 0
	r.trackSValid = false
	r.watchProgress = r.progress
	r.laneOffset = 0
}

func (r *roverCtrl) name() string { return "rover" }

func (r *roverCtrl) defaultCamera() nt3d.Camera {
	cam := nt3d.DefaultCamera()
	cam.Projection = nt3d.Perspective
	cam.Elevation = 26
	cam.Azimuth = -46
	cam.Distance = 13.4
	cam.Target = nt3dmath.Vec3{X: 0.5, Y: 0.7, Z: 0.9}
	return cam
}

func (r *roverCtrl) background() color.RGBA {
	return color.RGBA{R: 24, G: 25, B: 32, A: 255}
}

func (r *roverCtrl) prewarmSteps() int { return 108 }

func (r *roverCtrl) nextRand() float32 {
	r.rng = r.rng*1664525 + 1013904223
	return float32(r.rng&0xFFFF) / 65535.0
}

func (r *roverCtrl) close() {
	if !r.archCompound.IsZero() && r.archCompound.IsValid() {
		_ = r.archCompound.Destroy()
	}
	r.archCompound = box3d.Compound{}
	r.chassisBind = nil
	r.tires = [4]*ntbox3d.Tire{}
	r.tireSurface = [4]uint64{}
	r.steerOut = 0
	r.rollRecovering = false
	r.upsideDownTicks = 0
	r.resetAutopilotState()
	r.contactScratch = nil
	r.rocks = nil
}

func roverTrackDistance(x, y float32) float64 {
	// Distance to the stadium-oval centre line (see roverTrackParam): southern straight at Y=0
	// crossing the suspension bridge, northern straight at Y=5.2.
	cx := math.Max(-roverTrackHalfLen, math.Min(roverTrackHalfLen, float64(x)))
	dx := float64(x) - cx
	dy := float64(y) - roverTrackCenterY
	rLoop := math.Hypot(dx, dy)
	return math.Abs(rLoop - roverTrackRadius)
}

func canyonHeightSampler(x, y float32) float32 {
	// Central canyon trench at X in [-2.6, 2.6] around Y in [-2.1, 2.1] so the suspension bridge spans an actual ravine.
	var trench float64
	if math.Abs(float64(x)) < 3.0 && math.Abs(float64(y)) < 2.3 {
		tx := math.Cos(float64(x) * (math.Pi / 6.0))
		ty := math.Cos(float64(y) * (math.Pi / 4.6))
		trench = -1.25 * tx * tx * ty * ty
	}
	// Gentle outer canyon banking + desert dunes outside the track.
	edgeX := math.Max(0, math.Abs(float64(x))-9.2)
	edgeY := math.Max(0, math.Abs(float64(y))-6.8)
	rim := 0.16*(edgeX*edgeX) + 0.18*(edgeY*edgeY)
	undulation := 0.16 * math.Sin(float64(x)*0.45) * math.Sin(float64(y)*0.52)
	if math.Abs(float64(y)) < 1.6 && math.Abs(float64(x)) < 5.5 {
		// Keep bridge approaches level around Y = 0.
		undulation *= 0.15
	}
	return float32(trench + rim + undulation)
}

func isAsphaltTrackCell(x, y float32) bool {
	return roverTrackDistance(x, y) < 1.55
}

func buildCanyonTexture() (*nt3d.Texture, error) {
	const w, h = 384, 288
	img := image.NewRGBA(image.Rect(0, 0, w, h))
	for py := range h {
		fy := -9.0 + 18.0*float32(py)/float32(h-1)
		for px := range w {
			fx := -12.0 + 24.0*float32(px)/float32(w-1)
			z := float64(canyonHeightSampler(fx, fy))
			var c color.RGBA
			if isAsphaltTrackCell(fx, fy) && !(math.Abs(float64(fx)) < 2.5 && math.Abs(float64(fy)) < 1.7) {
				// High-grip slate track with subtle dashed center line.
				c = color.RGBA{R: 68, G: 76, B: 86, A: 255}
				if roverTrackDistance(fx, fy) < 0.10 && ((px+py)/8)%2 == 0 {
					c = color.RGBA{R: 224, G: 182, B: 74, A: 255}
				}
			} else {
				t := math.Max(0, math.Min(1, (z+1.3)/3.2))
				c = color.RGBA{
					R: uint8(136 + 76*t),
					G: uint8(96 + 58*t),
					B: uint8(66 + 38*t),
					A: 255,
				}
				if math.Mod(z+4.0, 0.40) < 0.03 {
					c.R = uint8(max(0, int(c.R)-26))
					c.G = uint8(max(0, int(c.G)-22))
					c.B = uint8(max(0, int(c.B)-18))
				}
			}
			img.SetRGBA(px, py, c)
		}
	}
	return nt3d.NewTexture(img)
}

func buildHullRenderGeometry(hull box3d.Hull, col color.RGBA, mat *nt3d.Material) (nt3d.Geometry, error) {
	snap, err := hull.Snapshot()
	if err != nil {
		return nt3d.Geometry{}, err
	}
	var verts []nt3d.Vertex
	var indices []uint32
	for fi, startEdge := range snap.FaceEdges {
		if fi >= len(snap.Planes) || int(startEdge) >= len(snap.HalfEdges) {
			continue
		}
		n := ntbox3d.ToNTVec3(snap.Planes[fi].Normal)
		var facePts []nt3dmath.Vec3
		ei := int(startEdge)
		for step := 0; step < len(snap.HalfEdges); step++ {
			he := snap.HalfEdges[ei]
			if int(he.Origin) < len(snap.Points) {
				facePts = append(facePts, ntbox3d.ToNTVec3(snap.Points[he.Origin]))
			}
			ei = int(he.Next)
			if ei == int(startEdge) || ei >= len(snap.HalfEdges) {
				break
			}
		}
		if len(facePts) < 3 {
			continue
		}
		e1 := facePts[1].Sub(facePts[0])
		e2 := facePts[2].Sub(facePts[0])
		flip := e1.Cross(e2).Dot(n) < 0
		base := uint32(len(verts))
		for _, p := range facePts {
			verts = append(verts, nt3d.Vertex{Position: p, Normal: n, Color: col})
		}
		for k := 1; k+1 < len(facePts); k++ {
			if flip {
				indices = append(indices, base, base+uint32(k+1), base+uint32(k))
			} else {
				indices = append(indices, base, base+uint32(k), base+uint32(k+1))
			}
		}
	}
	return nt3d.Geometry{
		Vertices: verts,
		Indices:  indices,
		Material: mat,
	}, nil
}

func (r *roverCtrl) setup(scene *nt3d.Scene) (*ntbox3d.Space, error) {
	r.rng = 0x77A1BEEF
	r.rockSeq = 0
	r.gateBroken = false
	r.upsideDownTicks = 0
	r.progress = 0
	r.resetAutopilotState()
	r.prevCmdThrottle = 0
	r.prevCmdSteer = 0
	r.steerOut = 0
	r.tireSurface = [4]uint64{}
	r.padDriving = false
	r.padAim = nt3dmath.Vec3{}
	r.padStickMag = 0
	r.padTrig = 0
	r.lastEvent = ""
	r.eventTicks = 0
	r.recoverCount = 0
	r.reverseTotal = 0
	r.rightCount = 0

	cfg := ntbox3d.DefaultConfig()
	cfg.SubSteps = 4
	space, err := ntbox3d.NewSpace(scene, cfg)
	if err != nil {
		return nil, err
	}

	// 1. Multi-material canyon HeightField (high-grip asphalt track + sandy desert off-track).
	tex, err := buildCanyonTexture()
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	const nx, ny = 61, 45
	hfSpec := nt3d.Heightfield{
		NX:      nx,
		NY:      ny,
		MinX:    -12.0,
		MaxX:    12.0,
		MinY:    -9.0,
		MaxY:    9.0,
		Sampler: canyonHeightSampler,
		Material: &nt3d.Material{
			Texture: tex,
			Phong:   nt3d.PhongStyle{Specular: 0.14, Shininess: 14},
		},
	}
	hfGeom, err := nt3d.BuildHeightfield(hfSpec)
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	terrainNode, err := scene.SetGeometry("canyon-terrain", hfGeom)
	if err != nil {
		_ = space.Close()
		return nil, err
	}

	asphaltMat := box3d.DefaultSurfaceMaterial()
	asphaltMat.Friction = 1.45
	asphaltMat.RollingResistance = 0.02
	asphaltMat.UserMaterialID = 1

	sandMat := box3d.DefaultSurfaceMaterial()
	sandMat.Friction = 0.78
	sandMat.RollingResistance = 0.09
	sandMat.UserMaterialID = 2

	tDef := box3d.DefaultShapeDef()
	tDef.Materials = []box3d.SurfaceMaterial{asphaltMat, sandMat}
	dx := float32(24.0 / float64(nx-1))
	dy := float32(18.0 / float64(ny-1))
	_, _, err = space.BindHeightFieldWithOptions(terrainNode, tDef, hfSpec, ntbox3d.HeightFieldOptions{
		CellMaterial: func(cx, cy int) uint8 {
			wx := -12.0 + (float32(cx)+0.5)*dx
			wy := -9.0 + (float32(cy)+0.5)*dy
			if isAsphaltTrackCell(wx, wy) {
				return 0
			}
			return 1
		},
	})
	if err != nil {
		_ = space.Close()
		return nil, err
	}

	// Perimeter containment rails so boosted jumps stay inside the canyon course.
	boundsNode, err := scene.Add(nt3d.Root, "canyon-bounds")
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	boundsBind, err := space.Bind(boundsNode, ntbox3d.Static)
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	wallDef := box3d.DefaultShapeDef()
	wallDef.Friction = 0.3
	wallDef.Restitution = 0.25
	walls := []box3d.Box{
		{Center: box3d.Vec3{X: -11.6, Y: 0, Z: 3}, HalfExtents: box3d.Vec3{X: 0.4, Y: 10, Z: 5}, Rotation: box3d.IdentityQuat()},
		{Center: box3d.Vec3{X: 11.6, Y: 0, Z: 3}, HalfExtents: box3d.Vec3{X: 0.4, Y: 10, Z: 5}, Rotation: box3d.IdentityQuat()},
		{Center: box3d.Vec3{X: 0, Y: -8.6, Z: 3}, HalfExtents: box3d.Vec3{X: 12, Y: 0.4, Z: 5}, Rotation: box3d.IdentityQuat()},
		{Center: box3d.Vec3{X: 0, Y: 8.6, Z: 3}, HalfExtents: box3d.Vec3{X: 12, Y: 0.4, Z: 5}, Rotation: box3d.IdentityQuat()},
	}
	for _, wb := range walls {
		if _, err := boundsBind.Body().CreateBoxShape(wallDef, wb); err != nil {
			_ = space.Close()
			return nil, err
		}
	}

	// 2. Sandstone bridge abutments + approach ramps + 4-plank ConnectRevolute suspension bridge across the ravine.
	if err := r.buildSuspensionBridge(scene, space, boundsNode); err != nil {
		_ = space.Close()
		return nil, err
	}

	// 3. Byte-serialized static Compound canyon archway at X = +3.9 over the east bridge exit.
	if err := r.buildCompoundArchway(scene, space); err != nil {
		_ = space.Close()
		return nil, err
	}

	// 4. Breakable ForceThreshold ConnectWeld hazard gate at X = +5.6 across the track.
	if err := r.buildBreakableGate(scene, space, boundsNode); err != nil {
		_ = space.Close()
		return nil, err
	}

	// 5. 4-wheel off-road rover on TireJoint suspension with 4WD and front steering.
	if err := r.buildRover(scene, space); err != nil {
		_ = space.Close()
		return nil, err
	}

	// 6. Scatter 3 procedural NewRockHull boulders near the northern return straight.
	for i := range 3 {
		rx := -3.2 + float32(i)*3.2
		if err := r.spawnRock(scene, space, nt3dmath.Vec3{X: rx, Y: 5.1, Z: 1.8}); err != nil {
			_ = space.Close()
			return nil, err
		}
	}

	return space, nil
}

func (r *roverCtrl) buildSuspensionBridge(scene *nt3d.Scene, space *ntbox3d.Space, staticAnchor nt3d.NodeID) error {
	stoneMat := &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.18, Shininess: 16}}
	stoneCol := color.RGBA{R: 186, G: 142, B: 102, A: 255}
	rampGeom, err := nt3d.BuildCuboid(nt3d.Cuboid{
		Size:     nt3dmath.Vec3{X: 2.0, Y: 2.8, Z: 0.36},
		Color:    stoneCol,
		Material: stoneMat,
	})
	if err != nil {
		return err
	}
	rampDef := box3d.DefaultShapeDef()
	rampDef.Friction = 1.25

	// West & east sloped approach ramps rising smoothly from Z=0 to bridge deck Z=0.42.
	for idx, side := range []float32{-1, 1} {
		rn, err := scene.SetGeometry(fmt.Sprintf("bridge-ramp-%d", idx), rampGeom)
		if err != nil {
			return err
		}
		tilt := float64(side * 0.21)
		_ = scene.SetTransform(rn, nt3dmath.Translation(nt3dmath.Vec3{X: side * 3.35, Y: 0, Z: 0.14}).Mul(nt3dmath.RotationY(tilt)))
		if _, _, err := space.BindBox(rn, ntbox3d.Static, rampDef, nt3dmath.Vec3{X: 1.0, Y: 1.4, Z: 0.18}); err != nil {
			return err
		}
	}

	// 4 articulated timber planks spanning X = -2.4 .. +2.4 at Z = 0.32 (top surface Z = 0.42).
	plankMat := &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.22, Shininess: 20}}
	plankGeom, err := nt3d.BuildCuboid(nt3d.Cuboid{
		Size:     nt3dmath.Vec3{X: 1.16, Y: 2.6, Z: 0.20},
		Color:    color.RGBA{R: 158, G: 108, B: 64, A: 255},
		Material: plankMat,
	})
	if err != nil {
		return err
	}

	const plankCount = 4
	var planks [plankCount]nt3d.NodeID
	plankDef := box3d.DefaultShapeDef()
	plankDef.Density = 220
	plankDef.Friction = 1.25
	for i := range plankCount {
		px := -1.8 + float32(i)*1.2
		pn, err := scene.SetGeometry(fmt.Sprintf("bridge-plank-%d", i), plankGeom)
		if err != nil {
			return err
		}
		_ = scene.SetTransform(pn, nt3dmath.Translation(nt3dmath.Vec3{X: px, Y: 0, Z: 0.32}))
		bdef := box3d.DefaultBodyDef()
		bdef.LinearDamping = 1.2
		bdef.AngularDamping = 2.0
		pb, err := space.BindWithDef(pn, ntbox3d.Dynamic, bdef)
		if err != nil {
			return err
		}
		if _, err := pb.Body().CreateBoxShape(plankDef, box3d.NewBox(0.58, 1.3, 0.10)); err != nil {
			return err
		}
		planks[i] = pn
	}

	hingeCfg := func(def *box3d.RevoluteJointDef) {
		def.Base.ConstraintHertz = 45.0
		def.Base.ConstraintDampingRatio = 1.5
		def.EnableLimit = true
		def.LowerAngle = -0.22
		def.UpperAngle = 0.22
	}
	if _, err := space.ConnectRevolute(staticAnchor, planks[0], nt3dmath.Vec3{X: -2.4, Y: 0, Z: 0.32}, nt3dmath.Vec3{Y: 1}, hingeCfg); err != nil {
		return err
	}
	for i := range plankCount - 1 {
		hx := -1.2 + float32(i)*1.2
		if _, err := space.ConnectRevolute(planks[i], planks[i+1], nt3dmath.Vec3{X: hx, Y: 0, Z: 0.32}, nt3dmath.Vec3{Y: 1}, hingeCfg); err != nil {
			return err
		}
	}
	if _, err := space.ConnectRevolute(staticAnchor, planks[plankCount-1], nt3dmath.Vec3{X: 2.4, Y: 0, Z: 0.32}, nt3dmath.Vec3{Y: 1}, hingeCfg); err != nil {
		return err
	}
	return nil
}

func (r *roverCtrl) buildCompoundArchway(scene *nt3d.Scene, space *ntbox3d.Space) error {
	archMat := &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.28, Shininess: 24}}
	pillarCol := color.RGBA{R: 208, G: 132, B: 84, A: 255}
	beamCol := color.RGBA{R: 82, G: 112, B: 136, A: 255}

	unitCube, err := nt3d.BuildCuboid(nt3d.Cuboid{Size: nt3dmath.Vec3{X: 1, Y: 1, Z: 1}, Color: pillarCol, Material: archMat})
	if err != nil {
		return err
	}

	// Render geometry for the archway node at X = 3.8, Y = 0.
	renderGeom := nt3d.Geometry{
		Boxes: []nt3d.Box{
			{Min: nt3dmath.Vec3{X: -0.28, Y: -1.95, Z: 0.0}, Size: nt3dmath.Vec3{X: 0.56, Y: 0.46, Z: 2.75}, Color: pillarCol},
			{Min: nt3dmath.Vec3{X: -0.28, Y: 1.49, Z: 0.0}, Size: nt3dmath.Vec3{X: 0.56, Y: 0.46, Z: 2.75}, Color: pillarCol},
			{Min: nt3dmath.Vec3{X: -0.34, Y: -2.05, Z: 2.75}, Size: nt3dmath.Vec3{X: 0.68, Y: 4.10, Z: 0.42}, Color: beamCol},
		},
		Material: archMat,
	}
	archNode, err := scene.SetGeometry("compound-archway", renderGeom)
	if err != nil {
		return err
	}
	_ = scene.SetTransform(archNode, nt3dmath.Translation(nt3dmath.Vec3{X: 3.8, Y: 0, Z: 0}))

	surfMat := box3d.DefaultSurfaceMaterial()
	surfMat.Friction = 0.85
	surfMat.UserMaterialID = 77
	parts := []ntbox3d.CompoundPart{
		{
			Geometry:  unitCube,
			Transform: nt3dmath.TRS(nt3dmath.Vec3{Y: -1.72, Z: 1.375}, nt3dmath.QuatIdentity(), nt3dmath.Vec3{X: 0.56, Y: 0.46, Z: 2.75}),
			AsHull:    true,
			Materials: []box3d.SurfaceMaterial{surfMat},
		},
		{
			Geometry:  unitCube,
			Transform: nt3dmath.TRS(nt3dmath.Vec3{Y: 1.72, Z: 1.375}, nt3dmath.QuatIdentity(), nt3dmath.Vec3{X: 0.56, Y: 0.46, Z: 2.75}),
			AsHull:    true,
			Materials: []box3d.SurfaceMaterial{surfMat},
		},
		{
			Geometry:  unitCube,
			Transform: nt3dmath.TRS(nt3dmath.Vec3{Z: 2.96}, nt3dmath.QuatIdentity(), nt3dmath.Vec3{X: 0.68, Y: 4.10, Z: 0.42}),
			AsHull:    false,
			Materials: []box3d.SurfaceMaterial{surfMat},
		},
	}

	// Build Compound BVH, serialize via Compound.Bytes(), and reload via LoadCompoundFromBytes!
	rawComp, err := ntbox3d.CompoundFromParts(parts)
	if err != nil {
		return err
	}
	compBytes, err := rawComp.Bytes()
	_ = rawComp.Destroy()
	if err != nil {
		return err
	}
	loadedComp, err := box3d.LoadCompoundFromBytes(compBytes)
	if err != nil {
		return err
	}
	r.archCompound = loadedComp

	_, _, err = space.BindCompound(archNode, box3d.DefaultShapeDef(), loadedComp)
	return err
}

func (r *roverCtrl) buildBreakableGate(scene *nt3d.Scene, space *ntbox3d.Space, _ nt3d.NodeID) error {
	postGeom, err := nt3d.BuildCuboid(nt3d.Cuboid{
		Size:     nt3dmath.Vec3{X: 0.28, Y: 0.28, Z: 1.35},
		Color:    color.RGBA{R: 92, G: 102, B: 114, A: 255},
		Material: &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.35, Shininess: 28}},
	})
	if err != nil {
		return err
	}
	postNode, err := scene.SetGeometry("hazard-gate-post", postGeom)
	if err != nil {
		return err
	}
	// Post sits outside the asphalt lane at Y = -1.92 (Y in [-2.06, -1.78]); bar spans Y in [-1.74, +1.06]
	// across the track centerline with a 4 cm physical gap so zero overlap exists before impact.
	_ = scene.SetTransform(postNode, nt3dmath.Translation(nt3dmath.Vec3{X: 5.5, Y: -1.92, Z: 0.68}))
	if _, _, err := space.BindBox(postNode, ntbox3d.Static, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 0.14, Y: 0.14, Z: 0.675}); err != nil {
		return err
	}

	barGeom, err := nt3d.BuildCuboid(nt3d.Cuboid{
		Size:     nt3dmath.Vec3{X: 0.18, Y: 2.80, Z: 0.22},
		Color:    color.RGBA{R: 238, G: 192, B: 58, A: 255},
		Material: &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.45, Shininess: 32}},
	})
	if err != nil {
		return err
	}
	barNode, err := scene.SetGeometry("breakable-hazard-bar", barGeom)
	if err != nil {
		return err
	}
	_ = scene.SetTransform(barNode, nt3dmath.Translation(nt3dmath.Vec3{X: 5.5, Y: -0.34, Z: 0.82}))
	barDef := box3d.DefaultShapeDef()
	barDef.Density = 45
	barDef.Restitution = 0.25
	if _, _, err := space.BindBox(barNode, ntbox3d.Dynamic, barDef, nt3dmath.Vec3{X: 0.09, Y: 1.40, Z: 0.11}); err != nil {
		return err
	}

	_, err = space.ConnectWeld(postNode, barNode, nt3dmath.Vec3{X: 5.5, Y: -1.76, Z: 0.82}, func(def *box3d.WeldJointDef) {
		def.Base.ForceThreshold = 280.0
		def.Base.TorqueThreshold = 240.0
		def.Base.UserData = "hazard-gate"
	})
	return err
}

func (r *roverCtrl) buildRover(scene *nt3d.Scene, space *ntbox3d.Space) error {
	bodyMat := &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.52, Shininess: 44}}
	chassisGeom, err := nt3d.BuildCuboid(nt3d.Cuboid{
		Size:     nt3dmath.Vec3{X: 2.10, Y: 1.12, Z: 0.36},
		Color:    color.RGBA{R: 236, G: 96, B: 52, A: 255},
		Material: bodyMat,
	})
	if err != nil {
		return err
	}
	startX, startY, startZ := float32(-5.2), float32(0.0), float32(1.05)
	chassisNode, err := scene.SetGeometry("rover-chassis", chassisGeom)
	if err != nil {
		return err
	}
	_ = scene.SetTransform(chassisNode, nt3dmath.Translation(nt3dmath.Vec3{X: startX, Y: startY, Z: startZ}))

	// Child cab, roll-cage bars, LED headlights, and front bull bar reparented under rover-chassis.
	cabGeom := nt3d.Geometry{
		Boxes: []nt3d.Box{
			{Min: nt3dmath.Vec3{X: -0.52, Y: -0.48, Z: 0.18}, Size: nt3dmath.Vec3{X: 1.05, Y: 0.96, Z: 0.36}, Color: color.RGBA{R: 242, G: 236, B: 222, A: 255}},
			{Min: nt3dmath.Vec3{X: 0.96, Y: -0.44, Z: 0.02}, Size: nt3dmath.Vec3{X: 0.14, Y: 0.22, Z: 0.14}, Color: color.RGBA{R: 252, G: 236, B: 146, A: 255}},
			{Min: nt3dmath.Vec3{X: 0.96, Y: 0.22, Z: 0.02}, Size: nt3dmath.Vec3{X: 0.14, Y: 0.22, Z: 0.14}, Color: color.RGBA{R: 252, G: 236, B: 146, A: 255}},
			{Min: nt3dmath.Vec3{X: -1.04, Y: -0.50, Z: 0.18}, Size: nt3dmath.Vec3{X: 0.42, Y: 1.00, Z: 0.18}, Color: color.RGBA{R: 62, G: 74, B: 86, A: 255}},
			{Min: nt3dmath.Vec3{X: 1.16, Y: -0.50, Z: -0.68}, Size: nt3dmath.Vec3{X: 0.12, Y: 1.00, Z: 0.40}, Color: color.RGBA{R: 62, G: 74, B: 86, A: 255}},
			{Min: nt3dmath.Vec3{X: 1.02, Y: -0.08, Z: -0.40}, Size: nt3dmath.Vec3{X: 0.16, Y: 0.16, Z: 0.24}, Color: color.RGBA{R: 62, G: 74, B: 86, A: 255}},
		},
		Material: bodyMat,
	}
	cabNode, err := scene.SetGeometry("rover-cab", cabGeom)
	if err != nil {
		return err
	}
	_ = scene.Reparent(cabNode, chassisNode)

	cbd := box3d.DefaultBodyDef()
	cbd.LinearDamping = 0.12
	cbd.AngularDamping = 0.45
	chassisBind, err := space.BindWithDef(chassisNode, ntbox3d.Dynamic, cbd)
	if err != nil {
		return err
	}
	csDef := box3d.DefaultShapeDef()
	csDef.Density = 165
	csDef.Friction = 0.45
	if _, err := chassisBind.Body().CreateBoxShape(csDef, box3d.NewBox(1.05, 0.56, 0.18)); err != nil {
		return err
	}
	cabDef := csDef
	cabDef.Density = 45 // lightweight roll-cage cab keeps center of mass low and planted
	if _, err := chassisBind.Body().CreateBoxShape(cabDef, box3d.Box{
		Center:      box3d.Vec3{X: -0.05, Z: 0.34},
		HalfExtents: box3d.Vec3{X: 0.52, Y: 0.48, Z: 0.18},
		Rotation:    box3d.IdentityQuat(),
	}); err != nil {
		return err
	}
	// Front bull bar reaching down to 0.20 m above the ground: loose boulders are shouldered
	// aside instead of wedging under the 0.70 m chassis floor and beaching the rover.
	barDef := csDef
	barDef.Density = 60
	if _, err := chassisBind.Body().CreateBoxShape(barDef, box3d.Box{
		Center:      box3d.Vec3{X: 1.22, Z: -0.48},
		HalfExtents: box3d.Vec3{X: 0.06, Y: 0.50, Z: 0.20},
		Rotation:    box3d.IdentityQuat(),
	}); err != nil {
		return err
	}
	r.chassisNode = chassisNode
	r.chassisBind = chassisBind

	// Wheel guards: a ball on the chassis where each wheel sits at full compression. The tires do
	// no collision themselves, so these are the hard stop behind the suspension, what meets a wall
	// or a boulder beside a wheel, and what the rover rolls on when it lies on its side.
	guardDef := box3d.DefaultShapeDef()
	guardDef.Density = 0
	guardDef.Friction = 0.6
	guardDef.Restitution = 0.10
	for _, off := range wheelLocalOffsets {
		guard := box3d.NewSphere(roverTireRadius - 0.04)
		guard.Center = box3d.Vec3{X: off[0], Y: off[1], Z: off[2] + roverMountRise}
		if _, err := chassisBind.Body().CreateSphereShape(guardDef, guard); err != nil {
			return err
		}
	}

	// The wheels are not bodies, so fold their mass into the chassis at the hubs. That keeps the
	// rover's weight, its low centre of mass, and its roll inertia.
	md, err := chassisBind.Body().MassData()
	if err != nil {
		return err
	}
	for _, off := range wheelLocalOffsets {
		md = addSphereMass(md, roverWheelMass, roverTireRadius, box3d.Vec3{X: off[0], Y: off[1], Z: off[2]})
	}
	if err := chassisBind.Body().SetMassData(md); err != nil {
		return err
	}

	tireRadius := float32(roverTireRadius)
	tireMat := &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.25, Shininess: 18}}
	tireCyl, err := nt3d.BuildCylinder(nt3d.Cylinder{
		BottomRadius: tireRadius,
		TopRadius:    tireRadius,
		Height:       2 * roverTireHalfWidth,
		Segments:     20,
		Color:        color.RGBA{R: 42, G: 46, B: 52, A: 255},
		Material:     tireMat,
	})
	if err != nil {
		return err
	}
	spokeGeom := nt3d.Geometry{
		Boxes: []nt3d.Box{
			{Min: nt3dmath.Vec3{X: -0.26, Y: -0.155, Z: -0.06}, Size: nt3dmath.Vec3{X: 0.52, Y: 0.31, Z: 0.12}, Color: color.RGBA{R: 236, G: 188, B: 74, A: 255}},
			{Min: nt3dmath.Vec3{X: -0.06, Y: -0.155, Z: -0.26}, Size: nt3dmath.Vec3{X: 0.12, Y: 0.31, Z: 0.52}, Color: color.RGBA{R: 236, G: 188, B: 74, A: 255}},
		},
		Material: bodyMat,
	}

	for i, off := range wheelLocalOffsets {
		// Each wheel is a node under the chassis that its Tire poses every step: at the hub, turned
		// by the steering, rolled by the distance driven.
		wRoot, err := scene.Add(chassisNode, fmt.Sprintf("rover-wheel-%d", i))
		if err != nil {
			return err
		}
		_ = scene.SetTransform(wRoot, nt3dmath.Translation(nt3dmath.Vec3{X: off[0], Y: off[1], Z: off[2]}))

		// Rotate cylinder 90° around X so cylinder axis aligns with wheel axle (+Y).
		wTire, err := scene.SetGeometry(fmt.Sprintf("rover-wheel-%d-tire", i), tireCyl)
		if err != nil {
			return err
		}
		_ = scene.Reparent(wTire, wRoot)
		_ = scene.SetTransform(wTire, nt3dmath.RotationX(0.5*math.Pi))

		wSpoke, err := scene.SetGeometry(fmt.Sprintf("rover-wheel-%d-spoke", i), spokeGeom)
		if err != nil {
			return err
		}
		_ = scene.Reparent(wSpoke, wRoot)

		cfg := ntbox3d.DefaultTireConfig()
		cfg.Mount = nt3dmath.Vec3{X: off[0], Y: off[1], Z: off[2] + roverMountRise}
		cfg.Radius = roverTireRadius
		cfg.HalfWidth = roverTireHalfWidth
		cfg.Travel = roverTravel
		cfg.RestLength = roverRestLength
		cfg.SuspensionHertz = 2.0
		cfg.SuspensionDampingRatio = 0.9
		cfg.BumpDampingRatio = 0.45
		// A soft stop lets a wheel that lands on a boulder sink in instead of throwing the rover.
		cfg.BumpStopHertz = 8
		cfg.BumpStopDampingRatio = 1.0
		// Anything steeper than this is an obstacle for the bull bar, not ground to climb.
		cfg.MaxGroundAngle = 45 * math.Pi / 180
		cfg.TireForceHeight = roverTireForceHeight
		cfg.WheelNode = wRoot
		setRoverTireGrip(&cfg, 0)
		tire, err := chassisBind.AttachTire(cfg)
		if err != nil {
			return err
		}
		r.tires[i] = tire
		r.tireSurface[i] = 0
	}
	return nil
}

// setRoverTireGrip sets a tire's grip for the surface material under it: the asphalt track holds
// best, sand least and drags the most, and everything else (bridge timber, ramps, rock) sits between.
func setRoverTireGrip(cfg *ntbox3d.TireConfig, surface uint64) {
	switch surface {
	case roverSurfaceTar:
		cfg.LateralFriction, cfg.RollingFriction, cfg.RollingResistance = 1.50, 1.50, 0.02
	case roverSurfaceSnd:
		cfg.LateralFriction, cfg.RollingFriction, cfg.RollingResistance = 1.10, 1.10, 0.07
	default:
		cfg.LateralFriction, cfg.RollingFriction, cfg.RollingResistance = 1.30, 1.30, 0.03
	}
}

// addSphereMass returns md with a solid sphere of the given mass and radius added at local point p.
func addSphereMass(md box3d.MassData, mass, radius float32, p box3d.Vec3) box3d.MassData {
	total := md.Mass + mass
	center := md.Center.Scale(md.Mass/total).MulAdd(mass/total, p)
	inertia := md.Inertia
	// Parallel-axis shift of each part to the combined centre of mass.
	shift := func(m float32, d box3d.Vec3) {
		dd := d.Dot(d)
		inertia.CX = inertia.CX.Add(box3d.Vec3{X: m * (dd - d.X*d.X), Y: -m * d.X * d.Y, Z: -m * d.X * d.Z})
		inertia.CY = inertia.CY.Add(box3d.Vec3{X: -m * d.Y * d.X, Y: m * (dd - d.Y*d.Y), Z: -m * d.Y * d.Z})
		inertia.CZ = inertia.CZ.Add(box3d.Vec3{X: -m * d.Z * d.X, Y: -m * d.Z * d.Y, Z: m * (dd - d.Z*d.Z)})
	}
	shift(md.Mass, md.Center.Sub(center))
	shift(mass, p.Sub(center))
	own := 0.4 * mass * radius * radius
	inertia.CX.X += own
	inertia.CY.Y += own
	inertia.CZ.Z += own
	return box3d.MassData{Mass: total, Center: center, Inertia: inertia}
}

func (r *roverCtrl) spawnRock(scene *nt3d.Scene, space *ntbox3d.Space, pos nt3dmath.Vec3) error {
	const maxRocks = 10
	if len(r.rocks) >= maxRocks {
		old := r.rocks[0]
		_ = space.Unbind(old.node)
		_ = scene.Remove(old.node)
		copy(r.rocks, r.rocks[1:])
		r.rocks = r.rocks[:len(r.rocks)-1]
	}

	r.rockSeq++
	rad := 0.34 + 0.14*r.nextRand()
	hull, err := box3d.NewRockHull(rad)
	if err != nil {
		return err
	}
	defer func() { _ = hull.Destroy() }()

	rockCol := color.RGBA{R: 156, G: 132, B: 112, A: 255}
	rockMat := &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.20, Shininess: 14}}
	geom, err := buildHullRenderGeometry(hull, rockCol, rockMat)
	if err != nil {
		return err
	}
	node, err := scene.SetGeometry(fmt.Sprintf("canyon-rock-%d", r.rockSeq), geom)
	if err != nil {
		return err
	}
	rot := nt3dmath.RotationZ(float64(r.nextRand() * 6.28)).Mul(nt3dmath.RotationX(float64(r.nextRand())))
	_ = scene.SetTransform(node, nt3dmath.Translation(pos).Mul(rot))

	sdef := box3d.DefaultShapeDef()
	sdef.Density = 190
	sdef.Friction = 0.85
	sdef.Restitution = 0.20
	bind, _, err := space.BindHull(node, ntbox3d.Dynamic, sdef, hull)
	if err != nil {
		_ = scene.Remove(node)
		return err
	}
	r.rocks = append(r.rocks, roverRock{node: node, bind: bind})
	return nil
}

func (r *roverCtrl) hasSurfaceContact() bool {
	if r.chassisBind != nil && r.chassisBind.IsValid() {
		if contacts, err := r.chassisBind.Body().AppendContactData(r.contactScratch[:0]); err == nil {
			r.contactScratch = contacts[:0]
			if len(contacts) > 0 {
				return true
			}
		}
	}
	for _, tire := range r.tires {
		if tire != nil && tire.IsValid() && tire.Grounded() {
			return true
		}
	}
	return false
}

func (r *roverCtrl) teleportRoverPose(rx, ry, yaw float32) error {
	if r.chassisBind == nil || !r.chassisBind.IsValid() {
		return nil
	}
	body := r.chassisBind.Body()
	qUpright, err := box3d.QuatFromAxisAngle(box3d.Vec3{Z: 1}, yaw)
	if err != nil {
		qUpright = box3d.IdentityQuat()
	}
	groundZ := canyonHeightSampler(rx, ry)
	if math.Abs(float64(rx)) < 4.6 && math.Abs(float64(ry)) < 1.7 && groundZ < 0.45 {
		groundZ = 0.45 // clear suspension bridge deck
	}
	rz := groundZ + 1.15

	chassisXF := box3d.Transform{
		P: box3d.Pos{X: box3d.PosScalar(rx), Y: box3d.PosScalar(ry), Z: box3d.PosScalar(rz)},
		Q: qUpright,
	}
	if err := r.chassisBind.Teleport(chassisXF); err != nil {
		return err
	}
	_ = body.SetLinearVelocity(box3d.Vec3{})
	_ = body.SetAngularVelocity(box3d.Vec3{})
	_ = body.SetAwake(true)

	// The wheels ride with the chassis; their tires find the ground again on the next step.
	r.steer = 0
	r.steerOut = 0
	r.rollRecovering = false
	r.upsideDownTicks = 0
	r.stuckTicks = 0
	r.reverseTicks = 0
	r.reverseCount = 0
	for i := range 2 {
		if r.tires[i] != nil && r.tires[i].IsValid() {
			_ = r.tires[i].SetSteer(0)
		}
	}
	return nil
}

func (r *roverCtrl) rightRover() (bool, error) {
	if r.chassisBind == nil || !r.chassisBind.IsValid() {
		return false, nil
	}
	xf, err := r.chassisBind.Body().Transform()
	if err != nil {
		return false, err
	}

	// No-op when the rover is already upright so holding 'f' never lifts or hovers the vehicle.
	if up := xf.Q.RotateVector(box3d.Vec3{Z: 1}); up.Z >= 0.88 {
		return false, nil
	}

	// Preserve current forward heading around +Z while stripping roll/pitch.
	fwd := xf.Q.RotateVector(box3d.Vec3{X: 1})
	var yaw float32
	if math.Hypot(float64(fwd.X), float64(fwd.Y)) > 0.1 {
		yaw = float32(math.Atan2(float64(fwd.Y), float64(fwd.X)))
	}
	rx := max(float32(-10.0), min(float32(10.0), float32(xf.P.X)))
	ry := max(float32(-7.0), min(float32(7.0), float32(xf.P.Y)))
	if err := r.teleportRoverPose(rx, ry, yaw); err != nil {
		return false, err
	}
	return true, nil
}

// recoverToTrack is the autopilot watchdog's last resort: it places the rover upright on a
// clear centre-line point ahead of its current position, facing along the course so boulders
// sitting on the centre line cannot trap the watchdog in a repeated teleport loop.
func (r *roverCtrl) recoverToTrack() error {
	s := r.trackS
	if r.chassisBind != nil && r.chassisBind.IsValid() {
		xf := r.chassisBind.CurrentTransform()
		s = roverTrackParam(float64(xf.P.X), float64(xf.P.Y))
	}
	baseS := s + 3.0 // step forward past whatever stalled the rover
	chosenS := baseS
	for step := range 16 {
		cand := math.Mod(baseS+float64(step)*(roverTrackLength/16.0), roverTrackLength)
		if cand < 0 {
			cand += roverTrackLength
		}
		cx, cy, _ := roverTrackPoint(cand)
		if !r.gateBroken && cx > 4.4 && cx < 6.6 && math.Abs(cy) < 1.8 {
			continue
		}
		clear := true
		for _, rk := range r.rocks {
			if rk.bind == nil || !rk.bind.IsValid() {
				continue
			}
			rp := rk.bind.CurrentTransform().P
			if math.Hypot(cx-float64(rp.X), cy-float64(rp.Y)) < 2.1 {
				clear = false
				break
			}
		}
		if clear {
			chosenS = cand
			break
		}
	}
	x, y, heading := roverTrackPoint(chosenS)
	r.recoverCount++
	r.noteEvent("autopilot returned to track")
	if err := r.teleportRoverPose(float32(x), float32(y), float32(heading)); err != nil {
		return err
	}
	r.resetAutopilotState()
	return nil
}

// roverTrackLateral returns the signed offset of (x, y) from the centre line, positive to the
// left of the direction of travel (the inside of the counter-clockwise oval).
func roverTrackLateral(x, y float64) float64 {
	cx := math.Max(-roverTrackHalfLen, math.Min(roverTrackHalfLen, x))
	return roverTrackRadius - math.Hypot(x-cx, y-roverTrackCenterY)
}

// laneOffsetFor returns the lateral offset the autopilot should hold at course parameter s to
// pass the nearest loose boulder lying in its lane within the next few metres. Between the
// bridge ramps, archway and hazard gate there is no room to swerve, so the offset stays small
// there and the rover shoulders the boulder aside instead.
func (r *roverCtrl) laneOffsetFor(s float64) float64 {
	const (
		scanAhead = 5.0  // m of course scanned for boulders
		clearance = 1.50 // m between rover centre and boulder centre when passing
	)
	limit := 1.30
	if s < 11.0 || s+3.0 > roverTrackLength-1.0 {
		limit = 0.25
	}
	best, want := scanAhead, 0.0
	for _, rk := range r.rocks {
		if rk.bind == nil || !rk.bind.IsValid() {
			continue
		}
		p := rk.bind.CurrentTransform().P
		ahead := roverTrackParam(float64(p.X), float64(p.Y)) - s
		if ahead < -roverTrackLength/2 {
			ahead += roverTrackLength
		}
		lat := roverTrackLateral(float64(p.X), float64(p.Y))
		if ahead < -1.0 || ahead >= best || math.Abs(lat) > limit+clearance {
			continue
		}
		best = ahead
		// Pass on the side with more room, i.e. away from the boulder's side of the lane.
		if lat >= 0 {
			want = lat - clearance
		} else {
			want = lat + clearance
		}
	}
	return max(-limit, min(limit, want))
}

// autopilotCommand follows the oval centre line by pure pursuit: it steers toward a look-ahead
// point on the course from the chassis's nearest course parameter and slows for the turns, so
// the rover's turn radius at corner speed fits the 2.6 m oval. It returns the wheel commands
// and whether the watchdog should teleport the rover back onto the course.
func (r *roverCtrl) autopilotCommand(xf box3d.Transform, horizSpeed, yawRate float32, upright bool) (throttle, steer float32, offCourse bool) {
	px, py := float64(xf.P.X), float64(xf.P.Y)
	s := roverTrackParam(px, py)
	if r.trackSValid {
		ds := s - r.trackS
		if ds > roverTrackLength/2 {
			ds -= roverTrackLength
		} else if ds < -roverTrackLength/2 {
			ds += roverTrackLength
		}
		// A real tick moves the rover a few centimetres; anything bigger is a teleport or a
		// hop between branches of the nearest-point map across the infield, not driving.
		if math.Abs(ds) < 1.0 {
			r.progress += ds
		}
	}
	r.trackS = s
	r.trackSValid = true

	// Watchdog: 2 m of forward progress re-arms it; 8 s without, or 3 failed reverses, trips it.
	r.watchTicks++
	if r.progress-r.watchProgress > 2.0 {
		r.watchProgress = r.progress
		r.watchTicks = 0
		r.reverseCount = 0
	} else if r.progress < r.watchProgress-roverTrackLength/2 {
		r.watchProgress = r.progress
	}
	if r.watchTicks >= 480 || r.reverseCount >= 3 {
		return 0, 0, true
	}

	if r.reverseTicks > 0 {
		r.reverseTicks--
		// Reverse via the returned commands without clobbering r.throttle, so switching to
		// manual mid-reverse never leaves manual throttle negative.
		return -0.60, r.reverseSteer, false
	}

	speed := float64(horizSpeed)
	lookAhead := 1.7 + 0.25*speed
	tx, ty, th := roverTrackPoint(s + lookAhead)
	// Shift the pursuit point sideways (positive = left of travel) to pass loose boulders.
	want := r.laneOffsetFor(s)
	r.laneOffset += max(-0.03, min(0.03, want-r.laneOffset))
	// Pure pursuit cuts the turns by a few decimetres; feed the lane error back into the
	// pursuit point so the rover really holds the lane it chose around a boulder.
	aim := r.laneOffset + max(-0.8, min(0.8, 0.5*(r.laneOffset-roverTrackLateral(px, py))))
	tx -= math.Sin(th) * aim
	ty += math.Cos(th) * aim
	dx, dy := tx-px, ty-py
	dist := math.Hypot(dx, dy)
	fwd := xf.Q.RotateVector(box3d.Vec3{X: 1})
	fl := math.Hypot(float64(fwd.X), float64(fwd.Y))
	wrongWay := false
	if dist > 0.05 && fl > 0.05 {
		fx, fy := float64(fwd.X)/fl, float64(fwd.Y)/fl
		sinA := (fx*dy - fy*dx) / dist
		cosA := (fx*dx + fy*dy) / dist
		raw := math.Atan2(2*roverWheelbase*sinA, dist) - 0.05*float64(yawRate)
		if cosA < 0 {
			// Facing away from the course ahead: full lock toward it.
			wrongWay = true
			raw = roverAutoMaxSteer
			if sinA < 0 {
				raw = -roverAutoMaxSteer
			}
		}
		r.steer = float32(max(-roverAutoMaxSteer, min(roverAutoMaxSteer, raw)))
	}

	// Speed plan: full pace on the straights, corner pace on (and braking 2.2 m before) the
	// turns, and less still while the steering is near its lock or the rover faces the wrong way.
	targetSpeed := 4.3
	if roverTrackCurved(s) || roverTrackCurved(s+2.2) {
		targetSpeed = 2.7
	}
	if lock := math.Abs(float64(r.steer)) / roverAutoMaxSteer; lock > 0.75 {
		targetSpeed = min(targetSpeed, 2.7-3.2*(lock-0.75))
	}
	if wrongWay {
		targetSpeed = 1.6
	}
	r.throttle = float32(targetSpeed / (roverSpinPerUnit * roverTireRadius))

	if upright && horizSpeed < 0.50 {
		r.stuckTicks++
		if r.stuckTicks >= 45 {
			r.stuckTicks = 0
			r.reverseCount++
			r.reverseTotal++
			r.reverseTicks = 45
			r.reverseSteer = 0.44
			if r.steer >= 0 {
				r.reverseSteer = -0.44
			}
			r.noteEvent("autopilot reverse unstuck")
		}
	} else if horizSpeed > 0.90 {
		r.stuckTicks = 0
	}
	return r.throttle, r.steer, false
}

func (r *roverCtrl) beforeStep(space *ntbox3d.Space) error {
	if r.eventTicks > 0 {
		r.eventTicks--
	}
	// Check for breakable WeldJoint threshold events from the previous step.
	if evs, err := space.World().JointEvents(); err == nil {
		for _, ev := range evs.Events {
			if ev.Joint.IsValid() {
				_ = ev.Joint.Destroy(true)
				if ev.UserData == "hazard-gate" {
					r.gateBroken = true
					r.noteEvent("hazard WeldJoint snapped!")
				}
			}
		}
	}

	if r.chassisBind == nil || !r.chassisBind.IsValid() {
		return nil
	}
	for _, rk := range r.rocks {
		if rk.bind == nil || !rk.bind.IsValid() {
			continue
		}
		rxf := rk.bind.CurrentTransform()
		if math.Abs(float64(rxf.P.X)) > 13.0 || math.Abs(float64(rxf.P.Y)) > 10.0 || float64(rxf.P.Z) < -4.0 {
			_ = rk.bind.Teleport(box3d.Transform{
				P: ntbox3d.ToBoxPos(nt3dmath.Vec3{X: -3.0 + 6.0*r.nextRand(), Y: 5.1, Z: 2.2}),
				Q: box3d.IdentityQuat(),
			})
			_ = rk.bind.Body().SetLinearVelocity(box3d.Vec3{})
			_ = rk.bind.Body().SetAngularVelocity(box3d.Vec3{})
		}
	}

	body := r.chassisBind.Body()
	xf, err := body.Transform()
	if err != nil {
		return nil
	}
	linVel, _ := body.LinearVelocity()
	angVel, _ := body.AngularVelocity()
	horizSpeed := float32(math.Hypot(float64(linVel.X), float64(linVel.Y)))
	up := xf.Q.RotateVector(box3d.Vec3{Z: 1})

	cmdThrottle := r.throttle
	cmdSteer := r.steer

	if r.autopilot {
		var offCourse bool
		cmdThrottle, cmdSteer, offCourse = r.autopilotCommand(xf, horizSpeed, angVel.Z, up.Z >= 0.65)
		if offCourse {
			if err := r.recoverToTrack(); err != nil {
				return err
			}
			xf = r.chassisBind.CurrentTransform()
			up = xf.Q.RotateVector(box3d.Vec3{Z: 1})
			linVel = box3d.Vec3{}
			cmdThrottle = 0.45
			cmdSteer = 0
		}
	} else if r.padDriving {
		fwd := xf.Q.RotateVector(box3d.Vec3{X: 1})
		cmdThrottle, cmdSteer = r.padDriveCommand(fwd, angVel.Z)
		r.throttle = cmdThrottle
		r.steer = cmdSteer
	}

	// Roll-recovery assist & automatic turtle reset with hysteresis: engages when tipped past
	// wheel balance (up.Z < 0.65, meeting the upright stuck detector with zero dead band) and
	// continues driving the chassis past the tipping apex until genuinely upright (up.Z >= 0.96),
	// damping roll rate so a parked rover settles onto all four wheels without overshooting or
	// sleeping near the threshold across both FMA and non-FMA platforms.
	if up.Z < 0.65 {
		r.rollRecovering = true
	} else if up.Z >= 0.95 {
		r.rollRecovering = false
	}
	if r.rollRecovering {
		if up.Z < 0.65 {
			cmdThrottle = 0 // never spin the wheels of a tipped rover
		}
		if r.hasSurfaceContact() {
			if up.Z < 0.75 {
				r.upsideDownTicks++
			} else {
				r.upsideDownTicks = 0
			}
			if r.upsideDownTicks >= 75 {
				flipped, err := r.rightRover()
				if err != nil {
					return err
				}
				if flipped {
					r.rightCount++
					r.noteEvent("auto-righted rover")
					cmdSteer = 0
				}
			} else if linVel.Length() < 2.5 {
				// Positive torque around +X_body gives d(up)/dt = +X_body × +Z_body = -Y_body (-leftAxis),
				// so d(up.Z)/dt = -rollSign * leftAxis.Z. Choose rollSign = -sign(leftAxis.Z) so up.Z increases.
				fwdAxis := xf.Q.RotateVector(box3d.Vec3{X: 1})
				leftAxis := xf.Q.RotateVector(box3d.Vec3{Y: 1})
				rollSign := float32(-1.0)
				if leftAxis.Z < 0 {
					rollSign = 1.0
				}
				torque := rollSign * 2400.0
				if up.Z >= 0.88 {
					torque -= 180.0 * angVel.Dot(fwdAxis)
				}
				_ = body.ApplyTorque(fwdAxis.Scale(torque), true)
			}
		} else if r.upsideDownTicks > 0 {
			r.upsideDownTicks--
		}
	} else {
		r.upsideDownTicks = 0
	}

	// Wake the chassis while driving, or when the commanded throttle/steering changed since the
	// previous tick, so reverse recovery and parked manual takeoff engage immediately — but a
	// parked rover holding a steering angle is left to sleep.
	if math.Abs(float64(cmdThrottle)) > 0.01 || cmdThrottle != r.prevCmdThrottle || cmdSteer != r.prevCmdSteer {
		if awake, err := body.IsAwake(); err == nil && !awake {
			_ = body.SetAwake(true)
		}
	}
	r.prevCmdThrottle = cmdThrottle
	r.prevCmdSteer = cmdSteer

	// The front wheels turn toward the commanded angle at a finite rate.
	r.steerOut += max(-roverSteerSlew, min(roverSteerSlew, cmdSteer-r.steerOut))

	parked := math.Abs(float64(cmdThrottle)) <= 0.01
	wheelSpeed := roverSpinPerUnit * roverTireRadius * cmdThrottle
	diff := roverWheelSpeedScale(cmdSteer)
	for i, tire := range r.tires {
		if tire == nil || !tire.IsValid() {
			continue
		}
		// Grip follows the surface under each wheel: asphalt, sand, or anything else.
		if surface := tire.GroundMaterialID(); tire.Grounded() && surface != r.tireSurface[i] {
			cfg := tire.Config()
			setRoverTireGrip(&cfg, surface)
			if err := tire.SetConfig(cfg); err == nil {
				r.tireSurface[i] = surface
			}
		}
		// Each wheel motor pushes toward its own target speed, up to its torque limit. With no
		// throttle the motors let go and the parking brake holds the wheel.
		var drive, brake float32
		if parked {
			brake = roverParkBrake
		} else {
			speedError := wheelSpeed*diff[i] - tire.SpinSpeed()*roverTireRadius
			drive = max(-roverMaxDrive, min(roverMaxDrive, roverDriveGain*speedError))
		}
		_ = tire.SetDriveForce(drive)
		_ = tire.SetBrakeForce(brake)
		if i < 2 {
			_ = tire.SetSteer(roverAckermann(r.steerOut, wheelLocalOffsets[i][1]))
		}
	}
	return nil
}

// roverAckermann returns the steering angle of the front wheel at lateral offset wheelY for a
// rover steered by steer: both front wheels point around the same turn centre, so the inner wheel
// turns more than the outer one and neither scrubs sideways.
func roverAckermann(steer, wheelY float32) float32 {
	if math.Abs(float64(steer)) < 0.01 {
		return steer
	}
	// Signed distance from the rear-axle midpoint to the turn centre (positive = to the left).
	rc := roverWheelbase / math.Tan(float64(steer))
	return float32(math.Atan(roverWheelbase / (rc - float64(wheelY))))
}

func (r *roverCtrl) afterFrame(_ *nt3d.Scene, _ *ntbox3d.Space) error { return nil }

func (r *roverCtrl) leaveAutopilot() {
	if r.autopilot {
		r.autopilot = false
		r.resetAutopilotState()
		if r.throttle < 0 {
			r.throttle = 0
		}
		// The autopilot uses more steering lock than the manual keys allow.
		r.steer = max(-roverManualMaxSteer, min(roverManualMaxSteer, r.steer))
	}
}

// stepThrottle moves the manual throttle by delta, stopping at exactly zero whenever the step
// would cross or nearly reach it, so repeated w/s presses can always park the rover no matter
// what fractional throttle the autopilot left behind.
func stepThrottle(cur, delta float32) float32 {
	next := max(-0.75, min(1.0, cur+delta))
	if (cur > 0 && next < 0.05) || (cur < 0 && next > -0.05) || math.Abs(float64(next)) < 0.05 {
		return 0
	}
	return next
}

func (r *roverCtrl) handleKey(k string, scene *nt3d.Scene, space *ntbox3d.Space) (bool, string, error) {
	switch k {
	case "w":
		r.padDriving = false
		r.leaveAutopilot()
		r.throttle = stepThrottle(r.throttle, 0.25)
		return true, fmt.Sprintf("4WD drive %+.0f%%", r.throttle*100), nil
	case "s":
		r.padDriving = false
		r.leaveAutopilot()
		r.throttle = stepThrottle(r.throttle, -0.25)
		return true, fmt.Sprintf("4WD drive %+.0f%%", r.throttle*100), nil
	case "j":
		r.padDriving = false
		r.leaveAutopilot()
		r.steer = min(roverManualMaxSteer, r.steer+0.14)
		return true, fmt.Sprintf("front steering %+.0f°", r.steer*180/math.Pi), nil
	case "l":
		r.padDriving = false
		r.leaveAutopilot()
		r.steer = max(-roverManualMaxSteer, r.steer-0.14)
		return true, fmt.Sprintf("front steering %+.0f°", r.steer*180/math.Pi), nil
	case "k":
		r.padDriving = false
		r.leaveAutopilot()
		r.steer = 0
		return true, "steering centered", nil
	case "space":
		r.padDriving = false
		if r.autopilot {
			r.leaveAutopilot()
			return true, "manual 4WD control", nil
		}
		// The course follower re-acquires the centre-line point nearest the rover on its next
		// tick, so re-engaging after manual driving never chases a stale target.
		r.autopilot = true
		r.resetAutopilotState()
		return true, "canyon oval autopilot engaged", nil
	case "f":
		flipped, err := r.rightRover()
		if err != nil {
			return true, "", err
		}
		if !flipped {
			return true, "rover already upright (press x to reset course)", nil
		}
		return true, "rover flipped upright", nil
	case "b":
		if r.chassisBind != nil && r.chassisBind.IsValid() {
			body := r.chassisBind.Body()
			rot, _ := body.Rotation()
			fwd := rot.RotateVector(box3d.Vec3{X: 1})
			mass, _ := body.Mass()
			_ = body.ApplyLinearImpulseToCenter(box3d.Vec3{
				X: fwd.X * mass * 4.2,
				Y: fwd.Y * mass * 4.2,
				Z: mass * 4.6,
			}, true)
			return true, "hydraulic suspension jump + turbo!", nil
		}
		return true, "", nil
	case "n":
		pos := nt3dmath.Vec3{X: -1.0 + 3.0*r.nextRand(), Y: -0.6 + 1.2*r.nextRand(), Z: 4.5}
		if r.chassisBind != nil && r.chassisBind.IsValid() {
			xf := r.chassisBind.CurrentTransform()
			fwd := xf.Q.RotateVector(box3d.Vec3{X: 1})
			pos = nt3dmath.Vec3{
				X: float32(xf.P.X) + fwd.X*3.2,
				Y: float32(xf.P.Y) + fwd.Y*3.2,
				Z: float32(xf.P.Z) + 3.4,
			}
		}
		err := r.spawnRock(scene, space, pos)
		return true, fmt.Sprintf("dropped NewRockHull boulder #%d", r.rockSeq), err
	}
	return false, "", nil
}

func (r *roverCtrl) handlePick(msg nt3dwidget.PickMsg, _ *nt3d.Scene, space *ntbox3d.Space) string {
	if msg.Hit == nil {
		return "no hit"
	}
	if bind, ok := space.BindingForAncestor(msg.Hit.Node); ok && bind.Mode() == ntbox3d.Dynamic {
		mass, _ := bind.Body().Mass()
		pt := ntbox3d.ToBoxPos(msg.Hit.Position)
		_ = bind.Body().ApplyLinearImpulse(box3d.Vec3{Z: mass * 4.2}, pt, true)
		return fmt.Sprintf("jolted %s (%.0f kg)", msg.Hit.Name, mass)
	}
	return fmt.Sprintf("picked %s at (%.1f, %.1f, %.1f)", msg.Hit.Name, msg.Hit.Position.X, msg.Hit.Position.Y, msg.Hit.Position.Z)
}

func (r *roverCtrl) headerLine() string {
	return "off-road rover · w/s drive · j/k/l steer · space auto · b jump · f flip · n rock · o debug · a pause · x reset · 1/2/3 · q"
}

func (r *roverCtrl) telemetry(_ *ntbox3d.Space) string {
	mode := "manual"
	if r.autopilot {
		mode = "auto"
	}
	var speed float64
	if r.chassisBind != nil && r.chassisBind.IsValid() {
		v, _ := r.chassisBind.Body().LinearVelocity()
		speed = math.Sqrt(float64(v.X*v.X + v.Y*v.Y + v.Z*v.Z))
	}
	gate := "gate armed"
	if r.gateBroken {
		gate = "gate snapped"
	}
	out := fmt.Sprintf("%s %.1fm/s %+.0f° · %s · %drk",
		mode, speed, r.steer*180/math.Pi, gate, len(r.rocks))
	if r.autopilot {
		out += fmt.Sprintf(" · lap %d", r.laps()+1)
	}
	if r.eventTicks > 0 && r.lastEvent != "" {
		return r.lastEvent + " · " + out
	}
	return out
}

func (r *roverCtrl) actionKeys() []key.Binding {
	return []key.Binding{
		bindKey("w", "w", "drive"),
		bindKey("s", "s", "reverse"),
		bindKey("j", "j", "left"),
		bindKey("k", "k", "center"),
		bindKey("l", "l", "right"),
		bindKey("space", "space", "auto"),
		bindKey("b", "b", "jump"),
		bindKey("f", "f", "flip"),
		bindKey("n", "n", "rock"),
	}
}
