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

// RunArena launches the interactive 3D CharacterMover & deterministic 'B3RC' Replay Arena demo.
func RunArena() {
	runDemo(&arenaCtrl{patrol: true})
}

const (
	avatarShadowCategory uint64 = 0x0002
	maxRecordedTicks            = 900
	arenaBlastImpulse           = 50.0 // N·s per m² of exposed prop area
)

type arenaProp struct {
	node nt3d.NodeID
	bind *ntbox3d.Binding
}

type arenaCtrl struct {
	liveGroup nt3d.NodeID

	avatarNode       nt3d.NodeID
	avatarShadowNode nt3d.NodeID
	mover            *ntbox3d.CharacterMover

	bridgeNode nt3d.NodeID

	patrol           bool
	padDriving       bool
	moveDir          nt3dmath.Vec3
	manualTTL        int
	wantJump         bool
	wayIdx           int
	patrolStallTicks int
	lastProgressPos  nt3dmath.Vec3

	props        []arenaProp
	propSeq      int
	rng          uint32
	recycleCount int    // props teleported back after escaping the arena (should stay 0)
	blastReady   uint64 // first tick at which the next shockwave may fire

	// Deterministic 'B3RC' recording & interactive 3D time-scrubbing state.
	recording       box3d.Recording
	isRecording     bool
	recordedTicks   int
	replayBytes     []byte
	replayValid     bool
	player          box3d.RecPlayer
	replayDrawer    *ntbox3d.DebugDrawer
	replayDebugMode int
	inReplay        bool
	replayFrame     int
	replayTotal     int
}

func (a *arenaCtrl) name() string { return "arena" }

func (a *arenaCtrl) replayActive() bool { return a.inReplay }

func (a *arenaCtrl) defaultCamera() nt3d.Camera {
	cam := nt3d.DefaultCamera()
	cam.Projection = nt3d.Perspective
	cam.Elevation = 30
	cam.Azimuth = -42
	cam.Distance = 13.4
	cam.Target = nt3dmath.Vec3{X: 0.3, Y: 0.3, Z: 1.05}
	return cam
}

func (a *arenaCtrl) background() color.RGBA {
	return color.RGBA{R: 18, G: 24, B: 34, A: 255}
}

func (a *arenaCtrl) prewarmSteps() int { return 85 }

func (a *arenaCtrl) nextRand() float32 {
	a.rng = a.rng*1664525 + 1013904223
	return float32(a.rng&0xFFFF) / 65535.0
}

func (a *arenaCtrl) close() {
	if !a.player.IsZero() && a.player.IsValid() {
		_ = a.player.Destroy()
	}
	a.player = box3d.RecPlayer{}
	if !a.recording.IsZero() && a.recording.IsValid() {
		_ = a.recording.Destroy()
	}
	a.recording = box3d.Recording{}
	a.isRecording = false
	a.inReplay = false
	a.replayBytes = nil
	a.replayDrawer = nil
	a.mover = nil
	a.props = nil
}

func buildArenaDeckTexture() (*nt3d.Texture, error) {
	const w, h = 320, 256
	img := image.NewRGBA(image.Rect(0, 0, w, h))
	for py := range h {
		for px := range w {
			gx := px / 20
			gy := py / 20
			c := color.RGBA{R: 54, G: 66, B: 80, A: 255}
			if (gx+gy)%2 == 0 {
				c = color.RGBA{R: 64, G: 78, B: 94, A: 255}
			}
			if px%20 == 0 || py%20 == 0 {
				c = color.RGBA{R: 84, G: 102, B: 120, A: 255}
			}
			img.SetRGBA(px, py, c)
		}
	}
	return nt3d.NewTexture(img)
}

var arenaPatrolPoints = [][2]float32{
	{-5.4, -2.2}, // align west of ascent-ramp base
	{-0.2, -2.2}, // climb ramp onto mezzanine (Z=0.96)
	{1.8, -0.4},  // turn across mezzanine toward stairs
	{1.8, 3.0},   // climb staircase onto upper tower (Z=1.92)
	{-3.2, 3.0},  // push crates off upper tower ledge & drop back to floor
	{-3.4, 0.6},  // line up east of compound archway opening (Y=0.6)
	{-5.8, 0.6},  // pass straight through center of compound archway (pillars at Y=-0.55 & Y=+1.75)
}

func (a *arenaCtrl) setup(scene *nt3d.Scene) (*ntbox3d.Space, error) {
	a.rng = 0xA2E4BEEF
	a.propSeq = 0
	a.recycleCount = 0
	a.blastReady = 0
	a.wayIdx = 1
	a.patrolStallTicks = 0
	a.lastProgressPos = nt3dmath.Vec3{}
	a.inReplay = false
	a.replayDebugMode = 0
	a.recordedTicks = 0
	a.replayBytes = nil
	a.manualTTL = 0
	a.padDriving = false
	a.moveDir = nt3dmath.Vec3{}

	cfg := ntbox3d.DefaultConfig()
	cfg.SubSteps = 4
	space, err := ntbox3d.NewSpace(scene, cfg)
	if err != nil {
		return nil, err
	}

	// Start deterministic 'B3RC' recording before building bodies & joints so RecPlayer
	// captures the complete obstacle course, joints, kinematic bridge, crates, and explorer!
	rec, err := box3d.NewRecording(128 * 1024)
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	a.recording = rec
	if err := space.World().StartRecording(rec); err != nil {
		_ = space.Close()
		return nil, err
	}
	a.isRecording = true

	liveGroup, err := scene.Add(nt3d.Root, "arena-live-root")
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	a.liveGroup = liveGroup

	replayOpts := ntbox3d.DefaultDebugOptions()
	replayOpts.DrawShapes = true
	replayOpts.DrawJoints = true
	replayOpts.DrawJointExtras = true
	replayOpts.DrawContacts = true
	replayOpts.DrawContactNormals = true
	replayDrawer, err := ntbox3d.NewDebugDrawer(scene, "arena-b3rc-replay", replayOpts)
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	_ = replayDrawer.SetEnabled(false)
	a.replayDrawer = replayDrawer

	// 1. Textured arena deck + perimeter containment walls.
	tex, err := buildArenaDeckTexture()
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	floorGeom, err := nt3d.BuildCuboid(nt3d.Cuboid{
		Size:  nt3dmath.Vec3{X: 16.0, Y: 13.0, Z: 0.8},
		Color: color.RGBA{R: 255, G: 255, B: 255, A: 255},
		Material: &nt3d.Material{
			Texture: tex,
			Phong:   nt3d.PhongStyle{Specular: 0.22, Shininess: 22},
		},
	})
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	floorNode, err := scene.SetGeometry("arena-floor", floorGeom)
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	_ = scene.Reparent(floorNode, liveGroup)
	_ = scene.SetTransform(floorNode, nt3dmath.Translation(nt3dmath.Vec3{Z: -0.4}))
	floorDef := box3d.DefaultShapeDef()
	floorDef.Friction = 0.8
	floorBind, _, err := space.BindBox(floorNode, ntbox3d.Static, floorDef, nt3dmath.Vec3{X: 8.0, Y: 6.5, Z: 0.4})
	if err != nil {
		_ = space.Close()
		return nil, err
	}

	// Low perimeter walls (local to floorBind at Z=-0.4 -> world Z=0.45).
	railGeom := nt3d.Geometry{
		Boxes: []nt3d.Box{
			{Min: nt3dmath.Vec3{X: -8.0, Y: -6.5, Z: 0.4}, Size: nt3dmath.Vec3{X: 16.0, Y: 0.24, Z: 0.55}, Color: color.RGBA{R: 92, G: 112, B: 134, A: 255}},
			{Min: nt3dmath.Vec3{X: -8.0, Y: 6.26, Z: 0.4}, Size: nt3dmath.Vec3{X: 16.0, Y: 0.24, Z: 0.55}, Color: color.RGBA{R: 92, G: 112, B: 134, A: 255}},
			{Min: nt3dmath.Vec3{X: -8.0, Y: -6.26, Z: 0.4}, Size: nt3dmath.Vec3{X: 0.24, Y: 12.52, Z: 0.55}, Color: color.RGBA{R: 92, G: 112, B: 134, A: 255}},
			{Min: nt3dmath.Vec3{X: 7.76, Y: -6.26, Z: 0.4}, Size: nt3dmath.Vec3{X: 0.24, Y: 12.52, Z: 0.55}, Color: color.RGBA{R: 92, G: 112, B: 134, A: 255}},
		},
		Material: &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.30, Shininess: 24}},
	}
	railNode, err := scene.SetGeometry("arena-rails", railGeom)
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	_ = scene.Reparent(railNode, floorNode)
	// The colliders rise well above the visible 0.55 m rails (to world Z = 4.2) so props blasted
	// off the 1.92 m tower cannot sail over them.
	rails := []box3d.Box{
		{Center: box3d.Vec3{X: 0, Y: -6.38, Z: 2.4}, HalfExtents: box3d.Vec3{X: 8.0, Y: 0.12, Z: 2.2}, Rotation: box3d.IdentityQuat()},
		{Center: box3d.Vec3{X: 0, Y: 6.38, Z: 2.4}, HalfExtents: box3d.Vec3{X: 8.0, Y: 0.12, Z: 2.2}, Rotation: box3d.IdentityQuat()},
		{Center: box3d.Vec3{X: -7.88, Y: 0, Z: 2.4}, HalfExtents: box3d.Vec3{X: 0.12, Y: 6.5, Z: 2.2}, Rotation: box3d.IdentityQuat()},
		{Center: box3d.Vec3{X: 7.88, Y: 0, Z: 2.4}, HalfExtents: box3d.Vec3{X: 0.12, Y: 6.5, Z: 2.2}, Rotation: box3d.IdentityQuat()},
	}
	for _, rb := range rails {
		if _, err := floorBind.Body().CreateBoxShape(floorDef, rb); err != nil {
			_ = space.Close()
			return nil, err
		}
	}

	// 2. Obstacle course: sloped ascent ramp, mezzanine (Z=0.96), 3-step staircase (0.32m risers), and upper tower (Z=1.92).
	if err := a.buildCourseStructures(scene, space, liveGroup, floorNode); err != nil {
		_ = space.Close()
		return nil, err
	}

	// 3. Moving Kinematic sky-bridge + BindCompoundParts twin-pillar gate + motorized RevoluteJoint turnstile.
	if err := a.buildMechanisms(scene, space, liveGroup, floorNode); err != nil {
		_ = space.Close()
		return nil, err
	}

	// 4. 3D Explorer capsule avatar driven by ntbox3d.CharacterMover (+ Kinematic sensor shadow for 'B3RC' replay).
	if err := a.buildExplorer(scene, space, liveGroup); err != nil {
		_ = space.Close()
		return nil, err
	}

	// 5. Seed pushable crates and spheres on the mezzanine, upper tower, and floor.
	seedPositions := []nt3dmath.Vec3{
		{X: 0.6, Y: -2.0, Z: 1.45},
		{X: -0.6, Y: 3.0, Z: 2.40},
		{X: -1.6, Y: 3.1, Z: 2.40},
		{X: -3.2, Y: 1.6, Z: 0.55},
		{X: 4.8, Y: -1.8, Z: 0.55},
		{X: 5.2, Y: 2.8, Z: 2.40},
	}
	for i, sp := range seedPositions {
		if err := a.spawnProp(scene, space, sp, i%2 == 1); err != nil {
			_ = space.Close()
			return nil, err
		}
	}

	return space, nil
}

func (a *arenaCtrl) buildCourseStructures(scene *nt3d.Scene, space *ntbox3d.Space, liveGroup, _ nt3d.NodeID) error {
	courseMat := &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.30, Shininess: 26}}
	sdef := box3d.DefaultShapeDef()
	sdef.Friction = 0.75

	// Sloped ramp from X=-4.4 (Z=0) up to X=-1.2 (Z=0.96) along Y=-2.2.
	rampGeom, err := nt3d.BuildCuboid(nt3d.Cuboid{
		Size:     nt3dmath.Vec3{X: 3.4, Y: 2.2, Z: 0.22},
		Color:    color.RGBA{R: 78, G: 176, B: 204, A: 255},
		Material: courseMat,
	})
	if err != nil {
		return err
	}
	rampNode, err := scene.SetGeometry("ascent-ramp", rampGeom)
	if err != nil {
		return err
	}
	_ = scene.Reparent(rampNode, liveGroup)
	_ = scene.SetTransform(rampNode, nt3dmath.Translation(nt3dmath.Vec3{X: -2.8, Y: -2.2, Z: 0.42}).Mul(nt3dmath.RotationY(-0.295)))
	if _, _, err := space.BindBox(rampNode, ntbox3d.Static, sdef, nt3dmath.Vec3{X: 1.7, Y: 1.1, Z: 0.11}); err != nil {
		return err
	}

	// Mezzanine platform: X in [-1.2, 3.0], Y in [-3.3, 0.5], top Z = 0.96.
	mezzGeom, err := nt3d.BuildCuboid(nt3d.Cuboid{
		Size:     nt3dmath.Vec3{X: 4.2, Y: 3.8, Z: 0.96},
		Color:    color.RGBA{R: 92, G: 132, B: 168, A: 255},
		Material: courseMat,
	})
	if err != nil {
		return err
	}
	mezzNode, err := scene.SetGeometry("mezzanine-deck", mezzGeom)
	if err != nil {
		return err
	}
	_ = scene.Reparent(mezzNode, liveGroup)
	_ = scene.SetTransform(mezzNode, nt3dmath.Translation(nt3dmath.Vec3{X: 0.9, Y: -1.4, Z: 0.48}))
	if _, _, err := space.BindBox(mezzNode, ntbox3d.Static, sdef, nt3dmath.Vec3{X: 2.1, Y: 1.9, Z: 0.48}); err != nil {
		return err
	}

	// 2 intermediate 0.32 m stair steps leading from mezzanine (Y=0.5, Z=0.96) up to upper tower (Y=1.9, Z=1.92).
	stepColors := []color.RGBA{
		{R: 224, G: 132, B: 92, A: 255},
		{R: 234, G: 156, B: 96, A: 255},
	}
	for i := range 2 {
		topZ := float32(1.28 + float64(i)*0.32)
		sy := float32(0.85 + float64(i)*0.70)
		sg, err := nt3d.BuildCuboid(nt3d.Cuboid{
			Size:     nt3dmath.Vec3{X: 2.4, Y: 0.72, Z: topZ},
			Color:    stepColors[i],
			Material: courseMat,
		})
		if err != nil {
			return err
		}
		sn, err := scene.SetGeometry(fmt.Sprintf("stair-step-%d", i+1), sg)
		if err != nil {
			return err
		}
		_ = scene.Reparent(sn, liveGroup)
		_ = scene.SetTransform(sn, nt3dmath.Translation(nt3dmath.Vec3{X: 1.8, Y: sy, Z: 0.5 * topZ}))
		if _, _, err := space.BindBox(sn, ntbox3d.Static, sdef, nt3dmath.Vec3{X: 1.2, Y: 0.36, Z: 0.5 * topZ}); err != nil {
			return err
		}
	}

	// Upper tower deck: X in [-2.6, 3.0], Y in [1.9, 4.4], top Z = 1.92.
	towerGeom, err := nt3d.BuildCuboid(nt3d.Cuboid{
		Size:     nt3dmath.Vec3{X: 5.6, Y: 2.5, Z: 1.92},
		Color:    color.RGBA{R: 112, G: 102, B: 158, A: 255},
		Material: courseMat,
	})
	if err != nil {
		return err
	}
	towerNode, err := scene.SetGeometry("upper-tower", towerGeom)
	if err != nil {
		return err
	}
	_ = scene.Reparent(towerNode, liveGroup)
	_ = scene.SetTransform(towerNode, nt3dmath.Translation(nt3dmath.Vec3{X: 0.2, Y: 3.15, Z: 0.96}))
	if _, _, err := space.BindBox(towerNode, ntbox3d.Static, sdef, nt3dmath.Vec3{X: 2.8, Y: 1.25, Z: 0.96}); err != nil {
		return err
	}
	return nil
}

func (a *arenaCtrl) bridgePose(t float64) nt3dmath.Mat4 {
	x := float32(4.6 + 1.15*math.Sin(1.1*t))
	return nt3dmath.Translation(nt3dmath.Vec3{X: x, Y: 3.15, Z: 1.80})
}

func (a *arenaCtrl) buildMechanisms(scene *nt3d.Scene, space *ntbox3d.Space, liveGroup, floorNode nt3d.NodeID) error {
	mechMat := &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.45, Shininess: 36}}

	// Moving Kinematic sky-bridge shuttling off the east side of the upper tower.
	bridgeGeom, err := nt3d.BuildCuboid(nt3d.Cuboid{
		Size:     nt3dmath.Vec3{X: 2.2, Y: 2.0, Z: 0.24},
		Color:    color.RGBA{R: 232, G: 194, B: 78, A: 255},
		Material: mechMat,
	})
	if err != nil {
		return err
	}
	bridgeNode, err := scene.SetGeometry("kinematic-skybridge", bridgeGeom)
	if err != nil {
		return err
	}
	_ = scene.Reparent(bridgeNode, liveGroup)
	_ = scene.SetTransform(bridgeNode, a.bridgePose(0))
	bDef := box3d.DefaultShapeDef()
	bDef.Friction = 0.9
	if _, _, err := space.BindBox(bridgeNode, ntbox3d.Kinematic, bDef, nt3dmath.Vec3{X: 1.1, Y: 1.0, Z: 0.12}); err != nil {
		return err
	}
	a.bridgeNode = bridgeNode

	// Static Compound obstacle arch on the west arena floor (X = -3.8, Y = 1.2).
	archCol := color.RGBA{R: 126, G: 198, B: 152, A: 255}
	archRender := nt3d.Geometry{
		Boxes: []nt3d.Box{
			{Min: nt3dmath.Vec3{X: -0.22, Y: -1.35, Z: 0}, Size: nt3dmath.Vec3{X: 0.44, Y: 0.40, Z: 2.35}, Color: archCol},
			{Min: nt3dmath.Vec3{X: -0.22, Y: 0.95, Z: 0}, Size: nt3dmath.Vec3{X: 0.44, Y: 0.40, Z: 2.35}, Color: archCol},
			{Min: nt3dmath.Vec3{X: -0.26, Y: -1.45, Z: 2.35}, Size: nt3dmath.Vec3{X: 0.52, Y: 2.90, Z: 0.34}, Color: color.RGBA{R: 86, G: 156, B: 124, A: 255}},
		},
		Material: mechMat,
	}
	gateNode, err := scene.SetGeometry("arena-compound-gate", archRender)
	if err != nil {
		return err
	}
	_ = scene.Reparent(gateNode, liveGroup)
	_ = scene.SetTransform(gateNode, nt3dmath.Translation(nt3dmath.Vec3{X: -4.6, Y: 0.6, Z: 0}))

	unitCube, err := nt3d.BuildCuboid(nt3d.Cuboid{Size: nt3dmath.Vec3{X: 1, Y: 1, Z: 1}})
	if err != nil {
		return err
	}
	if _, _, err := space.BindCompoundParts(gateNode, box3d.DefaultShapeDef(), []ntbox3d.CompoundPart{
		{Geometry: unitCube, Transform: nt3dmath.TRS(nt3dmath.Vec3{Y: -1.15, Z: 1.175}, nt3dmath.QuatIdentity(), nt3dmath.Vec3{X: 0.44, Y: 0.40, Z: 2.35}), AsHull: true},
		{Geometry: unitCube, Transform: nt3dmath.TRS(nt3dmath.Vec3{Y: 1.15, Z: 1.175}, nt3dmath.QuatIdentity(), nt3dmath.Vec3{X: 0.44, Y: 0.40, Z: 2.35}), AsHull: true},
		{Geometry: unitCube, Transform: nt3dmath.TRS(nt3dmath.Vec3{Z: 2.52}, nt3dmath.QuatIdentity(), nt3dmath.Vec3{X: 0.52, Y: 2.90, Z: 0.34}), AsHull: false},
	}); err != nil {
		return err
	}

	// Motorized RevoluteJoint turnstile sweeping crates on the east floor (X = 5.0, Y = -2.2).
	spinnerGeom, err := nt3d.BuildCuboid(nt3d.Cuboid{
		Size:     nt3dmath.Vec3{X: 2.8, Y: 0.26, Z: 0.38},
		Color:    color.RGBA{R: 228, G: 96, B: 124, A: 255},
		Material: mechMat,
	})
	if err != nil {
		return err
	}
	spinnerNode, err := scene.SetGeometry("arena-turnstile", spinnerGeom)
	if err != nil {
		return err
	}
	_ = scene.Reparent(spinnerNode, liveGroup)
	anchor := nt3dmath.Vec3{X: 5.0, Y: -2.2, Z: 0.35}
	_ = scene.SetTransform(spinnerNode, nt3dmath.Translation(anchor))
	spDef := box3d.DefaultShapeDef()
	spDef.Density = 160
	if _, _, err := space.BindBox(spinnerNode, ntbox3d.Dynamic, spDef, nt3dmath.Vec3{X: 1.4, Y: 0.13, Z: 0.19}); err != nil {
		return err
	}
	_, err = space.ConnectRevolute(floorNode, spinnerNode, anchor, nt3dmath.Vec3{Z: 1}, func(def *box3d.RevoluteJointDef) {
		def.EnableMotor = true
		def.MotorSpeed = 1.9
		def.MaxMotorTorque = 1800
	})
	return err
}

func (a *arenaCtrl) buildExplorer(scene *nt3d.Scene, space *ntbox3d.Space, liveGroup nt3d.NodeID) error {
	avMat := &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.55, Shininess: 48}}
	bodyCol := color.RGBA{R: 66, G: 214, B: 186, A: 255}
	cyl, err := nt3d.BuildCylinder(nt3d.Cylinder{
		BottomRadius: 0.34,
		TopRadius:    0.30,
		Height:       1.46,
		Segments:     20,
		Color:        bodyCol,
		Material:     avMat,
	})
	if err != nil {
		return err
	}
	avatarNode, err := scene.SetGeometry("explorer-avatar", cyl)
	if err != nil {
		return err
	}
	_ = scene.Reparent(avatarNode, liveGroup)
	_ = scene.SetTransform(avatarNode, nt3dmath.Translation(nt3dmath.Vec3{X: -5.2, Y: -2.2, Z: 0.80}))

	details := nt3d.Geometry{
		Boxes: []nt3d.Box{
			{Min: nt3dmath.Vec3{X: 0.16, Y: -0.22, Z: 0.28}, Size: nt3dmath.Vec3{X: 0.22, Y: 0.44, Z: 0.20}, Color: color.RGBA{R: 252, G: 224, B: 96, A: 255}},
			{Min: nt3dmath.Vec3{X: -0.44, Y: -0.20, Z: -0.10}, Size: nt3dmath.Vec3{X: 0.18, Y: 0.40, Z: 0.52}, Color: color.RGBA{R: 52, G: 64, B: 78, A: 255}},
		},
		Material: avMat,
	}
	detailNode, err := scene.SetGeometry("explorer-visor", details)
	if err != nil {
		return err
	}
	_ = scene.Reparent(detailNode, avatarNode)

	mcfg := ntbox3d.DefaultMoverConfig()
	mcfg.Radius = 0.34
	mcfg.Height = 1.50
	mcfg.MaxStepHeight = 0.40
	mcfg.PushImpulseScale = 2.6
	mcfg.VisualOffset = nt3dmath.Vec3{Z: 0.75}
	mcfg.Filter.MaskBits = box3d.AllMaskBits &^ avatarShadowCategory

	mover, err := ntbox3d.NewCharacterMover(space, avatarNode, mcfg)
	if err != nil {
		return err
	}
	a.avatarNode = avatarNode
	a.mover = mover

	// Kinematic sensor capsule shadow so 'B3RC' RecPlayer records and renders the explorer's 3D capsule on every frame!
	shadowNode, err := scene.Add(nt3d.Root, "explorer-b3rc-shadow")
	if err != nil {
		return err
	}
	_ = scene.SetTransform(shadowNode, nt3dmath.Translation(nt3dmath.Vec3{X: -5.2, Y: -2.2, Z: 0.75}))
	shDef := box3d.DefaultShapeDef()
	shDef.IsSensor = true
	shDef.Filter.CategoryBits = avatarShadowCategory
	shDef.Filter.MaskBits = 0
	if _, _, err := space.BindCapsule(shadowNode, ntbox3d.Kinematic, shDef, box3d.NewCapsuleZ(0.41, 0.34)); err != nil {
		return err
	}
	a.avatarShadowNode = shadowNode
	return nil
}

var arenaPropColors = []color.RGBA{
	{R: 242, G: 154, B: 72, A: 255},
	{R: 112, G: 196, B: 238, A: 255},
	{R: 236, G: 112, B: 158, A: 255},
	{R: 164, G: 222, B: 118, A: 255},
}

func (a *arenaCtrl) spawnProp(scene *nt3d.Scene, space *ntbox3d.Space, pos nt3dmath.Vec3, asSphere bool) error {
	const maxProps = 18
	if len(a.props) >= maxProps {
		old := a.props[0]
		_ = space.Unbind(old.node)
		_ = scene.Remove(old.node)
		copy(a.props, a.props[1:])
		a.props = a.props[:len(a.props)-1]
	}

	a.propSeq++
	col := arenaPropColors[a.propSeq%len(arenaPropColors)]
	mat := &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.38, Shininess: 32}}
	sdef := box3d.DefaultShapeDef()
	sdef.Density = 24
	sdef.Friction = 0.45
	sdef.Restitution = 0.32

	var node nt3d.NodeID
	var bind *ntbox3d.Binding
	var err error
	if asSphere {
		r := float32(0.34)
		geom, gErr := nt3d.BuildSphere(nt3d.Sphere{Radius: r, Segments: 20, Rings: 12, Color: col, Material: mat})
		if gErr != nil {
			return gErr
		}
		node, err = scene.SetGeometry(fmt.Sprintf("arena-orb-%d", a.propSeq), geom)
		if err != nil {
			return err
		}
		_ = scene.Reparent(node, a.liveGroup)
		_ = scene.SetTransform(node, nt3dmath.Translation(pos))
		bind, _, err = space.BindSphere(node, ntbox3d.Dynamic, sdef, r)
	} else {
		side := float32(0.68)
		geom, gErr := nt3d.BuildCuboid(nt3d.Cuboid{Size: nt3dmath.Vec3{X: side, Y: side, Z: side}, Color: col, Material: mat})
		if gErr != nil {
			return gErr
		}
		node, err = scene.SetGeometry(fmt.Sprintf("arena-crate-%d", a.propSeq), geom)
		if err != nil {
			return err
		}
		_ = scene.Reparent(node, a.liveGroup)
		_ = scene.SetTransform(node, nt3dmath.Translation(pos))
		h := 0.5 * side
		bind, _, err = space.BindBox(node, ntbox3d.Dynamic, sdef, nt3dmath.Vec3{X: h, Y: h, Z: h})
	}
	if err != nil {
		if node != 0 {
			_ = scene.Remove(node)
		}
		return err
	}
	a.props = append(a.props, arenaProp{node: node, bind: bind})
	return nil
}

func (a *arenaCtrl) interpolate(alpha float32) {
	if !a.inReplay && a.mover != nil {
		_ = a.mover.Interpolate(alpha)
	}
}

func (a *arenaCtrl) recycleEscapedProps() {
	for _, pr := range a.props {
		if pr.bind == nil || !pr.bind.IsValid() {
			continue
		}
		xf := pr.bind.CurrentTransform()
		px, py, pz := float32(xf.P.X), float32(xf.P.Y), float32(xf.P.Z)
		if math.Abs(float64(px)) > 8.4 || math.Abs(float64(py)) > 6.9 || pz < -1.5 || pz > 16.0 {
			a.recycleCount++
			rx := -1.8 + 4.2*a.nextRand()
			ry := -2.2 + 5.2*a.nextRand()
			_ = pr.bind.Teleport(box3d.Transform{
				P: ntbox3d.ToBoxPos(nt3dmath.Vec3{X: rx, Y: ry, Z: 3.4}),
				Q: box3d.IdentityQuat(),
			})
			_ = pr.bind.Body().SetLinearVelocity(box3d.Vec3{})
			_ = pr.bind.Body().SetAngularVelocity(box3d.Vec3{})
			_ = pr.bind.Body().SetAwake(true)
		}
	}
}

func (a *arenaCtrl) beforeStep(space *ntbox3d.Space) error {
	if a.inReplay {
		return nil
	}
	s := space.Scene()
	if s == nil {
		return nil
	}
	a.recycleEscapedProps()
	nextT := space.Time() + fixedDT
	if a.bridgeNode != 0 {
		_ = s.SetTransform(a.bridgeNode, a.bridgePose(nextT))
	}

	if a.mover != nil {
		pos := a.mover.Position()
		// Respawn safely if explorer ever hops outside the arena floor.
		if pos.Z < -3.0 || math.Abs(float64(pos.X)) > 8.6 || math.Abs(float64(pos.Y)) > 7.2 {
			_ = a.mover.Teleport(nt3dmath.Vec3d{X: -5.4, Y: -2.2, Z: 0.1}, 0)
			pos = a.mover.Position()
			a.wayIdx = 1
			a.patrolStallTicks = 0
			a.lastProgressPos = pos
		}

		var desiredVel nt3dmath.Vec3
		if a.patrol {
			wp := arenaPatrolPoints[a.wayIdx]
			dx := wp[0] - pos.X
			dy := wp[1] - pos.Y
			dist := float32(math.Hypot(float64(dx), float64(dy)))
			if dist < 0.55 {
				a.wayIdx = (a.wayIdx + 1) % len(arenaPatrolPoints)
				a.patrolStallTicks = 0
				a.lastProgressPos = pos
				wp = arenaPatrolPoints[a.wayIdx]
				dx = wp[0] - pos.X
				dy = wp[1] - pos.Y
				dist = float32(math.Hypot(float64(dx), float64(dy)))
			}
			moved := float32(math.Hypot(float64(pos.X-a.lastProgressPos.X), float64(pos.Y-a.lastProgressPos.Y)))
			if moved > 0.35 {
				a.lastProgressPos = pos
				a.patrolStallTicks = 0
			} else {
				a.patrolStallTicks++
			}
			if dist > 0.05 {
				speed := float32(3.9)
				nx, ny := dx/dist, dy/dist
				if a.patrolStallTicks >= 45 && a.mover.Grounded() {
					a.wantJump = true
				}
				if a.patrolStallTicks >= 45 {
					// Add perpendicular sidestep to clear any piled dynamic crate.
					nx, ny = nx-0.55*ny, ny+0.55*nx
					norm := float32(math.Hypot(float64(nx), float64(ny)))
					if norm > 1e-4 {
						nx, ny = nx/norm, ny/norm
					}
				}
				if a.patrolStallTicks >= 95 {
					a.wayIdx = (a.wayIdx + 1) % len(arenaPatrolPoints)
					a.patrolStallTicks = 0
					a.lastProgressPos = pos
				}
				desiredVel = nt3dmath.Vec3{X: nx * speed, Y: ny * speed}
			}
		} else if a.manualTTL > 0 {
			a.manualTTL--
			desiredVel = a.moveDir.Scale(4.4)
			if a.manualTTL == 0 {
				a.moveDir = nt3dmath.Vec3{}
			}
		}

		jump := float32(0)
		if a.wantJump {
			jump = 7.2
			a.wantJump = false
		}
		if err := a.mover.Move(desiredVel, jump, space.TimeStep()); err != nil {
			return err
		}

		// Sync the kinematic 'B3RC' capsule shadow to the explorer's visual pose before World.Step!
		if snap, ok := s.Node(a.avatarNode); ok && a.avatarShadowNode != 0 {
			_ = s.SetTransform(a.avatarShadowNode, snap.Local)
		}

		// Emit a tagged visor rangefinder raycast every 6 ticks so RecPlayer.DrawFrameQueries visualizes it!
		if space.Tick()%6 == 0 {
			qf := box3d.DefaultQueryFilter()
			qf.ID = 1
			qf.Name = "visor-lidar"
			qf.MaskBits = box3d.AllMaskBits &^ avatarShadowCategory
			yaw := float64(a.mover.Yaw())
			eye := a.mover.Position().Add(nt3dmath.Vec3{Z: 1.15})
			ray := nt3dmath.Vec3{X: float32(math.Cos(yaw)) * 4.2, Y: float32(math.Sin(yaw)) * 4.2, Z: -0.35}
			_, _ = space.RaycastClosest(eye, ray, qf)
		}
	}

	if a.isRecording {
		a.recordedTicks++
		if a.recordedTicks >= maxRecordedTicks {
			_ = a.finalizeRecording(space)
		}
	}
	return nil
}

func (a *arenaCtrl) finalizeRecording(space *ntbox3d.Space) error {
	if !a.isRecording {
		return nil
	}
	if err := space.World().StopRecording(); err != nil {
		return err
	}
	a.isRecording = false
	data, err := a.recording.Bytes()
	if err != nil {
		return err
	}
	a.replayBytes = data
	valid, err := box3d.ValidateReplay(data, 2)
	a.replayValid = err == nil && valid
	return nil
}

func (a *arenaCtrl) toggleReplay(scene *nt3d.Scene, space *ntbox3d.Space) (string, error) {
	if a.inReplay {
		a.inReplay = false
		if !a.player.IsZero() && a.player.IsValid() {
			_ = a.player.Destroy()
		}
		a.player = box3d.RecPlayer{}
		if a.replayDrawer != nil {
			_ = a.replayDrawer.SetEnabled(false)
			_ = scene.SetNodeBoundsExcluded(a.replayDrawer.Node(), true)
		}
		_ = scene.SetVisible(a.liveGroup, true)
		return "exited 'B3RC' replay · resumed live 3D arena", nil
	}

	if a.isRecording {
		if err := a.finalizeRecording(space); err != nil {
			return "", err
		}
	}
	if len(a.replayBytes) == 0 {
		return "no recorded 'B3RC' frames yet", nil
	}

	player, err := box3d.NewRecPlayer(a.replayBytes, 1)
	if err != nil {
		return "", err
	}
	_ = player.SetKeyframePolicy(4*1024*1024, 15)
	if err := player.SetDebugShapeCallbacks(ntbox3d.CreateDebugShape, ntbox3d.DestroyDebugShape); err != nil {
		_ = player.Destroy()
		return "", err
	}
	total, err := player.FrameCount()
	if err != nil {
		_ = player.Destroy()
		return "", err
	}
	if total <= 0 {
		_ = player.Destroy()
		return "recording contains 0 step frames", nil
	}

	target := total
	if err := player.SeekFrame(target); err != nil {
		_ = player.Destroy()
		return "", err
	}

	if err := a.replayDrawer.SetEnabled(true); err != nil {
		_ = player.Destroy()
		return "", err
	}
	if err := a.replayDrawer.UpdateReplay(player); err != nil {
		_ = a.replayDrawer.SetEnabled(false)
		_ = player.Destroy()
		return "", err
	}

	a.player = player
	a.inReplay = true
	a.replayTotal = total
	a.replayFrame = target
	_ = scene.SetNodeBoundsExcluded(a.replayDrawer.Node(), false)
	_ = scene.SetVisible(a.liveGroup, false)

	return fmt.Sprintf("'B3RC' replay active (%d KB, 2-worker hash OK=%v) · press [ / ] to scrub %d frames!",
		len(a.replayBytes)/1024, a.replayValid, total), nil
}

func (a *arenaCtrl) scrubReplay(delta int) (string, error) {
	if !a.inReplay || !a.player.IsValid() {
		return "press v first to enter 'B3RC' replay mode", nil
	}
	target := max(1, min(a.replayTotal, a.replayFrame+delta))
	if err := a.player.SeekFrame(target); err != nil {
		return "", err
	}
	a.replayFrame = target
	if err := a.replayDrawer.UpdateReplay(a.player); err != nil {
		return "", err
	}
	qc, _ := a.player.FrameQueryCount()
	return fmt.Sprintf("scrubbed 'B3RC' frame %d/%d (%d segs, %d lidar queries)",
		a.replayFrame, a.replayTotal, a.replayDrawer.SegmentCount(), qc), nil
}

func (a *arenaCtrl) afterFrame(_ *nt3d.Scene, _ *ntbox3d.Space) error { return nil }

func (a *arenaCtrl) cycleReplayDebug() (string, error) {
	if !a.inReplay || a.replayDrawer == nil || !a.player.IsValid() {
		return "", nil
	}
	a.replayDebugMode = (a.replayDebugMode + 1) % 3
	opts := ntbox3d.DefaultDebugOptions()
	opts.DrawShapes = true
	var label string
	switch a.replayDebugMode {
	case 0:
		opts.DrawJoints = true
		opts.DrawJointExtras = true
		opts.DrawContacts = true
		opts.DrawContactNormals = true
		label = "shapes, joints & contacts"
	case 1:
		opts.DrawAABBs = true
		opts.DrawJoints = true
		opts.DrawJointExtras = true
		opts.DrawContacts = true
		label = "shapes, AABBs & joints"
	default:
		opts.DrawJoints = false
		opts.DrawJointExtras = false
		opts.DrawContacts = false
		opts.DrawContactNormals = false
		label = "clean shape wireframes"
	}
	a.replayDrawer.SetOptions(opts)
	if err := a.replayDrawer.UpdateReplay(a.player); err != nil {
		return "", err
	}
	return fmt.Sprintf("'B3RC' replay overlay: %s (%d segs)", label, a.replayDrawer.SegmentCount()), nil
}

func (a *arenaCtrl) handleKey(k string, scene *nt3d.Scene, space *ntbox3d.Space) (bool, string, error) {
	switch k {
	case "v":
		st, err := a.toggleReplay(scene, space)
		return true, st, err
	case "[":
		st, err := a.scrubReplay(-4)
		return true, st, err
	case "]":
		st, err := a.scrubReplay(4)
		return true, st, err
	}

	if a.inReplay {
		switch k {
		case ".":
			st, err := a.scrubReplay(1)
			return true, st, err
		case ",":
			st, err := a.scrubReplay(-1)
			return true, st, err
		case "o":
			st, err := a.cycleReplayDebug()
			return true, st, err
		case "a":
			return true, fmt.Sprintf("'B3RC' replay frame %d/%d · press [ / ] or . to scrub, v to resume live", a.replayFrame, a.replayTotal), nil
		}
		return false, "", nil
	}

	switch k {
	case "w":
		a.patrol = false
		a.moveDir = nt3dmath.Vec3{Y: 1}
		a.manualTTL = 18
		return true, "move north (+Y)", nil
	case "s":
		a.patrol = false
		a.moveDir = nt3dmath.Vec3{Y: -1}
		a.manualTTL = 18
		return true, "move south (-Y)", nil
	case "j":
		a.patrol = false
		a.moveDir = nt3dmath.Vec3{X: -1}
		a.manualTTL = 18
		return true, "move west (-X)", nil
	case "l":
		a.patrol = false
		a.moveDir = nt3dmath.Vec3{X: 1}
		a.manualTTL = 18
		return true, "move east (+X)", nil
	case "space":
		a.wantJump = true
		return true, "character jump!", nil
	case "m":
		a.padDriving = false
		a.patrol = !a.patrol
		if a.patrol {
			a.patrolStallTicks = 0
			return true, "obstacle-course patrol engaged", nil
		}
		a.manualTTL = 0
		a.moveDir = nt3dmath.Vec3{}
		return true, "manual character control (w/s/j/l + space)", nil
	case "c":
		pos := nt3dmath.Vec3{X: 0.4, Y: 3.1, Z: 4.2}
		if a.mover != nil {
			mp := a.mover.Position()
			yaw := float64(a.mover.Yaw())
			pos = nt3dmath.Vec3{
				X: max(-6.5, min(6.5, mp.X+float32(math.Cos(yaw))*1.5)),
				Y: max(-5.0, min(5.0, mp.Y+float32(math.Sin(yaw))*1.5)),
				Z: mp.Z + 2.4,
			}
		}
		err := a.spawnProp(scene, space, pos, a.propSeq%3 == 0)
		return true, fmt.Sprintf("spawned pushable prop #%d", a.propSeq), err
	case "e":
		// Key repeat would otherwise stack shockwaves on props that are already airborne.
		if space.Tick() < a.blastReady {
			return true, "shockwave recharging", nil
		}
		a.blastReady = space.Tick() + blastCooldownTicks
		center := nt3dmath.Vec3{Z: 0.6}
		if a.mover != nil {
			center = a.mover.Position().Add(nt3dmath.Vec3{Z: 0.45})
		}
		// Sized so the 4-8 kg props hop and scatter but stay inside the containment rails;
		// recycleEscapedProps remains as the fallback.
		err := space.Explode(center, 6.5, arenaBlastImpulse)
		return true, "radial shockwave around explorer!", err
	}
	return false, "", nil
}

func (a *arenaCtrl) handlePick(msg nt3dwidget.PickMsg, _ *nt3d.Scene, space *ntbox3d.Space) string {
	if msg.Hit == nil {
		return "no hit"
	}
	if a.inReplay {
		return fmt.Sprintf("replay view · frame %d/%d", a.replayFrame, a.replayTotal)
	}
	if bind, ok := space.BindingForAncestor(msg.Hit.Node); ok && bind.Mode() == ntbox3d.Dynamic {
		mass, _ := bind.Body().Mass()
		pt := ntbox3d.ToBoxPos(msg.Hit.Position)
		_ = bind.Body().ApplyLinearImpulse(box3d.Vec3{Z: mass * 4.5}, pt, true)
		return fmt.Sprintf("launched %s (%.0f kg)", msg.Hit.Name, mass)
	}
	return fmt.Sprintf("picked %s at (%.1f, %.1f, %.1f)", msg.Hit.Name, msg.Hit.Position.X, msg.Hit.Position.Y, msg.Hit.Position.Z)
}

func (a *arenaCtrl) headerLine() string {
	return "character & replay arena · w/s/j/l move · space jump · m patrol · c crate · e blast · v 'B3RC' · [/] scrub · o debug · q"
}

func (a *arenaCtrl) telemetry(_ *ntbox3d.Space) string {
	if a.inReplay {
		return fmt.Sprintf("'B3RC' REPLAY %d/%d · 2-worker hash=%v · [ / ] scrub · v resume live",
			a.replayFrame, a.replayTotal, a.replayValid)
	}
	mode := "manual"
	if a.patrol {
		mode = "patrol"
	}
	grounded := "air"
	planes := 0
	var z float32
	if a.mover != nil {
		if a.mover.Grounded() {
			grounded = "grounded"
		}
		planes = a.mover.ContactPlaneCount()
		z = a.mover.Position().Z
	}
	recLabel := fmt.Sprintf("rec %df", a.recordedTicks)
	if !a.isRecording && len(a.replayBytes) > 0 {
		recLabel = fmt.Sprintf("rec ready (%dKB)", len(a.replayBytes)/1024)
	}
	return fmt.Sprintf("%s · %s (z=%.2fm, %d planes) · %s", mode, grounded, z, planes, recLabel)
}

func (a *arenaCtrl) actionKeys() []key.Binding {
	return []key.Binding{
		bindKey("w", "w", "north"),
		bindKey("s", "s", "south"),
		bindKey("j", "j", "west"),
		bindKey("l", "l", "east"),
		bindKey("space", "space", "jump"),
		bindKey("m", "m", "patrol"),
		bindKey("c", "c", "crate"),
		bindKey("e", "e", "blast"),
		bindKey("v", "v", "replay"),
		bindKey("[", "[", "back"),
		bindKey("]", "]", "fwd"),
	}
}
