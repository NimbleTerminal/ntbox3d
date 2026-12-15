package demo

import (
	"fmt"
	"image/color"
	"math"

	"charm.land/bubbles/v2/key"
	box3d "nimbleterminal.dev/box3d-go"
	"nimbleterminal.dev/nt3d"
	nt3dmath "nimbleterminal.dev/nt3d/math"
	nt3dwater "nimbleterminal.dev/nt3d/water"
	nt3dwidget "nimbleterminal.dev/nt3d/widget"
	"nimbleterminal.dev/ntbox3d"
)

// RunHarbor launches the interactive 3D Wave Harbor rigid-body buoyancy demo.
func RunHarbor() {
	runDemo(&harborCtrl{autopilot: true, throttle: 0.65})
}

type seaPreset struct {
	name      string
	windSpeed float32
	waves     []nt3dwater.GerstnerWave
}

var seaPresets = []seaPreset{
	{
		name:      "Harbor Chop",
		windSpeed: 4.8,
		waves: []nt3dwater.GerstnerWave{
			{Direction: nt3dmath.Vec3{X: 1.0, Y: 0.35}, Wavelength: 5.4, Amplitude: 0.22},
			{Direction: nt3dmath.Vec3{X: -0.35, Y: 1.0}, Wavelength: 3.1, Amplitude: 0.11, Phase: 1.1},
			{Direction: nt3dmath.Vec3{X: 0.7, Y: -0.9}, Wavelength: 1.6, Amplitude: 0.045, Phase: 2.4},
		},
	},
	{
		name:      "Calm Swell",
		windSpeed: 1.8,
		waves: []nt3dwater.GerstnerWave{
			{Direction: nt3dmath.Vec3{X: 1.0, Y: 0.2}, Wavelength: 7.5, Amplitude: 0.11},
			{Direction: nt3dmath.Vec3{X: 0.2, Y: 1.0}, Wavelength: 4.0, Amplitude: 0.05, Phase: 0.8},
		},
	},
	{
		name:      "Storm Surge",
		windSpeed: 10.5,
		waves: []nt3dwater.GerstnerWave{
			{Direction: nt3dmath.Vec3{X: 1.0, Y: 0.25}, Wavelength: 6.2, Amplitude: 0.36},
			{Direction: nt3dmath.Vec3{X: -0.4, Y: 1.0}, Wavelength: 3.4, Amplitude: 0.19, Phase: 1.4},
			{Direction: nt3dmath.Vec3{X: 0.8, Y: -0.7}, Wavelength: 1.8, Amplitude: 0.08, Phase: 2.1},
		},
	},
}

type floatingCrate struct {
	node  nt3d.NodeID
	bind  *ntbox3d.Binding
	shape box3d.Shape
}

type harborCtrl struct {
	seaIdx    int
	surface   *nt3dwater.WaveSurface
	waveTiles []*nt3dwater.WaveTile
	waveNodes []nt3d.NodeID

	basinNode   nt3d.NodeID
	craftNode   nt3d.NodeID
	craftBind   *ntbox3d.Binding
	autopilot   bool
	padDriving  bool
	padAim      nt3dmath.Vec3
	padStickMag float32
	padTrig     float32
	throttle    float32
	rudder      float32
	pathU       float64 // figure-8 course parameter nearest the craft
	pathValid   bool    // false until pathU is (re)acquired after setup or manual helming

	crates   []floatingCrate
	crateSeq int
	rng      uint32
}

func (c *harborCtrl) name() string { return "harbor" }

func (c *harborCtrl) defaultCamera() nt3d.Camera {
	cam := nt3d.DefaultCamera()
	cam.Projection = nt3d.Perspective
	cam.Elevation = 28
	cam.Azimuth = 38
	cam.Distance = 13.5
	cam.Target = nt3dmath.Vec3{X: 0.4, Y: 0, Z: 0.3}
	return cam
}

func (c *harborCtrl) background() color.RGBA {
	return color.RGBA{R: 18, G: 30, B: 38, A: 255}
}

func (c *harborCtrl) prewarmSteps() int { return 95 }

func (c *harborCtrl) nextRand() float32 {
	c.rng = c.rng*1664525 + 1013904223
	return float32(c.rng&0xFFFF) / 65535.0
}

func (c *harborCtrl) close() {
	c.waveTiles = nil
	c.waveNodes = nil
	c.crates = nil
	c.craftBind = nil
}

func shoreHeightSampler(x, y float32) float32 {
	// West shoreline rises smoothly from X = -4.2 (underwater seabed) up to +1.8 m dunes at X = -11.
	t := float64((-4.2 - x) / 6.8)
	var base float64
	if t <= 0 {
		base = -1.35
	} else {
		if t > 1.2 {
			t = 1.2
		}
		base = -1.35 + 3.05*(t*t*(3-1.4*t))/1.6
	}
	ripple := 0.14 * math.Sin(float64(y)*0.65) * math.Cos(float64(x)*0.5)
	return float32(base + ripple)
}

func (c *harborCtrl) setup(scene *nt3d.Scene) (*ntbox3d.Space, error) {
	c.rng = 0xC0FFEE11
	c.crateSeq = 0
	c.pathValid = false
	c.padDriving = false
	c.padAim = nt3dmath.Vec3{}
	c.padStickMag = 0
	c.padTrig = 0

	cfg := ntbox3d.DefaultConfig()
	cfg.SubSteps = 4
	space, err := ntbox3d.NewSpace(scene, cfg)
	if err != nil {
		return nil, err
	}

	surf, err := nt3dwater.NewWaveSurface(seaPresets[c.seaIdx].waves, 9.81)
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	c.surface = surf
	space.SetWaterSurface(surf)

	// 1. Sloped sandy west shore (nt3d.Heightfield + Space.BindHeightField).
	shoreSpec := nt3d.Heightfield{
		NX:      36,
		NY:      44,
		MinX:    -11.0,
		MaxX:    -3.2,
		MinY:    -11.0,
		MaxY:    11.0,
		Sampler: shoreHeightSampler,
		Color:   color.RGBA{R: 214, G: 192, B: 142, A: 255},
		Material: &nt3d.Material{
			Phong: nt3d.PhongStyle{Specular: 0.12, Shininess: 12},
		},
	}
	shoreGeom, err := nt3d.BuildHeightfield(shoreSpec)
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	shoreNode, err := scene.SetGeometry("sandy-shore", shoreGeom)
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	shoreDef := box3d.DefaultShapeDef()
	shoreDef.Friction = 0.75
	if _, _, err := space.BindHeightField(shoreNode, shoreDef, shoreSpec); err != nil {
		_ = space.Close()
		return nil, err
	}

	// 2. Wooden east harbor pier & pilings + red beacon tower.
	pierMat := &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.2, Shininess: 18}}
	pierGeom, err := nt3d.BuildCuboid(nt3d.Cuboid{
		Size:     nt3dmath.Vec3{X: 2.2, Y: 11.0, Z: 0.45},
		Color:    color.RGBA{R: 138, G: 98, B: 64, A: 255},
		Material: pierMat,
	})
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	pierNode, err := scene.SetGeometry("timber-pier", pierGeom)
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	if err := scene.SetTransform(pierNode, nt3dmath.Translation(nt3dmath.Vec3{X: 6.4, Y: 0, Z: 0.55})); err != nil {
		_ = space.Close()
		return nil, err
	}
	// Thick submerged collision bumper under the pier deck so boats bounce cleanly off X = 5.3.
	pierWallDef := box3d.DefaultShapeDef()
	pierWallDef.Friction = 0.45
	pierWallDef.Restitution = 0.35
	pierBind, err := space.Bind(pierNode, ntbox3d.Static)
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	_, err = pierBind.Body().CreateBoxShape(pierWallDef, box3d.Box{
		Center:      box3d.Vec3{Z: -0.65},
		HalfExtents: box3d.Vec3{X: 1.1, Y: 5.5, Z: 1.45},
		Rotation:    box3d.IdentityQuat(),
	})
	if err != nil {
		_ = space.Close()
		return nil, err
	}

	pilingGeom, err := nt3d.BuildCylinder(nt3d.Cylinder{
		BottomRadius: 0.18,
		TopRadius:    0.18,
		Height:       2.6,
		Segments:     14,
		Color:        color.RGBA{R: 92, G: 66, B: 44, A: 255},
		Material:     pierMat,
	})
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	for i, py := range []float32{-4.6, -1.5, 1.5, 4.6} {
		for j, px := range []float32{5.45, 7.25} {
			pNode, err := scene.SetGeometry(fmt.Sprintf("piling-%d-%d", i, j), pilingGeom)
			if err != nil {
				_ = space.Close()
				return nil, err
			}
			_ = scene.SetTransform(pNode, nt3dmath.Translation(nt3dmath.Vec3{X: px, Y: py, Z: -0.1}))
		}
	}

	beaconGeom, err := nt3d.BuildCylinder(nt3d.Cylinder{
		BottomRadius: 0.32,
		TopRadius:    0.18,
		Height:       1.8,
		Segments:     16,
		Color:        color.RGBA{R: 218, G: 72, B: 56, A: 255},
		Material:     &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.45, Shininess: 32}},
	})
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	beaconNode, err := scene.SetGeometry("harbor-beacon", beaconGeom)
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	_ = scene.SetTransform(beaconNode, nt3dmath.Translation(nt3dmath.Vec3{X: 5.9, Y: 4.7, Z: 1.65}))

	// Invisible north/south/east harbor boundary bumpers so crates stay inside the 22x22 m basin.
	basinNode, err := scene.Add(nt3d.Root, "harbor-bounds")
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	basinBind, err := space.Bind(basinNode, ntbox3d.Static)
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	c.basinNode = basinNode
	boundsBoxes := []box3d.Box{
		{Center: box3d.Vec3{X: 0, Y: 10.6, Z: 1.0}, HalfExtents: box3d.Vec3{X: 12, Y: 0.5, Z: 4}, Rotation: box3d.IdentityQuat()},
		{Center: box3d.Vec3{X: 0, Y: -10.6, Z: 1.0}, HalfExtents: box3d.Vec3{X: 12, Y: 0.5, Z: 4}, Rotation: box3d.IdentityQuat()},
		{Center: box3d.Vec3{X: 9.8, Y: 0, Z: 1.0}, HalfExtents: box3d.Vec3{X: 0.5, Y: 12, Z: 4}, Rotation: box3d.IdentityQuat()},
	}
	for _, bb := range boundsBoxes {
		if _, err := basinBind.Body().CreateBoxShape(pierWallDef, bb); err != nil {
			_ = space.Close()
			return nil, err
		}
	}

	// 3. Tiled animated Gerstner wave mesh.
	waterMat := &nt3d.Material{
		Phong: nt3d.PhongStyle{Specular: 0.88, Shininess: 72},
	}
	tiles, err := nt3dwater.BuildWaveTiles(nt3dwater.WaveGrid{
		NX:        56,
		NY:        56,
		TileCells: 28,
		MinX:      -11.0,
		MaxX:      11.0,
		MinY:      -11.0,
		MaxY:      11.0,
		Color:     color.RGBA{R: 34, G: 132, B: 158, A: 255},
		Material:  waterMat,
	})
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	c.waveTiles = tiles
	c.waveNodes = make([]nt3d.NodeID, len(tiles))
	for i, tile := range tiles {
		id, err := scene.SetGeometry(fmt.Sprintf("wave-tile-%d", i), tile.Geometry)
		if err != nil {
			_ = space.Close()
			return nil, err
		}
		c.waveNodes[i] = id
	}

	// 4. Buoyant rigid-body watercraft with child deck & mast hierarchy.
	if err := c.buildWatercraft(scene, space); err != nil {
		_ = space.Close()
		return nil, err
	}

	// 5. Two floating channel buoys + initial floating cargo crates.
	if err := c.spawnChannelBuoy(scene, space, "green-buoy", -1.6, 3.8, color.RGBA{R: 66, G: 196, B: 118, A: 255}); err != nil {
		_ = space.Close()
		return nil, err
	}
	if err := c.spawnChannelBuoy(scene, space, "red-buoy", 3.45, -3.85, color.RGBA{R: 228, G: 84, B: 68, A: 255}); err != nil {
		_ = space.Close()
		return nil, err
	}
	for range 5 {
		if err := c.spawnFloatingCrate(scene, space, false); err != nil {
			_ = space.Close()
			return nil, err
		}
	}

	return space, nil
}

func (c *harborCtrl) buildWatercraft(scene *nt3d.Scene, space *ntbox3d.Space) error {
	hullGeom, err := nt3d.BuildCuboid(nt3d.Cuboid{
		Size:     nt3dmath.Vec3{X: 1.9, Y: 0.88, Z: 0.30},
		Color:    color.RGBA{R: 242, G: 138, B: 46, A: 255},
		Material: &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.38, Shininess: 32}},
	})
	if err != nil {
		return err
	}
	craftNode, err := scene.SetGeometry("patrol-craft", hullGeom)
	if err != nil {
		return err
	}
	cleanCraft := true
	defer func() {
		if cleanCraft {
			_ = space.Unbind(craftNode)
			_ = scene.Remove(craftNode)
		}
	}()
	_ = scene.SetTransform(craftNode, nt3dmath.Translation(nt3dmath.Vec3{X: 0.2, Y: -2.2, Z: 0.22}))

	// Hierarchical cabin & bow mast reparented under patrol-craft.
	cabinGeom := nt3d.Geometry{
		Boxes: []nt3d.Box{
			{Min: nt3dmath.Vec3{X: -0.55, Y: -0.28, Z: 0.15}, Size: nt3dmath.Vec3{X: 0.90, Y: 0.56, Z: 0.22}, Color: color.RGBA{R: 244, G: 238, B: 218, A: 255}},
			{Min: nt3dmath.Vec3{X: 0.52, Y: -0.08, Z: 0.15}, Size: nt3dmath.Vec3{X: 0.18, Y: 0.16, Z: 0.36}, Color: color.RGBA{R: 214, G: 62, B: 46, A: 255}},
			{Min: nt3dmath.Vec3{X: -0.92, Y: -0.20, Z: 0.04}, Size: nt3dmath.Vec3{X: 0.22, Y: 0.40, Z: 0.20}, Color: color.RGBA{R: 58, G: 72, B: 82, A: 255}},
		},
	}
	cabinNode, err := scene.SetGeometry("patrol-craft-cabin", cabinGeom)
	if err != nil {
		return err
	}
	if err := scene.Reparent(cabinNode, craftNode); err != nil {
		_ = scene.Remove(cabinNode)
		return err
	}

	bdef := box3d.DefaultBodyDef()
	bdef.LinearDamping = 0.25
	bdef.AngularDamping = 0.9
	craftBind, err := space.BindWithDef(craftNode, ntbox3d.Dynamic, bdef)
	if err != nil {
		return err
	}
	sdef := box3d.DefaultShapeDef()
	// ~105 kg displacement hull (floats nicely with 4 probes totaling ~0.26 m^3 volume).
	sdef.Density = float32(105.0 / (1.9 * 0.88 * 0.30))
	sdef.Friction = 0.35
	sdef.Restitution = 0.30
	if _, err := craftBind.Body().CreateBoxShape(sdef, box3d.NewBox(0.95, 0.44, 0.15)); err != nil {
		return err
	}

	probeVol := float32(0.068)
	buoyHull, err := nt3dwater.NewBuoyantHull(nt3dwater.BuoyantHullConfig{
		Density:            1025,
		Gravity:            9.81,
		DragArea:           nt3dmath.Vec3{X: 0.12, Y: 0.45, Z: 1.35},
		DragCoefficient:    nt3dmath.Vec3{X: 0.45, Y: 1.30, Z: 1.25},
		LinearDrag:         nt3dmath.Vec3{X: 24, Y: 160, Z: 2800},
		PlaningCoefficient: 0.38,
		PlaningSpeed:       2.2,
		Points: []nt3dwater.BuoyancyPoint{
			{Position: nt3dmath.Vec3{X: 0.72, Y: 0.32, Z: -0.04}, Volume: probeVol, Height: 0.30, PlaningArea: 0.24},
			{Position: nt3dmath.Vec3{X: 0.72, Y: -0.32, Z: -0.04}, Volume: probeVol, Height: 0.30, PlaningArea: 0.24},
			{Position: nt3dmath.Vec3{X: -0.72, Y: 0.32, Z: -0.04}, Volume: probeVol, Height: 0.30, PlaningArea: 0.24},
			{Position: nt3dmath.Vec3{X: -0.72, Y: -0.32, Z: -0.04}, Volume: probeVol, Height: 0.30, PlaningArea: 0.24},
		},
	})
	if err != nil {
		return err
	}
	if err := craftBind.AttachBuoyantHull(buoyHull, nil); err != nil {
		return err
	}

	c.craftNode = craftNode
	c.craftBind = craftBind
	cleanCraft = false
	return nil
}

func (c *harborCtrl) spawnChannelBuoy(scene *nt3d.Scene, space *ntbox3d.Space, name string, x, y float32, col color.RGBA) error {
	geom, err := nt3d.BuildCylinder(nt3d.Cylinder{
		BottomRadius: 0.32,
		TopRadius:    0.20,
		Height:       0.95,
		Segments:     16,
		Color:        col,
		Material:     &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.45, Shininess: 36}},
	})
	if err != nil {
		return err
	}
	node, err := scene.SetGeometry(name, geom)
	if err != nil {
		return err
	}
	cleanBuoy := true
	defer func() {
		if cleanBuoy {
			_ = space.Unbind(node)
			_ = scene.Remove(node)
		}
	}()
	_ = scene.SetTransform(node, nt3dmath.Translation(nt3dmath.Vec3{X: x, Y: y, Z: 0.25}))

	bdef := box3d.DefaultBodyDef()
	bdef.LinearDamping = 0.6
	bdef.AngularDamping = 1.4
	bind, err := space.BindWithDef(node, ntbox3d.Dynamic, bdef)
	if err != nil {
		return err
	}
	sdef := box3d.DefaultShapeDef()
	sdef.Density = 240
	sdef.Restitution = 0.45
	if _, err := bind.Body().CreateCapsuleShape(sdef, box3d.NewCapsuleZ(0.22, 0.28)); err != nil {
		return err
	}

	// Bottom-weighted probe keeps the channel buoy self-righting in heavy waves.
	bh, err := nt3dwater.NewBuoyantHull(nt3dwater.BuoyantHullConfig{
		Density:         1025,
		Gravity:         9.81,
		DragArea:        nt3dmath.Vec3{X: 0.25, Y: 0.25, Z: 0.30},
		DragCoefficient: nt3dmath.Vec3{X: 0.9, Y: 0.9, Z: 1.1},
		LinearDrag:      nt3dmath.Vec3{X: 65, Y: 65, Z: 900},
		Points: []nt3dwater.BuoyancyPoint{
			{Position: nt3dmath.Vec3{X: 0.16, Y: 0, Z: -0.18}, Volume: 0.032, Height: 0.45},
			{Position: nt3dmath.Vec3{X: -0.16, Y: 0, Z: -0.18}, Volume: 0.032, Height: 0.45},
			{Position: nt3dmath.Vec3{X: 0, Y: 0.16, Z: -0.18}, Volume: 0.032, Height: 0.45},
			{Position: nt3dmath.Vec3{X: 0, Y: -0.16, Z: -0.18}, Volume: 0.032, Height: 0.45},
		},
	})
	if err != nil {
		return err
	}
	if err := bind.AttachBuoyantHull(bh, nil); err != nil {
		return err
	}
	// Moor the channel buoy to the harbor seabed with a spring DistanceJoint so storm swells
	// heave and tilt the buoy without sweeping it out of the shipping lane.
	_, err = space.ConnectDistance(
		c.basinNode,
		node,
		nt3dmath.Vec3{X: x, Y: y, Z: -1.65},
		nt3dmath.Vec3{X: x, Y: y, Z: -0.15},
		func(def *box3d.DistanceJointDef) {
			def.EnableSpring = true
			def.Hertz = 0.85
			def.DampingRatio = 0.40
			def.EnableLimit = true
			def.MinLength = 0.8
			def.MaxLength = 2.4
		},
	)
	if err != nil {
		return err
	}
	cleanBuoy = false
	return nil
}

var crateColors = []color.RGBA{
	{R: 230, G: 184, B: 88, A: 255},
	{R: 98, G: 188, B: 228, A: 255},
	{R: 224, G: 112, B: 132, A: 255},
	{R: 152, G: 214, B: 132, A: 255},
}

func (c *harborCtrl) spawnFloatingCrate(scene *nt3d.Scene, space *ntbox3d.Space, airDrop bool) error {
	const maxCrates = 16
	if len(c.crates) >= maxCrates {
		old := c.crates[0]
		_ = space.Unbind(old.node)
		_ = scene.Remove(old.node)
		copy(c.crates, c.crates[1:])
		c.crates = c.crates[:len(c.crates)-1]
	}

	c.crateSeq++
	side := float32(0.58 + 0.18*c.nextRand())
	col := crateColors[c.crateSeq%len(crateColors)]
	geom, err := nt3d.BuildCuboid(nt3d.Cuboid{
		Size:     nt3dmath.Vec3{X: side, Y: side, Z: side},
		Color:    col,
		Material: &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.25, Shininess: 22}},
	})
	if err != nil {
		return err
	}
	node, err := scene.SetGeometry(fmt.Sprintf("cargo-crate-%d", c.crateSeq), geom)
	if err != nil {
		return err
	}
	cleanCrate := true
	defer func() {
		if cleanCrate {
			_ = space.Unbind(node)
			_ = scene.Remove(node)
		}
	}()
	x := -1.8 + 5.2*c.nextRand()
	y := -4.4 + 8.8*c.nextRand()
	z := float32(0.30)
	if airDrop {
		z = 3.4
	}
	_ = scene.SetTransform(node, nt3dmath.Translation(nt3dmath.Vec3{X: x, Y: y, Z: z}))

	bdef := box3d.DefaultBodyDef()
	bdef.LinearDamping = 0.35
	bdef.AngularDamping = 0.85
	bind, err := space.BindWithDef(node, ntbox3d.Dynamic, bdef)
	if err != nil {
		return err
	}
	sdef := box3d.DefaultShapeDef()
	sdef.Density = 420 // < 1025 kg/m^3 seawater so crates float ~45% submerged!
	sdef.Friction = 0.55
	sdef.Restitution = 0.25
	h := 0.5 * side
	shape, err := bind.Body().CreateBoxShape(sdef, box3d.NewBox(h, h, h))
	if err != nil {
		return err
	}

	vol := side * side * side / 4.0
	o := 0.55 * h
	bh, err := nt3dwater.NewBuoyantHull(nt3dwater.BuoyantHullConfig{
		Density:         1025,
		Gravity:         9.81,
		DragArea:        nt3dmath.Vec3{X: side * side, Y: side * side, Z: side * side},
		DragCoefficient: nt3dmath.Vec3{X: 1.05, Y: 1.05, Z: 1.15},
		LinearDrag:      nt3dmath.Vec3{X: 45, Y: 45, Z: 620},
		Points: []nt3dwater.BuoyancyPoint{
			{Position: nt3dmath.Vec3{X: o, Y: o, Z: 0}, Volume: vol, Height: side},
			{Position: nt3dmath.Vec3{X: o, Y: -o, Z: 0}, Volume: vol, Height: side},
			{Position: nt3dmath.Vec3{X: -o, Y: o, Z: 0}, Volume: vol, Height: side},
			{Position: nt3dmath.Vec3{X: -o, Y: -o, Z: 0}, Volume: vol, Height: side},
		},
	})
	if err != nil {
		return err
	}
	if err := bind.AttachBuoyantHull(bh, nil); err != nil {
		return err
	}

	c.crates = append(c.crates, floatingCrate{node: node, bind: bind, shape: shape})
	cleanCrate = false
	return nil
}

// Figure-8 patrol course inside the open harbor basin: a lemniscate of Gerono with its lobes
// to the north and south of (0.9, 0), spanning X in [-0.35, 2.15], Y in [-3.6, 3.6] and passing
// between the two channel buoys. Its tightest bends have a radius of about 0.89 m, which the
// craft can hold; the pointed lobes of a 1:2 Lissajous curve it cannot. The autopilot keeps the
// craft within harborPatrolMargin of that box in every sea state (TestHarborDemo checks it
// over 300 s per sea state), clear of the west shallows and the east pier.
const (
	harborPatrolCenterX = 0.9
	harborPatrolAmpX    = 1.25
	harborPatrolAmpY    = 3.6
	harborPatrolMargin  = 1.0
)

// harborPatrolPoint returns the course position and its derivative at curve parameter u.
func harborPatrolPoint(u float64) (x, y, dx, dy float64) {
	return harborPatrolCenterX + harborPatrolAmpX*math.Sin(2*u), harborPatrolAmpY * math.Sin(u),
		2 * harborPatrolAmpX * math.Cos(2*u), harborPatrolAmpY * math.Cos(u)
}

// acquirePatrolParam finds the course parameter nearest (px, py). With pathValid it searches
// only around the previous parameter, so the craft never hops branches where the figure-8
// crosses itself; otherwise it searches the whole curve, preferring the branch that runs
// along the craft's heading.
func (c *harborCtrl) acquirePatrolParam(px, py float64, fwd box3d.Vec3) {
	lo, hi, n := 0.0, 2*math.Pi, 256
	if c.pathValid {
		lo, hi, n = c.pathU-0.15, c.pathU+0.45, 48
	}
	best, bestU := math.Inf(1), c.pathU
	for i := range n + 1 {
		u := lo + (hi-lo)*float64(i)/float64(n)
		x, y, dx, dy := harborPatrolPoint(u)
		score := math.Hypot(x-px, y-py)
		if !c.pathValid {
			if dl := math.Hypot(dx, dy); dl > 1e-6 {
				score -= 0.75 * (float64(fwd.X)*dx + float64(fwd.Y)*dy) / dl
			}
		}
		if score < best {
			best, bestU = score, u
		}
	}
	c.pathU = math.Mod(bestU+2*math.Pi, 2*math.Pi)
	c.pathValid = true
}

// autopilotCommand steers toward a look-ahead point on the figure-8 from the craft's nearest
// course parameter. Chasing a point that moves on a clock instead lets the craft fall behind
// and cut across or swing wide of the loops.
func (c *harborCtrl) autopilotCommand(xf box3d.Transform, fwd box3d.Vec3, fwdSpeed, yawRate float32) (rudder, throttle float32) {
	px, py := float64(xf.P.X), float64(xf.P.Y)
	c.acquirePatrolParam(px, py, fwd)

	// Walk ahead along the curve: the pursuit point sits ~1.5 m of arc length ahead, and the
	// sharpest bend within ~2.5 m sets the speed the craft may carry into it.
	u := c.pathU
	var arc, maxCurv float64
	tx, ty, _, _ := harborPatrolPoint(u)
	aimed := false
	for range 64 {
		x, y, dx, dy := harborPatrolPoint(u)
		speed := math.Hypot(dx, dy)
		if !aimed && arc >= 1.5 {
			tx, ty, aimed = x, y, true
		}
		if arc >= 2.5 {
			if !aimed {
				tx, ty = x, y
			}
			break
		}
		ddx := -4 * harborPatrolAmpX * math.Sin(2*u)
		ddy := -harborPatrolAmpY * math.Sin(u)
		if speed > 1e-6 {
			maxCurv = math.Max(maxCurv, math.Abs(dx*ddy-dy*ddx)/(speed*speed*speed))
		}
		u += 0.02
		arc += 0.02 * speed
	}

	dx, dy := float32(tx-px), float32(ty-py)
	dist := float32(math.Hypot(float64(dx), float64(dy)))
	if dist < 0.1 {
		return 0, 0.15
	}
	nx, ny := dx/dist, dy/dist
	crossZ := fwd.X*ny - fwd.Y*nx
	dotXY := fwd.X*nx + fwd.Y*ny
	if dotXY < 0 {
		// Pointing away from the course ahead: come about at low power.
		if crossZ >= 0 {
			return 1.0, 0.20
		}
		return -1.0, 0.20
	}
	rudder = max(-1, min(1, crossZ*3.0-yawRate*0.45))

	// Carry no more speed into a bend than its radius allows (v² · curvature <= lateral grip),
	// braking with reverse thrust if need be: the hull slides wide when it turns too fast.
	targetSpeed := float32(2.0)
	if maxCurv > 1e-6 {
		targetSpeed = min(targetSpeed, float32(math.Sqrt(1.0/maxCurv)))
	}
	targetSpeed *= dotXY
	throttle = max(-0.25, min(0.60, 0.12*targetSpeed+0.5*(targetSpeed-fwdSpeed)))
	return rudder, throttle
}

func (c *harborCtrl) beforeStep(space *ntbox3d.Space) error {
	if c.craftBind == nil || !c.craftBind.IsValid() {
		return nil
	}
	body := c.craftBind.Body()
	xf, err := body.Transform()
	if err != nil {
		return nil
	}
	fwd := xf.Q.RotateVector(box3d.Vec3{X: 1})
	up := xf.Q.RotateVector(box3d.Vec3{Z: 1})
	linVel, _ := body.LinearVelocity()
	angVel, _ := body.AngularVelocity()
	var fwdSpeed float32
	if fh := float32(math.Hypot(float64(fwd.X), float64(fwd.Y))); fh > 1e-4 {
		fwdSpeed = (linVel.X*fwd.X + linVel.Y*fwd.Y) / fh
	}

	if c.autopilot {
		c.rudder, c.throttle = c.autopilotCommand(xf, fwd, fwdSpeed, angVel.Z)
	} else if c.padDriving {
		c.rudder, c.throttle = c.padDriveCommand(fwd, angVel.Z)
	} else {
		c.rudder *= 0.96
		if math.Abs(float64(c.rudder)) < 0.01 {
			c.rudder = 0
		}
	}

	loads := c.craftBind.LastWaterForces()
	// Self-righting ballasted patrol-boat keel torque (up × +Z_world) so heavy Storm Surge
	// swells roll the boat dynamically without leaving it floating inverted.
	if (loads.WetPoints > 0 || float32(xf.P.Z) < 1.4) && up.Z < 0.96 {
		keel := box3d.Vec3{
			X: up.Y*340.0 - angVel.X*42.0,
			Y: -up.X*340.0 - angVel.Y*42.0,
		}
		if up.Z < -0.85 && math.Hypot(float64(up.X), float64(up.Y)) < 0.25 {
			keel = keel.Add(fwd.Scale(260.0))
		}
		_ = body.ApplyTorque(keel, true)
	}
	// Jet propulsion only bites when at least one hull probe is in the water (or mild residual when planing).
	wetFactor := float32(loads.WetPoints) / 4.0
	if wetFactor < 0.15 {
		wetFactor = 0.15
	}

	if math.Abs(float64(c.throttle)) > 0.02 {
		thrust := fwd.Scale(c.throttle * 640.0 * wetFactor)
		thrust.Z = 0
		_ = body.ApplyForceToCenter(thrust, true)
	}
	if math.Abs(float64(c.rudder)) > 0.01 {
		_ = body.ApplyTorque(box3d.Vec3{Z: c.rudder * 210.0 * wetFactor}, true)
	}

	// Apply sea-state wind gusts across exposed floating cargo crates via Shape.ApplyWind.
	windBase := seaPresets[c.seaIdx].windSpeed
	if windBase > 0 {
		t := space.Time()
		gust := windBase * float32(0.75+0.35*math.Sin(0.7*t))
		wind := box3d.Vec3{
			X: gust * float32(math.Cos(0.22*t)),
			Y: gust * float32(0.45*math.Sin(0.31*t)+0.25),
		}
		for _, cr := range c.crates {
			if cr.bind != nil && cr.bind.IsValid() {
				cxf := cr.bind.CurrentTransform()
				if math.Abs(float64(cxf.P.X)) > 11.5 || math.Abs(float64(cxf.P.Y)) > 11.5 || float64(cxf.P.Z) < -4.0 || float64(cxf.P.Z) > 16.0 {
					_ = cr.bind.Teleport(box3d.Transform{
						P: ntbox3d.ToBoxPos(nt3dmath.Vec3{X: -1.5 + 4.5*c.nextRand(), Y: -3.5 + 7.0*c.nextRand(), Z: 1.4}),
						Q: box3d.IdentityQuat(),
					})
					_ = cr.bind.Body().SetLinearVelocity(box3d.Vec3{})
					_ = cr.bind.Body().SetAngularVelocity(box3d.Vec3{})
				}
			}
			if cr.shape.IsValid() {
				_ = cr.shape.ApplyWind(wind, 0.55, 0.10, 25.0, false)
			}
		}
	}
	return nil
}

func (c *harborCtrl) afterFrame(scene *nt3d.Scene, space *ntbox3d.Space) error {
	if c.surface == nil {
		return nil
	}
	t := space.Time()
	for i, tile := range c.waveTiles {
		if err := tile.Update(c.surface, t); err != nil {
			return err
		}
		if err := tile.Apply(scene, c.waveNodes[i]); err != nil {
			return err
		}
	}
	return nil
}

func (c *harborCtrl) leaveAutopilot(forSteer bool) {
	if !c.autopilot {
		return
	}
	c.autopilot = false
	if c.throttle < 0 {
		c.throttle = 0
	}
	if forSteer && c.throttle < 0.35 {
		c.throttle = 0.35
	}
}

func stepHarborThrottle(cur, delta float32) float32 {
	next := max(-0.50, min(1.0, cur+delta))
	if (cur > 0 && next < 0.05) || (cur < 0 && next > -0.05) || math.Abs(float64(next)) < 0.05 {
		return 0
	}
	return next
}

func (c *harborCtrl) handleKey(k string, scene *nt3d.Scene, space *ntbox3d.Space) (bool, string, error) {
	switch k {
	case "w":
		c.padDriving = false
		c.leaveAutopilot(false)
		c.throttle = stepHarborThrottle(c.throttle, 0.20)
		return true, fmt.Sprintf("manual throttle %+.0f%%", c.throttle*100), nil
	case "s":
		c.padDriving = false
		c.leaveAutopilot(false)
		c.throttle = stepHarborThrottle(c.throttle, -0.20)
		return true, fmt.Sprintf("manual throttle %+.0f%%", c.throttle*100), nil
	case "j":
		c.padDriving = false
		c.leaveAutopilot(true)
		c.rudder = min(1.0, c.rudder+0.42)
		return true, "steer port (left)", nil
	case "l":
		c.padDriving = false
		c.leaveAutopilot(true)
		c.rudder = max(-1.0, c.rudder-0.42)
		return true, "steer starboard (right)", nil
	case "k":
		c.padDriving = false
		c.leaveAutopilot(true)
		c.rudder = 0
		return true, "rudder centered", nil
	case "space":
		c.padDriving = false
		if c.autopilot {
			c.leaveAutopilot(false)
			return true, "manual helm control", nil
		}
		c.autopilot = true
		c.pathValid = false // re-acquire the nearest stretch of the course
		return true, "harbor figure-8 autopilot engaged", nil
	case "b":
		if c.craftBind != nil && c.craftBind.IsValid() {
			body := c.craftBind.Body()
			rot, _ := body.Rotation()
			fwd := rot.RotateVector(box3d.Vec3{X: 1})
			imp := box3d.Vec3{X: fwd.X * 360, Y: fwd.Y * 360, Z: 250}
			_ = body.ApplyLinearImpulseToCenter(imp, true)
			return true, "wave-jump boost!", nil
		}
		return true, "", nil
	case "n":
		err := c.spawnFloatingCrate(scene, space, true)
		return true, fmt.Sprintf("air-dropped cargo crate #%d", c.crateSeq), err
	case "u":
		c.seaIdx = (c.seaIdx + 1) % len(seaPresets)
		surf, err := nt3dwater.NewWaveSurface(seaPresets[c.seaIdx].waves, 9.81)
		if err != nil {
			return true, "", err
		}
		c.surface = surf
		space.SetWaterSurface(surf)
		if c.craftBind != nil && c.craftBind.IsValid() {
			_ = c.craftBind.Body().SetAwake(true)
		}
		for _, cr := range c.crates {
			if cr.bind.IsValid() {
				_ = cr.bind.Body().SetAwake(true)
			}
		}
		return true, "sea state: " + seaPresets[c.seaIdx].name, nil
	}
	return false, "", nil
}

func (c *harborCtrl) handlePick(msg nt3dwidget.PickMsg, _ *nt3d.Scene, space *ntbox3d.Space) string {
	if msg.Hit == nil {
		return "picked open water"
	}
	if bind, ok := space.BindingForAncestor(msg.Hit.Node); ok && bind.Mode() == ntbox3d.Dynamic {
		mass, _ := bind.Body().Mass()
		_ = bind.Body().ApplyLinearImpulseToCenter(box3d.Vec3{Z: mass * 2.4}, true)
		loads := bind.LastWaterForces()
		return fmt.Sprintf("splashed %s (%.0f kg, %d wet probes)", msg.Hit.Name, mass, loads.WetPoints)
	}
	return fmt.Sprintf("picked %s at (%.1f, %.1f, %.1f)", msg.Hit.Name, msg.Hit.Position.X, msg.Hit.Position.Y, msg.Hit.Position.Z)
}

func (c *harborCtrl) headerLine() string {
	return "wave harbor · w/s throttle · j/k/l steer · space auto · b boost · n crate · u waves · o debug · a pause · 1/2/3 · q quit"
}

func (c *harborCtrl) telemetry(_ *ntbox3d.Space) string {
	mode := "manual"
	if c.autopilot {
		mode = "auto"
	}
	var speed float64
	var wet int
	var buoyZ float32
	if c.craftBind != nil && c.craftBind.IsValid() {
		v, _ := c.craftBind.Body().LinearVelocity()
		speed = math.Sqrt(float64(v.X*v.X + v.Y*v.Y + v.Z*v.Z))
		loads := c.craftBind.LastWaterForces()
		wet = loads.WetPoints
		buoyZ = loads.Buoyancy.Z
	}
	return fmt.Sprintf("%s · %s · %4.1f m/s · %d/4 wet · %5.0f N buoy · %d crates",
		seaPresets[c.seaIdx].name, mode, speed, wet, buoyZ, len(c.crates))
}

func (c *harborCtrl) actionKeys() []key.Binding {
	return []key.Binding{
		bindKey("w", "w", "faster"),
		bindKey("s", "s", "slower"),
		bindKey("j", "j", "left"),
		bindKey("k", "k", "center"),
		bindKey("l", "l", "right"),
		bindKey("space", "space", "auto"),
		bindKey("b", "b", "boost"),
		bindKey("n", "n", "crate"),
		bindKey("u", "u", "waves"),
	}
}
