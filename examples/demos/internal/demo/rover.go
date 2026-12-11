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
func RunRover() {
	runDemo(&roverCtrl{autopilot: true, throttle: 0.82})
}

type roverRock struct {
	node nt3d.NodeID
	bind *ntbox3d.Binding
}

var wheelLocalOffsets = [4][3]float32{
	{0.78, 0.72, -0.50},
	{0.78, -0.72, -0.50},
	{-0.78, 0.72, -0.50},
	{-0.78, -0.72, -0.50},
}

type roverCtrl struct {
	chassisNode nt3d.NodeID
	chassisBind *ntbox3d.Binding
	wheelBinds  [4]*ntbox3d.Binding
	wheelJoints [4]box3d.Joint

	archCompound    box3d.Compound
	gateBroken      bool
	upsideDownTicks int
	stuckTicks      int
	reverseTicks    int
	reverseCount    int
	waypointTicks   int
	reverseSteer    float32
	contactScratch  []box3d.ContactData

	autopilot bool
	throttle  float32
	steer     float32
	wayIdx    int
	rocks     []roverRock
	rockSeq   int
	rng       uint32
	lastEvent string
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
	r.wheelBinds = [4]*ntbox3d.Binding{}
	r.wheelJoints = [4]box3d.Joint{}
	r.upsideDownTicks = 0
	r.stuckTicks = 0
	r.reverseTicks = 0
	r.reverseCount = 0
	r.waypointTicks = 0
	r.contactScratch = nil
	r.rocks = nil
}

func roverTrackDistance(x, y float32) float64 {
	// Stadium oval loop centered on Y=2.6 (radius 2.6) whose southern straight crosses the Y=0 suspension bridge.
	cx := math.Max(-4.8, math.Min(4.8, float64(x)))
	// Distance to oval with center-line at Y=2.6, radius 2.6 -> southern straight is Y=0, northern straight is Y=5.2!
	dx := float64(x) - cx
	dy := float64(y) - 2.6
	rLoop := math.Hypot(dx, dy)
	return math.Abs(rLoop - 2.6)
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

var roverWaypoints = [][2]float32{
	{-3.8, 0.0}, // west bridge ramp entry (dead center Y=0)
	{0.0, 0.0},  // suspension bridge center
	{3.8, 0.0},  // compound archway center
	{5.5, 0.1},  // hazard gate center
	{7.1, 1.3},  // east turn entry
	{7.4, 2.7},  // east turn apex
	{6.7, 4.4},  // east turn exit
	{4.2, 5.2},  // north straight east
	{0.0, 5.2},  // north straight center
	{-4.2, 5.2}, // north straight west
	{-6.7, 4.4}, // west turn entry
	{-7.4, 2.6}, // west turn apex
	{-6.4, 0.7}, // west turn exit — aligns with Y=0 before west bridge ramp
}

func (r *roverCtrl) setup(scene *nt3d.Scene) (*ntbox3d.Space, error) {
	r.rng = 0x77A1BEEF
	r.rockSeq = 0
	r.wayIdx = 0
	r.gateBroken = false
	r.upsideDownTicks = 0
	r.stuckTicks = 0
	r.reverseTicks = 0
	r.reverseCount = 0
	r.waypointTicks = 0
	r.lastEvent = ""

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

	// 5. 4-Wheel 3D Off-Road Rover with WheelJoint suspension, 4WD spin motors, and front steering.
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

	// Child cab, roll-cage bars, and LED headlights reparented under rover-chassis.
	cabGeom := nt3d.Geometry{
		Boxes: []nt3d.Box{
			{Min: nt3dmath.Vec3{X: -0.52, Y: -0.48, Z: 0.18}, Size: nt3dmath.Vec3{X: 1.05, Y: 0.96, Z: 0.36}, Color: color.RGBA{R: 242, G: 236, B: 222, A: 255}},
			{Min: nt3dmath.Vec3{X: 0.96, Y: -0.44, Z: 0.02}, Size: nt3dmath.Vec3{X: 0.14, Y: 0.22, Z: 0.14}, Color: color.RGBA{R: 252, G: 236, B: 146, A: 255}},
			{Min: nt3dmath.Vec3{X: 0.96, Y: 0.22, Z: 0.02}, Size: nt3dmath.Vec3{X: 0.14, Y: 0.22, Z: 0.14}, Color: color.RGBA{R: 252, G: 236, B: 146, A: 255}},
			{Min: nt3dmath.Vec3{X: -1.04, Y: -0.50, Z: 0.18}, Size: nt3dmath.Vec3{X: 0.42, Y: 1.00, Z: 0.18}, Color: color.RGBA{R: 62, G: 74, B: 86, A: 255}},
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
	r.chassisNode = chassisNode
	r.chassisBind = chassisBind

	tireRadius := float32(0.40)
	tireMat := &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.25, Shininess: 18}}
	tireCyl, err := nt3d.BuildCylinder(nt3d.Cylinder{
		BottomRadius: tireRadius,
		TopRadius:    tireRadius,
		Height:       0.28,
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

	wsDef := box3d.DefaultShapeDef()
	wsDef.Density = 155
	wsDef.Friction = 1.55
	wsDef.Restitution = 0.10

	for i, off := range wheelLocalOffsets {
		isFront := i < 2
		wRoot, err := scene.Add(nt3d.Root, fmt.Sprintf("rover-wheel-%d", i))
		if err != nil {
			return err
		}
		anchor := nt3dmath.Vec3{X: startX + off[0], Y: startY + off[1], Z: startZ + off[2]}
		_ = scene.SetTransform(wRoot, nt3dmath.Translation(anchor))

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

		wbd := box3d.DefaultBodyDef()
		wbd.AngularDamping = 0.08
		wb, err := space.BindWithDef(wRoot, ntbox3d.Dynamic, wbd)
		if err != nil {
			return err
		}
		if _, err := wb.Body().CreateSphereShape(wsDef, box3d.NewSphere(tireRadius)); err != nil {
			return err
		}
		r.wheelBinds[i] = wb

		wj, err := space.ConnectWheel(
			chassisNode,
			wRoot,
			anchor,
			nt3dmath.Vec3{Z: 1},
			nt3dmath.Vec3{Y: 1},
			func(def *box3d.WheelJointDef) {
				def.EnableSuspensionSpring = true
				def.SuspensionHertz = 5.4
				def.SuspensionDampingRatio = 0.75
				def.EnableSuspensionLimit = true
				def.LowerSuspensionLimit = -0.32
				def.UpperSuspensionLimit = 0.28
				def.EnableSpinMotor = true
				def.MaxSpinTorque = 320.0
				def.SpinSpeed = 12.5 * r.throttle
				if isFront {
					def.EnableSteering = true
					def.SteeringHertz = 6.5
					def.SteeringDampingRatio = 0.85
					def.MaxSteeringTorque = 360.0
					def.EnableSteeringLimit = true
					def.LowerSteeringLimit = -0.48
					def.UpperSteeringLimit = 0.48
				} else {
					def.EnableSteering = true
					def.SteeringHertz = 12.0
					def.SteeringDampingRatio = 1.0
					def.MaxSteeringTorque = 420.0
					def.EnableSteeringLimit = true
					def.LowerSteeringLimit = 0
					def.UpperSteeringLimit = 0
				}
			},
		)
		if err != nil {
			return err
		}
		r.wheelJoints[i] = wj
	}
	return nil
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
	for _, wb := range r.wheelBinds {
		if wb == nil || !wb.IsValid() {
			continue
		}
		if contacts, err := wb.Body().AppendContactData(r.contactScratch[:0]); err == nil {
			r.contactScratch = contacts[:0]
			if len(contacts) > 0 {
				return true
			}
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

	for i, wb := range r.wheelBinds {
		if wb == nil || !wb.IsValid() {
			continue
		}
		off := wheelLocalOffsets[i]
		wp := chassisXF.TransformPoint(box3d.Vec3{X: off[0], Y: off[1], Z: off[2]})
		if err := wb.Teleport(box3d.Transform{P: wp, Q: qUpright}); err != nil {
			return err
		}
		_ = wb.Body().SetLinearVelocity(box3d.Vec3{})
		_ = wb.Body().SetAngularVelocity(box3d.Vec3{})
		_ = wb.Body().SetAwake(true)
	}

	r.steer = 0
	r.upsideDownTicks = 0
	r.stuckTicks = 0
	r.reverseTicks = 0
	r.reverseCount = 0
	for i := range 2 {
		if r.wheelJoints[i].IsValid() {
			_ = r.wheelJoints[i].WheelSetTargetSteeringAngle(0)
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
	if up := xf.Q.RotateVector(box3d.Vec3{Z: 1}); up.Z > 0.75 {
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

func (r *roverCtrl) recoverToTrack() error {
	prevIdx := (r.wayIdx + len(roverWaypoints) - 1) % len(roverWaypoints)
	from := roverWaypoints[prevIdx]
	to := roverWaypoints[r.wayIdx]
	yaw := float32(math.Atan2(float64(to[1]-from[1]), float64(to[0]-from[0])))
	r.waypointTicks = 0
	r.lastEvent = "autopilot returned to track"
	return r.teleportRoverPose(from[0], from[1], yaw)
}

func (r *roverCtrl) beforeStep(space *ntbox3d.Space) error {
	// Check for breakable WeldJoint threshold events from the previous step.
	if evs, err := space.World().JointEvents(); err == nil {
		for _, ev := range evs.Events {
			if ev.Joint.IsValid() {
				_ = ev.Joint.Destroy(true)
				if ev.UserData == "hazard-gate" {
					r.gateBroken = true
					r.lastEvent = "hazard WeldJoint snapped!"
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
		r.waypointTicks++
		wp := roverWaypoints[r.wayIdx]
		dx := wp[0] - float32(xf.P.X)
		dy := wp[1] - float32(xf.P.Y)
		dist := float32(math.Hypot(float64(dx), float64(dy)))
		if dist < 1.50 {
			r.wayIdx = (r.wayIdx + 1) % len(roverWaypoints)
			r.stuckTicks = 0
			r.reverseTicks = 0
			r.reverseCount = 0
			r.waypointTicks = 0
			wp = roverWaypoints[r.wayIdx]
			dx = wp[0] - float32(xf.P.X)
			dy = wp[1] - float32(xf.P.Y)
			dist = float32(math.Hypot(float64(dx), float64(dy)))
		}
		if r.waypointTicks >= 360 || r.reverseCount >= 3 {
			if err := r.recoverToTrack(); err != nil {
				return err
			}
			xf = r.chassisBind.CurrentTransform()
			up = xf.Q.RotateVector(box3d.Vec3{Z: 1})
			linVel = box3d.Vec3{}
			horizSpeed = 0
			cmdThrottle = 0.65
			cmdSteer = 0
		} else if r.reverseTicks > 0 {
			r.reverseTicks--
			// Apply reverse maneuver via cmdThrottle/cmdSteer without clobbering r.throttle,
			// so switching to manual mid-reverse never leaves manual throttle at -68%.
			cmdSteer = r.reverseSteer
			cmdThrottle = -0.68
		} else {
			if dist > 0.05 {
				fwd := xf.Q.RotateVector(box3d.Vec3{X: 1})
				tx, ty := dx/dist, dy/dist
				crossZ := fwd.X*ty - fwd.Y*tx
				dotXY := fwd.X*tx + fwd.Y*ty
				rawSteer := crossZ*1.65 - angVel.Z*0.18
				if dotXY < 0 {
					if crossZ >= 0 {
						rawSteer = 0.46
					} else {
						rawSteer = -0.46
					}
				}
				r.steer = max(-0.46, min(0.46, rawSteer))
			}
			// Modulate throttle in tight corners so 4WD tires hold the canyon oval line.
			turnRatio := float32(math.Abs(float64(r.steer))) / 0.46
			targetThrottle := 0.74 - 0.32*turnRatio
			if turnRatio > 0.50 && horizSpeed > 3.9 {
				targetThrottle = 0.20
			}
			r.throttle = targetThrottle
			cmdThrottle = r.throttle
			cmdSteer = r.steer

			if up.Z >= 0.65 && horizSpeed < 0.50 {
				r.stuckTicks++
				if r.stuckTicks >= 45 {
					r.stuckTicks = 0
					r.reverseCount++
					r.reverseTicks = 45
					if r.steer >= 0 {
						r.reverseSteer = -0.44
					} else {
						r.reverseSteer = 0.44
					}
					r.lastEvent = "autopilot reverse unstuck"
				}
			} else if horizSpeed > 0.90 {
				r.stuckTicks = 0
			}
		}
	}

	// Roll-recovery assist & automatic turtle reset when tipped past wheel balance (up.Z < 0.65,
	// meeting the upright stuck detector at up.Z >= 0.65 with zero dead band!).
	if up.Z < 0.65 && linVel.Length() < 2.5 && r.hasSurfaceContact() {
		r.upsideDownTicks++
		if r.upsideDownTicks >= 75 {
			flipped, err := r.rightRover()
			if err != nil {
				return err
			}
			if flipped {
				r.lastEvent = "auto-righted rover"
				cmdSteer = 0
			}
		} else {
			// Positive torque around +X_body gives d(up)/dt = +X_body × +Z_body = -Y_body (-leftAxis),
			// so d(up.Z)/dt = -rollSign * leftAxis.Z. Choose rollSign = -sign(leftAxis.Z) so up.Z increases.
			fwdAxis := xf.Q.RotateVector(box3d.Vec3{X: 1})
			leftAxis := xf.Q.RotateVector(box3d.Vec3{Y: 1})
			rollSign := float32(-1.0)
			if leftAxis.Z < 0 {
				rollSign = 1.0
			}
			_ = body.ApplyTorque(fwdAxis.Scale(rollSign*2400.0), true)
		}
	} else {
		r.upsideDownTicks = 0
	}

	// WheelJoint motor/steering updates do not wake sleeping islands in Box3D; wake the chassis
	// whenever drive or steering is active so reverse recovery and parked manual takeoff engage immediately.
	if math.Abs(float64(cmdThrottle)) > 0.01 || math.Abs(float64(cmdSteer)) > 0.01 {
		if awake, err := body.IsAwake(); err == nil && !awake {
			_ = body.SetAwake(true)
		}
	}

	spinSpeed := 14.5 * cmdThrottle
	for i, wj := range r.wheelJoints {
		if !wj.IsValid() {
			continue
		}
		_ = wj.WheelSetSpinMotorSpeed(spinSpeed)
		if i < 2 {
			_ = wj.WheelSetTargetSteeringAngle(cmdSteer)
		}
	}
	return nil
}

func (r *roverCtrl) afterFrame(_ *nt3d.Scene, _ *ntbox3d.Space) error { return nil }

func (r *roverCtrl) leaveAutopilot() {
	if r.autopilot {
		r.autopilot = false
		r.stuckTicks = 0
		r.reverseTicks = 0
		r.reverseCount = 0
		r.waypointTicks = 0
		if r.throttle < 0 {
			r.throttle = 0
		}
	}
}

func (r *roverCtrl) handleKey(k string, scene *nt3d.Scene, space *ntbox3d.Space) (bool, string, error) {
	switch k {
	case "w":
		r.leaveAutopilot()
		r.throttle = min(1.0, r.throttle+0.25)
		return true, fmt.Sprintf("4WD drive %+.0f%%", r.throttle*100), nil
	case "s":
		r.leaveAutopilot()
		r.throttle = max(-0.75, r.throttle-0.25)
		return true, fmt.Sprintf("4WD drive %+.0f%%", r.throttle*100), nil
	case "j":
		r.leaveAutopilot()
		r.steer = min(0.46, r.steer+0.14)
		return true, fmt.Sprintf("front steering %+.0f°", r.steer*180/math.Pi), nil
	case "l":
		r.leaveAutopilot()
		r.steer = max(-0.46, r.steer-0.14)
		return true, fmt.Sprintf("front steering %+.0f°", r.steer*180/math.Pi), nil
	case "k":
		r.leaveAutopilot()
		r.steer = 0
		return true, "steering centered", nil
	case "space":
		if r.autopilot {
			r.leaveAutopilot()
			return true, "manual 4WD control", nil
		}
		r.autopilot = true
		r.stuckTicks = 0
		r.reverseTicks = 0
		r.reverseCount = 0
		r.waypointTicks = 0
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
	return fmt.Sprintf("%s · %4.1f m/s · steer %+3.0f° · %s · %d rocks",
		mode, speed, r.steer*180/math.Pi, gate, len(r.rocks))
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
