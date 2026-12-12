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

// RunPlayground launches the interactive 3D Rigid-Body Terrain Playground demo.
func RunPlayground() {
	runDemo(&playgroundCtrl{})
}

type dropKind uint8

const (
	dropCrate dropKind = iota
	dropMarble
	dropCapsule
	dropCone
)

type gravMode struct {
	name string
	g    nt3dmath.Vec3
}

var playgroundGravities = []gravMode{
	{name: "Earth -9.81", g: nt3dmath.Vec3{Z: -9.81}},
	{name: "Moon -1.62", g: nt3dmath.Vec3{Z: -1.62}},
	{name: "Crosswind", g: nt3dmath.Vec3{X: 2.8, Y: -1.6, Z: -9.2}},
}

type dynNode struct {
	node nt3d.NodeID
	bind *ntbox3d.Binding
}

type playgroundCtrl struct {
	gravIdx int

	coneHull box3d.Hull
	coneGeom nt3d.Geometry

	elevatorNode nt3d.NodeID

	items        []dynNode
	spawnSeq     int
	rng          uint32
	recycleCount int    // items teleported back after escaping the valley (should stay 0)
	blastReady   uint64 // first tick at which the next shockwave may fire
}

func (p *playgroundCtrl) name() string { return "playground" }

func (p *playgroundCtrl) defaultCamera() nt3d.Camera {
	cam := nt3d.DefaultCamera()
	cam.Projection = nt3d.Perspective
	cam.Elevation = 31
	cam.Azimuth = -42
	cam.Distance = 15.0
	cam.Target = nt3dmath.Vec3{X: 0, Y: 0, Z: 1.4}
	return cam
}

func (p *playgroundCtrl) background() color.RGBA {
	return color.RGBA{R: 20, G: 26, B: 32, A: 255}
}

func (p *playgroundCtrl) prewarmSteps() int { return 90 }

func (p *playgroundCtrl) nextRand() float32 {
	p.rng = p.rng*1664525 + 1013904223
	return float32(p.rng&0xFFFF) / 65535.0
}

func (p *playgroundCtrl) close() {
	if !p.coneHull.IsZero() && p.coneHull.IsValid() {
		_ = p.coneHull.Destroy()
	}
	p.coneHull = box3d.Hull{}
	p.items = nil
}

func valleyHeightSampler(x, y float32) float32 {
	r2 := float64(x*x + y*y)
	bowl := 0.030 * r2
	hills := 0.36 * math.Sin(float64(x)*0.62) * math.Cos(float64(y)*0.62)
	return float32(bowl + hills)
}

func buildTopoTexture() (*nt3d.Texture, error) {
	const w, h = 384, 384
	img := image.NewRGBA(image.Rect(0, 0, w, h))
	for py := range h {
		fy := -8.5 + 17.0*float32(py)/float32(h-1)
		for px := range w {
			fx := -8.5 + 17.0*float32(px)/float32(w-1)
			z := float64(valleyHeightSampler(fx, fy))
			t := math.Max(0, math.Min(1, (z+0.4)/3.8))
			c := color.RGBA{
				R: uint8(74 + 78*t),
				G: uint8(116 + 56*t),
				B: uint8(94 + 34*(1-t)),
				A: 255,
			}
			// Elevation contour rings + subtle 1-meter world grid.
			if math.Mod(z+4.0, 0.35) < 0.028 {
				c = color.RGBA{R: 48, G: 76, B: 62, A: 255}
			} else if px%24 == 0 || py%24 == 0 {
				c.R = uint8(min(255, int(c.R)+18))
				c.G = uint8(min(255, int(c.G)+20))
				c.B = uint8(min(255, int(c.B)+18))
			}
			img.SetRGBA(px, py, c)
		}
	}
	return nt3d.NewTexture(img)
}

func buildChuteGeometry() nt3d.Geometry {
	// Concave angled U-chute composed of 3 box slabs (floor + two raised guide rails)
	// converted to a triangle mesh BVH via ntbox3d.MeshFromGeometry.
	return nt3d.Geometry{
		Boxes: []nt3d.Box{
			{Min: nt3dmath.Vec3{X: -3.2, Y: -0.95, Z: -0.10}, Size: nt3dmath.Vec3{X: 6.4, Y: 1.90, Z: 0.20}, Color: color.RGBA{R: 176, G: 188, B: 198, A: 255}},
			{Min: nt3dmath.Vec3{X: -3.2, Y: -1.10, Z: -0.10}, Size: nt3dmath.Vec3{X: 6.4, Y: 0.18, Z: 0.72}, Color: color.RGBA{R: 214, G: 118, B: 74, A: 255}},
			{Min: nt3dmath.Vec3{X: -3.2, Y: 0.92, Z: -0.10}, Size: nt3dmath.Vec3{X: 6.4, Y: 0.18, Z: 0.72}, Color: color.RGBA{R: 214, G: 118, B: 74, A: 255}},
		},
		Material: &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.35, Shininess: 28}},
	}
}

func (p *playgroundCtrl) setup(scene *nt3d.Scene) (*ntbox3d.Space, error) {
	p.rng = 0x5150BEEF
	p.spawnSeq = 0
	p.recycleCount = 0
	p.blastReady = 0

	cfg := ntbox3d.DefaultConfig()
	cfg.Gravity = playgroundGravities[p.gravIdx].g
	cfg.SubSteps = 4
	space, err := ntbox3d.NewSpace(scene, cfg)
	if err != nil {
		return nil, err
	}

	// 1. Rolling valley Heightfield (nt3d.BuildHeightfield + Space.BindHeightField).
	tex, err := buildTopoTexture()
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	hfSpec := nt3d.Heightfield{
		NX:      56,
		NY:      56,
		MinX:    -8.5,
		MaxX:    8.5,
		MinY:    -8.5,
		MaxY:    8.5,
		Sampler: valleyHeightSampler,
		Material: &nt3d.Material{
			Texture: tex,
			Phong:   nt3d.PhongStyle{Specular: 0.14, Shininess: 16},
		},
	}
	hfGeom, err := nt3d.BuildHeightfield(hfSpec)
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	terrainNode, err := scene.SetGeometry("valley-terrain", hfGeom)
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	tDef := box3d.DefaultShapeDef()
	tDef.Friction = 0.65
	tDef.Restitution = 0.25
	if _, _, err := space.BindHeightField(terrainNode, tDef, hfSpec); err != nil {
		_ = space.Close()
		return nil, err
	}

	// Invisible rim walls around [-8.4, 8.4] and a lid at Z = 10.6 so blasts keep objects inside
	// the valley without inflating the debug wireframe bounds far above the sky-chute.
	rimNode, err := scene.Add(nt3d.Root, "valley-rim")
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	rimBind, err := space.Bind(rimNode, ntbox3d.Static)
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	rims := []box3d.Box{
		{Center: box3d.Vec3{X: -8.7, Y: 0, Z: 5.2}, HalfExtents: box3d.Vec3{X: 0.4, Y: 9, Z: 5.6}, Rotation: box3d.IdentityQuat()},
		{Center: box3d.Vec3{X: 8.7, Y: 0, Z: 5.2}, HalfExtents: box3d.Vec3{X: 0.4, Y: 9, Z: 5.6}, Rotation: box3d.IdentityQuat()},
		{Center: box3d.Vec3{X: 0, Y: -8.7, Z: 5.2}, HalfExtents: box3d.Vec3{X: 9, Y: 0.4, Z: 5.6}, Rotation: box3d.IdentityQuat()},
		{Center: box3d.Vec3{X: 0, Y: 8.7, Z: 5.2}, HalfExtents: box3d.Vec3{X: 9, Y: 0.4, Z: 5.6}, Rotation: box3d.IdentityQuat()},
		{Center: box3d.Vec3{X: 0, Y: 0, Z: 10.8}, HalfExtents: box3d.Vec3{X: 9.1, Y: 9.1, Z: 0.2}, Rotation: box3d.IdentityQuat()},
	}
	for _, rb := range rims {
		if _, err := rimBind.Body().CreateBoxShape(tDef, rb); err != nil {
			_ = space.Close()
			return nil, err
		}
	}

	// 2. Concave static U-chute ramp (MeshFromGeometry + Space.BindMesh).
	chuteGeom := buildChuteGeometry()
	chuteNode, err := scene.SetGeometry("sky-chute", chuteGeom)
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	chuteXf := nt3dmath.Translation(nt3dmath.Vec3{X: -3.7, Y: -1.8, Z: 3.6}).
		Mul(nt3dmath.RotationZ(0.28)).
		Mul(nt3dmath.RotationY(0.32))
	_ = scene.SetTransform(chuteNode, chuteXf)

	chuteDef := box3d.DefaultShapeDef()
	chuteDef.Friction = 0.30
	chuteDef.Restitution = 0.30
	if _, _, err := space.BindGeometryMesh(chuteNode, chuteDef, chuteGeom); err != nil {
		_ = space.Close()
		return nil, err
	}

	// 3. Moving Kinematic elevator platform driven via scene.SetTransform.
	elevGeom, err := nt3d.BuildCuboid(nt3d.Cuboid{
		Size:     nt3dmath.Vec3{X: 2.8, Y: 2.8, Z: 0.32},
		Color:    color.RGBA{R: 228, G: 196, B: 88, A: 255},
		Material: &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.45, Shininess: 36}},
	})
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	elevNode, err := scene.SetGeometry("kinematic-lift", elevGeom)
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	_ = scene.SetTransform(elevNode, p.elevatorPose(0))
	elevDef := box3d.DefaultShapeDef()
	elevDef.Friction = 0.85
	if _, _, err := space.BindBox(elevNode, ntbox3d.Kinematic, elevDef, nt3dmath.Vec3{X: 1.4, Y: 1.4, Z: 0.16}); err != nil {
		_ = space.Close()
		return nil, err
	}
	p.elevatorNode = elevNode

	// 3b. Motorized RevoluteJoint paddle spinner sweeping the lower valley basin.
	paddleGeom, err := nt3d.BuildCuboid(nt3d.Cuboid{
		Size:     nt3dmath.Vec3{X: 3.6, Y: 0.28, Z: 0.44},
		Color:    color.RGBA{R: 72, G: 196, B: 184, A: 255},
		Material: &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.45, Shininess: 36}},
	})
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	paddleNode, err := scene.SetGeometry("valley-spinner", paddleGeom)
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	spinnerAnchor := nt3dmath.Vec3{X: 0.2, Y: -2.2, Z: 1.05}
	_ = scene.SetTransform(paddleNode, nt3dmath.Translation(spinnerAnchor))
	paddleDef := box3d.DefaultShapeDef()
	paddleDef.Density = 180
	paddleDef.Friction = 0.45
	paddleDef.Restitution = 0.35
	if _, _, err := space.BindBox(paddleNode, ntbox3d.Dynamic, paddleDef, nt3dmath.Vec3{X: 1.8, Y: 0.14, Z: 0.22}); err != nil {
		_ = space.Close()
		return nil, err
	}
	if _, err := space.ConnectRevolute(rimNode, paddleNode, spinnerAnchor, nt3dmath.Vec3{Z: 1}, func(def *box3d.RevoluteJointDef) {
		def.EnableMotor = true
		def.MotorSpeed = 1.65
		def.MaxMotorTorque = 2400
	}); err != nil {
		_ = space.Close()
		return nil, err
	}

	// 4. Shared Quickhull cone asset built directly from nt3d.Geometry.
	coneGeom, err := nt3d.BuildCylinder(nt3d.Cylinder{
		BottomRadius: 0.46,
		TopRadius:    0,
		Height:       1.0,
		Segments:     7,
		Color:        color.RGBA{R: 232, G: 114, B: 152, A: 255},
		Material:     &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.50, Shininess: 40}},
	})
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	p.coneGeom = coneGeom
	hullAsset, err := ntbox3d.HullFromGeometry(coneGeom, 0)
	if err != nil {
		_ = space.Close()
		return nil, err
	}
	p.coneHull = hullAsset

	// 5. Seed 18 dynamic bodies across the chute, elevator, and valley hills.
	kinds := []dropKind{dropCrate, dropMarble, dropCapsule, dropCone}
	for i := range 18 {
		if err := p.spawnDynamic(scene, space, kinds[i%len(kinds)], i < 6); err != nil {
			_ = space.Close()
			return nil, err
		}
	}

	return space, nil
}

func (p *playgroundCtrl) elevatorPose(t float64) nt3dmath.Mat4 {
	z := float32(2.05 + 1.15*math.Sin(1.15*t))
	yaw := 0.55 * math.Sin(0.58*t)
	tilt := 0.14 * math.Sin(1.15*t+0.8)
	return nt3dmath.Translation(nt3dmath.Vec3{X: 2.8, Y: 2.0, Z: z}).
		Mul(nt3dmath.RotationZ(yaw)).
		Mul(nt3dmath.RotationX(tilt))
}

func (p *playgroundCtrl) spawnDynamic(scene *nt3d.Scene, space *ntbox3d.Space, kind dropKind, overChute bool) error {
	const maxItems = 34
	if len(p.items) >= maxItems {
		old := p.items[0]
		_ = space.Unbind(old.node)
		_ = scene.Remove(old.node)
		copy(p.items, p.items[1:])
		p.items = p.items[:len(p.items)-1]
	}

	p.spawnSeq++
	var sx, sy, sz float32
	if overChute {
		sx = -5.4 + 1.2*p.nextRand()
		sy = -2.3 + 0.7*p.nextRand()
		sz = 5.4 + 2.0*p.nextRand()
	} else {
		switch p.spawnSeq % 3 {
		case 0: // over sky-chute
			sx = -5.3 + 1.1*p.nextRand()
			sy = -2.2 + 0.6*p.nextRand()
			sz = 5.6 + 1.6*p.nextRand()
		case 1: // over kinematic elevator
			sx = 2.1 + 1.4*p.nextRand()
			sy = 1.3 + 1.4*p.nextRand()
			sz = 4.8 + 1.6*p.nextRand()
		default: // over central valley
			sx = -2.0 + 4.0*p.nextRand()
			sy = -2.0 + 4.0*p.nextRand()
			sz = 5.0 + 2.2*p.nextRand()
		}
	}

	rot := nt3dmath.RotationZ(float64(p.nextRand() * 6.28)).
		Mul(nt3dmath.RotationX(float64((p.nextRand() - 0.5) * 1.4)))

	sdef := box3d.DefaultShapeDef()
	sdef.Density = 320
	sdef.Friction = 0.52
	sdef.Restitution = 0.34

	var node nt3d.NodeID
	var bind *ntbox3d.Binding
	var err error

	switch kind {
	case dropCrate:
		hx := 0.34 + 0.14*p.nextRand()
		hy := 0.34 + 0.14*p.nextRand()
		hz := 0.32 + 0.14*p.nextRand()
		geom, gErr := nt3d.BuildCuboid(nt3d.Cuboid{
			Size:     nt3dmath.Vec3{X: 2 * hx, Y: 2 * hy, Z: 2 * hz},
			Color:    color.RGBA{R: 242, G: 158, B: 76, A: 255},
			Material: &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.30, Shininess: 24}},
		})
		if gErr != nil {
			return gErr
		}
		node, err = scene.SetGeometry(fmt.Sprintf("crate-%d", p.spawnSeq), geom)
		if err != nil {
			return err
		}
		_ = scene.SetTransform(node, nt3dmath.Translation(nt3dmath.Vec3{X: sx, Y: sy, Z: sz}).Mul(rot))
		bind, _, err = space.BindBox(node, ntbox3d.Dynamic, sdef, nt3dmath.Vec3{X: hx, Y: hy, Z: hz})

	case dropMarble:
		r := 0.36 + 0.16*p.nextRand()
		sdef.Restitution = 0.58
		sdef.RollingResistance = 0.03
		geom, gErr := nt3d.BuildSphere(nt3d.Sphere{
			Radius:   r,
			Segments: 22,
			Rings:    14,
			Color:    color.RGBA{R: 88, G: 204, B: 232, A: 255},
			Material: &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.78, Shininess: 64}},
		})
		if gErr != nil {
			return gErr
		}
		node, err = scene.SetGeometry(fmt.Sprintf("marble-%d", p.spawnSeq), geom)
		if err != nil {
			return err
		}
		_ = scene.SetTransform(node, nt3dmath.Translation(nt3dmath.Vec3{X: sx, Y: sy, Z: sz}).Mul(rot))
		bind, _, err = space.BindSphere(node, ntbox3d.Dynamic, sdef, r)

	case dropCapsule:
		r := float32(0.25)
		halfSeg := float32(0.36)
		mat := &nt3d.Material{Phong: nt3d.PhongStyle{Specular: 0.48, Shininess: 36}}
		col := color.RGBA{R: 138, G: 224, B: 156, A: 255}
		cyl, gErr := nt3d.BuildCylinder(nt3d.Cylinder{
			BottomRadius: r,
			TopRadius:    r,
			Height:       2 * halfSeg,
			Segments:     18,
			Color:        col,
			Material:     mat,
		})
		if gErr != nil {
			return gErr
		}
		// Build every piece of geometry before creating the node, so a failed build has no
		// half-made capsule to clean up.
		capSphere, gErr := nt3d.BuildSphere(nt3d.Sphere{Radius: r, Segments: 18, Rings: 10, Color: col, Material: mat})
		if gErr != nil {
			return gErr
		}
		node, err = scene.SetGeometry(fmt.Sprintf("capsule-%d", p.spawnSeq), cyl)
		if err != nil {
			return err
		}
		for ci, cz := range []float32{-halfSeg, halfSeg} {
			capNode, cErr := scene.SetGeometry(fmt.Sprintf("capsule-%d-cap-%d", p.spawnSeq, ci), capSphere)
			if cErr != nil {
				_ = scene.Remove(node)
				return cErr
			}
			_ = scene.Reparent(capNode, node)
			_ = scene.SetTransform(capNode, nt3dmath.Translation(nt3dmath.Vec3{Z: cz}))
		}
		_ = scene.SetTransform(node, nt3dmath.Translation(nt3dmath.Vec3{X: sx, Y: sy, Z: sz}).Mul(rot))
		bind, _, err = space.BindCapsule(node, ntbox3d.Dynamic, sdef, box3d.NewCapsuleZ(halfSeg, r))

	case dropCone:
		node, err = scene.SetGeometry(fmt.Sprintf("hull-cone-%d", p.spawnSeq), p.coneGeom)
		if err != nil {
			return err
		}
		// Non-uniform node visual scale automatically baked into Box3D's convex hull by Space.BindHull!
		scale := nt3dmath.Scaling(nt3dmath.Vec3{
			X: 0.85 + 0.35*p.nextRand(),
			Y: 0.85 + 0.35*p.nextRand(),
			Z: 0.85 + 0.40*p.nextRand(),
		})
		_ = scene.SetTransform(node, nt3dmath.Translation(nt3dmath.Vec3{X: sx, Y: sy, Z: sz}).Mul(rot).Mul(scale))
		bind, _, err = space.BindHull(node, ntbox3d.Dynamic, sdef, p.coneHull)
	}
	if err != nil {
		if node != 0 {
			_ = space.Unbind(node)
			_ = scene.Remove(node)
		}
		return err
	}

	p.items = append(p.items, dynNode{node: node, bind: bind})
	return nil
}

func (p *playgroundCtrl) beforeStep(space *ntbox3d.Space) error {
	if p.elevatorNode != 0 {
		nextT := space.Time() + fixedDT
		if s := space.Scene(); s != nil {
			_ = s.SetTransform(p.elevatorNode, p.elevatorPose(nextT))
		}
	}
	for _, it := range p.items {
		if it.bind == nil || !it.bind.IsValid() {
			continue
		}
		xf := it.bind.CurrentTransform()
		px, py, pz := float32(xf.P.X), float32(xf.P.Y), float32(xf.P.Z)
		if math.Abs(float64(px)) > 9.4 || math.Abs(float64(py)) > 9.4 || pz < -3.5 || pz > 22.0 {
			p.recycleCount++
			rx := -1.8 + 3.6*p.nextRand()
			ry := -1.8 + 3.6*p.nextRand()
			_ = it.bind.Teleport(box3d.Transform{
				P: ntbox3d.ToBoxPos(nt3dmath.Vec3{X: rx, Y: ry, Z: 5.5}),
				Q: box3d.IdentityQuat(),
			})
			_ = it.bind.Body().SetLinearVelocity(box3d.Vec3{})
			_ = it.bind.Body().SetAngularVelocity(box3d.Vec3{})
			_ = it.bind.Body().SetAwake(true)
		}
	}
	return nil
}

func (p *playgroundCtrl) afterFrame(_ *nt3d.Scene, _ *ntbox3d.Space) error { return nil }

// playgroundBlastImpulse is the shockwave strength in Earth gravity (N·s per m² of exposed
// area). A body launched at speed v peaks at v²/2g, so the impulse scales with √g to throw
// items about as high in every gravity mode: full strength on the Moon would send them over
// the 10 m rim walls and out of the valley.
const playgroundBlastImpulse = 540.0

func (p *playgroundCtrl) blastImpulse() float32 {
	g := playgroundGravities[p.gravIdx].g
	gz := math.Abs(float64(g.Z))
	return float32(playgroundBlastImpulse * math.Sqrt(gz/9.81))
}

func (p *playgroundCtrl) explode(space *ntbox3d.Space) (string, error) {
	// Key repeat would otherwise stack shockwaves on bodies that are already airborne.
	if space.Tick() < p.blastReady {
		return "shockwave recharging", nil
	}
	p.blastReady = space.Tick() + blastCooldownTicks
	if err := space.Explode(nt3dmath.Vec3{X: 0, Y: 0, Z: 0.45}, 9.5, p.blastImpulse()); err != nil {
		return "", err
	}
	return fmt.Sprintf("radial World.Explode shockwave across %d dynamic bodies", len(p.items)), nil
}

func (p *playgroundCtrl) handleKey(k string, scene *nt3d.Scene, space *ntbox3d.Space) (bool, string, error) {
	switch k {
	case "b":
		return true, "dropped crate (BindBox)", p.spawnDynamic(scene, space, dropCrate, false)
	case "m":
		return true, "dropped marble (BindSphere)", p.spawnDynamic(scene, space, dropMarble, false)
	case "p":
		return true, "dropped capsule (BindCapsule)", p.spawnDynamic(scene, space, dropCapsule, false)
	case "h":
		return true, "dropped scaled Quickhull cone (BindHull)", p.spawnDynamic(scene, space, dropCone, false)
	case "v":
		kinds := []dropKind{dropCrate, dropMarble, dropCapsule, dropCone}
		for i := range 8 {
			if err := p.spawnDynamic(scene, space, kinds[i%len(kinds)], false); err != nil {
				return true, "", err
			}
		}
		return true, "dropped 8 mixed rigid bodies", nil
	case "e", "space":
		msg, err := p.explode(space)
		return true, msg, err
	case "g":
		p.gravIdx = (p.gravIdx + 1) % len(playgroundGravities)
		gm := playgroundGravities[p.gravIdx]
		if err := space.World().SetGravity(ntbox3d.ToBoxVec3(gm.g)); err != nil {
			return true, "", err
		}
		for _, it := range p.items {
			if it.bind.IsValid() {
				_ = it.bind.Body().SetAwake(true)
			}
		}
		return true, "gravity: " + gm.name, nil
	}
	return false, "", nil
}

func (p *playgroundCtrl) handlePick(msg nt3dwidget.PickMsg, _ *nt3d.Scene, space *ntbox3d.Space) string {
	if msg.Hit == nil {
		return "no hit"
	}
	if bind, ok := space.BindingForAncestor(msg.Hit.Node); ok && bind.Mode() == ntbox3d.Dynamic {
		mass, _ := bind.Body().Mass()
		pt := ntbox3d.ToBoxPos(msg.Hit.Position)
		_ = bind.Body().ApplyLinearImpulse(box3d.Vec3{Z: mass * 4.5}, pt, true)
		return fmt.Sprintf("poked %s (%.1f kg) at (%.1f, %.1f, %.1f)", msg.Hit.Name, mass, msg.Hit.Position.X, msg.Hit.Position.Y, msg.Hit.Position.Z)
	}
	return fmt.Sprintf("picked %s at (%.1f, %.1f, %.1f)", msg.Hit.Name, msg.Hit.Position.X, msg.Hit.Position.Y, msg.Hit.Position.Z)
}

func (p *playgroundCtrl) headerLine() string {
	return "playground · b/m/p/h drop · v rain · e blast · g gravity · o debug · a pause · . step · x reset · 1/2/3 backend · q quit"
}

func (p *playgroundCtrl) telemetry(space *ntbox3d.Space) string {
	awake, _ := space.World().AwakeBodyCount()
	return fmt.Sprintf("%2d dynamic (%2d awake) · %s · tick #%d",
		len(p.items), awake, playgroundGravities[p.gravIdx].name, space.Tick())
}

func (p *playgroundCtrl) actionKeys() []key.Binding {
	return []key.Binding{
		bindKey("b", "b", "crate"),
		bindKey("m", "m", "marble"),
		bindKey("p", "p", "capsule"),
		bindKey("h", "h", "hull"),
		bindKey("v", "v", "rain x8"),
		bindKey("e", "e", "blast"),
		bindKey("g", "g", "gravity"),
	}
}
