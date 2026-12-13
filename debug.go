package ntbox3d

import (
	"fmt"
	"image/color"
	"math"
	"sync"

	box3d "nimbleterminal.dev/box3d-go"
	"nimbleterminal.dev/nt3d"
	nt3dmath "nimbleterminal.dev/nt3d/math"
)

const (
	defaultDebugNodeName = "ntbox3d-debug"
	maxDebugSegments     = 512 * 512
	maxDebugPoints       = 512 * 512
)

var (
	unitBoxCorners = [8]box3d.Vec3{
		{X: -1, Y: -1, Z: -1},
		{X: 1, Y: -1, Z: -1},
		{X: 1, Y: 1, Z: -1},
		{X: -1, Y: 1, Z: -1},
		{X: -1, Y: -1, Z: 1},
		{X: 1, Y: -1, Z: 1},
		{X: 1, Y: 1, Z: 1},
		{X: -1, Y: 1, Z: 1},
	}

	unitBoxEdges = [12][2]int{
		{0, 1}, {1, 2}, {2, 3}, {3, 0},
		{4, 5}, {5, 6}, {6, 7}, {7, 4},
		{0, 4}, {1, 5}, {2, 6}, {3, 7},
	}

	compoundDebugMu    sync.RWMutex
	compoundDebugWires = make(map[box3d.Shape][]debugChildWire)
)

type debugChildWire struct {
	kind    box3d.ShapeType
	xf      box3d.LocalTransform
	sphere  box3d.Sphere
	capsule box3d.Capsule
	segs    [][2]box3d.Vec3
}

type debugShapeWire struct {
	shape    box3d.Shape
	kind     box3d.ShapeType
	sphere   box3d.Sphere
	capsule  box3d.Capsule
	segs     [][2]box3d.Vec3
	children []debugChildWire
}

func registerCompoundDebugWire(shape box3d.Shape, compound box3d.Compound) {
	if !shape.IsValid() || !compound.IsValid() {
		return
	}
	children := buildCompoundWireChildren(compound)
	if len(children) == 0 {
		return
	}
	compoundDebugMu.Lock()
	compoundDebugWires[shape] = children
	compoundDebugMu.Unlock()
}

func unregisterCompoundDebugWire(shape box3d.Shape) {
	compoundDebugMu.Lock()
	delete(compoundDebugWires, shape)
	compoundDebugMu.Unlock()
}

func compoundDebugWireCount() int {
	compoundDebugMu.RLock()
	n := len(compoundDebugWires)
	compoundDebugMu.RUnlock()
	return n
}

func buildCompoundWireChildren(comp box3d.Compound) []debugChildWire {
	cnt, err := comp.ChildCount()
	if err != nil || cnt <= 0 {
		return nil
	}
	out := make([]debugChildWire, 0, cnt)
	for i := range cnt {
		ch, err := comp.Child(i)
		if err != nil {
			continue
		}
		cw := debugChildWire{kind: ch.Type, xf: ch.Transform}
		switch ch.Type {
		case box3d.SphereShape:
			cw.sphere = ch.Sphere
		case box3d.CapsuleShape:
			cw.capsule = ch.Capsule
		case box3d.HullShape:
			if ch.Hull != nil {
				cw.segs = hullWireSegments(*ch.Hull)
			}
		case box3d.MeshShape:
			if ch.Mesh != nil {
				cw.segs = meshWireSegments(*ch.Mesh, ch.Mesh.Scale)
			}
		}
		out = append(out, cw)
	}
	return out
}

func hullWireSegments(snap box3d.HullSnapshot) [][2]box3d.Vec3 {
	if len(snap.Points) == 0 || len(snap.HalfEdges) == 0 {
		return nil
	}
	segs := make([][2]box3d.Vec3, 0, len(snap.HalfEdges)/2)
	for ei, he := range snap.HalfEdges {
		twin := int(he.Twin)
		if twin > ei && twin < len(snap.HalfEdges) {
			i0 := int(he.Origin)
			i1 := int(snap.HalfEdges[twin].Origin)
			if i0 < len(snap.Points) && i1 < len(snap.Points) {
				segs = append(segs, [2]box3d.Vec3{snap.Points[i0], snap.Points[i1]})
			}
		}
	}
	return segs
}

func meshWireSegments(snap box3d.MeshSnapshot, scale box3d.Vec3) [][2]box3d.Vec3 {
	if len(snap.Vertices) == 0 || len(snap.Triangles) == 0 {
		return nil
	}
	if scale.X == 0 && scale.Y == 0 && scale.Z == 0 {
		scale = box3d.Vec3{X: 1, Y: 1, Z: 1}
	}
	sv := func(idx int32) box3d.Vec3 {
		v := snap.Vertices[idx]
		return box3d.Vec3{X: v.X * scale.X, Y: v.Y * scale.Y, Z: v.Z * scale.Z}
	}
	type edgeKey struct{ a, b int32 }
	seen := make(map[edgeKey]struct{}, len(snap.Triangles)*2)
	segs := make([][2]box3d.Vec3, 0, len(snap.Triangles)*2)
	addEdge := func(i0, i1 int32) {
		if i0 < 0 || i1 < 0 || int(i0) >= len(snap.Vertices) || int(i1) >= len(snap.Vertices) {
			return
		}
		k := edgeKey{a: min(i0, i1), b: max(i0, i1)}
		if _, ok := seen[k]; ok {
			return
		}
		seen[k] = struct{}{}
		segs = append(segs, [2]box3d.Vec3{sv(i0), sv(i1)})
	}
	for ti, tri := range snap.Triangles {
		var flags box3d.MeshEdgeFlags
		if ti < len(snap.EdgeFlags) {
			flags = box3d.MeshEdgeFlags(snap.EdgeFlags[ti])
		}
		if flags&box3d.FlatEdge1 != box3d.FlatEdge1 {
			addEdge(tri.Index1, tri.Index2)
		}
		if flags&box3d.FlatEdge2 != box3d.FlatEdge2 {
			addEdge(tri.Index2, tri.Index3)
		}
		if flags&box3d.FlatEdge3 != box3d.FlatEdge3 {
			addEdge(tri.Index3, tri.Index1)
		}
	}
	return segs
}

func heightFieldWireSegments(snap box3d.HeightFieldSnapshot) [][2]box3d.Vec3 {
	rows := snap.RowCount
	cols := snap.ColumnCount
	if rows < 2 || cols < 2 || len(snap.CompressedHeights) < rows*cols {
		return nil
	}
	pt := func(r, c int) box3d.Vec3 {
		h := snap.MinHeight + snap.HeightScale*float32(snap.CompressedHeights[r*cols+c])
		return box3d.Vec3{
			X: snap.Scale.X * float32(c),
			Y: snap.Scale.Y * h,
			Z: snap.Scale.Z * float32(r),
		}
	}
	isHole := func(r, c int) bool {
		if r < 0 || c < 0 || r >= rows-1 || c >= cols-1 {
			return false
		}
		ci := r*(cols-1) + c
		return ci < len(snap.MaterialIndices) && snap.MaterialIndices[ci] == box3d.HeightFieldHole
	}

	// Subsample dense grids gently so huge terrains stay well below GPU line limits.
	rowStep := max(1, (rows-1)/48)
	colStep := max(1, (cols-1)/48)
	segs := make([][2]box3d.Vec3, 0, (rows/rowStep+1)*(cols-1)+(cols/colStep+1)*(rows-1))
	for r := 0; r < rows; r += rowStep {
		for c := range cols - 1 {
			if isHole(r, c) && isHole(r-1, c) {
				continue
			}
			segs = append(segs, [2]box3d.Vec3{pt(r, c), pt(r, c+1)})
		}
	}
	for c := 0; c < cols; c += colStep {
		for r := range rows - 1 {
			if isHole(r, c) && isHole(r, c-1) {
				continue
			}
			segs = append(segs, [2]box3d.Vec3{pt(r, c), pt(r+1, c)})
		}
	}
	return segs
}

// CreateDebugShape builds a cached local wireframe representation for a Box3D shape.
// NewSpace installs this callback automatically when Config.WorldDef.CreateDebugShape is nil;
// pass it to box3d.RecPlayer.SetDebugShapeCallbacks(ntbox3d.CreateDebugShape, ntbox3d.DestroyDebugShape)
// when rendering deterministic 'B3RC' replays with DebugDrawer.UpdateReplay.
func CreateDebugShape(ds box3d.DebugShape) any {
	switch ds.Type {
	case box3d.SphereShape:
		return &debugShapeWire{shape: ds.Shape, kind: box3d.SphereShape, sphere: ds.Sphere}
	case box3d.CapsuleShape:
		return &debugShapeWire{shape: ds.Shape, kind: box3d.CapsuleShape, capsule: ds.Capsule}
	case box3d.HullShape:
		snap, err := ds.Shape.HullSnapshot()
		if err != nil {
			return nil
		}
		return &debugShapeWire{shape: ds.Shape, kind: box3d.HullShape, segs: hullWireSegments(snap)}
	case box3d.MeshShape:
		snap, err := ds.Shape.MeshSnapshot()
		if err != nil {
			return nil
		}
		return &debugShapeWire{shape: ds.Shape, kind: box3d.MeshShape, segs: meshWireSegments(snap, ds.MeshScale)}
	case box3d.HeightFieldShape:
		snap, err := ds.Shape.HeightFieldSnapshot()
		if err != nil {
			return nil
		}
		return &debugShapeWire{shape: ds.Shape, kind: box3d.HeightFieldShape, segs: heightFieldWireSegments(snap)}
	case box3d.CompoundShape:
		return &debugShapeWire{shape: ds.Shape, kind: box3d.CompoundShape}
	default:
		return nil
	}
}

// DestroyDebugShape cleans up any auxiliary wireframe cache registered for userShape.
func DestroyDebugShape(userShape any) {
	wf, ok := userShape.(*debugShapeWire)
	if !ok || wf == nil {
		return
	}
	if wf.kind == box3d.CompoundShape && !wf.shape.IsZero() {
		unregisterCompoundDebugWire(wf.shape)
	}
}

// HexToRGBA converts a 24-bit Box3D HexColor (0xRRGGBB) into an RGBA color with alpha a.
func HexToRGBA(c box3d.HexColor, a uint8) color.RGBA {
	rgb := uint32(c) & 0x00FFFFFF
	return color.RGBA{
		R: uint8((rgb >> 16) & 0xFF),
		G: uint8((rgb >> 8) & 0xFF),
		B: uint8(rgb & 0xFF),
		A: a,
	}
}

// DebugLabel holds a 3D world-space label emitted by Box3D DebugDraw (such as body names or mass).
// Position and PositionD are world-space coordinates (not shifted by DebugOptions.Origin).
type DebugLabel struct {
	Position  nt3dmath.Vec3
	PositionD nt3dmath.Vec3d
	Text      string
	Color     color.RGBA
}

// DebugOptions configures which Box3D debug overlays DebugDrawer renders into an nt3d.Scene.
type DebugOptions struct {
	DrawingBounds       box3d.AABB
	MaskBits            uint64
	Origin              [3]float64
	LineWidth           float32
	PointRadiusPixels   float32
	TransformAxisScale  float32
	ForceScale          float32
	JointScale          float32
	DrawShapes          bool
	DrawJoints          bool
	DrawJointExtras     bool
	DrawAABBs           bool
	DrawMass            bool
	DrawBodyNames       bool
	DrawContacts        bool
	DrawGraphColors     bool
	DrawContactFeatures bool
	DrawContactNormals  bool
	DrawContactForces   bool
	DrawFrictionForces  bool
	DrawIslands         bool
}

// DefaultDebugOptions returns DebugOptions configured to overlay joints, joint frames,
// contact points, and contact normals on top of a lit 3D nt3d.Scene. Set DrawShapes = true
// to also overlay collision shape wireframes (or render standalone 'B3RC' RecPlayer worlds).
func DefaultDebugOptions() DebugOptions {
	base := box3d.DefaultDebugDraw()
	return DebugOptions{
		DrawingBounds:      base.DrawingBounds,
		MaskBits:           box3d.AllMaskBits,
		LineWidth:          1.5,
		PointRadiusPixels:  3.5,
		TransformAxisScale: 0.45,
		ForceScale:         0.02,
		JointScale:         0.65,
		DrawJoints:         true,
		DrawJointExtras:    true,
		DrawContacts:       true,
		DrawContactNormals: true,
	}
}

// DebugDrawer renders Box3D World.Draw and RecPlayer debug primitives into a dedicated
// unlit nt3d.Scene overlay node (compatible with WebGPU, software, and wireframe renderers).
type DebugDrawer struct {
	scene   *nt3d.Scene
	node    nt3d.NodeID
	opts    DebugOptions
	enabled bool

	lines  []nt3d.Vertex
	points []nt3d.Point
	labels []DebugLabel
}

func normalizeDebugOptions(opts DebugOptions) DebugOptions {
	if opts.MaskBits == 0 {
		opts.MaskBits = box3d.AllMaskBits
	}
	if opts.LineWidth <= 0 {
		opts.LineWidth = 1.5
	}
	if opts.PointRadiusPixels <= 0 {
		opts.PointRadiusPixels = 3.5
	}
	if opts.TransformAxisScale <= 0 {
		opts.TransformAxisScale = 0.45
	}
	if opts.JointScale <= 0 {
		opts.JointScale = 0.65
	}
	if opts.DrawingBounds == (box3d.AABB{}) {
		opts.DrawingBounds = box3d.DefaultDebugDraw().DrawingBounds
	}
	return opts
}

// NewDebugDrawer creates a dedicated debug overlay node named nodeName in scene.
// If nodeName is empty, "ntbox3d-debug" is used. Returns ErrInvalidConfig if a node
// named nodeName already exists in scene so existing nodes are never taken over.
//
// The overlay node is excluded from Scene.Bounds() by default via
// Scene.SetNodeBoundsExcluded(id, true) so debug wireframes, broad-phase AABBs,
// and world-origin axes do not inflate camera auto-fit while remaining visible.
// Callers rendering standalone replay scenes can re-include it via
// scene.SetNodeBoundsExcluded(drawer.Node(), false).
func NewDebugDrawer(scene *nt3d.Scene, nodeName string, opts DebugOptions) (*DebugDrawer, error) {
	if scene == nil {
		return nil, ErrNilScene
	}
	if nodeName == "" {
		nodeName = defaultDebugNodeName
	}
	if _, exists := scene.Find(nodeName); exists {
		return nil, fmt.Errorf("%w: scene node %q already exists", ErrInvalidConfig, nodeName)
	}
	opts = normalizeDebugOptions(opts)

	id, err := scene.Add(nt3d.Root, nodeName)
	if err != nil {
		return nil, err
	}
	if err := scene.SetNodeGeometry(id, nt3d.Geometry{}); err != nil {
		_ = scene.Remove(id)
		return nil, err
	}
	if err := scene.SetNodeBoundsExcluded(id, true); err != nil {
		_ = scene.Remove(id)
		return nil, err
	}
	return &DebugDrawer{
		scene:   scene,
		node:    id,
		opts:    opts,
		enabled: true,
	}, nil
}

// Node returns the nt3d.Scene NodeID managed by d.
func (d *DebugDrawer) Node() nt3d.NodeID {
	if d == nil {
		return 0
	}
	return d.node
}

// Options returns a copy of d's current DebugOptions.
func (d *DebugDrawer) Options() DebugOptions {
	if d == nil {
		return DefaultDebugOptions()
	}
	return d.opts
}

// SetOptions replaces d's DebugOptions for subsequent Update calls.
func (d *DebugDrawer) SetOptions(opts DebugOptions) {
	if d == nil {
		return
	}
	d.opts = normalizeDebugOptions(opts)
}

// Enabled reports whether d is currently visible and updating.
func (d *DebugDrawer) Enabled() bool {
	return d != nil && d.enabled
}

// SetEnabled shows or hides d's overlay node in Scene without reallocating buffers.
func (d *DebugDrawer) SetEnabled(enabled bool) error {
	if d == nil || d.scene == nil || d.node == 0 {
		return ErrClosed
	}
	d.enabled = enabled
	return d.scene.SetVisible(d.node, enabled)
}

// SegmentCount returns the number of 3D line segments emitted during the most recent Update.
func (d *DebugDrawer) SegmentCount() int {
	if d == nil {
		return 0
	}
	return len(d.lines) / 2
}

// PointCount returns the number of 3D points emitted during the most recent Update.
func (d *DebugDrawer) PointCount() int {
	if d == nil {
		return 0
	}
	return len(d.points)
}

// Labels returns any 3D world-space text labels emitted during the most recent Update.
func (d *DebugDrawer) Labels() []DebugLabel {
	if d == nil {
		return nil
	}
	return d.labels
}

// Clear empties d's rendered debug geometry while keeping its node alive in Scene.
func (d *DebugDrawer) Clear() error {
	if d == nil || d.scene == nil || d.node == 0 {
		return ErrClosed
	}
	d.lines = d.lines[:0]
	d.points = d.points[:0]
	d.labels = d.labels[:0]
	return d.scene.SetNodeGeometry(d.node, nt3d.Geometry{})
}

// Close removes d's overlay node from Scene.
func (d *DebugDrawer) Close() error {
	if d == nil || d.scene == nil || d.node == 0 {
		return nil
	}
	id := d.node
	d.node = 0
	d.lines = nil
	d.points = nil
	d.labels = nil
	return d.scene.Remove(id)
}

// Update draws space's physics world into d's Scene overlay node (a no-op when !d.Enabled()).
func (d *DebugDrawer) Update(space *Space) error {
	if space == nil || space.IsClosed() {
		return ErrClosed
	}
	return d.UpdateWorld(space.World(), nil)
}

// UpdateReplay draws the current frame of a deterministic 'B3RC' RecPlayer (including any
// recorded spatial queries on that frame) into d's Scene overlay node.
func (d *DebugDrawer) UpdateReplay(player box3d.RecPlayer) error {
	if d == nil || d.scene == nil || d.node == 0 {
		return ErrClosed
	}
	if !player.IsValid() {
		return box3d.ErrInvalidRecPlayer
	}
	pw, err := player.World()
	if err != nil {
		return err
	}
	return d.UpdateWorld(pw, func(dd *box3d.DebugDraw) error {
		return player.DrawFrameQueries(dd, -1, -1)
	})
}

// UpdateWorld draws an arbitrary box3d.World (plus optional extra callbacks onto the same
// box3d.DebugDraw table) into d's Scene overlay node. When !d.Enabled(), UpdateWorld returns nil.
func (d *DebugDrawer) UpdateWorld(world box3d.World, extra func(dd *box3d.DebugDraw) error) error {
	if d == nil || d.scene == nil || d.node == 0 {
		return ErrClosed
	}
	if !d.enabled {
		return nil
	}
	if !world.IsValid() {
		return box3d.ErrInvalidWorld
	}

	d.lines = d.lines[:0]
	d.points = d.points[:0]
	d.labels = d.labels[:0]

	dd := d.buildBox3DDebugDraw()
	if err := world.Draw(&dd, d.opts.MaskBits); err != nil {
		return err
	}
	if extra != nil {
		if err := extra(&dd); err != nil {
			return err
		}
	}

	if err := d.scene.SetNodeOrigin(d.node, d.opts.Origin); err != nil {
		return err
	}
	return d.scene.SetNodeGeometry(d.node, nt3d.Geometry{
		Lines:     d.lines,
		LineWidth: d.opts.LineWidth,
		Points:    d.points,
	})
}

func (d *DebugDrawer) relPos(p box3d.Pos) nt3dmath.Vec3 {
	return nt3dmath.Vec3{
		X: float32(float64(p.X) - d.opts.Origin[0]),
		Y: float32(float64(p.Y) - d.opts.Origin[1]),
		Z: float32(float64(p.Z) - d.opts.Origin[2]),
	}
}

func (d *DebugDrawer) addSegmentPos(p1, p2 box3d.Pos, col color.RGBA) {
	d.addSegmentRel(d.relPos(p1), d.relPos(p2), col)
}

func (d *DebugDrawer) addSegmentRel(a, b nt3dmath.Vec3, col color.RGBA) {
	if len(d.lines)/2 >= maxDebugSegments {
		return
	}
	if !isFiniteNTVec3(a) || !isFiniteNTVec3(b) {
		return
	}
	d.lines = append(d.lines,
		nt3d.Vertex{Position: a, Color: col},
		nt3d.Vertex{Position: b, Color: col},
	)
}

func (d *DebugDrawer) addPointPos(p box3d.Pos, sizePixels float32, col color.RGBA) {
	if len(d.points) >= maxDebugPoints {
		return
	}
	rp := d.relPos(p)
	if !isFiniteNTVec3(rp) {
		return
	}
	rad := d.opts.PointRadiusPixels
	if sizePixels > 0 && isFinite32(sizePixels) {
		rad = min(16.0, max(1.5, sizePixels*0.65))
	}
	d.points = append(d.points, nt3d.Point{
		Position: rp,
		Radius:   rad,
		Color:    col,
	})
}

func (d *DebugDrawer) addOrientedBox(xf box3d.Transform, half box3d.Vec3, col color.RGBA) {
	var pts [8]nt3dmath.Vec3
	for i, c := range unitBoxCorners {
		wp := xf.TransformPoint(box3d.Vec3{X: c.X * half.X, Y: c.Y * half.Y, Z: c.Z * half.Z})
		pts[i] = d.relPos(wp)
	}
	for _, e := range unitBoxEdges {
		d.addSegmentRel(pts[e[0]], pts[e[1]], col)
	}
}

func (d *DebugDrawer) addSphereWire(xf box3d.Transform, radius float32, col color.RGBA) {
	if !(radius > 0) || !isFinite32(radius) {
		return
	}
	const segs = 16
	for i := range segs {
		a0 := float64(i) * (2 * math.Pi / segs)
		a1 := float64(i+1) * (2 * math.Pi / segs)
		c0, s0 := float32(math.Cos(a0))*radius, float32(math.Sin(a0))*radius
		c1, s1 := float32(math.Cos(a1))*radius, float32(math.Sin(a1))*radius

		// Three orthogonal body-rotated meridian rings (XY, XZ, YZ).
		d.addSegmentPos(xf.TransformPoint(box3d.Vec3{X: c0, Y: s0}), xf.TransformPoint(box3d.Vec3{X: c1, Y: s1}), col)
		d.addSegmentPos(xf.TransformPoint(box3d.Vec3{X: c0, Z: s0}), xf.TransformPoint(box3d.Vec3{X: c1, Z: s1}), col)
		d.addSegmentPos(xf.TransformPoint(box3d.Vec3{Y: c0, Z: s0}), xf.TransformPoint(box3d.Vec3{Y: c1, Z: s1}), col)
	}
}

func (d *DebugDrawer) addCapsuleWire(p1, p2 box3d.Pos, radius float32, col color.RGBA) {
	if !(radius > 0) || !isFinite32(radius) {
		return
	}
	c1 := d.relPos(p1)
	c2 := d.relPos(p2)
	axis := c2.Sub(c1)
	axisLen := float32(math.Sqrt(float64(axis.Dot(axis))))

	var u, v nt3dmath.Vec3
	if axisLen > 1e-5 {
		dir := axis.Scale(1.0 / axisLen)
		ref := nt3dmath.Vec3{Z: 1}
		if math.Abs(float64(dir.Z)) > 0.9 {
			ref = nt3dmath.Vec3{X: 1}
		}
		u = dir.Cross(ref).Normalize().Scale(radius)
		v = dir.Cross(u).Normalize().Scale(radius)
	} else {
		u = nt3dmath.Vec3{X: radius}
		v = nt3dmath.Vec3{Y: radius}
	}

	d.addSegmentRel(c1.Add(u), c2.Add(u), col)
	d.addSegmentRel(c1.Sub(u), c2.Sub(u), col)
	d.addSegmentRel(c1.Add(v), c2.Add(v), col)
	d.addSegmentRel(c1.Sub(v), c2.Sub(v), col)

	const segs = 12
	for _, center := range [2]nt3dmath.Vec3{c1, c2} {
		for i := range segs {
			a0 := float32(float64(i) * (2 * math.Pi / segs))
			a1 := float32(float64(i+1) * (2 * math.Pi / segs))
			r0 := center.Add(u.Scale(float32(math.Cos(float64(a0))))).Add(v.Scale(float32(math.Sin(float64(a0)))))
			r1 := center.Add(u.Scale(float32(math.Cos(float64(a1))))).Add(v.Scale(float32(math.Sin(float64(a1)))))
			d.addSegmentRel(r0, r1, col)
		}
	}
}

func (d *DebugDrawer) addAABBWire(b box3d.AABB, col color.RGBA) {
	lo, hi := b.LowerBound, b.UpperBound
	ox, oy, oz := float32(d.opts.Origin[0]), float32(d.opts.Origin[1]), float32(d.opts.Origin[2])
	corners := [8]nt3dmath.Vec3{
		{X: lo.X - ox, Y: lo.Y - oy, Z: lo.Z - oz},
		{X: hi.X - ox, Y: lo.Y - oy, Z: lo.Z - oz},
		{X: hi.X - ox, Y: hi.Y - oy, Z: lo.Z - oz},
		{X: lo.X - ox, Y: hi.Y - oy, Z: lo.Z - oz},
		{X: lo.X - ox, Y: lo.Y - oy, Z: hi.Z - oz},
		{X: hi.X - ox, Y: lo.Y - oy, Z: hi.Z - oz},
		{X: hi.X - ox, Y: hi.Y - oy, Z: hi.Z - oz},
		{X: lo.X - ox, Y: hi.Y - oy, Z: hi.Z - oz},
	}
	for _, e := range unitBoxEdges {
		d.addSegmentRel(corners[e[0]], corners[e[1]], col)
	}
}

func composeBoxLocalTransform(xf box3d.Transform, local box3d.LocalTransform) box3d.Transform {
	return box3d.Transform{
		P: xf.TransformPoint(local.P),
		Q: xf.Q.Mul(local.Q).Normalize(),
	}
}

func (d *DebugDrawer) drawWireShape(wf *debugShapeWire, xf box3d.Transform, col color.RGBA) {
	if wf == nil {
		return
	}
	switch wf.kind {
	case box3d.SphereShape:
		sxf := box3d.Transform{P: xf.TransformPoint(wf.sphere.Center), Q: xf.Q}
		d.addSphereWire(sxf, wf.sphere.Radius, col)
	case box3d.CapsuleShape:
		d.addCapsuleWire(xf.TransformPoint(wf.capsule.Center1), xf.TransformPoint(wf.capsule.Center2), wf.capsule.Radius, col)
	case box3d.HullShape, box3d.MeshShape, box3d.HeightFieldShape:
		for _, seg := range wf.segs {
			d.addSegmentPos(xf.TransformPoint(seg[0]), xf.TransformPoint(seg[1]), col)
		}
	case box3d.CompoundShape:
		children := wf.children
		if len(children) == 0 && !wf.shape.IsZero() {
			compoundDebugMu.RLock()
			children = compoundDebugWires[wf.shape]
			compoundDebugMu.RUnlock()
		}
		for _, ch := range children {
			cxf := composeBoxLocalTransform(xf, ch.xf)
			switch ch.kind {
			case box3d.SphereShape:
				sxf := box3d.Transform{P: cxf.TransformPoint(ch.sphere.Center), Q: cxf.Q}
				d.addSphereWire(sxf, ch.sphere.Radius, col)
			case box3d.CapsuleShape:
				d.addCapsuleWire(cxf.TransformPoint(ch.capsule.Center1), cxf.TransformPoint(ch.capsule.Center2), ch.capsule.Radius, col)
			default:
				for _, seg := range ch.segs {
					d.addSegmentPos(cxf.TransformPoint(seg[0]), cxf.TransformPoint(seg[1]), col)
				}
			}
		}
	}
}

func brightenDebugRGBA(c box3d.HexColor) color.RGBA {
	rgba := HexToRGBA(c, 255)
	if int(rgba.R)+int(rgba.G)+int(rgba.B) < 150 {
		rgba.R = uint8(min(255, int(rgba.R)+85))
		rgba.G = uint8(min(255, int(rgba.G)+85))
		rgba.B = uint8(min(255, int(rgba.B)+85))
	}
	return rgba
}

func (d *DebugDrawer) buildBox3DDebugDraw() box3d.DebugDraw {
	dd := box3d.DefaultDebugDraw()
	dd.DrawingBounds = d.opts.DrawingBounds
	dd.ForceScale = d.opts.ForceScale
	dd.JointScale = d.opts.JointScale
	dd.DrawShapes = d.opts.DrawShapes
	dd.DrawJoints = d.opts.DrawJoints
	dd.DrawJointExtras = d.opts.DrawJointExtras
	dd.DrawAABBs = d.opts.DrawAABBs
	dd.DrawMass = d.opts.DrawMass
	dd.DrawBodyNames = d.opts.DrawBodyNames
	dd.DrawContacts = d.opts.DrawContacts
	dd.DrawGraphColors = d.opts.DrawGraphColors
	dd.DrawContactFeatures = d.opts.DrawContactFeatures
	dd.DrawContactNormals = d.opts.DrawContactNormals
	dd.DrawContactForces = d.opts.DrawContactForces
	dd.DrawFrictionForces = d.opts.DrawFrictionForces
	dd.DrawIslands = d.opts.DrawIslands

	dd.DrawShape = func(userShape any, xf box3d.Transform, col box3d.HexColor) bool {
		wf, _ := userShape.(*debugShapeWire)
		d.drawWireShape(wf, xf, brightenDebugRGBA(col))
		return true
	}
	dd.DrawSegment = func(p1, p2 box3d.Pos, col box3d.HexColor) {
		d.addSegmentPos(p1, p2, brightenDebugRGBA(col))
	}
	dd.DrawPoint = func(p box3d.Pos, size float32, col box3d.HexColor) {
		d.addPointPos(p, size, brightenDebugRGBA(col))
	}
	dd.DrawSphere = func(p box3d.Pos, radius float32, col box3d.HexColor, _ float32) {
		d.addSphereWire(box3d.Transform{P: p, Q: box3d.IdentityQuat()}, radius, brightenDebugRGBA(col))
	}
	dd.DrawCapsule = func(p1, p2 box3d.Pos, radius float32, col box3d.HexColor, _ float32) {
		d.addCapsuleWire(p1, p2, radius, brightenDebugRGBA(col))
	}
	dd.DrawBounds = func(aabb box3d.AABB, col box3d.HexColor) {
		d.addAABBWire(aabb, brightenDebugRGBA(col))
	}
	dd.DrawBox = func(extents box3d.Vec3, xf box3d.Transform, col box3d.HexColor) {
		d.addOrientedBox(xf, extents, brightenDebugRGBA(col))
	}
	axisLen := d.opts.TransformAxisScale
	dd.DrawTransform = func(xf box3d.Transform) {
		d.addSegmentPos(xf.P, xf.TransformPoint(box3d.Vec3{X: axisLen}), color.RGBA{R: 255, G: 85, B: 85, A: 255})
		d.addSegmentPos(xf.P, xf.TransformPoint(box3d.Vec3{Y: axisLen}), color.RGBA{R: 85, G: 255, B: 85, A: 255})
		d.addSegmentPos(xf.P, xf.TransformPoint(box3d.Vec3{Z: axisLen}), color.RGBA{R: 85, G: 155, B: 255, A: 255})
	}
	dd.DrawString = func(p box3d.Pos, text string, col box3d.HexColor) {
		d.labels = append(d.labels, DebugLabel{
			Position:  ToNTVec3FromPos(p),
			PositionD: ToNTVec3dFromPos(p),
			Text:      text,
			Color:     brightenDebugRGBA(col),
		})
	}
	return dd
}
