package ntbox3d

import (
	"fmt"
	"math"

	box3d "nimbleterminal.dev/box3d-go"
	"nimbleterminal.dev/nt3d"
	nt3dmath "nimbleterminal.dev/nt3d/math"
)

// zUpHeightFieldQuat is the bit-exact right-handed 120-degree cyclic axis permutation
// quaternion (X, Y, Z) -> (Y, Z, X). Applied to Box3D's local height-field coordinates
// (X = column, Y = height, Z = row) with columns mapped to NT3D Y and rows mapped to
// NT3D X, it places (row, col, height) at Z-up world (X, Y, Z) with +Z upward normals
// and identical quad diagonal splits to nt3d.BuildHeightfield.
var zUpHeightFieldQuat = box3d.Quat{X: 0.5, Y: 0.5, Z: 0.5, W: 0.5}

func appendBoxCorners(dst []box3d.Vec3, b nt3d.Box) ([]box3d.Vec3, error) {
	if !isFiniteNTVec3(b.Min) || !isFiniteNTVec3(b.Size) {
		return nil, box3d.ErrNonFinite
	}
	if b.Size.X < 0 || b.Size.Y < 0 || b.Size.Z < 0 {
		return nil, box3d.ErrInvalidGeometry
	}
	x0, y0, z0 := b.Min.X, b.Min.Y, b.Min.Z
	x1, y1, z1 := x0+b.Size.X, y0+b.Size.Y, z0+b.Size.Z
	return append(dst,
		box3d.Vec3{X: x0, Y: y0, Z: z0},
		box3d.Vec3{X: x1, Y: y0, Z: z0},
		box3d.Vec3{X: x0, Y: y1, Z: z0},
		box3d.Vec3{X: x1, Y: y1, Z: z0},
		box3d.Vec3{X: x0, Y: y0, Z: z1},
		box3d.Vec3{X: x1, Y: y0, Z: z1},
		box3d.Vec3{X: x0, Y: y1, Z: z1},
		box3d.Vec3{X: x1, Y: y1, Z: z1},
	), nil
}

func appendBoxMesh(verts []box3d.Vec3, indices []uint32, b nt3d.Box) ([]box3d.Vec3, []uint32, error) {
	if !isFiniteNTVec3(b.Min) || !isFiniteNTVec3(b.Size) {
		return nil, nil, box3d.ErrNonFinite
	}
	if b.Size.X < 0 || b.Size.Y < 0 || b.Size.Z < 0 {
		return nil, nil, box3d.ErrInvalidGeometry
	}
	if b.Size.X == 0 || b.Size.Y == 0 || b.Size.Z == 0 {
		return verts, indices, nil
	}
	base := uint32(len(verts))
	var err error
	verts, err = appendBoxCorners(verts, b)
	if err != nil {
		return nil, nil, err
	}
	// Outward counterclockwise triangle winding for the 8 corners appended by appendBoxCorners:
	//   0:(x0,y0,z0) 1:(x1,y0,z0) 2:(x0,y1,z0) 3:(x1,y1,z0)
	//   4:(x0,y0,z1) 5:(x1,y0,z1) 6:(x0,y1,z1) 7:(x1,y1,z1)
	indices = append(indices,
		base+0, base+2, base+1, base+1, base+2, base+3, // -Z bottom
		base+4, base+5, base+6, base+5, base+7, base+6, // +Z top
		base+0, base+1, base+4, base+1, base+5, base+4, // -Y front
		base+2, base+6, base+3, base+3, base+6, base+7, // +Y back
		base+0, base+4, base+2, base+2, base+4, base+6, // -X left
		base+1, base+3, base+5, base+3, base+7, base+5, // +X right
	)
	return verts, indices, nil
}

// HullFromGeometry builds a reusable Box3D convex Hull collision asset from g's
// local Vertex positions and procedural Boxes. Pass maxVertices == 0 to use
// box3d.DefaultMaxHullVertices (40). Callers own the returned Hull and should
// call Hull.Destroy when finished (or use Space.BindGeometryHull for one-off bindings).
func HullFromGeometry(g nt3d.Geometry, maxVertices int) (box3d.Hull, error) {
	capHint := len(g.Vertices) + 8*len(g.Boxes)
	if capHint < 4 {
		return box3d.Hull{}, box3d.ErrInvalidGeometry
	}
	if capHint > box3d.MaxHullInputPoints {
		return box3d.Hull{}, box3d.ErrInvalidGeometry
	}
	pts := make([]box3d.Vec3, 0, capHint)
	for _, v := range g.Vertices {
		if !isFiniteNTVec3(v.Position) {
			return box3d.Hull{}, box3d.ErrNonFinite
		}
		pts = append(pts, ToBoxVec3(v.Position))
	}
	for _, b := range g.Boxes {
		var err error
		pts, err = appendBoxCorners(pts, b)
		if err != nil {
			return box3d.Hull{}, err
		}
	}
	return box3d.NewHull(pts, maxVertices)
}

// MeshFromGeometry builds a reusable static triangle-mesh BVH collision asset from g's
// indexed triangles and procedural Boxes using box3d.DefaultMeshDef() (with edge
// adjacency identification enabled). Callers own the returned Mesh and should call
// Mesh.Destroy when no longer needed (or use Space.BindGeometryMesh for one-off bindings).
func MeshFromGeometry(g nt3d.Geometry) (box3d.Mesh, error) {
	return MeshFromGeometryWithDef(g, box3d.DefaultMeshDef())
}

// MeshFromGeometryWithDef builds a static triangle-mesh BVH collision asset from g
// using tuning options (WeldVertices, WeldTolerance, UseMedianSplit, IdentifyEdges,
// MaterialIndices) from baseDef (initialized via box3d.DefaultMeshDef()).
func MeshFromGeometryWithDef(g nt3d.Geometry, baseDef box3d.MeshDef) (box3d.Mesh, error) {
	return MeshFromGeometryWithMaterials(g, baseDef, baseDef.MaterialIndices)
}

// MeshFromGeometryWithMaterials builds a static triangle-mesh BVH collision asset from g
// with an optional per-triangle material index table (len(materialIndices) must equal the
// total triangle count from g.Indices/3 + 12*nonZeroBoxes, or be empty for slot 0).
func MeshFromGeometryWithMaterials(g nt3d.Geometry, baseDef box3d.MeshDef, materialIndices []uint8) (box3d.Mesh, error) {
	if len(g.Indices)%3 != 0 {
		return box3d.Mesh{}, box3d.ErrInvalidGeometry
	}
	vCap := len(g.Vertices) + 8*len(g.Boxes)
	iCap := len(g.Indices) + 36*len(g.Boxes)
	if vCap < 3 || iCap < 3 || vCap > box3d.MaxMeshVertices || iCap/3 > box3d.MaxMeshTriangles {
		return box3d.Mesh{}, box3d.ErrInvalidGeometry
	}

	verts := make([]box3d.Vec3, len(g.Vertices), vCap)
	for i, v := range g.Vertices {
		if !isFiniteNTVec3(v.Position) {
			return box3d.Mesh{}, box3d.ErrNonFinite
		}
		verts[i] = ToBoxVec3(v.Position)
	}

	uVertCount := uint32(len(g.Vertices))
	indices := make([]uint32, len(g.Indices), iCap)
	for i, idx := range g.Indices {
		if idx >= uVertCount {
			return box3d.Mesh{}, box3d.ErrInvalidGeometry
		}
		indices[i] = idx
	}

	for _, b := range g.Boxes {
		var err error
		verts, indices, err = appendBoxMesh(verts, indices, b)
		if err != nil {
			return box3d.Mesh{}, err
		}
	}

	baseDef.Vertices = verts
	baseDef.Indices = indices
	baseDef.MaterialIndices = materialIndices
	return box3d.NewMesh(baseDef)
}

// HeightFieldOptions configures per-cell material slots and hole cutouts (box3d.HeightFieldHole)
// when converting a Z-up nt3d.Heightfield into a Box3D HeightField.
type HeightFieldOptions struct {
	// CellMaterialIndices optionally assigns a material slot (or box3d.HeightFieldHole = 0xFF)
	// to each quad cell (cx, cy) in NT3D's natural XY row-major cell order:
	//   index = cy*(d.NX-1) + cx, for 0 <= cx < d.NX-1 and 0 <= cy < d.NY-1.
	CellMaterialIndices []uint8

	// CellMaterial optionally computes the material slot (or box3d.HeightFieldHole)
	// procedurally for cell (cx, cy) when CellMaterialIndices is empty.
	CellMaterial func(cx, cy int) uint8
}

// HeightFieldFromNT converts a Z-up nt3d.Heightfield (regular XY grid with elevation Z)
// into a Box3D HeightField asset plus the local rigid Transform (position (MinX, MinY, 0)
// and cyclic axis-permutation rotation Quat{0.5, 0.5, 0.5, 0.5}) that places the height
// field's vertices, triangle diagonals, and +Z upward normals identically in Z-up space.
func HeightFieldFromNT(d nt3d.Heightfield) (box3d.HeightField, box3d.Transform, error) {
	return HeightFieldFromNTWithOptions(d, HeightFieldOptions{})
}

// HeightFieldFromNTWithOptions converts a Z-up nt3d.Heightfield into a Box3D HeightField
// with optional per-cell material indices and box3d.HeightFieldHole cutouts.
func HeightFieldFromNTWithOptions(d nt3d.Heightfield, opts HeightFieldOptions) (box3d.HeightField, box3d.Transform, error) {
	return buildScaledHeightFieldFromNT(d, nt3dmath.Vec3{X: 1, Y: 1, Z: 1}, opts)
}

func buildScaledHeightFieldFromNT(d nt3d.Heightfield, scale nt3dmath.Vec3, opts HeightFieldOptions) (box3d.HeightField, box3d.Transform, error) {
	if !isFinite32(d.MinX) || !isFinite32(d.MaxX) || !isFinite32(d.MinY) || !isFinite32(d.MaxY) || !isFiniteNTVec3(scale) {
		return box3d.HeightField{}, box3d.Transform{}, box3d.ErrNonFinite
	}
	if d.NX < 2 || d.NY < 2 || d.NX > box3d.MaxHeightFieldDim || d.NY > box3d.MaxHeightFieldDim {
		return box3d.HeightField{}, box3d.Transform{}, box3d.ErrInvalidGeometry
	}
	if d.MinX >= d.MaxX || d.MinY >= d.MaxY || scale.X <= 0 || scale.Y <= 0 || scale.Z <= 0 {
		return box3d.HeightField{}, box3d.Transform{}, box3d.ErrInvalidGeometry
	}
	n := d.NX * d.NY
	if d.Sampler == nil && len(d.Heights) != n {
		return box3d.HeightField{}, box3d.Transform{}, box3d.ErrInvalidGeometry
	}

	dx := float32(((float64(d.MaxX) - float64(d.MinX)) * float64(scale.X)) / float64(d.NX-1))
	dy := float32(((float64(d.MaxY) - float64(d.MinY)) * float64(scale.Y)) / float64(d.NY-1))

	// Under zUpHeightFieldQuat = (0.5, 0.5, 0.5, 0.5), Box3D local (col*Scale.X, h*Scale.Y, row*Scale.Z)
	// rotates to (row*Scale.Z, col*Scale.X, h*Scale.Y). Thus Box3D columns correspond to NT3D Y
	// (CountX = d.NY, Scale.X = dy) and Box3D rows correspond to NT3D X (CountZ = d.NX, Scale.Z = dx).
	heights := make([]float32, n)
	for y := range d.NY {
		py := float32(float64(d.MinY) + (float64(d.MaxY)-float64(d.MinY))*float64(y)/float64(d.NY-1))
		for x := range d.NX {
			var z float32
			if d.Sampler != nil {
				px := float32(float64(d.MinX) + (float64(d.MaxX)-float64(d.MinX))*float64(x)/float64(d.NX-1))
				z = d.Sampler(px, py)
			} else {
				z = d.Heights[y*d.NX+x]
			}
			if !isFinite32(z) {
				return box3d.HeightField{}, box3d.Transform{}, box3d.ErrNonFinite
			}
			heights[x*d.NY+y] = z
		}
	}

	cellsX := d.NX - 1
	cellsY := d.NY - 1
	cellCount := cellsX * cellsY
	if len(opts.CellMaterialIndices) > 0 && len(opts.CellMaterialIndices) != cellCount {
		return box3d.HeightField{}, box3d.Transform{}, box3d.ErrInvalidGeometry
	}

	hfDef := box3d.DefaultHeightFieldDef()
	hfDef.CountX = d.NY
	hfDef.CountZ = d.NX
	hfDef.Heights = heights
	hfDef.Scale = box3d.Vec3{X: dy, Y: scale.Z, Z: dx}
	if len(opts.CellMaterialIndices) > 0 || opts.CellMaterial != nil {
		hfMats := make([]uint8, cellCount)
		for cy := range cellsY {
			for cx := range cellsX {
				var mat uint8
				if len(opts.CellMaterialIndices) > 0 {
					mat = opts.CellMaterialIndices[cy*cellsX+cx]
				} else {
					mat = opts.CellMaterial(cx, cy)
				}
				hfMats[cx*cellsY+cy] = mat
			}
		}
		hfDef.MaterialIndices = hfMats
	}

	hf, err := box3d.NewHeightField(hfDef)
	if err != nil {
		return box3d.HeightField{}, box3d.Transform{}, err
	}

	localPose := box3d.Transform{
		P: box3d.Pos{
			X: box3d.PosScalar(d.MinX * scale.X),
			Y: box3d.PosScalar(d.MinY * scale.Y),
			Z: 0,
		},
		Q: zUpHeightFieldQuat,
	}
	return hf, localPose, nil
}

// BindCapsule binds node and attaches a capsule collision shape in body-local space.
func (s *Space) BindCapsule(node nt3d.NodeID, mode Mode, shapeDef box3d.ShapeDef, capsule box3d.Capsule) (*Binding, box3d.Shape, error) {
	b, err := s.Bind(node, mode)
	if err != nil {
		return nil, box3d.Shape{}, err
	}
	shape, err := b.body.CreateCapsuleShape(shapeDef, capsule)
	if err != nil {
		_ = s.Unbind(node)
		return nil, box3d.Shape{}, err
	}
	return b, shape, nil
}

func isUnitScale(s nt3dmath.Vec3) bool {
	return math.Abs(float64(s.X-1)) <= 1e-5 &&
		math.Abs(float64(s.Y-1)) <= 1e-5 &&
		math.Abs(float64(s.Z-1)) <= 1e-5
}

// BindHull binds node and attaches hull. If node carries a non-unit visual scale in
// Scene, BindHull automatically bakes that scale into the attached hull shape via
// Body.CreateTransformedHullShape so collision geometry matches the rendered node size.
func (s *Space) BindHull(node nt3d.NodeID, mode Mode, shapeDef box3d.ShapeDef, hull box3d.Hull) (*Binding, box3d.Shape, error) {
	b, err := s.Bind(node, mode)
	if err != nil {
		return nil, box3d.Shape{}, err
	}
	var shape box3d.Shape
	if isUnitScale(b.scale) {
		shape, err = b.body.CreateHullShape(shapeDef, hull)
	} else {
		shape, err = b.body.CreateTransformedHullShape(
			shapeDef,
			hull,
			box3d.Vec3{},
			box3d.IdentityQuat(),
			ToBoxVec3(b.scale),
		)
	}
	if err != nil {
		_ = s.Unbind(node)
		return nil, box3d.Shape{}, err
	}
	return b, shape, nil
}

// BindGeometryHull builds a convex Hull from g (simplified to maxVertices, or 40 when 0),
// binds node with automatic Scene visual-scale baking, and destroys the temporary Hull
// handle once Box3D has interned it into the world hull database.
func (s *Space) BindGeometryHull(node nt3d.NodeID, mode Mode, shapeDef box3d.ShapeDef, g nt3d.Geometry, maxVertices int) (*Binding, box3d.Shape, error) {
	hull, err := HullFromGeometry(g, maxVertices)
	if err != nil {
		return nil, box3d.Shape{}, err
	}
	defer func() { _ = hull.Destroy() }()
	return s.BindHull(node, mode, shapeDef, hull)
}

// BindMesh binds node as a Static rigid body and attaches mesh, automatically passing
// node's Scene visual scale as the per-instance mesh collision scale.
func (s *Space) BindMesh(node nt3d.NodeID, shapeDef box3d.ShapeDef, mesh box3d.Mesh) (*Binding, box3d.Shape, error) {
	b, err := s.Bind(node, Static)
	if err != nil {
		return nil, box3d.Shape{}, err
	}
	shape, err := b.body.CreateMeshShape(shapeDef, mesh, ToBoxVec3(b.scale))
	if err != nil {
		_ = s.Unbind(node)
		return nil, box3d.Shape{}, err
	}
	return b, shape, nil
}

// BindGeometryMesh builds a static triangle-mesh BVH from g and attaches it to node
// as a Static rigid body (automatically applying node's Scene visual scale). The
// underlying BVH memory is refcounted by box3d-go and released automatically when
// the shape/binding is unbound or Space.Close is called.
func (s *Space) BindGeometryMesh(node nt3d.NodeID, shapeDef box3d.ShapeDef, g nt3d.Geometry) (*Binding, box3d.Shape, error) {
	mesh, err := MeshFromGeometry(g)
	if err != nil {
		return nil, box3d.Shape{}, err
	}
	defer func() { _ = mesh.Destroy() }()
	return s.BindMesh(node, shapeDef, mesh)
}

func mulQuat(a, b box3d.Quat) box3d.Quat {
	q := box3d.Quat{
		X: a.W*b.X + a.X*b.W + a.Y*b.Z - a.Z*b.Y,
		Y: a.W*b.Y - a.X*b.Z + a.Y*b.W + a.Z*b.X,
		Z: a.W*b.Z + a.X*b.Y - a.Y*b.X + a.Z*b.W,
		W: a.W*b.W - a.X*b.X - a.Y*b.Y - a.Z*b.Z,
	}
	nt := ToNTQuat(q).Normalize()
	return ToBoxQuat(nt)
}

func rotateVec(q box3d.Quat, v nt3dmath.Vec3) nt3dmath.Vec3 {
	m := RigidMat4(box3d.Pos{}, q)
	return m.Direction(v)
}

// BindHeightField converts a Z-up nt3d.Heightfield into a compressed static Box3D
// HeightField shape bound to node, composing node's Scene world transform and visual
// scale with Box3D's local height-field frame without altering node's Scene transform.
func (s *Space) BindHeightField(node nt3d.NodeID, shapeDef box3d.ShapeDef, d nt3d.Heightfield) (*Binding, box3d.Shape, error) {
	return s.BindHeightFieldWithOptions(node, shapeDef, d, HeightFieldOptions{})
}

// BindHeightFieldWithOptions converts a Z-up nt3d.Heightfield with optional per-cell
// material slots and box3d.HeightFieldHole cutouts into a static Box3D HeightField shape bound to node.
func (s *Space) BindHeightFieldWithOptions(node nt3d.NodeID, shapeDef box3d.ShapeDef, d nt3d.Heightfield, opts HeightFieldOptions) (*Binding, box3d.Shape, error) {
	if s.closed {
		return nil, box3d.Shape{}, ErrClosed
	}
	if node == nt3d.Root {
		return nil, box3d.Shape{}, ErrRootNode
	}
	if _, exists := s.bindings[node]; exists {
		return nil, box3d.Shape{}, fmt.Errorf("%w: node %d", ErrNodeAlreadyBound, node)
	}
	world64, ok := s.scene.NodeWorldTransform(node)
	if !ok {
		return nil, box3d.Shape{}, fmt.Errorf("%w: node %d", ErrUnknownNode, node)
	}
	snap, _ := s.scene.Node(node)

	nodeXF, nodeScale, err := decomposeMat4d(world64)
	if err != nil {
		return nil, box3d.Shape{}, err
	}

	hf, localPose, err := buildScaledHeightFieldFromNT(d, nodeScale, opts)
	if err != nil {
		return nil, box3d.Shape{}, err
	}
	defer func() { _ = hf.Destroy() }()

	offsetWorld := rotateVec(nodeXF.Q, ToNTVec3FromPos(localPose.P))
	bodyDef := box3d.DefaultBodyDef()
	bodyDef.Type = box3d.StaticBody
	bodyDef.Position = box3d.Pos{
		X: nodeXF.P.X + box3d.PosScalar(offsetWorld.X),
		Y: nodeXF.P.Y + box3d.PosScalar(offsetWorld.Y),
		Z: nodeXF.P.Z + box3d.PosScalar(offsetWorld.Z),
	}
	bodyDef.Rotation = mulQuat(nodeXF.Q, localPose.Q)

	body, err := s.world.CreateBody(bodyDef)
	if err != nil {
		return nil, box3d.Shape{}, err
	}
	shape, err := body.CreateHeightFieldShape(shapeDef, hf)
	if err != nil {
		_ = body.Destroy()
		return nil, box3d.Shape{}, err
	}

	bodyXF := box3d.Transform{P: bodyDef.Position, Q: bodyDef.Rotation}
	b := &Binding{
		space:     s,
		node:      node,
		body:      body,
		mode:      Static,
		scale:     nodeScale,
		prevPose:  bodyXF,
		currPose:  bodyXF,
		trueLocal: snap.Local,
	}
	s.bindings[node] = b
	s.byBody[body] = b
	s.ordered = append(s.ordered, b)
	_ = body.SetUserData(b)
	if snap.Name != "" {
		_ = body.SetName(snap.Name)
	}
	return b, shape, nil
}

// CompoundPart describes one sub-geometry (convex hull or triangle mesh) inside a static
// Box3D Compound asset built via CompoundFromParts.
type CompoundPart struct {
	Geometry        nt3d.Geometry
	Transform       nt3dmath.Mat4 // zero Mat4 is treated as nt3dmath.Identity()
	AsHull          bool          // true builds a convex Hull; false builds a static triangle Mesh
	MaxHullVertices int           // used when AsHull is true (0 uses box3d.DefaultMaxHullVertices)
	MaterialIndices []uint8       // optional per-triangle material indices when AsHull is false
	Materials       []box3d.SurfaceMaterial
}

// CompoundFromParts builds a reusable, byte-serializable static Box3D Compound BVH asset
// from one or more nt3d.Geometry parts, baking any per-part visual scale from part.Transform
// and releasing all intermediate Hull/Mesh handles once deep-cloned into the Compound.
func CompoundFromParts(parts []CompoundPart) (box3d.Compound, error) {
	if len(parts) == 0 || len(parts) > box3d.MaxCompoundChildren {
		return box3d.Compound{}, ErrInvalidConfig
	}

	var tempHulls []box3d.Hull
	var tempMeshes []box3d.Mesh
	defer func() {
		for _, h := range tempHulls {
			_ = h.Destroy()
		}
		for _, m := range tempMeshes {
			_ = m.Destroy()
		}
	}()

	var cdef box3d.CompoundDef
	for _, part := range parts {
		m := part.Transform
		if m == (nt3dmath.Mat4{}) {
			m = nt3dmath.Identity()
		}
		xf, scale, err := DecomposeMat4(m)
		if err != nil {
			return box3d.Compound{}, err
		}
		localXF := box3d.LocalTransform{
			P: xf.P.Vec3(),
			Q: xf.Q,
		}

		if part.AsHull {
			if len(part.Materials) > 1 {
				return box3d.Compound{}, ErrInvalidConfig
			}
			h, err := HullFromGeometry(part.Geometry, part.MaxHullVertices)
			if err != nil {
				return box3d.Compound{}, err
			}
			tempHulls = append(tempHulls, h)
			if !isUnitScale(scale) {
				sh, err := h.CloneTransformed(box3d.IdentityLocalTransform(), ToBoxVec3(scale))
				if err != nil {
					return box3d.Compound{}, err
				}
				tempHulls = append(tempHulls, sh)
				h = sh
			}
			mat := box3d.DefaultSurfaceMaterial()
			if len(part.Materials) == 1 {
				mat = part.Materials[0]
			}
			cdef.Hulls = append(cdef.Hulls, box3d.CompoundHullDef{
				Hull:      h,
				Transform: localXF,
				Material:  mat,
			})
			continue
		}

		mesh, err := MeshFromGeometryWithMaterials(part.Geometry, box3d.DefaultMeshDef(), part.MaterialIndices)
		if err != nil {
			return box3d.Compound{}, err
		}
		tempMeshes = append(tempMeshes, mesh)

		mdef := box3d.DefaultCompoundMeshDef(mesh)
		mdef.Transform = localXF
		mdef.Scale = ToBoxVec3(scale)
		if len(part.Materials) > 0 {
			mdef.Materials = part.Materials
		}
		cdef.Meshes = append(cdef.Meshes, mdef)
	}

	return box3d.NewCompound(cdef)
}

// BindCompound binds node as a Static rigid body (requiring unit Scene visual scale on node;
// bake per-part scales inside the Compound) and attaches compound, registering its child
// wireframes automatically for DebugDrawer rendering.
func (s *Space) BindCompound(node nt3d.NodeID, shapeDef box3d.ShapeDef, compound box3d.Compound) (*Binding, box3d.Shape, error) {
	b, err := s.Bind(node, Static)
	if err != nil {
		return nil, box3d.Shape{}, err
	}
	if !isUnitScale(b.scale) {
		_ = s.Unbind(node)
		return nil, box3d.Shape{}, fmt.Errorf("%w: BindCompound requires unit Scene node scale; bake part scales in Compound", ErrInvalidConfig)
	}
	shape, err := b.body.CreateCompoundShape(shapeDef, compound)
	if err != nil {
		_ = s.Unbind(node)
		return nil, box3d.Shape{}, err
	}
	registerCompoundDebugWire(shape, compound)
	return b, shape, nil
}

// BindCompoundParts builds a static Compound BVH from parts, binds node as a Static rigid
// body with compound collision and DebugDrawer wireframe support, and releases the standalone
// Compound handle once retained by the world shape.
func (s *Space) BindCompoundParts(node nt3d.NodeID, shapeDef box3d.ShapeDef, parts []CompoundPart) (*Binding, box3d.Shape, error) {
	comp, err := CompoundFromParts(parts)
	if err != nil {
		return nil, box3d.Shape{}, err
	}
	defer func() { _ = comp.Destroy() }()
	return s.BindCompound(node, shapeDef, comp)
}
