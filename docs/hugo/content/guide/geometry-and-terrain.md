---
title: "Geometry, hulls, meshes & terrain"
weight: 30
---

# Geometry, hulls, meshes & terrain

`ntbox3d` provides direct primitive binders alongside converters that turn `nt3d.Geometry` and `nt3d.Heightfield` values into Box3D collision assets.

## Analytic primitives

```go
sdef := box3d.DefaultShapeDef()

// Centered box with explicit physical half-extents in meters:
crate, boxShape, err := space.BindBox(crateNode, ntbox3d.Dynamic, sdef, nt3dmath.Vec3{X: 0.5, Y: 0.4, Z: 0.3})

// Centered sphere of radius meters:
ball, sphereShape, err := space.BindSphere(ballNode, ntbox3d.Dynamic, sdef, 0.45)

// Arbitrary local capsule (e.g. vertical Z-axis capsule via box3d.NewCapsuleZ):
pill, capShape, err := space.BindCapsule(pillNode, ntbox3d.Dynamic, sdef, box3d.NewCapsuleZ(0.25, 1.0))
```

Note that `BindBox`, `BindSphere`, and `BindCapsule` take explicit physical dimensions in meters. If you scaled a unit `1×1×1` render cube by `(2, 3, 1)` in `nt3d.Scene`, pass physical half-extents `{X: 1.0, Y: 1.5, Z: 0.5}` to `BindBox`.

## Convex hulls from `nt3d.Geometry`

`HullFromGeometry(geom, maxVertices)` extracts both `geom.Vertices` and the 8 corners of any procedural `geom.Boxes` and computes a simplified 3D Quickhull polyhedron (`maxVertices = 0` uses `box3d.DefaultMaxHullVertices = 40`).

Unlike `BindBox`, **`BindHull` and `BindGeometryHull` automatically bake the bound `nt3d.Scene` node's visual scale into the collision hull** via `Body.CreateTransformedHullShape`:

```go
coneGeom, _ := nt3d.BuildCylinder(nt3d.Cylinder{BottomRadius: 0.5, TopRadius: 0, Height: 1.2, Segments: 20})

// Reusable hull stamped onto multiple differently scaled Scene nodes:
coneHull, err := ntbox3d.HullFromGeometry(coneGeom, 0)
if err != nil {
	return err
}
defer coneHull.Destroy()

for _, node := range coneNodes {
	// Even if each node has non-uniform visual scale in Scene, BindHull bakes
	// node's scale into that body's convex collision hull automatically!
	if _, _, err := space.BindHull(node, ntbox3d.Dynamic, sdef, coneHull); err != nil {
		return err
	}
}
```

For a single node, `space.BindGeometryHull(node, mode, sdef, geom, 0)` builds the hull, binds the node, and destroys the temporary asset handle in one call.

## Static triangle meshes & multi-material tables

Concave static architecture—chutes, bowls, ramps, docks, and loaded `.obj` / `.stl` / `.glb` props—can be bound directly as BVH-accelerated static triangle meshes with internal smooth edge classification enabled:

```go
// One-step static mesh binding (automatically applies node's Scene visual scale):
chuteBinding, chuteShape, err := space.BindGeometryMesh(chuteNode, box3d.DefaultShapeDef(), chuteGeom)
```

To assign per-triangle surface materials (distinct friction, restitution, rolling resistance, or `UserMaterialID`), build the mesh with `MeshFromGeometryWithMaterials(geom, box3d.DefaultMeshDef(), triMaterialIndices)` and supply the corresponding `ShapeDef.Materials` slice when calling `space.BindMesh(node, sdef, mesh)`.

## Z-up terrain height fields (`nt3d.Heightfield`) & holes

In `nt3d`, `nt3d.BuildHeightfield(hf)` builds a regular Z-up terrain mesh over `[MinX, MaxX] × [MinY, MaxY]` with `NX × NY` samples and `+Z` elevation (from either `hf.Heights` or `hf.Sampler`).

Box3D's native `b3HeightFieldDef`, by contrast, uses local `(X = column, Y = height, Z = row)`. `ntbox3d.BindHeightField` and `BindHeightFieldWithOptions` bridge the two frames seamlessly without altering your terrain node's render transform in `nt3d.Scene`:

```go
hfSpec := nt3d.Heightfield{
	NX:   65,
	NY:   65,
	MinX: -16, MaxX: 16,
	MinY: -16, MaxY: 16,
	Sampler: func(x, y float32) float32 {
		return 1.2 * float32(math.Sin(float64(x)*0.25)*math.Cos(float64(y)*0.25))
	},
}

terrainGeom, _ := nt3d.BuildHeightfield(hfSpec)
terrainNode, _ := scene.SetGeometry("terrain", terrainGeom)

roadMat := box3d.DefaultSurfaceMaterial()
roadMat.Friction = 1.4
roadMat.UserMaterialID = 1
sandMat := box3d.DefaultSurfaceMaterial()
sandMat.Friction = 0.75
sandMat.UserMaterialID = 2

sdef := box3d.DefaultShapeDef()
sdef.Materials = []box3d.SurfaceMaterial{roadMat, sandMat}

// Assign per-cell material slots or box3d.HeightFieldHole (0xFF) cutouts in NT3D (cx, cy) cell coordinates:
_, _, err := space.BindHeightFieldWithOptions(terrainNode, sdef, hfSpec, ntbox3d.HeightFieldOptions{
	CellMaterial: func(cx, cy int) uint8 {
		if cx == 32 && cy == 32 {
			return box3d.HeightFieldHole // open pit cutout
		}
		if cy >= 28 && cy <= 36 {
			return 0 // high-grip road
		}
		return 1 // sandy shoulder
	},
})
```

Under the hood, `HeightFieldFromNTWithOptions` transposes `nt3d` `(cx, cy)` vertices and quad cell indices into Box3D columns/rows and applies the bit-exact right-handed `120°` cyclic axis permutation quaternion `Quat{X: 0.5, Y: 0.5, Z: 0.5, W: 0.5}`, preserving any translation, rotation, and positive scale on `terrainNode`.

## Byte-serializable static `Compound` assemblies

When a static structure combines multiple convex pillars, lintel beams, and detail meshes, `CompoundFromParts` packs them into a single deduplicated Box3D `Compound` BVH asset (which can also be serialized to disk or embedded via `Compound.Bytes()` and reloaded with `box3d.LoadCompoundFromBytes`):

```go
comp, err := ntbox3d.CompoundFromParts([]ntbox3d.CompoundPart{
	{Geometry: unitCube, Transform: nt3dmath.TRS(nt3dmath.Vec3{Y: -1.8, Z: 1.4}, nt3dmath.QuatIdentity(), nt3dmath.Vec3{X: 0.5, Y: 0.5, Z: 2.8}), AsHull: true},
	{Geometry: unitCube, Transform: nt3dmath.TRS(nt3dmath.Vec3{Y: +1.8, Z: 1.4}, nt3dmath.QuatIdentity(), nt3dmath.Vec3{X: 0.5, Y: 0.5, Z: 2.8}), AsHull: true},
	{Geometry: archBeam, Transform: nt3dmath.Translation(nt3dmath.Vec3{Z: 2.8}), AsHull: false},
})
if err != nil {
	return err
}
defer comp.Destroy()

// Optional: serialize & reload across runs without rebuilding BVHs:
blob, _ := comp.Bytes()
loaded, _ := box3d.LoadCompoundFromBytes(blob)
defer loaded.Destroy()

_, _, err = space.BindCompound(archNode, box3d.DefaultShapeDef(), loaded)
```

For one-step binding without managing a standalone `Compound` handle, call `space.BindCompoundParts(node, sdef, parts)`. Both `BindCompound` and `BindCompoundParts` automatically register every child hull, mesh, sphere, and capsule wireframe for `DebugDrawer`.
