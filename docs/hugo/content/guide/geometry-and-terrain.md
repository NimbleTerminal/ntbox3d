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
coneGeom, _ := nt3d.BuildCone(nt3d.Cone{Radius: 0.5, Height: 1.2, Segments: 20})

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

## Static triangle meshes from `nt3d.Geometry`

Concave static architecture—chutes, bowls, ramps, docks, and loaded `.obj` / `.stl` / `.glb` props—can be bound directly as BVH-accelerated static triangle meshes with internal smooth edge classification enabled:

```go
// One-step static mesh binding (automatically applies node's Scene visual scale):
chuteBinding, chuteShape, err := space.BindGeometryMesh(chuteNode, box3d.DefaultShapeDef(), chuteGeom)
```

If multiple static nodes share the same unscaled `nt3d.Geometry` (potentially at different per-node visual scales), build the BVH once with `MeshFromGeometry(geom)` (or `MeshFromGeometryWithDef(geom, customMeshDef)`) and call `space.BindMesh(node, sdef, mesh)` for each instance. Because `box3d-go` reference-counts `Mesh` assets, `mesh.Destroy()` can be deferred right after binding.

## Z-up terrain height fields (`nt3d.Heightfield`)

In `nt3d`, `nt3d.BuildHeightfield(hf)` builds a regular Z-up terrain mesh over `[MinX, MaxX] × [MinY, MaxY]` with `Cols × Rows` samples and `+Z` elevation (from either `hf.Heights` or `hf.Sampler`).

Box3D's native `b3HeightFieldDef`, by contrast, uses local `(X = column, Y = height, Z = row)`. `ntbox3d.BindHeightField` bridges the two frames seamlessly without altering your terrain node's render transform in `nt3d.Scene`:

```go
hfSpec := nt3d.Heightfield{
	Cols: 65,
	Rows: 65,
	MinX: -16, MaxX: 16,
	MinY: -16, MaxY: 16,
	Sampler: func(x, y float32) float32 {
		return 1.2 * float32(math.Sin(float64(x)*0.25)*math.Cos(float64(y)*0.25))
	},
}

terrainGeom, err := nt3d.BuildHeightfield(hfSpec)
if err != nil {
	return err
}
terrainNode, err := scene.SetGeometry("terrain", terrainGeom)
if err != nil {
	return err
}

// Binds a compressed Box3D HeightField whose vertices, quad diagonal splits,
// and +Z surface normals match nt3d.BuildHeightfield bit-for-bit:
terrainBinding, terrainShape, err := space.BindHeightField(terrainNode, box3d.DefaultShapeDef(), hfSpec)
```

Under the hood, `HeightFieldFromNT` transposes `nt3d` `(row = X, col = Y)` samples into Box3D columns/rows and applies the bit-exact right-handed `120°` cyclic axis permutation quaternion `Quat{X: 0.5, Y: 0.5, Z: 0.5, W: 0.5}`, preserving any translation, rotation, and positive scale on `terrainNode`.
