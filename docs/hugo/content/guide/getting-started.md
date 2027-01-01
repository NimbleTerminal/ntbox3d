---
title: "Getting started"
weight: 10
---

# Getting started

## Install

`ntbox3d` (`nimbleterminal.dev/ntbox3d`) requires Go 1.27 or later (and a C17 compiler for native `box3d-go` builds; `GOOS=js GOARCH=wasm` builds require no C toolchain). On native Linux (`GOOS=linux` with `CGO_ENABLED=1`), pass `-tags=goffi_cgo_dl` (or `-tags=box3d_double,goffi_cgo_dl`) to `go build` and `go test` so `go-webgpu/goffi` links its dynamic loader through CGo alongside `box3d-go` while keeping Vulkan WebGPU intact (`Taskfile.yml` adds this automatically on Linux):

```sh
go get nimbleterminal.dev/ntbox3d@latest
```

`v0.2.0` adds tires and shape buoyancy. It is built on `box3d-go` `v0.2.0`, which wraps Box3D `main` at commit
`804557e` because Box3D has not released its own `0.2.0` yet. `DebugOptions.DrawFrictionForces` is gone, because Box3D no longer draws them.
If you also call `box3d-go` yourself, its [changelog](https://github.com/NimbleTerminal/box3d-go/blob/main/CHANGELOG.md)
lists what changed from `v0.1.0`.

Because Go ignores `replace` directives in imported modules, applications rendering `nt3d` WebGPU frames on native Metal, Vulkan, or in the browser should include `nt3d`'s temporary `wgpu` pin, and `nt3d/widget` (Bubble Tea and `booba` WASM) applications should include `nt3d`'s temporary `ultraviolet` pin, in their own `go.mod` pending upstream adoption:

```go
replace github.com/gogpu/wgpu => github.com/neomantra/wgpu v0.0.0-20261231001708-26d2e1f81ad8
replace github.com/charmbracelet/ultraviolet => github.com/neomantra/ultraviolet v0.0.0-20261231014519-868b075fce4e
```

## Shared conventions

`ntbox3d` bridges [`nt3d`](https://github.com/NimbleTerminal/nt3d), [`nt3d/water`](https://pkg.go.dev/nimbleterminal.dev/nt3d/water), and [`box3d-go`](https://github.com/NimbleTerminal/box3d-go) without coordinate glue:

- **Right-handed Z-up** coordinates: `+Z` is elevation and `DefaultConfig()` configures Earth gravity `nt3dmath.Vec3{X: 0, Y: 0, Z: -9.81}`.
- **SI units**: meters, kilograms, seconds, newtons, newton-meters, and radians.
- **Single-goroutine ownership**: Like `nt3d.Scene`, a `*ntbox3d.Space` is mutated and stepped from a single goroutine (typically your Bubble Tea `Update` loop).

## A first bound scene

Create an `nt3d.Scene`, position your visual geometry nodes, open an `ntbox3d.Space` with `NewSpace`, and bind each `nt3d.NodeID`:

```go
package main

import (
	"fmt"
	"log"

	box3d "nimbleterminal.dev/box3d-go"
	"nimbleterminal.dev/nt3d"
	nt3dmath "nimbleterminal.dev/nt3d/math"
	"nimbleterminal.dev/ntbox3d"
)

func main() {
	scene := nt3d.NewScene()

	// 1. Static floor visual node centered at Z = -0.5 (top face at Z = 0).
	floorGeom, err := nt3d.BuildCuboid(nt3d.Cuboid{Size: nt3dmath.Vec3{X: 20, Y: 20, Z: 1}})
	if err != nil {
		log.Fatal(err)
	}
	floorNode, err := scene.SetGeometry("floor", floorGeom)
	if err != nil {
		log.Fatal(err)
	}
	_ = scene.SetTransform(floorNode, nt3dmath.Translation(nt3dmath.Vec3{Z: -0.5}))

	// 2. Dynamic 1 m crate visual node starting at Z = 3 m.
	crateGeom, err := nt3d.BuildCuboid(nt3d.Cuboid{Size: nt3dmath.Vec3{X: 1, Y: 1, Z: 1}})
	if err != nil {
		log.Fatal(err)
	}
	crateNode, err := scene.SetGeometry("crate", crateGeom)
	if err != nil {
		log.Fatal(err)
	}
	_ = scene.SetTransform(crateNode, nt3dmath.Translation(nt3dmath.Vec3{Z: 3}))

	// 3. Create Space and bind both Scene nodes.
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		log.Fatal(err)
	}
	defer space.Close()

	if _, _, err := space.BindBox(floorNode, ntbox3d.Static, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 10, Y: 10, Z: 0.5}); err != nil {
		log.Fatal(err)
	}
	crate, _, err := space.BindBox(crateNode, ntbox3d.Dynamic, box3d.DefaultShapeDef(), nt3dmath.Vec3{X: 0.5, Y: 0.5, Z: 0.5})
	if err != nil {
		log.Fatal(err)
	}

	// 4. Step 120 ticks at 60 Hz; Scene transforms update automatically.
	for range 120 {
		if err := space.Step(); err != nil {
			log.Fatal(err)
		}
	}

	xf := crate.CurrentTransform()
	fmt.Printf("tick=%d time=%.2fs crate Z=%.3f m\n", space.Tick(), space.Time(), xf.P.Z)
}
```

Always call `space.Close()` when finished so the underlying native/WASI Box3D world is destroyed cleanly.

## Accessing Box3D directly

`ntbox3d` never hides the underlying physics handles:

- `space.World()` returns the `box3d.World` (for `CastRayClosest`, `BodyEventsInto`, `SensorEventsInto`, `ContactEventsInto`, `SetGravity`, etc.).
- `binding.Body()` returns the `box3d.Body` (for `ApplyForce`, `ApplyLinearImpulse`, `SetLinearVelocity`, `ContactData`, attaching additional compound shapes, etc.).

## Where next

- [Scene bindings & interpolation](../bindings-and-interpolation/) covers `Static`, `Kinematic`, and `Dynamic` synchronization, visual scale preservation, and smooth display-rate `InterpolateScene`.
- [Geometry, hulls, meshes & terrain](../geometry-and-terrain/) shows how to generate convex hulls, BVH triangle meshes, and Z-up terrain directly from `nt3d` geometry.
- [Gerstner water & buoyancy](../water-and-buoyancy/) couples `nt3d/water` wave surfaces to dynamic rigid bodies.
