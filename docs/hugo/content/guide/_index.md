---
title: "Guide"
weight: 10
bookToC: false
---

# User Guide

How to bind `nt3d.Scene` nodes to Box3D rigid bodies, build collision meshes, terrain, and compounds from `nt3d` geometry, connect world-space joints and 3D character controllers, render `World.Draw` and `'B3RC'` replays, simulate buoyant watercraft on Gerstner waves, and run the 3D demos.

- [Getting started](getting-started/) — coordinate conventions, creating a `Space`, binding static and dynamic nodes, and stepping an `nt3d.Scene`.
- [Scene bindings & interpolation](bindings-and-interpolation/) — `Static`, `Kinematic`, and `Dynamic` modes, `Binding.SetMode`, O(1) handle/picking lookups, `-tags=box3d_double` + `NodeOrigin` large worlds, and `Space.InterpolateScene`.
- [Geometry, hulls, meshes & terrain](geometry-and-terrain/) — converting `nt3d.Geometry` and `nt3d.Heightfield` into Box3D convex hulls, multi-material BVH meshes, hole-enabled Z-up terrain height fields, and byte-serializable static `Compound` assets.
- [Joints, CharacterMover & 3D debug](joints-mover-and-debug/) — world-space `Connect*` joint builders, vehicles on `AttachTire` wheels, 3D capsule `CharacterMover`, and `DebugDrawer` overlays for `World.Draw` and deterministic `'B3RC'` `RecPlayer` scrubbing.
- [Gerstner water & buoyancy](water-and-buoyancy/) — coupling `nt3d/water` wave surfaces to Box3D rigid bodies with `BuoyantHull` probes or Box3D shape buoyancy, and inspecting `LastWaterForces`.
- [Interactive 3D demos](demos/) — running and exploring **Wave Harbor**, **Terrain Playground**, **Off-Road Rover**, and **Character & Replay Arena** in Kitty terminals and in the browser.
- [Architecture & development](architecture-and-development/) — package file map, two-phase `Step()` invariants, single & `box3d_double` native CGo and Node.js WebAssembly testing, and Pages builds.
