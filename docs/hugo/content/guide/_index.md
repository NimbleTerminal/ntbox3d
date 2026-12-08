---
title: "Guide"
weight: 10
bookToC: false
---

# User Guide

How to bind `nt3d.Scene` nodes to Box3D rigid bodies, build collision meshes and terrain from `nt3d` geometry, simulate buoyant watercraft on Gerstner waves, and run the 3D demos.

- [Getting started](getting-started/) — coordinate conventions, creating a `Space`, binding static and dynamic nodes, and stepping an `nt3d.Scene`.
- [Scene bindings & interpolation](bindings-and-interpolation/) — `Static`, `Kinematic`, and `Dynamic` modes, parent hierarchies, visual scale preservation, fixed-timestep loops, and `Space.InterpolateScene`.
- [Geometry, hulls, meshes & terrain](geometry-and-terrain/) — converting `nt3d.Geometry` and `nt3d.Heightfield` into Box3D convex hulls, edge-classified BVH triangle meshes, and Z-up terrain height fields.
- [Gerstner water & buoyancy](water-and-buoyancy/) — coupling `nt3d/water` wave surfaces and `BuoyantHull` probes to Box3D rigid bodies and inspecting `LastWaterForces`.
- [Interactive 3D demos](demos/) — running and exploring **Wave Harbor** and **Terrain Playground** in Kitty terminals and in the browser.
- [Architecture & development](architecture-and-development/) — package file map, two-phase `Step()` invariants, native CGo and Node.js WebAssembly testing, and Pages builds.
