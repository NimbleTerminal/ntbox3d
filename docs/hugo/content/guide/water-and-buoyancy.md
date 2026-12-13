---
title: "Gerstner water & buoyancy"
weight: 40
---

# Gerstner water & buoyancy

`nt3d/water` (`nimbleterminal.dev/nt3d/water`) provides analytic directional Gerstner wave surfaces (`*nt3dwater.WaveSurface`, including boat wakes and disturbances) and multi-probe Archimedes watercraft models (`*nt3dwater.BuoyantHull`). `ntbox3d` couples those hydrodynamic loads directly to Box3D rigid bodies so boats and floating cargo pitch, roll, plane, and collide physically with piers, buoys, shore terrain, and each other.

## Attaching a `WaveSurface` and `BuoyantHull`

1. Configure a default `nt3dwater.Surface` on `Space` via `space.SetWaterSurface(waves)` (or pass a per-binding surface override to `AttachBuoyantHull`).
2. Bind your watercraft or floating crate as an `ntbox3d.Dynamic` body.
3. Construct an `*nt3dwater.BuoyantHull` with probe offsets relative to the body's center of mass and call `binding.AttachBuoyantHull(buoyHull, nil)`:

```go
waves, err := nt3dwater.NewWaveSurface([]nt3dwater.GerstnerWave{
	{Direction: nt3dmath.Vec3{X: 1, Y: 0.3}, Wavelength: 4.5, Amplitude: 0.20},
	{Direction: nt3dmath.Vec3{X: -0.3, Y: 1}, Wavelength: 2.7, Amplitude: 0.09, Phase: 1.1},
}, 9.81)
if err != nil {
	return err
}
space.SetWaterSurface(waves)

// 80 kg, 1.5 x 0.7 x 0.23 m hull bound to a Dynamic Scene node:
hullDef := box3d.DefaultShapeDef()
hullDef.Density = float32(80.0 / (1.5 * 0.7 * 0.23))
craft, _, err := space.BindBox(craftNode, ntbox3d.Dynamic, hullDef, nt3dmath.Vec3{X: 0.75, Y: 0.35, Z: 0.115})
if err != nil {
	return err
}

cellVol := float32(1.5 * 0.7 * 0.23 / 4.0)
buoyHull, err := nt3dwater.NewBuoyantHull(nt3dwater.BuoyantHullConfig{
	Density:            1000,
	Gravity:            9.81,
	DragArea:           nt3dmath.Vec3{X: 0.10, Y: 0.35, Z: 1.05},
	DragCoefficient:    nt3dmath.Vec3{X: 0.55, Y: 1.20, Z: 1.20},
	LinearDrag:         nt3dmath.Vec3{X: 20, Y: 120, Z: 3500},
	PlaningCoefficient: 0.35,
	PlaningSpeed:       2.0,
	Points: []nt3dwater.BuoyancyPoint{
		{Position: nt3dmath.Vec3{X: 0.55, Y: 0.24, Z: 0}, Volume: cellVol, Height: 0.23, PlaningArea: 0.20},
		{Position: nt3dmath.Vec3{X: 0.55, Y: -0.24, Z: 0}, Volume: cellVol, Height: 0.23, PlaningArea: 0.20},
		{Position: nt3dmath.Vec3{X: -0.55, Y: 0.24, Z: 0}, Volume: cellVol, Height: 0.23, PlaningArea: 0.20},
		{Position: nt3dmath.Vec3{X: -0.55, Y: -0.24, Z: 0}, Volume: cellVol, Height: 0.23, PlaningArea: 0.20},
	},
})
if err != nil {
	return err
}
if err := craft.AttachBuoyantHull(buoyHull, nil); err != nil {
	return err
}
```

## How hydrodynamic forces are applied

On every `Space.Step()` (at simulation timestamp `space.Time()`):

1. `WaterBodyState(body)` snapshots the rigid body's **true world center of mass** (`body.WorldCenterOfMass()`), unit orientation, linear velocity, and angular velocity into an `nt3dwater.BodyState`, storing the center of mass in `BodyState.Origin` (`[3]float64`) alongside a zero-translation unit rotation `Transform`. Using `WorldCenterOfMass()` keeps probe lever arms accurate on compound bodies with offset shapes, while `BodyState.Origin` preserves sub-millimeter probe spacing even at planetary `-tags=box3d_double` coordinates (~25,000 km).
2. `hull.Forces(surface, state, time)` computes Archimedes displaced-volume buoyancy, quadratic + linear water drag, and high-speed hydrodynamic planing lift and torque.
3. Gravity is **not** applied a second time by the water adapter because Box3D integrates world gravity directly.
4. Non-zero `loads.Force` and `loads.Torque` are applied via `Body.ApplyForceToCenter` and `Body.ApplyTorque`. When a hull is completely dry (`Force == 0` and `Torque == 0`, e.g., a crate resting on a pier), sleeping bodies remain asleep until a wave reaches at least one probe.

## Telemetry & standalone `ApplyBuoyantHull`

- After each `Space.Step()`, inspect `loads := craft.LastWaterForces()` (`loads.WetPoints`, `loads.WetFraction`, `loads.SubmergedVolume`, `loads.Buoyancy`, `loads.Drag`, `loads.Planing`, `loads.Force`, `loads.Torque`) to drive HUD gauges, wake emitters, or splash effects.
- If you manage a `box3d.World` directly without `ntbox3d.Space`, you can still use `ntbox3d.WaterBodyState(body)` and `ntbox3d.ApplyBuoyantHull(body, hull, surface, simTime)` standalone on any `box3d.DynamicBody`.
