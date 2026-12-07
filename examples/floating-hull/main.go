package main

import (
	"fmt"
	"log"
	"math"

	box3d "nimbleterminal.dev/box3d-go"
	"nimbleterminal.dev/nt3d"
	nt3dmath "nimbleterminal.dev/nt3d/math"
	nt3dwater "nimbleterminal.dev/nt3d/water"
	"nimbleterminal.dev/ntbox3d"
)

func main() {
	scene := nt3d.NewScene()
	space, err := ntbox3d.NewSpace(scene, ntbox3d.DefaultConfig())
	if err != nil {
		log.Fatalf("NewSpace: %v", err)
	}
	defer space.Close()

	// Three-component Gerstner wave spectrum in Z-up meters/seconds.
	waves, err := nt3dwater.NewWaveSurface([]nt3dwater.GerstnerWave{
		{Direction: nt3dmath.Vec3{X: 1, Y: 0.3}, Wavelength: 4.5, Amplitude: 0.20},
		{Direction: nt3dmath.Vec3{X: -0.3, Y: 1}, Wavelength: 2.7, Amplitude: 0.09, Phase: 1.1},
		{Direction: nt3dmath.Vec3{X: 0.7, Y: -1}, Wavelength: 1.4, Amplitude: 0.035, Phase: 2.4},
	}, 9.81)
	if err != nil {
		log.Fatalf("NewWaveSurface: %v", err)
	}
	space.SetWaterSurface(waves)

	// Static dock wall at X = 4.5 m (front face at X = 4.0 m).
	dockMesh, err := nt3d.BuildCuboid(nt3d.Cuboid{Size: nt3dmath.Vec3{X: 1.0, Y: 6.0, Z: 3.0}})
	if err != nil {
		log.Fatalf("BuildCuboid(dock): %v", err)
	}
	dockNode, err := scene.SetGeometry("dock", dockMesh)
	if err != nil {
		log.Fatalf("SetGeometry(dock): %v", err)
	}
	if err := scene.SetTransform(dockNode, nt3dmath.Translation(nt3dmath.Vec3{X: 4.5})); err != nil {
		log.Fatalf("SetTransform(dock): %v", err)
	}
	dockDef := box3d.DefaultShapeDef()
	dockDef.Restitution = 0.35
	if _, _, err := space.BindBox(dockNode, ntbox3d.Static, dockDef, nt3dmath.Vec3{X: 0.5, Y: 3.0, Z: 1.5}); err != nil {
		log.Fatalf("BindBox(dock): %v", err)
	}

	// 80 kg, 1.5 x 0.7 x 0.23 m 4-probe water craft synced to an nt3d.Scene cuboid node.
	hullMesh, err := nt3d.BuildCuboid(nt3d.Cuboid{Size: nt3dmath.Vec3{X: 1.5, Y: 0.7, Z: 0.23}})
	if err != nil {
		log.Fatalf("BuildCuboid(hull): %v", err)
	}
	hullNode, err := scene.SetGeometry("hull", hullMesh)
	if err != nil {
		log.Fatalf("SetGeometry(hull): %v", err)
	}
	if err := scene.SetTransform(hullNode, nt3dmath.Translation(nt3dmath.Vec3{Z: 0.25})); err != nil {
		log.Fatalf("SetTransform(hull): %v", err)
	}

	hullShape := box3d.DefaultShapeDef()
	hullShape.Density = float32(80.0 / (1.5 * 0.7 * 0.23))
	hullShape.Restitution = 0.35
	craft, _, err := space.BindBox(hullNode, ntbox3d.Dynamic, hullShape, nt3dmath.Vec3{X: 0.75, Y: 0.35, Z: 0.115})
	if err != nil {
		log.Fatalf("BindBox(hull): %v", err)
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
		log.Fatalf("NewBuoyantHull: %v", err)
	}
	if err := craft.AttachBuoyantHull(buoyHull, nil); err != nil {
		log.Fatalf("AttachBuoyantHull: %v", err)
	}

	fmt.Println("tick  time(s)    x(m)     z(m)   pitch(deg)  wet  buoyZ(N)")
	for tick := 1; tick <= 240; tick++ {
		if tick <= 135 {
			if err := craft.Body().ApplyForceToCenter(box3d.Vec3{X: 260}, true); err != nil {
				log.Fatalf("ApplyForceToCenter: %v", err)
			}
		}
		if err := space.Step(); err != nil {
			log.Fatalf("Step(%d): %v", tick, err)
		}
		if tick%20 == 0 {
			snap, _ := scene.Node(hullNode)
			pitchRad := math.Asin(math.Max(-1, math.Min(1, float64(-snap.World[2]))))
			loads := craft.LastWaterForces()
			fmt.Printf("%4d    %5.2f  %6.3f  %+7.3f      %+6.2f  %d/4   %7.1f\n",
				space.Tick(),
				space.Time(),
				snap.World[12],
				snap.World[14],
				pitchRad*180.0/math.Pi,
				loads.WetPoints,
				loads.Buoyancy.Z,
			)
		}
	}
}
