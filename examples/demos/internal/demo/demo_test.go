package demo

import (
	"math"
	"strings"
	"testing"

	box3d "nimbleterminal.dev/box3d-go"
	"nimbleterminal.dev/nt3d"
	"nimbleterminal.dev/ntbox3d"
)

func exerciseController(t *testing.T, ctrl sceneController, sampleKeys []string) {
	t.Helper()
	scene := nt3d.NewScene()
	sp, err := ctrl.setup(scene)
	if err != nil {
		t.Fatalf("%s setup: %v", ctrl.name(), err)
	}
	defer func() {
		_ = sp.Close()
		ctrl.close()
	}()

	dopts := ntbox3d.DefaultDebugOptions()
	dopts.DrawShapes = true
	dd, err := ntbox3d.NewDebugDrawer(scene, "test-debug", dopts)
	if err != nil {
		t.Fatalf("%s NewDebugDrawer: %v", ctrl.name(), err)
	}

	for range 30 {
		if err := ctrl.beforeStep(sp); err != nil {
			t.Fatalf("%s beforeStep: %v", ctrl.name(), err)
		}
		if err := sp.Step(); err != nil {
			t.Fatalf("%s Step: %v", ctrl.name(), err)
		}
	}
	if err := ctrl.afterFrame(scene, sp); err != nil {
		t.Fatalf("%s afterFrame: %v", ctrl.name(), err)
	}
	if err := dd.Update(sp); err != nil {
		t.Fatalf("%s DebugDrawer.Update: %v", ctrl.name(), err)
	}
	if dd.SegmentCount() == 0 {
		t.Fatalf("%s expected non-zero debug segments", ctrl.name())
	}

	for _, kb := range ctrl.actionKeys() {
		keys := kb.Keys()
		if len(keys) == 0 {
			t.Fatalf("%s has actionKey binding with empty Keys()", ctrl.name())
		}
		for _, ak := range keys {
			if ak == " " {
				t.Fatalf("%s actionKeys() contains dead \" \" key instead of Bubble Tea \"space\"", ctrl.name())
			}
		}
	}

	for _, k := range sampleKeys {
		handled, _, err := ctrl.handleKey(k, scene, sp)
		if err != nil {
			t.Fatalf("%s handleKey(%q): %v", ctrl.name(), k, err)
		}
		if !handled {
			t.Fatalf("%s handleKey(%q) returned handled=false", ctrl.name(), k)
		}
	}
	for range 10 {
		if err := ctrl.beforeStep(sp); err != nil {
			t.Fatalf("%s post-key beforeStep: %v", ctrl.name(), err)
		}
		if err := sp.Step(); err != nil {
			t.Fatalf("%s post-key Step: %v", ctrl.name(), err)
		}
	}

	if ctrl.headerLine() == "" || ctrl.telemetry(sp) == "" || len(ctrl.actionKeys()) == 0 {
		t.Fatalf("%s empty HUD/help metadata", ctrl.name())
	}

	// Verify software snapshot renders cleanly without error.
	f, err := scene.StillFrame(ctrl.defaultCamera(), 160, 120)
	if err != nil {
		t.Fatalf("%s StillFrame: %v", ctrl.name(), err)
	}
	f.Background = ctrl.background()
	img, _, err := nt3d.Snapshot(f, nt3d.Software, nil)
	if err != nil {
		t.Fatalf("%s Snapshot: %v", ctrl.name(), err)
	}
	if img.Bounds().Dx() != 160 || img.Bounds().Dy() != 120 {
		t.Fatalf("%s Snapshot bounds: %v", ctrl.name(), img.Bounds())
	}
}

func TestHarborDemo(t *testing.T) {
	exerciseController(t, &harborCtrl{autopilot: true, throttle: 0.65}, []string{"b", "n", "u", "w", "s", "j", "k", "l", "space"})

	// Verify harbor figure-8 autopilot stays inside the open basin bounds and self-rights in Storm Surge.
	ctrl := &harborCtrl{autopilot: true, throttle: 0.65}
	scene := nt3d.NewScene()
	sp, err := ctrl.setup(scene)
	if err != nil {
		t.Fatalf("harbor setup: %v", err)
	}
	defer func() {
		_ = sp.Close()
		ctrl.close()
	}()

	for tick := range 1800 {
		if err := ctrl.beforeStep(sp); err != nil {
			t.Fatalf("harbor chop tick %d beforeStep: %v", tick, err)
		}
		if err := sp.Step(); err != nil {
			t.Fatalf("harbor chop tick %d Step: %v", tick, err)
		}
		xf := ctrl.craftBind.CurrentTransform()
		if math.Abs(float64(xf.P.X)) > 5.4 || math.Abs(float64(xf.P.Y)) > 6.2 {
			t.Fatalf("harbor autopilot drifted outside figure-8 basin at tick %d: pos=(%.2f, %.2f)",
				tick, xf.P.X, xf.P.Y)
		}
	}

	// Switch to Storm Surge (seaIdx 2) and run 1800 ticks (30s): craft must never remain inverted.
	_, _, _ = ctrl.handleKey("u", scene, sp)
	_, _, _ = ctrl.handleKey("u", scene, sp)
	invertedStreak := 0
	for tick := range 1800 {
		if err := ctrl.beforeStep(sp); err != nil {
			t.Fatalf("storm surge tick %d beforeStep: %v", tick, err)
		}
		if err := sp.Step(); err != nil {
			t.Fatalf("storm surge tick %d Step: %v", tick, err)
		}
		up := ctrl.craftBind.CurrentTransform().Q.RotateVector(box3d.Vec3{Z: 1})
		if up.Z < 0 {
			invertedStreak++
			if invertedStreak > 45 {
				t.Fatalf("patrol craft capsized and remained inverted in Storm Surge for %d ticks", invertedStreak)
			}
		} else {
			invertedStreak = 0
		}
	}
}

func TestPlaygroundDemo(t *testing.T) {
	exerciseController(t, &playgroundCtrl{}, []string{"b", "m", "p", "h", "v", "e", "space", "g"})

	// Verify 6 repeated radial shockwaves never empty the valley scene.
	ctrl := &playgroundCtrl{}
	scene := nt3d.NewScene()
	sp, err := ctrl.setup(scene)
	if err != nil {
		t.Fatalf("playground setup: %v", err)
	}
	defer func() {
		_ = sp.Close()
		ctrl.close()
	}()
	for blast := range 6 {
		handled, _, err := ctrl.handleKey("e", scene, sp)
		if err != nil || !handled {
			t.Fatalf("blast %d handleKey('e'): handled=%v err=%v", blast, handled, err)
		}
		for range 30 {
			if err := ctrl.beforeStep(sp); err != nil {
				t.Fatalf("beforeStep: %v", err)
			}
			if err := sp.Step(); err != nil {
				t.Fatalf("Step: %v", err)
			}
		}
	}
	for i, it := range ctrl.items {
		xf := it.bind.CurrentTransform()
		if math.Abs(float64(xf.P.X)) > 9.6 || math.Abs(float64(xf.P.Y)) > 9.6 || float64(xf.P.Z) < -3.6 {
			t.Fatalf("playground item[%d] escaped valley after 6 shockwaves: pos=%+v", i, xf.P)
		}
	}
}

func TestRoverDemo(t *testing.T) {
	ctrl := &roverCtrl{autopilot: true, throttle: 0.82}
	exerciseController(t, ctrl, []string{"b", "n", "w", "s", "j", "k", "l", "f", "space"})

	scene := nt3d.NewScene()
	sp, err := ctrl.setup(scene)
	if err != nil {
		t.Fatalf("rover setup: %v", err)
	}
	defer func() {
		_ = sp.Close()
		ctrl.close()
	}()

	// 1. 'r' must NOT be swallowed by roverCtrl so nt3dwidget camera auto-rotate still receives it.
	if handled, _, err := ctrl.handleKey("r", scene, sp); err != nil || handled {
		t.Fatalf("expected 'r' to pass through unhandled to nt3dwidget, got handled=%v err=%v", handled, err)
	}

	// Helper to place chassis + all 4 wheels coherently at pose xf with zero velocity.
	teleportRover := func(xf box3d.Transform) {
		t.Helper()
		if err := ctrl.chassisBind.Teleport(xf); err != nil {
			t.Fatalf("chassis Teleport: %v", err)
		}
		_ = ctrl.chassisBind.Body().SetLinearVelocity(box3d.Vec3{})
		_ = ctrl.chassisBind.Body().SetAngularVelocity(box3d.Vec3{})
		for i, wb := range ctrl.wheelBinds {
			off := wheelLocalOffsets[i]
			wp := xf.TransformPoint(box3d.Vec3{X: off[0], Y: off[1], Z: off[2]})
			if err := wb.Teleport(box3d.Transform{P: wp, Q: xf.Q}); err != nil {
				t.Fatalf("wheel[%d] Teleport: %v", i, err)
			}
			_ = wb.Body().SetLinearVelocity(box3d.Vec3{})
			_ = wb.Body().SetAngularVelocity(box3d.Vec3{})
		}
	}

	// 2. Roll-recovery torque direction test (fewer than 75 ticks so teleport NEVER fires):
	// Place rover on its right side (~96° roll around +X -> up.Z ≈ -0.10, leftAxis.Z > 0) resting on flat track.
	ctrl.autopilot = false
	ctrl.throttle = 0
	qSide, err := box3d.QuatFromAxisAngle(box3d.Vec3{X: 1}, 1.68)
	if err != nil {
		t.Fatalf("QuatFromAxisAngle(side): %v", err)
	}
	groundZ := canyonHeightSampler(-5.2, 0)
	teleportRover(box3d.Transform{
		P: box3d.Pos{X: -5.2, Y: 0, Z: box3d.PosScalar(groundZ + 0.62)},
		Q: qSide,
	})
	// Step 2 ticks to establish surface contact, then 22 ticks of roll-recovery torque (< 75 ticks).
	for range 24 {
		if err := ctrl.beforeStep(sp); err != nil {
			t.Fatalf("beforeStep(side): %v", err)
		}
		if err := sp.Step(); err != nil {
			t.Fatalf("Step(side): %v", err)
		}
	}
	sideUp := ctrl.chassisBind.CurrentTransform().Q.RotateVector(box3d.Vec3{Z: 1})
	if sideUp.Z < 0.35 {
		t.Fatalf("roll-recovery torque pushed rover wrong way: after 24 ticks (<75) up.Z=%.3f, want >= 0.35", sideUp.Z)
	}

	// 3. Manual 'f' flip from high inverted pose drops to groundZ+1.15 (does not climb), and is a no-op when already upright.
	qInverted, err := box3d.QuatFromAxisAngle(box3d.Vec3{X: 1}, 3.14159)
	if err != nil {
		t.Fatalf("QuatFromAxisAngle(inverted): %v", err)
	}
	teleportRover(box3d.Transform{
		P: box3d.Pos{X: -5.2, Y: 0, Z: 3.8},
		Q: qInverted,
	})
	handled, status, err := ctrl.handleKey("f", scene, sp)
	if err != nil || !handled || status != "rover flipped upright" {
		t.Fatalf("handleKey('f' inverted): handled=%v status=%q err=%v", handled, status, err)
	}
	afterFlip := ctrl.chassisBind.CurrentTransform()
	flipUp := afterFlip.Q.RotateVector(box3d.Vec3{Z: 1})
	if flipUp.Z < 0.99 {
		t.Fatalf("expected 'f' to level rover upright, got up=%+v", flipUp)
	}
	if float32(afterFlip.P.Z) > groundZ+1.25 {
		t.Fatalf("expected 'f' to place rover at groundZ+1.15 (%.2f), got Z=%.2f", groundZ+1.15, afterFlip.P.Z)
	}
	// Pressing 'f' again while upright must not lift Z or report a flip.
	handled2, status2, err := ctrl.handleKey("f", scene, sp)
	if err != nil || !handled2 || status2 == "rover flipped upright" {
		t.Fatalf("expected second 'f' while upright to be a no-op, got status=%q err=%v", status2, err)
	}
	if ctrl.chassisBind.CurrentTransform().P.Z != afterFlip.P.Z {
		t.Fatalf("holding 'f' while upright changed rover height: before=%v after=%v",
			afterFlip.P.Z, ctrl.chassisBind.CurrentTransform().P.Z)
	}

	// 4. Mid-air inversion must NOT accumulate upsideDownTicks; grounded roof turtle auto-rights cleanly with no stale torque kick.
	teleportRover(box3d.Transform{
		P: box3d.Pos{X: -5.2, Y: 0, Z: 5.0},
		Q: qInverted,
	})
	for range 10 {
		if err := ctrl.beforeStep(sp); err != nil {
			t.Fatalf("beforeStep(airborne): %v", err)
		}
		if err := sp.Step(); err != nil {
			t.Fatalf("Step(airborne): %v", err)
		}
	}
	if ctrl.upsideDownTicks != 0 {
		t.Fatalf("expected airborne inverted rover to keep upsideDownTicks=0, got %d", ctrl.upsideDownTicks)
	}

	// 4b. Place inverted directly on flat ground: physical roll-recovery torque rolls it back onto its wheels.
	teleportRover(box3d.Transform{
		P: box3d.Pos{X: -5.2, Y: 0, Z: box3d.PosScalar(groundZ + 0.58)},
		Q: qInverted,
	})
	for range 110 {
		if err := ctrl.beforeStep(sp); err != nil {
			t.Fatalf("beforeStep(turtled): %v", err)
		}
		if err := sp.Step(); err != nil {
			t.Fatalf("Step(turtled): %v", err)
		}
	}
	recUp := ctrl.chassisBind.CurrentTransform().Q.RotateVector(box3d.Vec3{Z: 1})
	if recUp.Z < 0.90 {
		t.Fatalf("expected grounded roof-turtled rover to roll back upright, got up.Z=%.3f", recUp.Z)
	}

	// 4c. Simulate a wedged rover reaching tick 75: auto-right teleport must fire WITHOUT applying stale 2400 N·m torque.
	teleportRover(box3d.Transform{
		P: box3d.Pos{X: -5.2, Y: 0, Z: box3d.PosScalar(groundZ + 0.52)},
		Q: qInverted,
	})
	// Establish contact on 1 step, then set upsideDownTicks = 74 so the next beforeStep triggers the tick-75 teleport.
	if err := sp.Step(); err != nil {
		t.Fatalf("Step(wedge contact): %v", err)
	}
	ctrl.upsideDownTicks = 74
	ctrl.lastEvent = ""
	if err := ctrl.beforeStep(sp); err != nil {
		t.Fatalf("beforeStep(tick 75): %v", err)
	}
	if ctrl.lastEvent != "auto-righted rover" {
		t.Fatalf("expected tick-75 wedged rover to trigger auto-right teleport, got lastEvent=%q", ctrl.lastEvent)
	}
	if err := sp.Step(); err != nil {
		t.Fatalf("Step(after auto-right): %v", err)
	}
	wedgeUp := ctrl.chassisBind.CurrentTransform().Q.RotateVector(box3d.Vec3{Z: 1})
	if wedgeUp.Z < 0.98 {
		t.Fatalf("expected auto-righted rover to remain level (up.Z >= 0.98), got %.3f", wedgeUp.Z)
	}
	angVel, _ := ctrl.chassisBind.Body().AngularVelocity()
	if angVel.Length() > 0.35 {
		t.Fatalf("stale roll torque kicked freshly auto-righted rover: angVel=%+v", angVel)
	}
}

func TestRoverAutopilotEnduranceAndBreakableGate(t *testing.T) {
	ctrl := &roverCtrl{autopilot: true, throttle: 0.74}
	scene := nt3d.NewScene()
	sp, err := ctrl.setup(scene)
	if err != nil {
		t.Fatalf("rover setup: %v", err)
	}
	defer func() {
		_ = sp.Close()
		ctrl.close()
	}()

	// 1. Breakable hazard gate must NOT snap prematurely on initial settling ticks before the rover reaches X = 5.5.
	for step := range 20 {
		if err := ctrl.beforeStep(sp); err != nil {
			t.Fatalf("beforeStep(%d): %v", step, err)
		}
		if err := sp.Step(); err != nil {
			t.Fatalf("Step(%d): %v", step, err)
		}
	}
	if ctrl.gateBroken || !strings.Contains(ctrl.telemetry(sp), "gate armed") {
		t.Fatalf("hazard gate snapped prematurely before rover impact: gateBroken=%v telemetry=%q",
			ctrl.gateBroken, ctrl.telemetry(sp))
	}

	// 2. Drive autopilot for 600 full simulated seconds (36,000 ticks; 9,000 ticks / 150s under -short):
	// must smash the hazard gate on lap 1, complete >= 16 full oval laps in 600s (>= 4 under -short),
	// and keep advancing in every 6-second window without ever wedging or parking on its side.
	totalTicks := 36000
	minLaps := 16
	if testing.Short() {
		totalTicks = 9000
		minLaps = 4
	}
	laps := 0
	prevWay := ctrl.wayIdx
	prevXF := ctrl.chassisBind.CurrentTransform()
	var windowTravel float64

	for tick := range totalTicks {
		if err := ctrl.beforeStep(sp); err != nil {
			t.Fatalf("tick %d beforeStep: %v", tick, err)
		}
		if err := sp.Step(); err != nil {
			t.Fatalf("tick %d Step: %v", tick, err)
		}
		if ctrl.wayIdx == 0 && prevWay == len(roverWaypoints)-1 {
			laps++
		}
		prevWay = ctrl.wayIdx
		curXF := ctrl.chassisBind.CurrentTransform()
		windowTravel += math.Hypot(float64(curXF.P.X-prevXF.P.X), float64(curXF.P.Y-prevXF.P.Y))
		prevXF = curXF

		if (tick+1)%360 == 0 {
			if windowTravel < 7.0 {
				t.Fatalf("rover autopilot stalled around tick %d (%.1fs): 6s travel=%.2fm at pos=(%.2f, %.2f, %.2f) wayIdx=%d",
					tick+1, float64(tick+1)/60.0, windowTravel, curXF.P.X, curXF.P.Y, curXF.P.Z, ctrl.wayIdx)
			}
			windowTravel = 0
		}
	}
	if !ctrl.gateBroken {
		t.Fatalf("expected rover autopilot to smash breakable hazard gate during lap 1")
	}
	if laps < minLaps {
		t.Fatalf("rover completed only %d full laps in %.0fs, want >= %d", laps, float64(totalTicks)/60.0, minLaps)
	}

	// 3. Leaving autopilot mid-reverse must NOT leave manual throttle negative.
	ctrl.autopilot = true
	ctrl.throttle = 0.60
	ctrl.reverseTicks = 20
	ctrl.reverseSteer = -0.44
	if err := ctrl.beforeStep(sp); err != nil {
		t.Fatalf("beforeStep(mid-reverse): %v", err)
	}
	handled, st, err := ctrl.handleKey("w", scene, sp)
	if err != nil || !handled || ctrl.throttle < 0.25 || strings.Contains(st, "-") {
		t.Fatalf("pressing 'w' mid-reverse kept negative throttle: throttle=%.2f status=%q", ctrl.throttle, st)
	}

	// 4. Side-parking dead-band test (up.Z ≈ 0.30, inside old [0.25, 0.35) dead band):
	// roll-recovery must right the rover back onto its wheels instead of leaving it parked on its side.
	ctrl.autopilot = false
	ctrl.throttle = 0
	ctrl.steer = 0
	qDeadBand, err := box3d.QuatFromAxisAngle(box3d.Vec3{X: 1}, 1.26) // cos(1.26) ≈ 0.306
	if err != nil {
		t.Fatalf("QuatFromAxisAngle: %v", err)
	}
	gz := canyonHeightSampler(-5.2, 0)
	_ = ctrl.chassisBind.Teleport(box3d.Transform{
		P: box3d.Pos{X: -5.2, Y: 0, Z: box3d.PosScalar(gz + 0.65)},
		Q: qDeadBand,
	})
	_ = ctrl.chassisBind.Body().SetLinearVelocity(box3d.Vec3{})
	_ = ctrl.chassisBind.Body().SetAngularVelocity(box3d.Vec3{})
	for i, wb := range ctrl.wheelBinds {
		off := wheelLocalOffsets[i]
		wp := ctrl.chassisBind.CurrentTransform().TransformPoint(box3d.Vec3{X: off[0], Y: off[1], Z: off[2]})
		_ = wb.Teleport(box3d.Transform{P: wp, Q: qDeadBand})
		_ = wb.Body().SetLinearVelocity(box3d.Vec3{})
		_ = wb.Body().SetAngularVelocity(box3d.Vec3{})
	}
	for range 45 {
		_ = ctrl.beforeStep(sp)
		_ = sp.Step()
	}
	if up := ctrl.chassisBind.CurrentTransform().Q.RotateVector(box3d.Vec3{Z: 1}); up.Z < 0.85 {
		t.Fatalf("rover stuck in side-tilt dead band: up.Z=%.3f, want >= 0.85", up.Z)
	}

	// 5. Parked-sleep wake test: park for 10s (600 ticks) until the chassis+wheel island sleeps,
	// then press 'w' and verify the rover wakes up and drives forward immediately.
	_ = ctrl.teleportRoverPose(-5.2, 0, 0)
	ctrl.autopilot = false
	ctrl.throttle = 0
	ctrl.steer = 0
	for range 600 {
		_ = ctrl.beforeStep(sp)
		_ = sp.Step()
	}
	if awake, _ := ctrl.chassisBind.Body().IsAwake(); awake {
		t.Fatalf("expected parked rover island to fall asleep after 10s")
	}
	parkedX := float64(ctrl.chassisBind.CurrentTransform().P.X)
	_, _, _ = ctrl.handleKey("w", scene, sp)
	for range 60 {
		_ = ctrl.beforeStep(sp)
		_ = sp.Step()
	}
	if movedX := float64(ctrl.chassisBind.CurrentTransform().P.X) - parkedX; movedX < 0.6 {
		t.Fatalf("pressing 'w' on sleeping parked rover failed to wake and drive: movedX=%.3f m, want >= 0.6 m", movedX)
	}
}

func TestArenaDemoAndB3RCReplay(t *testing.T) {
	ctrl := &arenaCtrl{patrol: true}
	// Exercise live play + 'B3RC' replay toggle ('v'), scrubbing ('[', ']', '.', 'o'), and returning to live ('v').
	exerciseController(t, ctrl, []string{"c", "space", "e", "v", "[", "]", ".", ",", "o", "a", "v", "w", "s", "j", "l", "m"})

	// Endurance test: run default patrol for 60 full simulated seconds (3,600 ticks) and verify
	// continuous obstacle-course traversal across all waypoints with zero pillar jams, followed
	// by 6 repeated 'e' shockwaves retaining all 18 props inside the arena.
	pCtrl := &arenaCtrl{patrol: true}
	scene := nt3d.NewScene()
	sp, err := pCtrl.setup(scene)
	if err != nil {
		t.Fatalf("arena setup: %v", err)
	}
	defer func() {
		_ = sp.Close()
		pCtrl.close()
	}()

	visited := make([]bool, len(arenaPatrolPoints))
	visited[pCtrl.wayIdx] = true
	prevPos := pCtrl.mover.Position()
	var windowTravel float64

	for tick := range 3600 {
		if err := pCtrl.beforeStep(sp); err != nil {
			t.Fatalf("tick %d beforeStep: %v", tick, err)
		}
		if err := sp.Step(); err != nil {
			t.Fatalf("tick %d Step: %v", tick, err)
		}
		visited[pCtrl.wayIdx] = true
		curPos := pCtrl.mover.Position()
		windowTravel += math.Hypot(float64(curPos.X-prevPos.X), float64(curPos.Y-prevPos.Y))
		prevPos = curPos

		if (tick+1)%300 == 0 {
			if windowTravel < 4.5 {
				t.Fatalf("arena patrol jammed around tick %d (%.1fs): 5s travel=%.2fm at pos=%+v wayIdx=%d",
					tick+1, float64(tick+1)/60.0, windowTravel, curPos, pCtrl.wayIdx)
			}
			windowTravel = 0
		}
	}
	for i, ok := range visited {
		if !ok {
			t.Fatalf("arena patrol never visited waypoint %d (%v) in 60s", i, arenaPatrolPoints[i])
		}
	}

	// Spawn up to 18 props and fire 6 shockwaves; all props must remain inside the arena bounds.
	for range 12 {
		_, _, _ = pCtrl.handleKey("c", scene, sp)
	}
	for blast := range 6 {
		handled, _, err := pCtrl.handleKey("e", scene, sp)
		if err != nil || !handled {
			t.Fatalf("arena blast %d: handled=%v err=%v", blast, handled, err)
		}
		for range 30 {
			if err := pCtrl.beforeStep(sp); err != nil {
				t.Fatalf("beforeStep after blast: %v", err)
			}
			if err := sp.Step(); err != nil {
				t.Fatalf("Step after blast: %v", err)
			}
		}
	}
	for i, pr := range pCtrl.props {
		xf := pr.bind.CurrentTransform()
		if math.Abs(float64(xf.P.X)) > 8.6 || math.Abs(float64(xf.P.Y)) > 7.1 || float64(xf.P.Z) < -1.6 {
			t.Fatalf("arena prop[%d] escaped arena after 6 shockwaves: pos=%+v", i, xf.P)
		}
	}
}
