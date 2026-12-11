package demo

import (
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

	for _, k := range sampleKeys {
		if _, _, err := ctrl.handleKey(k, scene, sp); err != nil {
			t.Fatalf("%s handleKey(%q): %v", ctrl.name(), k, err)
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
	exerciseController(t, &harborCtrl{autopilot: true, throttle: 0.65}, []string{"b", "n", "u", "w", "j", " "})
}

func TestPlaygroundDemo(t *testing.T) {
	exerciseController(t, &playgroundCtrl{}, []string{"b", "m", "p", "h", "e", "g"})
}

func TestRoverDemo(t *testing.T) {
	ctrl := &roverCtrl{autopilot: true, throttle: 0.82}
	exerciseController(t, ctrl, []string{"b", "n", "w", "j", "k", "f", " "})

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

func TestArenaDemoAndB3RCReplay(t *testing.T) {
	ctrl := &arenaCtrl{patrol: true}
	// Exercise live play + 'B3RC' replay toggle ('v'), scrubbing ('[', ']'), and returning to live ('v').
	exerciseController(t, ctrl, []string{"c", " ", "e", "v", "[", "]", "v", "w", "m"})
}
