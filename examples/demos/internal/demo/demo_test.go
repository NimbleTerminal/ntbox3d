package demo

import (
	"math"
	"strings"
	"testing"

	box3d "nimbleterminal.dev/box3d-go"
	"nimbleterminal.dev/nt3d"
	nt3dmath "nimbleterminal.dev/nt3d/math"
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

	for range 120 {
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
		handled, status, err := ctrl.handleKey(k, scene, sp)
		if err != nil {
			t.Fatalf("%s handleKey(%q): %v", ctrl.name(), k, err)
		}
		if !handled {
			t.Fatalf("%s handleKey(%q) returned handled=false", ctrl.name(), k)
		}
		// Every handled key reports what it did; the host shows that on its status line.
		if strings.TrimSpace(status) == "" {
			t.Fatalf("%s handleKey(%q) returned an empty status", ctrl.name(), k)
		}
		if strings.ContainsAny(status, "\r\n") {
			t.Fatalf("%s handleKey(%q) returned a multi-line status %q", ctrl.name(), k, status)
		}
		// Step between keys so each one acts on a live simulation (and shockwave cooldowns expire).
		for range 6 {
			if err := ctrl.beforeStep(sp); err != nil {
				t.Fatalf("%s beforeStep after %q: %v", ctrl.name(), k, err)
			}
			if err := sp.Step(); err != nil {
				t.Fatalf("%s Step after %q: %v", ctrl.name(), k, err)
			}
		}
	}
	for range 60 {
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

	// The figure-8 autopilot must hold its documented course box (plus harborPatrolMargin) for
	// 300 simulated seconds in every sea state, keep patrolling both lobes, and never stay
	// capsized.
	seconds := 300
	if testing.Short() {
		seconds = 90
	}
	minX := harborPatrolCenterX - harborPatrolAmpX - harborPatrolMargin
	maxX := harborPatrolCenterX + harborPatrolAmpX + harborPatrolMargin
	maxAbsY := harborPatrolAmpY + harborPatrolMargin
	for sea := range seaPresets {
		t.Run(seaPresets[sea].name, func(t *testing.T) {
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
			for range sea {
				if _, _, err := ctrl.handleKey("u", scene, sp); err != nil {
					t.Fatalf("handleKey('u'): %v", err)
				}
			}
			if ctrl.seaIdx != sea {
				t.Fatalf("sea state index = %d, want %d", ctrl.seaIdx, sea)
			}

			prev := ctrl.craftBind.CurrentTransform()
			var travel, lowY, highY float64
			invertedStreak := 0
			for tick := range seconds * 60 {
				if err := ctrl.beforeStep(sp); err != nil {
					t.Fatalf("tick %d beforeStep: %v", tick, err)
				}
				if err := sp.Step(); err != nil {
					t.Fatalf("tick %d Step: %v", tick, err)
				}
				xf := ctrl.craftBind.CurrentTransform()
				x, y := float64(xf.P.X), float64(xf.P.Y)
				if x < minX || x > maxX || math.Abs(y) > maxAbsY {
					t.Fatalf("autopilot left its figure-8 box X[%.2f, %.2f] Y[%.2f, %.2f] at tick %d (%.1fs): pos=(%.2f, %.2f)",
						minX, maxX, -maxAbsY, maxAbsY, tick, float64(tick)/60, x, y)
				}
				travel += math.Hypot(x-float64(prev.P.X), y-float64(prev.P.Y))
				prev = xf
				lowY, highY = math.Min(lowY, y), math.Max(highY, y)
				if up := xf.Q.RotateVector(box3d.Vec3{Z: 1}); up.Z < 0 {
					invertedStreak++
					if invertedStreak > 45 {
						t.Fatalf("patrol craft capsized and remained inverted for %d ticks", invertedStreak)
					}
				} else {
					invertedStreak = 0
				}
			}
			if minTravel := 0.6 * float64(seconds); travel < minTravel {
				t.Fatalf("patrol craft only travelled %.0f m in %d s, want >= %.0f m", travel, seconds, minTravel)
			}
			if lowY > -0.8*harborPatrolAmpY || highY < 0.8*harborPatrolAmpY {
				t.Fatalf("patrol craft did not sweep both lobes of the figure-8: Y range [%.2f, %.2f]", lowY, highY)
			}

			// The cargo crates float on Box3D shape buoyancy: after the whole run none may have
			// sunk, and those still out on the water ride the wave surface under them.
			if len(ctrl.crates) == 0 {
				t.Fatalf("harbor has no cargo crates to float")
			}
			for i, cr := range ctrl.crates {
				if _, ok := cr.bind.ShapeBuoyancy(); !ok {
					t.Fatalf("crate %d has no shape buoyancy attached", i)
				}
				p := cr.bind.CurrentTransform().P
				ws, err := ctrl.surface.AtWorld(float64(p.X), float64(p.Y), sp.Time())
				if err != nil {
					t.Fatalf("crate %d AtWorld: %v", i, err)
				}
				dz := float64(p.Z) - float64(ws.Position.Z)
				if dz < -0.75 {
					t.Fatalf("crate %d sank %.2f m below the surface at (%.2f, %.2f)", i, -dz, p.X, p.Y)
				}
				// Clear of the west beach, the pier and the basin walls a crate is held up by water alone.
				if p.X > -3.6 && p.X < 4.6 && math.Abs(float64(p.Y)) < 9.4 && dz > 0.75 {
					t.Fatalf("crate %d hovers %.2f m above open water at (%.2f, %.2f)", i, dz, p.X, p.Y)
				}
			}
		})
	}

	// Re-engaging the autopilot after manual helming re-acquires the nearest stretch of the
	// course instead of reusing the stale course parameter.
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
	if err := ctrl.beforeStep(sp); err != nil {
		t.Fatalf("beforeStep: %v", err)
	}
	if !ctrl.pathValid {
		t.Fatalf("expected the autopilot to acquire a course parameter on its first tick")
	}
	_, _, _ = ctrl.handleKey("space", scene, sp)
	ctrl.pathU = 1.0 // stale parameter half a lobe away
	_, _, _ = ctrl.handleKey("space", scene, sp)
	if !ctrl.autopilot || ctrl.pathValid {
		t.Fatalf("re-engaging the autopilot must invalidate the course parameter: autopilot=%v pathValid=%v", ctrl.autopilot, ctrl.pathValid)
	}
	if err := ctrl.beforeStep(sp); err != nil {
		t.Fatalf("beforeStep: %v", err)
	}
	xf := ctrl.craftBind.CurrentTransform()
	cx, cy, _, _ := harborPatrolPoint(ctrl.pathU)
	if d := math.Hypot(cx-float64(xf.P.X), cy-float64(xf.P.Y)); d > 0.6 {
		t.Fatalf("re-engaged autopilot picked a course point %.2f m from the craft, want the nearest (<= 0.6 m)", d)
	}

	// Re-engaging autopilot while moving backward (Space -> s x6 -> 2s -> Space) must apply
	// forward braking thrust rather than treating unsigned backward speed as overspeed and reversing!
	_, _, _ = ctrl.handleKey("space", scene, sp)
	for range 6 {
		_, _, _ = ctrl.handleKey("s", scene, sp)
	}
	for range 120 {
		if err := ctrl.beforeStep(sp); err != nil {
			t.Fatalf("reverse manual beforeStep: %v", err)
		}
		if err := sp.Step(); err != nil {
			t.Fatalf("reverse manual Step: %v", err)
		}
	}
	cBody := ctrl.craftBind.Body()
	cRot, _ := cBody.Rotation()
	cFwd := cRot.RotateVector(box3d.Vec3{X: 1})
	cVel, _ := cBody.LinearVelocity()
	signedBefore := cVel.X*cFwd.X + cVel.Y*cFwd.Y
	if signedBefore >= -0.4 {
		t.Fatalf("expected patrol craft to be reversing before autopilot re-engage, got signed fwd speed %.2f", signedBefore)
	}
	_, _, _ = ctrl.handleKey("space", scene, sp)
	if err := ctrl.beforeStep(sp); err != nil {
		t.Fatalf("re-engage from reverse beforeStep: %v", err)
	}
	if ctrl.throttle <= 0 {
		t.Fatalf("harbor autopilot applied non-positive throttle %.2f while craft was already reversing at %.2f m/s",
			ctrl.throttle, signedBefore)
	}

	// Taking manual helm with a steering key ('j'/'l'/'k') when autopilot was braking must leave
	// positive forward cruise throttle rather than reversing.
	ctrl.autopilot = true
	ctrl.throttle = -0.22
	_, _, _ = ctrl.handleKey("j", scene, sp)
	if ctrl.autopilot || ctrl.throttle < 0.35 {
		t.Fatalf("pressing 'j' from negative autopilot braking throttle left autopilot=%v throttle=%.2f, want >= 0.35",
			ctrl.autopilot, ctrl.throttle)
	}
}

func TestPlaygroundDemo(t *testing.T) {
	exerciseController(t, &playgroundCtrl{}, []string{"b", "m", "p", "h", "v", "e", "space", "g"})

	// Repeated shockwaves must stay contained in every gravity mode: no item may ever be
	// recycled, leave the rim walls, or be thrown anywhere near the valley lid. The bounds are
	// checked every tick and are tighter than the recycle bounds, so an over-strong blast
	// fails here instead of being hidden by the recycler.
	for g := range playgroundGravities {
		t.Run(playgroundGravities[g].name, func(t *testing.T) {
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
			for range g {
				if _, _, err := ctrl.handleKey("g", scene, sp); err != nil {
					t.Fatalf("handleKey('g'): %v", err)
				}
			}
			if _, _, err := ctrl.handleKey("v", scene, sp); err != nil {
				t.Fatalf("handleKey('v'): %v", err)
			}
			const maxZ = 11.0 // items spawn up to 7.6 m high and the lid is at 18 m
			step := func(n int) {
				t.Helper()
				for range n {
					if err := ctrl.beforeStep(sp); err != nil {
						t.Fatalf("beforeStep: %v", err)
					}
					if err := sp.Step(); err != nil {
						t.Fatalf("Step: %v", err)
					}
					for i, it := range ctrl.items {
						p := it.bind.CurrentTransform().P
						if math.Abs(float64(p.X)) > 8.4 || math.Abs(float64(p.Y)) > 8.4 || float64(p.Z) < -1.0 || float64(p.Z) > maxZ {
							t.Fatalf("playground item[%d] left the valley at tick %d: pos=(%.2f, %.2f, %.2f)", i, sp.Tick(), p.X, p.Y, p.Z)
						}
					}
				}
			}
			step(90)
			for blast := range 12 {
				handled, status, err := ctrl.handleKey("e", scene, sp)
				if err != nil || !handled || !strings.Contains(status, "shockwave across") {
					t.Fatalf("blast %d handleKey('e'): handled=%v status=%q err=%v", blast, handled, status, err)
				}
				// A second press inside the cooldown must not stack another impulse.
				if _, status, _ := ctrl.handleKey("e", scene, sp); status != "shockwave recharging" {
					t.Fatalf("blast %d: expected the cooldown to reject an immediate second blast, got %q", blast, status)
				}
				step(60)
			}
			// Rapid fire at the cooldown limit stacks impulses on airborne items (the valley lid
			// may be reached in Moon gravity) but still must not lose any.
			for range 12 {
				_, _, _ = ctrl.handleKey("e", scene, sp)
				for range blastCooldownTicks {
					if err := ctrl.beforeStep(sp); err != nil {
						t.Fatalf("beforeStep: %v", err)
					}
					if err := sp.Step(); err != nil {
						t.Fatalf("Step: %v", err)
					}
				}
			}
			if ctrl.recycleCount != 0 {
				t.Fatalf("%d playground items were recycled after escaping the valley, want 0", ctrl.recycleCount)
			}
		})
	}

	// The shockwave is scaled so Moon gravity does not turn it into a launch.
	moon := &playgroundCtrl{gravIdx: 1}
	earth := &playgroundCtrl{}
	if m, e := moon.blastImpulse(), earth.blastImpulse(); m >= 0.5*e || m <= 0 {
		t.Fatalf("Moon blast impulse %.0f should be well below the Earth impulse %.0f", m, e)
	}

	// Direct valley-lid containment check: a body launched straight upward at 28 m/s must bounce
	// off the Z=10.6 valley lid and never exceed Z=11.0 m or trigger recycling.
	lidCtrl := &playgroundCtrl{}
	lidScene := nt3d.NewScene()
	lidSpace, err := lidCtrl.setup(lidScene)
	if err != nil {
		t.Fatalf("lid playground setup: %v", err)
	}
	defer func() {
		_ = lidSpace.Close()
		lidCtrl.close()
	}()
	victim := lidCtrl.items[0].bind
	_ = victim.Teleport(box3d.Transform{P: box3d.Pos{Z: 4.0}, Q: box3d.IdentityQuat()})
	_ = victim.Body().SetLinearVelocity(box3d.Vec3{Z: 28.0})
	peakZ := 0.0
	for range 90 {
		if err := lidCtrl.beforeStep(lidSpace); err != nil {
			t.Fatalf("lid beforeStep: %v", err)
		}
		if err := lidSpace.Step(); err != nil {
			t.Fatalf("lid Step: %v", err)
		}
		pz := float64(victim.CurrentTransform().P.Z)
		peakZ = math.Max(peakZ, pz)
		if pz > 11.0 {
			t.Fatalf("upward-launched body breached the playground valley lid: Z=%.2f > 11.0", pz)
		}
	}
	if peakZ < 9.5 || lidCtrl.recycleCount != 0 {
		t.Fatalf("expected upward-launched body to hit the valley lid (~10.4 m) with 0 recycles, got peakZ=%.2f recycles=%d",
			peakZ, lidCtrl.recycleCount)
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

	// Helper to place the rover at pose xf with zero velocity. Its wheels are tires on the
	// chassis, not bodies, so they come along.
	teleportRover := func(xf box3d.Transform) {
		t.Helper()
		placeRover(t, ctrl, xf)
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
	// Step 2 ticks to establish surface contact, then 34 ticks of roll-recovery torque (< 75 ticks).
	ctrl.rightCount = 0
	for range 36 {
		if err := ctrl.beforeStep(sp); err != nil {
			t.Fatalf("beforeStep(side): %v", err)
		}
		if err := sp.Step(); err != nil {
			t.Fatalf("Step(side): %v", err)
		}
	}
	// After 36 ticks (< 75-tick auto-right teleport, verified by rightCount == 0), roll-recovery
	// torque must have lifted the chassis well above +0.25 from its ~-0.10 side pose.
	if ctrl.rightCount != 0 {
		t.Fatalf("expected physical roll torque without auto-right teleport (<75 ticks), got rightCount=%d", ctrl.rightCount)
	}
	sideUp := ctrl.chassisBind.CurrentTransform().Q.RotateVector(box3d.Vec3{Z: 1})
	if sideUp.Z < 0.25 {
		t.Fatalf("roll-recovery torque pushed rover wrong way: after 36 ticks (<75) up.Z=%.3f, want >= 0.25", sideUp.Z)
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

// The rover is a single body standing on four ntbox3d.Tires: no wheel bodies, wheel nodes that ride
// under the chassis node, grip that follows the surface, and proper steering geometry.
func TestRoverTires(t *testing.T) {
	ctrl := &roverCtrl{autopilot: false, throttle: 0}
	scene, sp := newRoverForTest(t, ctrl)
	body := ctrl.chassisBind.Body()
	stepRover(t, ctrl, sp, 180)

	mass, _ := body.Mass()
	var load float64
	for i, tire := range ctrl.tires {
		if tire == nil || !tire.IsValid() || !tire.Grounded() {
			t.Fatalf("tire %d is not standing on the track", i)
		}
		if l := tire.SuspensionLength(); l < 0.08 || l > roverTravel-0.02 {
			t.Fatalf("tire %d rests at suspension length %.3f, want inside its %.2f m travel with room both ways", i, l, roverTravel)
		}
		if tire.BrakeForce() != roverParkBrake || tire.DriveForce() != 0 {
			t.Fatalf("parked tire %d: brake %.0f N drive %.0f N, want the parking brake and no drive", i, tire.BrakeForce(), tire.DriveForce())
		}
		load += float64(tire.NormalForce())

		// The wheel is a Scene node under the chassis, posed at its hub, with no body of its own.
		wheel := tire.Config().WheelNode
		if parent, ok := scene.NodeParent(wheel); !ok || parent != ctrl.chassisNode {
			t.Fatalf("wheel node %d is not a child of the chassis node", i)
		}
		if _, bound := sp.Binding(wheel); bound {
			t.Fatalf("wheel node %d still has a rigid body", i)
		}
		local, _ := scene.NodeTransform(wheel)
		off := wheelLocalOffsets[i]
		wantZ := off[2] + roverMountRise - tire.SuspensionLength()
		if math.Abs(float64(local[12]-off[0])) > 1e-4 || math.Abs(float64(local[13]-off[1])) > 1e-4 || math.Abs(float64(local[14]-wantZ)) > 1e-4 {
			t.Fatalf("wheel node %d at (%.3f, %.3f, %.3f), want its hub (%.3f, %.3f, %.3f)", i, local[12], local[13], local[14], off[0], off[1], wantZ)
		}
		// Its grip is set for the surface under it: the rear wheels start on the asphalt, the
		// front wheels on the foot of the bridge ramp.
		var want ntbox3d.TireConfig
		setRoverTireGrip(&want, tire.GroundMaterialID())
		if ctrl.tireSurface[i] != tire.GroundMaterialID() || tire.Config().LateralFriction != want.LateralFriction {
			t.Fatalf("tire %d on material %d is tuned for %d with lateral grip %.2f", i, tire.GroundMaterialID(), ctrl.tireSurface[i], tire.Config().LateralFriction)
		}
		if i >= 2 && (tire.GroundMaterialID() != roverSurfaceTar || tire.Config().LateralFriction != 1.50) {
			t.Fatalf("rear tire %d is not gripping the asphalt: material %d, lateral grip %.2f", i, tire.GroundMaterialID(), tire.Config().LateralFriction)
		}
	}
	// The front wheels stand on the tilted ramp foot, so the wheel loads sum to a little over the weight.
	if want := float64(mass) * 9.81; mass < 300 || math.Abs(load-want) > 0.06*want {
		t.Fatalf("tires carry %.0f N, want the rover's %.0f kg weight of %.0f N", load, mass, want)
	}
	if awake, _ := body.IsAwake(); awake {
		t.Fatalf("parked rover did not fall asleep on its parking brakes")
	}

	// Driving: the motors push, the brakes let go, and the wheels roll at the ground speed.
	ctrl.throttle = 0.5
	stepRover(t, ctrl, sp, 90)
	v, _ := body.LinearVelocity()
	speed := math.Hypot(float64(v.X), float64(v.Y))
	if want := 0.5 * roverSpinPerUnit * roverTireRadius; math.Abs(speed-want) > 0.15*want {
		t.Fatalf("rover at 50%% throttle runs at %.2f m/s, want about %.2f m/s", speed, want)
	}
	for i, tire := range ctrl.tires {
		if tire.BrakeForce() != 0 {
			t.Fatalf("tire %d keeps its parking brake on while driving", i)
		}
		if spin := float64(tire.SpinSpeed()) * roverTireRadius; tire.Grounded() && math.Abs(spin-speed) > 0.2*speed {
			t.Fatalf("tire %d rolls at %.2f m/s on a rover moving at %.2f m/s", i, spin, speed)
		}
	}

	// Off the track the tires find sand and lose grip.
	ctrl.throttle = 0
	if isAsphaltTrackCell(0, -5.6) {
		t.Fatalf("test setup: (0, -5.6) is supposed to be sand")
	}
	if err := ctrl.teleportRoverPose(0, -5.6, 0); err != nil {
		t.Fatalf("teleportRoverPose: %v", err)
	}
	stepRover(t, ctrl, sp, 60)
	for i, tire := range ctrl.tires {
		if !tire.Grounded() || ctrl.tireSurface[i] != roverSurfaceSnd || tire.Config().LateralFriction != 1.10 {
			t.Fatalf("tire %d on sand: grounded=%v tuned for %d, lateral grip %.2f", i, tire.Grounded(), ctrl.tireSurface[i], tire.Config().LateralFriction)
		}
	}

	// On the bridge the tires stand on the loose planks.
	if err := ctrl.teleportRoverPose(0, 0, 0); err != nil {
		t.Fatalf("teleportRoverPose: %v", err)
	}
	stepRover(t, ctrl, sp, 90)
	for i, tire := range ctrl.tires {
		plank, ok := sp.BindingForBody(tire.GroundBody())
		if !ok || plank.Mode() != ntbox3d.Dynamic {
			t.Fatalf("tire %d on the bridge is not standing on a dynamic plank", i)
		}
		if name, _ := scene.NodeName(plank.Node()); !strings.HasPrefix(name, "bridge-plank-") {
			t.Fatalf("tire %d on the bridge stands on %q", i, name)
		}
	}

	// Steering geometry: both front wheels point around one turn centre, the inner wheel more.
	const track = 0.72
	for _, steer := range []float32{0.2, 0.5, roverAutoMaxSteer, -0.5} {
		left, right := roverAckermann(steer, track), roverAckermann(steer, -track)
		inner, outer := left, right
		if steer < 0 {
			inner, outer = right, left
		}
		if math.Abs(float64(inner)) <= math.Abs(float64(steer)) || math.Abs(float64(outer)) >= math.Abs(float64(steer)) {
			t.Fatalf("steer %.2f: inner %.3f outer %.3f, want inner > steer > outer", steer, inner, outer)
		}
		// Both wheels' axles meet the rear axle line at the same point.
		cl := roverWheelbase/math.Tan(float64(left)) + track
		cr := roverWheelbase/math.Tan(float64(right)) - track
		if math.Abs(cl-cr) > 1e-3 {
			t.Fatalf("steer %.2f: front wheels turn about different centres (%.4f vs %.4f m)", steer, cl, cr)
		}
	}
	if roverAckermann(0, track) != 0 {
		t.Fatalf("straight ahead must not steer either wheel")
	}
}

// stepRover advances the rover demo n ticks exactly as the host does.
func stepRover(t *testing.T, ctrl *roverCtrl, sp *ntbox3d.Space, n int) {
	t.Helper()
	for range n {
		if err := ctrl.beforeStep(sp); err != nil {
			t.Fatalf("beforeStep: %v", err)
		}
		if err := sp.Step(); err != nil {
			t.Fatalf("Step: %v", err)
		}
	}
}

// placeRover puts the rover at pose xf with zero velocity. Its wheels are tires on the chassis,
// not bodies, so they come along.
func placeRover(t *testing.T, ctrl *roverCtrl, xf box3d.Transform) {
	t.Helper()
	if err := ctrl.chassisBind.Teleport(xf); err != nil {
		t.Fatalf("chassis Teleport: %v", err)
	}
	_ = ctrl.chassisBind.Body().SetLinearVelocity(box3d.Vec3{})
	_ = ctrl.chassisBind.Body().SetAngularVelocity(box3d.Vec3{})
}

func newRoverForTest(t *testing.T, ctrl *roverCtrl) (*nt3d.Scene, *ntbox3d.Space) {
	t.Helper()
	scene := nt3d.NewScene()
	sp, err := ctrl.setup(scene)
	if err != nil {
		t.Fatalf("rover setup: %v", err)
	}
	t.Cleanup(func() {
		_ = sp.Close()
		ctrl.close()
	})
	return scene, sp
}

func TestRoverAutopilotEnduranceAndBreakableGate(t *testing.T) {
	// The default run, and the same run with a boulder dropped in front of the rover at 20 s.
	for _, tc := range []struct {
		name     string
		rockTick int
	}{
		{name: "default", rockTick: -1},
		{name: "rock at 20s", rockTick: 20 * 60},
	} {
		t.Run(tc.name, func(t *testing.T) {
			ctrl := &roverCtrl{autopilot: true, throttle: 0.82}
			scene, sp := newRoverForTest(t, ctrl)

			// 1. The breakable hazard gate must NOT snap on initial settling ticks before the
			// rover reaches X = 5.5.
			stepRover(t, ctrl, sp, 20)
			if ctrl.gateBroken || !strings.Contains(ctrl.telemetry(sp), "gate armed") {
				t.Fatalf("hazard gate snapped prematurely before rover impact: gateBroken=%v telemetry=%q",
					ctrl.gateBroken, ctrl.telemetry(sp))
			}

			// 2. Drive the autopilot for 600 simulated seconds (150 s under -short). It must smash
			// the hazard gate on lap 1 and then actually drive its laps: position jumps > 1 m
			// (teleports) are excluded from travel, lap progress is measured along the centre line,
			// and the watchdog teleport, reverse-unstuck manoeuvre and turtle reset may only be
			// rare fallbacks. It must also stay on or near the asphalt throughout.
			totalTicks := 36000
			minLaps := 40
			if testing.Short() {
				totalTicks = 9000
				minLaps = 10
			}
			prevXF := ctrl.chassisBind.CurrentTransform()
			var windowTravel float64
			jumps, offAsphalt := 0, 0
			sawGateEvent := false

			for tick := 20; tick < totalTicks; tick++ {
				if tick == tc.rockTick {
					if handled, _, err := ctrl.handleKey("n", scene, sp); err != nil || !handled {
						t.Fatalf("handleKey('n'): handled=%v err=%v", handled, err)
					}
				}
				stepRover(t, ctrl, sp, 1)
				if strings.Contains(ctrl.telemetry(sp), "hazard WeldJoint snapped!") {
					sawGateEvent = true
				}
				curXF := ctrl.chassisBind.CurrentTransform()
				if d := math.Hypot(float64(curXF.P.X-prevXF.P.X), float64(curXF.P.Y-prevXF.P.Y)); d > 1.0 {
					jumps++
				} else {
					windowTravel += d
				}
				prevXF = curXF
				if !isAsphaltTrackCell(float32(curXF.P.X), float32(curXF.P.Y)) {
					offAsphalt++
				}
				if td := roverTrackDistance(float32(curXF.P.X), float32(curXF.P.Y)); td > 3.0 {
					t.Fatalf("rover autopilot strayed %.2f m from the course centre line at tick %d: pos=(%.2f, %.2f)",
						td, tick, curXF.P.X, curXF.P.Y)
				}

				if (tick+1)%360 == 0 {
					if windowTravel < 5.0 {
						t.Fatalf("rover autopilot stalled around tick %d (%.1fs): 6s travel=%.2fm at pos=(%.2f, %.2f, %.2f) trackS=%.1f",
							tick+1, float64(tick+1)/60.0, windowTravel, curXF.P.X, curXF.P.Y, curXF.P.Z, ctrl.trackS)
					}
					windowTravel = 0
				}
				if tick == 15*60 && ctrl.laps() < 1 {
					t.Fatalf("rover autopilot had not completed its first lap after 15 s (progress %.1f m of %.1f m)",
						ctrl.progress, roverTrackLength)
				}
			}
			if !ctrl.gateBroken || !sawGateEvent {
				t.Fatalf("expected rover autopilot to smash the hazard gate and report it in telemetry: gateBroken=%v reported=%v",
					ctrl.gateBroken, sawGateEvent)
			}
			if laps := ctrl.laps(); laps < minLaps {
				t.Fatalf("rover completed only %d full laps in %.0fs, want >= %d", laps, float64(totalTicks)/60.0, minLaps)
			}
			if ctrl.recoverCount > 2 || jumps > 2 {
				t.Fatalf("rover autopilot leaned on the watchdog: %d teleports to track, %d position jumps > 1 m (want <= 2)",
					ctrl.recoverCount, jumps)
			}
			if ctrl.reverseTotal > 8 || ctrl.rightCount > 1 {
				t.Fatalf("rover autopilot needed %d reverse-unstuck manoeuvres (want <= 8) and %d turtle resets (want <= 1)",
					ctrl.reverseTotal, ctrl.rightCount)
			}
			if frac := float64(offAsphalt) / float64(totalTicks); frac > 0.05 {
				t.Fatalf("rover autopilot spent %.1f%% of the run off the asphalt, want <= 5%%", 100*frac)
			}
		})
	}
}

func TestRoverCornerPace(t *testing.T) {
	ctrl := &roverCtrl{autopilot: true, throttle: 0.82}
	_, sp := newRoverForTest(t, ctrl)
	body := ctrl.chassisBind.Body()

	// Complete lap 1 first so the breakable hazard gate is cleared and pace has stabilized,
	// then measure lap 2+ straightaway speed, pre-turn braking throttle, and corner speed.
	var (
		straightSpeedSum float64
		straightSamples  int
		cornerSpeedSum   float64
		cornerSamples    int
		brakeZoneSamples int
	)
	for range 2100 {
		stepRover(t, ctrl, sp, 1)
		if ctrl.laps() < 1 || ctrl.reverseTicks > 0 {
			continue
		}
		lv, err := body.LinearVelocity()
		if err != nil {
			t.Fatalf("LinearVelocity: %v", err)
		}
		hSpeed := math.Hypot(float64(lv.X), float64(lv.Y))
		s := ctrl.trackS
		inCurve := roverTrackCurved(s)
		approachingCurve := !inCurve && roverTrackCurved(s+2.2)

		switch {
		case inCurve:
			cornerSpeedSum += hSpeed
			cornerSamples++
		case approachingCurve:
			// Pre-turn braking zone on the straight before steering reaches near-lock (>75%):
			// commanded throttle must already drop to the 2.7 m/s corner target (~0.466).
			if math.Abs(float64(ctrl.steer))/roverAutoMaxSteer <= 0.75 {
				brakeZoneSamples++
				if ctrl.prevCmdThrottle > 0.52 {
					t.Fatalf("rover failed to brake 2.2 m before turn at trackS=%.2f (steer=%.2f): throttle=%.3f, want <= 0.52",
						s, ctrl.steer, ctrl.prevCmdThrottle)
				}
			}
		default:
			// Mid-straight clear of turn exit acceleration (at least 2.5 m into the straight).
			if roverTrackCurved(s - 2.5) {
				continue
			}
			straightSpeedSum += hSpeed
			straightSamples++
		}
	}

	if straightSamples < 120 || cornerSamples < 180 || brakeZoneSamples < 20 {
		t.Fatalf("insufficient lap samples: straight=%d corner=%d brakeZone=%d",
			straightSamples, cornerSamples, brakeZoneSamples)
	}
	straightAvg := straightSpeedSum / float64(straightSamples)
	cornerAvg := cornerSpeedSum / float64(cornerSamples)
	if straightAvg < 3.40 {
		t.Fatalf("rover straightaway pace too slow: mean %.2f m/s, want >= 3.40 m/s", straightAvg)
	}
	if cornerAvg > 2.95 {
		t.Fatalf("rover corner pace too fast (corner speed cap missing?): mean %.2f m/s, want <= 2.95 m/s", cornerAvg)
	}
	if straightAvg-cornerAvg < 0.65 {
		t.Fatalf("rover did not slow meaningfully for corners: straight=%.2f m/s corner=%.2f m/s (diff=%.2f, want >= 0.65)",
			straightAvg, cornerAvg, straightAvg-cornerAvg)
	}
}

func TestRoverManualControlAndRecovery(t *testing.T) {
	ctrl := &roverCtrl{autopilot: true, throttle: 0.82}
	scene, sp := newRoverForTest(t, ctrl)
	body := ctrl.chassisBind.Body()
	gz := canyonHeightSampler(-5.2, 0)

	// 1. Leaving autopilot mid-reverse must NOT leave manual throttle negative.
	stepRover(t, ctrl, sp, 5)
	ctrl.reverseTicks = 20
	ctrl.reverseSteer = -0.44
	stepRover(t, ctrl, sp, 1)
	if ctrl.prevCmdThrottle >= 0 {
		t.Fatalf("expected the reverse manoeuvre to command negative throttle, got %.2f", ctrl.prevCmdThrottle)
	}
	handled, st, err := ctrl.handleKey("w", scene, sp)
	if err != nil || !handled || ctrl.throttle < 0.25 || strings.Contains(st, "-") {
		t.Fatalf("pressing 'w' mid-reverse kept negative throttle: throttle=%.2f status=%q", ctrl.throttle, st)
	}

	// 2. Whatever fractional throttle the autopilot leaves behind, repeated 's' presses stop at
	// exactly zero on the way to reverse, and the parked rover then falls asleep.
	for _, auto := range []float32{0.74, 0.47, 0.33, 0.60, 1.0} {
		ctrl.autopilot = true
		ctrl.throttle = auto
		sawZero := false
		for range 5 {
			_, _, _ = ctrl.handleKey("s", scene, sp)
			if ctrl.throttle == 0 {
				sawZero = true
				break
			}
			if ctrl.throttle < 0 {
				break
			}
		}
		if !sawZero {
			t.Fatalf("'s' presses from autopilot throttle %.2f skipped zero: throttle=%.3f", auto, ctrl.throttle)
		}
	}
	if got := stepThrottle(-0.10, 0.25); got != 0 {
		t.Fatalf("stepThrottle(-0.10, +0.25) = %.2f, want 0 (stop at zero when crossing it)", got)
	}
	if got := stepThrottle(0, -0.25); got != -0.25 {
		t.Fatalf("stepThrottle(0, -0.25) = %.2f, want -0.25", got)
	}
	if err := ctrl.teleportRoverPose(-5.2, 0, 0); err != nil {
		t.Fatalf("teleportRoverPose: %v", err)
	}
	ctrl.steer = 0
	stepRover(t, ctrl, sp, 600)
	if awake, _ := body.IsAwake(); awake {
		t.Fatalf("expected parked rover island to fall asleep after 10s at zero throttle")
	}

	// 3. Pressing 'w' on the sleeping rover wakes it and drives forward immediately.
	parkedX := float64(ctrl.chassisBind.CurrentTransform().P.X)
	_, _, _ = ctrl.handleKey("w", scene, sp)
	stepRover(t, ctrl, sp, 60)
	if movedX := float64(ctrl.chassisBind.CurrentTransform().P.X) - parkedX; movedX < 0.6 {
		t.Fatalf("pressing 'w' on sleeping parked rover failed to wake and drive: movedX=%.3f m, want >= 0.6 m", movedX)
	}

	// 4. A parked rover holding a steering angle is not re-woken every tick: it sleeps too, and
	// a steering change (but only a change) wakes it.
	if err := ctrl.teleportRoverPose(-5.2, 0, 0); err != nil {
		t.Fatalf("teleportRoverPose: %v", err)
	}
	ctrl.throttle = 0
	ctrl.steer = 0.28
	stepRover(t, ctrl, sp, 600)
	if awake, _ := body.IsAwake(); awake {
		t.Fatalf("parked rover with steer=%.2f never fell asleep: the wake block re-woke it every tick", ctrl.steer)
	}
	stepRover(t, ctrl, sp, 5)
	if awake, _ := body.IsAwake(); awake {
		t.Fatalf("unchanged steering woke the sleeping rover")
	}
	_, _, _ = ctrl.handleKey("k", scene, sp)
	if err := ctrl.beforeStep(sp); err != nil {
		t.Fatalf("beforeStep: %v", err)
	}
	if awake, _ := body.IsAwake(); !awake {
		t.Fatalf("centering the steering did not wake the sleeping rover")
	}

	// 5. Side-tilt dead band (up.Z ≈ 0.30): a rover resting at this tilt is neither "upright"
	// for the stuck detector nor, with thresholds of 0.25/0.35, "tipped" for roll recovery. The
	// recovery timer must run here, and the rover must end up back on its wheels.
	ctrl.throttle = 0
	ctrl.steer = 0
	qDeadBand, err := box3d.QuatFromAxisAngle(box3d.Vec3{X: 1}, -1.26) // cos(1.26) ≈ 0.306
	if err != nil {
		t.Fatalf("QuatFromAxisAngle: %v", err)
	}
	placeRover(t, ctrl, box3d.Transform{P: box3d.Pos{X: -5.2, Y: 0, Z: box3d.PosScalar(gz + 0.65)}, Q: qDeadBand})
	if err := sp.Step(); err != nil { // establish surface contact
		t.Fatalf("Step: %v", err)
	}
	if up := ctrl.chassisBind.CurrentTransform().Q.RotateVector(box3d.Vec3{Z: 1}); up.Z < 0.25 || up.Z > 0.36 {
		t.Fatalf("test setup: expected up.Z inside the old dead band [0.25, 0.35], got %.3f", up.Z)
	}
	ctrl.upsideDownTicks = 0
	if err := ctrl.beforeStep(sp); err != nil {
		t.Fatalf("beforeStep: %v", err)
	}
	if ctrl.upsideDownTicks != 1 {
		t.Fatalf("roll-recovery timer did not advance at up.Z≈0.30 (dead band): upsideDownTicks=%d", ctrl.upsideDownTicks)
	}
	stepRover(t, ctrl, sp, 150)
	if up := ctrl.chassisBind.CurrentTransform().Q.RotateVector(box3d.Vec3{Z: 1}); up.Z < 0.85 {
		t.Fatalf("rover stuck in side-tilt dead band: up.Z=%.3f, want >= 0.85", up.Z)
	}

	// 6. A tipped rover that keeps sliding or thrashing above the old 2.5 m/s speed gate must
	// still run down its recovery timer instead of having it zeroed every tick; the timer only
	// decays while airborne and only clears once the rover is upright again.
	qSide, err := box3d.QuatFromAxisAngle(box3d.Vec3{X: 1}, 1.68)
	if err != nil {
		t.Fatalf("QuatFromAxisAngle: %v", err)
	}
	placeRover(t, ctrl, box3d.Transform{P: box3d.Pos{X: -5.2, Y: 0, Z: box3d.PosScalar(gz + 0.62)}, Q: qSide})
	if err := sp.Step(); err != nil {
		t.Fatalf("Step: %v", err)
	}
	ctrl.upsideDownTicks = 40
	ctrl.throttle = 0.80 // non-zero throttle so removing tipped wheel-cutoff fails the check below!
	_ = body.SetLinearVelocity(box3d.Vec3{X: 3.2})
	if err := ctrl.beforeStep(sp); err != nil {
		t.Fatalf("beforeStep: %v", err)
	}
	ctrl.throttle = 0
	if ctrl.upsideDownTicks != 41 {
		t.Fatalf("fast-sliding tipped rover reset its roll-recovery timer: upsideDownTicks=%d, want 41", ctrl.upsideDownTicks)
	}
	if ctrl.prevCmdThrottle != 0 {
		t.Fatalf("tipped rover still drives its wheels: cmdThrottle=%.2f", ctrl.prevCmdThrottle)
	}
	// Airborne and still tipped: the timer decays by one per tick rather than clearing.
	placeRover(t, ctrl, box3d.Transform{P: box3d.Pos{X: -5.2, Y: 0, Z: 6.0}, Q: qSide})
	if err := sp.Step(); err != nil { // drop the ground contacts from the previous pose
		t.Fatalf("Step: %v", err)
	}
	ctrl.upsideDownTicks = 41
	stepRover(t, ctrl, sp, 3)
	if ctrl.upsideDownTicks != 38 {
		t.Fatalf("airborne tipped rover: upsideDownTicks=%d after 3 ticks, want 38 (decay, not reset)", ctrl.upsideDownTicks)
	}
	// However long it thrashes, it is back on its wheels within a few seconds.
	stepRover(t, ctrl, sp, 300)
	if up := ctrl.chassisBind.CurrentTransform().Q.RotateVector(box3d.Vec3{Z: 1}); up.Z < 0.85 || ctrl.upsideDownTicks != 0 {
		t.Fatalf("rover did not recover from its side: up.Z=%.3f upsideDownTicks=%d", up.Z, ctrl.upsideDownTicks)
	}

	// 7. Events are shown in telemetry for a few seconds, then cleared.
	ctrl.noteEvent("auto-righted rover")
	if tel := ctrl.telemetry(sp); !strings.Contains(tel, "auto-righted rover") {
		t.Fatalf("telemetry does not surface the last event: %q", tel)
	}
	stepRover(t, ctrl, sp, roverEventTicks)
	if tel := ctrl.telemetry(sp); strings.Contains(tel, "auto-righted rover") {
		t.Fatalf("telemetry still shows a stale event after %d ticks: %q", roverEventTicks, tel)
	}

	// 8. Re-engaging the autopilot after manual driving picks up the course where the rover is.
	// Park it on the northern straight facing west (the direction of travel there): it must
	// carry on along the straight, not cut across the canyon toward a stale target.
	if err := ctrl.teleportRoverPose(1.0, 5.2, math.Pi); err != nil {
		t.Fatalf("teleportRoverPose: %v", err)
	}
	ctrl.autopilot = false
	ctrl.throttle = 0
	stepRover(t, ctrl, sp, 30)
	if _, status, _ := ctrl.handleKey("space", scene, sp); !ctrl.autopilot || !strings.Contains(status, "engaged") {
		t.Fatalf("space did not engage the autopilot: status=%q", status)
	}
	startProgress := ctrl.progress
	for tick := range 240 {
		stepRover(t, ctrl, sp, 1)
		p := ctrl.chassisBind.CurrentTransform().P
		if td := roverTrackDistance(float32(p.X), float32(p.Y)); td > 1.55 {
			t.Fatalf("re-engaged autopilot left the asphalt at tick %d: pos=(%.2f, %.2f), %.2f m from the centre line", tick, p.X, p.Y, td)
		}
	}
	if gained := ctrl.progress - startProgress; gained < 6.0 {
		t.Fatalf("re-engaged autopilot made only %.1f m of course progress in 4 s, want >= 6 m", gained)
	}
	if ctrl.recoverCount != 0 {
		t.Fatalf("re-engaged autopilot needed %d watchdog teleports", ctrl.recoverCount)
	}

	// 9. Roll-recovery hysteresis & lap floor: a parked rover placed just below the 0.65 engage
	// threshold must be driven all the way upright (>= 0.90) rather than servoing and sleeping at
	// up.Z ≈ 0.65, and negative progress must still read "lap 1" rather than "lap 0".
	ctrl.autopilot = true
	ctrl.progress = -1.25
	if tel := ctrl.telemetry(sp); strings.Contains(tel, "lap 0") || !strings.Contains(tel, "lap 1") {
		t.Fatalf("expected negative initial progress to clamp readout to lap 1, got %q", tel)
	}
	ctrl.autopilot = false
	ctrl.throttle = 0
	qNearApex, err := box3d.QuatFromAxisAngle(box3d.Vec3{X: 1}, 0.92) // cos(0.92) ≈ 0.606 < 0.65
	if err != nil {
		t.Fatalf("QuatFromAxisAngle(nearApex): %v", err)
	}
	placeRover(t, ctrl, box3d.Transform{P: box3d.Pos{X: -5.2, Y: 0, Z: box3d.PosScalar(gz + 0.68)}, Q: qNearApex})
	stepRover(t, ctrl, sp, 120)
	if up := ctrl.chassisBind.CurrentTransform().Q.RotateVector(box3d.Vec3{Z: 1}); up.Z < 0.92 {
		t.Fatalf("roll-recovery hysteresis failed to finish righting rover past 0.65 apex: up.Z=%.3f, want >= 0.92", up.Z)
	}

	// 10. Watchdog boulder-pile clearance: block the rover on the northern straight with three
	// heavy boulders clustered on the centre line so the watchdog trips; recoverToTrack must place
	// the rover PAST the boulder cluster in 1 teleport (not loop onto the same obstruction).
	if err := ctrl.teleportRoverPose(2.5, 5.2, math.Pi); err != nil {
		t.Fatalf("teleportRoverPose(watchdog): %v", err)
	}
	for i, bx := range []float32{0.6, -0.3, -1.2} {
		if err := ctrl.spawnRock(scene, sp, nt3dmath.Vec3{X: bx, Y: 5.2, Z: canyonHeightSampler(bx, 5.2) + 0.7}); err != nil {
			t.Fatalf("spawnRock(%d): %v", i, err)
		}
		rk := ctrl.rocks[len(ctrl.rocks)-1]
		// Make the test boulders massive so the rover cannot simply bulldoze them before the watchdog trips.
		if shapes, err := rk.bind.Body().Shapes(); err == nil {
			for _, sh := range shapes {
				_ = sh.SetDensity(18000, true)
			}
		}
	}
	ctrl.autopilot = true
	ctrl.recoverCount = 0
	ctrl.resetAutopilotState()
	ctrl.watchTicks = 478 // trip watchdog in 2 ticks right behind the 3-boulder blockade
	startProg := ctrl.progress
	stepRover(t, ctrl, sp, 360)
	if ctrl.recoverCount != 1 {
		t.Fatalf("expected watchdog to clear the 3-boulder centre-line blockade in 1 teleport, got %d", ctrl.recoverCount)
	}
	if gained := ctrl.progress - startProg; gained < 8.0 {
		t.Fatalf("rover made only %.1f m of progress in 6 s after watchdog recovery past boulders, want >= 8.0 m", gained)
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

	// Spawn up to 18 props and fire 20 shockwaves around the patrolling explorer. Every prop
	// must stay inside the rails and below the top of their colliders on every tick, and none
	// may be recycled: the bounds are tighter than recycleEscapedProps's, so an over-strong
	// blast fails here instead of being hidden by the recycler.
	settle := func(n int) {
		t.Helper()
		for range n {
			if err := pCtrl.beforeStep(sp); err != nil {
				t.Fatalf("beforeStep: %v", err)
			}
			if err := sp.Step(); err != nil {
				t.Fatalf("Step: %v", err)
			}
		}
	}
	for range 12 {
		if _, _, err := pCtrl.handleKey("c", scene, sp); err != nil {
			t.Fatalf("handleKey('c'): %v", err)
		}
		settle(20) // let each prop drop clear before the next spawns in the same place
	}
	settle(60)
	for blast := range 20 {
		handled, status, err := pCtrl.handleKey("e", scene, sp)
		if err != nil || !handled || !strings.Contains(status, "shockwave around") {
			t.Fatalf("arena blast %d: handled=%v status=%q err=%v", blast, handled, status, err)
		}
		// A second press inside the cooldown must not stack another impulse.
		if _, status, _ := pCtrl.handleKey("e", scene, sp); status != "shockwave recharging" {
			t.Fatalf("arena blast %d: expected the cooldown to reject an immediate second blast, got %q", blast, status)
		}
		for range blastCooldownTicks {
			if err := pCtrl.beforeStep(sp); err != nil {
				t.Fatalf("beforeStep after blast: %v", err)
			}
			if err := sp.Step(); err != nil {
				t.Fatalf("Step after blast: %v", err)
			}
			for i, pr := range pCtrl.props {
				p := pr.bind.CurrentTransform().P
				if math.Abs(float64(p.X)) > 7.76 || math.Abs(float64(p.Y)) > 6.26 || float64(p.Z) < -0.1 || float64(p.Z) > 4.0 {
					t.Fatalf("arena prop[%d] left the arena after blast %d: pos=(%.2f, %.2f, %.2f)", i, blast, p.X, p.Y, p.Z)
				}
			}
		}
	}
	if len(pCtrl.props) != 18 {
		t.Fatalf("expected 18 props, got %d", len(pCtrl.props))
	}
	if pCtrl.recycleCount != 0 {
		t.Fatalf("%d arena props were recycled after escaping the arena, want 0", pCtrl.recycleCount)
	}
}
