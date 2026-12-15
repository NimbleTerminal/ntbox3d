package demo

import (
	"errors"
	"math"
	"strings"
	"testing"
	"time"

	tea "charm.land/bubbletea/v2"
	boobaactions "nimbleterminal.dev/booba/actions"
	"nimbleterminal.dev/booba/actions/bubblehelp"
	"nimbleterminal.dev/nt3d"
	nt3dmath "nimbleterminal.dev/nt3d/math"
	nt3dwidget "nimbleterminal.dev/nt3d/widget"
	"nimbleterminal.dev/ntbox3d"
	"nimbleterminal.dev/ntgamepad"
	"nimbleterminal.dev/ntpicture"
)

func pressRuneKey(r rune) tea.KeyPressMsg {
	return tea.KeyPressMsg{Code: r, Text: string(r)}
}

func TestHostModelBusyPreservesElapsedSimulationTime(t *testing.T) {
	h, err := newHostModel(&playgroundCtrl{}, nt3d.Software, ntpicture.KittyMediumDirect, nil, 0)
	if err != nil {
		t.Fatalf("newHostModel: %v", err)
	}
	defer h.cleanup()

	busy := false
	h.busyFn = func() bool { return busy }

	t0 := time.Now()
	h.lastTick = t0

	// Two ticks arrive while the renderer is busy (t0+20ms and t0+40ms).
	// Neither must advance lastTick or step physics.
	busy = true
	_, _ = h.Update(tickMsg(t0.Add(20 * time.Millisecond)))
	_, _ = h.Update(tickMsg(t0.Add(40 * time.Millisecond)))
	if h.space.Tick() != 0 {
		t.Fatalf("expected 0 physics steps while view busy, got %d", h.space.Tick())
	}
	if !h.lastTick.Equal(t0) {
		t.Fatalf("busy tick discarded elapsed wall-clock time: lastTick=%v, want %v", h.lastTick, t0)
	}

	// Renderer finishes right before t0+52ms (~3.12 fixed 60 Hz ticks): all 3 steps must catch up!
	busy = false
	_, _ = h.Update(tickMsg(t0.Add(52 * time.Millisecond)))
	if h.space.Tick() != 3 {
		t.Fatalf("expected 3 caught-up physics ticks after 52ms busy render, got %d", h.space.Tick())
	}
}

type failOnSecondSetupCtrl struct {
	playgroundCtrl
	setups int
}

func (f *failOnSecondSetupCtrl) setup(scene *nt3d.Scene) (*ntbox3d.Space, error) {
	f.setups++
	if f.setups == 2 {
		return nil, errors.New("simulated setup failure on reset")
	}
	return f.playgroundCtrl.setup(scene)
}

func TestHostModelResetClosesCurrentSpaceAndSurvivesFailedReset(t *testing.T) {
	h, err := newHostModel(&playgroundCtrl{}, nt3d.Software, ntpicture.KittyMediumDirect, nil, 0)
	if err != nil {
		t.Fatalf("newHostModel: %v", err)
	}

	firstSpace := h.space
	_, _ = h.Update(pressRuneKey('x'))
	if !firstSpace.IsClosed() {
		t.Fatalf("expected 'x' reset to close first Space")
	}
	secondSpace := h.space
	if secondSpace == nil || secondSpace == firstSpace || secondSpace.IsClosed() {
		t.Fatalf("expected fresh open second Space after 'x' reset")
	}

	// Cleanup must close the CURRENT (second) Space, not the already-closed initial Space!
	h.cleanup()
	if !secondSpace.IsClosed() {
		t.Fatalf("expected h.cleanup() to close the current post-reset Space")
	}

	// Now verify a failed reset leaves hostModel paused and panic-free across all messages and View().
	fh, err := newHostModel(&failOnSecondSetupCtrl{}, nt3d.Software, ntpicture.KittyMediumDirect, nil, 0)
	if err != nil {
		t.Fatalf("newHostModel(failOnSecondSetupCtrl): %v", err)
	}
	defer fh.cleanup()

	_, _ = fh.Update(pressRuneKey('x'))
	if fh.space != nil || !fh.paused {
		t.Fatalf("expected failed reset to leave space=nil and paused=true, got space=%v paused=%v", fh.space, fh.paused)
	}
	if !strings.Contains(fh.status, "simulated setup failure") {
		t.Fatalf("expected failure message in status, got %q", fh.status)
	}

	// None of these messages or View() may panic when fh.space == nil.
	_, _ = fh.Update(tickMsg(time.Now().Add(33 * time.Millisecond)))
	_, _ = fh.Update(pressRuneKey('.'))
	_, _ = fh.Update(pressRuneKey('o'))
	_, _ = fh.Update(pressRuneKey('b'))
	_, _ = fh.Update(nt3dwidget.PickMsg{})
	_, _ = fh.Update(tea.WindowSizeMsg{Width: 0, Height: 0})
	if zeroView := fh.View(); zeroView.Content == "" {
		t.Fatalf("expected non-empty clamped View() on 0x0 WindowSizeMsg")
	}
	_, _ = fh.Update(tea.WindowSizeMsg{Width: 80, Height: 24})
	view := fh.View()
	if !strings.Contains(view.Content, "unavailable") {
		t.Fatalf("expected View() to render unavailable telemetry cleanly, got %q", view.Content)
	}

	// A subsequent successful 'x' reset must unpause the host and restore a live Space.
	_, _ = fh.Update(pressRuneKey('x'))
	if fh.space == nil || fh.space.IsClosed() || fh.paused {
		t.Fatalf("expected subsequent successful reset to unpause host with live Space, got space=%v paused=%v",
			fh.space, fh.paused)
	}
}

func TestHostModelGPUFailureFallsBackToSoftware(t *testing.T) {
	h, err := newHostModel(&playgroundCtrl{}, nt3d.WebGPU, ntpicture.KittyMediumDirect, nil, 0)
	if err != nil {
		t.Fatalf("newHostModel: %v", err)
	}
	defer h.cleanup()

	if h.view.RenderMode() != nt3d.WebGPU {
		t.Fatalf("expected initial WebGPU render mode, got %v", h.view.RenderMode())
	}
	_, cmd := h.Update(nt3dwidget.RenderFailedMsg{ID: h.view.ID(), Err: errors.New("no GPU")})
	if h.view.RenderMode() != nt3d.Software {
		t.Fatalf("expected RenderFailedMsg to switch view to Software, got %v", h.view.RenderMode())
	}
	if cmd != nil {
		if msg := cmd(); msg != nil {
			_, _ = h.Update(msg)
		}
	}
	if h.view.RenderMode() != nt3d.Software {
		t.Fatalf("expected view to stay in Software after command execution, got %v", h.view.RenderMode())
	}
}

func TestHostModelArenaReplayIsolatesHiddenLiveWorld(t *testing.T) {
	ctrl := &arenaCtrl{patrol: true}
	h, err := newHostModel(ctrl, nt3d.Software, ntpicture.KittyMediumDirect, nil, 0)
	if err != nil {
		t.Fatalf("newHostModel(arena): %v", err)
	}
	defer h.cleanup()

	// Step live arena 20 ticks and enable host live debug overlay ('o' -> mode 1).
	for range 20 {
		if err := h.stepOnce(); err != nil {
			t.Fatalf("stepOnce: %v", err)
		}
	}
	_, _ = h.Update(pressRuneKey('o'))
	if !h.debugDrawer.Enabled() {
		t.Fatalf("expected live debugDrawer enabled before replay")
	}
	liveTickBeforeReplay := h.space.Tick()

	// Enter 'B3RC' replay ('v'): live debugDrawer must hide while replayDrawer activates.
	_, _ = h.Update(pressRuneKey('v'))
	if !ctrl.inReplay {
		t.Fatalf("expected 'v' to enter 'B3RC' replay")
	}
	if h.debugDrawer.Enabled() {
		t.Fatalf("expected host live debugDrawer to be disabled during 'B3RC' replay")
	}
	if !ctrl.replayDrawer.Enabled() {
		t.Fatalf("expected replayDrawer to be enabled during 'B3RC' replay")
	}

	// Pressing '.', ',', 'o', 'a', and receiving tickMsg during replay must NOT advance live h.space
	// or re-enable h.debugDrawer over the replay!
	frameBefore := ctrl.replayFrame
	_, _ = h.Update(pressRuneKey('['))
	if ctrl.replayFrame >= frameBefore {
		t.Fatalf("expected '[' to scrub backward from %d, got %d", frameBefore, ctrl.replayFrame)
	}
	afterBack := ctrl.replayFrame
	_, _ = h.Update(pressRuneKey('.'))
	if ctrl.replayFrame != afterBack+1 {
		t.Fatalf("expected '.' in replay to scrub +1 frame from %d to %d, got %d", afterBack, afterBack+1, ctrl.replayFrame)
	}
	_, _ = h.Update(pressRuneKey('o'))
	_, _ = h.Update(pressRuneKey('a'))
	// Send two tickMsgs separated by 50 ms (>= 3 fixed physics steps) so h.lastTick is seeded
	// and a non-zero elapsed interval actually tests that tickMsg refuses to step during replay!
	t0 := time.Now()
	_, _ = h.Update(tickMsg(t0))
	_, _ = h.Update(tickMsg(t0.Add(50 * time.Millisecond)))

	if h.space.Tick() != liveTickBeforeReplay {
		t.Fatalf("hidden live world stepped during replay: got tick %d, want %d", h.space.Tick(), liveTickBeforeReplay)
	}
	if h.debugDrawer.Enabled() {
		t.Fatalf("hidden live debugDrawer re-enabled over replay")
	}

	// Exit 'B3RC' replay ('v'): live debugDrawer (mode 1) must automatically restore!
	_, _ = h.Update(pressRuneKey('v'))
	if ctrl.inReplay {
		t.Fatalf("expected second 'v' to exit replay")
	}
	if !h.debugDrawer.Enabled() {
		t.Fatalf("expected host live debugDrawer to restore after exiting replay")
	}
}

func pressNamedKey(code rune) tea.KeyPressMsg {
	return tea.KeyPressMsg{Code: code}
}

func TestHostModelCameraKeysNeverSplitWithDemoKeys(t *testing.T) {
	// The nt3d widget binds h/j/k/l, c, o and g by default. None of those letters may reach it
	// in any demo or mode; the camera lives on the arrows, +/-, r, z, i and t instead.
	for _, mk := range []func() sceneController{
		func() sceneController { return &playgroundCtrl{} },
		func() sceneController { return &arenaCtrl{patrol: true} },
		func() sceneController { return &roverCtrl{autopilot: true, throttle: 0.82} },
		func() sceneController { return &harborCtrl{autopilot: true, throttle: 0.65} },
	} {
		ctrl := mk()
		t.Run(ctrl.name(), func(t *testing.T) {
			h, err := newHostModel(ctrl, nt3d.Software, ntpicture.KittyMediumDirect, nil, 0)
			if err != nil {
				t.Fatalf("newHostModel: %v", err)
			}
			defer h.cleanup()
			_, _ = h.Update(tea.WindowSizeMsg{Width: 80, Height: 24})

			check := func(mode string) {
				t.Helper()
				for _, r := range "hjklcog" {
					before := h.view.Camera()
					_, _ = h.Update(pressRuneKey(r))
					if after := h.view.Camera(); after != before {
						t.Fatalf("%s: %q changed the camera (azimuth %.1f -> %.1f, elevation %.1f -> %.1f, projection %v -> %v); only arrows, +/-, r, z, i, t may",
							mode, r, before.Azimuth, after.Azimuth, before.Elevation, after.Elevation, before.Projection, after.Projection)
					}
				}
			}
			check("live")
			if ac, ok := ctrl.(*arenaCtrl); ok {
				for range 30 {
					if err := h.stepOnce(); err != nil {
						t.Fatalf("stepOnce: %v", err)
					}
				}
				_, _ = h.Update(pressRuneKey('v'))
				if !ac.inReplay {
					t.Fatalf("expected 'v' to enter replay")
				}
				check("replay")
				_, _ = h.Update(pressRuneKey('v'))
			}

			cam := h.view.Camera()
			_, _ = h.Update(pressNamedKey(tea.KeyLeft))
			if got := h.view.Camera(); got.Azimuth == cam.Azimuth {
				t.Fatalf("left arrow did not orbit the camera (azimuth %.1f)", got.Azimuth)
			}
			cam = h.view.Camera()
			_, _ = h.Update(pressNamedKey(tea.KeyUp))
			if got := h.view.Camera(); got.Elevation == cam.Elevation {
				t.Fatalf("up arrow did not orbit the camera (elevation %.1f)", got.Elevation)
			}
			cam = h.view.Camera()
			_, _ = h.Update(pressRuneKey('+'))
			if got := h.view.Camera(); got.Distance >= cam.Distance {
				t.Fatalf("'+' did not zoom in: distance %.2f -> %.2f", cam.Distance, got.Distance)
			}
			cam = h.view.Camera()
			_, _ = h.Update(pressRuneKey('-'))
			if got := h.view.Camera(); got.Distance <= cam.Distance {
				t.Fatalf("'-' did not zoom out: distance %.2f -> %.2f", cam.Distance, got.Distance)
			}
			cam = h.view.Camera()
			_, _ = h.Update(pressRuneKey('i'))
			if got := h.view.Camera(); got.Projection == cam.Projection {
				t.Fatalf("'i' did not toggle the projection (still %v)", got.Projection)
			}
			_, _ = h.Update(pressRuneKey('i'))
			cam = h.view.Camera()
			_, _ = h.Update(pressRuneKey('r'))
			if got := h.view.Camera(); got.AutoRotate == cam.AutoRotate {
				t.Fatalf("'r' did not toggle camera auto-rotate")
			}
			// t toggles forced glyph rendering on the widget via demoCameraKeyMap().
			glyphBefore := h.view.ForceGlyph()
			_, _ = h.Update(pressRuneKey('t'))
			if h.view.ForceGlyph() == glyphBefore {
				t.Fatalf("'t' did not toggle widget ForceGlyph (still %v)", glyphBefore)
			}
			_, _ = h.Update(pressRuneKey('t'))
			if h.view.ForceGlyph() != glyphBefore {
				t.Fatalf("second 't' did not restore widget ForceGlyph")
			}

			// The host's debug overlay still owns 'o', and 'z' (camera fit) with debug mode 2
			// enabled must still frame the visible scene via Scene.SetNodeBoundsExcluded rather
			// than blowing out to fat AABBs or invisible containment lids.
			_, _ = h.Update(pressRuneKey('z'))
			fitCleanDist := h.view.Camera().Distance
			_, _ = h.Update(pressRuneKey('-'))
			if h.view.Camera().Distance <= fitCleanDist {
				t.Fatalf("expected '-' to zoom out past fitted distance %.2f", fitCleanDist)
			}
			_, _ = h.Update(pressRuneKey('z'))
			if gotDist := h.view.Camera().Distance; math.Abs(float64(gotDist-fitCleanDist)) > 1e-3 {
				t.Fatalf("'z' did not restore fitted camera distance: got %.2f, want %.2f", gotDist, fitCleanDist)
			}
			mode := h.debugMode
			_, _ = h.Update(pressRuneKey('o'))
			if h.debugMode != (mode+1)%3 {
				t.Fatalf("'o' did not cycle the debug overlay: debugMode %d -> %d", mode, h.debugMode)
			}
			_, _ = h.Update(pressRuneKey('o')) // mode 2: shapes + AABBs + joints
			_, _ = h.Update(pressRuneKey('-'))
			_, _ = h.Update(pressRuneKey('z'))
			if gotDist := h.view.Camera().Distance; math.Abs(float64(gotDist-fitCleanDist)) > 1e-3 {
				t.Fatalf("'z' camera fit with debug overlay inflated camera distance from %.2f to %.2f", fitCleanDist, gotDist)
			}

			// In Arena 'B3RC' replay mode (where liveGroup is hidden), replayDrawer temporarily
			// opts back into Scene.Bounds so 'z' still frames the recorded wireframe replay.
			if ac, ok := ctrl.(*arenaCtrl); ok {
				_, _ = h.Update(pressRuneKey('v'))
				if !ac.inReplay {
					t.Fatalf("expected 'v' to re-enter replay")
				}
				if excl, err := h.scene.NodeBoundsExcluded(ac.replayDrawer.Node()); err != nil || excl {
					t.Fatalf("expected replayDrawer to be included in Scene.Bounds during replay: excl=%v err=%v", excl, err)
				}
				_, _ = h.Update(pressRuneKey('-'))
				zoomedOutReplay := h.view.Camera().Distance
				_, _ = h.Update(pressRuneKey('z'))
				if gotDist := h.view.Camera().Distance; gotDist >= zoomedOutReplay {
					t.Fatalf("expected 'z' during 'B3RC' replay to fit replay wireframe (zoomed %.2f -> %.2f)", zoomedOutReplay, gotDist)
				}
				_, _ = h.Update(pressRuneKey('v'))
				if excl, err := h.scene.NodeBoundsExcluded(ac.replayDrawer.Node()); err != nil || !excl {
					t.Fatalf("expected replayDrawer to be excluded from Scene.Bounds after exiting replay: excl=%v err=%v", excl, err)
				}
			}

			// At the default 88 columns, key feedback and rover events must appear on the status line without clipping.
			_, _ = h.Update(tea.WindowSizeMsg{Width: 88, Height: 24})
			if rc, isRover := ctrl.(*roverCtrl); isRover {
				rc.noteEvent("hazard WeldJoint snapped!")
				rc.statusCheck(t, h.View().Content, "hazard WeldJoint snapped!")
			}
			h.status = "dropped NewRockHull boulder #5"
			if view88 := h.View().Content; !strings.Contains(view88, "dropped NewRockHull boulder #5") {
				t.Fatalf("88-column status line clipped active key feedback: %q", view88)
			}
		})
	}
}

func (r *roverCtrl) statusCheck(t *testing.T, content, want string) {
	t.Helper()
	if !strings.Contains(content, want) {
		t.Fatalf("88-column rover status line clipped 5s event %q: %q", want, content)
	}
}

func TestHostModelSmallTerminalsAndSingleLineStatus(t *testing.T) {
	h, err := newHostModel(&playgroundCtrl{}, nt3d.Software, ntpicture.KittyMediumDirect, nil, 0)
	if err != nil {
		t.Fatalf("newHostModel: %v", err)
	}
	defer h.cleanup()

	rows := func() int { return strings.Count(h.View().Content, "\n") + 1 }

	// The view never emits more rows than the terminal has.
	for _, height := range []int{24, 6, 3, 2, 1, 0} {
		_, _ = h.Update(tea.WindowSizeMsg{Width: 80, Height: height})
		if got, want := rows(), max(1, height); got > want {
			t.Fatalf("height %d: View() emitted %d rows, want <= %d", height, got, want)
		}
	}
	_, _ = h.Update(tea.WindowSizeMsg{Width: 80, Height: 2})
	if content := h.View().Content; !strings.Contains(content, "running") || strings.Contains(content, "playground ·") {
		t.Fatalf("a 2-row terminal should keep the status line and drop the header, got %q", content)
	}

	// A multi-line status (e.g. a wrapped error) must not add rows.
	_, _ = h.Update(tea.WindowSizeMsg{Width: 200, Height: 12})
	base := rows()
	h.status = "first line\nsecond line\r\nthird\tline"
	if got := rows(); got != base {
		t.Fatalf("a multi-line status changed the row count from %d to %d", base, got)
	}
	if content := h.View().Content; !strings.Contains(content, "first line second line third line") {
		t.Fatalf("expected the status flattened to one line, got %q", content)
	}
}

func TestHostModelPauseSemantics(t *testing.T) {
	// A deliberate user pause survives a successful reset.
	h, err := newHostModel(&playgroundCtrl{}, nt3d.Software, ntpicture.KittyMediumDirect, nil, 0)
	if err != nil {
		t.Fatalf("newHostModel: %v", err)
	}
	defer h.cleanup()
	_, _ = h.Update(pressRuneKey('a'))
	if !h.paused || !strings.Contains(h.status, "paused") {
		t.Fatalf("'a' did not pause: paused=%v status=%q", h.paused, h.status)
	}
	_, _ = h.Update(pressRuneKey('x'))
	if !h.paused {
		t.Fatalf("a successful reset cleared a deliberate user pause")
	}
	if h.space == nil || h.space.Tick() != 0 {
		t.Fatalf("expected a fresh space after reset")
	}
	_, _ = h.Update(pressRuneKey('.'))
	if h.space.Tick() != 1 || !h.paused {
		t.Fatalf("'.' should single-step the paused, freshly reset scene: tick=%d paused=%v", h.space.Tick(), h.paused)
	}
	_, _ = h.Update(pressRuneKey('a'))
	if h.paused || h.status != "running" {
		t.Fatalf("'a' did not resume: paused=%v status=%q", h.paused, h.status)
	}

	// With no space (failed reset), 'a' must not claim the simulation is running.
	fh, err := newHostModel(&failOnSecondSetupCtrl{}, nt3d.Software, ntpicture.KittyMediumDirect, nil, 0)
	if err != nil {
		t.Fatalf("newHostModel(failOnSecondSetupCtrl): %v", err)
	}
	defer fh.cleanup()
	_, _ = fh.Update(pressRuneKey('x'))
	if fh.space != nil || !fh.paused {
		t.Fatalf("expected the failed reset to leave space=nil and paused=true")
	}
	_, _ = fh.Update(pressRuneKey('a'))
	if !fh.paused || !strings.Contains(fh.status, "unavailable") || strings.Contains(fh.status, "running") {
		t.Fatalf("'a' with no space: paused=%v status=%q, want still paused and reported unavailable", fh.paused, fh.status)
	}
	// The error-induced pause is cleared by the next successful reset.
	_, _ = fh.Update(pressRuneKey('x'))
	if fh.space == nil || fh.paused {
		t.Fatalf("expected subsequent successful reset to unpause after error pause, got space=%v paused=%v", fh.space, fh.paused)
	}

	// Single-stepping ('.') during a live error pause promotes it to a deliberate user pause,
	// so a subsequent 'x' reset keeps the simulation paused for inspection.
	fh.pauseOnError()
	if !fh.paused || !fh.errPaused {
		t.Fatalf("expected pauseOnError to set paused=true errPaused=true")
	}
	_, _ = fh.Update(pressRuneKey('.'))
	if !fh.paused || fh.errPaused {
		t.Fatalf("expected '.' on live error-paused host to promote to user pause (errPaused=false)")
	}
	_, _ = fh.Update(pressRuneKey('x')) // note: failOnSecondSetupCtrl only fails on call #2; call #4 succeeds!
	if fh.space == nil || !fh.paused {
		t.Fatalf("expected 'x' after '.' promotion to preserve user pause, got space=%v paused=%v", fh.space, fh.paused)
	}
}

type fakePadReader struct {
	state  ntgamepad.State
	closed bool
}

func (f *fakePadReader) Poll() ntgamepad.State {
	if f.closed {
		return ntgamepad.State{}
	}
	return f.state
}

func (f *fakePadReader) PollAll(dst []ntgamepad.State) []ntgamepad.State {
	dst = dst[:0]
	if !f.closed && f.state.Connected {
		dst = append(dst, f.state)
	}
	return dst
}

func (f *fakePadReader) Close() error {
	f.closed = true
	return nil
}

func TestHostGamepadControlsAcrossDemosAndReplay(t *testing.T) {
	// 1. Rover: passive idle safety, right-stick orbit, zoom/fit, debug toggle, analog drive,
	// release-to-park, face buttons, pause/step/reset, and safe mid-drive disconnect.
	rc := &roverCtrl{autopilot: true}
	rh, err := newHostModel(rc, nt3d.Software, ntpicture.KittyMediumDirect, nil, 0)
	if err != nil {
		t.Fatalf("newHostModel(rover): %v", err)
	}
	pad := &fakePadReader{}
	rh.pad = pad
	t0 := time.Now()
	rh.lastTick = t0

	tick := func(h *hostModel, step int) {
		t.Helper()
		_, _ = h.Update(tickMsg(t0.Add(time.Duration(step) * 34 * time.Millisecond)))
	}

	// Connected controller resting inside deadzone must NOT disengage default autopilot or overwrite keyboard input.
	pad.state = ntgamepad.State{Connected: true, Name: "Sony DualSense", LeftX: 0.05, LeftY: -0.04}
	tick(rh, 1)
	if !strings.Contains(rh.status, "DualSense") {
		t.Fatalf("expected connection notice in status, got %q", rh.status)
	}
	if !rc.autopilot {
		t.Fatalf("idle connected gamepad disengaged default rover autopilot")
	}

	// R3 fits the full scene; Right stick uses uninverted 3D look (-RightX, -RightY);
	// D-pad Down zooms out; R3 fits back; Select cycles 3D debug overlay.
	pad.state = ntgamepad.State{Connected: true, Buttons: ntgamepad.ButtonR3}
	tick(rh, 2)
	camBefore := rh.view.Camera()
	pad.state = ntgamepad.State{Connected: true, RightX: 0.8, RightY: 0.5, Buttons: ntgamepad.ButtonDPadDown | ntgamepad.ButtonSelect}
	tick(rh, 3)
	camAfter := rh.view.Camera()
	if camAfter.Azimuth >= camBefore.Azimuth || camAfter.Elevation >= camBefore.Elevation || camAfter.Distance <= camBefore.Distance {
		t.Fatalf("right stick uninverted 3D look / D-pad Down mismatch: %+v -> %+v", camBefore, camAfter)
	}
	if rh.debugMode != 1 {
		t.Fatalf("Select button did not cycle debugMode to 1, got %d", rh.debugMode)
	}
	pad.state = ntgamepad.State{Connected: true, Buttons: ntgamepad.ButtonR3}
	tick(rh, 4)
	if gotDist := rh.view.Camera().Distance; math.Abs(float64(gotDist-camBefore.Distance)) > 1e-3 {
		t.Fatalf("R3 did not restore fitted camera distance (got %.2f, want %.2f)", gotDist, camBefore.Distance)
	}

	// Screen-relative Left Stick aiming + R2/L2 triggers:
	// Place rover facing East (+X) at (-2, 0). At Rover's camera (Azimuth ≈ -48°), screen-up (+LeftY)
	// aims North-West (-X, +Y, rover's left -> steer > 0), while screen-down (-LeftY) aims South-East
	// (+X, -Y, rover's right -> steer < 0).
	if err := rc.teleportRoverPose(-2.0, 0, 0); err != nil {
		t.Fatalf("teleportRoverPose: %v", err)
	}
	rocksBefore := len(rc.rocks)
	pad.state = ntgamepad.State{Connected: true, LeftY: -0.8, RightTrigger: 0.75, Buttons: ntgamepad.ButtonWest}
	tick(rh, 5)
	if rc.autopilot || math.Abs(float64(rc.throttle-0.75)) > 1e-3 || rc.steer >= -0.05 {
		t.Fatalf("rover screen-down + R2 drive mismatch: autopilot=%v throttle=%.2f steer=%.2f", rc.autopilot, rc.throttle, rc.steer)
	}
	if len(rc.rocks) != rocksBefore+1 {
		t.Fatalf("West button did not drop boulder: rocks %d -> %d", rocksBefore, len(rc.rocks))
	}

	// Releasing sticks/triggers parks throttle & steering cleanly at zero.
	pad.state = ntgamepad.State{Connected: true}
	tick(rh, 6)
	if rc.throttle != 0 || rc.steer != 0 || rc.padDriving {
		t.Fatalf("releasing analog inputs did not park rover: throttle=%.2f steer=%.2f padDriving=%v", rc.throttle, rc.steer, rc.padDriving)
	}

	// Start re-engages autopilot; pure Left Stick (no R2) drives & steers toward screen-up;
	// L2 trigger reverses; unplugging mid-drive zeroes analog drive cleanly.
	pad.state = ntgamepad.State{Connected: true, Buttons: ntgamepad.ButtonStart}
	tick(rh, 7)
	if !rc.autopilot {
		t.Fatalf("Start button did not re-engage rover autopilot")
	}
	if err := rc.teleportRoverPose(-2.0, 0, 0); err != nil {
		t.Fatalf("teleportRoverPose: %v", err)
	}
	pad.state = ntgamepad.State{Connected: true, LeftY: 0.95}
	tick(rh, 8)
	if rc.autopilot || rc.throttle <= 0.45 || rc.steer <= 0.10 {
		t.Fatalf("screen-up LeftY without triggers did not drive & steer left: throttle=%.2f steer=%.2f", rc.throttle, rc.steer)
	}
	pad.state = ntgamepad.State{Connected: true, LeftTrigger: 0.80, LeftY: -0.6}
	tick(rh, 9)
	if rc.throttle >= -0.50 {
		t.Fatalf("L2 reverse trigger did not engage negative throttle: throttle=%.2f", rc.throttle)
	}
	pad.state = ntgamepad.State{Connected: false}
	tick(rh, 10)
	if rc.throttle != 0 || rc.steer != 0 || !strings.Contains(rh.status, "disconnected") {
		t.Fatalf("controller disconnect left rover driving: throttle=%.2f steer=%.2f status=%q", rc.throttle, rc.steer, rh.status)
	}

	// Diagonal DPadUp|DPadLeft zooms without triggering an accidental simulation reset;
	// L3 pauses, D-pad Right single-steps 1 tick, pure D-pad Left resets, and cleanup closes Reader.
	spaceBeforeZoom := rh.space
	pad.state = ntgamepad.State{Connected: true, Buttons: ntgamepad.ButtonDPadUp | ntgamepad.ButtonDPadLeft}
	tick(rh, 11)
	if rh.space != spaceBeforeZoom || spaceBeforeZoom.IsClosed() {
		t.Fatalf("diagonal DPadUp|DPadLeft accidentally reset Space while zooming")
	}
	pad.state = ntgamepad.State{Connected: true, Buttons: ntgamepad.ButtonL3}
	tick(rh, 12)
	if !rh.paused {
		t.Fatalf("L3 did not pause simulation")
	}
	tickBeforeStep := rh.space.Tick()
	pad.state = ntgamepad.State{Connected: true, Buttons: ntgamepad.ButtonDPadRight}
	tick(rh, 13)
	if rh.space.Tick() != tickBeforeStep+1 {
		t.Fatalf("D-pad Right did not single-step paused simulation: tick %d -> %d", tickBeforeStep, rh.space.Tick())
	}
	oldSpace := rh.space
	pad.state = ntgamepad.State{Connected: true, Buttons: ntgamepad.ButtonDPadLeft}
	tick(rh, 14)
	if !oldSpace.IsClosed() || rh.space == nil || rh.space.Tick() != 0 {
		t.Fatalf("D-pad Left did not reset Space")
	}
	rh.cleanup()
	if !pad.closed {
		t.Fatalf("cleanup did not close ntgamepad.Reader")
	}

	// 2. Harbor: screen-relative Left Stick helm & thrust, sea-state cycle, crate drop, and East all-stop.
	hc := &harborCtrl{autopilot: true}
	hh, err := newHostModel(hc, nt3d.Software, ntpicture.KittyMediumDirect, nil, 0)
	if err != nil {
		t.Fatalf("newHostModel(harbor): %v", err)
	}
	defer hh.cleanup()
	hpad := &fakePadReader{state: ntgamepad.State{Connected: true, LeftX: -0.6, LeftY: 0.7, Buttons: ntgamepad.ButtonNorth | ntgamepad.ButtonWest}}
	hh.pad = hpad
	hh.lastTick = t0
	cratesBefore := len(hc.crates)
	tick(hh, 1)
	if hc.autopilot || hc.throttle < 0.25 || math.Abs(float64(hc.rudder)) < 0.05 || hc.seaIdx != 1 || len(hc.crates) != cratesBefore+1 {
		t.Fatalf("harbor gamepad mismatch: autopilot=%v throttle=%.2f rudder=%.2f seaIdx=%d crates=%d",
			hc.autopilot, hc.throttle, hc.rudder, hc.seaIdx, len(hc.crates))
	}
	hpad.state = ntgamepad.State{Connected: true, LeftY: 0.7, Buttons: ntgamepad.ButtonEast}
	tick(hh, 2)
	if hc.throttle != 0 || hc.rudder != 0 {
		t.Fatalf("harbor East button did not stop helm: throttle=%.2f rudder=%.2f", hc.throttle, hc.rudder)
	}

	// 3. Arena: camera-relative 360° analog walk (verified across a 180° camera orbit!),
	// prop spawn, North 'B3RC' replay toggle, and L1/R1/trigger replay scrubbing.
	ac := &arenaCtrl{patrol: true}
	ah, err := newHostModel(ac, nt3d.Software, ntpicture.KittyMediumDirect, nil, 0)
	if err != nil {
		t.Fatalf("newHostModel(arena): %v", err)
	}
	defer ah.cleanup()
	_ = ac.mover.Teleport(nt3dmath.Vec3d{X: 0, Y: -3.2, Z: 0.1}, 0)
	apad := &fakePadReader{state: ntgamepad.State{Connected: true, LeftY: 1.0, Buttons: ntgamepad.ButtonSouth | ntgamepad.ButtonWest}}
	ah.pad = apad
	ah.lastTick = t0
	_, fwd1 := cameraPlanarBasis(ah.view.Camera())
	startPos := ac.mover.Position()
	propsBefore := len(ac.props)
	for i := 1; i <= 8; i++ {
		tick(ah, i)
		apad.state.Buttons = 0
	}
	midPos := ac.mover.Position()
	delta1 := midPos.Sub(startPos)
	if ac.patrol || delta1.X*fwd1.X+delta1.Y*fwd1.Y <= 0.25 || len(ac.props) != propsBefore+1 {
		t.Fatalf("arena camera-relative walk/spawn mismatch: patrol=%v delta1=%+v fwd1=%+v props=%d",
			ac.patrol, delta1, fwd1, len(ac.props))
	}
	// Orbit camera 180° and push LeftY = +1.0 again: world travel direction must flip with camera!
	_ = ah.view.SetCamera(ah.view.Camera().Orbit(180, 0))
	_, fwd2 := cameraPlanarBasis(ah.view.Camera())
	for i := 9; i <= 16; i++ {
		tick(ah, i)
	}
	endPos := ac.mover.Position()
	delta2 := endPos.Sub(midPos)
	if delta2.X*fwd2.X+delta2.Y*fwd2.Y <= 0.25 || delta1.X*delta2.X+delta1.Y*delta2.Y >= -0.05 {
		t.Fatalf("arena walk did not follow 180° camera orbit: delta1=%+v delta2=%+v fwd2=%+v", delta1, delta2, fwd2)
	}
	apad.state = ntgamepad.State{Connected: true, Buttons: ntgamepad.ButtonNorth}
	tick(ah, 17)
	if !ac.inReplay || ac.replayFrame != ac.replayTotal {
		t.Fatalf("North button did not enter 'B3RC' replay at end frame: inReplay=%v frame=%d/%d", ac.inReplay, ac.replayFrame, ac.replayTotal)
	}
	apad.state = ntgamepad.State{Connected: true, Buttons: ntgamepad.ButtonL1}
	tick(ah, 18)
	rewoundFrame := ac.replayFrame
	if rewoundFrame >= ac.replayTotal {
		t.Fatalf("L1 did not scrub replay backward: frame=%d total=%d", rewoundFrame, ac.replayTotal)
	}
	apad.state = ntgamepad.State{Connected: true, RightTrigger: 0.8}
	tick(ah, 19)
	if ac.replayFrame <= rewoundFrame {
		t.Fatalf("R2 trigger did not scrub replay forward: %d -> %d", rewoundFrame, ac.replayFrame)
	}
	apad.state = ntgamepad.State{Connected: true, Buttons: ntgamepad.ButtonNorth}
	tick(ah, 20)
	if ac.inReplay {
		t.Fatalf("second North press did not exit 'B3RC' replay")
	}

	// 4. Playground: rain burst, hull drop, gravity cycle, and shockwave via gamepad buttons.
	pc := &playgroundCtrl{}
	ph, err := newHostModel(pc, nt3d.Software, ntpicture.KittyMediumDirect, nil, 0)
	if err != nil {
		t.Fatalf("newHostModel(playground): %v", err)
	}
	defer ph.cleanup()
	ppad := &fakePadReader{state: ntgamepad.State{
		Connected: true,
		Buttons:   ntgamepad.ButtonWest | ntgamepad.ButtonEast | ntgamepad.ButtonNorth | ntgamepad.ButtonSouth,
	}}
	ph.pad = ppad
	ph.lastTick = t0
	itemsBefore := len(pc.items)
	tick(ph, 1)
	if len(pc.items) != itemsBefore+9 || pc.gravIdx != 1 || pc.blastReady == 0 {
		t.Fatalf("playground gamepad buttons mismatch: items %d -> %d, gravIdx=%d, blastReady=%d",
			itemsBefore, len(pc.items), pc.gravIdx, pc.blastReady)
	}
}

func TestHostBubblehelpActionSnapshotFitsBoobaLimit(t *testing.T) {
	for _, ctrl := range []sceneController{
		&harborCtrl{},
		&playgroundCtrl{},
		&roverCtrl{},
		&arenaCtrl{},
	} {
		t.Run(ctrl.name(), func(t *testing.T) {
			km := hostKeyMap{scene: ctrl.actionKeys()}
			snap, diags, err := bubblehelp.Snapshot(km, "ntbox3d-"+ctrl.name(), ctrl.name(), 1, hostActionAdapterOptions())
			if err != nil {
				t.Fatalf("bubblehelp.Snapshot(%s) exceeded Booba OSC 7501 limit or failed: %v", ctrl.name(), err)
			}
			if len(diags) != 0 {
				t.Fatalf("bubblehelp.Snapshot(%s) reported unsupported key diagnostics: %+v", ctrl.name(), diags)
			}
			msg, err := boobaactions.EncodeProgramStatus(snap, boobaactions.ProgramStatus{Summary: ctrl.name()})
			if err != nil {
				t.Fatalf("EncodeProgramStatus(%s): %v", ctrl.name(), err)
			}
			if len(snap.Short) == 0 || len(snap.Full) == 0 || len(msg) == 0 {
				t.Fatalf("expected non-empty Short/Full actions for %s: short=%d full=%d", ctrl.name(), len(snap.Short), len(snap.Full))
			}
		})
	}
}
