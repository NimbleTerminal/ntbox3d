package demo

import (
	"testing"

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
	exerciseController(t, &roverCtrl{autopilot: true, throttle: 0.82}, []string{"b", "n", "w", "j", "k", " "})
}

func TestArenaDemoAndB3RCReplay(t *testing.T) {
	ctrl := &arenaCtrl{patrol: true}
	// Exercise live play + 'B3RC' replay toggle ('v'), scrubbing ('[', ']'), and returning to live ('v').
	exerciseController(t, ctrl, []string{"c", " ", "e", "v", "[", "]", "v", "w", "m"})
}
