package demo

import (
	"fmt"
	"image/color"
	"image/png"
	"os"
	"runtime"
	"strings"
	"time"

	"charm.land/bubbles/v2/key"
	tea "charm.land/bubbletea/v2"
	zone "github.com/lrstanley/bubblezone/v2"
	flag "github.com/spf13/pflag"
	booba "nimbleterminal.dev/booba"
	"nimbleterminal.dev/booba/actions/bubblehelp"
	"nimbleterminal.dev/nt3d"
	nt3dwidget "nimbleterminal.dev/nt3d/widget"
	"nimbleterminal.dev/ntbox3d"
	"nimbleterminal.dev/ntpicture"
)

const (
	fixedDT    = 1.0 / 60.0
	maxCatchUp = 6
	snapshotW  = 960
	snapshotH  = 640

	// blastCooldownTicks is the minimum spacing of the arena and playground shockwaves (0.5 s).
	blastCooldownTicks = 30
)

type sceneController interface {
	name() string
	defaultCamera() nt3d.Camera
	background() color.RGBA
	prewarmSteps() int
	setup(scene *nt3d.Scene) (*ntbox3d.Space, error)
	beforeStep(space *ntbox3d.Space) error
	afterFrame(scene *nt3d.Scene, space *ntbox3d.Space) error
	handleKey(k string, scene *nt3d.Scene, space *ntbox3d.Space) (handled bool, status string, err error)
	handlePick(msg nt3dwidget.PickMsg, scene *nt3d.Scene, space *ntbox3d.Space) string
	headerLine() string
	telemetry(space *ntbox3d.Space) string
	actionKeys() []key.Binding
	close()
}

type tickMsg time.Time
type quitMsg struct{}

func frameTick() tea.Cmd {
	return tea.Tick(time.Second/30, func(t time.Time) tea.Msg { return tickMsg(t) })
}

type hostModel struct {
	ctrl         sceneController
	scene        *nt3d.Scene
	space        *ntbox3d.Space
	view         *nt3dwidget.Model
	zones        *zone.Manager
	kittySession *ntpicture.TerminalSession
	cols         int
	rows         int

	paused      bool
	errPaused   bool // paused was set by a failed step or reset, not by the user
	fog         bool
	closed      bool
	debugMode   int
	debugDrawer *ntbox3d.DebugDrawer
	duration    time.Duration
	lastTick    time.Time
	accum       float64
	status      string
	busyFn      func() bool
}

func (h *hostModel) isViewBusy() bool {
	if h.busyFn != nil {
		return h.busyFn()
	}
	return h.view != nil && h.view.Busy()
}

func (h *hostModel) isReplayActive() bool {
	if h == nil || h.ctrl == nil {
		return false
	}
	rc, ok := h.ctrl.(interface{ replayActive() bool })
	return ok && rc.replayActive()
}

func (h *hostModel) cleanup() {
	if h == nil {
		return
	}
	if h.view != nil {
		_ = h.view.Close()
		h.view = nil
	}
	if h.space != nil {
		_ = h.space.Close()
		h.space = nil
	}
	if h.ctrl != nil {
		h.ctrl.close()
	}
	if h.kittySession != nil {
		h.kittySession.Close()
		h.kittySession = nil
	}
	if h.zones != nil {
		h.zones.Close()
		h.zones = nil
	}
}

func (h *hostModel) applyDebugMode() error {
	if h.debugDrawer == nil {
		return nil
	}
	if h.debugMode == 0 || h.isReplayActive() {
		return h.debugDrawer.SetEnabled(false)
	}
	opts := ntbox3d.DefaultDebugOptions()
	if h.debugMode == 2 {
		opts.DrawShapes = true
		opts.DrawAABBs = true
	}
	h.debugDrawer.SetOptions(opts)
	if err := h.debugDrawer.SetEnabled(true); err != nil {
		return err
	}
	if h.space != nil && !h.space.IsClosed() {
		return h.debugDrawer.Update(h.space)
	}
	return nil
}

func (h *hostModel) syncAfterFrame() error {
	if h.space == nil || h.space.IsClosed() {
		return nil
	}
	if err := h.ctrl.afterFrame(h.scene, h.space); err != nil {
		return err
	}
	if h.debugDrawer != nil {
		if h.isReplayActive() || h.debugMode == 0 {
			_ = h.debugDrawer.SetEnabled(false)
		} else {
			_ = h.debugDrawer.SetEnabled(true)
			return h.debugDrawer.Update(h.space)
		}
	}
	return nil
}

func (h *hostModel) resetSimulation() error {
	if h.space != nil {
		_ = h.space.Close()
		h.space = nil
	}
	h.ctrl.close()
	h.scene.Clear()
	h.debugDrawer = nil
	h.accum = 0
	h.lastTick = time.Now()
	sp, err := h.ctrl.setup(h.scene)
	if err != nil {
		h.pauseOnError()
		return err
	}
	h.space = sp
	dd, err := ntbox3d.NewDebugDrawer(h.scene, "ntbox3d-host-debug", ntbox3d.DefaultDebugOptions())
	if err != nil {
		h.pauseOnError()
		return err
	}
	h.debugDrawer = dd
	if err := h.applyDebugMode(); err != nil {
		return err
	}
	if err := h.syncAfterFrame(); err != nil {
		return err
	}
	// A successful reset clears a pause that an error forced, but leaves a deliberate user
	// pause (a / .) in place so the fresh scene can be inspected or single-stepped.
	if h.errPaused {
		h.paused = false
		h.errPaused = false
	}
	return nil
}

// pauseOnError pauses the simulation after a failed step or reset. A pause the user already
// asked for stays a user pause.
func (h *hostModel) pauseOnError() {
	if !h.paused {
		h.paused = true
		h.errPaused = true
	}
}

func (h *hostModel) stepOnce() error {
	if h.space == nil || h.space.IsClosed() {
		return ntbox3d.ErrClosed
	}
	if err := h.ctrl.beforeStep(h.space); err != nil {
		return err
	}
	return h.space.Step()
}

func (h *hostModel) decorate(f *nt3d.Frame) {
	f.Background = h.ctrl.background()
	if h.fog {
		r := float32(h.view.Camera().Distance)
		f.Fog = nt3d.Fog{Near: r * 0.85, Far: r * 1.95}
	}
}

func (h *hostModel) Init() tea.Cmd {
	h.lastTick = time.Now()
	cmd := tea.Batch(h.view.Init(), frameTick())
	if h.duration > 0 {
		return tea.Batch(cmd, tea.Tick(h.duration, func(time.Time) tea.Msg { return quitMsg{} }))
	}
	return cmd
}

func (h *hostModel) Update(msg tea.Msg) (tea.Model, tea.Cmd) {
	switch v := msg.(type) {
	case tickMsg:
		if h.closed {
			return h, nil
		}
		now := time.Time(v)
		if h.paused || h.isReplayActive() || h.space == nil || h.space.IsClosed() {
			h.lastTick = now
			return h, frameTick()
		}
		if h.isViewBusy() {
			// Preserve lastTick while a render frame is still in flight so simulation
			// time catches up on the next tick instead of slowing down with render FPS.
			return h, frameTick()
		}
		if h.lastTick.IsZero() {
			h.lastTick = now
		}
		elapsed := now.Sub(h.lastTick).Seconds()
		if elapsed < 0 {
			elapsed = 0
		}
		h.lastTick = now
		if elapsed > maxCatchUp*fixedDT {
			elapsed = maxCatchUp * fixedDT
		}
		h.accum += elapsed
		steps := 0
		for h.accum >= fixedDT && steps < maxCatchUp {
			if err := h.stepOnce(); err != nil {
				h.status = err.Error()
				h.pauseOnError()
				return h, frameTick()
			}
			h.accum -= fixedDT
			steps++
		}
		alpha := float32(h.accum / fixedDT)
		if alpha > 0 && alpha < 1 {
			_ = h.space.InterpolateScene(alpha)
			if ic, ok := h.ctrl.(interface{ interpolate(float32) }); ok {
				ic.interpolate(alpha)
			}
		}
		if err := h.syncAfterFrame(); err != nil {
			h.status = err.Error()
		}
		var refreshCmd tea.Cmd
		if h.view != nil {
			refreshCmd = h.view.Refresh()
		}
		return h, tea.Batch(refreshCmd, frameTick())

	case quitMsg:
		h.closed = true
		return h, tea.Sequence(h.view.Dispose(), tea.Quit)

	case tea.WindowSizeMsg:
		h.cols = max(1, v.Width)
		h.rows = max(1, v.Height)
		if h.view == nil {
			return h, nil
		}
		return h, h.view.SetSize(h.cols, h.viewRows())

	case nt3dwidget.RenderFailedMsg:
		h.status = "GPU unavailable · rendering in software"
		if h.view != nil && h.view.RenderMode() == nt3d.WebGPU {
			return h, h.view.SetRenderMode(nt3d.Software)
		}
		return h, nil

	case nt3dwidget.PickMsg:
		if h.space == nil || h.space.IsClosed() {
			return h, nil
		}
		h.status = h.ctrl.handlePick(v, h.scene, h.space)
		if h.view == nil {
			return h, nil
		}
		return h, h.view.Refresh()

	case tea.KeyPressMsg:
		k := v.String()
		var refreshCmd tea.Cmd
		if h.view != nil {
			refreshCmd = h.view.Refresh()
		}
		if h.space != nil && !h.space.IsClosed() {
			if handled, st, err := h.ctrl.handleKey(k, h.scene, h.space); handled {
				if err != nil {
					h.status = err.Error()
				} else if st != "" {
					h.status = st
				}
				_ = h.syncAfterFrame()
				if h.view != nil {
					refreshCmd = h.view.Refresh()
				}
				return h, refreshCmd
			}
		}

		switch k {
		case "q", "ctrl+c":
			h.closed = true
			if h.view == nil {
				return h, tea.Quit
			}
			return h, tea.Sequence(h.view.Dispose(), tea.Quit)
		case "o":
			if h.isReplayActive() {
				return h, refreshCmd
			}
			h.debugMode = (h.debugMode + 1) % 3
			if err := h.applyDebugMode(); err != nil {
				h.status = err.Error()
			} else if h.debugDrawer != nil {
				switch h.debugMode {
				case 0:
					h.status = "3D debug overlay: off"
				case 1:
					h.status = fmt.Sprintf("3D debug overlay: joints & contacts (%d segs)", h.debugDrawer.SegmentCount())
				case 2:
					h.status = fmt.Sprintf("3D debug overlay: shapes, AABBs & joints (%d segs)", h.debugDrawer.SegmentCount())
				}
			}
			if h.view != nil {
				refreshCmd = h.view.Refresh()
			}
			return h, refreshCmd
		case "a":
			if h.isReplayActive() {
				return h, refreshCmd
			}
			if h.space == nil || h.space.IsClosed() {
				h.status = "simulation unavailable · press x to reset"
				return h, refreshCmd
			}
			h.paused = !h.paused
			h.errPaused = false
			h.lastTick = time.Now()
			if h.paused {
				h.status = "paused · press . to step 1/60s"
			} else {
				h.status = "running"
			}
			return h, refreshCmd
		case ".":
			if h.isReplayActive() {
				return h, refreshCmd
			}
			if h.space == nil || h.space.IsClosed() {
				h.status = "simulation unavailable · press x to reset"
				return h, refreshCmd
			}
			// Single-stepping a live simulation makes any pause (including an error pause) a
			// deliberate user pause so a subsequent 'x' reset stays paused for inspection.
			h.paused = true
			h.errPaused = false
			if err := h.stepOnce(); err != nil {
				h.status = err.Error()
			} else {
				_ = h.syncAfterFrame()
				h.status = fmt.Sprintf("stepped tick #%d (t=%.2fs)", h.space.Tick(), h.space.Time())
			}
			if h.view != nil {
				refreshCmd = h.view.Refresh()
			}
			return h, refreshCmd
		case "x":
			if err := h.resetSimulation(); err != nil {
				h.status = err.Error()
			} else {
				h.status = "simulation reset"
			}
			if h.view != nil {
				refreshCmd = h.view.Refresh()
			}
			return h, refreshCmd
		case "d":
			h.fog = !h.fog
			return h, h.view.Refresh()
		case "1":
			return h, h.view.SetRenderMode(nt3d.WebGPU)
		case "2":
			return h, h.view.SetRenderMode(nt3d.Software)
		case "3":
			return h, h.view.SetRenderMode(nt3d.Wireframe)
		}

		// Only the camera keys reach the widget, translated to its default bindings.
		camMsg, ok := cameraKeyMsg(v)
		if !ok {
			return h, nil
		}
		if v.String() == "z" && !h.isReplayActive() && h.debugDrawer != nil && h.debugDrawer.Enabled() {
			// Fit camera to the visible 3D scene rather than fat AABBs or invisible containment wireframes.
			_ = h.scene.SetVisible(h.debugDrawer.Node(), false)
			_, cmd := h.view.Update(camMsg)
			_ = h.scene.SetVisible(h.debugDrawer.Node(), true)
			return h, cmd
		}
		msg = camMsg
	}

	_, cmd := h.view.Update(msg)
	return h, cmd
}

// cameraKeyMsg maps a key press to the one the nt3d widget's default bindings expect, or
// reports false for keys the widget must not see.
//
// The widget binds h/j/k/l (orbit), c (fit), o (projection) and g (glyph toggle) as well as the
// arrows, +/- and r. The demos use most of those letters themselves — j/k/l steer, h and c spawn
// bodies, g cycles gravity, o is the debug overlay — and whether a controller claims a letter
// can depend on its mode (the arena releases its keys during replay), so letting the rest
// through would make half of each cluster drive the demo and the other half the camera. The
// widget offers only an all-or-nothing switch for its bindings (WithDefaultKeyBindings), so
// the host filters instead: arrows orbit, +/- zoom and r auto-rotates as in the widget, while
// fit, projection and glyph toggle move to z, i and t, letters no demo uses.
func cameraKeyMsg(msg tea.KeyPressMsg) (tea.KeyPressMsg, bool) {
	switch msg.String() {
	case "left", "right", "up", "down", "+", "=", "-", "_", "r":
		return msg, true
	case "z":
		return tea.KeyPressMsg{Code: 'c', Text: "c"}, true
	case "i":
		return tea.KeyPressMsg{Code: 'o', Text: "o"}, true
	case "t":
		return tea.KeyPressMsg{Code: 'g', Text: "g"}, true
	}
	return tea.KeyPressMsg{}, false
}

// viewRows is the height left for the 3D view: the header line, then the status line, is
// dropped when the terminal is too short to show it around at least one view row.
func (h *hostModel) viewRows() int {
	if h.rows >= 3 {
		return h.rows - 2
	}
	return 1
}

// singleLine flattens s to one terminal row.
func singleLine(s string) string {
	if !strings.ContainsAny(s, "\r\n\t") {
		return s
	}
	return strings.Join(strings.Fields(s), " ")
}

func (h *hostModel) renderingStats() string {
	ms := min(999.9, float64(h.view.RenderTime().Microseconds())/1000)
	s := fmt.Sprintf("%s %.0ffps %.1fms", h.view.RenderMode(), min(999, h.view.FrameRate()), ms)
	if h.fog {
		s += " · fog"
	}
	return s
}

func clampLine(s string, maxRunes int) string {
	if maxRunes <= 0 {
		return s
	}
	r := []rune(s)
	if len(r) <= maxRunes {
		return s
	}
	if maxRunes <= 1 {
		return string(r[:maxRunes])
	}
	return string(r[:maxRunes-1]) + "…"
}

func (h *hostModel) View() tea.View {
	v := h.view.View()
	status := h.status
	if h.view.Err() != nil {
		status = h.view.Err().Error()
	}
	state := "running"
	if h.paused {
		state = "paused"
	}
	telem := "unavailable"
	if h.space != nil && !h.space.IsClosed() {
		telem = h.ctrl.telemetry(h.space)
	}
	line1 := clampLine(singleLine(h.ctrl.headerLine()), h.cols)
	var line2 string
	switch {
	case status == "":
		line2 = fmt.Sprintf("%s · %s · %s", h.renderingStats(), state, telem)
	case telem == "unavailable":
		line2 = fmt.Sprintf("%s · %s · %s · %s", h.renderingStats(), state, telem, status)
	default:
		// Surface active key/error feedback ahead of telemetry so 88-column terminals never clip it.
		line2 = fmt.Sprintf("%s · %s · %s · %s", h.renderingStats(), state, status, telem)
	}
	line2 = clampLine(singleLine(line2), h.cols)
	// Never emit more rows than the terminal has: a 2-row terminal keeps the status line, a
	// 1-row terminal only the view.
	content := v.Content
	switch {
	case h.rows >= 3:
		content = line1 + "\n" + content + "\n" + line2
	case h.rows == 2:
		content = content + "\n" + line2
	}
	v.Content = h.zones.Scan(content)
	v.AltScreen = true
	return v
}

type hostKeyMap struct {
	scene []key.Binding
}

func bindKey(k, label, desc string) key.Binding {
	return key.NewBinding(key.WithKeys(k), key.WithHelp(label, desc))
}

var (
	simControlKeys = []key.Binding{
		bindKey("o", "o", "debug"),
		bindKey("a", "a", "pause"),
		bindKey(".", ".", "step"),
		bindKey("x", "x", "reset"),
		bindKey("d", "d", "fog"),
	}
	backendControlKeys = []key.Binding{
		bindKey("1", "1", "GPU"),
		bindKey("2", "2", "software"),
		bindKey("3", "3", "wireframe"),
	}
	// cameraControlKeys documents cameraKeyMsg.
	cameraControlKeys = []key.Binding{
		key.NewBinding(key.WithKeys("left", "right", "up", "down"), key.WithHelp("←↑↓→", "orbit")),
		key.NewBinding(key.WithKeys("+", "=", "-", "_"), key.WithHelp("+/-", "zoom")),
		bindKey("z", "z", "fit"),
		bindKey("r", "r", "auto-rotate"),
		bindKey("i", "i", "projection"),
		bindKey("t", "t", "glyphs"),
	}
)

func (k hostKeyMap) ShortHelp() []key.Binding {
	out := make([]key.Binding, 0, len(k.scene)+len(backendControlKeys)+3)
	out = append(out, k.scene...)
	out = append(out, bindKey("o", "o", "debug"), bindKey("a", "a", "pause"), bindKey("x", "x", "reset"))
	out = append(out, backendControlKeys...)
	return out
}

func (k hostKeyMap) FullHelp() [][]key.Binding {
	return [][]key.Binding{k.scene, simControlKeys, cameraControlKeys, backendControlKeys}
}

func runDemo(ctrl sceneController) {
	if err := executeDemo(ctrl); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
	if runtime.GOOS == "js" {
		select {}
	}
}

func newHostModel(ctrl sceneController, renderMode nt3d.RenderMode, transport ntpicture.KittyMedium, renderer nt3d.Renderer, duration time.Duration) (*hostModel, error) {
	scene := nt3d.NewScene()
	sp, err := ctrl.setup(scene)
	if err != nil {
		return nil, err
	}

	zones := zone.New()
	kittySession := ntpicture.NewTerminalSession(ntpicture.TerminalOptions{})

	h := &hostModel{
		ctrl:         ctrl,
		scene:        scene,
		space:        sp,
		zones:        zones,
		kittySession: kittySession,
		cols:         88,
		rows:         26,
		duration:     duration,
		fog:          true,
		status:       "drag/arrows orbit · wheel or +/- zoom · click to pick",
	}

	if err := ctrl.afterFrame(scene, h.space); err != nil {
		h.cleanup()
		return nil, err
	}
	dd, err := ntbox3d.NewDebugDrawer(scene, "ntbox3d-host-debug", ntbox3d.DefaultDebugOptions())
	if err != nil {
		h.cleanup()
		return nil, err
	}
	_ = dd.SetEnabled(false)
	h.debugDrawer = dd

	opts := []nt3dwidget.Option{
		nt3dwidget.WithTerminalSession(kittySession),
		nt3dwidget.WithCamera(ctrl.defaultCamera()),
		nt3dwidget.WithRenderMode(renderMode),
		nt3dwidget.WithGPUFailure(nt3dwidget.FallBackOnGPUFailure),
		nt3dwidget.WithKittyMedium(transport),
		nt3dwidget.WithZoneManager(zones),
		nt3dwidget.WithFrameDecorator(h.decorate),
	}
	if renderer != nil {
		opts = append(opts, nt3dwidget.WithRenderer(renderer))
	}
	h.view = nt3dwidget.New(scene, 88, 24, opts...)
	return h, nil
}

func executeDemo(ctrl sceneController) error {
	mode := flag.String("render-mode", "gpu", "gpu, software, or wireframe")
	snapshot := flag.String("snapshot", "", "render a 960x640 PNG after prewarming physics and exit")
	duration := flag.Duration("duration", 0, "exit after a duration")
	medium := flag.String("medium", "auto", "auto, direct, or shm")
	flag.Parse()

	renderMode := nt3d.WebGPU
	switch *mode {
	case "gpu":
	case "software":
		renderMode = nt3d.Software
	case "wireframe":
		renderMode = nt3d.Wireframe
	default:
		return fmt.Errorf("invalid --render-mode %q", *mode)
	}

	transport := ntpicture.KittyMediumDirect
	switch *medium {
	case "auto":
		if runtime.GOOS == "js" {
			transport = ntpicture.KittyMediumSharedMemory
		}
	case "direct":
	case "shm":
		transport = ntpicture.KittyMediumSharedMemory
	default:
		return fmt.Errorf("invalid --medium %q", *medium)
	}

	var renderer nt3d.Renderer
	if renderMode == nt3d.WebGPU && runtime.GOOS != "js" {
		r := nt3d.NewGPURenderer()
		if _, err := nt3d.AdoptBindingLimit(r); err != nil {
			_ = r.Close()
		} else {
			renderer = r
		}
	}

	h, err := newHostModel(ctrl, renderMode, transport, renderer, *duration)
	if err != nil {
		if renderer != nil {
			_ = renderer.Close()
		}
		return err
	}
	defer h.cleanup()

	if *snapshot != "" {
		for range ctrl.prewarmSteps() {
			if err := h.stepOnce(); err != nil {
				return err
			}
		}
		if err := ctrl.afterFrame(h.scene, h.space); err != nil {
			return err
		}
		img, used, err := h.view.Snapshot(snapshotW, snapshotH)
		if err != nil {
			return err
		}
		f, err := os.Create(*snapshot)
		if err != nil {
			return err
		}
		encErr := png.Encode(f, img)
		closeErr := f.Close()
		if encErr != nil {
			return encErr
		}
		fmt.Printf("rendered %s with %s\n", *snapshot, used)
		return closeErr
	}

	if runtime.GOOS == "js" {
		km := hostKeyMap{scene: ctrl.actionKeys()}
		wrapped, _ := bubblehelp.NewModelWithFallback(h, func(tea.Model) bubblehelp.Description {
			return bubblehelp.Description{Context: ctrl.name(), Keys: km}
		}, bubblehelp.ModelOptions{Instance: "ntbox3d-" + ctrl.name()})
		return booba.Run(wrapped, tea.WithoutSignalHandler())
	}
	return booba.Run(h)
}
