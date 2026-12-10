package demo

import (
	"fmt"
	"image/color"
	"image/png"
	"os"
	"runtime"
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
	maxCatchUp = 4
	snapshotW  = 960
	snapshotH  = 640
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

	paused      bool
	fog         bool
	closed      bool
	debugMode   int
	debugDrawer *ntbox3d.DebugDrawer
	duration    time.Duration
	lastTick    time.Time
	accum       float64
	status      string
}

func (h *hostModel) applyDebugMode() error {
	if h.debugDrawer == nil {
		return nil
	}
	if h.debugMode == 0 {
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
	if err := h.ctrl.afterFrame(h.scene, h.space); err != nil {
		return err
	}
	if h.debugDrawer != nil && h.debugMode > 0 && h.space != nil && !h.space.IsClosed() {
		return h.debugDrawer.Update(h.space)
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
	sp, err := h.ctrl.setup(h.scene)
	if err != nil {
		return err
	}
	h.space = sp
	h.accum = 0
	dd, err := ntbox3d.NewDebugDrawer(h.scene, "ntbox3d-host-debug", ntbox3d.DefaultDebugOptions())
	if err != nil {
		return err
	}
	h.debugDrawer = dd
	if err := h.applyDebugMode(); err != nil {
		return err
	}
	return h.syncAfterFrame()
}

func (h *hostModel) stepOnce() error {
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
		elapsed := now.Sub(h.lastTick).Seconds()
		h.lastTick = now
		if h.paused {
			return h, frameTick()
		}
		if rc, ok := h.ctrl.(interface{ replayActive() bool }); ok && rc.replayActive() {
			return h, frameTick()
		}
		if h.view.Busy() {
			return h, frameTick()
		}
		if elapsed > maxCatchUp*fixedDT {
			elapsed = maxCatchUp * fixedDT
		}
		h.accum += elapsed
		steps := 0
		for h.accum >= fixedDT && steps < maxCatchUp {
			if err := h.stepOnce(); err != nil {
				h.status = err.Error()
				h.paused = true
				return h, frameTick()
			}
			h.accum -= fixedDT
			steps++
		}
		alpha := float32(h.accum / fixedDT)
		if alpha > 0 && alpha < 1 {
			_ = h.space.InterpolateScene(alpha)
		}
		if err := h.syncAfterFrame(); err != nil {
			h.status = err.Error()
		}
		return h, tea.Batch(h.view.Refresh(), frameTick())

	case quitMsg:
		h.closed = true
		return h, tea.Sequence(h.view.Dispose(), tea.Quit)

	case tea.WindowSizeMsg:
		h.cols = v.Width
		return h, h.view.SetSize(v.Width, max(1, v.Height-2))

	case nt3dwidget.RenderFailedMsg:
		h.status = "GPU unavailable · rendering in software"
		return h, nil

	case nt3dwidget.PickMsg:
		h.status = h.ctrl.handlePick(v, h.scene, h.space)
		return h, h.view.Refresh()

	case tea.KeyPressMsg:
		k := v.String()
		if handled, st, err := h.ctrl.handleKey(k, h.scene, h.space); handled {
			if err != nil {
				h.status = err.Error()
			} else if st != "" {
				h.status = st
			}
			_ = h.syncAfterFrame()
			return h, h.view.Refresh()
		}

		switch k {
		case "q", "ctrl+c":
			h.closed = true
			return h, tea.Sequence(h.view.Dispose(), tea.Quit)
		case "o":
			h.debugMode = (h.debugMode + 1) % 3
			if err := h.applyDebugMode(); err != nil {
				h.status = err.Error()
			} else {
				switch h.debugMode {
				case 0:
					h.status = "3D debug overlay: off"
				case 1:
					h.status = fmt.Sprintf("3D debug overlay: joints & contacts (%d segs)", h.debugDrawer.SegmentCount())
				case 2:
					h.status = fmt.Sprintf("3D debug overlay: shapes, AABBs & joints (%d segs)", h.debugDrawer.SegmentCount())
				}
			}
			return h, h.view.Refresh()
		case "a":
			h.paused = !h.paused
			h.lastTick = time.Now()
			if h.paused {
				h.status = "paused · press . to step 1/60s"
			} else {
				h.status = "running"
			}
			return h, h.view.Refresh()
		case ".":
			h.paused = true
			if err := h.stepOnce(); err != nil {
				h.status = err.Error()
			} else {
				_ = h.syncAfterFrame()
				h.status = fmt.Sprintf("stepped tick #%d (t=%.2fs)", h.space.Tick(), h.space.Time())
			}
			return h, h.view.Refresh()
		case "x":
			if err := h.resetSimulation(); err != nil {
				h.status = err.Error()
			} else {
				h.status = "simulation reset"
			}
			return h, h.view.Refresh()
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
	}

	_, cmd := h.view.Update(msg)
	return h, cmd
}

func (h *hostModel) renderingStats() string {
	ms := min(999.9, float64(h.view.RenderTime().Microseconds())/1000)
	s := fmt.Sprintf("%s · %3.0f fps · %5.1f ms", h.view.RenderMode(), min(999, h.view.FrameRate()), ms)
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
	line1 := clampLine(h.ctrl.headerLine(), h.cols)
	line2 := fmt.Sprintf("%s · %s · %s", h.renderingStats(), state, h.ctrl.telemetry(h.space))
	if status != "" {
		line2 += " · " + status
	}
	line2 = clampLine(line2, h.cols)
	v.Content = h.zones.Scan(line1 + "\n" + v.Content + "\n" + line2)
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
)

func (k hostKeyMap) ShortHelp() []key.Binding {
	out := make([]key.Binding, 0, len(k.scene)+len(backendControlKeys)+3)
	out = append(out, k.scene...)
	out = append(out, bindKey("o", "o", "debug"), bindKey("a", "a", "pause"), bindKey("x", "x", "reset"))
	out = append(out, backendControlKeys...)
	return out
}

func (k hostKeyMap) FullHelp() [][]key.Binding {
	return [][]key.Binding{k.scene, simControlKeys, backendControlKeys}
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

	scene := nt3d.NewScene()
	sp, err := ctrl.setup(scene)
	if err != nil {
		return err
	}
	defer func() {
		if sp != nil {
			_ = sp.Close()
		}
		ctrl.close()
	}()
	if err := ctrl.afterFrame(scene, sp); err != nil {
		return err
	}
	dd, err := ntbox3d.NewDebugDrawer(scene, "ntbox3d-host-debug", ntbox3d.DefaultDebugOptions())
	if err != nil {
		return err
	}
	_ = dd.SetEnabled(false)

	zones := zone.New()
	defer zones.Close()

	kittySession := ntpicture.NewTerminalSession(ntpicture.TerminalOptions{})
	defer kittySession.Close()

	h := &hostModel{
		ctrl:         ctrl,
		scene:        scene,
		space:        sp,
		debugDrawer:  dd,
		zones:        zones,
		kittySession: kittySession,
		cols:         88,
		duration:     *duration,
		fog:          true,
		status:       "drag orbit · wheel zoom · click to pick",
	}

	opts := []nt3dwidget.Option{
		nt3dwidget.WithTerminalSession(kittySession),
		nt3dwidget.WithCamera(ctrl.defaultCamera()),
		nt3dwidget.WithRenderMode(renderMode),
		nt3dwidget.WithKittyMedium(transport),
		nt3dwidget.WithZoneManager(zones),
		nt3dwidget.WithFrameDecorator(h.decorate),
	}
	if renderer != nil {
		opts = append(opts, nt3dwidget.WithRenderer(renderer))
	}
	h.view = nt3dwidget.New(scene, 88, 24, opts...)
	defer h.view.Close()

	if *snapshot != "" {
		for range ctrl.prewarmSteps() {
			if err := h.stepOnce(); err != nil {
				return err
			}
		}
		if err := ctrl.afterFrame(scene, h.space); err != nil {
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
