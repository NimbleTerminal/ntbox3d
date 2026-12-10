module nimbleterminal.dev/ntbox3d/examples/demos

go 1.26.8

require (
	charm.land/bubbles/v2 v2.2.2
	charm.land/bubbletea/v2 v2.2.0
	github.com/lrstanley/bubblezone/v2 v2.0.1
	github.com/spf13/pflag v1.1.0
	nimbleterminal.dev/booba v0.13.1
	nimbleterminal.dev/box3d-go v0.0.0-20261210171422-bea2c87610e5
	nimbleterminal.dev/nt3d v0.14.0
	nimbleterminal.dev/ntbox3d v0.0.0
	nimbleterminal.dev/ntpicture v0.2.0
)

require (
	charm.land/lipgloss/v2 v2.1.1 // indirect
	github.com/charmbracelet/colorprofile v0.4.3 // indirect
	github.com/charmbracelet/ultraviolet v0.0.0-20261204153200-39a299002c94 // indirect
	github.com/charmbracelet/x/ansi v0.12.0 // indirect
	github.com/charmbracelet/x/term v0.2.2 // indirect
	github.com/charmbracelet/x/termios v0.1.1 // indirect
	github.com/charmbracelet/x/windows v0.2.2 // indirect
	github.com/clipperhouse/displaywidth v0.11.0 // indirect
	github.com/clipperhouse/uax29/v2 v2.7.0 // indirect
	github.com/go-webgpu/goffi v0.6.8 // indirect
	github.com/go-webgpu/webgpu v0.5.5 // indirect
	github.com/gogpu/gpucontext v0.32.1 // indirect
	github.com/gogpu/gputypes v0.9.2 // indirect
	github.com/gogpu/naga v0.22.8 // indirect
	github.com/gogpu/wgpu v0.35.6 // indirect
	github.com/lucasb-eyer/go-colorful v1.4.1 // indirect
	github.com/mattn/go-runewidth v0.0.31 // indirect
	github.com/muesli/cancelreader v0.2.2 // indirect
	github.com/rivo/uniseg v0.4.8-0.20261110175422-3a370411ca06 // indirect
	github.com/xo/terminfo v1.3.1 // indirect
	golang.org/x/image v0.48.0 // indirect
	golang.org/x/sync v0.25.0 // indirect
	golang.org/x/sys v0.50.0 // indirect
	nimbleterminal.dev/ntcanvas v0.2.0 // indirect
	nimbleterminal.dev/ntgpuimage v0.6.1-0.20261130053512-9a9455b2ce00 // indirect
)

replace (
	charm.land/bubbletea/v2 => github.com/neomantra/bubbletea/v2 v2.0.0-20261126145951-23be5791808c
	github.com/gogpu/wgpu => github.com/neomantra/wgpu v0.0.0-20261206181207-937fde3eb090
	nimbleterminal.dev/box3d-go => ../../../box3d-go
	nimbleterminal.dev/nt3d => ../../../nt3d
	nimbleterminal.dev/ntbox3d => ../..
)

tool nimbleterminal.dev/booba/cmd/booba-assets
