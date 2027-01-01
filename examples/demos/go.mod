module nimbleterminal.dev/ntbox3d/examples/demos

go 1.27.0

require (
	charm.land/bubbles/v2 v2.2.2
	charm.land/bubbletea/v2 v2.4.2
	github.com/lrstanley/bubblezone/v2 v2.0.1
	github.com/spf13/pflag v1.1.0
	nimbleterminal.dev/booba v0.16.1
	nimbleterminal.dev/box3d-go v0.2.0
	nimbleterminal.dev/nt3d v0.17.0
	nimbleterminal.dev/ntbox3d v0.0.0
	nimbleterminal.dev/ntgamepad v0.4.0
	nimbleterminal.dev/ntpicture v0.4.0
)

require (
	charm.land/lipgloss/v2 v2.1.2 // indirect
	github.com/bits-and-blooms/bitset v1.30.3 // indirect
	github.com/charmbracelet/colorprofile v0.4.3 // indirect
	github.com/charmbracelet/ultraviolet v0.0.0-20261229074204-f495e02b24d4 // indirect
	github.com/charmbracelet/x/ansi v0.12.4 // indirect
	github.com/charmbracelet/x/term v0.2.2 // indirect
	github.com/charmbracelet/x/termios v0.1.1 // indirect
	github.com/charmbracelet/x/windows v0.2.2 // indirect
	github.com/clipperhouse/displaywidth v0.11.0 // indirect
	github.com/clipperhouse/uax29/v2 v2.7.0 // indirect
	github.com/go-webgpu/goffi v0.6.10 // indirect
	github.com/go-webgpu/webgpu v0.6.3 // indirect
	github.com/gogpu/gpucontext v0.32.3 // indirect
	github.com/gogpu/gputypes v0.9.3 // indirect
	github.com/gogpu/naga v0.22.12 // indirect
	github.com/gogpu/wgpu v0.35.15 // indirect
	github.com/lucasb-eyer/go-colorful v1.5.0 // indirect
	github.com/mattn/go-runewidth v0.0.34 // indirect
	github.com/muesli/cancelreader v0.2.2 // indirect
	github.com/rivo/uniseg v0.4.8-0.20261110175422-3a370411ca06 // indirect
	github.com/xo/terminfo v1.7.0 // indirect
	golang.org/x/image v0.49.0 // indirect
	golang.org/x/sync v0.25.0 // indirect
	golang.org/x/sys v0.51.0 // indirect
	nimbleterminal.dev/ntcanvas v0.4.0 // indirect
	nimbleterminal.dev/ntgpuimage v0.8.0 // indirect
)

replace (
	github.com/charmbracelet/ultraviolet => github.com/neomantra/ultraviolet v0.0.0-20261231014519-868b075fce4e
	github.com/gogpu/wgpu => github.com/neomantra/wgpu v0.0.0-20261231001708-26d2e1f81ad8
	nimbleterminal.dev/ntbox3d => ../..
)

tool nimbleterminal.dev/booba/cmd/booba-assets
