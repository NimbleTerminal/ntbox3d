package demo

import (
	"fmt"
	"math"
	"strings"
	"time"

	tea "charm.land/bubbletea/v2"
	box3d "nimbleterminal.dev/box3d-go"
	"nimbleterminal.dev/nt3d"
	nt3dmath "nimbleterminal.dev/nt3d/math"
	"nimbleterminal.dev/ntbox3d"
	"nimbleterminal.dev/ntgamepad"
)

const (
	gamepadTriggerDeadzone = 0.04
	gamepadOrbitYawRate    = 110.0 // deg/s at full right-stick X deflection
	gamepadOrbitPitchRate  = 80.0  // deg/s at full right-stick Y deflection
	gamepadZoomRate        = 0.45  // distance multiplier per second while holding D-pad Up/Down
	roverPadMaxSteer       = 0.65  // rad, screen-relative gamepad steering lock (within ±0.80 WheelJoint limit)
)

type gamepadController interface {
	handleGamepad(cur, prev ntgamepad.State, cam nt3d.Camera, scene *nt3d.Scene, space *ntbox3d.Space) (changed bool, status string, err error)
}

func (h *hostModel) cycleDebugOverlay() {
	h.debugMode = (h.debugMode + 1) % 3
	if err := h.applyDebugMode(); err != nil {
		h.status = err.Error()
		return
	}
	if h.debugDrawer == nil {
		return
	}
	switch h.debugMode {
	case 0:
		h.status = "3D debug overlay: off"
	case 1:
		h.status = fmt.Sprintf("3D debug overlay: joints & contacts (%d segs)", h.debugDrawer.SegmentCount())
	case 2:
		h.status = fmt.Sprintf("3D debug overlay: shapes, AABBs & joints (%d segs)", h.debugDrawer.SegmentCount())
	}
}

// cameraPlanarBasis returns unit horizontal world-XY vectors for screen-right and
// screen-forward (into the screen / away from the camera) so left-stick movement maps
// directly to on-screen directions regardless of camera azimuth or elevation.
func cameraPlanarBasis(cam nt3d.Camera) (rightXY, fwdXY nt3dmath.Vec3) {
	right, up, forward := cam.Basis()
	rx, ry := float64(right.X), float64(right.Y)
	if rl := math.Hypot(rx, ry); rl > 1e-5 {
		rightXY = nt3dmath.Vec3{X: float32(rx / rl), Y: float32(ry / rl)}
	} else {
		rightXY = nt3dmath.Vec3{X: 1}
	}
	fx, fy := float64(forward.X), float64(forward.Y)
	if fl := math.Hypot(fx, fy); fl > 1e-4 {
		fwdXY = nt3dmath.Vec3{X: float32(fx / fl), Y: float32(fy / fl)}
	} else if ul := math.Hypot(float64(up.X), float64(up.Y)); ul > 1e-4 {
		fwdXY = nt3dmath.Vec3{X: float32(float64(up.X) / ul), Y: float32(float64(up.Y) / ul)}
	} else {
		fwdXY = nt3dmath.Vec3{X: -rightXY.Y, Y: rightXY.X}
	}
	return rightXY, fwdXY
}

// stickWorldXY projects the left thumbstick onto the camera's horizontal ground plane,
// returning a unit world-XY direction and radial deflection magnitude in [0, 1].
func stickWorldXY(cur ntgamepad.State, cam nt3d.Camera) (dir nt3dmath.Vec3, mag float32) {
	rawMag := math.Hypot(cur.LeftX, cur.LeftY)
	if rawMag <= 1e-5 {
		return nt3dmath.Vec3{}, 0
	}
	rightXY, fwdXY := cameraPlanarBasis(cam)
	wx := float64(rightXY.X)*cur.LeftX + float64(fwdXY.X)*cur.LeftY
	wy := float64(rightXY.Y)*cur.LeftX + float64(fwdXY.Y)*cur.LeftY
	wl := math.Hypot(wx, wy)
	if wl <= 1e-5 {
		return nt3dmath.Vec3{}, 0
	}
	return nt3dmath.Vec3{X: float32(wx / wl), Y: float32(wy / wl)}, float32(min(1.0, rawMag))
}

func triggerAxis(cur ntgamepad.State) float32 {
	trig := cur.RightTrigger - cur.LeftTrigger
	if math.Abs(trig) <= gamepadTriggerDeadzone {
		return 0
	}
	return float32(max(-1.0, min(1.0, trig)))
}

// pollGamepad polls h.pad once per UI tick on the main Bubble Tea goroutine.
// When no controller is attached (or h.pad is nil in non-gamepad unit tests), it returns nil
// immediately without touching autopilot or keyboard state.
func (h *hostModel) pollGamepad(now time.Time) tea.Cmd {
	if h == nil || h.pad == nil {
		return nil
	}
	cur := h.pad.Poll().WithDeadzone(0)
	prev := h.prevPad
	h.prevPad = cur

	padDT := 1.0 / 30.0
	if !h.lastPadAt.IsZero() {
		if d := now.Sub(h.lastPadAt).Seconds(); d > 0 {
			padDT = min(0.1, d)
		}
	}
	h.lastPadAt = now

	if !cur.Connected && !prev.Connected {
		return nil
	}

	cam := h.ctrl.defaultCamera()
	if h.view != nil {
		cam = h.view.Camera()
	}

	var cmd tea.Cmd
	needRefresh := false

	if cur.Connected && !prev.Connected {
		label := strings.TrimSpace(cur.Name)
		if label == "" {
			label = fmt.Sprintf("slot %d", cur.Index+1)
		}
		h.status = "gamepad connected: " + label
	} else if !cur.Connected && prev.Connected {
		if gc, ok := h.ctrl.(gamepadController); ok && h.space != nil && !h.space.IsClosed() {
			_, _, _ = gc.handleGamepad(cur, prev, cam, h.scene, h.space)
		}
		h.status = "gamepad disconnected"
		return nil
	}

	pressed := cur.JustPressed(prev)
	dpadVertical := cur.Pressed(ntgamepad.ButtonDPadUp) || cur.Pressed(ntgamepad.ButtonDPadDown)

	// Shared host-level camera and simulation buttons (work across all demos, including pause and replay).
	// Right stick uses standard uninverted 3D look (-RightX looks right / spins front right;
	// -RightY tilts gaze up toward horizon / pulling down rises overhead).
	if h.view != nil && !h.isViewBusy() {
		camChanged := false
		if cur.RightX != 0 || cur.RightY != 0 {
			cam = cam.Orbit(-cur.RightX*gamepadOrbitYawRate*padDT, -cur.RightY*gamepadOrbitPitchRate*padDT)
			camChanged = true
		}
		if cur.Pressed(ntgamepad.ButtonDPadUp) {
			cam = cam.Zoom(math.Pow(gamepadZoomRate, padDT))
			camChanged = true
		} else if cur.Pressed(ntgamepad.ButtonDPadDown) {
			cam = cam.Zoom(math.Pow(1.0/gamepadZoomRate, padDT))
			camChanged = true
		}
		if camChanged {
			cmd = tea.Batch(cmd, h.view.SetCamera(cam))
		}
	}
	if pressed&ntgamepad.ButtonR3 != 0 && h.view != nil {
		cmd = tea.Batch(cmd, h.view.Fit())
		cam = h.view.Camera()
	}

	if pressed&ntgamepad.ButtonSelect != 0 {
		if h.isReplayActive() && h.space != nil && !h.space.IsClosed() {
			if _, st, err := h.ctrl.handleKey("o", h.scene, h.space); err != nil {
				h.status = err.Error()
			} else if st != "" {
				h.status = st
			}
		} else {
			h.cycleDebugOverlay()
		}
		needRefresh = true
	}

	// Guard DPadLeft/DPadRight against diagonal D-pad hats while zooming with DPadUp/DPadDown.
	if !dpadVertical && pressed&ntgamepad.ButtonDPadLeft != 0 {
		if err := h.resetSimulation(); err != nil {
			h.status = err.Error()
		} else {
			h.status = "simulation reset"
		}
		h.lastTick = now
		needRefresh = true
	} else if pressed&ntgamepad.ButtonL3 != 0 && !h.isReplayActive() {
		if h.space == nil || h.space.IsClosed() {
			h.status = "simulation unavailable · press x to reset"
		} else {
			h.paused = !h.paused
			h.errPaused = false
			h.lastTick = now
			if h.paused {
				h.status = "paused · press . to step 1/60s"
			} else {
				h.status = "running"
			}
		}
		needRefresh = true
	} else if !dpadVertical && pressed&ntgamepad.ButtonDPadRight != 0 && !h.isReplayActive() {
		if h.space == nil || h.space.IsClosed() {
			h.status = "simulation unavailable · press x to reset"
		} else {
			h.paused = true
			h.errPaused = false
			if err := h.stepOnce(); err != nil {
				h.status = err.Error()
			} else {
				_ = h.syncAfterFrame()
				h.status = fmt.Sprintf("stepped tick #%d (t=%.2fs)", h.space.Tick(), h.space.Time())
			}
			needRefresh = true
		}
	}

	if gc, ok := h.ctrl.(gamepadController); ok && h.space != nil && !h.space.IsClosed() {
		changed, st, err := gc.handleGamepad(cur, prev, cam, h.scene, h.space)
		if err != nil {
			h.status = err.Error()
			needRefresh = true
		} else if st != "" {
			h.status = st
			needRefresh = true
		} else if changed {
			needRefresh = true
		}
	}

	if needRefresh {
		_ = h.syncAfterFrame()
		if h.view != nil {
			cmd = tea.Batch(cmd, h.view.Refresh())
		}
	}
	return cmd
}

func (r *roverCtrl) padDriveCommand(fwd box3d.Vec3, yawRate float32) (throttle, steer float32) {
	fl := math.Hypot(float64(fwd.X), float64(fwd.Y))
	if r.padTrig < 0 {
		throttle = max(-0.75, r.padTrig)
		if r.padStickMag > 0 && fl > 1e-3 {
			rx, ry := -float64(fwd.X)/fl, -float64(fwd.Y)/fl
			ax, ay := float64(r.padAim.X), float64(r.padAim.Y)
			sinRear := rx*ay - ry*ax
			cosRear := rx*ax + ry*ay
			rawSteer := math.Atan2(sinRear, cosRear)*1.25 + 0.06*float64(yawRate)
			if cosRear < -0.2 {
				turnLeft := sinRear >= 0
				if math.Abs(sinRear) < 0.08 && r.prevCmdSteer != 0 {
					turnLeft = r.prevCmdSteer > 0
				}
				if turnLeft {
					rawSteer = roverPadMaxSteer
				} else {
					rawSteer = -roverPadMaxSteer
				}
			}
			steer = float32(max(-roverPadMaxSteer, min(roverPadMaxSteer, rawSteer)))
		}
		return throttle, steer
	}

	if r.padStickMag > 0 {
		cosErr := 1.0
		if fl > 1e-3 {
			fx, fy := float64(fwd.X)/fl, float64(fwd.Y)/fl
			ax, ay := float64(r.padAim.X), float64(r.padAim.Y)
			sinErr := fx*ay - fy*ax
			cosErr = fx*ax + fy*ay
			rawSteer := math.Atan2(sinErr, cosErr)*1.25 - 0.06*float64(yawRate)
			if cosErr < -0.2 {
				turnLeft := sinErr >= 0
				if math.Abs(sinErr) < 0.08 && r.prevCmdSteer != 0 {
					turnLeft = r.prevCmdSteer > 0
				}
				if turnLeft {
					rawSteer = roverPadMaxSteer
				} else {
					rawSteer = -roverPadMaxSteer
				}
			}
			steer = float32(max(-roverPadMaxSteer, min(roverPadMaxSteer, rawSteer)))
		}
		pace := 0.58
		if cosErr > 0 {
			pace = 0.58 + 0.42*cosErr
		}
		throttle = min(1.0, max(r.padTrig, r.padStickMag*float32(pace)))
		return throttle, steer
	}

	return min(1.0, r.padTrig), 0
}

func (r *roverCtrl) handleGamepad(cur, prev ntgamepad.State, cam nt3d.Camera, scene *nt3d.Scene, space *ntbox3d.Space) (bool, string, error) {
	if !cur.Connected {
		if r.padDriving {
			r.padDriving = false
			r.padAim = nt3dmath.Vec3{}
			r.padStickMag = 0
			r.padTrig = 0
			r.throttle = 0
			r.steer = 0
		}
		return false, "", nil
	}

	pressed := cur.JustPressed(prev)
	var status string

	if pressed&ntgamepad.ButtonStart != 0 {
		r.padDriving = false
		r.padStickMag = 0
		r.padTrig = 0
		_, st, err := r.handleKey("space", scene, space)
		if err != nil {
			return true, "", err
		}
		status = st
	}
	if pressed&ntgamepad.ButtonSouth != 0 {
		_, st, err := r.handleKey("b", scene, space)
		if err != nil {
			return true, "", err
		}
		if st != "" {
			status = st
		}
	}
	if pressed&ntgamepad.ButtonWest != 0 {
		_, st, err := r.handleKey("n", scene, space)
		if err != nil {
			return true, "", err
		}
		status = st
	}
	if pressed&ntgamepad.ButtonNorth != 0 {
		_, st, err := r.handleKey("f", scene, space)
		if err != nil {
			return true, "", err
		}
		status = st
	}
	if pressed&ntgamepad.ButtonEast != 0 {
		r.leaveAutopilot()
		r.padDriving = false
		r.padStickMag = 0
		r.padTrig = 0
		r.throttle = 0
		r.steer = 0
		status = "4WD braked to 0%"
	}

	aim, stickMag := stickWorldXY(cur, cam)
	trig := triggerAxis(cur)
	active := stickMag > 0 || trig != 0
	if active && pressed&(ntgamepad.ButtonStart|ntgamepad.ButtonEast) == 0 {
		r.leaveAutopilot()
		r.padDriving = true
		r.padAim = aim
		r.padStickMag = stickMag
		r.padTrig = trig
		if r.chassisBind != nil && r.chassisBind.IsValid() {
			body := r.chassisBind.Body()
			xf := r.chassisBind.CurrentTransform()
			angVel, _ := body.AngularVelocity()
			r.throttle, r.steer = r.padDriveCommand(xf.Q.RotateVector(box3d.Vec3{X: 1}), angVel.Z)
		}
	} else if !active && r.padDriving {
		r.padDriving = false
		r.padAim = nt3dmath.Vec3{}
		r.padStickMag = 0
		r.padTrig = 0
		r.throttle = 0
		r.steer = 0
	}

	return status != "", status, nil
}

func (c *harborCtrl) padDriveCommand(fwd box3d.Vec3, yawRate float32) (rudder, throttle float32) {
	fl := math.Hypot(float64(fwd.X), float64(fwd.Y))
	if c.padTrig < 0 {
		throttle = max(-0.50, c.padTrig)
		if c.padStickMag > 0 && fl > 1e-3 {
			rx, ry := -float64(fwd.X)/fl, -float64(fwd.Y)/fl
			ax, ay := float64(c.padAim.X), float64(c.padAim.Y)
			sinRear := rx*ay - ry*ax
			cosRear := rx*ax + ry*ay
			rawRudder := math.Atan2(sinRear, cosRear)*1.85 - 0.38*float64(yawRate)
			if cosRear < -0.2 {
				turnPort := sinRear >= 0
				if math.Abs(sinRear) < 0.08 && c.rudder != 0 {
					turnPort = c.rudder > 0
				}
				if turnPort {
					rawRudder = 1.0
				} else {
					rawRudder = -1.0
				}
			}
			rudder = float32(max(-1.0, min(1.0, rawRudder)))
		}
		return rudder, throttle
	}

	if c.padStickMag > 0 {
		cosErr := 1.0
		if fl > 1e-3 {
			fx, fy := float64(fwd.X)/fl, float64(fwd.Y)/fl
			ax, ay := float64(c.padAim.X), float64(c.padAim.Y)
			sinErr := fx*ay - fy*ax
			cosErr = fx*ax + fy*ay
			rawRudder := math.Atan2(sinErr, cosErr)*1.85 - 0.38*float64(yawRate)
			if cosErr < -0.2 {
				turnPort := sinErr >= 0
				if math.Abs(sinErr) < 0.08 && c.rudder != 0 {
					turnPort = c.rudder > 0
				}
				if turnPort {
					rawRudder = 1.0
				} else {
					rawRudder = -1.0
				}
			}
			rudder = float32(max(-1.0, min(1.0, rawRudder)))
		}
		pace := max(0.28, 0.35+0.65*cosErr)
		throttle = min(1.0, max(c.padTrig, c.padStickMag*float32(pace)))
		return rudder, throttle
	}

	return 0, min(1.0, c.padTrig)
}

func (c *harborCtrl) handleGamepad(cur, prev ntgamepad.State, cam nt3d.Camera, scene *nt3d.Scene, space *ntbox3d.Space) (bool, string, error) {
	if !cur.Connected {
		if c.padDriving {
			c.padDriving = false
			c.padAim = nt3dmath.Vec3{}
			c.padStickMag = 0
			c.padTrig = 0
			c.throttle = 0
			c.rudder = 0
		}
		return false, "", nil
	}

	pressed := cur.JustPressed(prev)
	var status string

	if pressed&ntgamepad.ButtonStart != 0 {
		c.padDriving = false
		c.padStickMag = 0
		c.padTrig = 0
		_, st, err := c.handleKey("space", scene, space)
		if err != nil {
			return true, "", err
		}
		status = st
	}
	if pressed&ntgamepad.ButtonSouth != 0 {
		_, st, err := c.handleKey("b", scene, space)
		if err != nil {
			return true, "", err
		}
		if st != "" {
			status = st
		}
	}
	if pressed&ntgamepad.ButtonWest != 0 {
		_, st, err := c.handleKey("n", scene, space)
		if err != nil {
			return true, "", err
		}
		status = st
	}
	if pressed&ntgamepad.ButtonNorth != 0 {
		_, st, err := c.handleKey("u", scene, space)
		if err != nil {
			return true, "", err
		}
		status = st
	}
	if pressed&ntgamepad.ButtonEast != 0 {
		c.leaveAutopilot(false)
		c.padDriving = false
		c.padStickMag = 0
		c.padTrig = 0
		c.throttle = 0
		c.rudder = 0
		status = "all stop · rudder centered"
	}

	aim, stickMag := stickWorldXY(cur, cam)
	trig := triggerAxis(cur)
	active := stickMag > 0 || trig != 0
	if active && pressed&(ntgamepad.ButtonStart|ntgamepad.ButtonEast) == 0 {
		c.leaveAutopilot(false)
		c.padDriving = true
		c.padAim = aim
		c.padStickMag = stickMag
		c.padTrig = trig
		if c.craftBind != nil && c.craftBind.IsValid() {
			body := c.craftBind.Body()
			xf := c.craftBind.CurrentTransform()
			angVel, _ := body.AngularVelocity()
			c.rudder, c.throttle = c.padDriveCommand(xf.Q.RotateVector(box3d.Vec3{X: 1}), angVel.Z)
		}
	} else if !active && c.padDriving {
		c.padDriving = false
		c.padAim = nt3dmath.Vec3{}
		c.padStickMag = 0
		c.padTrig = 0
		c.throttle = 0
		c.rudder = 0
	}

	return status != "", status, nil
}

func (a *arenaCtrl) handleGamepad(cur, prev ntgamepad.State, cam nt3d.Camera, scene *nt3d.Scene, space *ntbox3d.Space) (bool, string, error) {
	if !cur.Connected {
		if a.padDriving {
			a.padDriving = false
			a.manualTTL = 0
			a.moveDir = nt3dmath.Vec3{}
		}
		return false, "", nil
	}

	pressed := cur.JustPressed(prev)

	if pressed&ntgamepad.ButtonNorth != 0 {
		a.padDriving = false
		st, err := a.toggleReplay(scene, space)
		return true, st, err
	}

	if a.inReplay {
		delta := 0
		switch {
		case pressed&ntgamepad.ButtonL1 != 0:
			delta = -4
		case pressed&ntgamepad.ButtonR1 != 0:
			delta = 4
		case cur.LeftTrigger > 0.20:
			delta = -max(1, int(math.Round(cur.LeftTrigger*3)))
		case cur.RightTrigger > 0.20:
			delta = max(1, int(math.Round(cur.RightTrigger*3)))
		case cur.Pressed(ntgamepad.ButtonL1):
			delta = -2
		case cur.Pressed(ntgamepad.ButtonR1):
			delta = 2
		}
		if delta != 0 {
			st, err := a.scrubReplay(delta)
			return true, st, err
		}
		return false, "", nil
	}

	var status string
	if pressed&ntgamepad.ButtonStart != 0 {
		a.padDriving = false
		_, st, err := a.handleKey("m", scene, space)
		if err != nil {
			return true, "", err
		}
		status = st
	}
	if pressed&ntgamepad.ButtonSouth != 0 {
		_, st, err := a.handleKey("space", scene, space)
		if err != nil {
			return true, "", err
		}
		status = st
	}
	if pressed&ntgamepad.ButtonWest != 0 {
		_, st, err := a.handleKey("c", scene, space)
		if err != nil {
			return true, "", err
		}
		status = st
	}
	if pressed&(ntgamepad.ButtonEast|ntgamepad.ButtonR2) != 0 {
		_, st, err := a.handleKey("e", scene, space)
		if err != nil {
			return true, "", err
		}
		status = st
	} else if pressed&(ntgamepad.ButtonL1|ntgamepad.ButtonR1) != 0 {
		status = "press Y / North (or v) to enter 'B3RC' replay scrubber"
	}

	dir, mag := stickWorldXY(cur, cam)
	if mag > 0 && pressed&ntgamepad.ButtonStart == 0 {
		a.patrol = false
		a.padDriving = true
		a.moveDir = dir.Scale(mag)
		a.manualTTL = 4
	} else if mag == 0 && a.padDriving {
		a.padDriving = false
		a.manualTTL = 0
		a.moveDir = nt3dmath.Vec3{}
	}

	return status != "", status, nil
}

func (p *playgroundCtrl) handleGamepad(cur, prev ntgamepad.State, _ nt3d.Camera, scene *nt3d.Scene, space *ntbox3d.Space) (bool, string, error) {
	if !cur.Connected {
		return false, "", nil
	}
	pressed := cur.JustPressed(prev)
	var status string

	if pressed&(ntgamepad.ButtonSouth|ntgamepad.ButtonR2) != 0 {
		st, err := p.explode(space)
		if err != nil {
			return true, "", err
		}
		status = st
	}
	if pressed&ntgamepad.ButtonWest != 0 {
		_, st, err := p.handleKey("v", scene, space)
		if err != nil {
			return true, "", err
		}
		status = st
	}
	if pressed&ntgamepad.ButtonEast != 0 {
		_, st, err := p.handleKey("h", scene, space)
		if err != nil {
			return true, "", err
		}
		status = st
	}
	if pressed&ntgamepad.ButtonNorth != 0 {
		_, st, err := p.handleKey("g", scene, space)
		if err != nil {
			return true, "", err
		}
		status = st
	}
	if pressed&ntgamepad.ButtonL1 != 0 {
		_, st, err := p.handleKey("b", scene, space)
		if err != nil {
			return true, "", err
		}
		status = st
	}
	if pressed&ntgamepad.ButtonR1 != 0 {
		_, st, err := p.handleKey("m", scene, space)
		if err != nil {
			return true, "", err
		}
		status = st
	}
	if pressed&ntgamepad.ButtonStart != 0 {
		_, st, err := p.handleKey("p", scene, space)
		if err != nil {
			return true, "", err
		}
		status = st
	}

	return status != "", status, nil
}
