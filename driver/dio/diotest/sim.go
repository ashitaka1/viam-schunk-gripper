// Package diotest simulates a digital-signal gripper for tests: jaws that move
// while an open or a close signal is high, sensors for the open and the closed
// position and for a part, and a part that stops the jaws. Gripper is a dio.IO
// with fixed pin names, and URBox serves the same signals as a Universal
// Robots control box does.
package diotest

import (
	"context"
	"errors"
	"fmt"
	"sync"
	"time"
)

// Pin names of the simulated gripper when it is used as a dio.IO.
const (
	PinOpen         = "OPEN"
	PinClose        = "CLOSE"
	PinOpenSensor   = "S_OPEN"
	PinClosedSensor = "S_CLOSED"
	PinPartSensor   = "S_PART"
)

// Gripper is the simulated gripper. Its position runs from 0, closed, to 1,
// open.
type Gripper struct {
	mu          sync.Mutex
	stroke      time.Duration
	singleValve bool
	open        bool
	closing     bool
	pos         float64
	at          time.Time
	part        *float64
	fail        error
	bothHigh    bool
	sets        int
}

// NewGripper returns a gripper with open jaws and both signals low. stroke is
// the time of a full stroke. With singleValve, the jaws open while the close
// signal is low.
func NewGripper(stroke time.Duration, singleValve bool) *Gripper {
	return &Gripper{stroke: stroke, singleValve: singleValve, pos: 1, at: time.Now()}
}

// PlacePart puts a part between the jaws that stops them at the position.
func (g *Gripper) PlacePart(pos float64) {
	g.mu.Lock()
	defer g.mu.Unlock()
	g.part = &pos
}

// Fail makes every signal access return the error, as a lost IO link does.
func (g *Gripper) Fail(err error) {
	g.mu.Lock()
	defer g.mu.Unlock()
	g.fail = err
}

// Position is the jaw position now.
func (g *Gripper) Position() float64 {
	g.mu.Lock()
	defer g.mu.Unlock()
	g.advance()
	return g.pos
}

// Outputs returns the two signals' levels.
func (g *Gripper) Outputs() (open, closing bool) {
	g.mu.Lock()
	defer g.mu.Unlock()
	return g.open, g.closing
}

// SawBothHigh says whether both signals were ever high together.
func (g *Gripper) SawBothHigh() bool {
	g.mu.Lock()
	defer g.mu.Unlock()
	return g.bothHigh
}

// Sets counts the output changes.
func (g *Gripper) Sets() int {
	g.mu.Lock()
	defer g.mu.Unlock()
	return g.sets
}

func (g *Gripper) advance() {
	now := time.Now()
	step := now.Sub(g.at).Seconds() / g.stroke.Seconds()
	g.at = now
	opening := g.open && !g.closing
	closing := g.closing && !g.open
	if g.singleValve {
		opening, closing = !g.closing, g.closing
	}
	switch {
	case opening:
		g.pos = min(1, g.pos+step)
	case closing:
		limit := 0.0
		if g.part != nil && *g.part <= g.pos {
			limit = *g.part
		}
		g.pos = max(limit, g.pos-step)
	}
}

// Set changes one of the two signals.
func (g *Gripper) Set(closeSignal, high bool) {
	g.mu.Lock()
	defer g.mu.Unlock()
	g.advance()
	g.sets++
	if closeSignal {
		g.closing = high
	} else {
		g.open = high
	}
	if g.open && g.closing {
		g.bothHigh = true
	}
}

// Sensors returns the three sensors' states.
func (g *Gripper) Sensors() (open, closed, part bool) {
	g.mu.Lock()
	defer g.mu.Unlock()
	g.advance()
	return g.pos >= 0.98, g.pos <= 0.02, g.part != nil && g.pos >= *g.part-0.03 && g.pos <= *g.part+0.03
}

// SetOutput implements dio.IO.
func (g *Gripper) SetOutput(_ context.Context, pin string, high bool) error {
	if err := g.failure(); err != nil {
		return err
	}
	switch pin {
	case PinOpen:
		g.Set(false, high)
	case PinClose:
		g.Set(true, high)
	default:
		return fmt.Errorf("no output %q", pin)
	}
	return nil
}

// ReadOutput implements dio.IO.
func (g *Gripper) ReadOutput(_ context.Context, pin string) (bool, error) {
	if err := g.failure(); err != nil {
		return false, err
	}
	open, closing := g.Outputs()
	switch pin {
	case PinOpen:
		return open, nil
	case PinClose:
		return closing, nil
	}
	return false, fmt.Errorf("no output %q", pin)
}

// ReadInput implements dio.IO.
func (g *Gripper) ReadInput(_ context.Context, pin string) (bool, error) {
	if err := g.failure(); err != nil {
		return false, err
	}
	open, closed, part := g.Sensors()
	switch pin {
	case PinOpenSensor:
		return open, nil
	case PinClosedSensor:
		return closed, nil
	case PinPartSensor:
		return part, nil
	}
	return false, fmt.Errorf("no input %q", pin)
}

func (g *Gripper) failure() error {
	g.mu.Lock()
	defer g.mu.Unlock()
	return g.fail
}

// Detail implements dio.IO.
func (g *Gripper) Detail(context.Context) map[string]interface{} {
	return map[string]interface{}{"io": "simulated"}
}

// Close implements dio.IO.
func (g *Gripper) Close() error { return nil }

// ErrLinkDown is a ready-made error for Fail.
var ErrLinkDown = errors.New("the IO link is down")
