// Package dio drives a gripper that 24 V digital signals command: one signal
// that opens and one that closes, as on the SCHUNK Co-act EGP-C, or a single
// signal that closes while it is high, as on a pneumatic gripper behind one
// valve. Sensors for the open and the closed position are optional.
//
// The signal semantics of the Co-act EGP-C are from its Assembly and Operating
// Manual, document 389336, edition 09.00, section 5.3.2 "Actuation":
//
//	Opens gripper  Closes gripper  Function
//	0              0               De-energized drive
//	1              0               Opens gripper
//	0              1               Closes gripper
//	1              1               Rectify error (shutdown, motor is short-circuited)
//
// The same section sets a minimum pause of 15 ms between two commands.
package dio

import (
	"context"
	"errors"
	"fmt"
	"strings"
	"sync"
	"sync/atomic"
	"time"

	"go.viam.com/rdk/logging"

	"github.com/ashitaka1/viam-schunk-gripper/driver"
)

// IO sets and reads digital signals by pin name. An implementation keeps an
// output at the level that was last set after the driver closes, so a grip
// holds.
type IO interface {
	SetOutput(ctx context.Context, pin string, high bool) error
	// ReadOutput reads back the level of an output.
	ReadOutput(ctx context.Context, pin string) (bool, error)
	ReadInput(ctx context.Context, pin string) (bool, error)
	// Detail has the implementation's own fields, for the status DoCommand.
	Detail(ctx context.Context) map[string]interface{}
	Close() error
}

// minCommandPause is the manual's minimum pause between two commands (EGP-C
// manual 389336, section 5.3.2: "Min. pause time: 15 ms").
const minCommandPause = 15 * time.Millisecond

// Config is the wiring and the timing of the gripper. A sensor name that
// starts with "!" is active low.
type Config struct {
	// CloseOutput is the output that closes the gripper while it is high.
	CloseOutput string
	// OpenOutput is the output that opens the gripper while it is high. When
	// it is empty, the gripper opens while CloseOutput is low.
	OpenOutput string
	// OpenSensor is the input that is active when the jaws are open.
	OpenSensor string
	// ClosedSensor is the input that is active when the jaws have closed all
	// the way, with no part between them.
	ClosedSensor string
	// PartSensor is the input that is active when the jaws are at the width
	// of a gripped part.
	PartSensor string
	// OpenTime and CloseTime are the times that the jaws need for a full
	// stroke. Open waits OpenTime when there is no open sensor. Grab waits
	// CloseTime before it reads the sensors, unless the closed sensor becomes
	// active first.
	OpenTime  time.Duration
	CloseTime time.Duration
	// SensorTimeout bounds the wait for the open sensor.
	SensorTimeout time.Duration
	// CommandPause is the time with both outputs low between two commands.
	CommandPause time.Duration
	// StopDeenergizes makes Stop set both outputs low while the jaws move.
	StopDeenergizes bool
	// AssumeHeld is what Grab returns when no sensor gives evidence.
	AssumeHeld bool
	// ErrorResetPulse is how long Acknowledge keeps both outputs high.
	// UNVERIFIED: the manual gives the 1/1 state but not a duration.
	ErrorResetPulse time.Duration
	// ResetBeforeOpen makes Open send the error reset (Acknowledge) before
	// the open command. An EGP-C in its error state ignores open and close
	// until it gets the reset, and with no sensor nothing can see that state.
	// It needs an open output.
	ResetBeforeOpen bool
	// PollInterval is the time between sensor reads during a wait.
	PollInterval time.Duration
}

var errSuperseded = errors.New("another command replaced this one before the jaws stopped")

// Driver commands a gripper through an IO.
type Driver struct {
	io     IO
	cfg    Config
	logger logging.Logger

	// mu orders the output changes of a command. A wait for the jaws does not
	// hold it, so Stop can interrupt the wait.
	mu  sync.Mutex
	gen uint64

	waiting atomic.Int32
}

// New returns a driver. It sets no output.
func New(io IO, cfg Config, logger logging.Logger) (*Driver, error) {
	if cfg.CloseOutput == "" {
		return nil, errors.New("the digital-signal driver needs a close output")
	}
	if cfg.CommandPause < minCommandPause {
		cfg.CommandPause = 20 * time.Millisecond
	}
	if cfg.PollInterval <= 0 {
		cfg.PollInterval = 10 * time.Millisecond
	}
	if cfg.OpenTime <= 0 {
		cfg.OpenTime = time.Second
	}
	if cfg.CloseTime <= 0 {
		cfg.CloseTime = time.Second
	}
	if cfg.SensorTimeout <= 0 {
		cfg.SensorTimeout = 3 * time.Second
	}
	if cfg.ErrorResetPulse <= 0 {
		cfg.ErrorResetPulse = 100 * time.Millisecond
	}
	return &Driver{io: io, cfg: cfg, logger: logger}, nil
}

// Connect reads the outputs once, which proves the link. It sets nothing.
func (d *Driver) Connect(ctx context.Context) error {
	_, _, err := d.outputs(ctx)
	return err
}

func (d *Driver) outputs(ctx context.Context) (open, closing bool, err error) {
	if closing, err = d.io.ReadOutput(ctx, d.cfg.CloseOutput); err != nil {
		return false, false, fmt.Errorf("read the close output: %w", err)
	}
	if d.cfg.OpenOutput == "" {
		return !closing, closing, nil
	}
	if open, err = d.io.ReadOutput(ctx, d.cfg.OpenOutput); err != nil {
		return false, false, fmt.Errorf("read the open output: %w", err)
	}
	return open, closing, nil
}

// sensor reads an optional sensor. known is false when the pin is not
// configured.
func (d *Driver) sensor(ctx context.Context, pin string) (active, known bool, err error) {
	if pin == "" {
		return false, false, nil
	}
	name := strings.TrimPrefix(pin, "!")
	level, err := d.io.ReadInput(ctx, name)
	if err != nil {
		return false, true, fmt.Errorf("read sensor %s: %w", name, err)
	}
	return level != strings.HasPrefix(pin, "!"), true, nil
}

// command switches the outputs to open or to close. It sets the active output
// low first and waits the pause, so the two outputs are never high together.
func (d *Driver) command(ctx context.Context, closing bool) (uint64, error) {
	d.mu.Lock()
	defer d.mu.Unlock()
	d.gen++
	if d.cfg.OpenOutput == "" {
		return d.gen, d.io.SetOutput(ctx, d.cfg.CloseOutput, closing)
	}
	off, on := d.cfg.CloseOutput, d.cfg.OpenOutput
	if closing {
		off, on = on, off
	}
	if err := d.io.SetOutput(ctx, off, false); err != nil {
		return 0, err
	}
	if err := sleep(ctx, d.cfg.CommandPause); err != nil {
		return 0, err
	}
	return d.gen, d.io.SetOutput(ctx, on, true)
}

func (d *Driver) superseded(gen uint64) bool {
	d.mu.Lock()
	defer d.mu.Unlock()
	return d.gen != gen
}

func sleep(ctx context.Context, d time.Duration) error {
	t := time.NewTimer(d)
	defer t.Stop()
	select {
	case <-ctx.Done():
		return ctx.Err()
	case <-t.C:
		return nil
	}
}

// waitFor polls until done reports true, another command replaces this one, or
// the time passes. timedOut is true when the time passed first.
func (d *Driver) waitFor(ctx context.Context, gen uint64, limit time.Duration, done func() (bool, error)) (timedOut bool, err error) {
	d.waiting.Add(1)
	defer d.waiting.Add(-1)
	deadline := time.Now().Add(limit)
	for {
		if d.superseded(gen) {
			return false, errSuperseded
		}
		if done != nil {
			ok, err := done()
			if err != nil || ok {
				return false, err
			}
		}
		if !time.Now().Before(deadline) {
			return true, nil
		}
		if err := sleep(ctx, d.cfg.PollInterval); err != nil {
			return false, err
		}
	}
}

// Open opens the jaws and waits for the open sensor, or for OpenTime when
// there is none. With ResetBeforeOpen it first sends the error reset, so jaws
// that a fault latched shut open too. The open output stays high afterward.
func (d *Driver) Open(ctx context.Context) error {
	if d.cfg.ResetBeforeOpen && d.cfg.OpenOutput != "" {
		if err := d.Acknowledge(ctx); err != nil {
			return fmt.Errorf("send the error reset before opening: %w", err)
		}
	}
	gen, err := d.command(ctx, false)
	if err != nil {
		return err
	}
	if d.cfg.OpenSensor == "" {
		_, err := d.waitFor(ctx, gen, d.cfg.OpenTime, nil)
		return err
	}
	timedOut, err := d.waitFor(ctx, gen, d.cfg.SensorTimeout, func() (bool, error) {
		active, _, err := d.sensor(ctx, d.cfg.OpenSensor)
		return active, err
	})
	if err != nil {
		return err
	}
	if timedOut {
		return fmt.Errorf("the open sensor was not active within %v of the open command", d.cfg.SensorTimeout)
	}
	return nil
}

// Grab closes the jaws, waits for them to stop, and reads the evidence of a
// part. The close output stays high afterward, which is what holds the part.
func (d *Driver) Grab(ctx context.Context) (bool, error) {
	gen, err := d.command(ctx, true)
	if err != nil {
		return false, err
	}
	_, err = d.waitFor(ctx, gen, d.cfg.CloseTime, func() (bool, error) {
		active, _, err := d.sensor(ctx, d.cfg.ClosedSensor)
		return active, err
	})
	if err != nil {
		return false, err
	}
	held, _, err := d.holding(ctx)
	return held, err
}

// holding reads the evidence of a part between closed jaws. The part sensor
// decides when there is one. Otherwise a closed sensor that is not active says
// that the jaws stopped before the end of their stroke. With neither sensor,
// known is false and held is AssumeHeld.
func (d *Driver) holding(ctx context.Context) (held, known bool, err error) {
	closed, closedKnown, err := d.sensor(ctx, d.cfg.ClosedSensor)
	if err != nil {
		return false, false, err
	}
	part, partKnown, err := d.sensor(ctx, d.cfg.PartSensor)
	if err != nil {
		return false, false, err
	}
	switch {
	case partKnown:
		return part && !closed, true, nil
	case closedKnown:
		return !closed, true, nil
	}
	return d.cfg.AssumeHeld, false, nil
}

// Stop de-energizes the drive while a command waits for the jaws. It changes
// nothing otherwise, because viam-server also calls Stop when a client's
// session ends, and a grip must outlast that. A gripper with a single signal
// cannot stop between its end positions.
func (d *Driver) Stop(ctx context.Context) error {
	if d.waiting.Load() == 0 {
		return nil
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	d.gen++
	if d.cfg.OpenOutput == "" || !d.cfg.StopDeenergizes {
		return nil
	}
	if err := d.io.SetOutput(ctx, d.cfg.OpenOutput, false); err != nil {
		return err
	}
	return d.io.SetOutput(ctx, d.cfg.CloseOutput, false)
}

// Acknowledge sends the EGP-C's error reset: both outputs high, then both low
// (EGP-C manual 389336, section 5.3.2, "Rectify error"). The drive is
// de-energized afterward, so a held part is no longer gripped.
func (d *Driver) Acknowledge(ctx context.Context) error {
	if d.cfg.OpenOutput == "" {
		return fmt.Errorf("a gripper with a single signal has no error reset: %w", driver.ErrUnsupported)
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	d.gen++
	steps := []struct {
		open, closing bool
		wait          time.Duration
	}{
		{false, false, d.cfg.CommandPause},
		{true, true, d.cfg.ErrorResetPulse},
		{false, false, d.cfg.CommandPause},
	}
	for _, s := range steps {
		if err := d.io.SetOutput(ctx, d.cfg.OpenOutput, s.open); err != nil {
			return err
		}
		if err := d.io.SetOutput(ctx, d.cfg.CloseOutput, s.closing); err != nil {
			return err
		}
		if err := sleep(ctx, s.wait); err != nil {
			return err
		}
	}
	return nil
}

// Reference opens the jaws, which is the only way to bring a digital-signal
// gripper to a known position.
func (d *Driver) Reference(ctx context.Context) error {
	return d.Open(ctx)
}

// SetForce is not possible over digital signals: the EGP-C's force is set with
// a rotary switch on the gripper (EGP-C manual 389336, section 5.4).
func (d *Driver) SetForce(context.Context, float64) error {
	return fmt.Errorf("the grip force of a digital-signal gripper is set on the gripper: %w", driver.ErrUnsupported)
}

// SetSpeed is not possible over digital signals.
func (d *Driver) SetSpeed(context.Context, float64) error {
	return fmt.Errorf("the speed of a digital-signal gripper is not adjustable: %w", driver.ErrUnsupported)
}

// Status reads the outputs and the sensors.
func (d *Driver) Status(ctx context.Context) (driver.Status, error) {
	open, closing, err := d.outputs(ctx)
	if err != nil {
		return driver.Status{}, err
	}
	detail := map[string]interface{}{"open_output": open, "close_output": closing}
	for name, pin := range map[string]string{"open_sensor": d.cfg.OpenSensor, "closed_sensor": d.cfg.ClosedSensor, "part_sensor": d.cfg.PartSensor} {
		active, known, err := d.sensor(ctx, pin)
		if err != nil {
			return driver.Status{}, err
		}
		if known {
			detail[name] = active
		}
	}
	for k, v := range d.io.Detail(ctx) {
		detail[k] = v
	}
	st := driver.Status{Ready: true, Moving: d.waiting.Load() > 0, Detail: detail}
	if closing && !st.Moving {
		if st.Holding, st.HoldingKnown, err = d.holding(ctx); err != nil {
			return driver.Status{}, err
		}
	} else {
		st.HoldingKnown = true
	}
	return st, nil
}

// Command runs the diagnostic commands of this control interface: reading any
// input, and setting one output by name.
func (d *Driver) Command(ctx context.Context, name string, args map[string]interface{}) (map[string]interface{}, bool, error) {
	pin, _ := args["pin"].(string)
	switch name {
	case "read_input":
		level, err := d.io.ReadInput(ctx, pin)
		return map[string]interface{}{"pin": pin, "high": level}, true, err
	case "read_output":
		level, err := d.io.ReadOutput(ctx, pin)
		return map[string]interface{}{"pin": pin, "high": level}, true, err
	case "set_output":
		if !driver.Bool(args, "confirm") {
			return nil, true, errors.New(`set_output switches a signal that can move the gripper; repeat the command with "confirm": true`)
		}
		if pin != d.cfg.OpenOutput && pin != d.cfg.CloseOutput {
			return nil, true, fmt.Errorf("pin %q is not one of the gripper's outputs", pin)
		}
		high := driver.Bool(args, "high")
		if high && d.cfg.OpenOutput != "" {
			other := d.cfg.OpenOutput
			if pin == other {
				other = d.cfg.CloseOutput
			}
			if on, err := d.io.ReadOutput(ctx, other); err != nil {
				return nil, true, err
			} else if on {
				return nil, true, fmt.Errorf("output %s is high; set it low first, because both outputs high is the gripper's error reset", other)
			}
		}
		d.mu.Lock()
		defer d.mu.Unlock()
		d.gen++
		return map[string]interface{}{}, true, d.io.SetOutput(ctx, pin, high)
	}
	return nil, false, nil
}

// Close closes the IO link and leaves the outputs as they are.
func (d *Driver) Close(context.Context) error {
	return d.io.Close()
}
