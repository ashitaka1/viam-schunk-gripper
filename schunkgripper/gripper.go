// Package schunkgripper is a Viam gripper component for SCHUNK grippers. One
// model implements the gripper API on top of a driver for the gripper's control
// interface: 24 V digital signals (package dio) or the parameter protocol of
// the EGU, EGK and EZU grippers (package egk).
package schunkgripper

import (
	"context"
	"errors"
	"fmt"
	"net"
	"strconv"
	"time"

	"go.viam.com/rdk/components/board"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"

	"github.com/ashitaka1/viam-schunk-gripper/driver"
	"github.com/ashitaka1/viam-schunk-gripper/driver/dio"
	"github.com/ashitaka1/viam-schunk-gripper/driver/egk"
	"github.com/ashitaka1/viam-schunk-gripper/modbus"
)

// Model is the gripper model.
var Model = resource.NewModel("viamdemo", "schunk", "gripper")

func init() {
	resource.RegisterComponent(gripper.API, Model, resource.Registration[gripper.Gripper, *Config]{
		Constructor: newGripper,
	})
}

// connectTimeout bounds the first contact with the device when the component
// starts.
const connectTimeout = 3 * time.Second

// Gripper is the component.
type Gripper struct {
	resource.Named

	logger     logging.Logger
	drv        driver.Driver
	timeout    time.Duration
	opMgr      *operation.SingleOperationManager
	geometries []spatialmath.Geometry
	model      referenceframe.Model
}

func newGripper(ctx context.Context, deps resource.Dependencies, conf resource.Config, logger logging.Logger) (gripper.Gripper, error) {
	c, err := resource.NativeConfig[*Config](conf)
	if err != nil {
		return nil, err
	}
	drv, err := buildDriver(deps, c, logger)
	if err != nil {
		return nil, err
	}
	g, err := New(ctx, conf.ResourceName(), c, drv, logger)
	if err != nil {
		_ = drv.Close(ctx)
		return nil, err
	}
	return g, nil
}

// New returns a gripper over the driver. It reads the device's state and
// moves nothing, unless the config asks for referencing on start. A device
// that does not answer yet does not fail the start: every later call connects
// again.
func New(ctx context.Context, name resource.Name, c *Config, drv driver.Driver, logger logging.Logger) (*Gripper, error) {
	geometries, err := c.geometries(name.ShortName())
	if err != nil {
		return nil, err
	}
	model, err := gripper.MakeModel(name.ShortName(), geometries)
	if err != nil {
		return nil, err
	}
	g := &Gripper{
		Named:      name.AsNamed(),
		logger:     logger,
		drv:        drv,
		timeout:    c.timeout(),
		opMgr:      operation.NewSingleOperationManager(),
		geometries: geometries,
		model:      model,
	}

	connectCtx, cancel := context.WithTimeout(ctx, connectTimeout)
	defer cancel()
	if err := drv.Connect(connectCtx); err != nil {
		logger.Warnf("the gripper does not answer yet, and the component starts without it: %v", err)
		if c.ReferenceOnStart {
			return nil, fmt.Errorf("reference_on_start is set and the gripper does not answer: %w", err)
		}
		return g, nil
	}
	if st, err := drv.Status(connectCtx); err == nil && st.Fault != nil {
		logger.Warnf("the gripper starts in a fault state: %v", st.Fault)
	}
	if c.ReferenceOnStart {
		logger.Info("reference_on_start is set: the gripper moves now")
		if err := g.motion(ctx, func(ctx context.Context) error { return drv.Reference(ctx) }); err != nil {
			return nil, fmt.Errorf("reference on start: %w", err)
		}
	}
	return g, nil
}

func buildDriver(deps resource.Dependencies, c *Config, logger logging.Logger) (driver.Driver, error) {
	switch c.Driver {
	case DriverDigitalIO:
		d := c.DigitalIO
		cfg := dioConfig(c)
		var io dio.IO
		if d.IO == "board" {
			b, err := board.FromProvider(deps, d.Board)
			if err != nil {
				return nil, err
			}
			io = dio.NewBoardIO(b)
		} else {
			// The Co-act EGP-C's URID variant wires "Opens gripper" to the
			// robot's digital output 8 and "Closes gripper" to output 9 (EGP-C
			// manual 389336, section 5.3.1, connection version 1), which are
			// tool outputs 0 and 1 of a Universal Robots arm.
			cfg.CloseOutput = orDefault(cfg.CloseOutput, "TO1")
			if !d.SingleSignal {
				cfg.OpenOutput = orDefault(cfg.OpenOutput, "TO0")
			}
			io = dio.NewURIO(d.Host, d.ScriptPort, d.RTDEPort, ms(d.IOTimeoutMS))
		}
		return dio.New(io, cfg, logger)
	case DriverEGK:
		e := c.EGK
		params, err := egkParams(e)
		if err != nil {
			return nil, err
		}
		return egk.New(params, e.driverConfig(c), logger), nil
	}
	return nil, fmt.Errorf("unknown driver %q", c.Driver)
}

func egkParams(e *EGKConfig) (egk.ParamIO, error) {
	timeout := orDefault(ms(e.ResponseTimeoutMS), 500*time.Millisecond)
	unit := byte(orDefault(e.DeviceID, egk.DefaultDeviceID))
	switch e.Transport {
	case "http":
		return egk.NewHTTPParams(net.JoinHostPort(e.Host, strconv.Itoa(orDefault(e.Port, 80))), timeout), nil
	case "modbus_tcp":
		dial := modbus.DialTCP(net.JoinHostPort(e.Host, strconv.Itoa(e.Port)), timeout)
		return egk.NewModbusParams(modbus.NewClient(dial, modbus.FramingTCP, unit, timeout)), nil
	case "modbus_rtu_over_tcp":
		dial := modbus.DialTCP(net.JoinHostPort(e.Host, strconv.Itoa(e.Port)), timeout)
		return egk.NewModbusParams(modbus.NewClient(dial, modbus.FramingRTU, unit, timeout)), nil
	case "modbus_rtu":
		dial, err := modbus.DialSerial(modbus.SerialSettings{
			Path:     e.SerialPath,
			BaudRate: orDefault(e.BaudRate, egk.DefaultBaudRate),
			Parity:   orDefault(e.Parity, egk.DefaultParity),
			StopBits: orDefault(e.StopBits, egk.DefaultStopBits),
		})
		if err != nil {
			return nil, err
		}
		return egk.NewModbusParams(modbus.NewClient(dial, modbus.FramingRTU, unit, timeout)), nil
	}
	return nil, fmt.Errorf("unknown egk transport %q", e.Transport)
}

// motion runs one motion as the component's single operation, so a new motion
// or Stop ends the wait of the one before, and bounds it with the timeout.
func (g *Gripper) motion(ctx context.Context, run func(ctx context.Context) error) error {
	ctx, done := g.opMgr.New(ctx)
	defer done()
	// The drivers bound their own waits with the same timeout; the margin
	// lets their more specific error arrive first.
	ctx, cancel := context.WithTimeout(ctx, g.timeout+2*time.Second)
	defer cancel()
	err := run(ctx)
	if errors.Is(err, context.DeadlineExceeded) {
		return fmt.Errorf("the gripper did not finish within %v: %w", g.timeout, err)
	}
	return err
}

// Open opens the jaws and returns when they are open.
func (g *Gripper) Open(ctx context.Context, _ map[string]interface{}) error {
	return g.motion(ctx, g.drv.Open)
}

// Grab closes the jaws and returns whether they hold a part. The grip holds
// after Grab returns, with no further command, until the next Open.
func (g *Gripper) Grab(ctx context.Context, _ map[string]interface{}) (bool, error) {
	var held bool
	err := g.motion(ctx, func(ctx context.Context) error {
		var err error
		held, err = g.drv.Grab(ctx)
		return err
	})
	return held, err
}

// Stop halts jaws that move, and ends the Open or Grab that waits for them. It
// leaves an established grip as it is, because viam-server calls Stop when
// the session of a client that used the gripper ends.
func (g *Gripper) Stop(ctx context.Context, _ map[string]interface{}) error {
	ctx, cancel := context.WithTimeout(ctx, g.timeout)
	defer cancel()
	// The driver stops first, while it still knows that a command waits.
	err := g.drv.Stop(ctx)
	g.opMgr.CancelRunning(ctx)
	return err
}

// IsMoving says whether a motion is in progress.
func (g *Gripper) IsMoving(ctx context.Context) (bool, error) {
	if g.opMgr.OpRunning() {
		return true, nil
	}
	st, err := g.status(ctx)
	return st.Moving, err
}

func (g *Gripper) status(ctx context.Context) (driver.Status, error) {
	ctx, cancel := context.WithTimeout(ctx, connectTimeout)
	defer cancel()
	return g.drv.Status(ctx)
}

// IsHoldingSomething reads the device's evidence of a part. Meta's
// "holding_known" is false when the control interface gives none.
func (g *Gripper) IsHoldingSomething(ctx context.Context, _ map[string]interface{}) (gripper.HoldingStatus, error) {
	st, err := g.status(ctx)
	if err != nil {
		return gripper.HoldingStatus{}, err
	}
	meta := map[string]interface{}{"holding_known": st.HoldingKnown}
	if st.WidthMM != nil {
		meta["width_mm"] = *st.WidthMM
	}
	return gripper.HoldingStatus{IsHoldingSomething: st.Holding, Meta: meta}, nil
}

// Geometries returns the body and the open fingers from the config.
func (g *Gripper) Geometries(context.Context, map[string]interface{}) ([]spatialmath.Geometry, error) {
	return g.geometries, nil
}

// Kinematics returns a model with the geometries and no joints.
func (g *Gripper) Kinematics(context.Context) (referenceframe.Model, error) {
	return g.model, nil
}

// CurrentInputs returns no inputs: the model has no joints.
func (g *Gripper) CurrentInputs(context.Context) ([]referenceframe.Input, error) {
	return []referenceframe.Input{}, nil
}

// GoToInputs does nothing: the model has no joints.
func (g *Gripper) GoToInputs(context.Context, ...[]referenceframe.Input) error {
	return nil
}

// Status is the status DoCommand's result.
func (g *Gripper) Status(ctx context.Context) (map[string]interface{}, error) {
	st, err := g.status(ctx)
	if err != nil {
		return nil, err
	}
	out := map[string]interface{}{
		"ready":         st.Ready,
		"moving":        st.Moving || g.opMgr.OpRunning(),
		"holding":       st.Holding,
		"holding_known": st.HoldingKnown,
		"fault":         st.Fault != nil,
		"detail":        st.Detail,
	}
	if st.Fault != nil {
		out["fault_code"] = int(st.Fault.Code)
		out["fault_name"] = st.Fault.Name
	}
	if st.WidthMM != nil {
		out["width_mm"] = *st.WidthMM
	}
	return out, nil
}

// DoCommand runs a diagnostic command, named by the "command" key. The README
// lists the commands.
func (g *Gripper) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	name, _ := cmd["command"].(string)
	ok := map[string]interface{}{}
	switch name {
	case "":
		return nil, errors.New(`the command map needs a "command" key`)
	case "status":
		return g.Status(ctx)
	case "stop":
		return ok, g.Stop(ctx, nil)
	case "acknowledge":
		return ok, g.motion(ctx, g.drv.Acknowledge)
	case "reference":
		return ok, g.motion(ctx, g.drv.Reference)
	case "set_force":
		percent, err := driver.Number(cmd, "percent")
		if err != nil {
			return nil, err
		}
		return ok, g.drv.SetForce(ctx, percent)
	case "set_speed":
		speed, err := driver.Number(cmd, "mm_per_sec")
		if err != nil {
			return nil, err
		}
		return ok, g.drv.SetSpeed(ctx, speed)
	}
	var result map[string]interface{}
	handled := false
	err := g.motion(ctx, func(ctx context.Context) error {
		var err error
		result, handled, err = g.drv.Command(ctx, name, cmd)
		return err
	})
	if !handled {
		return nil, fmt.Errorf("unknown command %q", name)
	}
	return result, err
}

// Close closes the driver's link and sends no command, so the gripper keeps
// its commanded state.
func (g *Gripper) Close(ctx context.Context) error {
	g.opMgr.CancelRunning(ctx)
	return g.drv.Close(ctx)
}

// dioConfig is the digital_io driver's configuration from the attributes. The
// bool attributes that are unset take their defaults: stop_deenergizes,
// assume_held and reset_before_open are true, but reset_before_open is off for
// a gripper with a single signal, which has no error reset.
func dioConfig(c *Config) dio.Config {
	d := c.DigitalIO
	return dio.Config{
		OpenOutput:      d.OpenOutput,
		CloseOutput:     d.CloseOutput,
		OpenSensor:      d.OpenSensor,
		ClosedSensor:    d.ClosedSensor,
		PartSensor:      d.PartSensor,
		OpenTime:        ms(d.OpenTimeMS),
		CloseTime:       ms(d.CloseTimeMS),
		SensorTimeout:   c.timeout(),
		CommandPause:    ms(d.CommandPauseMS),
		ErrorResetPulse: ms(d.ErrorResetPulseMS),
		StopDeenergizes: d.StopDeenergizes == nil || *d.StopDeenergizes,
		AssumeHeld:      d.AssumeHeld == nil || *d.AssumeHeld,
		ResetBeforeOpen: (d.ResetBeforeOpen == nil || *d.ResetBeforeOpen) && !d.SingleSignal,
	}
}
