package schunkgripper

import (
	"errors"
	"fmt"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/spatialmath"

	"github.com/ashitaka1/viam-schunk-gripper/driver/egk"
)

// Driver names for the "driver" attribute.
const (
	DriverDigitalIO = "digital_io"
	DriverEGK       = "egk"
)

// Config is the gripper component's attributes. The README describes each one.
type Config struct {
	// Driver selects the control interface: "digital_io" or "egk".
	Driver string `json:"driver"`
	// TimeoutMS bounds every wait for the jaws. The default is 10000.
	TimeoutMS int `json:"timeout_ms,omitempty"`
	// ReferenceOnStart runs the driver's referencing motion when the component
	// starts. Without it, nothing moves until Open or Grab is called.
	ReferenceOnStart bool `json:"reference_on_start,omitempty"`
	// OpenWidthMM is the distance between the fingers' inner faces with the
	// jaws open. The geometry uses it, and the egk driver opens to it.
	OpenWidthMM *float64 `json:"open_width_mm,omitempty"`
	// ClosedWidthMM is the distance between the fingers' inner faces on a
	// gripped part. The egk driver grips at this width when it is set.
	ClosedWidthMM *float64 `json:"closed_width_mm,omitempty"`

	Geometry  *GeometryConfig  `json:"geometry,omitempty"`
	DigitalIO *DigitalIOConfig `json:"digital_io,omitempty"`
	EGK       *EGKConfig       `json:"egk,omitempty"`
}

// GeometryConfig describes the gripper's collision geometry in the gripper
// frame, whose origin is the center between the fingertips, whose Z axis
// points out of the gripper, and whose X axis is the jaw travel axis.
type GeometryConfig struct {
	// BodyMM is the box around the gripper's body, the adapter plate and the
	// cover: X along the jaw travel axis, Z along the gripper's axis. Its far
	// face is FingerLengthMM behind the fingertips.
	BodyMM r3.Vector `json:"body_mm"`
	// FingerLengthMM is a finger's length from the body to its tip.
	FingerLengthMM float64 `json:"finger_length_mm"`
	// FingerWidthMM is a finger's size across the jaw travel axis, along Y.
	FingerWidthMM float64 `json:"finger_width_mm"`
	// FingerThicknessMM is a finger's size along the jaw travel axis.
	FingerThicknessMM float64 `json:"finger_thickness_mm"`
}

// DigitalIOConfig is the digital_io driver's section.
type DigitalIOConfig struct {
	// IO selects where the signals are: "ur" for the arm's control box, or
	// "board" for a Viam board component.
	IO string `json:"io"`
	// Host is the control box's address, for "ur".
	Host       string `json:"host,omitempty"`
	ScriptPort int    `json:"script_port,omitempty"`
	RTDEPort   int    `json:"rtde_port,omitempty"`
	// Board is the board component's name, for "board".
	Board string `json:"board,omitempty"`

	OpenOutput   string `json:"open_output,omitempty"`
	CloseOutput  string `json:"close_output,omitempty"`
	SingleSignal bool   `json:"single_signal,omitempty"`
	OpenSensor   string `json:"open_sensor,omitempty"`
	ClosedSensor string `json:"closed_sensor,omitempty"`
	PartSensor   string `json:"part_sensor,omitempty"`

	OpenTimeMS        int   `json:"open_time_ms,omitempty"`
	CloseTimeMS       int   `json:"close_time_ms,omitempty"`
	CommandPauseMS    int   `json:"command_pause_ms,omitempty"`
	ErrorResetPulseMS int   `json:"error_reset_pulse_ms,omitempty"`
	IOTimeoutMS       int   `json:"io_timeout_ms,omitempty"`
	StopDeenergizes   *bool `json:"stop_deenergizes,omitempty"`
	AssumeHeld        *bool `json:"assume_held,omitempty"`
	ResetBeforeOpen   *bool `json:"reset_before_open,omitempty"`
}

// EGKConfig is the egk driver's section.
type EGKConfig struct {
	// Transport is "modbus_rtu", "modbus_rtu_over_tcp", "modbus_tcp" or "http".
	Transport string `json:"transport"`

	SerialPath string `json:"serial_path,omitempty"`
	BaudRate   int    `json:"baud_rate,omitempty"`
	Parity     string `json:"parity,omitempty"`
	StopBits   int    `json:"stop_bits,omitempty"`
	DeviceID   int    `json:"device_id,omitempty"`

	Host string `json:"host,omitempty"`
	Port int    `json:"port,omitempty"`

	ResponseTimeoutMS int `json:"response_timeout_ms,omitempty"`
	PollIntervalMS    int `json:"poll_interval_ms,omitempty"`

	GripForcePercent    float64 `json:"grip_force_percent,omitempty"`
	GripSpeedMMPerSec   float64 `json:"grip_speed_mm_per_sec,omitempty"`
	OpenSpeedMMPerSec   float64 `json:"open_speed_mm_per_sec,omitempty"`
	PositionOffsetMM    float64 `json:"position_offset_mm,omitempty"`
	UseGPE              *bool   `json:"use_gpe,omitempty"`
	ReleaseBeforeOpen   *bool   `json:"release_before_open,omitempty"`
	AutoAcknowledge     bool    `json:"auto_acknowledge,omitempty"`
	CommandAckTimeoutMS int     `json:"command_ack_timeout_ms,omitempty"`
}

// defaultGripForcePercent is the grip force when the config gives none: half of
// the gripper's nominal force.
const defaultGripForcePercent = 50

// Validate checks the attributes and names the board that the component
// depends on.
func (c *Config) Validate(path string) ([]string, []string, error) {
	fail := func(format string, args ...interface{}) ([]string, []string, error) {
		return nil, nil, fmt.Errorf("%s: %s", path, fmt.Sprintf(format, args...))
	}
	if c.TimeoutMS < 0 {
		return fail("timeout_ms is negative")
	}
	if c.OpenWidthMM != nil && c.ClosedWidthMM != nil && *c.ClosedWidthMM >= *c.OpenWidthMM {
		return fail("closed_width_mm must be less than open_width_mm")
	}
	if g := c.Geometry; g != nil {
		if c.OpenWidthMM == nil {
			return fail("geometry needs open_width_mm, the distance between the open fingers")
		}
		if g.BodyMM.X <= 0 || g.BodyMM.Y <= 0 || g.BodyMM.Z <= 0 {
			return fail("geometry.body_mm needs positive x, y and z")
		}
		if g.FingerLengthMM <= 0 || g.FingerWidthMM <= 0 || g.FingerThicknessMM <= 0 {
			return fail("geometry needs positive finger_length_mm, finger_width_mm and finger_thickness_mm")
		}
	}
	var deps []string
	switch c.Driver {
	case DriverDigitalIO:
		d := c.DigitalIO
		if d == nil {
			return fail(`driver "digital_io" needs the digital_io section`)
		}
		switch d.IO {
		case "ur":
			if d.Host == "" {
				return fail(`digital_io.io "ur" needs host, the control box's address`)
			}
		case "board":
			if d.Board == "" {
				return fail(`digital_io.io "board" needs board, the board component's name`)
			}
			if d.CloseOutput == "" || (d.OpenOutput == "" && !d.SingleSignal) {
				return fail(`digital_io.io "board" needs close_output, and open_output unless single_signal is true`)
			}
			deps = append(deps, d.Board)
		default:
			return fail(`digital_io.io must be "ur" or "board"`)
		}
		if d.SingleSignal && d.OpenOutput != "" {
			return fail("digital_io.single_signal excludes open_output")
		}
		if d.SingleSignal && d.ResetBeforeOpen != nil && *d.ResetBeforeOpen {
			return fail("digital_io.reset_before_open needs two signals: a gripper with a single signal has no error reset")
		}
	case DriverEGK:
		e := c.EGK
		if e == nil {
			return fail(`driver "egk" needs the egk section`)
		}
		if c.ReferenceOnStart {
			return fail("reference_on_start does not apply to the egk driver: these grippers need no referencing")
		}
		switch e.Transport {
		case "modbus_rtu":
			if e.SerialPath == "" {
				return fail(`egk.transport "modbus_rtu" needs serial_path`)
			}
		case "modbus_rtu_over_tcp", "modbus_tcp", "http":
			if e.Host == "" {
				return fail("egk.transport %q needs host", e.Transport)
			}
			if e.Transport != "http" && e.Port == 0 {
				return fail("egk.transport %q needs port", e.Transport)
			}
		default:
			return fail(`egk.transport must be "modbus_rtu", "modbus_rtu_over_tcp", "modbus_tcp" or "http"`)
		}
		if e.GripForcePercent < 0 || e.GripForcePercent > 200 {
			return fail("egk.grip_force_percent must be between 0 and 200")
		}
		if e.DeviceID < 0 || e.DeviceID > 247 {
			return fail("egk.device_id must be between 1 and 247")
		}
	default:
		return fail(`driver must be "digital_io" or "egk"`)
	}
	return deps, nil, nil
}

func (c *Config) timeout() time.Duration {
	if c.TimeoutMS > 0 {
		return time.Duration(c.TimeoutMS) * time.Millisecond
	}
	return 10 * time.Second
}

func ms(v int) time.Duration {
	return time.Duration(v) * time.Millisecond
}

func orDefault[T comparable](v, def T) T {
	var zero T
	if v == zero {
		return def
	}
	return v
}

func (e *EGKConfig) driverConfig(c *Config) egk.Config {
	cfg := egk.Config{
		ForcePercent:      orDefault(e.GripForcePercent, defaultGripForcePercent),
		GripSpeedMMS:      e.GripSpeedMMPerSec,
		OpenSpeedMMS:      e.OpenSpeedMMPerSec,
		UseGPE:            e.UseGPE,
		ReleaseBeforeOpen: e.ReleaseBeforeOpen == nil || *e.ReleaseBeforeOpen,
		AutoAcknowledge:   e.AutoAcknowledge,
		PollInterval:      ms(e.PollIntervalMS),
		AckTimeout:        ms(e.CommandAckTimeoutMS),
		MoveTimeout:       c.timeout(),
	}
	if c.OpenWidthMM != nil {
		p := *c.OpenWidthMM + e.PositionOffsetMM
		cfg.OpenPositionMM = &p
	}
	if c.ClosedWidthMM != nil {
		p := *c.ClosedWidthMM + e.PositionOffsetMM
		cfg.GripPositionMM = &p
	}
	return cfg
}

// geometries builds the body and the two open fingers as boxes in the gripper
// frame.
func (c *Config) geometries(name string) ([]spatialmath.Geometry, error) {
	g := c.Geometry
	if g == nil {
		return nil, nil
	}
	if c.OpenWidthMM == nil {
		return nil, errors.New("geometry needs open_width_mm")
	}
	fingerX := *c.OpenWidthMM/2 + g.FingerThicknessMM/2
	finger := r3.Vector{X: g.FingerThicknessMM, Y: g.FingerWidthMM, Z: g.FingerLengthMM}
	boxes := []struct {
		label  string
		center r3.Vector
		dims   r3.Vector
	}{
		{name + "_body", r3.Vector{Z: -(g.FingerLengthMM + g.BodyMM.Z/2)}, g.BodyMM},
		{name + "_finger_a", r3.Vector{X: fingerX, Z: -g.FingerLengthMM / 2}, finger},
		{name + "_finger_b", r3.Vector{X: -fingerX, Z: -g.FingerLengthMM / 2}, finger},
	}
	var out []spatialmath.Geometry
	for _, b := range boxes {
		box, err := spatialmath.NewBox(spatialmath.NewPoseFromPoint(b.center), b.dims, b.label)
		if err != nil {
			return nil, err
		}
		out = append(out, box)
	}
	return out, nil
}
