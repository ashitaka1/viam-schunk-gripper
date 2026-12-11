package schunkgripper

import (
	"context"
	"errors"
	"strings"
	"sync"
	"testing"
	"time"

	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"

	"github.com/ashitaka1/viam-schunk-gripper/driver"
	"github.com/ashitaka1/viam-schunk-gripper/driver/dio"
	"github.com/ashitaka1/viam-schunk-gripper/driver/dio/diotest"
	"github.com/ashitaka1/viam-schunk-gripper/driver/egk"
	"github.com/ashitaka1/viam-schunk-gripper/driver/egk/egktest"
	"github.com/ashitaka1/viam-schunk-gripper/modbus"
	"github.com/ashitaka1/viam-schunk-gripper/modbus/modbustest"
)

var name = gripper.Named("gripper")

// egkRig is a gripper component over the egk driver, a Modbus RTU link, and a
// simulated EGK.
type egkRig struct {
	g   *Gripper
	dev *egktest.Device
	srv *modbustest.Server
}

func newEGKRig(t *testing.T, timeout time.Duration, tune func(*egk.Config), opts ...egktest.Option) *egkRig {
	t.Helper()
	dev := egktest.New(opts...)
	srv, err := modbustest.Start(dev, modbus.FramingRTU, egk.DefaultDeviceID)
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(srv.Close)
	client := modbus.NewClient(modbus.DialTCP(srv.Addr(), time.Second), modbus.FramingRTU, egk.DefaultDeviceID, 200*time.Millisecond)
	cfg := egk.Config{
		ForcePercent:      50,
		ReleaseBeforeOpen: true,
		PollInterval:      5 * time.Millisecond,
		AckTimeout:        500 * time.Millisecond,
		MoveTimeout:       timeout,
	}
	if tune != nil {
		tune(&cfg)
	}
	logger := logging.NewTestLogger(t)
	g, err := New(context.Background(), name, &Config{Driver: DriverEGK, TimeoutMS: int(timeout.Milliseconds())},
		egk.New(egk.NewModbusParams(client), cfg, logger), logger)
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(func() { _ = g.Close(context.Background()) })
	return &egkRig{g: g, dev: dev, srv: srv}
}

// dioRig is a gripper component over the digital_io driver, the simulated
// control box of a Universal Robots arm, and a simulated EGP-C.
type dioRig struct {
	g   *Gripper
	sim *diotest.Gripper
	box *diotest.URBox
}

func newDIORig(t *testing.T, stroke, timeout time.Duration, tune func(*dio.Config)) *dioRig {
	t.Helper()
	sim := diotest.NewGripper(stroke, false)
	box, err := diotest.StartURBox(sim)
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(box.Close)
	cfg := dio.Config{
		OpenOutput: "TO0", CloseOutput: "TO1", OpenSensor: "TI0", ClosedSensor: "TI1",
		OpenTime: 2 * stroke, CloseTime: 2 * stroke, SensorTimeout: timeout,
		StopDeenergizes: true, PollInterval: 2 * time.Millisecond,
	}
	if tune != nil {
		tune(&cfg)
	}
	logger := logging.NewTestLogger(t)
	drv, err := dio.New(dio.NewURIO("127.0.0.1", box.ScriptPort(), box.RTDEPort(), 500*time.Millisecond), cfg, logger)
	if err != nil {
		t.Fatal(err)
	}
	g, err := New(context.Background(), name, &Config{Driver: DriverDigitalIO, TimeoutMS: int(timeout.Milliseconds())}, drv, logger)
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(func() { _ = g.Close(context.Background()) })
	return &dioRig{g: g, sim: sim, box: box}
}

const stroke = 150 * time.Millisecond

func TestNothingMovesAtStart(t *testing.T) {
	e := newEGKRig(t, time.Second, nil)
	if e.dev.Commands() != 0 {
		t.Fatalf("the component sent %d commands to the EGK at start", e.dev.Commands())
	}
	d := newDIORig(t, stroke, time.Second, nil)
	if d.sim.Sets() != 0 || len(d.box.Scripts()) != 0 {
		t.Fatal("the component changed an output at start")
	}
}

func TestOpenGrabAndHoldThroughTheAPI(t *testing.T) {
	ctx := context.Background()
	check := func(t *testing.T, g *Gripper, wantHeld bool) {
		t.Helper()
		held, err := g.Grab(ctx, nil)
		if err != nil || held != wantHeld {
			t.Fatalf("Grab = %v, %v; want %v", held, err, wantHeld)
		}
		hs, err := g.IsHoldingSomething(ctx, nil)
		if err != nil || hs.IsHoldingSomething != wantHeld {
			t.Fatalf("IsHoldingSomething = %+v, %v; want %v", hs, err, wantHeld)
		}
		if moving, err := g.IsMoving(ctx); err != nil || moving {
			t.Fatalf("IsMoving = %v, %v after Grab", moving, err)
		}
		// viam-server calls Stop when the session of the client that called
		// Grab ends. The grip must outlast it.
		if err := g.Stop(ctx, nil); err != nil {
			t.Fatal(err)
		}
		if hs, _ := g.IsHoldingSomething(ctx, nil); hs.IsHoldingSomething != wantHeld {
			t.Fatal("Stop after Grab changed the grip")
		}
		if err := g.Open(ctx, nil); err != nil {
			t.Fatal(err)
		}
		if hs, _ := g.IsHoldingSomething(ctx, nil); hs.IsHoldingSomething {
			t.Fatal("holding after Open")
		}
	}
	t.Run("egk with a part", func(t *testing.T) {
		r := newEGKRig(t, 3*time.Second, nil)
		r.dev.PlacePart(29)
		check(t, r.g, true)
		if r.dev.Position() != egktest.MaxPos {
			t.Fatalf("jaws at %.1f mm after Open", r.dev.Position())
		}
	})
	t.Run("egk without a part", func(t *testing.T) {
		check(t, newEGKRig(t, 3*time.Second, nil).g, false)
	})
	t.Run("digital io with a part", func(t *testing.T) {
		r := newDIORig(t, stroke, 3*time.Second, nil)
		r.sim.PlacePart(0.4)
		check(t, r.g, true)
		if r.sim.Position() < 0.98 {
			t.Fatalf("jaws at %.2f after Open", r.sim.Position())
		}
	})
	t.Run("digital io without a part", func(t *testing.T) {
		check(t, newDIORig(t, stroke, 3*time.Second, nil).g, false)
	})
}

// stopMidMove starts Grab, stops it part of the way, and returns Grab's error.
func stopMidMove(t *testing.T, g *Gripper) error {
	t.Helper()
	ctx := context.Background()
	var wg sync.WaitGroup
	var grabErr error
	wg.Add(1)
	go func() {
		defer wg.Done()
		_, grabErr = g.Grab(ctx, nil)
	}()
	time.Sleep(300 * time.Millisecond)
	if moving, err := g.IsMoving(ctx); err != nil || !moving {
		t.Fatalf("IsMoving = %v, %v during Grab", moving, err)
	}
	if err := g.Stop(ctx, nil); err != nil {
		t.Fatal(err)
	}
	wg.Wait()
	if grabErr == nil {
		t.Fatal("Grab returned no error after Stop")
	}
	return grabErr
}

func TestStopMidMove(t *testing.T) {
	t.Run("egk", func(t *testing.T) {
		r := newEGKRig(t, 10*time.Second, func(c *egk.Config) { c.GripSpeedMMS = 20 })
		stopMidMove(t, r.g)
		time.Sleep(50 * time.Millisecond)
		pos := r.dev.Position()
		if r.dev.Moving() || pos > 79 || pos < 60 {
			t.Fatalf("jaws moving=%v at %.1f mm; want them stopped part of the way", r.dev.Moving(), pos)
		}
		if _, _, control := r.dev.LastGrip(); control&(1<<1) == 0 {
			t.Fatalf("the last control word %#08x has no stop bit", control)
		}
	})
	t.Run("digital io", func(t *testing.T) {
		r := newDIORig(t, 2*time.Second, 10*time.Second, func(c *dio.Config) { c.CloseTime = 5 * time.Second })
		stopMidMove(t, r.g)
		if open, closing := r.sim.Outputs(); open || closing {
			t.Fatal("an output is still high after Stop")
		}
		if pos := r.sim.Position(); pos < 0.5 || pos > 0.95 {
			t.Fatalf("jaws at %.2f; want them stopped part of the way", pos)
		}
	})
}

func TestFaultAndClear(t *testing.T) {
	ctx := context.Background()
	t.Run("egk reports the fault and acknowledge clears it", func(t *testing.T) {
		r := newEGKRig(t, 3*time.Second, nil, egktest.PowerOnFault())
		var fault *driver.FaultError
		if _, err := r.g.Grab(ctx, nil); !errors.As(err, &fault) || fault.Code != 0xEF || fault.Name != "ERR_COMM_LOST" {
			t.Fatalf("Grab = %v; want fault 0xEF ERR_COMM_LOST", err)
		}
		st, err := r.g.DoCommand(ctx, map[string]interface{}{"command": "status"})
		if err != nil || st["fault"] != true || st["fault_code"] != 0xEF {
			t.Fatalf("status = %v, %v; want the fault", st, err)
		}
		if _, err := r.g.DoCommand(ctx, map[string]interface{}{"command": "acknowledge"}); err != nil {
			t.Fatal(err)
		}
		if _, err := r.g.Grab(ctx, nil); err != nil {
			t.Fatalf("Grab after acknowledge: %v", err)
		}
	})
	t.Run("egk fault during a move ends the wait", func(t *testing.T) {
		r := newEGKRig(t, 10*time.Second, func(c *egk.Config) { c.GripSpeedMMS = 20 })
		go func() {
			time.Sleep(200 * time.Millisecond)
			r.dev.InjectFault(0xF4)
		}()
		var fault *driver.FaultError
		if _, err := r.g.Grab(ctx, nil); !errors.As(err, &fault) || fault.Name != "ERR_MOVE_BLOCKED" {
			t.Fatalf("Grab = %v; want fault ERR_MOVE_BLOCKED", err)
		}
	})
	t.Run("egk auto acknowledge", func(t *testing.T) {
		r := newEGKRig(t, 3*time.Second, func(c *egk.Config) { c.AutoAcknowledge = true }, egktest.PowerOnFault())
		if err := r.g.Open(ctx, nil); err != nil {
			t.Fatalf("Open with auto_acknowledge: %v", err)
		}
	})
	t.Run("digital io acknowledge pulses both signals", func(t *testing.T) {
		r := newDIORig(t, stroke, 3*time.Second, nil)
		if _, err := r.g.DoCommand(ctx, map[string]interface{}{"command": "acknowledge"}); err != nil {
			t.Fatal(err)
		}
		if !r.sim.SawBothHigh() {
			t.Fatal("the error reset did not set both signals high")
		}
	})
}

func TestTimeout(t *testing.T) {
	ctx := context.Background()
	t.Run("egk jaws that never arrive", func(t *testing.T) {
		r := newEGKRig(t, 300*time.Millisecond, nil)
		r.dev.Jam(true)
		start := time.Now()
		_, err := r.g.Grab(ctx, nil)
		if err == nil || !strings.Contains(err.Error(), "did not finish within") {
			t.Fatalf("Grab = %v; want a timeout", err)
		}
		if time.Since(start) > 2*time.Second {
			t.Fatalf("the timeout took %v", time.Since(start))
		}
	})
	t.Run("egk device that stops answering", func(t *testing.T) {
		r := newEGKRig(t, time.Second, nil)
		r.srv.SetSilent(true)
		if err := r.g.Open(ctx, nil); err == nil || !strings.Contains(err.Error(), "no response within the timeout") {
			t.Fatalf("Open = %v; want a response timeout", err)
		}
		r.srv.SetSilent(false)
		if err := r.g.Open(ctx, nil); err != nil {
			t.Fatalf("Open after the device answers again: %v", err)
		}
	})
	t.Run("digital io open sensor that stays inactive", func(t *testing.T) {
		r := newDIORig(t, time.Hour, 300*time.Millisecond, func(c *dio.Config) { c.OpenSensor = "TI1" })
		err := r.g.Open(ctx, nil)
		if err == nil || !strings.Contains(err.Error(), "open sensor was not active") {
			t.Fatalf("Open = %v; want a sensor timeout", err)
		}
	})
}

func TestReconnect(t *testing.T) {
	ctx := context.Background()
	t.Run("egk", func(t *testing.T) {
		r := newEGKRig(t, 3*time.Second, nil)
		r.dev.PlacePart(29)
		if _, err := r.g.Grab(ctx, nil); err != nil {
			t.Fatal(err)
		}
		r.srv.DropConnections()
		hs, err := r.g.IsHoldingSomething(ctx, nil)
		if err != nil || !hs.IsHoldingSomething {
			t.Fatalf("IsHoldingSomething after the link dropped = %+v, %v; the grip is latched in the gripper", hs, err)
		}
		if err := r.g.Open(ctx, nil); err != nil {
			t.Fatal(err)
		}
	})
	t.Run("digital io", func(t *testing.T) {
		r := newDIORig(t, stroke, 3*time.Second, nil)
		r.sim.PlacePart(0.4)
		if _, err := r.g.Grab(ctx, nil); err != nil {
			t.Fatal(err)
		}
		r.box.DropConnections()
		time.Sleep(50 * time.Millisecond)
		if _, closing := r.sim.Outputs(); !closing {
			t.Fatal("the close signal dropped with the link")
		}
		if err := r.g.Open(ctx, nil); err != nil {
			t.Fatal(err)
		}
	})
}

func TestCloseLeavesTheGrip(t *testing.T) {
	ctx := context.Background()
	e := newEGKRig(t, 3*time.Second, nil)
	e.dev.PlacePart(29)
	if _, err := e.g.Grab(ctx, nil); err != nil {
		t.Fatal(err)
	}
	commands := e.dev.Commands()
	if err := e.g.Close(ctx); err != nil {
		t.Fatal(err)
	}
	if e.dev.Commands() != commands || e.dev.Position() != 29 {
		t.Fatal("Close sent a command to the EGK")
	}

	d := newDIORig(t, stroke, 3*time.Second, nil)
	d.sim.PlacePart(0.4)
	if _, err := d.g.Grab(ctx, nil); err != nil {
		t.Fatal(err)
	}
	if err := d.g.Close(ctx); err != nil {
		t.Fatal(err)
	}
	if _, closing := d.sim.Outputs(); !closing {
		t.Fatal("Close dropped the close signal")
	}
}

func TestDoCommands(t *testing.T) {
	ctx := context.Background()
	r := newEGKRig(t, 3*time.Second, nil)
	do := func(cmd map[string]interface{}) (map[string]interface{}, error) { return r.g.DoCommand(ctx, cmd) }

	if _, err := do(map[string]interface{}{"command": "set_force", "percent": 80.0}); err != nil {
		t.Fatal(err)
	}
	if _, err := do(map[string]interface{}{"command": "set_speed", "mm_per_sec": 100.0}); err != nil {
		t.Fatal(err)
	}
	r.dev.PlacePart(29)
	if _, err := r.g.Grab(ctx, nil); err != nil {
		t.Fatal(err)
	}
	if force, velocity, _ := r.dev.LastGrip(); force != 80 || velocity != 100000 {
		t.Fatalf("grip with force %d %% at %d um/s; want 80 and 100000", force, velocity)
	}
	if _, err := do(map[string]interface{}{"command": "move_relative", "delta_mm": 2.0}); err != nil {
		t.Fatal(err)
	}
	if got := r.dev.Position(); got != 31 {
		t.Fatalf("jaws at %.1f mm after a 2 mm relative move from 29", got)
	}
	if _, err := do(map[string]interface{}{"command": "reference"}); !errors.Is(err, driver.ErrUnsupported) {
		t.Fatalf("reference = %v; want unsupported", err)
	}
	if _, err := do(map[string]interface{}{"command": "dance"}); err == nil || !strings.Contains(err.Error(), "unknown command") {
		t.Fatalf("unknown command = %v", err)
	}
	if _, err := do(map[string]interface{}{"command": "set_force", "percent": 0.0}); err == nil {
		t.Fatal("set_force accepted 0 %")
	}

	d := newDIORig(t, stroke, 3*time.Second, nil)
	if _, err := d.g.DoCommand(ctx, map[string]interface{}{"command": "set_force", "percent": 50.0}); !errors.Is(err, driver.ErrUnsupported) {
		t.Fatalf("digital io set_force = %v; want unsupported", err)
	}
	res, err := d.g.DoCommand(ctx, map[string]interface{}{"command": "read_input", "pin": "TI0"})
	if err != nil || res["high"] != true {
		t.Fatalf("read_input TI0 = %v, %v; want the open sensor high", res, err)
	}
	if _, err := d.g.DoCommand(ctx, map[string]interface{}{"command": "reference"}); err != nil {
		t.Fatalf("digital io reference: %v", err)
	}
}

func TestReferenceOnStartMovesOnlyWhenAsked(t *testing.T) {
	sim := diotest.NewGripper(stroke, false)
	cfg := dio.Config{OpenOutput: diotest.PinOpen, CloseOutput: diotest.PinClose, OpenSensor: diotest.PinOpenSensor, PollInterval: 2 * time.Millisecond}
	logger := logging.NewTestLogger(t)
	drv, err := dio.New(sim, cfg, logger)
	if err != nil {
		t.Fatal(err)
	}
	g, err := New(context.Background(), name, &Config{Driver: DriverDigitalIO, ReferenceOnStart: true}, drv, logger)
	if err != nil {
		t.Fatal(err)
	}
	defer g.Close(context.Background())
	if open, _ := sim.Outputs(); !open {
		t.Fatal("reference_on_start did not open the gripper")
	}
}

func TestGeometryEnclosesBodyAndOpenFingers(t *testing.T) {
	open := 40.0
	c := &Config{Driver: DriverDigitalIO, OpenWidthMM: &open, Geometry: &GeometryConfig{
		FingerLengthMM: 50, FingerWidthMM: 20, FingerThicknessMM: 8,
	}}
	c.Geometry.BodyMM.X, c.Geometry.BodyMM.Y, c.Geometry.BodyMM.Z = 94, 90, 135
	sim := diotest.NewGripper(stroke, false)
	logger := logging.NewTestLogger(t)
	drv, _ := dio.New(sim, dio.Config{CloseOutput: diotest.PinClose, OpenOutput: diotest.PinOpen}, logger)
	g, err := New(context.Background(), name, c, drv, logger)
	if err != nil {
		t.Fatal(err)
	}
	geoms, err := g.Geometries(context.Background(), nil)
	if err != nil || len(geoms) != 3 {
		t.Fatalf("Geometries = %d, %v; want body and two fingers", len(geoms), err)
	}
	body, a, b := geoms[0].Pose().Point(), geoms[1].Pose().Point(), geoms[2].Pose().Point()
	if body.Z != -(50 + 135.0/2) {
		t.Errorf("body center z %.1f; want it behind the fingers", body.Z)
	}
	if a.X != 24 || b.X != -24 || a.Z != -25 {
		t.Errorf("finger centers %v and %v; want x = +-24 (half the open width plus half a finger), z = -25", a, b)
	}
	model, err := g.Kinematics(context.Background())
	if err != nil || len(model.DoF()) != 0 {
		t.Fatalf("Kinematics = %v, %v; want a model without joints", model, err)
	}
}

func TestValidate(t *testing.T) {
	yes := true
	tests := []struct {
		name string
		c    Config
		want string
		deps []string
	}{
		{"no driver", Config{}, `driver must be`, nil},
		{"ur without host", Config{Driver: DriverDigitalIO, DigitalIO: &DigitalIOConfig{IO: "ur"}}, "needs host", nil},
		{"ur", Config{Driver: DriverDigitalIO, DigitalIO: &DigitalIOConfig{IO: "ur", Host: "arm.local"}}, "", nil},
		{"board", Config{Driver: DriverDigitalIO, DigitalIO: &DigitalIOConfig{IO: "board", Board: "io", OpenOutput: "1", CloseOutput: "2"}}, "", []string{"io"}},
		{"board without outputs", Config{Driver: DriverDigitalIO, DigitalIO: &DigitalIOConfig{IO: "board", Board: "io"}}, "needs close_output", nil},
		{"egk rtu without path", Config{Driver: DriverEGK, EGK: &EGKConfig{Transport: "modbus_rtu"}}, "needs serial_path", nil},
		{"egk rtu", Config{Driver: DriverEGK, EGK: &EGKConfig{Transport: "modbus_rtu", SerialPath: "/dev/ttyUSB0"}}, "", nil},
		{"egk reference", Config{Driver: DriverEGK, ReferenceOnStart: true, EGK: &EGKConfig{Transport: "http", Host: "g"}}, "need no referencing", nil},
		{"reset before open on a single signal", Config{Driver: DriverDigitalIO, DigitalIO: &DigitalIOConfig{IO: "ur", Host: "arm.local", SingleSignal: true, ResetBeforeOpen: &yes}}, "needs two signals", nil},
	}
	for _, tt := range tests {
		t.Run(tt.name, func(t *testing.T) {
			deps, _, err := tt.c.Validate("gripper")
			if tt.want == "" && err != nil || tt.want != "" && (err == nil || !strings.Contains(err.Error(), tt.want)) {
				t.Fatalf("Validate = %v; want %q", err, tt.want)
			}
			if strings.Join(deps, ",") != strings.Join(tt.deps, ",") {
				t.Fatalf("dependencies %v; want %v", deps, tt.deps)
			}
		})
	}
}

func TestResetBeforeOpenDefaults(t *testing.T) {
	no := false
	tests := []struct {
		name string
		d    DigitalIOConfig
		want bool
	}{
		{"unset on two signals", DigitalIOConfig{IO: "ur", Host: "arm.local"}, true},
		{"set false", DigitalIOConfig{IO: "ur", Host: "arm.local", ResetBeforeOpen: &no}, false},
		{"unset on a single signal", DigitalIOConfig{IO: "ur", Host: "arm.local", SingleSignal: true}, false},
	}
	for _, tt := range tests {
		t.Run(tt.name, func(t *testing.T) {
			d := tt.d
			if got := dioConfig(&Config{Driver: DriverDigitalIO, DigitalIO: &d}).ResetBeforeOpen; got != tt.want {
				t.Fatalf("ResetBeforeOpen = %v; want %v", got, tt.want)
			}
		})
	}
}
