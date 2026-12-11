package dio_test

import (
	"context"
	"errors"
	"strings"
	"sync"
	"testing"
	"time"

	"go.viam.com/rdk/components/board"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/testutils/inject"

	"github.com/ashitaka1/viam-schunk-gripper/driver"
	"github.com/ashitaka1/viam-schunk-gripper/driver/dio"
	"github.com/ashitaka1/viam-schunk-gripper/driver/dio/diotest"
)

const stroke = 150 * time.Millisecond

func twoSignals() dio.Config {
	return dio.Config{
		OpenOutput:      diotest.PinOpen,
		CloseOutput:     diotest.PinClose,
		OpenSensor:      diotest.PinOpenSensor,
		ClosedSensor:    diotest.PinClosedSensor,
		OpenTime:        2 * stroke,
		CloseTime:       2 * stroke,
		SensorTimeout:   time.Second,
		StopDeenergizes: true,
		PollInterval:    2 * time.Millisecond,
	}
}

func newDriver(t *testing.T, io dio.IO, cfg dio.Config) *dio.Driver {
	t.Helper()
	d, err := dio.New(io, cfg, logging.NewTestLogger(t))
	if err != nil {
		t.Fatal(err)
	}
	return d
}

func TestGrabWithAndWithoutAPart(t *testing.T) {
	ctx := context.Background()
	t.Run("with a part the jaws stop short of the closed sensor", func(t *testing.T) {
		g := diotest.NewGripper(stroke, false)
		g.PlacePart(0.4)
		d := newDriver(t, g, twoSignals())
		held, err := d.Grab(ctx)
		if err != nil || !held {
			t.Fatalf("Grab = %v, %v; want a held part", held, err)
		}
		if open, closing := g.Outputs(); open || !closing {
			t.Fatalf("outputs open=%v close=%v after Grab; the close signal must stay high to hold", open, closing)
		}
		st, err := d.Status(ctx)
		if err != nil || !st.Holding || !st.HoldingKnown {
			t.Fatalf("Status = %+v, %v; want holding", st, err)
		}
	})
	t.Run("without a part the closed sensor ends the wait early", func(t *testing.T) {
		g := diotest.NewGripper(stroke, false)
		cfg := twoSignals()
		cfg.CloseTime = 5 * time.Second
		d := newDriver(t, g, cfg)
		start := time.Now()
		held, err := d.Grab(ctx)
		if err != nil || held {
			t.Fatalf("Grab = %v, %v; want no part", held, err)
		}
		if time.Since(start) > time.Second {
			t.Fatal("Grab waited the whole close time although the closed sensor was active")
		}
	})
	if t.Failed() {
		return
	}
	t.Run("the two signals are never high together", func(t *testing.T) {
		g := diotest.NewGripper(stroke, false)
		d := newDriver(t, g, twoSignals())
		for i := 0; i < 2; i++ {
			if _, err := d.Grab(ctx); err != nil {
				t.Fatal(err)
			}
			if err := d.Open(ctx); err != nil {
				t.Fatal(err)
			}
		}
		if g.SawBothHigh() {
			t.Fatal("both signals were high together, which is the gripper's error reset")
		}
	})
}

func TestPartSensorDecidesWhenConfigured(t *testing.T) {
	g := diotest.NewGripper(stroke, false)
	g.PlacePart(0.4)
	cfg := twoSignals()
	cfg.ClosedSensor = ""
	cfg.PartSensor = diotest.PinPartSensor
	d := newDriver(t, g, cfg)
	held, err := d.Grab(context.Background())
	if err != nil || !held {
		t.Fatalf("Grab = %v, %v; want a held part", held, err)
	}
}

func TestWithoutSensorsGrabWaitsTheCloseTimeAndAssumes(t *testing.T) {
	g := diotest.NewGripper(stroke, false)
	cfg := twoSignals()
	cfg.OpenSensor, cfg.ClosedSensor = "", ""
	cfg.AssumeHeld = true
	d := newDriver(t, g, cfg)
	ctx := context.Background()
	start := time.Now()
	held, err := d.Grab(ctx)
	if err != nil || !held {
		t.Fatalf("Grab = %v, %v; want the assumed hold", held, err)
	}
	if time.Since(start) < cfg.CloseTime {
		t.Fatal("Grab returned before the close time")
	}
	if st, _ := d.Status(ctx); st.HoldingKnown {
		t.Fatal("Status claims to know about a part without a sensor")
	}
	start = time.Now()
	if err := d.Open(ctx); err != nil {
		t.Fatal(err)
	}
	if time.Since(start) < cfg.OpenTime || g.Position() != 1 {
		t.Fatalf("Open returned after %v with the jaws at %.2f", time.Since(start), g.Position())
	}
}

func TestActiveLowSensor(t *testing.T) {
	g := diotest.NewGripper(stroke, false)
	cfg := twoSignals()
	cfg.ClosedSensor = "!" + diotest.PinClosedSensor
	d := newDriver(t, g, cfg)
	// The jaws are open, so the closed sensor's level is low, which an
	// active-low sensor reports as active.
	st, err := d.Status(context.Background())
	if err != nil || st.Detail["closed_sensor"] != true {
		t.Fatalf("Status = %+v, %v; want the inverted closed sensor active", st, err)
	}
}

func TestSingleValveGripper(t *testing.T) {
	g := diotest.NewGripper(stroke, true)
	cfg := twoSignals()
	cfg.OpenOutput = ""
	d := newDriver(t, g, cfg)
	ctx := context.Background()
	if held, err := d.Grab(ctx); err != nil || held {
		t.Fatalf("Grab = %v, %v", held, err)
	}
	if g.Position() > 0.02 {
		t.Fatalf("jaws at %.2f, want closed", g.Position())
	}
	if err := d.Open(ctx); err != nil {
		t.Fatal(err)
	}
	if err := d.Acknowledge(ctx); !errors.Is(err, driver.ErrUnsupported) {
		t.Fatalf("Acknowledge = %v, want unsupported", err)
	}
}

func TestStopMidMoveDeenergizesAndStopWhileHoldingDoesNot(t *testing.T) {
	g := diotest.NewGripper(time.Second, false)
	g.PlacePart(0.2)
	cfg := twoSignals()
	cfg.CloseTime = 3 * time.Second
	d := newDriver(t, g, cfg)
	ctx := context.Background()

	var wg sync.WaitGroup
	var grabErr error
	wg.Add(1)
	go func() {
		defer wg.Done()
		_, grabErr = d.Grab(ctx)
	}()
	time.Sleep(200 * time.Millisecond)
	if err := d.Stop(ctx); err != nil {
		t.Fatal(err)
	}
	wg.Wait()
	if grabErr == nil || !strings.Contains(grabErr.Error(), "replaced") {
		t.Fatalf("Grab = %v, want it ended by the stop", grabErr)
	}
	if open, closing := g.Outputs(); open || closing {
		t.Fatal("an output is still high after Stop")
	}
	pos := g.Position()
	if pos < 0.5 || pos > 0.95 {
		t.Fatalf("jaws at %.2f, want them stopped part of the way", pos)
	}

	if _, err := d.Grab(ctx); err != nil {
		t.Fatal(err)
	}
	sets := g.Sets()
	if err := d.Stop(ctx); err != nil {
		t.Fatal(err)
	}
	if g.Sets() != sets {
		t.Fatal("Stop changed an output while the gripper held a part")
	}
}

func TestOpenTimesOutWhenTheSensorStaysInactive(t *testing.T) {
	g := diotest.NewGripper(stroke, false)
	cfg := twoSignals()
	// Read active low, the open sensor of open jaws never becomes active.
	cfg.OpenSensor = "!" + diotest.PinOpenSensor
	cfg.SensorTimeout = 100 * time.Millisecond
	d := newDriver(t, g, cfg)
	err := d.Open(context.Background())
	if err == nil || !strings.Contains(err.Error(), "open sensor was not active") {
		t.Fatalf("Open = %v, want a sensor timeout", err)
	}
}

func TestAcknowledgePulsesBothSignals(t *testing.T) {
	g := diotest.NewGripper(stroke, false)
	d := newDriver(t, g, twoSignals())
	if err := d.Acknowledge(context.Background()); err != nil {
		t.Fatal(err)
	}
	if !g.SawBothHigh() {
		t.Fatal("the error reset did not set both signals high")
	}
	if open, closing := g.Outputs(); open || closing {
		t.Fatal("an output is still high after the error reset")
	}
}

func TestIOErrorAndRecovery(t *testing.T) {
	g := diotest.NewGripper(stroke, false)
	d := newDriver(t, g, twoSignals())
	ctx := context.Background()
	g.Fail(diotest.ErrLinkDown)
	if err := d.Open(ctx); !errors.Is(err, diotest.ErrLinkDown) {
		t.Fatalf("Open = %v, want the link error", err)
	}
	g.Fail(nil)
	if err := d.Open(ctx); err != nil {
		t.Fatalf("Open after the link returned: %v", err)
	}
}

func urDriver(t *testing.T, g *diotest.Gripper) (*dio.Driver, *diotest.URBox) {
	t.Helper()
	box, err := diotest.StartURBox(g)
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(box.Close)
	io := dio.NewURIO("127.0.0.1", box.ScriptPort(), box.RTDEPort(), 500*time.Millisecond)
	cfg := twoSignals()
	cfg.OpenOutput, cfg.CloseOutput = "TO0", "TO1"
	cfg.OpenSensor, cfg.ClosedSensor = "TI0", "TI1"
	d := newDriver(t, io, cfg)
	t.Cleanup(func() { _ = d.Close(context.Background()) })
	return d, box
}

func TestURControlBoxGrabOpenWithSecondaryPrograms(t *testing.T) {
	g := diotest.NewGripper(stroke, false)
	g.PlacePart(0.4)
	d, box := urDriver(t, g)
	ctx := context.Background()
	held, err := d.Grab(ctx)
	if err != nil || !held {
		t.Fatalf("Grab = %v, %v; want a held part", held, err)
	}
	if err := d.Open(ctx); err != nil {
		t.Fatal(err)
	}
	if g.Position() < 0.98 {
		t.Fatalf("jaws at %.2f, want open", g.Position())
	}
	if box.ProgramStopped() {
		t.Fatal("a script that is not a secondary program reached the control box")
	}
	want := "sec schunk_gripper_io():\n  set_tool_digital_out(1, True)\nend\n"
	if scripts := box.Scripts(); len(scripts) < 2 || scripts[1] != want {
		t.Fatalf("scripts %q; want the second to be %q", scripts, want)
	}
	st, err := d.Status(ctx)
	if err != nil || st.Detail["tool_output_voltage"] != 24 {
		t.Fatalf("Status = %+v, %v; want the tool voltage", st, err)
	}
}

func TestURControlBoxInLocalModeFailsTheWrite(t *testing.T) {
	g := diotest.NewGripper(stroke, false)
	d, box := urDriver(t, g)
	box.SetLocalMode(true)
	_, err := d.Grab(context.Background())
	if err == nil || !strings.Contains(err.Error(), "Remote Control") {
		t.Fatalf("Grab = %v, want an error that names Remote Control mode", err)
	}
}

func TestURControlBoxReconnect(t *testing.T) {
	g := diotest.NewGripper(stroke, false)
	d, box := urDriver(t, g)
	ctx := context.Background()
	if err := d.Open(ctx); err != nil {
		t.Fatal(err)
	}
	box.DropConnections()
	time.Sleep(50 * time.Millisecond)
	if held, err := d.Grab(ctx); err != nil || held {
		t.Fatalf("Grab after the RTDE link dropped = %v, %v", held, err)
	}
}

func TestBoardIO(t *testing.T) {
	g := diotest.NewGripper(stroke, false)
	b := &inject.Board{}
	b.GPIOPinByNameFunc = func(name string) (board.GPIOPin, error) {
		return &inject.GPIOPin{
			SetFunc: func(ctx context.Context, high bool, _ map[string]interface{}) error {
				return g.SetOutput(ctx, name, high)
			},
			GetFunc: func(ctx context.Context, _ map[string]interface{}) (bool, error) {
				if name == diotest.PinOpen || name == diotest.PinClose {
					return g.ReadOutput(ctx, name)
				}
				return g.ReadInput(ctx, name)
			},
		}, nil
	}
	d := newDriver(t, dio.NewBoardIO(b), twoSignals())
	ctx := context.Background()
	if held, err := d.Grab(ctx); err != nil || held {
		t.Fatalf("Grab = %v, %v", held, err)
	}
	if err := d.Open(ctx); err != nil {
		t.Fatal(err)
	}
	if g.Position() < 0.98 {
		t.Fatalf("jaws at %.2f, want open", g.Position())
	}
}

func TestOpenSendsTheErrorResetFirstWhenConfigured(t *testing.T) {
	ctx := context.Background()
	t.Run("with reset_before_open the reset comes before the open command", func(t *testing.T) {
		g := diotest.NewGripper(stroke, false)
		cfg := twoSignals()
		cfg.ResetBeforeOpen = true
		d := newDriver(t, g, cfg)
		if _, err := d.Grab(ctx); err != nil {
			t.Fatal(err)
		}
		if err := d.Open(ctx); err != nil {
			t.Fatal(err)
		}
		if !g.SawBothHigh() {
			t.Fatal("Open sent no error reset before opening")
		}
		if open, closing := g.Outputs(); !open || closing {
			t.Fatalf("outputs open=%v close=%v after Open; want open high and close low", open, closing)
		}
		if open, _, _ := g.Sensors(); !open {
			t.Fatalf("the open sensor is not active after Open; jaws at %.2f", g.Position())
		}
	})
	t.Run("without it Open never sets both signals high", func(t *testing.T) {
		g := diotest.NewGripper(stroke, false)
		d := newDriver(t, g, twoSignals())
		if _, err := d.Grab(ctx); err != nil {
			t.Fatal(err)
		}
		if err := d.Open(ctx); err != nil {
			t.Fatal(err)
		}
		if g.SawBothHigh() {
			t.Fatal("Open sent the error reset with reset_before_open off")
		}
	})
}
