package egk_test

import (
	"context"
	"errors"
	"math"
	"net/http/httptest"
	"strings"
	"testing"
	"time"

	"go.viam.com/rdk/logging"

	"github.com/ashitaka1/viam-schunk-gripper/driver"
	"github.com/ashitaka1/viam-schunk-gripper/driver/egk"
	"github.com/ashitaka1/viam-schunk-gripper/driver/egk/egktest"
	"github.com/ashitaka1/viam-schunk-gripper/modbus"
	"github.com/ashitaka1/viam-schunk-gripper/modbus/modbustest"
)

const cube = 29.0

func config() egk.Config {
	return egk.Config{
		ForcePercent:      60,
		ReleaseBeforeOpen: true,
		PollInterval:      5 * time.Millisecond,
		AckTimeout:        500 * time.Millisecond,
		MoveTimeout:       3 * time.Second,
	}
}

// overModbus serves the device on a local Modbus server and returns a driver
// that reaches it in the given framing.
func overModbus(t *testing.T, dev *egktest.Device, framing modbus.Framing, cfg egk.Config) (*egk.Driver, *modbustest.Server) {
	t.Helper()
	srv, err := modbustest.Start(dev, framing, egk.DefaultDeviceID)
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(srv.Close)
	client := modbus.NewClient(modbus.DialTCP(srv.Addr(), time.Second), framing, egk.DefaultDeviceID, 200*time.Millisecond)
	d := egk.New(egk.NewModbusParams(client), cfg, logging.NewTestLogger(t))
	t.Cleanup(func() { _ = d.Close(context.Background()) })
	return d, srv
}

func overHTTP(t *testing.T, dev *egktest.Device, cfg egk.Config) *egk.Driver {
	t.Helper()
	srv := httptest.NewServer(dev)
	t.Cleanup(srv.Close)
	d := egk.New(egk.NewHTTPParams(strings.TrimPrefix(srv.URL, "http://"), time.Second), cfg, logging.NewTestLogger(t))
	t.Cleanup(func() { _ = d.Close(context.Background()) })
	return d
}

func TestGrabAndOpenOverEveryLink(t *testing.T) {
	links := map[string]func(*testing.T, *egktest.Device) *egk.Driver{
		"modbus rtu": func(t *testing.T, dev *egktest.Device) *egk.Driver {
			d, _ := overModbus(t, dev, modbus.FramingRTU, config())
			return d
		},
		"modbus tcp": func(t *testing.T, dev *egktest.Device) *egk.Driver {
			d, _ := overModbus(t, dev, modbus.FramingTCP, config())
			return d
		},
		"http": func(t *testing.T, dev *egktest.Device) *egk.Driver { return overHTTP(t, dev, config()) },
	}
	for name, link := range links {
		t.Run(name, func(t *testing.T) {
			dev := egktest.New()
			dev.PlacePart(cube)
			d := link(t, dev)
			ctx := context.Background()

			held, err := d.Grab(ctx)
			if err != nil || !held {
				t.Fatalf("Grab = %v, %v; want a held part", held, err)
			}
			if got := dev.Position(); got != cube {
				t.Fatalf("jaws at %.2f mm, want them on the %.0f mm part", got, cube)
			}
			st, err := d.Status(ctx)
			if err != nil || !st.Holding || st.Moving || math.Abs(*st.WidthMM-cube) > 0.01 {
				t.Fatalf("Status = %+v, %v; want holding at %.0f mm", st, err, cube)
			}
			if err := d.Open(ctx); err != nil {
				t.Fatal(err)
			}
			if got := dev.Position(); got != egktest.MaxPos {
				t.Fatalf("jaws at %.2f mm after Open, want %.0f", got, egktest.MaxPos)
			}
		})
	}
}

func TestProfinetByteOrder(t *testing.T) {
	dev := egktest.New(egktest.Profinet())
	width := 50.0
	cfg := config()
	cfg.OpenPositionMM = &width
	d := overHTTP(t, dev, cfg)
	if err := d.Open(context.Background()); err != nil {
		t.Fatal(err)
	}
	if got := dev.Position(); got != width {
		t.Fatalf("jaws at %.2f mm, want %.0f", got, width)
	}
}

func TestGrabSendsForceSpeedAndGPE(t *testing.T) {
	dev := egktest.New() // EGK_40_M_B: has GPE, and gets a grip velocity
	dev.PlacePart(cube)
	d, _ := overModbus(t, dev, modbus.FramingRTU, config())
	if _, err := d.Grab(context.Background()); err != nil {
		t.Fatal(err)
	}
	force, velocity, control := dev.LastGrip()
	if force != 60 {
		t.Errorf("force %d %%, want 60", force)
	}
	if want := int32(egktest.MaxGripVel / 2 * 1000); velocity != want {
		t.Errorf("grip velocity %d um/s, want %d", velocity, want)
	}
	if want := uint32(1<<0 | 1<<12 | 1<<31); control != want {
		t.Errorf("control word %#08x, want %#08x", control, want)
	}
}

func TestEGUWithoutGPEGetsNoVelocityAndNoGPEBit(t *testing.T) {
	dev := egktest.New(egktest.ModuleType(7)) // EGU_60_N_B
	dev.PlacePart(cube)
	d, _ := overModbus(t, dev, modbus.FramingRTU, config())
	if _, err := d.Grab(context.Background()); err != nil {
		t.Fatal(err)
	}
	_, velocity, control := dev.LastGrip()
	if velocity != 0 || control != 1<<0|1<<12 {
		t.Fatalf("velocity %d, control %#08x; want 0 and grip without GPE", velocity, control)
	}
}

func TestGripAtPositionReportsAWrongPart(t *testing.T) {
	dev := egktest.New()
	dev.PlacePart(40)
	cfg := config()
	expected := cube
	cfg.GripPositionMM = &expected
	d, _ := overModbus(t, dev, modbus.FramingRTU, cfg)
	held, err := d.Grab(context.Background())
	if err != nil || held {
		t.Fatalf("Grab = %v, %v; want no hold on a part of the wrong width", held, err)
	}
}

func TestStopWithoutMotionSendsNothing(t *testing.T) {
	dev := egktest.New()
	dev.PlacePart(cube)
	d, _ := overModbus(t, dev, modbus.FramingRTU, config())
	ctx := context.Background()
	if _, err := d.Grab(ctx); err != nil {
		t.Fatal(err)
	}
	before := dev.Commands()
	if err := d.Stop(ctx); err != nil {
		t.Fatal(err)
	}
	if dev.Commands() != before {
		t.Fatal("Stop sent a command to a gripper that holds a part")
	}
	if st, _ := d.Status(ctx); !st.Holding {
		t.Fatal("the grip ended")
	}
}

func TestMoveOutsideTheRangeIsRefusedBeforeSending(t *testing.T) {
	dev := egktest.New()
	d, _ := overModbus(t, dev, modbus.FramingRTU, config())
	_, handled, err := d.Command(context.Background(), "move_to", map[string]interface{}{"position_mm": 95.0})
	if !handled || err == nil || !strings.Contains(err.Error(), "outside the gripper's range") {
		t.Fatalf("got %v, want a range error", err)
	}
	if dev.Commands() != 0 {
		t.Fatal("a command reached the gripper")
	}
}

func TestRawRegisterReadAndFastStop(t *testing.T) {
	dev := egktest.New()
	d, _ := overModbus(t, dev, modbus.FramingRTU, config())
	ctx := context.Background()
	res, _, err := d.Command(ctx, "read_registers", map[string]interface{}{"parameter": "0x0500", "count": 1.0})
	if err != nil || res["hex"] != "1200" {
		t.Fatalf("read_registers = %v, %v; want module type 18 as 1200", res, err)
	}
	if _, _, err := d.Command(ctx, "write_registers", map[string]interface{}{"parameter": "0x0540", "hex": "00000000"}); err == nil {
		t.Fatal("write_registers ran without confirm")
	}
	if _, _, err := d.Command(ctx, "fast_stop", nil); err != nil {
		t.Fatal(err)
	}
	st, err := d.Status(ctx)
	if err != nil || st.Fault == nil || st.Fault.Code != 0xD9 {
		t.Fatalf("Status = %+v, %v; want fault ERR_FAST_STOP", st, err)
	}
	var fault *driver.FaultError
	if err := d.Open(ctx); !errors.As(err, &fault) {
		t.Fatalf("Open in the fault state = %v, want the fault", err)
	}
}
