package modbus_test

import (
	"bytes"
	"context"
	"errors"
	"strings"
	"sync"
	"testing"
	"time"

	"github.com/ashitaka1/viam-schunk-gripper/modbus"
	"github.com/ashitaka1/viam-schunk-gripper/modbus/modbustest"
)

// registers is a block of holding registers that starts at address 0x10.
type registers struct {
	mu   sync.Mutex
	data []byte
}

const base = 0x10

func (r *registers) ReadHolding(address, count uint16) ([]byte, byte) {
	r.mu.Lock()
	defer r.mu.Unlock()
	start := (int(address) - base) * 2
	end := start + 2*int(count)
	if start < 0 || end > len(r.data) {
		return nil, modbus.ExIllegalDataAddress
	}
	return append([]byte{}, r.data[start:end]...), 0
}

func (r *registers) WriteMultiple(address uint16, data []byte) byte {
	r.mu.Lock()
	defer r.mu.Unlock()
	start := (int(address) - base) * 2
	if start < 0 || start+len(data) > len(r.data) {
		return modbus.ExIllegalDataAddress
	}
	copy(r.data[start:], data)
	return 0
}

func startServer(t *testing.T, framing modbus.Framing, unit byte) (*modbustest.Server, *modbus.Client) {
	t.Helper()
	srv, err := modbustest.Start(&registers{data: make([]byte, 16)}, framing, unit)
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(srv.Close)
	client := modbus.NewClient(modbus.DialTCP(srv.Addr(), time.Second), framing, unit, 300*time.Millisecond)
	t.Cleanup(func() { _ = client.Close() })
	return srv, client
}

func TestWriteThenReadInBothFramings(t *testing.T) {
	for name, framing := range map[string]modbus.Framing{"tcp": modbus.FramingTCP, "rtu": modbus.FramingRTU} {
		t.Run(name, func(t *testing.T) {
			_, client := startServer(t, framing, 12)
			ctx := context.Background()
			want := []byte{0xDE, 0xAD, 0xBE, 0xEF}
			if err := client.WriteMultipleRegisters(ctx, base+2, want); err != nil {
				t.Fatal(err)
			}
			got, err := client.ReadHoldingRegisters(ctx, base+2, 2)
			if err != nil {
				t.Fatal(err)
			}
			if !bytes.Equal(got, want) {
				t.Fatalf("read % X, want % X", got, want)
			}
		})
	}
}

func TestExceptionKeepsTheConnection(t *testing.T) {
	_, client := startServer(t, modbus.FramingRTU, 12)
	ctx := context.Background()
	_, err := client.ReadHoldingRegisters(ctx, 0x900, 1)
	var ex *modbus.ExceptionError
	if !errors.As(err, &ex) || ex.Code != modbus.ExIllegalDataAddress {
		t.Fatalf("got %v, want an illegal data address exception", err)
	}
	if _, err := client.ReadHoldingRegisters(ctx, base, 1); err != nil {
		t.Fatalf("read after an exception: %v", err)
	}
}

func TestSilentDeviceTimesOut(t *testing.T) {
	srv, client := startServer(t, modbus.FramingRTU, 12)
	srv.SetSilent(true)
	start := time.Now()
	_, err := client.ReadHoldingRegisters(context.Background(), base, 1)
	if err == nil || !strings.Contains(err.Error(), "no response within the timeout") {
		t.Fatalf("got %v, want a timeout", err)
	}
	if elapsed := time.Since(start); elapsed > 2*time.Second {
		t.Fatalf("the timeout took %v", elapsed)
	}
}

func TestClientReconnectsAfterADroppedConnection(t *testing.T) {
	srv, client := startServer(t, modbus.FramingTCP, 1)
	ctx := context.Background()
	if _, err := client.ReadHoldingRegisters(ctx, base, 1); err != nil {
		t.Fatal(err)
	}
	srv.DropConnections()
	if _, err := client.ReadHoldingRegisters(ctx, base, 1); err == nil {
		t.Fatal("read on a dropped connection succeeded")
	}
	if _, err := client.ReadHoldingRegisters(ctx, base, 1); err != nil {
		t.Fatalf("read after reconnecting: %v", err)
	}
}

func TestRTUIgnoresAnotherDevicesAddress(t *testing.T) {
	srv, _ := startServer(t, modbus.FramingRTU, 12)
	other := modbus.NewClient(modbus.DialTCP(srv.Addr(), time.Second), modbus.FramingRTU, 13, 150*time.Millisecond)
	defer other.Close()
	if _, err := other.ReadHoldingRegisters(context.Background(), base, 1); err == nil {
		t.Fatal("a device with another address answered")
	}
}
