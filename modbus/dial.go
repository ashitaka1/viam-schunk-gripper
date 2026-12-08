package modbus

import (
	"context"
	"fmt"
	"net"
	"time"

	"go.bug.st/serial"
)

// DialTCP returns a Dialer for a TCP socket, for Modbus TCP and for RTU frames
// that a serial server or a tool-communication forwarder passes through.
func DialTCP(address string, connectTimeout time.Duration) Dialer {
	return func(ctx context.Context) (Conn, error) {
		d := net.Dialer{Timeout: connectTimeout}
		conn, err := d.DialContext(ctx, "tcp", address)
		if err != nil {
			return nil, err
		}
		return conn, nil
	}
}

// SerialSettings are the settings of an RS-485 serial port.
type SerialSettings struct {
	Path     string
	BaudRate int
	// Parity is "E", "O" or "N".
	Parity   string
	StopBits int
}

// DialSerial returns a Dialer for a serial port with 8 data bits.
func DialSerial(s SerialSettings) (Dialer, error) {
	mode := &serial.Mode{BaudRate: s.BaudRate, DataBits: 8}
	switch s.Parity {
	case "E":
		mode.Parity = serial.EvenParity
	case "O":
		mode.Parity = serial.OddParity
	case "N":
		mode.Parity = serial.NoParity
	default:
		return nil, fmt.Errorf("modbus: parity %q is not one of E, O, N", s.Parity)
	}
	switch s.StopBits {
	case 1:
		mode.StopBits = serial.OneStopBit
	case 2:
		mode.StopBits = serial.TwoStopBits
	default:
		return nil, fmt.Errorf("modbus: %d stop bits is not 1 or 2", s.StopBits)
	}
	return func(context.Context) (Conn, error) {
		port, err := serial.Open(s.Path, mode)
		if err != nil {
			return nil, err
		}
		return &serialConn{Port: port}, nil
	}, nil
}

type serialConn struct {
	serial.Port
}

// SetReadDeadline turns the deadline into the port's read timeout. The port
// then returns zero bytes when the time passes.
func (s *serialConn) SetReadDeadline(t time.Time) error {
	d := time.Until(t)
	if d < time.Millisecond {
		d = time.Millisecond
	}
	return s.SetReadTimeout(d)
}
