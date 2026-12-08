// Package modbus is a small Modbus client for the two function codes that the
// SCHUNK EGU, EGK and EZU grippers use: Read Holding Registers and Write
// Multiple Registers. It frames requests as Modbus TCP (MBAP) or as Modbus RTU,
// and it sends RTU frames over a serial port or over a TCP socket.
//
// The frame formats follow the MODBUS Application Protocol Specification V1.1b3
// (https://modbus.org/docs/Modbus_Application_Protocol_V1_1b3.pdf), the MODBUS
// over Serial Line Specification and Implementation Guide V1.02
// (https://modbus.org/docs/Modbus_over_serial_line_V1_02.pdf), and the MODBUS
// Messaging on TCP/IP Implementation Guide V1.0b
// (https://modbus.org/docs/Modbus_Messaging_Implementation_Guide_V1_0b.pdf).
package modbus

import (
	"context"
	"encoding/binary"
	"errors"
	"fmt"
	"io"
	"sync"
	"time"
)

// Function codes, MODBUS Application Protocol V1.1b3, sections 6.3 and 6.12.
const (
	FuncReadHoldingRegisters   byte = 0x03
	FuncWriteMultipleRegisters byte = 0x10
)

// exceptionFlag is added to the function code in an exception response
// (MODBUS Application Protocol V1.1b3, section 7).
const exceptionFlag byte = 0x80

// Exception codes, MODBUS Application Protocol V1.1b3, section 7.
const (
	ExIllegalFunction    byte = 0x01
	ExIllegalDataAddress byte = 0x02
	ExIllegalDataValue   byte = 0x03
	ExServerFailure      byte = 0x04
)

// Quantity limits, MODBUS Application Protocol V1.1b3, sections 6.3 and 6.12.
const (
	maxReadRegisters  = 125
	maxWriteRegisters = 123
)

// rtuInterFrameDelay is the silent interval between RTU frames. The serial line
// specification (section 2.5.1.1) sets 3.5 character times, and a fixed 1.750 ms
// above 19200 baud.
const rtuInterFrameDelay = 2 * time.Millisecond

// Framing selects how a request is wrapped on the wire.
type Framing int

const (
	// FramingTCP is the MBAP header of Modbus TCP.
	FramingTCP Framing = iota
	// FramingRTU is the address byte and CRC-16 of Modbus RTU.
	FramingRTU
)

// ExceptionError is an exception response from the device.
type ExceptionError struct {
	Function byte
	Code     byte
}

func (e *ExceptionError) Error() string {
	names := map[byte]string{
		ExIllegalFunction:    "illegal function",
		ExIllegalDataAddress: "illegal data address",
		ExIllegalDataValue:   "illegal data value",
		ExServerFailure:      "server device failure",
	}
	name, ok := names[e.Code]
	if !ok {
		name = "exception"
	}
	return fmt.Sprintf("modbus: device answered function 0x%02X with exception 0x%02X (%s)", e.Function, e.Code, name)
}

// Conn is the byte stream that a Client uses. SetReadDeadline bounds the next
// reads; a Read that passes the deadline returns an error or zero bytes.
type Conn interface {
	io.ReadWriteCloser
	SetReadDeadline(t time.Time) error
}

// Dialer opens the byte stream. The Client calls it again after any transport
// error, so a Client recovers from a dropped link without being rebuilt.
type Dialer func(ctx context.Context) (Conn, error)

// Client sends one request at a time and waits for its response.
type Client struct {
	dial    Dialer
	framing Framing
	unitID  byte
	timeout time.Duration

	mu   sync.Mutex
	conn Conn
	tid  uint16
	last time.Time
}

// NewClient returns a Client that dials on first use. timeout bounds the wait
// for each response.
func NewClient(dial Dialer, framing Framing, unitID byte, timeout time.Duration) *Client {
	return &Client{dial: dial, framing: framing, unitID: unitID, timeout: timeout}
}

// Close closes the byte stream. A later request dials again.
func (c *Client) Close() error {
	c.mu.Lock()
	defer c.mu.Unlock()
	return c.dropLocked()
}

func (c *Client) dropLocked() error {
	if c.conn == nil {
		return nil
	}
	err := c.conn.Close()
	c.conn = nil
	return err
}

// ReadHoldingRegisters reads count registers from the zero-based address and
// returns their bytes in wire order, two bytes for each register.
func (c *Client) ReadHoldingRegisters(ctx context.Context, address, count uint16) ([]byte, error) {
	if count == 0 || count > maxReadRegisters {
		return nil, fmt.Errorf("modbus: cannot read %d registers in one request (1 to %d)", count, maxReadRegisters)
	}
	pdu := make([]byte, 5)
	pdu[0] = FuncReadHoldingRegisters
	binary.BigEndian.PutUint16(pdu[1:], address)
	binary.BigEndian.PutUint16(pdu[3:], count)
	resp, err := c.roundTrip(ctx, pdu)
	if err != nil {
		return nil, err
	}
	if len(resp) != 2+2*int(count) || int(resp[1]) != 2*int(count) {
		return nil, fmt.Errorf("modbus: read response has %d bytes, want %d", len(resp), 2+2*int(count))
	}
	return resp[2:], nil
}

// WriteMultipleRegisters writes data, two bytes for each register in wire
// order, starting at the zero-based address.
func (c *Client) WriteMultipleRegisters(ctx context.Context, address uint16, data []byte) error {
	if len(data) == 0 || len(data)%2 != 0 || len(data)/2 > maxWriteRegisters {
		return fmt.Errorf("modbus: cannot write %d bytes in one request (an even count, 2 to %d)", len(data), 2*maxWriteRegisters)
	}
	pdu := make([]byte, 6+len(data))
	pdu[0] = FuncWriteMultipleRegisters
	binary.BigEndian.PutUint16(pdu[1:], address)
	binary.BigEndian.PutUint16(pdu[3:], uint16(len(data)/2))
	pdu[5] = byte(len(data))
	copy(pdu[6:], data)
	resp, err := c.roundTrip(ctx, pdu)
	if err != nil {
		return err
	}
	if len(resp) != 5 || binary.BigEndian.Uint16(resp[1:]) != address {
		return fmt.Errorf("modbus: write response does not echo the request")
	}
	return nil
}

// errTimeout marks a response that did not arrive in time.
var errTimeout = errors.New("modbus: no response within the timeout")

// roundTrip sends the PDU and returns the response PDU. Any transport error
// closes the stream, so the next request starts on a fresh one. When a stream
// that an earlier request left open turns out to be dead, roundTrip dials
// again and repeats the request once; it does not repeat after a timeout,
// because the device may have acted on the request.
func (c *Client) roundTrip(ctx context.Context, pdu []byte) ([]byte, error) {
	c.mu.Lock()
	defer c.mu.Unlock()
	reused := c.conn != nil
	resp, err := c.attempt(ctx, pdu)
	var ex *ExceptionError
	if err == nil || errors.As(err, &ex) {
		return resp, err
	}
	_ = c.dropLocked()
	if reused && !errors.Is(err, errTimeout) && ctx.Err() == nil {
		if resp, err = c.attempt(ctx, pdu); err != nil && !errors.As(err, &ex) {
			_ = c.dropLocked()
		}
	}
	return resp, err
}

func (c *Client) attempt(ctx context.Context, pdu []byte) ([]byte, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if c.conn == nil {
		conn, err := c.dial(ctx)
		if err != nil {
			return nil, fmt.Errorf("modbus: connect: %w", err)
		}
		c.conn = conn
	}
	deadline := time.Now().Add(c.timeout)
	if d, ok := ctx.Deadline(); ok && d.Before(deadline) {
		deadline = d
	}
	if c.framing == FramingTCP {
		return c.roundTripTCP(pdu, deadline)
	}
	return c.roundTripRTU(pdu, deadline)
}

func (c *Client) roundTripTCP(pdu []byte, deadline time.Time) ([]byte, error) {
	c.tid++
	// MBAP header (Messaging on TCP/IP Implementation Guide V1.0b, section
	// 3.1.3): transaction id, protocol id 0, length of what follows, unit id.
	frame := make([]byte, 7+len(pdu))
	binary.BigEndian.PutUint16(frame[0:], c.tid)
	binary.BigEndian.PutUint16(frame[2:], 0)
	binary.BigEndian.PutUint16(frame[4:], uint16(1+len(pdu)))
	frame[6] = c.unitID
	copy(frame[7:], pdu)
	if _, err := c.conn.Write(frame); err != nil {
		return nil, fmt.Errorf("modbus: write: %w", err)
	}
	for {
		head := make([]byte, 7)
		if err := readFull(c.conn, head, deadline); err != nil {
			return nil, err
		}
		n := int(binary.BigEndian.Uint16(head[4:]))
		if n < 2 || n > 254 {
			return nil, fmt.Errorf("modbus: response header gives length %d", n)
		}
		body := make([]byte, n-1)
		if err := readFull(c.conn, body, deadline); err != nil {
			return nil, err
		}
		if binary.BigEndian.Uint16(head[0:]) != c.tid {
			continue // a late answer to an earlier request
		}
		return checkPDU(pdu[0], body)
	}
}

func (c *Client) roundTripRTU(pdu []byte, deadline time.Time) ([]byte, error) {
	if wait := rtuInterFrameDelay - time.Since(c.last); wait > 0 {
		time.Sleep(wait)
	}
	frame := make([]byte, 0, 3+len(pdu))
	frame = append(frame, c.unitID)
	frame = append(frame, pdu...)
	frame = appendCRC(frame)
	if _, err := c.conn.Write(frame); err != nil {
		return nil, fmt.Errorf("modbus: write: %w", err)
	}
	defer func() { c.last = time.Now() }()

	// The length of an RTU response follows from its first bytes: an exception
	// has one data byte, a read response gives its byte count, and a write
	// response echoes four bytes.
	head := make([]byte, 3)
	if err := readFull(c.conn, head, deadline); err != nil {
		return nil, err
	}
	var rest int
	switch {
	case head[1]&exceptionFlag != 0:
		rest = 2
	case head[1] == FuncReadHoldingRegisters:
		rest = int(head[2]) + 2
	case head[1] == FuncWriteMultipleRegisters:
		rest = 5
	default:
		return nil, fmt.Errorf("modbus: response has function 0x%02X, want 0x%02X", head[1], pdu[0])
	}
	tail := make([]byte, rest)
	if err := readFull(c.conn, tail, deadline); err != nil {
		return nil, err
	}
	full := append(head, tail...)
	if !crcOK(full) {
		return nil, errors.New("modbus: response fails its CRC check")
	}
	if full[0] != c.unitID {
		return nil, fmt.Errorf("modbus: response is from device %d, want %d", full[0], c.unitID)
	}
	return checkPDU(pdu[0], full[1:len(full)-2])
}

func checkPDU(function byte, pdu []byte) ([]byte, error) {
	if len(pdu) < 2 {
		return nil, errors.New("modbus: response is too short")
	}
	if pdu[0] == function|exceptionFlag {
		return nil, &ExceptionError{Function: function, Code: pdu[1]}
	}
	if pdu[0] != function {
		return nil, fmt.Errorf("modbus: response has function 0x%02X, want 0x%02X", pdu[0], function)
	}
	return pdu, nil
}

// readFull fills buf or fails at the deadline. A serial port reports a read
// timeout as zero bytes without an error, so the loop checks the clock itself.
func readFull(conn Conn, buf []byte, deadline time.Time) error {
	got := 0
	for got < len(buf) {
		if !time.Now().Before(deadline) {
			return fmt.Errorf("%w (%d of %d bytes)", errTimeout, got, len(buf))
		}
		if err := conn.SetReadDeadline(deadline); err != nil {
			return fmt.Errorf("modbus: set read deadline: %w", err)
		}
		n, err := conn.Read(buf[got:])
		got += n
		if err != nil && got < len(buf) {
			var timeout interface{ Timeout() bool }
			if errors.As(err, &timeout) && timeout.Timeout() {
				return fmt.Errorf("%w (%d of %d bytes)", errTimeout, got, len(buf))
			}
			return fmt.Errorf("modbus: read: %w", err)
		}
	}
	return nil
}

// crc16 is the Modbus RTU checksum: polynomial 0xA001 (reflected 0x8005),
// initial value 0xFFFF, sent low byte first (MODBUS over Serial Line V1.02,
// section 2.5.1.2 and appendix B).
func crc16(data []byte) uint16 {
	crc := uint16(0xFFFF)
	for _, b := range data {
		crc ^= uint16(b)
		for i := 0; i < 8; i++ {
			if crc&1 != 0 {
				crc = crc>>1 ^ 0xA001
			} else {
				crc >>= 1
			}
		}
	}
	return crc
}

func appendCRC(frame []byte) []byte {
	crc := crc16(frame)
	return append(frame, byte(crc), byte(crc>>8))
}

func crcOK(frame []byte) bool {
	if len(frame) < 4 {
		return false
	}
	crc := crc16(frame[:len(frame)-2])
	return frame[len(frame)-2] == byte(crc) && frame[len(frame)-1] == byte(crc>>8)
}
