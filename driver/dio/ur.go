package dio

import (
	"context"
	"encoding/binary"
	"errors"
	"fmt"
	"io"
	"math"
	"net"
	"strconv"
	"strings"
	"sync"
	"time"
)

// URIO sets and reads the digital signals of a Universal Robots e-Series
// control box from another computer, while the viam:universal-robots module
// runs its external-control program on the arm.
//
// It sets an output by sending a URScript secondary program to the secondary
// client interface (TCP port 30002). A secondary program, declared with "sec",
// runs beside the running program and does not stop it, while a script sent as
// "def" or as bare lines replaces the running program:
//
//   - URScript manual, "Secondary Programs":
//     https://www.universal-robots.com/manuals/EN/HTML/SW5_23/Content/prod-scriptmanual/all_scripts/SecondaryPrograms.htm
//   - Universal Robots ROS 2 driver, "Non-interrupting programs":
//     https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/blob/main/ur_robot_driver/doc/usage/script_code.rst
//
// The control box accepts scripts only in Remote Control mode ("Remote Control
// via TCP/IP",
// https://www.universal-robots.com/articles/ur/interface-communication/remote-control-via-tcpip/),
// which the viam:universal-robots module also requires.
//
// The other ways to set an output do not fit. The Dashboard server (port
// 29999) has no IO command. RTDE (port 30004) lets one client at a time claim
// an input field, and the viam:universal-robots module's input recipe claims
// tool_digital_output and standard_digital_output
// (github.com/viam-modules/universal-robots, src/control/rtde_input_recipe.txt),
// so a second RTDE client is refused those fields with IN_USE.
//
// It reads signals with a read-only RTDE client, which any number of clients
// may be: the output fields actual_digital_input_bits and
// actual_digital_output_bits (Real-Time Data Exchange (RTDE) Guide,
// https://docs.universal-robots.com/tutorials/communication-protocol-tutorials/rtde-guide.html).
// The control box sends no answer to a secondary program, so SetOutput confirms
// each change by reading actual_digital_output_bits.
type URIO struct {
	host       string
	scriptPort int
	rtdePort   int
	timeout    time.Duration

	mu     sync.Mutex
	conn   net.Conn
	latest urState
	closed bool
	wg     sync.WaitGroup
}

type urState struct {
	inputs      uint64
	outputs     uint64
	toolVoltage int32
	at          time.Time
}

// Default ports of the control box: the secondary client interface and RTDE
// (Remote Control via TCP/IP; RTDE Guide).
const (
	URSecondaryPort = 30002
	URRTDEPort      = 30004
)

// RTDE protocol version 2 (RTDE Guide): a package is a uint16 size that
// includes the 3-byte header, a uint8 type, and a payload, all big-endian.
const (
	rtdeRequestProtocolVersion byte = 'V' // 86
	rtdeTextMessage            byte = 'M' // 77
	rtdeDataPackage            byte = 'U' // 85
	rtdeSetupOutputs           byte = 'O' // 79
	rtdeStart                  byte = 'S' // 83
	rtdeProtocolVersion             = 2
	// rtdeFrequency is the rate of data packages that the client asks for.
	rtdeFrequency = 25.0
	// rtdeRecipe is the output recipe and the types that the control box
	// answers for it: UINT64, UINT64, INT32 (RTDE Guide, "Robot controller
	// outputs").
	rtdeRecipe      = "actual_digital_input_bits,actual_digital_output_bits,tool_output_voltage"
	rtdeRecipeTypes = "UINT64,UINT64,INT32"
	rtdeRecipeBytes = 8 + 8 + 4
)

// urStaleAfter is the age beyond which a read waits for a new data package.
const urStaleAfter = 500 * time.Millisecond

// NewURIO returns an IO for the control box at host. It connects on first use.
func NewURIO(host string, scriptPort, rtdePort int, timeout time.Duration) *URIO {
	if scriptPort == 0 {
		scriptPort = URSecondaryPort
	}
	if rtdePort == 0 {
		rtdePort = URRTDEPort
	}
	if timeout <= 0 {
		timeout = time.Second
	}
	return &URIO{host: host, scriptPort: scriptPort, rtdePort: rtdePort, timeout: timeout}
}

// urPin resolves a pin name to its bit in the RTDE bit fields and, for an
// output, to its URScript function. In actual_digital_input_bits and
// actual_digital_output_bits, bits 0 to 7 are the standard signals, bits 8 to
// 15 the configurable ones, and bits 16 and 17 the tool's (RTDE Guide).
func urPin(pin string, output bool) (bit uint, function string, index int, err error) {
	kinds := map[string]struct {
		base     uint
		count    int
		function string
		output   bool
	}{
		"DO": {0, 8, "set_standard_digital_out", true},
		"CO": {8, 8, "set_configurable_digital_out", true},
		"TO": {16, 2, "set_tool_digital_out", true},
		"DI": {0, 8, "", false},
		"CI": {8, 8, "", false},
		"TI": {16, 2, "", false},
	}
	if len(pin) == 3 {
		if k, ok := kinds[strings.ToUpper(pin[:2])]; ok && k.output == output {
			if n, convErr := strconv.Atoi(pin[2:]); convErr == nil && n >= 0 && n < k.count {
				return k.base + uint(n), k.function, n, nil
			}
		}
	}
	if output {
		return 0, "", 0, fmt.Errorf("%q is not an output of the control box: use DO0 to DO7, CO0 to CO7, TO0 or TO1", pin)
	}
	return 0, "", 0, fmt.Errorf("%q is not an input of the control box: use DI0 to DI7, CI0 to CI7, TI0 or TI1", pin)
}

// SetOutput sends a secondary program that sets the output, and waits until
// the control box reports the new level.
func (u *URIO) SetOutput(ctx context.Context, pin string, high bool) error {
	bit, function, index, err := urPin(pin, true)
	if err != nil {
		return err
	}
	level := "False"
	if high {
		level = "True"
	}
	script := fmt.Sprintf("sec schunk_gripper_io():\n  %s(%d, %s)\nend\n", function, index, level)
	d := net.Dialer{Timeout: u.timeout}
	conn, err := d.DialContext(ctx, "tcp", net.JoinHostPort(u.host, strconv.Itoa(u.scriptPort)))
	if err != nil {
		return fmt.Errorf("connect to the control box's secondary interface: %w", err)
	}
	_ = conn.SetWriteDeadline(time.Now().Add(u.timeout))
	_, err = conn.Write([]byte(script))
	_ = conn.Close()
	if err != nil {
		return fmt.Errorf("send the script that sets %s: %w", pin, err)
	}

	sent := time.Now()
	deadline := sent.Add(u.timeout)
	for {
		st, err := u.state(ctx, sent)
		if err == nil && (st.outputs>>bit&1 == 1) == high {
			return nil
		}
		if time.Now().After(deadline) {
			if err != nil {
				return fmt.Errorf("confirm %s: %w", pin, err)
			}
			return fmt.Errorf("the control box did not set %s to %s within %v; check that the arm is in Remote Control mode and that Tool I/O is controlled by the user", pin, level, u.timeout)
		}
		if err := sleep(ctx, 5*time.Millisecond); err != nil {
			return err
		}
	}
}

// ReadOutput reads an output's level from actual_digital_output_bits.
func (u *URIO) ReadOutput(ctx context.Context, pin string) (bool, error) {
	bit, _, _, err := urPin(pin, true)
	if err != nil {
		return false, err
	}
	st, err := u.fresh(ctx)
	return st.outputs>>bit&1 == 1, err
}

// ReadInput reads an input's level from actual_digital_input_bits.
func (u *URIO) ReadInput(ctx context.Context, pin string) (bool, error) {
	bit, _, _, err := urPin(pin, false)
	if err != nil {
		return false, err
	}
	st, err := u.fresh(ctx)
	return st.inputs>>bit&1 == 1, err
}

// Detail reports the tool connector's supply voltage and the raw bit fields.
func (u *URIO) Detail(ctx context.Context) map[string]interface{} {
	st, err := u.fresh(ctx)
	if err != nil {
		return map[string]interface{}{"control_box_error": err.Error()}
	}
	return map[string]interface{}{
		"tool_output_voltage":        int(st.toolVoltage),
		"actual_digital_input_bits":  fmt.Sprintf("0x%05X", st.inputs),
		"actual_digital_output_bits": fmt.Sprintf("0x%05X", st.outputs),
	}
}

// fresh returns a state that is at most urStaleAfter old.
func (u *URIO) fresh(ctx context.Context) (urState, error) {
	deadline := time.Now().Add(u.timeout)
	for {
		st, err := u.state(ctx, time.Now().Add(-urStaleAfter))
		if err == nil {
			return st, nil
		}
		if time.Now().After(deadline) {
			return urState{}, err
		}
		if err := sleep(ctx, 5*time.Millisecond); err != nil {
			return urState{}, err
		}
	}
}

var errNoData = errors.New("the control box has sent no RTDE data yet")

// state returns the latest data package when it arrived after the given time,
// and starts the RTDE reader when none runs.
func (u *URIO) state(ctx context.Context, after time.Time) (urState, error) {
	u.mu.Lock()
	defer u.mu.Unlock()
	if u.closed {
		return urState{}, errors.New("the control box link is closed")
	}
	if u.conn == nil {
		conn, err := u.startRTDE(ctx)
		if err != nil {
			return urState{}, err
		}
		u.conn = conn
		u.wg.Add(1)
		go u.readLoop(conn)
	}
	if !u.latest.at.After(after) {
		return urState{}, errNoData
	}
	return u.latest, nil
}

// startRTDE connects, negotiates protocol version 2, sets up the output
// recipe, and starts the data stream.
func (u *URIO) startRTDE(ctx context.Context) (net.Conn, error) {
	d := net.Dialer{Timeout: u.timeout}
	conn, err := d.DialContext(ctx, "tcp", net.JoinHostPort(u.host, strconv.Itoa(u.rtdePort)))
	if err != nil {
		return nil, fmt.Errorf("connect to the control box's RTDE interface: %w", err)
	}
	fail := func(err error) (net.Conn, error) {
		_ = conn.Close()
		return nil, fmt.Errorf("set up RTDE: %w", err)
	}
	_ = conn.SetDeadline(time.Now().Add(u.timeout))

	if err := rtdeWrite(conn, rtdeRequestProtocolVersion, binary.BigEndian.AppendUint16(nil, rtdeProtocolVersion)); err != nil {
		return fail(err)
	}
	if payload, err := rtdeExpect(conn, rtdeRequestProtocolVersion); err != nil {
		return fail(err)
	} else if len(payload) != 1 || payload[0] != 1 {
		return fail(errors.New("the control box refused RTDE protocol version 2"))
	}

	setup := binary.BigEndian.AppendUint64(nil, math.Float64bits(rtdeFrequency))
	setup = append(setup, rtdeRecipe...)
	if err := rtdeWrite(conn, rtdeSetupOutputs, setup); err != nil {
		return fail(err)
	}
	payload, err := rtdeExpect(conn, rtdeSetupOutputs)
	if err != nil {
		return fail(err)
	}
	if len(payload) < 1 || string(payload[1:]) != rtdeRecipeTypes {
		return fail(fmt.Errorf("the control box answered the output recipe with types %q, want %q", payload[min(1, len(payload)):], rtdeRecipeTypes))
	}

	if err := rtdeWrite(conn, rtdeStart, nil); err != nil {
		return fail(err)
	}
	if payload, err := rtdeExpect(conn, rtdeStart); err != nil {
		return fail(err)
	} else if len(payload) != 1 || payload[0] != 1 {
		return fail(errors.New("the control box refused to start the RTDE data stream"))
	}
	_ = conn.SetDeadline(time.Time{})
	return conn, nil
}

func (u *URIO) readLoop(conn net.Conn) {
	defer u.wg.Done()
	for {
		// A control box that stops sending is treated as a lost link.
		_ = conn.SetReadDeadline(time.Now().Add(2 * time.Second))
		kind, payload, err := rtdeRead(conn)
		if err != nil {
			_ = conn.Close()
			u.mu.Lock()
			if u.conn == conn {
				u.conn = nil
			}
			u.mu.Unlock()
			return
		}
		if kind != rtdeDataPackage || len(payload) != 1+rtdeRecipeBytes {
			continue
		}
		st := urState{
			inputs:      binary.BigEndian.Uint64(payload[1:]),
			outputs:     binary.BigEndian.Uint64(payload[9:]),
			toolVoltage: int32(binary.BigEndian.Uint32(payload[17:])),
			at:          time.Now(),
		}
		u.mu.Lock()
		u.latest = st
		u.mu.Unlock()
	}
}

// Close ends the RTDE stream. The outputs keep their levels.
func (u *URIO) Close() error {
	u.mu.Lock()
	u.closed = true
	if u.conn != nil {
		_ = u.conn.Close()
	}
	u.mu.Unlock()
	u.wg.Wait()
	return nil
}

func rtdeWrite(w io.Writer, kind byte, payload []byte) error {
	frame := binary.BigEndian.AppendUint16(nil, uint16(3+len(payload)))
	frame = append(frame, kind)
	frame = append(frame, payload...)
	_, err := w.Write(frame)
	return err
}

func rtdeRead(r io.Reader) (byte, []byte, error) {
	head := make([]byte, 3)
	if _, err := io.ReadFull(r, head); err != nil {
		return 0, nil, err
	}
	size := int(binary.BigEndian.Uint16(head))
	if size < 3 {
		return 0, nil, fmt.Errorf("an RTDE package gives size %d", size)
	}
	payload := make([]byte, size-3)
	if _, err := io.ReadFull(r, payload); err != nil {
		return 0, nil, err
	}
	return head[2], payload, nil
}

// rtdeExpect reads packages until one of the wanted type arrives. The control
// box may send text messages at any time.
func rtdeExpect(r io.Reader, want byte) ([]byte, error) {
	for {
		kind, payload, err := rtdeRead(r)
		if err != nil {
			return nil, err
		}
		if kind == want {
			return payload, nil
		}
		if kind != rtdeTextMessage {
			return nil, fmt.Errorf("the control box answered with RTDE package type %q, want %q", kind, want)
		}
	}
}
