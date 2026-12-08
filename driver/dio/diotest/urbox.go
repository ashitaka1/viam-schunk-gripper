package diotest

import (
	"bufio"
	"encoding/binary"
	"io"
	"net"
	"regexp"
	"strconv"
	"strings"
	"sync"
	"time"
)

// URBox simulates the two interfaces of a Universal Robots control box that
// dio.URIO uses: the secondary client interface, which takes URScript, and
// RTDE, which streams the digital signals. The gripper's open signal is tool
// output 0 and its close signal tool output 1; the open sensor is tool input 0
// and the closed sensor tool input 1.
type URBox struct {
	gripper *Gripper

	mu             sync.Mutex
	script         net.Listener
	rtde           net.Listener
	conns          map[net.Conn]struct{}
	localMode      bool
	programStopped bool
	scripts        []string
	wg             sync.WaitGroup
	done           chan struct{}
}

// StartURBox serves the gripper's signals on two free local ports.
func StartURBox(g *Gripper) (*URBox, error) {
	b := &URBox{gripper: g, conns: map[net.Conn]struct{}{}, done: make(chan struct{})}
	var err error
	if b.script, err = net.Listen("tcp", "127.0.0.1:0"); err != nil {
		return nil, err
	}
	if b.rtde, err = net.Listen("tcp", "127.0.0.1:0"); err != nil {
		_ = b.script.Close()
		return nil, err
	}
	b.wg.Add(2)
	go b.accept(b.script, b.serveScript)
	go b.accept(b.rtde, b.serveRTDE)
	return b, nil
}

// ScriptPort is the port of the secondary client interface.
func (b *URBox) ScriptPort() int { return b.script.Addr().(*net.TCPAddr).Port }

// RTDEPort is the port of the RTDE interface.
func (b *URBox) RTDEPort() int { return b.rtde.Addr().(*net.TCPAddr).Port }

// SetLocalMode puts the arm in Local Control mode, in which the control box
// ignores scripts.
func (b *URBox) SetLocalMode(local bool) {
	b.mu.Lock()
	defer b.mu.Unlock()
	b.localMode = local
}

// ProgramStopped says whether a script arrived that was not a secondary
// program, which stops the program that runs on a physical arm.
func (b *URBox) ProgramStopped() bool {
	b.mu.Lock()
	defer b.mu.Unlock()
	return b.programStopped
}

// Scripts returns the scripts that arrived.
func (b *URBox) Scripts() []string {
	b.mu.Lock()
	defer b.mu.Unlock()
	return append([]string{}, b.scripts...)
}

// DropConnections closes every open connection and keeps listening.
func (b *URBox) DropConnections() {
	b.mu.Lock()
	defer b.mu.Unlock()
	for c := range b.conns {
		_ = c.Close()
	}
}

// Close stops the control box.
func (b *URBox) Close() {
	close(b.done)
	_ = b.script.Close()
	_ = b.rtde.Close()
	b.DropConnections()
	b.wg.Wait()
}

func (b *URBox) accept(l net.Listener, serve func(net.Conn)) {
	defer b.wg.Done()
	for {
		conn, err := l.Accept()
		if err != nil {
			return
		}
		b.mu.Lock()
		b.conns[conn] = struct{}{}
		b.mu.Unlock()
		b.wg.Add(1)
		go func() {
			defer b.wg.Done()
			serve(conn)
			b.mu.Lock()
			delete(b.conns, conn)
			b.mu.Unlock()
			_ = conn.Close()
		}()
	}
}

var setToolOut = regexp.MustCompile(`^\s*set_tool_digital_out\((\d), (True|False)\)$`)

func (b *URBox) serveScript(conn net.Conn) {
	data, _ := io.ReadAll(conn)
	script := string(data)
	if script == "" {
		return
	}
	b.mu.Lock()
	b.scripts = append(b.scripts, script)
	local := b.localMode
	lines := strings.Split(strings.TrimSuffix(script, "\n"), "\n")
	secondary := strings.HasPrefix(lines[0], "sec ") && lines[len(lines)-1] == "end"
	if !secondary && !local {
		b.programStopped = true
	}
	b.mu.Unlock()
	if local || !secondary {
		return
	}
	for _, line := range lines[1 : len(lines)-1] {
		if m := setToolOut.FindStringSubmatch(line); m != nil {
			n, _ := strconv.Atoi(m[1])
			b.gripper.Set(n == 1, m[2] == "True")
		}
	}
}

func (b *URBox) serveRTDE(conn net.Conn) {
	r := bufio.NewReader(conn)
	send := func(kind byte, payload []byte) error {
		frame := binary.BigEndian.AppendUint16(nil, uint16(3+len(payload)))
		frame = append(append(frame, kind), payload...)
		_, err := conn.Write(frame)
		return err
	}
	for {
		head := make([]byte, 3)
		if _, err := io.ReadFull(r, head); err != nil {
			return
		}
		payload := make([]byte, int(binary.BigEndian.Uint16(head))-3)
		if _, err := io.ReadFull(r, payload); err != nil {
			return
		}
		switch head[2] {
		case 'V':
			accepted := byte(0)
			if len(payload) == 2 && binary.BigEndian.Uint16(payload) == 2 {
				accepted = 1
			}
			if send('V', []byte{accepted}) != nil {
				return
			}
		case 'O':
			var types []string
			for _, name := range strings.Split(string(payload[8:]), ",") {
				switch name {
				case "actual_digital_input_bits", "actual_digital_output_bits":
					types = append(types, "UINT64")
				case "tool_output_voltage":
					types = append(types, "INT32")
				default:
					types = append(types, "NOT_FOUND")
				}
			}
			if send('O', append([]byte{1}, strings.Join(types, ",")...)) != nil {
				return
			}
		case 'S':
			if send('S', []byte{1}) != nil {
				return
			}
			b.stream(send)
			return
		}
	}
}

// stream sends a data package every 5 ms until the connection or the control
// box closes.
func (b *URBox) stream(send func(byte, []byte) error) {
	ticker := time.NewTicker(5 * time.Millisecond)
	defer ticker.Stop()
	for {
		select {
		case <-b.done:
			return
		case <-ticker.C:
		}
		openOut, closeOut := b.gripper.Outputs()
		openIn, closedIn, _ := b.gripper.Sensors()
		var in, out uint64
		for bit, on := range map[uint]bool{16: openIn, 17: closedIn} {
			if on {
				in |= 1 << bit
			}
		}
		for bit, on := range map[uint]bool{16: openOut, 17: closeOut} {
			if on {
				out |= 1 << bit
			}
		}
		payload := []byte{1}
		payload = binary.BigEndian.AppendUint64(payload, in)
		payload = binary.BigEndian.AppendUint64(payload, out)
		payload = binary.BigEndian.AppendUint32(payload, 24)
		if send('U', payload) != nil {
			return
		}
	}
}
