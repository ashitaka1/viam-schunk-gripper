// Package egktest simulates an EGU, EGK or EZU gripper for tests: its parameter
// map, the control and status frames, jaw motion over time, and the outcomes of
// a grip. It serves the parameters as Modbus holding registers and through the
// HTTP endpoints of the Ethernet variants.
//
// The simulated behavior follows SCHUNK's own simulator
// (github.com/SCHUNK-SE-Co-KG/schunk_mechatronic_gripper,
// schunk_gripper_dummy/schunk_gripper_dummy/dummy.py, process_control_bits),
// with two additions: the jaws take time to move, and a grip ends on a part or
// on nothing.
package egktest

import (
	"encoding/binary"
	"encoding/hex"
	"encoding/json"
	"math"
	"net/http"
	"strconv"
	"strings"
	"sync"
	"time"

	"github.com/ashitaka1/viam-schunk-gripper/modbus"
)

// The limits of the simulated gripper, in millimeters and millimeters per
// second. The speeds are high so that the tests are short.
const (
	MinPos       = 0.0
	MaxPos       = 80.0
	MinVel       = 5.0
	MaxVel       = 400.0
	MaxGripVel   = 200.0
	ReleaseDelta = 4.0
)

const (
	instInput     = 0x0040
	instOutput    = 0x0048
	instActualVel = 0x0238
)

type motion struct {
	grip   bool
	expect *float64 // expected part position of a grip at position
	from   float64
	target float64
	speed  float64
	start  time.Time
}

// Device is the simulated gripper.
type Device struct {
	mu       sync.Mutex
	reversed bool
	params   map[uint16][]byte
	status   uint32
	errCode  byte
	warnCode byte
	pos      float64
	move     *motion
	part     *float64
	jammed   bool

	// The last grip command's fields, for assertions.
	lastForce    int32
	lastVelocity int32
	lastControl  uint32
	commands     int
}

// Option changes the simulated gripper.
type Option func(*Device)

// Profinet makes the device a PROFINET gripper, which reverses the byte order
// of numeric fields.
func Profinet() Option {
	return func(d *Device) { d.reversed = true }
}

// PowerOnFault starts the device in the fault that SCHUNK's simulator starts
// in: ERR_COMM_LOST (0xEF), not ready.
func PowerOnFault() Option {
	return func(d *Device) {
		d.status = 1 << 7
		d.errCode = 0xEF
	}
}

// ModuleType sets the module_type code. The default is 18, EGK_40_M_B.
func ModuleType(code int) Option {
	return func(d *Device) { d.params[0x0500] = []byte{byte(code), byte(code >> 8)} }
}

// New returns a gripper with open jaws that is ready for operation.
func New(opts ...Option) *Device {
	d := &Device{params: map[uint16][]byte{}, status: 1 << 0, pos: MaxPos}
	d.params[0x0500] = []byte{18, 0}
	for _, o := range opts {
		o(d)
	}
	fieldbus := byte(7)
	if d.reversed {
		fieldbus = 1
	}
	d.params[0x1130] = []byte{fieldbus, 0}
	for inst, v := range map[uint16]float64{
		0x0540: ReleaseDelta, 0x0600: MinPos, 0x0608: MaxPos, 0x0628: MinVel,
		0x0630: MaxVel, 0x0650: MaxGripVel, 0x0658: 55, 0x0660: 150,
	} {
		d.params[inst] = d.float(v)
	}
	d.params[0x1000] = padded("SIM0000001", 16)
	d.params[0x1118] = padded("5.3.1.117131", 22)
	return d
}

func padded(s string, n int) []byte {
	b := make([]byte, n)
	copy(b, s)
	return b
}

func (d *Device) order() binary.ByteOrder {
	if d.reversed {
		return binary.BigEndian
	}
	return binary.LittleEndian
}

func (d *Device) float(v float64) []byte {
	b := make([]byte, 4)
	d.order().PutUint32(b, math.Float32bits(float32(v)))
	return b
}

// PlacePart puts a part of the given width between the jaws.
func (d *Device) PlacePart(widthMM float64) {
	d.mu.Lock()
	defer d.mu.Unlock()
	d.part = &widthMM
}

// RemovePart takes the part away. A gripper that held it reports it as lost.
func (d *Device) RemovePart() {
	d.mu.Lock()
	defer d.mu.Unlock()
	d.advance()
	d.part = nil
	if d.status&(1<<12) != 0 {
		d.status &^= 1<<12 | 1<<4
		d.status |= 1 << 16
	}
}

// Jam blocks the jaws, so a motion never ends.
func (d *Device) Jam(jammed bool) {
	d.mu.Lock()
	defer d.mu.Unlock()
	d.advance()
	if d.move != nil {
		d.move.from = d.pos
		d.move.start = time.Now()
	}
	d.jammed = jammed
}

// InjectFault puts the device into the fault state with the error code.
func (d *Device) InjectFault(code byte) {
	d.mu.Lock()
	defer d.mu.Unlock()
	d.advance()
	d.fault(code)
}

func (d *Device) fault(code byte) {
	d.move = nil
	d.status |= 1 << 7
	d.status &^= 1 << 0
	d.errCode = code
}

// Position is the jaw position in millimeters.
func (d *Device) Position() float64 {
	d.mu.Lock()
	defer d.mu.Unlock()
	d.advance()
	return d.pos
}

// Moving says whether a motion is in progress.
func (d *Device) Moving() bool {
	d.mu.Lock()
	defer d.mu.Unlock()
	d.advance()
	return d.move != nil
}

// LastGrip returns the force, the velocity and the control word of the last
// command frame that was not idle.
func (d *Device) LastGrip() (force, velocity int32, control uint32) {
	d.mu.Lock()
	defer d.mu.Unlock()
	return d.lastForce, d.lastVelocity, d.lastControl
}

// Commands counts the command frames that were not idle.
func (d *Device) Commands() int {
	d.mu.Lock()
	defer d.mu.Unlock()
	return d.commands
}

// advance moves the jaws to where they are now and ends a finished motion.
func (d *Device) advance() {
	m := d.move
	if m == nil || d.jammed {
		return
	}
	travelled := m.speed * time.Since(m.start).Seconds()
	dir := 1.0
	if m.target < m.from {
		dir = -1
	}
	pos := m.from + dir*travelled
	if m.grip && d.part != nil && *d.part <= m.from && pos <= *d.part {
		d.pos = *d.part
		d.move = nil
		if m.expect != nil && math.Abs(*m.expect-d.pos) > 1 {
			d.status |= 1 << 17
			return
		}
		d.status |= 1<<12 | 1<<4
		return
	}
	if (dir > 0 && pos >= m.target) || (dir < 0 && pos <= m.target) {
		d.pos = m.target
		d.move = nil
		if m.grip {
			d.status |= 1 << 11
			d.warnCode = 0xA1
			return
		}
		d.status |= 1<<13 | 1<<4
		return
	}
	d.pos = pos
}

func (d *Device) input() []byte {
	d.advance()
	in := make([]byte, 16)
	binary.LittleEndian.PutUint32(in[0:], d.status)
	d.order().PutUint32(in[4:], uint32(int32(math.Round(d.pos*1000))))
	in[12] = d.errCode
	in[14] = d.warnCode
	return in
}

func (d *Device) control(out []byte) {
	d.advance()
	word := binary.LittleEndian.Uint32(out)
	if word == 1 && allZero(out[4:]) {
		return // the idle frame
	}
	on := func(n int) bool { return word&(1<<n) != 0 }
	d.commands++
	d.lastControl = word
	d.status ^= 1 << 5
	d.status &^= 1<<3 | 1<<4 | 1<<11 | 1<<13 | 1<<16 | 1<<17
	position := float64(int32(d.order().Uint32(out[4:]))) / 1000
	velocity := float64(int32(d.order().Uint32(out[8:]))) / 1000

	switch {
	case on(2): // acknowledge
		d.status |= 1 << 0
		d.status &^= 1 << 7
		d.errCode, d.warnCode = 0, 0
	case d.status&(1<<7) != 0:
		// A gripper in the fault state takes no other command.
	case !on(0): // fast stop is low active
		d.fault(0xD9)
	case on(1): // stop
		d.move = nil
		d.status |= 1 << 4
	case on(11): // release workpiece
		if d.status&(1<<12) == 0 {
			d.status |= 1<<13 | 1<<4
			return
		}
		d.status &^= 1 << 12
		d.move = &motion{from: d.pos, target: math.Min(d.pos+ReleaseDelta, MaxPos), speed: MaxVel, start: time.Now()}
	case on(13), on(14): // move to absolute or relative position
		target := position
		if on(14) {
			target = d.pos + position
		}
		if velocity < MinVel || velocity > MaxVel || target < MinPos || target > MaxPos {
			d.status |= 1 << 3
			d.warnCode = 0x94
			return
		}
		d.status &^= 1 << 12
		d.move = &motion{from: d.pos, target: target, speed: velocity, start: time.Now()}
	case on(12), on(16): // grip workpiece, without or with an expected position
		d.lastForce = int32(d.order().Uint32(out[12:]))
		d.lastVelocity = int32(d.order().Uint32(out[8:]))
		if velocity <= 0 {
			velocity = MaxGripVel
		}
		d.status &^= 1 << 12
		m := &motion{grip: true, from: d.pos, target: MinPos, speed: velocity, start: time.Now()}
		if on(16) {
			m.expect = &position
		}
		d.move = m
	}
}

func allZero(b []byte) bool {
	for _, v := range b {
		if v != 0 {
			return false
		}
	}
	return true
}

func (d *Device) read(inst uint16) ([]byte, bool) {
	switch inst {
	case instInput:
		return d.input(), true
	case instActualVel:
		d.advance()
		v := 0.0
		if d.move != nil && !d.jammed {
			v = d.move.speed
			if d.move.target < d.move.from {
				v = -v
			}
		}
		return d.float(v), true
	}
	p, ok := d.params[inst]
	return p, ok
}

// ReadHolding serves a parameter at the register address of its instance
// minus one.
func (d *Device) ReadHolding(address, count uint16) ([]byte, byte) {
	d.mu.Lock()
	defer d.mu.Unlock()
	p, ok := d.read(address + 1)
	if !ok {
		return nil, modbus.ExIllegalDataAddress
	}
	out := make([]byte, 2*int(count))
	if len(p) > len(out)+1 {
		return nil, modbus.ExIllegalDataValue
	}
	copy(out, p)
	return out, 0
}

// WriteMultiple takes the control frame, and stores any other parameter.
func (d *Device) WriteMultiple(address uint16, data []byte) byte {
	d.mu.Lock()
	defer d.mu.Unlock()
	return d.write(address+1, data)
}

func (d *Device) write(inst uint16, data []byte) byte {
	if inst == instOutput {
		if len(data) != 16 {
			return modbus.ExIllegalDataValue
		}
		d.control(data)
		return 0
	}
	if _, ok := d.params[inst]; !ok {
		return modbus.ExIllegalDataAddress
	}
	d.params[inst] = append([]byte{}, data...)
	return 0
}

// ServeHTTP serves /adi/data.json and /adi/update.json as the web server of an
// Ethernet gripper does.
func (d *Device) ServeHTTP(w http.ResponseWriter, r *http.Request) {
	parse := func(s string) (uint16, bool) {
		v, err := strconv.ParseUint(strings.TrimPrefix(strings.ToLower(s), "0x"), 16, 16)
		return uint16(v), err == nil
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	switch r.URL.Path {
	case "/adi/data.json":
		inst, ok := parse(r.URL.Query().Get("inst"))
		values := []string{}
		if p, found := d.read(inst); ok && found {
			values = append(values, strings.ToUpper(hex.EncodeToString(p)))
		}
		_ = json.NewEncoder(w).Encode(values)
	case "/adi/update.json":
		inst, ok := parse(r.FormValue("inst"))
		data, err := hex.DecodeString(r.FormValue("value"))
		if !ok || err != nil || d.write(inst, data) != 0 {
			http.Error(w, "bad request", http.StatusBadRequest)
			return
		}
		_, _ = w.Write([]byte(`{"result": 0}`))
	default:
		http.NotFound(w, r)
	}
}
