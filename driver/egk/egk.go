package egk

import (
	"context"
	"encoding/hex"
	"errors"
	"fmt"
	"math"
	"sort"
	"strings"
	"sync"
	"sync/atomic"
	"time"

	"go.viam.com/rdk/logging"

	"github.com/ashitaka1/viam-schunk-gripper/driver"
)

// Config is how the driver commands the gripper. Positions are the gripper's
// own: the travel of both jaws together in millimeters, as the gripper reports
// it in plc_sync_input.
type Config struct {
	// ForcePercent is the grip force, in percent of the gripper's nominal force.
	ForcePercent float64
	// GripSpeedMMS is the closing speed of a grip. 0 selects the default: half
	// of max_grp_vel on an EGK, and the gripper's own choice on an EGU or EZU.
	GripSpeedMMS float64
	// OpenSpeedMMS is the speed of the opening move. 0 selects half of max_vel.
	OpenSpeedMMS float64
	// OpenPositionMM is the position that Open moves to. nil selects max_pos.
	OpenPositionMM *float64
	// GripPositionMM is the position at which the jaws are expected to meet
	// the part. When it is set, Grab sends "grip workpiece with expected
	// position", and the gripper reports a part of another width as wrong.
	GripPositionMM *float64
	// UseGPE sets the control bit for grip force and position maintenance. nil
	// selects it for a gripper whose module type has the M variant.
	UseGPE *bool
	// ReleaseBeforeOpen sends "release workpiece" before the opening move when
	// the gripper reports a grip.
	ReleaseBeforeOpen bool
	// AutoAcknowledge acknowledges a fault before Open and Grab.
	AutoAcknowledge bool
	// PollInterval is the time between status reads during a wait. The library
	// sets 50 ms as the shortest cycle (LIB driver.py, connect).
	PollInterval time.Duration
	// AckTimeout bounds the wait for the gripper to take a command. The
	// library waits 1 s (LIB driver.py, wait_for_status).
	AckTimeout time.Duration
	// MoveTimeout bounds the wait for the jaws to stop.
	MoveTimeout time.Duration
}

// movingThresholdMMS is the speed above which Status reports the jaws as
// moving. UNVERIFIED: the noise of actual_vel at standstill is not published.
const movingThresholdMMS = 0.1

// errSuperseded ends the wait of a command that another command replaced.
var errSuperseded = errors.New("another command replaced this one before the jaws stopped")

type deviceInfo struct {
	fieldbus      int
	moduleType    int
	moduleName    string
	serial        string
	firmware      string
	minPos        float64
	maxPos        float64
	minVel        float64
	maxVel        float64
	maxGripVel    float64
	minGripForce  float64
	maxGripForce  float64
	releaseDelta  float64
	codec         codec
	gpeAvailable  bool
	needsGripVel  bool
	identityKnown bool
}

// Driver commands one EGU, EGK or EZU gripper.
type Driver struct {
	io     ParamIO
	logger logging.Logger

	// mu orders the writes of a command and guards the fields below. A wait
	// for the jaws does not hold it, so Stop can interrupt the wait.
	mu   sync.Mutex
	cfg  Config
	info *deviceInfo
	gen  uint64

	waiting atomic.Int32
}

// New returns a driver over the parameter link. It sends nothing.
func New(io ParamIO, cfg Config, logger logging.Logger) *Driver {
	if cfg.PollInterval <= 0 {
		cfg.PollInterval = 50 * time.Millisecond
	}
	if cfg.AckTimeout <= 0 {
		cfg.AckTimeout = time.Second
	}
	if cfg.MoveTimeout <= 0 {
		cfg.MoveTimeout = 10 * time.Second
	}
	return &Driver{io: io, cfg: cfg, logger: logger}
}

// Connect reads the gripper's identity and limits.
func (d *Driver) Connect(ctx context.Context) error {
	d.mu.Lock()
	defer d.mu.Unlock()
	_, err := d.infoLocked(ctx)
	return err
}

func (d *Driver) infoLocked(ctx context.Context) (*deviceInfo, error) {
	if d.info != nil {
		return d.info, nil
	}
	info := &deviceInfo{}
	raw, err := d.io.ReadParam(ctx, paramFieldbusType, 1)
	if err != nil {
		return nil, fmt.Errorf("read the gripper's fieldbus type: %w", err)
	}
	// Enums are 16-bit, low byte first (LIB driver.py, update_module_parameters:
	// struct.unpack("h", ...)).
	info.fieldbus = int(raw[0]) | int(raw[1])<<8
	info.codec = codec{reversed: info.fieldbus == fieldbusProfinet}

	raw, err = d.io.ReadParam(ctx, paramModuleType, 1)
	if err != nil {
		return nil, fmt.Errorf("read the gripper's module type: %w", err)
	}
	info.moduleType = int(raw[0]) | int(raw[1])<<8
	info.moduleName, info.identityKnown = moduleTypeNames[info.moduleType]
	if !info.identityKnown {
		info.moduleName = fmt.Sprintf("unknown module type %d", info.moduleType)
	}
	parts := strings.Split(info.moduleName, "_")
	info.gpeAvailable = len(parts) >= 3 && parts[2] == "M"
	info.needsGripVel = strings.HasPrefix(info.moduleName, "EGK")

	floats := []struct {
		instance uint16
		name     string
		dst      *float64
	}{
		{paramMinPos, "min_pos", &info.minPos},
		{paramMaxPos, "max_pos", &info.maxPos},
		{paramMinVel, "min_vel", &info.minVel},
		{paramMaxVel, "max_vel", &info.maxVel},
		{paramMaxGripVel, "max_grp_vel", &info.maxGripVel},
		{paramMinGripForce, "min_grp_force", &info.minGripForce},
		{paramMaxGripForce, "max_grp_force", &info.maxGripForce},
		{paramReleaseDelta, "wp_release_delta", &info.releaseDelta},
	}
	for _, f := range floats {
		raw, err := d.io.ReadParam(ctx, f.instance, 2)
		if err != nil {
			return nil, fmt.Errorf("read the gripper's %s: %w", f.name, err)
		}
		if *f.dst, err = info.codec.float32(raw); err != nil {
			return nil, fmt.Errorf("read the gripper's %s: %w", f.name, err)
		}
	}
	if raw, err = d.io.ReadParam(ctx, paramSerialNoText, 8); err != nil {
		return nil, fmt.Errorf("read the gripper's serial number: %w", err)
	}
	info.serial = text(raw)
	if raw, err = d.io.ReadParam(ctx, paramSWVersionText, 11); err != nil {
		return nil, fmt.Errorf("read the gripper's firmware version: %w", err)
	}
	info.firmware = text(raw)

	d.info = info
	d.logger.Infof("connected to SCHUNK gripper %s (fieldbus %s, serial %s, firmware %s): positions %.2f to %.2f mm, speed up to %.1f mm/s",
		info.moduleName, fieldbusNames[info.fieldbus], info.serial, info.firmware, info.minPos, info.maxPos, info.maxVel)
	return info, nil
}

func text(raw []byte) string {
	return strings.TrimSpace(strings.TrimRight(string(raw), "\x00"))
}

func (d *Driver) readInput(ctx context.Context) ([]byte, error) {
	in, err := d.io.ReadParam(ctx, paramPLCInput, plcFrameLen/2)
	if err != nil {
		return nil, fmt.Errorf("read the gripper's status: %w", err)
	}
	if len(in) != plcFrameLen {
		return nil, fmt.Errorf("the gripper's status has %d bytes, want %d", len(in), plcFrameLen)
	}
	return in, nil
}

type command struct {
	bits     []int
	position int32
	velocity int32
	force    int32
}

// send hands one command to the gripper the way SCHUNK's library does (LIB
// driver.py, _send_cmd): it writes the idle frame, reads the command-received
// toggle, writes the command, and waits for the toggle to change.
func (d *Driver) send(ctx context.Context, cmd command) (uint64, error) {
	d.mu.Lock()
	info, err := d.infoLocked(ctx)
	if err != nil {
		d.mu.Unlock()
		return 0, err
	}
	gen, before, err := d.writeLocked(ctx, info, cmd)
	d.mu.Unlock()
	if err != nil {
		return 0, err
	}

	deadline := time.Now().Add(d.cfg.AckTimeout)
	for {
		in, err := d.readInput(ctx)
		if err != nil {
			return 0, err
		}
		if bit(in, statCommandToggle) != before {
			if bit(in, statNotFeasible) {
				return 0, fmt.Errorf("the gripper reports the command as not feasible (warning 0x%02X, %s)", in[offWarnCode], errorName(in[offWarnCode]))
			}
			return gen, nil
		}
		if time.Now().After(deadline) {
			return 0, fmt.Errorf("the gripper did not take the command within %v: %s", d.cfg.AckTimeout, describe(in, info.codec))
		}
		if err := sleep(ctx, d.cfg.PollInterval); err != nil {
			return 0, err
		}
	}
}

func (d *Driver) writeLocked(ctx context.Context, info *deviceInfo, cmd command) (gen uint64, toggle bool, err error) {
	if err := d.io.WriteParam(ctx, paramPLCOutput, idleFrame()); err != nil {
		return 0, false, fmt.Errorf("write the idle frame: %w", err)
	}
	in, err := d.readInput(ctx)
	if err != nil {
		return 0, false, err
	}
	frame := idleFrame()
	for _, b := range cmd.bits {
		if b == ctrlFastStop {
			frame[0] &^= 1 << ctrlFastStop
			continue
		}
		setBit(frame, b)
	}
	info.codec.putInt32(frame, offPosition, cmd.position)
	info.codec.putInt32(frame, offVelocity, cmd.velocity)
	info.codec.putInt32(frame, offForce, cmd.force)
	if err := d.io.WriteParam(ctx, paramPLCOutput, frame); err != nil {
		return 0, false, fmt.Errorf("write the command: %w", err)
	}
	d.gen++
	return d.gen, bit(in, statCommandToggle), nil
}

// await polls the status until done reports an outcome. It ends early when
// the gripper reports a fault, when another command replaces this one, when
// three status reads in a row fail, and at the timeout.
func (d *Driver) await(ctx context.Context, gen uint64, timeout time.Duration, faults bool, done func(in []byte) (bool, error)) error {
	d.waiting.Add(1)
	defer d.waiting.Add(-1)
	deadline := time.Now().Add(timeout)
	fails := 0
	var last []byte
	for {
		in, err := d.readInput(ctx)
		if err != nil {
			if fails++; fails >= 3 || ctx.Err() != nil {
				return err
			}
		} else {
			fails = 0
			last = in
			d.mu.Lock()
			current := d.gen
			d.mu.Unlock()
			if current != gen {
				return errSuperseded
			}
			if faults && bit(in, statError) {
				return faultOf(in)
			}
			if ok, err := done(in); err != nil || ok {
				return err
			}
		}
		if time.Now().After(deadline) {
			state := "no status was read"
			if last != nil {
				d.mu.Lock()
				c := d.info.codec
				d.mu.Unlock()
				state = describe(last, c)
			}
			return fmt.Errorf("the gripper did not finish within %v: %s", timeout, state)
		}
		if err := sleep(ctx, d.cfg.PollInterval); err != nil {
			return err
		}
	}
}

func sleep(ctx context.Context, d time.Duration) error {
	t := time.NewTimer(d)
	defer t.Stop()
	select {
	case <-ctx.Done():
		return ctx.Err()
	case <-t.C:
		return nil
	}
}

func faultOf(in []byte) *driver.FaultError {
	return &driver.FaultError{Code: uint16(in[offErrorCode]), Name: errorName(in[offErrorCode])}
}

// describe names the set status bits, for an error message.
func describe(in []byte, c codec) string {
	var names []string
	for n := 0; n < 32; n++ {
		if name, ok := statusBitNames[n]; ok && bit(in, n) {
			names = append(names, name)
		}
	}
	sort.Strings(names)
	return fmt.Sprintf("position %.2f mm, error 0x%02X, warning 0x%02X, status [%s]",
		float64(c.int32At(in, offPosition))/positionUnitPerMM, in[offErrorCode], in[offWarnCode], strings.Join(names, " "))
}

// prepare reads the status before a motion command and deals with a fault.
func (d *Driver) prepare(ctx context.Context) ([]byte, error) {
	if err := d.Connect(ctx); err != nil {
		return nil, err
	}
	in, err := d.readInput(ctx)
	if err != nil {
		return nil, err
	}
	if !bit(in, statError) {
		return in, nil
	}
	if !d.config().AutoAcknowledge {
		return nil, faultOf(in)
	}
	d.logger.Warnf("acknowledging the gripper's fault 0x%02X (%s) before the command", in[offErrorCode], errorName(in[offErrorCode]))
	if err := d.Acknowledge(ctx); err != nil {
		return nil, err
	}
	return d.readInput(ctx)
}

func (d *Driver) config() Config {
	d.mu.Lock()
	defer d.mu.Unlock()
	return d.cfg
}

func (d *Driver) deviceInfo() *deviceInfo {
	d.mu.Lock()
	defer d.mu.Unlock()
	return d.info
}

func (d *Driver) gpeBit(info *deviceInfo, cfg Config) []int {
	use := info.gpeAvailable
	if cfg.UseGPE != nil {
		use = *cfg.UseGPE
	}
	if use {
		return []int{ctrlUseGPE}
	}
	return nil
}

func micro(mm float64) int32 {
	return int32(math.Round(mm * positionUnitPerMM))
}

// Open releases a gripped part and moves the jaws to the open position.
func (d *Driver) Open(ctx context.Context) error {
	in, err := d.prepare(ctx)
	if err != nil {
		return err
	}
	cfg, info := d.config(), d.deviceInfo()
	if cfg.ReleaseBeforeOpen && (bit(in, statGripped) || bit(in, statPreHolding)) {
		if err := d.release(ctx); err != nil {
			return fmt.Errorf("release the part: %w", err)
		}
	}
	target := info.maxPos
	if cfg.OpenPositionMM != nil {
		target = *cfg.OpenPositionMM
	}
	speed := cfg.OpenSpeedMMS
	if speed <= 0 {
		speed = info.maxVel / 2
	}
	return d.moveTo(ctx, target, speed, false)
}

func (d *Driver) release(ctx context.Context) error {
	cfg, info := d.config(), d.deviceInfo()
	gen, err := d.send(ctx, command{bits: append([]int{ctrlReleaseWorkpiece}, d.gpeBit(info, cfg)...)})
	if err != nil {
		return err
	}
	return d.await(ctx, gen, cfg.MoveTimeout, true, func(in []byte) (bool, error) {
		return bit(in, statSuccess) && bit(in, statPositionReached), nil
	})
}

func (d *Driver) moveTo(ctx context.Context, positionMM, speedMMS float64, relative bool) error {
	cfg, info := d.config(), d.deviceInfo()
	if !relative && (positionMM < info.minPos || positionMM > info.maxPos) {
		return fmt.Errorf("position %.2f mm is outside the gripper's range of %.2f to %.2f mm", positionMM, info.minPos, info.maxPos)
	}
	if speedMMS < info.minVel || speedMMS > info.maxVel {
		return fmt.Errorf("speed %.2f mm/s is outside the gripper's range of %.2f to %.2f mm/s", speedMMS, info.minVel, info.maxVel)
	}
	kind := ctrlMoveAbsolute
	if relative {
		kind = ctrlMoveRelative
	}
	gen, err := d.send(ctx, command{
		bits:     append([]int{kind}, d.gpeBit(info, cfg)...),
		position: micro(positionMM),
		velocity: int32(math.Round(speedMMS * velocityUnitPerMMPerS)),
	})
	if err != nil {
		return err
	}
	return d.await(ctx, gen, cfg.MoveTimeout, true, func(in []byte) (bool, error) {
		if bit(in, statNotFeasible) {
			return false, fmt.Errorf("the gripper reports the move as not feasible (warning 0x%02X, %s)", in[offWarnCode], errorName(in[offWarnCode]))
		}
		return bit(in, statSuccess) && bit(in, statPositionReached), nil
	})
}

// Grab closes the jaws on a part. The outcomes are the ones that SCHUNK's
// library waits for (LIB driver.py, grip): gripped, no workpiece detected,
// wrong workpiece gripped, and workpiece lost.
func (d *Driver) Grab(ctx context.Context) (bool, error) {
	if _, err := d.prepare(ctx); err != nil {
		return false, err
	}
	cfg, info := d.config(), d.deviceInfo()
	cmd := command{
		bits:  append([]int{ctrlGripWorkpiece}, d.gpeBit(info, cfg)...),
		force: int32(math.Round(cfg.ForcePercent)),
	}
	if cfg.GripPositionMM != nil {
		cmd.bits[0] = ctrlGripAtPosition
		cmd.position = micro(*cfg.GripPositionMM)
	}
	speed := cfg.GripSpeedMMS
	if speed <= 0 && info.needsGripVel {
		// UNVERIFIED: SCHUNK's ROS driver gives an EGK a grip velocity with
		// every grip, and no source says what an EGK does with velocity 0.
		speed = math.Max(info.maxGripVel/2, info.minVel)
	}
	cmd.velocity = int32(math.Round(speed * velocityUnitPerMMPerS))

	gen, err := d.send(ctx, cmd)
	if err != nil {
		return false, err
	}
	held := false
	err = d.await(ctx, gen, cfg.MoveTimeout, true, func(in []byte) (bool, error) {
		switch {
		case bit(in, statGripped) && bit(in, statSuccess):
			held = true
			return true, nil
		case bit(in, statNoWorkpiece):
			return true, nil
		case bit(in, statWrongWorkpiece):
			d.logger.Warnf("the gripper reports a part of the wrong width at %.2f mm", float64(info.codec.int32At(in, offPosition))/positionUnitPerMM)
			return true, nil
		case bit(in, statWorkpieceLost):
			d.logger.Warn("the gripper reports that it lost the part")
			return true, nil
		case bit(in, statNotFeasible):
			return false, fmt.Errorf("the gripper reports the grip as not feasible (warning 0x%02X, %s)", in[offWarnCode], errorName(in[offWarnCode]))
		}
		return false, nil
	})
	return held, err
}

// Stop halts jaws that move. It sends nothing when no command is waiting and
// the jaws stand still, because viam-server also calls Stop when a client's
// session ends, and a stop command to a gripper that holds a part might end
// the grip. UNVERIFIED: what the stop bit does to an established grip.
func (d *Driver) Stop(ctx context.Context) error {
	if err := d.Connect(ctx); err != nil {
		return err
	}
	cfg, info := d.config(), d.deviceInfo()
	if d.waiting.Load() == 0 {
		in, err := d.readInput(ctx)
		if err != nil {
			return err
		}
		vel, err := d.actualVelocity(ctx, info)
		if err != nil {
			return err
		}
		if bit(in, statError) || math.Abs(vel) < movingThresholdMMS {
			return nil
		}
	}
	gen, err := d.send(ctx, command{bits: append([]int{ctrlStop}, d.gpeBit(info, cfg)...)})
	if err != nil {
		return err
	}
	return d.await(ctx, gen, cfg.AckTimeout, false, func(in []byte) (bool, error) {
		return bit(in, statSuccess) || bit(in, statError), nil
	})
}

func (d *Driver) actualVelocity(ctx context.Context, info *deviceInfo) (float64, error) {
	raw, err := d.io.ReadParam(ctx, paramActualVel, 2)
	if err != nil {
		return 0, fmt.Errorf("read the gripper's speed: %w", err)
	}
	return info.codec.float32(raw)
}

// Acknowledge clears the gripper's fault (LIB driver.py, acknowledge).
func (d *Driver) Acknowledge(ctx context.Context) error {
	gen, err := d.send(ctx, command{bits: []int{ctrlAcknowledge}})
	if err != nil {
		return err
	}
	return d.await(ctx, gen, d.config().AckTimeout, false, func(in []byte) (bool, error) {
		return bit(in, statReady) && !bit(in, statError), nil
	})
}

// Reference is not a command of these grippers: bkstools notes that its
// reference command "is no longer necessary" (BKS bks_module.py, reference).
func (d *Driver) Reference(context.Context) error {
	return fmt.Errorf("an EGU, EGK or EZU gripper needs no referencing: %w", driver.ErrUnsupported)
}

// SetForce sets the grip force in percent. SCHUNK's library notes that the
// value "can exceed 100 for strong grips" (LIB driver.py, grip).
func (d *Driver) SetForce(_ context.Context, percent float64) error {
	if percent <= 0 || percent > 200 {
		return fmt.Errorf("grip force %.1f %% is outside 0 to 200 %%", percent)
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	d.cfg.ForcePercent = percent
	return nil
}

// SetSpeed sets the opening speed, and the grip speed up to max_grp_vel.
func (d *Driver) SetSpeed(ctx context.Context, mmPerSec float64) error {
	if err := d.Connect(ctx); err != nil {
		return err
	}
	d.mu.Lock()
	defer d.mu.Unlock()
	if mmPerSec < d.info.minVel || mmPerSec > d.info.maxVel {
		return fmt.Errorf("speed %.2f mm/s is outside the gripper's range of %.2f to %.2f mm/s", mmPerSec, d.info.minVel, d.info.maxVel)
	}
	d.cfg.OpenSpeedMMS = mmPerSec
	d.cfg.GripSpeedMMS = math.Min(mmPerSec, d.info.maxGripVel)
	return nil
}

// Status reads plc_sync_input and the jaw speed.
func (d *Driver) Status(ctx context.Context) (driver.Status, error) {
	if err := d.Connect(ctx); err != nil {
		return driver.Status{}, err
	}
	info := d.deviceInfo()
	in, err := d.readInput(ctx)
	if err != nil {
		return driver.Status{}, err
	}
	vel, err := d.actualVelocity(ctx, info)
	if err != nil {
		return driver.Status{}, err
	}
	width := float64(info.codec.int32At(in, offPosition)) / positionUnitPerMM
	bits := map[string]interface{}{}
	for n, name := range statusBitNames {
		bits[name] = bit(in, n)
	}
	st := driver.Status{
		Ready:        bit(in, statReady) && !bit(in, statError),
		Moving:       math.Abs(vel) >= movingThresholdMMS,
		Holding:      bit(in, statGripped),
		HoldingKnown: true,
		WidthMM:      &width,
		Detail: map[string]interface{}{
			"plc_sync_input_hex": strings.ToUpper(hex.EncodeToString(in)),
			"status_bits":        bits,
			"position_mm":        width,
			"speed_mm_s":         vel,
			"error_code":         int(in[offErrorCode]),
			"error_name":         errorName(in[offErrorCode]),
			"warning_code":       int(in[offWarnCode]),
			"warning_name":       errorName(in[offWarnCode]),
			"additional_code":    int(in[offAdditional]),
			"device":             infoMap(info),
		},
	}
	if bit(in, statError) {
		st.Fault = faultOf(in)
	}
	return st, nil
}

func infoMap(info *deviceInfo) map[string]interface{} {
	return map[string]interface{}{
		"module_type":      info.moduleName,
		"module_type_code": info.moduleType,
		"fieldbus":         fieldbusNames[info.fieldbus],
		"fieldbus_code":    info.fieldbus,
		"serial_number":    info.serial,
		"firmware":         info.firmware,
		"min_pos_mm":       info.minPos,
		"max_pos_mm":       info.maxPos,
		"min_vel_mm_s":     info.minVel,
		"max_vel_mm_s":     info.maxVel,
		"max_grp_vel_mm_s": info.maxGripVel,
		"min_grp_force":    info.minGripForce,
		"max_grp_force":    info.maxGripForce,
		"wp_release_delta": info.releaseDelta,
		"gpe_available":    info.gpeAvailable,
	}
}

// Command runs the diagnostic commands of this control interface.
func (d *Driver) Command(ctx context.Context, name string, args map[string]interface{}) (map[string]interface{}, bool, error) {
	switch name {
	case "read_registers":
		instance, err := driver.Number(args, "parameter")
		if err != nil {
			return nil, true, err
		}
		count, err := driver.OptionalNumber(args, "count", 1)
		if err != nil {
			return nil, true, err
		}
		raw, err := d.io.ReadParam(ctx, uint16(instance), int(count))
		if err != nil {
			return nil, true, err
		}
		regs := make([]interface{}, 0, len(raw)/2)
		for i := 0; i+1 < len(raw); i += 2 {
			regs = append(regs, int(raw[i])<<8|int(raw[i+1]))
		}
		return map[string]interface{}{"hex": strings.ToUpper(hex.EncodeToString(raw)), "registers": regs}, true, nil
	case "write_registers":
		if !driver.Bool(args, "confirm") {
			return nil, true, errors.New(`write_registers changes the gripper's parameters; repeat the command with "confirm": true`)
		}
		instance, err := driver.Number(args, "parameter")
		if err != nil {
			return nil, true, err
		}
		s, _ := args["hex"].(string)
		data, err := hex.DecodeString(s)
		if err != nil || len(data) == 0 || len(data)%2 != 0 {
			return nil, true, errors.New(`write_registers needs "hex": an even number of bytes as hex digits, in wire order`)
		}
		return map[string]interface{}{}, true, d.io.WriteParam(ctx, uint16(instance), data)
	case "move_to", "move_relative":
		if _, err := d.prepare(ctx); err != nil {
			return nil, true, err
		}
		key := "position_mm"
		if name == "move_relative" {
			key = "delta_mm"
		}
		pos, err := driver.Number(args, key)
		if err != nil {
			return nil, true, err
		}
		info := d.deviceInfo()
		speed, err := driver.OptionalNumber(args, "speed_mm_s", info.minVel)
		if err != nil {
			return nil, true, err
		}
		return map[string]interface{}{}, true, d.moveTo(ctx, pos, speed, name == "move_relative")
	case "release":
		if _, err := d.prepare(ctx); err != nil {
			return nil, true, err
		}
		return map[string]interface{}{}, true, d.release(ctx)
	case "fast_stop":
		// Fast stop is low active and leaves the gripper in the fault
		// ERR_FAST_STOP (LIB driver.py, fast_stop).
		gen, err := d.send(ctx, command{bits: []int{ctrlFastStop}})
		if err != nil {
			return nil, true, err
		}
		err = d.await(ctx, gen, d.config().AckTimeout, false, func(in []byte) (bool, error) {
			return bit(in, statError), nil
		})
		return map[string]interface{}{}, true, err
	}
	return nil, false, nil
}

// Close closes the link and sends nothing, so the gripper keeps its state.
func (d *Driver) Close(context.Context) error {
	return d.io.Close()
}
