// Package driver defines what the gripper model needs from a SCHUNK gripper's
// control interface. Each control interface has its own implementation: package
// egk for the EGU, EGK and EZU grippers' parameter protocol, and package dio for
// grippers that 24 V digital signals command.
package driver

import (
	"context"
	"errors"
	"fmt"
)

// ErrUnsupported is returned by a driver for a command that its control
// interface does not have.
var ErrUnsupported = errors.New("the gripper's control interface does not support this command")

// FaultError says that the device reports a fault. The device stays in the
// fault state until Acknowledge succeeds.
type FaultError struct {
	Code uint16
	Name string
}

func (e *FaultError) Error() string {
	return fmt.Sprintf("the gripper reports fault 0x%02X (%s); acknowledge it with the DoCommand {\"command\": \"acknowledge\"}", e.Code, e.Name)
}

// Status is the state that a driver reads from its device. It commands no
// motion.
type Status struct {
	// Ready says that the device accepts motion commands.
	Ready bool
	// Moving says that the jaws are in motion.
	Moving bool
	// Holding says that the jaws are closed on a part. It is meaningful only
	// when HoldingKnown is true.
	Holding bool
	// HoldingKnown is false when the control interface gives no evidence about
	// a part, as with a digital-signal gripper that has no sensors.
	HoldingKnown bool
	// Fault is the device's fault, or nil.
	Fault *FaultError
	// WidthMM is the distance between the jaws, when the device reports one.
	WidthMM *float64
	// Detail has the driver's own fields, for the status DoCommand.
	Detail map[string]interface{}
}

// Driver commands one gripper. Open and Grab block until the jaws have stopped,
// the device reports a fault, or ctx ends. When ctx ends first, the driver
// returns the context's error and leaves the device as it is; the caller
// decides whether to call Stop. A driver reconnects by itself: a call after a
// lost link dials again.
type Driver interface {
	// Connect reaches the device and reads its identity and limits. It moves
	// nothing.
	Connect(ctx context.Context) error
	// Status reads the device's state. It moves nothing.
	Status(ctx context.Context) (Status, error)
	// Open opens the jaws to the configured open width.
	Open(ctx context.Context) error
	// Grab closes the jaws with the configured force and says whether they
	// hold a part. The device keeps gripping after Grab returns.
	Grab(ctx context.Context) (bool, error)
	// Stop halts jaws that are in motion. It leaves a grip that is already
	// established as it is.
	Stop(ctx context.Context) error
	// Acknowledge clears the device's fault.
	Acknowledge(ctx context.Context) error
	// Reference runs the device's referencing or homing motion.
	Reference(ctx context.Context) error
	// SetForce sets the grip force for later Grab calls, in percent.
	SetForce(ctx context.Context, percent float64) error
	// SetSpeed sets the jaw speed for later Open and Grab calls, in mm/s.
	SetSpeed(ctx context.Context, mmPerSec float64) error
	// Command runs a driver-specific diagnostic command. handled is false when
	// the driver does not know the command.
	Command(ctx context.Context, name string, args map[string]interface{}) (result map[string]interface{}, handled bool, err error)
	// Close releases the link. It sends no command, so the device keeps its
	// commanded state.
	Close(ctx context.Context) error
}
