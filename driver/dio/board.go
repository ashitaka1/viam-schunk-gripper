package dio

import (
	"context"

	"go.viam.com/rdk/components/board"
)

// BoardIO sets and reads the signals through a Viam board component, such as a
// USB or Ethernet IO module with 24 V outputs. A board keeps a GPIO pin at the
// level that was last set, and viam-server does not reset pins when a client's
// session ends.
type BoardIO struct {
	board board.Board
}

// NewBoardIO returns an IO over the board. Pin names are the board's own.
func NewBoardIO(b board.Board) *BoardIO {
	return &BoardIO{board: b}
}

// SetOutput sets the pin's level.
func (b *BoardIO) SetOutput(ctx context.Context, pin string, high bool) error {
	p, err := b.board.GPIOPinByName(pin)
	if err != nil {
		return err
	}
	return p.Set(ctx, high, nil)
}

// ReadOutput reads the pin's level.
func (b *BoardIO) ReadOutput(ctx context.Context, pin string) (bool, error) {
	return b.ReadInput(ctx, pin)
}

// ReadInput reads the pin's level.
func (b *BoardIO) ReadInput(ctx context.Context, pin string) (bool, error) {
	p, err := b.board.GPIOPinByName(pin)
	if err != nil {
		return false, err
	}
	return p.Get(ctx, nil)
}

// Detail names the board.
func (b *BoardIO) Detail(context.Context) map[string]interface{} {
	return map[string]interface{}{"board": b.board.Name().ShortName()}
}

// Close does nothing: viam-server owns the board.
func (b *BoardIO) Close() error {
	return nil
}
