package egk

import (
	"context"
	"encoding/hex"
	"encoding/json"
	"fmt"
	"io"
	"net/http"
	"net/url"
	"strings"
	"time"

	"github.com/ashitaka1/viam-schunk-gripper/modbus"
)

// ParamIO reads and writes a gripper's parameters by instance. Both
// implementations return and accept a parameter's bytes in the same order, so
// the driver above them does not know which one it uses.
type ParamIO interface {
	// ReadParam reads the parameter's bytes, two for each register.
	ReadParam(ctx context.Context, instance uint16, registers int) ([]byte, error)
	// WriteParam writes the parameter's bytes. Their count is even.
	WriteParam(ctx context.Context, instance uint16, data []byte) error
	Close() error
}

// modbusParams reaches the parameters as Modbus holding registers.
type modbusParams struct {
	client *modbus.Client
}

// NewModbusParams returns a ParamIO over a Modbus client.
func NewModbusParams(client *modbus.Client) ParamIO {
	return &modbusParams{client: client}
}

func (m *modbusParams) ReadParam(ctx context.Context, instance uint16, registers int) ([]byte, error) {
	// The register address is the instance minus one (protocol.go).
	return m.client.ReadHoldingRegisters(ctx, instance-1, uint16(registers))
}

func (m *modbusParams) WriteParam(ctx context.Context, instance uint16, data []byte) error {
	return m.client.WriteMultipleRegisters(ctx, instance-1, data)
}

func (m *modbusParams) Close() error {
	return m.client.Close()
}

// httpParams reaches the parameters through the web server of a PROFINET,
// EtherNet/IP or EtherCAT gripper. A read is GET /adi/data.json with the query
// inst=0x0040&count=1, which answers a JSON array with one string of hex
// digits. A write is POST /adi/update.json with the form fields inst and value
// (LIB driver.py, _read_param_now and _write_param_now).
type httpParams struct {
	base   string
	client *http.Client
}

// NewHTTPParams returns a ParamIO over the gripper's web server at host:port.
func NewHTTPParams(hostPort string, timeout time.Duration) ParamIO {
	return &httpParams{base: "http://" + hostPort, client: &http.Client{Timeout: timeout}}
}

func instanceString(instance uint16) string {
	return fmt.Sprintf("0x%04X", instance)
}

func (h *httpParams) ReadParam(ctx context.Context, instance uint16, registers int) ([]byte, error) {
	q := url.Values{"inst": {instanceString(instance)}, "count": {"1"}}
	req, err := http.NewRequestWithContext(ctx, http.MethodGet, h.base+"/adi/data.json?"+q.Encode(), nil)
	if err != nil {
		return nil, err
	}
	resp, err := h.client.Do(req)
	if err != nil {
		return nil, fmt.Errorf("read parameter %s: %w", instanceString(instance), err)
	}
	defer resp.Body.Close()
	body, err := io.ReadAll(io.LimitReader(resp.Body, 1<<16))
	if err != nil {
		return nil, fmt.Errorf("read parameter %s: %w", instanceString(instance), err)
	}
	if resp.StatusCode != http.StatusOK {
		return nil, fmt.Errorf("read parameter %s: the gripper answered HTTP %d", instanceString(instance), resp.StatusCode)
	}
	var values []string
	if err := json.Unmarshal(body, &values); err != nil {
		return nil, fmt.Errorf("read parameter %s: %w", instanceString(instance), err)
	}
	if len(values) != 1 {
		return nil, fmt.Errorf("read parameter %s: the gripper answered %d values, want 1", instanceString(instance), len(values))
	}
	data, err := hex.DecodeString(values[0])
	if err != nil {
		return nil, fmt.Errorf("read parameter %s: %w", instanceString(instance), err)
	}
	// The web server leaves out trailing bytes of some parameters, and the
	// library pads them with zeros (LIB driver.py, _read_param_now).
	for len(data) < 2*registers {
		data = append(data, 0)
	}
	return data[:2*registers], nil
}

func (h *httpParams) WriteParam(ctx context.Context, instance uint16, data []byte) error {
	form := url.Values{"inst": {instanceString(instance)}, "value": {strings.ToUpper(hex.EncodeToString(data))}}
	req, err := http.NewRequestWithContext(ctx, http.MethodPost, h.base+"/adi/update.json", strings.NewReader(form.Encode()))
	if err != nil {
		return err
	}
	req.Header.Set("Content-Type", "application/x-www-form-urlencoded")
	resp, err := h.client.Do(req)
	if err != nil {
		return fmt.Errorf("write parameter %s: %w", instanceString(instance), err)
	}
	defer resp.Body.Close()
	_, _ = io.Copy(io.Discard, io.LimitReader(resp.Body, 1<<16))
	if resp.StatusCode < 200 || resp.StatusCode > 299 {
		return fmt.Errorf("write parameter %s: the gripper answered HTTP %d", instanceString(instance), resp.StatusCode)
	}
	return nil
}

func (h *httpParams) Close() error {
	h.client.CloseIdleConnections()
	return nil
}
