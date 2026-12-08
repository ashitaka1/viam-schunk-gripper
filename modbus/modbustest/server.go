// Package modbustest is a Modbus server for tests. It listens on a TCP port and
// answers Read Holding Registers and Write Multiple Registers in MBAP or RTU
// framing from a Handler.
package modbustest

import (
	"encoding/binary"
	"io"
	"net"
	"sync"

	"github.com/ashitaka1/viam-schunk-gripper/modbus"
)

// Handler answers the two function codes. A nonzero exception code is sent
// back as a Modbus exception response.
type Handler interface {
	ReadHolding(address, count uint16) (data []byte, exception byte)
	WriteMultiple(address uint16, data []byte) (exception byte)
}

// Server is a Modbus server on a local TCP port.
type Server struct {
	handler Handler
	framing modbus.Framing
	unitID  byte

	mu       sync.Mutex
	listener net.Listener
	conns    map[net.Conn]struct{}
	silent   bool
	wg       sync.WaitGroup
}

// Start listens on a free local port.
func Start(handler Handler, framing modbus.Framing, unitID byte) (*Server, error) {
	s := &Server{handler: handler, framing: framing, unitID: unitID, conns: map[net.Conn]struct{}{}}
	l, err := net.Listen("tcp", "127.0.0.1:0")
	if err != nil {
		return nil, err
	}
	s.listener = l
	s.wg.Add(1)
	go s.accept(l)
	return s, nil
}

// Addr is the address that the server listens on.
func (s *Server) Addr() string {
	s.mu.Lock()
	defer s.mu.Unlock()
	return s.listener.Addr().String()
}

// SetSilent makes the server read requests without answering them, as a device
// that has lost power on a live bus does.
func (s *Server) SetSilent(silent bool) {
	s.mu.Lock()
	defer s.mu.Unlock()
	s.silent = silent
}

// DropConnections closes every open connection. The listener stays open, so a
// client can connect again.
func (s *Server) DropConnections() {
	s.mu.Lock()
	defer s.mu.Unlock()
	for c := range s.conns {
		_ = c.Close()
	}
}

// Close stops the server.
func (s *Server) Close() {
	s.mu.Lock()
	_ = s.listener.Close()
	for c := range s.conns {
		_ = c.Close()
	}
	s.mu.Unlock()
	s.wg.Wait()
}

func (s *Server) accept(l net.Listener) {
	defer s.wg.Done()
	for {
		conn, err := l.Accept()
		if err != nil {
			return
		}
		s.mu.Lock()
		s.conns[conn] = struct{}{}
		s.mu.Unlock()
		s.wg.Add(1)
		go func() {
			defer s.wg.Done()
			s.serve(conn)
			s.mu.Lock()
			delete(s.conns, conn)
			s.mu.Unlock()
			_ = conn.Close()
		}()
	}
}

func (s *Server) serve(conn net.Conn) {
	for {
		var pdu []byte
		var tid uint16
		var err error
		if s.framing == modbus.FramingTCP {
			tid, pdu, err = readTCP(conn)
		} else {
			pdu, err = s.readRTU(conn)
		}
		if err != nil {
			return
		}
		if pdu == nil {
			continue // a frame for another device
		}
		s.mu.Lock()
		silent := s.silent
		s.mu.Unlock()
		if silent {
			continue
		}
		resp := s.answer(pdu)
		var frame []byte
		if s.framing == modbus.FramingTCP {
			frame = make([]byte, 7, 7+len(resp))
			binary.BigEndian.PutUint16(frame[0:], tid)
			binary.BigEndian.PutUint16(frame[4:], uint16(1+len(resp)))
			frame[6] = s.unitID
			frame = append(frame, resp...)
		} else {
			frame = append([]byte{s.unitID}, resp...)
			crc := crc16(frame)
			frame = append(frame, byte(crc), byte(crc>>8))
		}
		if _, err := conn.Write(frame); err != nil {
			return
		}
	}
}

func readTCP(conn net.Conn) (uint16, []byte, error) {
	head := make([]byte, 7)
	if _, err := io.ReadFull(conn, head); err != nil {
		return 0, nil, err
	}
	body := make([]byte, int(binary.BigEndian.Uint16(head[4:]))-1)
	if _, err := io.ReadFull(conn, body); err != nil {
		return 0, nil, err
	}
	return binary.BigEndian.Uint16(head[0:]), body, nil
}

func (s *Server) readRTU(conn net.Conn) ([]byte, error) {
	head := make([]byte, 7)
	if _, err := io.ReadFull(conn, head); err != nil {
		return nil, err
	}
	rest := 1 // a read request is 8 bytes
	if head[1] == modbus.FuncWriteMultipleRegisters {
		rest = int(head[6]) + 2
	}
	tail := make([]byte, rest)
	if _, err := io.ReadFull(conn, tail); err != nil {
		return nil, err
	}
	frame := append(head, tail...)
	crc := crc16(frame[:len(frame)-2])
	if frame[len(frame)-2] != byte(crc) || frame[len(frame)-1] != byte(crc>>8) {
		return nil, io.ErrUnexpectedEOF
	}
	if frame[0] != s.unitID {
		return nil, nil
	}
	return frame[1 : len(frame)-2], nil
}

func (s *Server) answer(pdu []byte) []byte {
	exception := func(code byte) []byte { return []byte{pdu[0] | 0x80, code} }
	switch pdu[0] {
	case modbus.FuncReadHoldingRegisters:
		if len(pdu) != 5 {
			return exception(modbus.ExIllegalDataValue)
		}
		count := binary.BigEndian.Uint16(pdu[3:])
		data, ex := s.handler.ReadHolding(binary.BigEndian.Uint16(pdu[1:]), count)
		if ex != 0 {
			return exception(ex)
		}
		return append([]byte{pdu[0], byte(len(data))}, data...)
	case modbus.FuncWriteMultipleRegisters:
		if len(pdu) < 6 || len(pdu) != 6+int(pdu[5]) {
			return exception(modbus.ExIllegalDataValue)
		}
		if ex := s.handler.WriteMultiple(binary.BigEndian.Uint16(pdu[1:]), pdu[6:]); ex != 0 {
			return exception(ex)
		}
		return append([]byte{}, pdu[:5]...)
	default:
		return exception(modbus.ExIllegalFunction)
	}
}

// crc16 is the Modbus RTU checksum (MODBUS over Serial Line V1.02, section
// 2.5.1.2). The server computes it apart from the client, so a client error in
// the checksum fails the tests.
func crc16(data []byte) uint16 {
	crc := uint16(0xFFFF)
	for _, b := range data {
		crc ^= uint16(b)
		for i := 0; i < 8; i++ {
			lsb := crc & 1
			crc >>= 1
			if lsb == 1 {
				crc ^= 0xA001
			}
		}
	}
	return crc
}
