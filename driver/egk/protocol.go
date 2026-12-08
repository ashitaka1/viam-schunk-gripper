// Package egk drives the SCHUNK EGU, EGK and EZU mechatronic grippers through
// their parameter protocol, over Modbus RTU or over the HTTP interface of the
// Ethernet variants.
//
// SCHUNK's manuals for the protocol are behind a login, so every constant here
// comes from the two open-source clients that SCHUNK publishes, and each
// comment names the file:
//
//   - LIB: github.com/SCHUNK-SE-Co-KG/schunk_mechatronic_gripper at commit
//     59dcb371486b7f24bb315c9cd4912675355132ab, under
//     schunk_gripper_library/schunk_gripper_library/.
//   - BKS: github.com/SCHUNK-SE-Co-KG/bkstools at commit
//     81e7a66ae8f188eb724799f9b55be28395c62dfd, under bkstools/bks_lib/.
//
// A value marked UNVERIFIED is an assumption that neither source settles. The
// README lists them all.
package egk

import (
	"encoding/binary"
	"fmt"
	"math"
)

// Parameter instances. A parameter's Modbus holding register address is its
// instance minus one (LIB driver.py, _read_param_now and _write_param_now:
// "address=int(param, 16) - 1"; BKS bks_modbus.py: "register_address =
// parameter_id - 1"). The register counts are from LIB
// config/readable_parameters.json.
const (
	paramPLCInput      uint16 = 0x0040 // plc_sync_input, 8 registers: status, position, reserved, diagnosis
	paramPLCOutput     uint16 = 0x0048 // plc_sync_output, 8 registers: control, position, velocity, force
	paramActualVel     uint16 = 0x0238 // actual_vel, float, mm/s
	paramModuleType    uint16 = 0x0500 // module_type, enum
	paramReleaseDelta  uint16 = 0x0540 // wp_release_delta, float, mm
	paramMinPos        uint16 = 0x0600 // min_pos, float, mm
	paramMaxPos        uint16 = 0x0608 // max_pos, float, mm
	paramMinVel        uint16 = 0x0628 // min_vel, float, mm/s
	paramMaxVel        uint16 = 0x0630 // max_vel, float, mm/s
	paramMaxGripVel    uint16 = 0x0650 // max_grp_vel, float, mm/s
	paramMinGripForce  uint16 = 0x0658 // min_grp_force, float
	paramMaxGripForce  uint16 = 0x0660 // max_grp_force, float
	paramSerialNoText  uint16 = 0x1000 // serial_no_txt, char[16]
	paramSWVersionText uint16 = 0x1118 // sw_version_txt, char[22]
	paramFieldbusType  uint16 = 0x1130 // fieldbus_type, enum
)

// plcFrameLen is the length of plc_sync_input and of plc_sync_output: four
// 32-bit fields (LIB config/readable_parameters.json, "struct(uint32 int32
// uint32 uint32)" and "struct(uint32 int32 int32 uint32)").
const plcFrameLen = 16

// Byte offsets in the two frames (LIB driver.py: set_target_position writes
// bytes 4 to 8, set_target_speed 8 to 12, set_gripping_force 12 to 16,
// get_actual_position reads bytes 4 to 8, and error_byte, warning_byte and
// additional_byte are 12, 14 and 15).
const (
	offWord       = 0
	offPosition   = 4
	offVelocity   = 8
	offForce      = 12
	offErrorCode  = 12
	offWarnCode   = 14
	offAdditional = 15
)

// Control word bits (BKS bks_base_common.py, SetupControlword). Bit n is bit
// n%8 of byte n/8 of the frame (LIB driver.py, set_control_bit).
const (
	ctrlFastStop          = 0 // low active: 0 triggers a fast stop
	ctrlStop              = 1
	ctrlAcknowledge       = 2
	ctrlPrepareShutdown   = 3
	ctrlSoftReset         = 4
	ctrlEmergencyRelease  = 5
	ctrlRepeatToggle      = 6
	ctrlGripDirection     = 7 // 1 grips from the inside, outward
	ctrlJogMinus          = 8
	ctrlJogPlus           = 9
	ctrlReleaseWorkpiece  = 11
	ctrlGripWorkpiece     = 12
	ctrlMoveAbsolute      = 13
	ctrlMoveRelative      = 14
	ctrlGripAtPosition    = 16
	ctrlBrakeTest         = 30     // LIB driver.py, brake_test
	ctrlUseGPE            = 31     // grip force and position maintenance
	positionUnitPerMM     = 1000.0 // positions are in micrometers (LIB driver.py, move_to_position)
	velocityUnitPerMMPerS = 1000.0 // velocities are in micrometers per second (the same)
)

// Status word bits (BKS bks_base_common.py, SetupStatusword).
const (
	statReady            = 0
	statControlAuthority = 1
	statReadyForShutdown = 2
	statNotFeasible      = 3
	statSuccess          = 4
	statCommandToggle    = 5
	statWarning          = 6
	statError            = 7
	statEmergencyRelease = 8
	statSoftwareLimit    = 9
	statNoWorkpiece      = 11
	statGripped          = 12
	statPositionReached  = 13
	statPreHolding       = 14
	statMovingVelocity   = 15
	statWorkpieceLost    = 16
	statWrongWorkpiece   = 17
	statBrakeActive      = 31
)

var statusBitNames = map[int]string{
	statReady: "ready_for_operation", statControlAuthority: "control_authority",
	statReadyForShutdown: "ready_for_shutdown", statNotFeasible: "not_feasible",
	statSuccess: "command_successfully_processed", statCommandToggle: "command_received_toggle",
	statWarning: "warning", statError: "error", statEmergencyRelease: "released_for_manual_movement",
	statSoftwareLimit: "software_limit", statNoWorkpiece: "no_workpiece_detected",
	statGripped: "gripped", statPositionReached: "position_reached", statPreHolding: "pre_holding",
	statMovingVelocity: "moving_velocity_controlled", statWorkpieceLost: "workpiece_lost",
	statWrongWorkpiece: "wrong_workpiece_detected", statBrakeActive: "brake_active",
}

// fieldbusProfinet is the fieldbus_type value of a PROFINET gripper, which
// sends the numeric fields of both frames and every numeric parameter in the
// opposite byte order (LIB config/fieldbus_types.json; LIB driver.py, the
// `self.fieldbus == "PN"` branches).
const fieldbusProfinet = 1

// fieldbusNames is LIB config/fieldbus_types.json.
var fieldbusNames = map[int]string{1: "PN", 2: "EI", 3: "EC", 7: "MB"}

// moduleTypeNames is LIB config/module_types.json. In a name, M is a gripper
// with grip force and position maintenance and N is one without it (LIB
// driver.py, gpe_available).
var moduleTypeNames = map[int]string{
	6: "EGU_50_N_B", 7: "EGU_60_N_B", 8: "EGU_70_N_B", 9: "EGU_80_N_B",
	10: "EGU_50_M_B", 11: "EGU_60_M_B", 12: "EGU_70_M_B", 13: "EGU_80_M_B",
	14: "EGK_25_N_B", 15: "EGK_40_N_B", 16: "EGK_50_N_B",
	17: "EGK_25_M_B", 18: "EGK_40_M_B", 19: "EGK_50_M_B",
	20: "EGU_50_N_SD", 21: "EGU_60_N_SD", 22: "EGU_70_N_SD", 23: "EGU_80_N_SD",
	24: "EGU_50_M_SD", 25: "EGU_60_M_SD", 26: "EGU_70_M_SD", 27: "EGU_80_M_SD",
	28: "EZU_30_N_B", 29: "EZU_35_N_B", 30: "EZU_40_N_B",
	31: "EZU_30_M_B", 32: "EZU_35_M_B", 33: "EZU_40_M_B",
	34: "EZU_30_N_SD", 35: "EZU_35_N_SD", 36: "EZU_40_N_SD",
	37: "EZU_30_M_SD", 38: "EZU_35_M_SD", 39: "EZU_40_M_SD",
}

// errorNames is the part of eErrorCode in BKS bks_firmware_enums.py that a
// gripper reports as an error or a warning code.
var errorNames = map[byte]string{
	0x00: "ERR_NONE", 0x03: "ERR_NO_RIGHTS", 0x04: "INF_UNKNOWN_CMD", 0x05: "INF_FAILED",
	0x12: "INF_WRONG_TYPE", 0x14: "INF_NO_AUTHORITY", 0x1B: "INF_VAL_LIM_MAX", 0x1C: "INF_VAL_LIM_MIN",
	0x28: "ERR_BT_FAILED", 0x6C: "ERR_MOT_TEMP_LO", 0x6D: "ERR_MOT_TEMP_HI",
	0x70: "ERR_LGC_TEMP_LO", 0x71: "ERR_LGC_TEMP_HI", 0x72: "ERR_LGC_VOLT_LO", 0x73: "ERR_LGC_VOLT_HI",
	0x74: "ERR_MOT_VOLT_LO", 0x75: "ERR_MOT_VOLT_HI", 0x7C: "ERR_REBOOT", 0x7E: "ERR_POWER_STAGE",
	0x89: "ERR_ZV_NOT_FOUND", 0x8A: "ERR_ENC_PHASE", 0x8B: "ERR_ENC_SIN_LO", 0x8C: "ERR_ENC_SIN_HI",
	0x8D: "ERR_ENC_COS_LO", 0x8E: "ERR_ENC_COS_HI", 0x8F: "ERR_ENC_SHORTCUT",
	0x90: "WRN_LGC_TEMP_LO", 0x91: "WRN_LGC_TEMP_HI", 0x92: "WRN_MOT_TEMP_LO", 0x93: "WRN_MOT_TEMP_HI",
	0x94: "WRN_NOT_FEASIBLE", 0x96: "WRN_LGC_VOLT_LO", 0x97: "WRN_LGC_VOLT_HI",
	0x98: "WRN_MOT_VOLT_LO", 0x99: "WRN_MOT_VOLT_HI", 0x9B: "WRN_FLASH_FAILED", 0x9C: "WRN_ERASE_FAILED",
	0x9D: "WRN_FACT_FAILED", 0x9E: "WRN_AUTH_FAILED", 0x9F: "WRN_SD_NOT_PREP", 0xA1: "WRN_NO_PART",
	0xB4: "ERR_ENC_PULSES", 0xB5: "ERR_ENC_NO_INDEX", 0xB6: "ERR_ENC_MN_INDEX", 0xB7: "ERR_ENC_HALL_ILL",
	0xB8: "ERR_ENC_NO_HALL", 0xBA: "ERR_CHP_TIMEOUT", 0xBB: "ERR_CHP_FAILED", 0xD4: "ERR_INVAL_PHRASE",
	0xD5: "ERR_SOFT_LOW", 0xD6: "ERR_SOFT_HIGH", 0xD9: "ERR_FAST_STOP", 0xDE: "ERR_CURRENT",
	0xDF: "ERR_I2T", 0xE1: "ERR_INTERNAL", 0xE4: "ERR_TOO_FAST", 0xE7: "ERR_FLASH_FAILED",
	0xEF: "ERR_COMM_LOST", 0xF0: "ERR_REF_ABORT_TO", 0xF1: "ERR_MOV_ABORT_TO", 0xF2: "ERR_NO_REF",
	0xF4: "ERR_MOVE_BLOCKED", 0xF5: "ERR_UNKNOWN_HW", 0xF6: "ERR_BLOCK_FAILED", 0xF7: "ERR_NO_COMM",
	0xF8: "ERR_WRONG_HW", 0xF9: "ERR_WRONG_MODULE", 0xFA: "ERR_SD_FAILED", 0xFB: "ERR_FLASH_LOST",
	0xFC: "ERR_SW_COMM",
}

func errorName(code byte) string {
	if name, ok := errorNames[code]; ok {
		return name
	}
	return "unknown code"
}

// Serial defaults of a Modbus RTU gripper (BKS bks_options.py: "default used by
// our modules is 12", "115200", "8E1").
const (
	DefaultDeviceID = 12
	DefaultBaudRate = 115200
	DefaultParity   = "E"
	DefaultStopBits = 1
)

// codec packs and unpacks the numeric fields. A PROFINET gripper reverses them.
type codec struct {
	reversed bool
}

func (c codec) order() binary.ByteOrder {
	if c.reversed {
		return binary.BigEndian
	}
	return binary.LittleEndian
}

func (c codec) int32At(frame []byte, off int) int32 {
	return int32(c.order().Uint32(frame[off:]))
}

func (c codec) putInt32(frame []byte, off int, v int32) {
	c.order().PutUint32(frame[off:], uint32(v))
}

func (c codec) float32(b []byte) (float64, error) {
	if len(b) < 4 {
		return 0, fmt.Errorf("a float parameter has %d bytes, want 4", len(b))
	}
	return float64(math.Float32frombits(c.order().Uint32(b))), nil
}

func bit(frame []byte, n int) bool {
	return frame[n/8]&(1<<(n%8)) != 0
}

func setBit(frame []byte, n int) {
	frame[n/8] |= 1 << (n % 8)
}

// idleFrame is the control frame that commands nothing: every bit is 0 except
// fast stop, which is low active (LIB driver.py, clear_plc_output).
func idleFrame() []byte {
	frame := make([]byte, plcFrameLen)
	setBit(frame, ctrlFastStop)
	return frame
}
