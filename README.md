# SCHUNK gripper module for Viam

This module provides one Viam gripper component, `viamdemo:schunk:gripper` (`rdk:component:gripper`), for a SCHUNK gripper on an arm's tool flange. The component talks to the gripper through a driver, and the `driver` attribute selects it:

| `driver` | Grippers | Control interface |
|---|---|---|
| `digital_io` | Co-act EGP-C, and any gripper that one or two 24 V signals command | An open signal and a close signal, with optional sensor inputs. The signals are on the tool connector of a Universal Robots arm, or on a Viam board component. |
| `egk` | EGU, EGK and EZU | The grippers' parameter protocol, over Modbus RTU or over the HTTP interface of the PROFINET, EtherNet/IP and EtherCAT variants. |

The first target is a SCHUNK Co-act EGP-C 40-N-N-URID (ID 1326455) on the tool connector of a UR5e arm. The `digital_io` driver with `"io": "ur"` is the driver for it.

**The module has not run on hardware.** It was written without access to a gripper, and its tests run against simulated devices. Every fact that no document settles is marked UNVERIFIED in the code and is listed in [UNVERIFIED](#unverified), and [First power-on](#first-power-on) checks each one on the hardware in small steps.

## What the component does

| Call | Behavior |
|---|---|
| Start, reconfigure | The component reads the gripper's state and sends no command. A gripper that does not answer yet does not fail the start, and each later call connects again. With `reference_on_start`, the `digital_io` driver opens the jaws once at start. |
| `Open` | Opens the jaws and returns when they are open: when the open sensor is active, after `open_time_ms` when there is no open sensor, or when the EGK reports the position as reached. |
| `Grab` | Closes the jaws, returns when they have stopped, and returns whether they hold a part. The grip holds after the call returns, with no further command: the close signal stays high, or the EGK keeps its grip command. |
| `Stop` | Halts jaws that move and ends the `Open` or `Grab` that waits for them. When no motion is in progress, `Stop` sends nothing, so a grip outlasts the `Stop` that viam-server sends when a client's session ends. |
| `IsMoving` | True while `Open`, `Grab` or a motion DoCommand runs, or while the EGK reports a jaw speed. |
| `IsHoldingSomething` | The device's evidence of a part. `Meta.holding_known` is false when the control interface gives none. |
| `Geometries`, `Kinematics` | The body and the two open fingers from the `geometry` attribute, as boxes in the gripper frame. The model has no joints. |
| `Close` | Closes the link and sends no command. The gripper keeps its commanded state. |

Every wait has a timeout: `timeout_ms` bounds each wait for the jaws, and each exchange with the device has its own response timeout.

## The Co-act EGP-C 40-N-N-URID on a UR5e arm

### What SCHUNK's documents state

The sources are the Co-act EGP-C Assembly and Operating Manual (document 389336, edition 09.00) and the Co-act EGP-C catalog chapter ([Sources](#sources)).

| Property | Value | Source |
|---|---|---|
| Control interface | 24 V digital I/O, two inputs and two outputs, through the arm's tool connector (M8 socket, 8-pin). The gripper has no serial protocol. | Catalog, "Technical data - Co-act EGP-C for Universal Robots"; manual 5.3.1 |
| "Opens gripper" | Pin 7, robot digital output DO 8 | Manual 5.3.1, connection version 1 |
| "Closes gripper" | Pin 6, robot digital output DO 9 | Manual 5.3.1, connection version 1 |
| "Sensor 1" | Pin 4, robot digital input DI 8 | Manual 5.3.1, connection version 1 |
| "Sensor 2" | Pin 3, robot digital input DI 9 | Manual 5.3.1, connection version 1 |
| Supply | Pin 5, +24 V DC from the tool connector's "12 / 24 V" supply; pin 8, GND | Manual 5.3.1 |
| Signal logic | Open 0, close 0: drive de-energized. Open 1, close 0: opens. Open 0, close 1: closes. Open 1, close 1: error reset. | Manual 5.3.2 |
| Pause between two commands | At least 15 ms | Manual 5.3.2 |
| Switching type of the gripper's inputs | NPN for the URID variant | Manual 5.3.2 |
| Sensors | Two integrated inductive proximity switches, set to "open" and "closed" at the factory. One sensor can be adjusted by hand to "part gripped" instead, which needs the spacer sleeve from the accessory pack. | Catalog, "Integrated sensor system"; manual 5.5.2 |
| Stroke per jaw | 6 mm, so 12 mm between the fingers | Catalog |
| Grip force | 35 N to 140 N, set with a rotary switch under the service flap to 100, 75, 50 or 25 %. No signal changes it. | Catalog; manual 5.4.2 |
| Closing and opening time | 0.2 s each | Catalog |
| Current | 0.2 A nominal, 0.6 A maximum for the URID variant | Catalog |
| Holding | The gripper applies force while the open or the close command is active (current input in blocked state 0.07 A to 0.3 A, by force setting). | Manual, technical data |
| Loss of power | "The gripper fingers of the product can move freely, and their ability to maintain a hold on the load is not guaranteed." | Manual, "Notes on power supply failure" |
| Fault display | An "ERROR" LED on the gripper. No signal reports a fault to the robot. | Manual 7.7 |
| Error reset | Both inputs high, or the supply switched off and on | Manual 7.8 |
| Body | 93.8 mm x 90.2 mm x 123 mm; fingers up to 50 mm long | Catalog |
| Light band | Not available on the URID variant | Catalog |

On a Universal Robots arm, digital outputs 8 and 9 are tool outputs 0 and 1, and digital inputs 8 and 9 are tool inputs 0 and 1. The module names them `TO0`, `TO1`, `TI0` and `TI1`.

### What follows for the assembly cell

- The stroke is 12 mm between the fingers, and the cubes are 29 mm. Fingers that grip a 29 mm cube 1 mm before the end of the stroke open to 40 mm, which leaves 5.5 mm on each side of a centered cube.
- `Grab` returns false when the closed sensor is active, and true when the jaws stop before it. This works when the fingers meet the cube before the end of the stroke and the closed sensor is not yet active at that point ([First power-on](#digital_io-on-a-ur5e-arm), step 9).
- The arm's control box switches the tool supply off at an emergency stop, so the gripper releases its force then.

### How the module sets the tool outputs

The cell controller runs the `viam:universal-robots` module, which holds the arm's external-control connection. The module was checked at commit `f3f374c`: it has models for the arm and the force-torque sensor only, no board component, and no DoCommand that sets an output. The gripper module therefore talks to the control box itself, on two interfaces:

- **Writing an output.** The module sends a URScript secondary program to the secondary client interface, TCP port 30002:

  ```
  sec schunk_gripper_io():
    set_tool_digital_out(1, True)
  end
  ```

  The URScript manual states that a secondary program runs beside the running program and must take no time, and its example sets a digital output. The Universal Robots ROS 2 driver's documentation states that script code sent to the arm stops the running external-control program, and that a `sec` program does not. The module never sends a `def` program or a bare script line.
- **Reading inputs and outputs.** The module connects a read-only RTDE client to TCP port 30004 and subscribes to `actual_digital_input_bits`, `actual_digital_output_bits` and `tool_output_voltage` at 25 Hz. Any number of RTDE clients may read. The control box sends no answer to a secondary program, so the module confirms each write by reading `actual_digital_output_bits`, and reports an error when the output has not changed within `io_timeout_ms`.

The alternatives do not work on this stack:

| Mechanism | Finding |
|---|---|
| Dashboard server, port 29999 | Its command list has no I/O command. |
| RTDE input fields `tool_digital_output` and `tool_digital_output_mask` | One RTDE client at a time may claim an input field. The `viam:universal-robots` module's input recipe (`src/control/rtde_input_recipe.txt`) claims the tool, standard and configurable digital outputs, so the control box answers a second client with `IN_USE`. |
| URScript as a `def` program or as bare lines, ports 30001 to 30003 | Sets the output and stops the running external-control program. |
| Modbus TCP server, port 502 | Its register table has writable output coils, but no document states how these writes interact with the RTDE claim, and the bit order of the tool signals needs a check on hardware. Not used. |

### Prerequisites on the arm's control box

1. Installation > General > Tool I/O: "Controlled by" is set to User, the tool output voltage is 24 V, and Dual Pin Power is off (Dual Pin Power turns both tool outputs into supply pins).
2. Tool I/O: the Digital Output Mode of tool outputs 0 and 1 matches the gripper's inputs. The manual lists them as NPN, which is the Sinking mode.
3. The arm is in Remote Control mode. The control box accepts scripts only in this mode, and the `viam:universal-robots` module requires it too.
4. Settings > Security > Services: the secondary client interface and RTDE are enabled, and ports 30002 and 30004 are not in the list of blocked inbound ports.
5. The cell controller reaches the control box's address on the network.

## Configuration

### Common attributes

| Attribute | Type | Default | Meaning |
|---|---|---|---|
| `driver` | string | required | `digital_io` or `egk`. |
| `timeout_ms` | int | 10000 | The longest wait for the jaws in one call. |
| `reference_on_start` | bool | false | `digital_io` only: opens the jaws once when the component starts. Without it, nothing moves until `Open` or `Grab`. |
| `open_width_mm` | number | none | The distance between the fingers' inner faces with the jaws open. The geometry uses it. The `egk` driver opens to it; without it, the `egk` driver opens to the gripper's `max_pos`. |
| `closed_width_mm` | number | none | `egk` only: the width of the part. When it is set, `Grab` sends "grip workpiece with expected position". |
| `geometry` | object | none | The collision geometry, below. |
| `digital_io` | object | | The `digital_io` driver's section. |
| `egk` | object | | The `egk` driver's section. |

### `geometry`

The gripper frame's origin is the center between the fingertips, its Z axis points out of the gripper, and its X axis is the jaw travel axis. The module reports three boxes in that frame: the body, behind the fingers, and the two fingers at their open position. When `geometry` is absent, the module reports no geometry, and the component's `frame.geometry` can give one instead.

| Attribute | Meaning |
|---|---|
| `body_mm` | `{x, y, z}`: the box around the body, the cover and the adapter plate. X is along the jaw travel axis and Z along the gripper's axis. Its near face is `finger_length_mm` behind the fingertips. |
| `finger_length_mm` | A finger's length from the body to its tip. |
| `finger_width_mm` | A finger's size across the jaw travel axis (Y). |
| `finger_thickness_mm` | A finger's size along the jaw travel axis (X). |

### `digital_io`

| Attribute | Type | Default | Meaning |
|---|---|---|---|
| `io` | string | required | `ur`: the signals are on the arm's control box. `board`: the signals are GPIO pins of a Viam board component. |
| `host` | string | required for `ur` | The control box's address. |
| `script_port`, `rtde_port` | int | 30002, 30004 | The control box's secondary client and RTDE ports. |
| `board` | string | required for `board` | The board component's name. |
| `open_output` | string | `TO0` for `ur` | The output that opens the gripper while it is high. |
| `close_output` | string | `TO1` for `ur` | The output that closes the gripper while it is high. |
| `single_signal` | bool | false | The gripper has one signal: it closes while `close_output` is high and opens while it is low, as a pneumatic gripper behind one valve does. |
| `open_sensor` | string | none | The input that is active with the jaws open. |
| `closed_sensor` | string | none | The input that is active with the jaws closed all the way. |
| `part_sensor` | string | none | The input that is active with the jaws at the width of a gripped part. |
| `open_time_ms` | int | 1000 | The wait after the open command when there is no open sensor. |
| `close_time_ms` | int | 1000 | The wait after the close command before `Grab` reads the sensors. An active closed sensor ends it early. |
| `command_pause_ms` | int | 20 | The time with both outputs low between two commands. Values under 15 select 20. |
| `stop_deenergizes` | bool | true | `Stop` sets both outputs low while the jaws move. |
| `assume_held` | bool | true | What `Grab` returns when no sensor is configured. |
| `error_reset_pulse_ms` | int | 100 | How long the error reset keeps both outputs high. |
| `reset_before_open` | bool | true, false with `single_signal` | `Open` sends the error reset before the open command, so jaws that a fault latched shut open again. It adds about `error_reset_pulse_ms` plus two `command_pause_ms` to each `Open`. A gripper with a single signal has no error reset, and the module refuses `true` with `single_signal`. |
| `io_timeout_ms` | int | 1000 | `ur` only: the longest wait for the control box to connect, to send data, and to confirm an output. |

Pin names for `ur` are `TO0`, `TO1` (tool outputs), `DO0` to `DO7` (standard outputs), `CO0` to `CO7` (configurable outputs), `TI0`, `TI1`, `DI0` to `DI7` and `CI0` to `CI7`. Pin names for `board` are the board's own. A sensor name with a leading `!`, such as `"!TI1"`, is active low.

`Grab` decides whether a part is held in this order: with a part sensor, the part sensor is active and the closed sensor is not; with a closed sensor only, the closed sensor is not active; with neither, `assume_held`, and `Meta.holding_known` is false.

The driver sets the active output low and waits `command_pause_ms` before it sets the other output high, so the two outputs are high together only during the error reset: in the `acknowledge` command, and at the start of each `Open` while `reset_before_open` is true.

`reset_before_open` exists because an EGP-C in its error state ignores open and close until it gets the error reset or a power cycle (manual 7.7 and 7.8), and without sensors nothing can see that state. On a UR5e with no gripper sensors, the first pick after a protective stop went down with the jaws shut: the outputs were set and confirmed, and the gripper ignored them. An `Open` always ends a grip, so the reset, which de-energizes the drive, changes nothing else.

Example for the Co-act EGP-C 40-N-N-URID ([`examples/egp-c-urid.json`](examples/egp-c-urid.json)):

```json
{
  "name": "gripper",
  "api": "rdk:component:gripper",
  "model": "viamdemo:schunk:gripper",
  "attributes": {
    "driver": "digital_io",
    "timeout_ms": 3000,
    "open_width_mm": 39,
    "digital_io": {
      "io": "ur",
      "host": "<arm address>",
      "open_output": "TO0",
      "close_output": "TO1",
      "open_sensor": "TI0",
      "closed_sensor": "TI1",
      "open_time_ms": 400,
      "close_time_ms": 400
    },
    "geometry": {
      "body_mm": { "x": 94, "y": 91, "z": 123 },
      "finger_length_mm": 40,
      "finger_width_mm": 20,
      "finger_thickness_mm": 8
    }
  },
  "frame": {
    "parent": "arm",
    "translation": { "x": 0, "y": 0, "z": "<flange to the center between the fingertips, mm>" },
    "orientation": { "type": "ov_degrees", "value": { "x": 0, "y": 0, "z": 1, "th": 0 } }
  }
}
```

In this example, `open_width_mm`, the finger sizes and the assignment of `TI0` and `TI1` to the open and the closed sensor are placeholders. The body size is the catalog's. [`examples/digital-io-board.json`](examples/digital-io-board.json) is the same gripper on a board component.

### `egk`

| Attribute | Type | Default | Meaning |
|---|---|---|---|
| `transport` | string | required | `modbus_rtu`: a serial port, such as a USB to RS-485 adapter. `modbus_rtu_over_tcp`: RTU frames over a TCP socket, as a serial device server passes them. `modbus_tcp`: Modbus TCP, through a gateway to the gripper's RS-485 line. `http`: the web server of a PROFINET, EtherNet/IP or EtherCAT gripper. |
| `serial_path` | string | required for `modbus_rtu` | The serial device. |
| `baud_rate`, `parity`, `stop_bits` | | 115200, `E`, 1 | The serial settings. |
| `device_id` | int | 12 | The gripper's Modbus address. |
| `host`, `port` | | `port` 80 for `http` | The address for the TCP transports. |
| `response_timeout_ms` | int | 500 | The longest wait for one answer. |
| `poll_interval_ms` | int | 50 | The time between status reads during a wait. |
| `command_ack_timeout_ms` | int | 1000 | The longest wait for the gripper to take a command. |
| `grip_force_percent` | number | 50 | The grip force in percent of the gripper's nominal force, up to 200. |
| `grip_speed_mm_per_sec` | number | see meaning | The closing speed of a grip. Default: half of `max_grp_vel` for an EGK, and the gripper's own choice for an EGU or EZU. |
| `open_speed_mm_per_sec` | number | half of `max_vel` | The speed of the opening move. |
| `position_offset_mm` | number | 0 | Added to `open_width_mm` and `closed_width_mm` to get the gripper's own position, which is the travel of both base jaws together. |
| `use_gpe` | bool | by module type | Sets the control bit for grip force and position maintenance. Default: on for an M variant, off for an N variant. |
| `release_before_open` | bool | true | `Open` sends "release workpiece" before the opening move when the gripper reports a grip. |
| `auto_acknowledge` | bool | false | `Open` and `Grab` acknowledge a fault before they command. Without it, they return the fault, and the `acknowledge` command clears it. |

Examples: [`examples/egk-modbus-rtu.json`](examples/egk-modbus-rtu.json) and [`examples/egk-http.json`](examples/egk-http.json).

The Modbus RTU variant's connector is M12, A-coded: pin 1 +24 V, pin 2 BUS_A, pin 3 GND, pin 4 BUS_B (EGK operating manual, document 1513983).

## Which driver matches a gripper

1. Read the type key and the ID number on the gripper's name plate.
2. A type key that starts with "Co-act EGP-C", or any gripper whose cable has only open, close and sensor wires, takes `digital_io`. The suffix URID means that the signals go through the arm's tool connector (`"io": "ur"`, pins `TO0`, `TO1`, `TI0`, `TI1`). The suffix UREK means an external cable to the control box (`"io": "ur"` with the `DO` and `DI` pins that the cable is wired to).
3. A type key that starts with EGU, EGK or EZU takes `egk`. The interface letters in the key select the transport: MB is Modbus RTU (`modbus_rtu`), and PN, EI and EC are PROFINET, EtherNet/IP and EtherCAT (`http`). The module does not support the IO-Link variant (IL).
4. A pneumatic gripper behind one valve takes `digital_io` with `single_signal`.
5. The module does not support the Co-act EGH (IO-Link) or the EGI (PROFINET, EtherNet/IP, EtherCAT only).

## DoCommands

Each command is a map with a `command` key.

| Command | Arguments | Driver | Effect |
|---|---|---|---|
| `status` | | both | Reads the state and moves nothing. Returns `ready`, `moving`, `holding`, `holding_known`, `fault`, `fault_code`, `fault_name`, `width_mm` and the driver's `detail`. |
| `acknowledge` | | both | Clears a fault. `egk`: the acknowledge bit. `digital_io`: both outputs high for `error_reset_pulse_ms`, then both low, which de-energizes the drive and ends a grip. |
| `stop` | | both | The same as `Stop`. |
| `reference` | | `digital_io` | Opens the jaws. The `egk` grippers need no referencing, and the command returns an error for them. |
| `set_force` | `percent` | `egk` | Sets the grip force for later grips, until the component restarts. |
| `set_speed` | `mm_per_sec` | `egk` | Sets the opening speed, and the grip speed up to `max_grp_vel`, until the component restarts. |
| `read_input`, `read_output` | `pin` | `digital_io` | Reads one signal. |
| `set_output` | `pin`, `high`, `confirm: true` | `digital_io` | Sets the open or the close output. It refuses to set one high while the other is high. |
| `read_registers` | `parameter`, `count` | `egk` | Reads a parameter by its instance, such as `"0x0040"`. Returns the bytes as hex and as 16-bit registers. |
| `write_registers` | `parameter`, `hex`, `confirm: true` | `egk` | Writes a parameter's bytes in wire order. |
| `move_to` | `position_mm`, `speed_mm_s` | `egk` | Moves to a position of the gripper's own. The default speed is the gripper's `min_vel`. |
| `move_relative` | `delta_mm`, `speed_mm_s` | `egk` | Moves by a distance. Positive opens. |
| `release` | | `egk` | Sends "release workpiece". |
| `fast_stop` | | `egk` | Triggers the gripper's fast stop, which leaves the fault `ERR_FAST_STOP`. |

## First power-on

Each step states what it checks. A step that fails names the row of [Tuning](#tuning) or [UNVERIFIED](#unverified) that applies.

### `digital_io` on a UR5e arm

Steps 1 to 4 move nothing.

1. With the gripper mounted and the prerequisites of [the control box](#prerequisites-on-the-arms-control-box) set, move the arm so that the jaws are clear of everything, and remove any part from the jaws.
2. Add the component with `open_sensor` and `closed_sensor` absent, and start the module. The log shows no error.
3. Send `{"command": "status"}`. `detail.tool_output_voltage` is 24. `detail.open_output` and `detail.close_output` are false. This checks the RTDE link.
4. Send `{"command": "read_input", "pin": "TI0"}` and the same for `TI1`. Note both levels, and note whether the jaws are open or closed. This starts the sensor assignment.
5. Send `{"command": "set_output", "pin": "TO0", "high": true, "confirm": true}`. This is the first motion: the jaws open, or stay open. The arm's program keeps running, which checks that the secondary program does not stop it. `status` shows `detail.open_output` true.
6. Read `TI0` and `TI1` again. The input that is now active is the open sensor.
7. Send `set_output` for `TO0` with `high` false, then for `TO1` with `high` true. The jaws close on nothing. Read `TI0` and `TI1`: the input that is now active is the closed sensor. If an input is low when its position is reached and high otherwise, write it with a leading `!`.
8. Send `set_output` for `TO1` with `high` false. Set `open_sensor` and `closed_sensor` in the config. Call `Open`, then `Grab` with no part: `Grab` returns false. Call `Open`.
9. Put a cube between the jaws and call `Grab`: it returns true, and `status` shows `detail.closed_sensor` false. If it returns false, the closed sensor is already active at the cube's width ([Tuning](#tuning)).
10. With the cube gripped, stop the client that called `Grab` and wait 10 s. The cube stays gripped. Call `Open`.
11. Measure the time from the `Grab` call to the jaws' standstill, and set `close_time_ms` and `open_time_ms` to twice that time.

### `egk` over Modbus RTU

Steps 1 to 4 move nothing.

1. Connect the adapter, and start the module with the `egk` section. The log shows the module type, the serial number, the firmware version and the position range. If it shows a timeout instead, see [Tuning](#tuning).
2. Send `{"command": "status"}`. Note `width_mm`, `fault`, `detail.error_name` and `detail.device`.
3. Send `{"command": "read_registers", "parameter": "0x0040", "count": 8}` and compare the bytes with `detail.plc_sync_input_hex`. This checks the register address rule.
4. If `fault` is true, send `{"command": "acknowledge"}`, and read `status` again: `ready` is true. A brake may release audibly.
5. Send `{"command": "move_relative", "delta_mm": 1}`. This is the first motion: 1 mm at the gripper's lowest speed. `status` shows `width_mm` 1 mm higher. This checks the position unit and the byte order.
6. Send `{"command": "move_relative", "delta_mm": -1}`.
7. Call `Open`. The jaws move to `open_width_mm` plus `position_offset_mm`, or to `max_pos`. Measure the distance between the fingers and set `position_offset_mm` to the reported `width_mm` minus that distance.
8. Send `{"command": "set_force", "percent": 25}`. Call `Grab` with no part: it returns false, and `status` shows `detail.status_bits.no_workpiece_detected` true.
9. Call `Open`. Put a cube between the jaws and call `Grab`: it returns true, and `status` shows `holding` true.
10. With the cube gripped, stop the module and wait 30 s. The cube stays gripped. Start the module: `status` shows `holding` true and no fault. This checks that the gripper needs no cyclic communication to hold.
11. Call `Open`. Start an `Open` or a `Grab` at a low speed and call `Stop` during the move: the jaws halt.

## Tuning

| Observation | Adjustment |
|---|---|
| `set_output` or `Open` returns "the control box did not set TO0" | The arm is in Local Control mode, the secondary client interface is disabled or its port is blocked, or Tool I/O is controlled by a URCap. Prerequisites 1, 3 and 4. |
| `status` returns "connect to the control box's RTDE interface" | The RTDE service is disabled or port 30004 is blocked. Prerequisite 4. |
| The output changes in `status` and the jaws do not move | `detail.tool_output_voltage` is not 24, the Digital Output Mode does not match the gripper's inputs, or the gripper's "ERROR" LED blinks. Prerequisites 1 and 2; then `acknowledge`. |
| The arm's program stops when the gripper is commanded | Report it: the secondary program is documented not to do this. |
| `Open` returns "the open sensor was not active" and the jaws are open | `open_sensor` names the wrong input, or the input is active low. Steps 4 to 7. |
| `Grab` returns true with no part | `close_time_ms` is shorter than the closing time, or `closed_sensor` names the wrong input. |
| `Grab` returns false with a cube gripped | The closed sensor is active at the cube's width. The fingers meet the cube too near the end of the stroke, or the sensor's switching point is early. Shim the fingers so that they meet the cube earlier, or adjust one sensor to "part gripped" (manual 5.5.2) and set it as `part_sensor`. Until then, the stacker program's `trust_grasp` stays false. |
| The cube slips during arm moves | The rotary switch's force setting (manual 5.4.2), or the fingers' pads. |
| The jaws push the cube aside on the descent | `open_width_mm` and the fingers: the 12 mm stroke leaves about 5 mm on each side of the cube. The stacker program's `xy_offset_mm` corrects a constant camera error. |
| The motion service reports a collision of the gripper with the table at the grip pose | `finger_length_mm` reaches below the fingertips' center, or the stacker program's `gripper_contact` does not list `table`. |
| `egk`: the start log shows "no response within the timeout" | `serial_path`, `device_id`, `baud_rate` or `parity`; or BUS_A and BUS_B are swapped. |
| `egk`: "the gripper did not take the command" | The gripper is in a fault (`status`), or another master has control authority (`detail.status_bits.control_authority`). |
| `egk`: `Grab` reports "not feasible" | `grip_force_percent` or `grip_speed_mm_per_sec` is outside the gripper's limits in `detail.device`. |
| `egk`: `Open` reports "not feasible" directly after a grip | Report it: `release_before_open` covers the documented case. |
| `egk`: the fault `ERR_COMM_LOST` appears while the module is stopped | The gripper needs cyclic communication to hold. See UNVERIFIED. |
| `egk`: `width_mm` differs from the distance between the fingers | `position_offset_mm`. |

## UNVERIFIED

Each row is an assumption in the code that no obtained document settles. The procedure step that checks it is in the last column.

### `digital_io` and the UR control box

| Assumption | Basis | Check |
|---|---|---|
| The manual's robot outputs DO 8 and DO 9 are tool outputs 0 and 1, and DI 8 and DI 9 are tool inputs 0 and 1. | Universal Robots numbers the tool signals after the eight standard ones; the manual does not use the names TO and TI. | Steps 5 to 7 |
| Which of Sensor 1 and Sensor 2 is "open" and which is "closed". | The manual does not say. | Steps 4 to 7 |
| A sensor input is high when its position is reached. | The manual does not state the sensors' output type. | Steps 4 to 7 |
| The tool outputs' Digital Output Mode for the gripper is Sinking. | The manual lists the URID inputs as NPN. | Step 5 |
| The control box accepts a `sec` program with `set_tool_digital_out` while the `viam:universal-robots` module's external-control program runs, and the program keeps running. | URScript manual and ROS 2 driver documentation; not tested with this module. | Step 5 |
| The RTDE field `tool_output_voltage` is an INT32 in volts, and a rate of 25 Hz is accepted. | RTDE guide. | Step 3 |
| The closed sensor is not active when the jaws hold a 29 mm cube. | Depends on the fingers. | Step 9 |
| The error reset takes effect with both signals high for 100 ms. | The manual gives the state and no duration. | When the "ERROR" LED blinks |
| A tool output keeps its level when the gripper module stops, when the arm's program stops, and at a protective stop. | Outputs are latched in the control box; the user manual states only that an emergency stop switches the tool supply off. | Step 10 |

### `egk`

SCHUNK's commissioning manuals for the protocol are behind a login and were not obtained. Every constant comes from SCHUNK's two open-source clients ([Sources](#sources)), and the comments in `driver/egk/protocol.go` name the file for each.

| Assumption | Basis | Check |
|---|---|---|
| The whole register map: parameter instances, the layout of `plc_sync_input` and `plc_sync_output`, the bit numbers, the units, and register address = instance - 1. | SCHUNK's Python library and bkstools; no manual. | Steps 2, 3 and 5 |
| The idle frame that precedes every command does not end a grip. | The library sends it before every command. | Step 10 |
| The gripper holds a part while no master communicates with it. | Not stated. The error code `ERR_COMM_LOST` exists. | Step 10 |
| What the stop bit does to an established grip. `Stop` therefore sends nothing while the jaws stand still. | Not stated. | None needed |
| An EGK needs a grip velocity, and half of `max_grp_vel` is accepted. | SCHUNK's ROS driver sends a velocity to an EGK with every grip. | Step 8 |
| The jaws count as moving above 0.1 mm/s of `actual_vel`. | Not stated. | Step 11 |
| A grip force of up to 200 % is accepted. | The library notes that the force "can exceed 100 for strong grips". | Step 8 |
| The move to the open position is accepted directly after "release workpiece". | The library's commands; not stated for this sequence. | Step 9 |
| A PROFINET gripper's numeric fields are in the opposite byte order over HTTP, and its bit numbering is unchanged. | The library's `PN` branches. | Steps 3 and 5 on such a gripper |
| The grippers have no Modbus TCP; `modbus_tcp` is for a gateway to the RS-485 line. | The EGK manual's interface list has none. | |
| The arm's tool connector can carry the gripper's RS-485 line to the control box, and a forwarder there can pass RTU frames to `modbus_rtu_over_tcp`. | Universal Robots' tool communication interface; not researched to a tested configuration. | |

## Sources

- SCHUNK, Co-act EGP-C Assembly and Operating Manual, document 389336, edition 09.00. Read from a distributor's copy: <https://technored.ru/upload/iblock/4e5/4e5adcb64da6e1f630b6e76622c8f837.PDF>. SCHUNK's current edition is behind a login: <https://dev.stb.cloud.schunk.com/media/IM0023537.PDF>.
- SCHUNK, Product Information "Collaborating gripper for small components Co-act EGP-C" (catalog chapter). Read from a distributor's copy: <https://uploads.unchainedrobotics.de/media/file_upload/Co-act-EGP-C-EN_8f89db8a.pdf>.
- SCHUNK product page, Co-act EGP-C 40-N-N-URID, ID 1326455: <https://schunk.com/de/en/gripping-systems/parallel-gripper/co-act-egp-c/co-act-egp-c-40-n-n-urid/p/000000000001326455>.
- SCHUNK, "SCHUNK Software module for URCap, Co-act EGP-C in UREK/URID variants", document 1356451. Not obtained. The module does not use the URCap.
- SCHUNK, EGK Assembly and Operating Manual, document 1513983, edition 05.00. Read from a distributor's copy: <https://uploads.unchainedrobotics.de/media/file_upload/EGK%20Operating%20manual_4db462d8.pdf>.
- SCHUNK, schunk_mechatronic_gripper (Python library and simulator for EGU, EGK and EZU), commit `59dcb37`: <https://github.com/SCHUNK-SE-Co-KG/schunk_mechatronic_gripper>.
- SCHUNK, bkstools, commit `81e7a66`: <https://github.com/SCHUNK-SE-Co-KG/bkstools>.
- Universal Robots, URScript manual, "Secondary Programs": <https://www.universal-robots.com/manuals/EN/HTML/SW5_23/Content/prod-scriptmanual/all_scripts/SecondaryPrograms.htm>.
- Universal Robots ROS 2 driver, "Non-interrupting programs": <https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/blob/main/ur_robot_driver/doc/usage/script_code.rst>.
- Universal Robots, "Remote Control via TCP/IP": <https://www.universal-robots.com/articles/ur/interface-communication/remote-control-via-tcpip/>.
- Universal Robots, Real-Time Data Exchange (RTDE) Guide: <https://docs.universal-robots.com/tutorials/communication-protocol-tutorials/rtde-guide.html>.
- Universal Robots, Dashboard Server e-Series: <https://www.universal-robots.com/articles/ur/dashboard-server-e-series-port-29999/>.
- Universal Robots, UR5e User Manual, software 5.25.1, tool I/O: <https://www.universal-robots.com/manuals/EN/PDF/SW5_25_1/user-manual-UR5e-PDF_online/710-965-00_UR5e_User_Manual_en_Global.pdf>.
- Viam, universal-robots module, commit `f3f374c`: <https://github.com/viam-modules/universal-robots>.
- Modbus Organization, MODBUS Application Protocol V1.1b3, MODBUS over Serial Line V1.02, and MODBUS Messaging on TCP/IP V1.0b: <https://modbus.org/specs.php>.

## Build and test

```
make module.tar.gz   # bin/schunk-gripper for linux/amd64, and the archive
make test            # go test -race ./...
make lint            # go vet ./...
```

The module is a local module: add it to the cell controller's config with `"type": "local"` and the path of `bin/schunk-gripper`, without `module_id` or `version`.

The repo's layout:

| Path | Content |
|---|---|
| `cmd/module` | The module's entry point. |
| `schunkgripper` | The gripper model: the config, the gripper API, the DoCommands, the geometry. |
| `driver` | The interface between the model and a control interface. |
| `driver/dio` | The digital-signal driver, the UR control box IO and the board IO. `diotest` simulates a gripper and a control box. |
| `driver/egk` | The EGU, EGK and EZU driver. `egktest` simulates a gripper. |
| `modbus` | The Modbus client. `modbustest` is a Modbus server for tests. |
| `examples` | Component configs, which a test parses. |
