The control table, bus rates and identity values of the osc-servo.

The osc-servo is the OpenServoCore smart servo. A host talks to it over the OSC protocol, a half-duplex UART bus protocol, and sees it as a control table. The control table is 1024 bytes of registers that are read and written by address. This crate describes that table and the other values that are particular to this servo. The servo firmware and the host tools both build on it, so they agree on every address, width and rule.

The crate is `no_std`. Its only feature, `export`, builds the `table-export` tool and brings in serde, serde_json and std for that tool only. It builds on stable Rust, from the version in `rust-version` in `Cargo.toml`.

# Modules

| Module | What it holds |
|---|---|
| [`table`] | [`table::ControlTable`], its regions and blocks, the generated `addr` and `field` modules, the defaults CONFIG boots with, and the methods the firmware seeds the table with at boot and the words they write |
| [`units`] | the conversions from milliamps, millivolts and times into the table's counts and ticks, the copper slope `r_q12` is stated on, and the encoding of the heat nodes' time constants |
| [`baud`] | the four bus rates the servo offers |
| [`tel`] | the servo's limits on a TEL burst and the check a row has to pass |
| [`models`] | the model numbers the identity block reports |
| [`version`] | the packed firmware version the identity block reports |
| [`adc`] | the ADC code domain that some field rules are stated in |
| [`pos_lut`] | the grid of the position table and the values of its registers |
| [`descriptors`] | the JSON description of each table layout |
| [`device`] | the facts the protocol leaves to each device, such as how long a SAVE stalls the servo, and the chip's figures among them as constants |

# The crates it builds on

The table is defined with the derives of [control-table](https://github.com/OpenServoCore/control-table). Reading and writing the table, by field name or by address, is that crate's API, re-exported as [`control_table`]. Its guide explains the shared cell, the checks on a host write and the write hooks.

The bus frames are built and parsed with [osc-protocol](https://github.com/OpenServoCore/osc-protocol). The protocol leaves some choices to each device. The table names where the crate holds the osc-servo's answer to each. The answers that are figures and not code are in [Device facts](crate::device).

| Left to the device | Where it is |
|---|---|
| The rates and the `baud_idx` of each (protocol sec 2, sec 8.5) | [`baud::BaudRate`] |
| The profile region and its span word (protocol sec 4.2) | [`table::profile`] |
| The five TEL registers (protocol sec 4.4) | [`table::control::ControlTel`] |
| The limits on a TEL row and the rate of a burst (protocol sec 4.4) | [`tel`] |
| RESPONSE_DEADLINE (protocol sec 6) | `response_deadline_us` in [`table::config::ConfigCommon`] |
| The applied clock trim (protocol sec 8.3) | `trim_steps` in [`table::telemetry::TelemetryCommon`] |
| The alarm register (protocol sec 4.3) | `fault_flags` in [`table::telemetry::TelemetryCommon`] |
| The later spans of a profile read that arrive whole (protocol sec 4) | [Reads that do not tear](crate::device#reads-that-do-not-tear) |
| The traffic served within RESPONSE_DEADLINE and the readiness lag (protocol sec 6) | [Timing on the bus](crate::device#timing-on-the-bus) |
| How long SAVE and FACTORY stall (protocol sec 8.4) | [SAVE and FACTORY](crate::device#save-and-factory) |
| The bootloader and the traffic of an update (protocol sec 8.6) | [The bootloader](crate::device#the-bootloader) |

A doc comment that says "protocol sec 4.4" names a section of the [OSC protocol specification](https://github.com/OpenServoCore/osc-protocol/blob/main/docs/specification.md).

# Finding a field

A host finds a field by name in the table's field list and reads its address and rules.

```rust
use osc_servo_abi::models::MODEL_OSC_SERVO;
use osc_servo_abi::table::{ControlTable, LAYOUT_MAJOR, LAYOUT_MINOR};

let id = ControlTable::FIELDS.iter().find(|f| f.name == "id").unwrap();
assert_eq!(id.addr, 0x150);
assert_eq!((id.min, id.max), (Some(1), Some(249)));

assert_eq!(MODEL_OSC_SERVO, 0x0101);
assert_eq!((LAYOUT_MAJOR, LAYOUT_MINOR), (0, 2));
```
