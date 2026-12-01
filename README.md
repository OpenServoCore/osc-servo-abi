# osc-servo-abi

osc-servo-abi is a `no_std` Rust crate that describes the osc-servo, the OpenServoCore smart servo, as a host sees it on the bus. It holds the servo's control table, the constants the table's rules are stated in, and the values its identity registers carry. The servo firmware and the host tools both build on it, so they agree on every address.

The control table is the servo's 1024-byte register map. It is split into seven regions:

| Region | Addresses | Use |
|---|---|---|
| IDENTITY | `0x000..0x010` | Read-only. The model number, firmware version and capability bits. |
| TELEMETRY | `0x010..0x0D0` | Read-only, apart from the counters a host clears. |
| CONTROL | `0x0D0..0x150` | Read-write, not saved. |
| CONFIG | `0x150..0x1C0` | Read-write, saved by MGMT SAVE. |
| CALIB | `0x1C0..0x2C0` | The calibration and the board's facts, saved by MGMT SAVE in an image of its own. The board facts are read-only. |
| PROFILE | `0x2C0..0x300` | The read-profile span words, saved with CONFIG. |
| BURST | `0x300..0x400` | Read-only, the paged readback of a shunt capture. |

The table is defined with the [control-table](https://github.com/OpenServoCore/control-table) derives, so each field has an address, a width, an access mode and its value rules. The bus frames are built and parsed with [osc-protocol](https://github.com/OpenServoCore/osc-protocol). This crate adds what is particular to the osc-servo:

- `table`: `ControlTable`, its regions and blocks, the generated `addr` and `field` modules, the defaults CONFIG boots with and the methods the firmware seeds the table with at boot.
- `baud`: the four bus rates the servo offers.
- `tel`: the servo's TEL limits and the check a burst row has to pass.
- `models` and `version`: the model numbers and the packed firmware version the identity block reports.
- `adc` and `pos_lut`: the ADC code domain and the position table's grid, which some field rules are stated in.
- `descriptors`: the JSON descriptions of each table layout, described below.

It was built for [OpenServoCore](https://github.com/OpenServoCore), an open smart servo project.

## Usage

The crate is not on crates.io yet, so add it as a git dependency:

```toml
[dependencies]
osc-servo-abi = { git = "https://github.com/OpenServoCore/osc-servo-abi", branch = "main" }
```

The crate takes `control-table` and `osc-protocol` from the `main` branch of their repositories. A project that depends on either of them as well names it the same way, so that Cargo builds one copy of each.

## Example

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

## Layout versions

A table layout is named by `LAYOUT_MAJOR` and `LAYOUT_MINOR`, which are the major and minor of the firmware version. A breaking change to the table raises the major, an added field raises the minor, and the patch number never changes the table. While the major is 0, each minor is a layout of its own and may move any field. The identity block is the exception. It is at `0x000` in every layout, so a host can read the firmware version of any servo before it knows the layout.

## Descriptors

The `descriptors` folder holds one JSON file per layout, at `descriptors/<model>/<major>.<minor>.json`. A descriptor lists every field with its name, address, width, access, kind, bounds and enum values, so a tool in another language can read and write the table without this crate. `descriptors::ALL` holds the same files as text for Rust hosts. A file is never changed once a newer layout exists.

The `table-export` tool in this repository writes the file of the current layout:

```sh
cargo run -p table-export -- descriptors
```

CI runs it and fails if the file differs from the one checked in. It also checks that a change to the table comes with the version bump the rules above ask for.

## Rules for the firmware

The `seed_*` methods on `ControlTableCell` write the table at boot, before any interrupt can touch it. The caller has to be the only writer while they run. `seed_calib_board` is `unsafe` because it borrows the table mutably for the length of the call.

## Toolchain

It builds on stable Rust 1.92 or newer.

## Status

This is pre-1.0 and the API will still change.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.
