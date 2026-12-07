# osc-servo-abi

osc-servo-abi is a `no_std` Rust crate that describes the osc-servo, the OpenServoCore smart servo, as a host sees it on the bus. It holds the servo's control table, the constants the table's rules are stated in, and the values its identity registers carry. The servo firmware and the host tools both build on it, so they agree on every address.

It was built for [OpenServoCore](https://github.com/OpenServoCore), an open smart servo project.

What it has:

- The control table, a map of 1024 bytes in seven regions, with the address, width, access and value rules of every field.
- A type for each register that holds a set of flags, and for the fault code, so a host reads an alarm by name.
- The defaults the servo's configuration boots with, and the methods the firmware fills the table with at boot.
- The four bus rates the servo offers and its limits on a telemetry burst.
- The model numbers and the packed firmware version of the identity registers.
- A JSON descriptor of each table layout, for tools in other languages.

The table is defined with the [control-table](https://github.com/OpenServoCore/control-table) derives, and that crate has the methods that read and write it. The bus frames are built and parsed with [osc-protocol](https://github.com/OpenServoCore/osc-protocol). The flag types are [bitflags](https://docs.rs/bitflags) 2 types.

## Getting started

The crate is not on crates.io yet, so add it as a git dependency:

```toml
[dependencies]
osc-servo-abi = { git = "https://github.com/OpenServoCore/osc-servo-abi", branch = "main" }
```

The crate re-exports control-table as `osc_servo_abi::control_table`, so a host reads and writes the table with the version this crate is built with and needs no dependency of its own. The crate takes `control-table` and `osc-protocol` from crates.io, at version 0.1. A project that depends on either of them directly asks for a 0.1 version, so that Cargo builds one copy of each.

It builds on stable Rust 1.92 or newer. Its only feature, `export`, builds the `table-export` tool and brings in serde, serde_json and std for that tool only.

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

## Concepts

The guide is in [`docs`](docs), one file per topic. `cargo doc --open` shows the same text with links to every item.

| Topic | What it covers |
|-------|----------------|
| [Overview](docs/overview.md) | The modules, and where the crate holds what the protocol leaves to each device. |
| [The control table](docs/table.md) | The regions, the common blocks, the layout versions, the units of the fields, and how the firmware seeds the table at boot. |
| [Descriptors](docs/descriptors.md) | The JSON files, how a host picks one for a servo, and the tool that writes them. |
| [Device facts](docs/device.md) | What the protocol leaves each device to state: how long SAVE and FACTORY stall, the traffic the servo serves in time, which profile reads arrive whole, and the bootloader. |

## Contributing

Bug reports and pull requests are welcome on [GitHub](https://github.com/OpenServoCore/osc-servo-abi). CI runs these on every pull request, and they can be run locally first:

```sh
cargo fmt --all -- --check
cargo clippy --all-targets --all-features -- -D warnings
cargo test
cargo test --release
RUSTDOCFLAGS="-D warnings -D missing_docs" cargo doc --no-deps
cargo run --features export --bin table-export -- descriptors
```

- The last command writes the descriptor of the current layout. CI fails when the file differs from the one checked in.
- CI also runs the tests on Rust 1.92 and under Miri (`cargo +nightly miri test -p osc-servo-abi`), and builds for `riscv32imc-unknown-none-elf` and `thumbv6m-none-eabi`.
- Docs are written in the third person and the present tense.
- A commit subject is `area: lowercase imperative`, like `config: add a speed ceiling`.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.

Unless stated otherwise, any contribution submitted for inclusion in this work is licensed as above, without any additional terms or conditions.
