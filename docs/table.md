The servo's control table.

The control table is a flat map of 1024 bytes. A host reads and writes it by address, and the firmware reads and sets the same fields by name. [`ControlTable`] is the table as a plain struct, and [`ControlTableCell`] is the shared cell the firmware keeps in a `static`. The `addr` module holds the address of every field and the `field` module holds a token for every field, both laid out by region and block, like `addr::config::common::ID`.

# Regions

The table is split into seven regions. Each has a module of its own with its blocks.

| Region | Addresses | Bytes | Use |
|---|---|---|---|
| IDENTITY | `0x000..0x010` | 16 | Read-only. The model number, the firmware version and the capability bits. Written at boot and never saved. |
| TELEMETRY | `0x010..0x0D0` | 192 | Read-only, apart from the counters a host clears by writing 0. |
| CONTROL | `0x0D0..0x150` | 128 | Read-write, not saved. |
| CONFIG | `0x150..0x1C0` | 112 | Read-write, saved by MGMT SAVE. |
| CALIB | `0x1C0..0x2C0` | 256 | The calibration, which is read-write, and the board's facts, which are read-only. Saved by MGMT SAVE in an image of its own. |
| PROFILE | `0x2C0..0x300` | 64 | The read-profile span words, saved with CONFIG. |
| BURST | `0x300..0x400` | 256 | Read-only. The paged readback of a shunt capture. |

Every address under 1024 can be read. A write to a byte that is not writable is refused with `access`, and a read or write that goes past the end of the table is refused with `range`. The bytes between the fields are reserved. A host cannot write them, and a SAVE stores the ones in CONFIG and CALIB as 0.

Everything a SAVE keeps is one run of the table, from [`SAVED_START`] to [`SAVED_END`]. A write to it changes the live table only, until the next SAVE.

# Common blocks

Three blocks hold the registers that a tool needs before it knows anything else about a servo. Each sits at the front of its region.

| Block | Addresses | Holds |
|---|---|---|
| [`identity::IdentityCommon`] | `0x000..0x010` | the model number, the firmware version, the capability bits, the hardware revision and the TEL row limits |
| [`telemetry::TelemetryCommon`] | `0x010..0x030` | the alarm register, the status flags, the applied clock trim and the bus error counters |
| [`config::ConfigCommon`] | `0x150..0x160` | the ID, the rate index and the response deadline |

A write to `id` or `baud_rate_idx` applies after its reply. The reserved bytes of a block are room for more common registers, and a bit of `capability_flags` says when one is there.

# Flag registers

Eight registers hold a set of bits, and each has a [`bitflags`](https://docs.rs/bitflags) type. The firmware's `get` and `set` take the type, and a host turns the raw value into it with `from_bits_retain`. The constants of a type carry the meaning of each bit.

| Register | Type |
|---|---|
| `capability_flags` | [`identity::CapabilityFlags`] |
| `fault_flags` | [`telemetry::FaultFlags`] |
| `status_flags` | [`telemetry::StatusFlags`] |
| `refused_modes` | [`telemetry::ModeSet`] |
| `limit_flags` | [`telemetry::LimitFlags`] |
| `tick_flags` | [`telemetry::TickFlags`] |
| `therm_flags` | [`telemetry::ThermFlags`] |
| `burst_chans` and `burst_chans_echo` | [`burst::BurstChans`] |

A value can hold a bit that its type does not name, and the type keeps it. `burst_chans` is the only one a host writes, and a write with a bit that [`burst::BurstChans`] does not define is refused with `compare`. `fault_code` is not a set of bits. It holds one [`telemetry::FaultCode`], and [`telemetry::FaultCode::flag`] gives the bit of `fault_flags` that goes with it.

```rust
use osc_servo_abi::table::telemetry::{FaultCode, FaultFlags};

// Two bytes read from `fault_flags` and `fault_code`.
let (flags, code) = (0b0000_0101, 3);
let faults = FaultFlags::from_bits_retain(flags);
assert!(faults.contains(FaultFlags::OVER_CURRENT | FaultFlags::STALL));
let last = FaultCode::from_u8(code).unwrap();
assert_eq!(last, FaultCode::Stall);
assert!(faults.contains(last.flag()));
```

# Layout versions

A layout is named by [`LAYOUT_MAJOR`] and [`LAYOUT_MINOR`], which are the major and the minor of the firmware version. A breaking change to the table raises the major. That is a field that moves, goes away or changes its type or its access. A change that only adds fields raises the minor, and the patch number never changes the table.

While the major is 0, each minor is a layout of its own and may move any field. The identity block is the exception. It is at `0x000` in every layout, so a host can read the model number and the firmware version of any servo before it knows the layout. The host then uses the table of that layout only. This crate describes one layout. The [`descriptors`](crate::descriptors) module holds the older ones as data.

# Units and names

A value that mirrors a sensor reading or feeds the control loop is in raw device counts, like ADC counts and timer ticks, and never in volts or amps. The servo's chip has no divide instruction, so the firmware converts nothing. CALIB publishes what a host needs in order to convert: the shunt resistance, the amplifier gain, the divider resistors, the supply voltage and the tick rate.

The suffix of a field name gives its unit:

| Suffix | Unit |
|---|---|
| `_counts`, `_raw` | ADC counts. In a doc comment, "ccounts" are counts of the current sense and "vcounts" are counts of a voltage tap. |
| `_ticks` | Control ticks at CALIB `tick_hz` for a time the control loop counts, and PWM timer ticks for a pulse width. The doc of the field or of its block says which. |
| `_cps` | Position counts per second. |
| `_cc` | Hundredths of a degree Celsius. |
| `_cdeg` | Hundredths of a degree of angle. |
| `_mv`, `_ma`, `_us`, `_s`, `_ohm`, `_mohm` | Millivolts, milliamps, microseconds, seconds, ohms and milliohms. |
| `_milli`, `_centi` | A ratio times 1000, or times 100. |
| `_q4`, `_q8`, `_q12`, `_q15`, `_q16`, `_q24` | Fixed point with that many fraction bits. 1.0 is 32768 in `_q15`. |
| `_q88`, `_q412`, `_q610`, `_q313`, `_q016` | Fixed point by integer and fraction bits: Q8.8, Q4.12, Q6.10, Q3.13 and Q0.16. |

A field stated per medium period is stated per [`MEDIUM_PERIOD_TICKS`](crate::MEDIUM_PERIOD_TICKS) control ticks, 0.5 ms at the servo's tick rate.

# Reading and writing

The methods come from the control-table crate. The firmware uses `get` and `set` with a field token. A host write goes through `write` with an address, and is checked against the access and the rules of every field it covers.

```rust
use control_table::{Error, RegisterFile, ValidationKind};
use osc_servo_abi::table::{ControlTableCell, Mode, addr, field};

static TABLE: ControlTableCell = ControlTableCell::new();

// The firmware sets a field by name.
TABLE.set(field::control::lifecycle::MODE, Mode::Position);
assert_eq!(TABLE.get(field::control::lifecycle::MODE), Mode::Position);

// A host write goes by address and is checked first.
let id = addr::config::common::ID;
assert_eq!(
    TABLE.write(id, &[250]),
    Err(Error::Validation(ValidationKind::Compare))
);
TABLE.write(id, &[7]).unwrap();
assert_eq!(TABLE.get(field::config::common::ID), 7);

// The model number is read-only for a host.
assert_eq!(TABLE.write(0x000, &[1, 1]), Err(Error::Access));
```

A rule that compares a field with another field is checked only when its own field is written. For example, `goal_position` is checked against the physical limits as they are stored at that moment, and not again when the limits change.

# Seeding the table at boot

The firmware fills the table at boot with the `seed_*` methods on [`ControlTableCell`], before it turns its interrupts on. The caller is the only writer of the table while they run. A seed sets fields the way `set` does, so it runs none of the host's rules.

- [`ControlTableCell::seed_config_defaults`] writes what CONFIG holds when no saved image is loaded.
- [`ControlTableCell::seed_calib_sense`] and [`ControlTableCell::seed_calib_board`] write the board's facts into CALIB. The firmware calls them after it has loaded a saved CALIB image, so the facts of the board it runs on replace the ones in the image.
- [`ControlTableCell::seed_current_bias`], [`ControlTableCell::seed_vmotor_bias`] and [`ControlTableCell::seed_vref`] write what the firmware measured at boot into TELEMETRY.

`seed_calib_board` is `unsafe`, because it borrows the table mutably for the length of the call. The others are safe.

The inputs of the seeds are in the board's own units, and the [`board`](crate::board) module holds them. [`ProtectionDefaults`](crate::board::ProtectionDefaults) and [`CalibBoard`](crate::board::CalibBoard) check a board's values with their `violation` methods, and [`ProtectionSeed`](crate::board::ProtectionSeed) converts milliamps and microseconds into counts and ticks through the functions of the [`units`](crate::units) module.
