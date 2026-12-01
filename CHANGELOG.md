# Changelog

## 0.1.0 (unreleased)

The first release. It describes table layout 0.2.

- `TICK_HZ`, the control tick rate, and `MEDIUM_PERIOD_TICKS`, the control ticks in one medium period, the step of every field stated per medium period.
- `table`: `ControlTable` and its seven regions (IDENTITY, TELEMETRY, CONTROL, CONFIG, CALIB, PROFILE, BURST), one module per region with its blocks, each block and region struct with `Debug`, the generated `addr` and `field` modules, the enums `Mode`, `StallResponse` and `NtcSite`, the enum `GearClass` a host reads the `u8` field `gear_class` as, the region bases and sizes, `LAYOUT_MAJOR` and `LAYOUT_MINOR`, a `bitflags` type for each of the eight flag registers (`CapabilityFlags`, `FaultFlags`, `StatusFlags`, `ModeSet`, `LimitFlags`, `TickFlags`, `ThermFlags`, `BurstChans`), the enum `FaultCode` of `fault_code`, `T_WINDING_UNSET_CC` and `T_WINDING_NTC_FAULT_CC`, the values `t_winding_cc` reads with no NTC curve and on an NTC fault, the CONFIG defaults, the span words of PROFILE as `SpanWord`, which `get` and `set` take for an element of `profile_words` and which refuses an address or a count past its bits, found with `slot_addr`, and the `seed_*` methods on `ControlTableCell`.
- `board`: the board inputs the protection limits and CALIB are seeded from, and their rules. A rule's message names the argument or the field that breaks it. `ProtectionDefaults::rail_source_mohm` is a `u16`, the width of its CALIB word. `CalibBoard::from_board` checks its input with `CalibBoard::violation` and panics on a broken rule.
- `units`: `current_counts`, `vmotor_counts`, `rail_fold_q8`, `ms_ticks` and `us_ticks_u8`, the conversions into the table's counts and ticks. `COPPER_ALPHA_Q26` and `R_REF_CC`, the slope and the temperature CALIB `r_q12` is stated on. `heat_tau_s`, `heat_tau_shift` and `heat_tau_ms`, the encoding of `thermal_tau_s` and `thermal_tau2_s` both ways, with `HEAT_PERIOD_MS`, `HEAT_TAU_SHIFT_MAX` and `HEAT_TAU_MAX_MS`, the longest time constant a heat node runs. A sense chain is passed as a `ShuntChain` or a `DividerTap`, with named fields, to these and to the rules of `board`.
- `table::hooks`: `ControlTableHookEvents`, the trait the firmware implements to act on a write to `id`, `baud_rate_idx`, `response_deadline_us` or `tel_count`.
- `baud`: `BaudRate`, the four bus rates, `BaudRate::ALL` in index order, and the rescue rate. `BaudRate` is the type of the `baud_rate_idx` field, so the table refuses a byte that is no rate. `TryFrom<u8>` refuses a byte that is no rate with `BaudIndexError`.
- `tel`: the TEL burst rate, the longest row, the rows per frame and `RowCheck`.
- `models`: the model-number registry and `MODEL_OSC_SERVO`.
- `version`: `pack_version` and `unpack_version`. `pack_version` panics on a part that does not fit its bits, so a `const` version that does not fit fails the build.
- `adc` and `pos_lut`: the ADC code domain and the position table's grid. `pos_lut::GAIN_Q4_MAX` is the largest gain an interval of the table may have, and `pos_lut::state::name` names a value of `pos_lut_state`.
- `descriptors`: the JSON descriptors of layouts 0.1 and 0.2, `descriptors::ALL`, and `descriptors::FORMAT`, the version of the file format.
- The `table-export` tool, which writes the descriptor of the current layout. `fault_code` and `baud_rate_idx` are enum fields in Rust and integers in the 0.2 descriptor. Their values are listed under `FaultCode` and `BaudRate`. A flags field is a `uint` that lists its named bits under `flags`.
- The guide, in the `docs` folder, with the device facts the protocol leaves to each device. The `device` module holds the chip's figures among them as constants: the length of the chip ID in the UID, the CAL trim limits, and the flash page erase and program times.
