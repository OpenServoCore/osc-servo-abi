//! Walks `ControlTable::FIELDS` and writes the descriptor of the current
//! layout to `<root>/<model>/<major>.<minor>.json`. The checked-in files
//! are in the repository's `descriptors` folder. CI runs this tool and
//! fails when its output differs from the file checked in.

use control_table::descriptor::{EnumVariant, FieldKind, FlagDesc};
use osc_servo_abi::descriptors::FORMAT;
use osc_servo_abi::models::{MODEL_OSC_SERVO, class_name, model_class};
use osc_servo_abi::table::{ControlTable, LAYOUT_MAJOR, LAYOUT_MINOR};
use serde::Serialize;

#[derive(Serialize)]
struct Variant {
    name: &'static str,
    value: u8,
}

#[derive(Serialize)]
struct Flag {
    name: &'static str,
    mask: u32,
}

#[derive(Serialize)]
struct Field {
    name: &'static str,
    addr: u16,
    width: u16,
    access: &'static str,
    kind: &'static str,
    #[serde(skip_serializing_if = "Option::is_none")]
    min: Option<i32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    max: Option<i32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    variants: Option<Vec<Variant>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    flags: Option<Vec<Flag>>,
}

#[derive(Serialize)]
struct Descriptor {
    format: u32,
    model: &'static str,
    class: &'static str,
    model_number: u16,
    firmware_major: u8,
    firmware_minor: u8,
    table_size: usize,
    generator: &'static str,
    fields: Vec<Field>,
}

// Every kind rule below is written for format 2.
const _: () = assert!(FORMAT == 2);

fn build_descriptor() -> Descriptor {
    let fields = ControlTable::FIELDS
        .iter()
        .map(|d| {
            let mut max = d.max;
            let mut named = None;
            // Format 2 has no element kind: every array is "bytes".
            let (kind, variants) = match d.kind {
                _ if d.count != 1 => ("bytes", None),
                FieldKind::Uint => ("uint", None),
                // Format 2 has no flags kind, so a flags field is "uint" and
                // names its bits in `flags`, a key a format 2 reader skips.
                // Its host rule refuses any bit outside the named ones, which
                // is a `max` while those are the low bits.
                FieldKind::Flags(flags) => {
                    if d.writable {
                        max = Some(low_run(d.name, flags));
                    }
                    named = Some(
                        flags
                            .iter()
                            .map(|f| Flag {
                                name: f.name,
                                mask: f.mask,
                            })
                            .collect(),
                    );
                    ("uint", None)
                }
                FieldKind::Int => ("int", None),
                FieldKind::Bool => ("bool", None),
                // Hosts of format 2 read these as numbers, so each stays a
                // "uint". A writable one states its rule as a `max`, which
                // needs its values to run from 0.
                FieldKind::Enum(vs) if UINT_ENUMS.contains(&d.name) => {
                    if d.writable {
                        max = Some(index_run(d.name, vs));
                    }
                    ("uint", None)
                }
                FieldKind::Enum(vs) => (
                    "enum",
                    Some(
                        vs.iter()
                            .map(|v| Variant {
                                name: v.name,
                                value: v.value,
                            })
                            .collect(),
                    ),
                ),
                other => panic!("descriptor format 2 has no kind for {other:?}"),
            };
            Field {
                name: d.name,
                addr: d.addr,
                width: d.width,
                access: if d.writable { "rw" } else { "ro" },
                kind,
                min: d.min,
                max,
                variants,
                flags: named,
            }
        })
        .collect();

    let (firmware_major, firmware_minor) = (LAYOUT_MAJOR, LAYOUT_MINOR);
    Descriptor {
        format: FORMAT,
        model: "osc-servo",
        class: class_name(model_class(MODEL_OSC_SERVO)),
        model_number: MODEL_OSC_SERVO,
        firmware_major,
        firmware_minor,
        table_size: core::mem::size_of::<ControlTable>(),
        generator: "cargo run --features export --bin table-export -- descriptors",
        fields,
    }
}

/// The mask of every named flag as an inclusive bound. Panics unless the
/// mask is a run of low bits, the one case a bound states it exactly.
fn low_run(name: &str, flags: &[FlagDesc]) -> i32 {
    let mask = flags.iter().fold(0u32, |m, f| m | f.mask);
    assert!(
        mask & mask.wrapping_add(1) == 0 && mask <= i32::MAX as u32,
        "descriptor format 2 cannot state the bits rule of {name} ({mask:#x})"
    );
    mask as i32
}

/// The enum fields format 2 writes as "uint".
const UINT_ENUMS: &[&str] = &["fault_code", "baud_rate_idx"];

/// The last value of `variants` as an inclusive bound. Panics unless the
/// values run 0, 1, 2 and on, the one case a bound states the enum's rule
/// exactly.
fn index_run(name: &str, variants: &[EnumVariant]) -> i32 {
    assert!(
        variants
            .iter()
            .enumerate()
            .all(|(i, v)| v.value as usize == i),
        "descriptor format 2 cannot state the values of {name} as a bound"
    );
    variants.len() as i32 - 1
}

/// The descriptor as the text of its file.
fn json(d: &Descriptor) -> String {
    let mut json = serde_json::to_string_pretty(d).unwrap();
    json.push('\n');
    json
}

fn main() {
    let root = std::env::args()
        .nth(1)
        .expect("usage: table-export <descriptors-root>");
    let d = build_descriptor();
    let dir = std::path::Path::new(&root).join(d.model);
    std::fs::create_dir_all(&dir).expect("create model dir");
    let json = json(&d);
    let path = dir.join(format!("{}.{}.json", d.firmware_major, d.firmware_minor));
    std::fs::write(&path, json).expect("write descriptor");
}

#[cfg(test)]
mod tests {
    use osc_servo_abi::descriptors;
    use osc_servo_abi::table::{ControlTable, LAYOUT_MAJOR, LAYOUT_MINOR};
    use serde_json::Value;

    /// A new layout's file has to be named in `descriptors::CURRENT` by hand.
    #[test]
    fn the_crate_ships_the_descriptor_of_its_own_layout_last() {
        let current = super::json(&super::build_descriptor());
        assert!(descriptors::ALL.last() == Some(&current.as_str()));
    }

    #[test]
    fn current_is_the_shipped_descriptor_of_the_crate_layout() {
        let of_layout: Vec<&str> = descriptors::ALL
            .iter()
            .copied()
            .filter(|text| {
                let d: Value = serde_json::from_str(text).unwrap();
                d["firmware_major"] == LAYOUT_MAJOR && d["firmware_minor"] == LAYOUT_MINOR
            })
            .collect();
        assert_eq!(of_layout.len(), 1);
        assert!(of_layout[0] == descriptors::CURRENT);
    }

    #[test]
    fn the_shipped_descriptors_are_one_model_oldest_layout_first() {
        let layouts: Vec<(u64, u64)> = descriptors::ALL
            .iter()
            .map(|text| {
                let d: Value = serde_json::from_str(text).unwrap();
                assert_eq!(d["format"], super::FORMAT);
                assert_eq!(d["model"], "osc-servo");
                assert_eq!(d["model_number"], 0x0101);
                assert_eq!(d["table_size"], 1024);
                let part = |key: &str| d[key].as_u64().unwrap();
                (part("firmware_major"), part("firmware_minor"))
            })
            .collect();
        assert!(layouts.windows(2).all(|w| w[0] < w[1]), "{layouts:?}");
        assert_eq!(
            layouts.last(),
            Some(&(LAYOUT_MAJOR as u64, LAYOUT_MINOR as u64))
        );
    }

    #[test]
    fn descriptor_covers_all_fields_and_pins_id_bounds() {
        let json = serde_json::to_string(&super::build_descriptor()).unwrap();
        let value: Value = serde_json::from_str(&json).unwrap();

        assert_eq!(value["format"], 2);
        assert_eq!(value["model_number"], 0x0101);
        let (major, minor) = (LAYOUT_MAJOR, LAYOUT_MINOR);
        assert_eq!(value["firmware_major"], major);
        assert_eq!(value["firmware_minor"], minor);

        let fields = value["fields"].as_array().unwrap();
        assert_eq!(fields.len(), ControlTable::FIELDS.len());

        let id = fields.iter().find(|f| f["name"] == "id").unwrap();
        assert_eq!(id["min"], 1);
        assert_eq!(id["max"], 249);
    }

    /// A flags field is a "uint" in format 2. A writable one states its
    /// mask rule as a `max`, and a read-only one has no bound.
    #[test]
    fn a_flags_field_is_a_uint_with_its_mask_as_max() {
        let json = serde_json::to_string(&super::build_descriptor()).unwrap();
        let value: Value = serde_json::from_str(&json).unwrap();
        let fields = value["fields"].as_array().unwrap();
        let by = |n: &str| fields.iter().find(|f| f["name"] == n).unwrap();
        let chans = by("burst_chans");
        assert_eq!(
            (&chans["kind"], &chans["max"]),
            (&"uint".into(), &15.into())
        );
        assert!(chans.get("min").is_none());
        for name in ["fault_flags", "capability_flags", "burst_chans_echo"] {
            let f = by(name);
            assert_eq!(f["kind"], "uint", "{name}");
            assert!(f.get("max").is_none(), "{name}");
        }
    }

    /// A flags field lists its named bits under `flags`, and no other
    /// field has the key.
    #[test]
    fn a_flags_field_names_its_bits() {
        let json = serde_json::to_string(&super::build_descriptor()).unwrap();
        let value: Value = serde_json::from_str(&json).unwrap();
        let fields = value["fields"].as_array().unwrap();
        let with: Vec<&str> = fields
            .iter()
            .filter(|f| f.get("flags").is_some())
            .map(|f| f["name"].as_str().unwrap())
            .collect();
        assert_eq!(
            with,
            [
                "capability_flags",
                "fault_flags",
                "status_flags",
                "refused_modes",
                "limit_flags",
                "therm_flags",
                "tick_flags",
                "burst_chans",
                "burst_chans_echo",
            ]
        );
        let fault = fields.iter().find(|f| f["name"] == "fault_flags").unwrap();
        assert_eq!(
            fault["flags"][6],
            serde_json::json!({"name": "DEADMAN", "mask": 128})
        );
        assert_eq!(fault["flags"].as_array().unwrap().len(), 7);
    }

    /// The enum fields of `UINT_ENUMS` are numbers in format 2. The
    /// writable `baud_rate_idx` has the last rate index as `max`, the
    /// read-only `fault_code` has no bound, and the other enum fields list
    /// their variants.
    #[test]
    fn the_enums_kept_as_numbers_are_uints() {
        use osc_servo_abi::baud::BaudRate;
        let json = serde_json::to_string(&super::build_descriptor()).unwrap();
        let value: Value = serde_json::from_str(&json).unwrap();
        let fields = value["fields"].as_array().unwrap();
        let by = |n: &str| fields.iter().find(|f| f["name"] == n).unwrap();
        let baud = by("baud_rate_idx");
        assert_eq!(baud["kind"], "uint");
        assert_eq!(baud["max"], BaudRate::B3000000.as_idx());
        let code = by("fault_code");
        assert_eq!(code["kind"], "uint");
        assert!(code.get("max").is_none() && code.get("min").is_none());
        for f in [baud, code] {
            assert!(f.get("variants").is_none());
        }
        for name in ["mode", "stall_response"] {
            assert_eq!(by(name)["kind"], "enum", "{name}");
        }
    }

    /// Every field has the kind the 0.2 descriptor gave it when it was
    /// first published: the types of the crate may change, the file's kinds
    /// may not.
    #[test]
    fn every_field_keeps_its_published_kind() {
        const INT: &[&str] = &[
            "trim_steps",
            "theta_hat_q16",
            "omega_hat_q16",
            "tau_d_counts",
            "t_winding_cc",
            "t_ntc_cc",
            "omega_bemf_cps",
            "duty_ticks",
            "i_tick_counts",
            "vdiff_counts",
            "bench_omega_ref_q16",
            "goal_duty",
            "goal_current",
            "goal_velocity",
            "goal_position",
            "burst_duty_q15",
            "pos_min_phys_counts",
            "pos_max_phys_counts",
            "pos_min_soft_counts",
            "pos_max_soft_counts",
            "cutoff_cc",
            "ntc_t_ref_cc",
            "ntc_k1_q88",
            "angle_min_cdeg",
            "angle_max_cdeg",
            "terminal_offset_q4",
        ];
        const BOOL: &[&str] = &[
            "torque_enable",
            "stall_permit",
            "drive_polarity",
            "openloop_zero_brake",
        ];
        const ENUM: &[&str] = &["mode", "stall_response"];
        const BYTES: &[&str] = &[
            "pos_lut_points",
            "adc_wide_mid_q4",
            "i_settle_q15",
            "profile_words",
            "burst_samples",
        ];
        let d = super::build_descriptor();
        assert_eq!(d.fields.len(), 189);
        for f in &d.fields {
            let want = [
                ("int", INT),
                ("bool", BOOL),
                ("enum", ENUM),
                ("bytes", BYTES),
            ]
            .iter()
            .find(|(_, names)| names.contains(&f.name))
            .map_or("uint", |(kind, _)| kind);
            assert_eq!(f.kind, want, "{}", f.name);
        }
    }

    #[test]
    #[should_panic(expected = "cannot state the values of gap as a bound")]
    fn an_enum_with_a_gap_has_no_bound() {
        use control_table::descriptor::EnumVariant;
        let variants = [
            EnumVariant {
                name: "A",
                value: 0,
            },
            EnumVariant {
                name: "C",
                value: 2,
            },
        ];
        super::index_run("gap", &variants);
    }

    #[test]
    #[should_panic(expected = "cannot state the bits rule of gap")]
    fn a_mask_with_a_gap_has_no_bound() {
        use control_table::descriptor::FlagDesc;
        let flags = [
            FlagDesc { name: "A", mask: 1 },
            FlagDesc { name: "C", mask: 4 },
        ];
        super::low_run("gap", &flags);
    }
}
