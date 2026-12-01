//! The flag registers and `fault_code`, as the descriptors list them.

use bitflags::Flags;
use control_table::descriptor::FieldKind;
use osc_servo_abi::table::ControlTable;
use osc_servo_abi::table::burst::BurstChans;
use osc_servo_abi::table::identity::CapabilityFlags;
use osc_servo_abi::table::telemetry::{
    FaultCode, FaultFlags, LimitFlags, ModeSet, StatusFlags, ThermFlags, TickFlags,
};

/// Each flag register is a flags field of its type, as wide as before,
/// and lists one named bit per constant of the type.
#[test]
fn the_flag_registers_are_flags_fields() {
    fn names<F: Flags>() -> Vec<(&'static str, u32)>
    where
        F::Bits: Into<u32>,
    {
        F::FLAGS
            .iter()
            .map(|f| (f.name(), f.value().bits().into()))
            .collect()
    }
    type Named = Vec<(&'static str, u32)>;
    let regs: [(&str, u16, Named); 9] = [
        ("capability_flags", 4, names::<CapabilityFlags>()),
        ("fault_flags", 1, names::<FaultFlags>()),
        ("status_flags", 1, names::<StatusFlags>()),
        ("refused_modes", 1, names::<ModeSet>()),
        ("limit_flags", 1, names::<LimitFlags>()),
        ("tick_flags", 2, names::<TickFlags>()),
        ("therm_flags", 1, names::<ThermFlags>()),
        ("burst_chans", 1, names::<BurstChans>()),
        ("burst_chans_echo", 1, names::<BurstChans>()),
    ];
    for (name, width, want) in regs {
        let d = ControlTable::FIELDS
            .iter()
            .find(|d| d.name == name)
            .unwrap();
        assert_eq!(d.width, width, "{name}");
        let FieldKind::Flags(bits) = d.kind else {
            panic!("{name} is {:?}", d.kind)
        };
        let got: Vec<_> = bits.iter().map(|b| (b.name, b.mask)).collect();
        assert_eq!(got, want, "{name}");
    }
    assert_eq!(
        names::<FaultFlags>(),
        [
            ("OVER_CURRENT", 1 << 0),
            ("OVER_TEMP", 1 << 1),
            ("STALL", 1 << 2),
            ("POSITION_ERROR", 1 << 3),
            ("SENSOR", 1 << 4),
            ("CONFIG", 1 << 6),
            ("DEADMAN", 1 << 7),
        ]
    );
    assert_eq!(
        names::<LimitFlags>()
            .iter()
            .map(|n| n.1)
            .collect::<Vec<_>>(),
        (0..8).map(|b| 1 << b).collect::<Vec<_>>()
    );
}

/// `fault_code` is an enum field whose variants are the assigned codes,
/// and each code but 0 names one bit of `fault_flags`.
#[test]
fn fault_code_is_an_enum_of_the_assigned_codes() {
    let d = ControlTable::FIELDS
        .iter()
        .find(|d| d.name == "fault_code")
        .unwrap();
    let FieldKind::Enum(vs) = d.kind else {
        panic!("fault_code is {:?}", d.kind)
    };
    let codes: Vec<_> = vs.iter().map(|v| (v.name, v.value)).collect();
    assert_eq!(
        codes,
        [
            ("None", 0),
            ("OverCurrent", 1),
            ("OverTemp", 2),
            ("Stall", 3),
            ("PositionError", 4),
            ("Sensor", 5),
            ("Config", 7),
            ("Deadman", 9),
        ]
    );
    let mut seen = FaultFlags::empty();
    for code in 0..=u8::MAX {
        let Some(kind) = FaultCode::from_u8(code) else {
            assert!(!vs.iter().any(|v| v.value == code), "{code}");
            continue;
        };
        assert_eq!(kind as u8, code);
        let bit = kind.flag();
        assert_eq!(bit.bits().count_ones(), u32::from(code != 0), "{code}");
        assert!(!seen.intersects(bit), "{code}");
        seen |= bit;
    }
    assert_eq!(seen, FaultFlags::all());
}

/// A host can set only the defined channel bits, and the firmware reads
/// the field back as its type.
#[test]
fn burst_chans_takes_the_defined_bits_only() {
    use control_table::{Error, RegisterFile, ValidationKind};
    use osc_servo_abi::table::{ControlTableCell, addr, field};

    let t = ControlTableCell::new();
    let at = addr::control::burst::BURST_CHANS;
    t.write(at, &[0b1011]).unwrap();
    assert_eq!(
        t.get(field::control::burst::BURST_CHANS),
        BurstChans::VMOTOR_A | BurstChans::VMOTOR_B | BurstChans::INTERLEAVE
    );
    assert_eq!(
        t.write(at, &[0b1_0000]),
        Err(Error::Validation(ValidationKind::Compare))
    );
}

/// `refused_modes` holds a mode at `1 << mode`.
#[test]
fn a_mode_set_holds_each_mode_at_its_bit() {
    use osc_servo_abi::table::Mode;
    for mode in [
        Mode::OpenLoop,
        Mode::Current,
        Mode::Velocity,
        Mode::Position,
    ] {
        let set = ModeSet::of(mode);
        assert_eq!(set.bits(), 1 << mode as u8);
        assert!(set.holds(mode));
        assert!(!(ModeSet::all() - set).holds(mode));
    }
    assert_eq!(ModeSet::all().bits(), 0b1111);
}

#[test]
fn a_save_clears_every_status_bit() {
    assert_eq!(StatusFlags::SAVE_CLEARS, StatusFlags::all());
    assert_eq!(StatusFlags::all().bits(), 0b111);
}

/// `Debug` names the set bits and shows the unnamed ones in hex.
#[test]
fn debug_names_the_set_bits() {
    let f = FaultFlags::OVER_CURRENT | FaultFlags::STALL;
    assert_eq!(format!("{f:?}"), "FaultFlags(OVER_CURRENT | STALL)");
    assert_eq!(format!("{:?}", FaultFlags::empty()), "FaultFlags(0x0)");
    let unnamed = FaultFlags::from_bits_retain(1 << 5) | FaultFlags::DEADMAN;
    assert_eq!(format!("{unnamed:?}"), "FaultFlags(DEADMAN | 0x20)");
    assert_eq!(
        format!("{:?}", CapabilityFlags::TEL_ROWS),
        "CapabilityFlags(TEL_ROWS)"
    );
}
