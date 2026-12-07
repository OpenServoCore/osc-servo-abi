//! The code enums: one way from a byte and one way back, and `ALL` in wire
//! order.

use std::collections::HashSet;
use std::fmt::Debug;
use std::hash::Hash;

use control_table::descriptor::FieldKind;
use osc_servo_abi::baud::BaudRate;
use osc_servo_abi::table::telemetry::FaultCode;
use osc_servo_abi::table::{ControlTable, Mode, NtcSite, StallResponse, calib, config, control};

/// For every byte, `from` and `TryFrom` agree, take exactly the codes of
/// `all` and give the refused byte back. `all` is in code order, each
/// entry once.
fn one_way_from_a_byte<E, Err>(all: &[E], from: fn(u8) -> Option<E>, refused: fn(Err) -> u8)
where
    E: Copy + Debug + Eq + Hash + Into<u8> + TryFrom<u8, Error = Err>,
    Err: Debug,
{
    let codes: Vec<u8> = all.iter().map(|&e| e.into()).collect();
    assert!(codes.is_sorted_by(|a, b| a < b), "{codes:?}");
    assert_eq!(all.iter().collect::<HashSet<_>>().len(), all.len());
    for byte in 0..=u8::MAX {
        let want = all.iter().copied().find(|&e| e.into() == byte);
        assert_eq!(from(byte), want, "{byte}");
        match E::try_from(byte) {
            Ok(e) => assert_eq!(Some(e), want, "{byte}"),
            Err(err) => {
                assert_eq!(want, None, "{byte}");
                assert_eq!(refused(err), byte);
            }
        }
    }
}

/// The codes of an enum field, as the descriptor lists them.
fn variants(name: &str) -> Vec<u8> {
    let d = ControlTable::FIELDS
        .iter()
        .find(|d| d.name == name)
        .unwrap();
    let FieldKind::Enum(vs) = d.kind else {
        panic!("{name} is {:?}", d.kind)
    };
    vs.iter().map(|v| v.value).collect()
}

fn codes<E: Copy + Into<u8>>(all: &[E]) -> Vec<u8> {
    all.iter().map(|&e| e.into()).collect()
}

#[test]
fn each_code_enum_reads_exactly_its_codes() {
    one_way_from_a_byte(&BaudRate::ALL, BaudRate::from_idx, |e| e.index());
    one_way_from_a_byte(&FaultCode::ALL, FaultCode::from_u8, |e| e.0);
    one_way_from_a_byte(&Mode::ALL, Mode::from_u8, |e| e.0);
    one_way_from_a_byte(&StallResponse::ALL, StallResponse::from_u8, |e| e.0);
    one_way_from_a_byte(&NtcSite::ALL, NtcSite::from_u8, |e| e.0);
}

/// `ALL` is the list the descriptor gives a host, in the same order.
#[test]
fn all_lists_the_codes_the_descriptor_lists() {
    assert_eq!(codes(&BaudRate::ALL), variants("baud_rate_idx"));
    assert_eq!(codes(&FaultCode::ALL), variants("fault_code"));
    assert_eq!(codes(&Mode::ALL), variants("mode"));
    assert_eq!(codes(&StallResponse::ALL), variants("stall_response"));
    assert_eq!(codes(&NtcSite::ALL), [1, 2]);
}

/// The edges: the first byte past the last code, and 0, which is no site.
#[test]
fn the_byte_past_the_last_code_is_refused() {
    assert_eq!(Mode::try_from(4), Err(control::UnknownCode(4)));
    assert_eq!(StallResponse::try_from(2), Err(config::UnknownCode(2)));
    assert_eq!(NtcSite::try_from(0), Err(calib::UnknownCode(0)));
    assert_eq!(NtcSite::try_from(3), Err(calib::UnknownCode(3)));
    assert_eq!(FaultCode::from_u8(6), None);
    assert_eq!(FaultCode::from_u8(10), None);
}

/// The error names the byte and is an error a host can box.
#[test]
fn an_unknown_code_says_which_byte() {
    let errors: [(Box<dyn std::error::Error>, &str); 4] = [
        (
            Box::new(Mode::try_from(9).unwrap_err()),
            "mode 9 is not one of 0 to 3",
        ),
        (
            Box::new(StallResponse::try_from(9).unwrap_err()),
            "stall response 9 is not 0 or 1",
        ),
        (
            Box::new(FaultCode::try_from(6).unwrap_err()),
            "fault code 6 is not assigned",
        ),
        (
            Box::new(NtcSite::try_from(0).unwrap_err()),
            "ntc site 0 is not 1 or 2",
        ),
    ];
    for (e, want) in errors {
        assert_eq!(e.to_string(), want);
        assert!(e.source().is_none());
    }
}

/// `from_u8` is usable in a constant, as the firmware's tables need.
#[test]
fn from_u8_runs_in_const_context() {
    const MODE: Option<Mode> = Mode::from_u8(3);
    const STALL: Option<StallResponse> = StallResponse::from_u8(1);
    const SITE: Option<NtcSite> = NtcSite::from_u8(2);
    const FAULT: Option<FaultCode> = FaultCode::from_u8(9);
    assert_eq!(MODE, Some(Mode::Position));
    assert_eq!(STALL, Some(StallResponse::Yield));
    assert_eq!(SITE, Some(NtcSite::Can));
    assert_eq!(FAULT, Some(FaultCode::Deadman));
}
