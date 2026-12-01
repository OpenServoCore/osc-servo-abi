//! `seed_calib_board` writes through a raw pointer into the shared table.
//! This test is what the CI's Miri job runs that path with.

use osc_servo_abi::table::calib::{CalibBoard, CalibCharacterization, NtcSite, SETTLE_WORDS};
use osc_servo_abi::table::{ControlTableCell, field};

#[test]
fn seed_calib_board_stamps_every_board_fact() {
    let mut i_settle_q15 = [0u16; SETTLE_WORDS];
    for (i, w) in i_settle_q15.iter_mut().enumerate() {
        *w = 30_000 + i as u16;
    }
    let board = CalibBoard {
        bridge_min_ticks: 40,
        oc_trip_ma: 2_500,
        oc_trip_us: 20,
        rail_source_mohm: 150,
        characterization: CalibCharacterization {
            i_settle_start_ticks: 48,
            i_settle_q15,
            window_scale_q15: 31_000,
            terminal_offset_q4: -12,
            brake_loop_mohm: 410,
            crest_sample_ticks: 7,
            shunt_on_lag_q4: 21,
            tap_on_lag_q4: 22,
            off_lag_q4: 23,
            shunt_settle_q4: 24,
        },
    };
    let t = ControlTableCell::new();
    // SAFETY: the table is local to this test, so nothing else can touch it.
    unsafe { t.seed_calib_board(&board, NtcSite::Can) };

    use field::calib::{characterization as c, current_sense, ntc_site, supply, timing};
    assert_eq!(t.get(ntc_site::NTC_SITE), NtcSite::Can as u8);
    assert_eq!(t.get(supply::RAIL_SOURCE_MOHM), 150);
    assert_eq!(t.get(current_sense::OC_TRIP_MA), 2_500);
    assert_eq!(t.get(current_sense::OC_TRIP_US), 20);
    assert_eq!(t.get(timing::BRIDGE_MIN_TICKS), 40);
    assert_eq!(t.get(c::I_SETTLE_START_TICKS), 48);
    assert_eq!(t.get(c::I_SETTLE_Q15.at(0).unwrap()), 30_000);
    assert_eq!(
        t.get(c::I_SETTLE_Q15.at(SETTLE_WORDS - 1).unwrap()),
        30_000 + SETTLE_WORDS as u16 - 1
    );
    assert_eq!(t.get(c::WINDOW_SCALE_Q15), 31_000);
    assert_eq!(t.get(c::TERMINAL_OFFSET_Q4), -12);
    assert_eq!(t.get(c::BRAKE_LOOP_MOHM), 410);
    assert_eq!(t.get(c::CREST_SAMPLE_TICKS), 7);
    assert_eq!(t.get(c::SHUNT_ON_LAG_Q4), 21);
    assert_eq!(t.get(c::TAP_ON_LAG_Q4), 22);
    assert_eq!(t.get(c::OFF_LAG_Q4), 23);
    assert_eq!(t.get(c::SHUNT_SETTLE_Q4), 24);
}
