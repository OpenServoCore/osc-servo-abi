//! `seed_calib_board` writes through a raw pointer into the shared table.
//! This test is what the CI's Miri job runs that path with.

use control_table::RegisterFile;
use osc_servo_abi::table::calib::{CalibCharacterization, NtcSite, SETTLE_WORDS};
use osc_servo_abi::table::seed::CalibBoard;
use osc_servo_abi::table::{ControlTableCell, TABLE_BYTES, field};

fn board() -> CalibBoard {
    let mut i_settle_q15 = [0u16; SETTLE_WORDS];
    for (i, w) in i_settle_q15.iter_mut().enumerate() {
        *w = 30_000 + i as u16;
    }
    CalibBoard {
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
    }
}

fn bytes(t: &ControlTableCell) -> [u8; TABLE_BYTES as usize] {
    let mut b = [0; TABLE_BYTES as usize];
    t.read(0, &mut b).unwrap();
    b
}

/// The same facts through `set`, one field per store.
fn set_each(t: &ControlTableCell, board: &CalibBoard, site: NtcSite) {
    use field::calib::{characterization as c, current_sense, ntc_site, supply, timing};
    let ch = &board.characterization;
    t.set(ntc_site::NTC_SITE, site as u8);
    t.set(supply::RAIL_SOURCE_MOHM, board.rail_source_mohm);
    t.set(current_sense::OC_TRIP_MA, board.oc_trip_ma);
    t.set(current_sense::OC_TRIP_US, board.oc_trip_us);
    t.set(timing::BRIDGE_MIN_TICKS, board.bridge_min_ticks);
    t.set(c::I_SETTLE_START_TICKS, ch.i_settle_start_ticks);
    for (word, value) in c::I_SETTLE_Q15.elems().zip(ch.i_settle_q15) {
        t.set(word, value);
    }
    t.set(c::WINDOW_SCALE_Q15, ch.window_scale_q15);
    t.set(c::TERMINAL_OFFSET_Q4, ch.terminal_offset_q4);
    t.set(c::BRAKE_LOOP_MOHM, ch.brake_loop_mohm);
    t.set(c::CREST_SAMPLE_TICKS, ch.crest_sample_ticks);
    t.set(c::SHUNT_ON_LAG_Q4, ch.shunt_on_lag_q4);
    t.set(c::TAP_ON_LAG_Q4, ch.tap_on_lag_q4);
    t.set(c::OFF_LAG_Q4, ch.off_lag_q4);
    t.set(c::SHUNT_SETTLE_Q4, ch.shunt_settle_q4);
}

#[test]
fn seed_calib_board_stamps_every_board_fact_and_nothing_else() {
    let board = board();
    let seeded = ControlTableCell::new();
    // SAFETY: the table is local to this test, so nothing else can touch it.
    unsafe { seeded.seed_calib_board(&board, NtcSite::Can) };

    let expected = ControlTableCell::new();
    set_each(&expected, &board, NtcSite::Can);
    assert!(bytes(&seeded) == bytes(&expected));

    use field::calib::{characterization as c, ntc_site};
    assert_eq!(seeded.get(ntc_site::NTC_SITE), 2);
    assert_eq!(seeded.get(c::I_SETTLE_START_TICKS), 48);
    for (i, word) in c::I_SETTLE_Q15.elems().enumerate() {
        assert_eq!(seeded.get(word), 30_000 + i as u16);
    }
    assert_eq!(seeded.get(c::TERMINAL_OFFSET_Q4), -12);
    assert_eq!(seeded.get(c::SHUNT_SETTLE_Q4), 24);
    assert!(bytes(&seeded) != bytes(&ControlTableCell::new()));
}

/// The seed replaces what a saved image left in the board facts and keeps
/// the calibration beside them.
#[test]
fn seed_calib_board_overwrites_a_loaded_image_and_keeps_the_calibration() {
    use field::calib::{characterization as c, motor, timing};
    let t = ControlTableCell::new();
    t.set(motor::R_Q12, 1234);
    t.set(timing::V_WINDOW_MIN_TICKS, 77);
    for word in c::I_SETTLE_Q15.elems() {
        t.set(word, 0xFFFF);
    }
    t.set(c::SHUNT_SETTLE_Q4, 0xFFFF);
    // SAFETY: the table is local to this test, so nothing else can touch it.
    unsafe { t.seed_calib_board(&board(), NtcSite::Air) };

    assert_eq!(t.get(motor::R_Q12), 1234);
    assert_eq!(t.get(timing::V_WINDOW_MIN_TICKS), 77);
    assert_eq!(t.get(c::I_SETTLE_Q15.at(SETTLE_WORDS - 1).unwrap()), 30_023);
    assert_eq!(t.get(c::SHUNT_SETTLE_Q4), 24);
}
