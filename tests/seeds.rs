//! The boot seeds, each against the values it is given.

use control_table::RegisterFile;
use osc_servo_abi::baud::BaudRate;
use osc_servo_abi::table::config;
use osc_servo_abi::table::seed::{CalibSense, CalibSenseExt, ConfigDefaults, ProtectionSeed};
use osc_servo_abi::table::{
    CALIB_BASE_ADDR, CALIB_REGION_SIZE, CONFIG_BASE_ADDR, CONFIG_REGION_SIZE, ControlTableCell,
    StallResponse, TABLE_BYTES, field,
};
use osc_servo_abi::units::ms_ticks;

fn bytes(t: &ControlTableCell) -> [u8; TABLE_BYTES as usize] {
    let mut b = [0; TABLE_BYTES as usize];
    t.read(0, &mut b).unwrap();
    b
}

/// Every byte outside `[base, base + size)` is 0.
fn zero_outside(t: &ControlTableCell, base: u16, size: u16) -> bool {
    let (lo, hi) = (base as usize, (base + size) as usize);
    let b = bytes(t);
    b[..lo].iter().chain(&b[hi..]).all(|&x| x == 0)
}

#[test]
fn seed_config_defaults_stamps_the_board_values_and_the_compiled_defaults() {
    let defaults = ConfigDefaults {
        pos_min_phys_counts: 120,
        pos_max_phys_counts: 3900,
        id: 7,
        baud: BaudRate::B2000000,
        response_deadline_us: 1500,
    };
    let protection = ProtectionSeed {
        yield_current_counts: 277,
        stall_release_counts: 100,
        oc_trip_counts: 2439,
        oc_trip_ticks: 8,
        thermal_tau_s: 4,
        cutoff_cc: 9000,
        rail_fold_q8: 1430,
        drive_polarity: true,
    };
    let t = ControlTableCell::new();
    t.seed_config_defaults(&defaults, &protection);

    use field::config as f;
    assert_eq!(t.get(f::pos_phys::POS_MIN_PHYS_COUNTS), 120);
    assert_eq!(t.get(f::pos_phys::POS_MAX_PHYS_COUNTS), 3900);
    assert_eq!(t.get(f::common::ID), 7);
    assert_eq!(t.get(f::common::BAUD_RATE_IDX), BaudRate::B2000000);
    assert_eq!(t.get(f::common::RESPONSE_DEADLINE_US), 1500);

    assert!(t.get(f::limits::DRIVE_POLARITY));
    assert_eq!(t.get(f::limits::YIELD_CURRENT_COUNTS), 277);
    assert_eq!(t.get(f::limits::STALL_RELEASE_COUNTS), 100);
    assert_eq!(t.get(f::limits::OC_TRIP_COUNTS), 2439);
    assert_eq!(t.get(f::limits::OC_TRIP_TICKS), 8);
    assert_eq!(t.get(f::thermal::THERMAL_TAU_S), 4);
    assert_eq!(t.get(f::thermal::CUTOFF_CC), 9000);
    assert_eq!(t.get(f::fault_cfg::RAIL_FOLD_Q8), 1430);

    assert_eq!(t.get(f::loop_current::DUTY_MAX_Q15), 32767);
    assert_eq!(t.get(f::loop_position::ACCEL_LIMIT_Q88), 3840);
    assert_eq!(t.get(f::loop_position::POS_DEADBAND_COUNTS), 12);
    assert_eq!(t.get(f::fusion::L1_Q016), 16384);
    assert_eq!(t.get(f::fusion::L2_Q88), 1024);
    assert_eq!(t.get(f::fusion::L3_Q88), 128);
    assert_eq!(t.get(f::limits::STALL_OMEGA_MAX_CPS), 500);
    assert_eq!(t.get(f::limits::STALL_TIME_TICKS), 10_000);
    assert_eq!(t.get(f::limits::COLLISION_TRIP_COUNTS), u16::MAX);
    assert_eq!(t.get(f::fault_cfg::POS_ERROR_COUNTS), 400);
    assert_eq!(t.get(f::fault_cfg::POS_ERROR_TIME_TICKS), 10_000);
    assert_eq!(t.get(f::fault_cfg::SENSOR_DELTA_MAX), 256);
    assert_eq!(t.get(f::fault_cfg::SENSOR_BAD_COUNT), 4);

    assert!(zero_outside(&t, CONFIG_BASE_ADDR, CONFIG_REGION_SIZE));
}

/// What the seed leaves at 0: the soft limits are off, every loop gain is 0
/// and the current cap and the speed ceiling are unset.
#[test]
fn seed_config_defaults_leaves_the_gains_the_cap_and_the_soft_limits_at_zero() {
    let t = ControlTableCell::new();
    let protection = ProtectionSeed {
        yield_current_counts: 0,
        stall_release_counts: 0,
        oc_trip_counts: 0,
        oc_trip_ticks: 0,
        thermal_tau_s: 0,
        cutoff_cc: 0,
        rail_fold_q8: 0,
        drive_polarity: false,
    };
    let defaults = ConfigDefaults {
        pos_min_phys_counts: 0,
        pos_max_phys_counts: 0,
        id: 1,
        baud: BaudRate::default(),
        response_deadline_us: 0,
    };
    t.seed_config_defaults(&defaults, &protection);

    use field::config as f;
    assert_eq!(t.get(f::pos_soft::POS_MIN_SOFT_COUNTS), 0);
    assert_eq!(t.get(f::pos_soft::POS_MAX_SOFT_COUNTS), 0);
    assert_eq!(t.get(f::limits::CURRENT_LIMIT_COUNTS), 0);
    assert_eq!(t.get(f::loop_position::SPEED_CEILING_CPS), 0);
    assert_eq!(t.get(f::loop_position::VELOCITY_LIMIT_CPS), 0);
    assert_eq!(t.get(f::limits::STALL_RESPONSE), StallResponse::Fault);
    assert!(!t.get(f::limits::OPENLOOP_ZERO_BRAKE));
    for gain in [
        f::loop_position::P_KP_Q88,
        f::loop_velocity::V_KP_Q88,
        f::loop_velocity::V_KI_Q412,
        f::loop_velocity::V_KAW_Q412,
        f::loop_velocity::J_FF_Q88,
        f::loop_current::I_KP_Q88,
        f::loop_current::I_KI_Q412,
        f::loop_current::I_KAW_Q412,
        f::fusion::POT_STEADY_COUNTS_PER_A,
        f::fusion::POT_FAST_COUNTS_PER_A,
    ] {
        assert_eq!(t.get(gain), 0);
    }
    assert_eq!(t.get(f::common::BAUD_RATE_IDX), BaudRate::default());
    assert_eq!(config::DEFAULT_STALL_TIME_TICKS, ms_ticks(500));
}

#[test]
fn seed_calib_sense_stamps_each_word_into_its_block() {
    let sense = CalibSense {
        shunt_r_mohm: 60,
        shunt_gain_milli: 14_884,
        vmotor_div_top_ohm: 6_400,
        vmotor_div_bot_ohm: 1_600,
        vdd_mv: 3300,
        tick_hz: 20_000,
        i_window_min_ticks: 51,
        v_window_min_ticks: 52,
    };
    let ext = CalibSenseExt {
        vbus_div_top_ohm: 20_000,
        vbus_div_bot_ohm: 10_000,
        ntc_pullup_ohm: 10_001,
        ntc_r25_ohm: 10_002,
        ntc_beta: 3950,
        vmotor_bias_nom_counts: 773,
        rail_drop_mv: 280,
        vmotor_bias_top_ohm: 430,
        vmotor_bias_bot_ohm: 100,
    };
    let t = ControlTableCell::new();
    t.seed_calib_sense(&sense, &ext, 1200);

    use field::calib as f;
    assert_eq!(t.get(f::ntc::NTC_PULLUP_OHM), 10_001);
    assert_eq!(t.get(f::ntc::NTC_R25_OHM), 10_002);
    assert_eq!(t.get(f::ntc::NTC_BETA), 3950);
    assert_eq!(t.get(f::supply::VDD_MV), 3300);
    assert_eq!(t.get(f::supply::RAIL_DROP_MV), 280);
    assert_eq!(t.get(f::current_sense::SHUNT_R_MOHM), 60);
    assert_eq!(t.get(f::current_sense::SHUNT_GAIN_MILLI), 14_884);
    assert_eq!(t.get(f::voltage_sense::VBUS_DIV_TOP_OHM), 20_000);
    assert_eq!(t.get(f::voltage_sense::VBUS_DIV_BOT_OHM), 10_000);
    assert_eq!(t.get(f::voltage_sense::VMOTOR_DIV_TOP_OHM), 6_400);
    assert_eq!(t.get(f::voltage_sense::VMOTOR_DIV_BOT_OHM), 1_600);
    assert_eq!(t.get(f::voltage_sense::VMOTOR_BIAS_TOP_OHM), 430);
    assert_eq!(t.get(f::voltage_sense::VMOTOR_BIAS_BOT_OHM), 100);
    assert_eq!(t.get(f::voltage_sense::VMOTOR_BIAS_NOM_COUNTS), 773);
    assert_eq!(t.get(f::timing::TICK_HZ), 20_000);
    assert_eq!(t.get(f::timing::PWM_PERIOD_TICKS), 1200);
    assert_eq!(t.get(f::timing::I_WINDOW_MIN_TICKS), 51);
    assert_eq!(t.get(f::timing::V_WINDOW_MIN_TICKS), 52);

    // The words `seed_calib_board` owns stay as they were.
    assert_eq!(t.get(f::ntc_site::NTC_SITE), 0);
    assert_eq!(t.get(f::supply::RAIL_SOURCE_MOHM), 0);
    assert_eq!(t.get(f::current_sense::OC_TRIP_MA), 0);
    assert_eq!(t.get(f::timing::BRIDGE_MIN_TICKS), 0);
    assert!(zero_outside(&t, CALIB_BASE_ADDR, CALIB_REGION_SIZE));
}

#[test]
fn the_reference_seeds_stamp_their_telemetry_words() {
    let t = ControlTableCell::new();
    t.seed_current_bias(2051);
    t.seed_vmotor_bias(773);
    t.seed_vref(1489);

    use field::telemetry::refs;
    assert_eq!(t.get(refs::CURRENT_BIAS_COUNTS), 2051);
    assert_eq!(t.get(refs::VMOTOR_BIAS_COUNTS), 773);
    assert_eq!(t.get(refs::VREF_RAW), 1489);
    assert_eq!(t.get(refs::WINDOW_FLOOR_Q15), 0);
    assert_eq!(bytes(&t).iter().filter(|&&x| x != 0).count(), 6);
}
