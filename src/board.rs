//! The words the boot seeds write.
//!
//! Each struct holds table words as they are stored, named by their fields,
//! and is the input of a `seed_*` method of
//! [`ControlTableCell`](crate::table::ControlTableCell). See "Seeding the
//! table at boot" in the [`table`](crate::table) module.

use crate::baud::BaudRate;
use crate::table::calib::CalibCharacterization;

/// The CONFIG words that `seed_config_defaults` writes from the board's
/// description: the bus settings and the physical travel. The host owns
/// them after boot.
#[derive(Copy, Clone, Debug, Default)]
pub struct ConfigDefaults {
    /// CONFIG `pos_min_phys_counts`.
    pub pos_min_phys_counts: i32,
    /// CONFIG `pos_max_phys_counts`.
    pub pos_max_phys_counts: i32,
    /// CONFIG `id`.
    pub id: u8,
    /// CONFIG `baud_rate_idx`, as its rate.
    pub baud: BaudRate,
    /// CONFIG `response_deadline_us`.
    pub response_deadline_us: u16,
}

/// The CONFIG protection words that `seed_config_defaults` writes, in the
/// table's counts and ticks. The functions of [`units`](crate::units)
/// convert a board's milliamps and microseconds into them. The host owns
/// them after boot.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ProtectionSeed {
    /// CONFIG `yield_current_counts`.
    pub yield_current_counts: u16,
    /// CONFIG `stall_release_counts`.
    pub stall_release_counts: u16,
    /// CONFIG `oc_trip_counts`.
    pub oc_trip_counts: u16,
    /// CONFIG `oc_trip_ticks`.
    pub oc_trip_ticks: u8,
    /// CONFIG `thermal_tau_s`.
    pub thermal_tau_s: u16,
    /// CONFIG `cutoff_cc`.
    pub cutoff_cc: i16,
    /// CONFIG `rail_fold_q8`.
    pub rail_fold_q8: u16,
    /// CONFIG `drive_polarity`.
    pub drive_polarity: bool,
}

/// The CALIB sense-chain words that `seed_calib_sense` writes, which a
/// host converts raw counts with. Divider legs are in ohms and the
/// amplifier gain is times 1000. `vdd_mv` is the board's VDD at the chip
/// pin, which is also the ADC's reference. `tick_hz` is the control tick
/// rate, and the window floors are in PWM timer ticks.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct CalibSense {
    /// CALIB `shunt_r_mohm`.
    pub shunt_r_mohm: u16,
    /// CALIB `shunt_gain_milli`.
    pub shunt_gain_milli: u16,
    /// CALIB `vmotor_div_top_ohm`.
    pub vmotor_div_top_ohm: u16,
    /// CALIB `vmotor_div_bot_ohm`.
    pub vmotor_div_bot_ohm: u16,
    /// CALIB `vdd_mv`.
    pub vdd_mv: u16,
    /// CALIB `tick_hz`.
    pub tick_hz: u16,
    /// CALIB `i_window_min_ticks`.
    pub i_window_min_ticks: u16,
    /// CALIB `v_window_min_ticks`.
    pub v_window_min_ticks: u16,
}

/// The CALIB supply-sense and thermistor words that `seed_calib_sense`
/// writes. They are the rail divider's legs, the NTC's pull-up, R25 and
/// beta, the input drop, the nominal bias of the motor-terminal dividers,
/// and the VDD divider that makes that bias. Current in a terminal leg
/// moves the bias node under drive, so a host that reads one terminal
/// alone corrects for it from these legs. The bias measured at boot is
/// `vmotor_bias_counts` in TELEMETRY.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct CalibSenseExt {
    /// CALIB `vbus_div_top_ohm`.
    pub vbus_div_top_ohm: u16,
    /// CALIB `vbus_div_bot_ohm`.
    pub vbus_div_bot_ohm: u16,
    /// CALIB `ntc_pullup_ohm`.
    pub ntc_pullup_ohm: u16,
    /// CALIB `ntc_r25_ohm`.
    pub ntc_r25_ohm: u16,
    /// CALIB `ntc_beta`.
    pub ntc_beta: u16,
    /// CALIB `vmotor_bias_nom_counts`.
    pub vmotor_bias_nom_counts: u16,
    /// CALIB `rail_drop_mv`.
    pub rail_drop_mv: u16,
    /// CALIB `vmotor_bias_top_ohm`.
    pub vmotor_bias_top_ohm: u16,
    /// CALIB `vmotor_bias_bot_ohm`.
    pub vmotor_bias_bot_ohm: u16,
}

/// The CALIB board-fact words that `seed_calib_board` writes: the bridge's
/// shortest pulse, the protection values CONFIG is seeded from as the
/// board states them, the settle table and the characterization. The
/// firmware never reads them back.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct CalibBoard {
    /// CALIB `bridge_min_ticks`.
    pub bridge_min_ticks: u16,
    /// CALIB `oc_trip_ma`.
    pub oc_trip_ma: u16,
    /// CALIB `oc_trip_us`.
    pub oc_trip_us: u16,
    /// CALIB `rail_source_mohm`.
    pub rail_source_mohm: u16,
    /// The CALIB settle table and characterization block, 0 past the
    /// settle table's last band.
    pub characterization: CalibCharacterization,
}
