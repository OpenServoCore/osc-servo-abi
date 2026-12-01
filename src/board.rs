//! The board's inputs to the boot seeds and the rules they are checked
//! with.
//!
//! A board states its sense chain, its protection defaults, its settle
//! table and its characterization in physical units. [`ProtectionSeed`]
//! and [`CalibBoard`] turn them into the words that the `seed_*` methods of
//! [`ControlTableCell`](crate::table::ControlTableCell) write. Each rule is
//! a `const fn` that returns the rule a value breaks, with an `assert_*`
//! form that panics with it. Checked in a `const`, a value that breaks a
//! rule fails the build.

use crate::baud::BaudRate;
use crate::table::calib::{CalibCharacterization, SETTLE_WORDS};
use crate::units::{
    DividerTap, ShuntChain, current_counts, rail_fold_q8, us_ticks, us_ticks_u8, vmotor_counts,
};

/// What `seed_config_defaults` takes from the board. The host owns the
/// fields after boot.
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

/// A board's protection defaults in physical units. They are what its
/// motor, its supply and its sense chain can stand. Every board states
/// each field, and [`ProtectionSeed`] converts them for CONFIG.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ProtectionDefaults {
    /// The press trigger and Yield fold level, `yield_current_counts`.
    pub yield_current_ma: u16,
    /// `stall_release_counts`, under `yield_current_ma` so a held press stays
    /// folded.
    pub stall_release_ma: u16,
    /// The overcurrent trip, `oc_trip_counts`.
    pub oc_trip_ma: u16,
    /// The overcurrent trip window, `oc_trip_ticks`.
    pub oc_trip_us: u16,
    /// The rotor node's time constant, `thermal_tau_s`.
    pub thermal_tau_s: u16,
    /// Deg C x100.
    pub cutoff_cc: i16,
    /// The source a stall may sag the rail through, `rail_fold_q8`.
    pub rail_source_mohm: u16,
    /// false = the motor leads are wired reversed.
    pub drive_polarity: bool,
}

/// [`ProtectionDefaults`] in the table's units, through the board's shunt
/// chain and motor-terminal divider. It is made in a `const`, because its
/// math divides and the servo's chip has no divide instruction.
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

impl ProtectionSeed {
    /// Converts `p` through the current sense chain `shunt` and the
    /// motor-terminal divider `terminal`.
    ///
    /// # Panics
    ///
    /// When `shunt.vdd_mv` or `terminal.vdd_mv` is 0, or both legs of
    /// `terminal` are 0.
    pub const fn from_chain(
        p: &ProtectionDefaults,
        shunt: &ShuntChain,
        terminal: &DividerTap,
    ) -> Self {
        Self {
            yield_current_counts: current_counts(p.yield_current_ma, shunt),
            stall_release_counts: current_counts(p.stall_release_ma, shunt),
            oc_trip_counts: current_counts(p.oc_trip_ma, shunt),
            oc_trip_ticks: us_ticks_u8(p.oc_trip_us),
            thermal_tau_s: p.thermal_tau_s,
            cutoff_cc: p.cutoff_cc,
            rail_fold_q8: rail_fold_q8(p.rail_source_mohm, shunt, terminal),
            drive_polarity: p.drive_polarity,
        }
    }

    /// The same, through the chains as CALIB holds them.
    pub const fn from_sense(p: &ProtectionDefaults, sense: &CalibSense) -> Self {
        let shunt = ShuntChain {
            shunt_r_mohm: sense.shunt_r_mohm,
            gain_milli: sense.shunt_gain_milli,
            vdd_mv: sense.vdd_mv,
        };
        let terminal = DividerTap {
            top_ohm: sense.vmotor_div_top_ohm as u32,
            bot_ohm: sense.vmotor_div_bot_ohm as u32,
            vdd_mv: sense.vdd_mv,
        };
        Self::from_chain(p, &shunt, &terminal)
    }
}

/// The highest code of the 12-bit ADC.
const ADC_TOP_CODE: u16 = 4095;

impl ProtectionDefaults {
    /// Returns the rule these defaults break, or `None`. The arguments are
    /// those of [`ProtectionSeed::from_chain`]. The order rules compare the
    /// values in counts, as the firmware does.
    #[must_use]
    pub const fn violation(
        &self,
        shunt: &ShuntChain,
        terminal: &DividerTap,
    ) -> Option<&'static str> {
        // Ahead of the seed: a zero vdd divides by zero in the conversions.
        if shunt.shunt_r_mohm == 0 {
            return Some("ProtectionDefaults: shunt.shunt_r_mohm must be nonzero");
        }
        if shunt.gain_milli == 0 {
            return Some("ProtectionDefaults: shunt.gain_milli must be nonzero");
        }
        if shunt.vdd_mv == 0 {
            return Some("ProtectionDefaults: shunt.vdd_mv must be nonzero");
        }
        if terminal.bot_ohm == 0 {
            return Some("ProtectionDefaults: terminal.bot_ohm must be nonzero");
        }
        if terminal.vdd_mv == 0 {
            return Some("ProtectionDefaults: terminal.vdd_mv must be nonzero");
        }
        let s = ProtectionSeed::from_chain(self, shunt, terminal);
        // 0 reads as the cap, and the cap boots unset, so the trip is the
        // limit.
        if s.yield_current_counts == 0 {
            if s.stall_release_counts >= s.oc_trip_counts {
                return Some(
                    "ProtectionDefaults: stall_release_ma must read under oc_trip_ma \
                     while yield_current_ma is 0, or a held press unfolds",
                );
            }
        } else {
            if s.stall_release_counts >= s.yield_current_counts {
                return Some(
                    "ProtectionDefaults: stall_release_ma must read under yield_current_ma, \
                     or a held press unfolds",
                );
            }
            if s.yield_current_counts >= s.oc_trip_counts {
                return Some(
                    "ProtectionDefaults: yield_current_ma must read under oc_trip_ma, \
                     or the trip latches before the press",
                );
            }
        }
        // A necessary check only: the amplifier's zero and its saturation
        // take more of the range.
        if s.oc_trip_counts > ADC_TOP_CODE {
            return Some(
                "ProtectionDefaults: oc_trip_ma must read under the ADC's full scale \
                 through the sense chain, or the trip never fires",
            );
        }
        if us_ticks(self.oc_trip_us) > u8::MAX as u64 {
            return Some("ProtectionDefaults: oc_trip_us must round to at most 255 control ticks");
        }
        None
    }

    /// Panics with the rule [`Self::violation`] returns. In a `const` this
    /// fails the build.
    pub const fn assert_valid(&self, shunt: &ShuntChain, terminal: &DividerTap) {
        if let Some(rule) = self.violation(shunt, terminal) {
            panic!("{}", rule);
        }
    }
}

/// Returns the rule a board's rail floor breaks through its rail divider,
/// or `None`. The floor is where the rail fold reaches 0. At 0 mV it guards
/// nothing, and at the rail tap's full scale no rail reads over it, so the
/// fold would hold the drive at 0.
#[must_use]
pub const fn rail_floor_violation(rail_floor_mv: u16, rail: &DividerTap) -> Option<&'static str> {
    if rail.bot_ohm == 0 {
        return Some("rail_floor_violation: rail.bot_ohm must be nonzero");
    }
    if rail.vdd_mv == 0 {
        return Some("rail_floor_violation: rail.vdd_mv must be nonzero");
    }
    if rail_floor_mv == 0 {
        return Some("rail_floor_violation: rail_floor_mv must be nonzero");
    }
    if vmotor_counts(rail_floor_mv, rail) >= ADC_TOP_CODE {
        return Some(
            "rail_floor_violation: rail_floor_mv must read under the rail tap's full scale",
        );
    }
    None
}

/// Panics with the rule [`rail_floor_violation`] returns. In a `const` this
/// fails the build.
pub const fn assert_rail_floor(rail_floor_mv: u16, rail: &DividerTap) {
    if let Some(rule) = rail_floor_violation(rail_floor_mv, rail) {
        panic!("{}", rule);
    }
}

/// A set of defaults that passes every rule, for the tests.
#[cfg(test)]
pub(crate) const TEST_PROTECTION: ProtectionDefaults = ProtectionDefaults {
    yield_current_ma: 250,
    stall_release_ma: 90,
    oc_trip_ma: 2200,
    oc_trip_us: 400,
    thermal_tau_s: 4,
    cutoff_cc: 9000,
    rail_source_mohm: 800,
    drive_polarity: true,
};

/// The sense-chain values a host converts raw counts with, as the board
/// states them. Divider legs are in ohms and the amplifier gain is times
/// 1000. `vdd_mv` is the board's VDD at the chip pin, which is also the
/// ADC's reference. `tick_hz` is the control tick rate, and the window
/// floors are in PWM timer ticks. `seed_calib_sense` writes each one into
/// its CALIB block.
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

/// The supply-sense and thermistor values of the board, as the board
/// states them. They are the rail divider's legs, the NTC's pull-up, R25
/// and beta, the nominal bias of the motor-terminal dividers, and the VDD
/// divider that makes that bias. Current in a terminal leg moves the bias
/// node under drive, so a host that reads one terminal alone corrects for
/// it from these legs. The bias measured at boot is `vmotor_bias_counts`
/// in TELEMETRY. `seed_calib_sense` writes each one into its CALIB block.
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
    /// The drop from the supply connector to the rail across the input
    /// diode at rest, in mV, so a host can estimate the supply voltage from
    /// `vbus_raw`.
    pub rail_drop_mv: u16,
    /// CALIB `vmotor_bias_top_ohm`.
    pub vmotor_bias_top_ohm: u16,
    /// CALIB `vmotor_bias_bot_ohm`.
    pub vmotor_bias_bot_ohm: u16,
}

/// The characterization of the board's sense chain, published for hosts.
/// The firmware reads none of it. `terminal_offset_q4` is in ADC counts,
/// Q4. `crest_sample_ticks` and the lags are in PWM timer ticks, and the
/// lags are Q4. A `window_scale_q15` of 0 says the board has none, and then
/// every word is 0 ([`CalibBoard::violation`]).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Characterization {
    /// The drive window's V_on / i over the 100% window's.
    pub window_scale_q15: u16,
    /// The driven tap difference's offset at zero current.
    pub terminal_offset_q4: i16,
    /// The low-side loop a braking winding closes through.
    pub brake_loop_mohm: u16,
    /// When the shunt's crest sample is taken, after the crest of the PWM
    /// counter.
    pub crest_sample_ticks: u16,
    /// The slow-decay burst edges' lags: the shunt's and the tap's on
    /// edges, the off edge, and the shunt's settle.
    pub shunt_on_lag_q4: u16,
    /// CALIB `tap_on_lag_q4`.
    pub tap_on_lag_q4: u16,
    /// CALIB `off_lag_q4`.
    pub off_lag_q4: u16,
    /// CALIB `shunt_settle_q4`.
    pub shunt_settle_q4: u16,
}

/// Band width of `SettleGain`, 8 ticks.
const SETTLE_BAND_SHIFT: u32 = 3;

/// The inverse of the shunt amplifier's step response at the sample
/// instant, by drive width. A drive window shorter than the amplifier's
/// settling time samples the shunt short of its plateau, by a fraction
/// that depends on the width alone. The gain restores it.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct SettleGain {
    /// The drive width, in PWM timer ticks, that the first band starts at.
    /// A narrower window takes the first band.
    pub start_ticks: u16,
    /// The gain of each 8-tick band from `start_ticks`, Q15. A window past
    /// the last band reads at 1.0.
    pub q15: &'static [u16],
}

impl SettleGain {
    /// A gain of 1.0 at every width.
    pub const UNITY: Self = Self {
        start_ticks: 0,
        q15: &[],
    };

    /// Returns the gain for a drive width of `drive_ticks`, Q15.
    pub fn q15_at(&self, drive_ticks: u32) -> u32 {
        let band = drive_ticks.saturating_sub(self.start_ticks as u32) >> SETTLE_BAND_SHIFT;
        self.q15.get(band as usize).map_or(1 << 15, |&g| g as u32)
    }
}

/// The board facts that `seed_calib_board` writes: the bridge's shortest
/// pulse, the protection defaults CONFIG is seeded from, the settle table
/// and the characterization. The firmware never reads them back.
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
    /// The CALIB settle table and characterization block.
    pub characterization: CalibCharacterization,
}

impl CalibBoard {
    /// Makes the block from the board's values.
    ///
    /// # Panics
    ///
    /// With the rule [`Self::violation`] returns. In a `const` this fails
    /// the build.
    pub const fn from_board(
        bridge_min_ticks: u16,
        settle: &SettleGain,
        protection: &ProtectionDefaults,
        ch: &Characterization,
    ) -> Self {
        Self::assert_valid(settle, ch);
        let mut i_settle_q15 = [0u16; SETTLE_WORDS];
        let mut i = 0;
        while i < settle.q15.len() && i < SETTLE_WORDS {
            i_settle_q15[i] = settle.q15[i];
            i += 1;
        }
        Self {
            bridge_min_ticks,
            oc_trip_ma: protection.oc_trip_ma,
            oc_trip_us: protection.oc_trip_us,
            rail_source_mohm: protection.rail_source_mohm,
            characterization: CalibCharacterization {
                i_settle_start_ticks: settle.start_ticks,
                i_settle_q15,
                window_scale_q15: ch.window_scale_q15,
                terminal_offset_q4: ch.terminal_offset_q4,
                brake_loop_mohm: ch.brake_loop_mohm,
                crest_sample_ticks: ch.crest_sample_ticks,
                shunt_on_lag_q4: ch.shunt_on_lag_q4,
                tap_on_lag_q4: ch.tap_on_lag_q4,
                off_lag_q4: ch.off_lag_q4,
                shunt_settle_q4: ch.shunt_settle_q4,
            },
        }
    }

    /// Returns the rule the board's values break as CALIB words, or `None`.
    #[must_use]
    pub const fn violation(settle: &SettleGain, ch: &Characterization) -> Option<&'static str> {
        if settle.q15.len() > SETTLE_WORDS {
            return Some(
                "SettleGain: q15 must hold at most 24 bands, \
                 CALIB's settle words",
            );
        }
        let mut i = 0;
        while i < settle.q15.len() {
            if settle.q15[i] == 0 {
                return Some(
                    "SettleGain: q15 must hold no 0, \
                     which ends the table in CALIB",
                );
            }
            i += 1;
        }
        let rest = ch.terminal_offset_q4 != 0
            || ch.brake_loop_mohm != 0
            || ch.crest_sample_ticks != 0
            || ch.shunt_on_lag_q4 != 0
            || ch.tap_on_lag_q4 != 0
            || ch.off_lag_q4 != 0
            || ch.shunt_settle_q4 != 0;
        if ch.window_scale_q15 == 0 && rest {
            return Some(
                "Characterization: window_scale_q15 0 states no characterization, \
                 so every word must be 0",
            );
        }
        None
    }

    /// Panics with the rule [`Self::violation`] returns. In a `const` this
    /// fails the build.
    pub const fn assert_valid(settle: &SettleGain, ch: &Characterization) {
        if let Some(rule) = Self::violation(settle, ch) {
            panic!("{}", rule);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SETTLE: SettleGain = SettleGain {
        start_ticks: 40,
        q15: &[
            37138, 35303, 34342, 33918, 33643, 33470, 33374, 33259, 33213, 33156, 33103, 33052,
            33020, 32982, 32938, 32900, 32868, 32841, 32824, 32806, 32785,
        ],
    };

    const STAGE_1: Characterization = Characterization {
        window_scale_q15: 32975,
        terminal_offset_q4: 38,
        brake_loop_mohm: 301,
        crest_sample_ticks: 31,
        shunt_on_lag_q4: 704,
        tap_on_lag_q4: 632,
        off_lag_q4: 224,
        shunt_settle_q4: 1152,
    };

    const NONE: Characterization = Characterization {
        window_scale_q15: 0,
        terminal_offset_q4: 0,
        brake_loop_mohm: 0,
        crest_sample_ticks: 0,
        shunt_on_lag_q4: 0,
        tap_on_lag_q4: 0,
        off_lag_q4: 0,
        shunt_settle_q4: 0,
    };

    fn board(settle: &SettleGain, ch: &Characterization) -> Option<&'static str> {
        CalibBoard::violation(settle, ch)
    }

    #[test]
    fn the_dev_board_and_a_board_with_no_stage_1_pass() {
        assert_eq!(board(&SETTLE, &STAGE_1), None);
        assert_eq!(board(&SETTLE, &NONE), None);
        assert_eq!(board(&SettleGain::UNITY, &STAGE_1), None);
        CalibBoard::assert_valid(&SETTLE, &STAGE_1);
    }

    #[test]
    fn the_block_holds_the_boards_words_and_zeros_past_the_settle_table() {
        let b = CalibBoard::from_board(27, &SETTLE, &TEST_PROTECTION, &STAGE_1);
        assert_eq!(b.bridge_min_ticks, 27);
        assert_eq!(
            (b.oc_trip_ma, b.oc_trip_us, b.rail_source_mohm),
            (2200, 400, 800)
        );
        let b = b.characterization;
        assert_eq!(b.i_settle_start_ticks, 40);
        assert_eq!(b.i_settle_q15[..21], *SETTLE.q15);
        assert_eq!(b.i_settle_q15[21..], [0; 3]);
        assert_eq!(
            [
                b.window_scale_q15,
                b.terminal_offset_q4 as u16,
                b.brake_loop_mohm,
                b.crest_sample_ticks,
                b.shunt_on_lag_q4,
                b.tap_on_lag_q4,
                b.off_lag_q4,
                b.shunt_settle_q4,
            ],
            [32975, 38, 301, 31, 704, 632, 224, 1152]
        );
    }

    #[test]
    #[should_panic(expected = "must hold no 0")]
    fn the_block_refuses_values_that_break_a_rule() {
        let zero = SettleGain {
            start_ticks: 40,
            q15: &[37138, 0],
        };
        CalibBoard::from_board(27, &zero, &TEST_PROTECTION, &STAGE_1);
    }

    #[test]
    fn the_settle_gain_reads_by_8_tick_bands_and_at_unity_past_the_table() {
        assert_eq!(SETTLE.q15_at(0), 37138, "under the start: the first band");
        assert_eq!(SETTLE.q15_at(40), 37138);
        assert_eq!(SETTLE.q15_at(47), 37138);
        assert_eq!(SETTLE.q15_at(48), 35303);
        assert_eq!(SETTLE.q15_at(40 + 8 * 20), 32785, "the last band");
        assert_eq!(SETTLE.q15_at(40 + 8 * 21 - 1), 32785);
        assert_eq!(SETTLE.q15_at(40 + 8 * 21), 1 << 15, "past the table");
        assert_eq!(SETTLE.q15_at(u32::MAX), 1 << 15);
        assert_eq!(SettleGain::UNITY.q15_at(0), 1 << 15);
        assert_eq!(SettleGain::UNITY.q15_at(1000), 1 << 15);
    }

    #[test]
    fn a_settle_table_over_calibs_words_or_with_a_zero_is_refused() {
        const LONG: [u16; SETTLE_WORDS + 1] = [32768; SETTLE_WORDS + 1];
        let over = SettleGain {
            start_ticks: 40,
            q15: &LONG,
        };
        assert_eq!(
            board(&over, &STAGE_1),
            Some(
                "SettleGain: q15 must hold at most 24 bands, \
                 CALIB's settle words"
            )
        );
        let full = SettleGain {
            start_ticks: 40,
            q15: &LONG[..SETTLE_WORDS],
        };
        assert_eq!(board(&full, &STAGE_1), None);
        let zero = SettleGain {
            start_ticks: 40,
            q15: &[37138, 0, 34342],
        };
        assert_eq!(
            board(&zero, &STAGE_1),
            Some(
                "SettleGain: q15 must hold no 0, \
                 which ends the table in CALIB"
            )
        );
    }

    #[test]
    fn a_half_stated_characterization_is_refused() {
        let refused = Some(
            "Characterization: window_scale_q15 0 states no characterization, \
             so every word must be 0",
        );
        assert_eq!(
            board(
                &SETTLE,
                &Characterization {
                    window_scale_q15: 0,
                    ..STAGE_1
                }
            ),
            refused
        );
        assert_eq!(
            board(
                &SETTLE,
                &Characterization {
                    terminal_offset_q4: -1,
                    ..NONE
                }
            ),
            refused
        );
    }

    #[test]
    #[should_panic(expected = "Characterization: window_scale_q15 0 states no characterization")]
    fn the_calib_board_check_panics_with_the_rule() {
        let ch = Characterization {
            shunt_settle_q4: 1,
            ..NONE
        };
        CalibBoard::assert_valid(&SETTLE, &ch);
    }

    const fn shunt(shunt_r_mohm: u16, gain_milli: u16, vdd_mv: u16) -> ShuntChain {
        ShuntChain {
            shunt_r_mohm,
            gain_milli,
            vdd_mv,
        }
    }

    const fn tap(top_ohm: u32, bot_ohm: u32, vdd_mv: u16) -> DividerTap {
        DividerTap {
            top_ohm,
            bot_ohm,
            vdd_mv,
        }
    }

    /// A chain of 60 mOhm, a gain of 14.884, 3300 mV and 6.4 k / 1.6 k taps.
    const DEV_SHUNT: ShuntChain = shunt(60, 14_884, 3300);
    const DEV_TAP: DividerTap = tap(6_400, 1_600, 3300);

    /// A chain of 33 mOhm, a gain of 15, 3300 mV and 20 k / 10 k taps.
    const CHAIN_33: (ShuntChain, DividerTap) = (shunt(33, 15_000, 3300), tap(20_000, 10_000, 3300));

    #[test]
    fn a_33_mohm_chain_gives_its_count_seeds() {
        let d = ProtectionSeed::from_chain(&TEST_PROTECTION, &CHAIN_33.0, &CHAIN_33.1);
        assert_eq!(d.yield_current_counts, 154);
        assert_eq!(d.stall_release_counts, 55);
        assert_eq!(d.oc_trip_counts, 1352);
    }

    #[test]
    fn the_seed_reads_the_same_chains_from_calib_sense() {
        let sense = CalibSense {
            shunt_r_mohm: 60,
            shunt_gain_milli: 14_884,
            vmotor_div_top_ohm: 6_400,
            vmotor_div_bot_ohm: 1_600,
            vdd_mv: 3300,
            tick_hz: 20_000,
            i_window_min_ticks: 0,
            v_window_min_ticks: 0,
        };
        assert_eq!(
            ProtectionSeed::from_sense(&TEST_PROTECTION, &sense),
            ProtectionSeed::from_chain(&TEST_PROTECTION, &DEV_SHUNT, &DEV_TAP)
        );
    }

    fn dev(p: ProtectionDefaults) -> Option<&'static str> {
        p.violation(&DEV_SHUNT, &DEV_TAP)
    }

    fn with(f: fn(&mut ProtectionDefaults)) -> ProtectionDefaults {
        let mut p = TEST_PROTECTION;
        f(&mut p);
        p
    }

    #[test]
    fn the_test_defaults_pass_every_rule() {
        assert_eq!(dev(TEST_PROTECTION), None);
        TEST_PROTECTION.assert_valid(&DEV_SHUNT, &DEV_TAP);
    }

    const UNFOLDS: Option<&str> = Some(
        "ProtectionDefaults: stall_release_ma must read under yield_current_ma, \
         or a held press unfolds",
    );

    #[test]
    fn a_release_at_or_over_the_yield_current_is_refused() {
        assert_eq!(dev(with(|p| p.stall_release_ma = 250)), UNFOLDS);
        assert_eq!(dev(with(|p| p.stall_release_ma = 400)), UNFOLDS);
        assert_eq!(dev(with(|p| p.stall_release_ma = 249)), None);
        // Under in mA, equal in counts on a 33 mOhm chain (61 and 61).
        let p = ProtectionDefaults {
            yield_current_ma: 100,
            stall_release_ma: 99,
            ..TEST_PROTECTION
        };
        assert_eq!(p.violation(&CHAIN_33.0, &CHAIN_33.1), UNFOLDS);
    }

    #[test]
    fn a_release_at_or_over_the_trip_is_refused_while_the_yield_current_is_the_cap() {
        let refused = Some(
            "ProtectionDefaults: stall_release_ma must read under oc_trip_ma \
             while yield_current_ma is 0, or a held press unfolds",
        );
        let at_cap = |release| ProtectionDefaults {
            yield_current_ma: 0,
            stall_release_ma: release,
            ..TEST_PROTECTION
        };
        assert_eq!(dev(at_cap(2200)), refused);
        assert_eq!(dev(at_cap(2199)), None);
        assert_eq!(dev(at_cap(90)), None);
    }

    #[test]
    fn a_yield_current_at_or_over_the_trip_is_refused() {
        let refused = Some(
            "ProtectionDefaults: yield_current_ma must read under oc_trip_ma, \
             or the trip latches before the press",
        );
        assert_eq!(dev(with(|p| p.yield_current_ma = 2200)), refused);
        assert_eq!(dev(with(|p| p.yield_current_ma = 3000)), refused);
        assert_eq!(dev(with(|p| p.yield_current_ma = 2199)), None);
    }

    #[test]
    fn a_trip_over_the_adc_full_scale_is_refused() {
        let refused = Some(
            "ProtectionDefaults: oc_trip_ma must read under the ADC's full scale \
             through the sense chain, or the trip never fires",
        );
        // 3694 mA is 4095 counts on the dev chain, 3695 is 4096.
        assert_eq!(dev(with(|p| p.oc_trip_ma = 3694)), None);
        assert_eq!(dev(with(|p| p.oc_trip_ma = 3695)), refused);
        assert_eq!(dev(with(|p| p.oc_trip_ma = u16::MAX)), refused);
    }

    #[test]
    fn a_trip_window_past_the_tick_field_is_refused() {
        let refused =
            Some("ProtectionDefaults: oc_trip_us must round to at most 255 control ticks");
        // 12774 us rounds to 255 ticks at 20 kHz, 12775 to 256.
        assert_eq!(dev(with(|p| p.oc_trip_us = 12_774)), None);
        assert_eq!(dev(with(|p| p.oc_trip_us = 12_775)), refused);
        assert_eq!(dev(with(|p| p.oc_trip_us = u16::MAX)), refused);
    }

    #[test]
    fn a_zero_in_the_sense_chain_is_refused() {
        let p = TEST_PROTECTION;
        assert_eq!(
            p.violation(&shunt(0, 14_884, 3300), &DEV_TAP),
            Some("ProtectionDefaults: shunt.shunt_r_mohm must be nonzero")
        );
        assert_eq!(
            p.violation(&shunt(60, 0, 3300), &DEV_TAP),
            Some("ProtectionDefaults: shunt.gain_milli must be nonzero")
        );
        assert_eq!(
            p.violation(&shunt(60, 14_884, 0), &DEV_TAP),
            Some("ProtectionDefaults: shunt.vdd_mv must be nonzero")
        );
        assert_eq!(
            p.violation(&DEV_SHUNT, &tap(6_400, 0, 3300)),
            Some("ProtectionDefaults: terminal.bot_ohm must be nonzero")
        );
        assert_eq!(
            p.violation(&DEV_SHUNT, &tap(6_400, 1_600, 0)),
            Some("ProtectionDefaults: terminal.vdd_mv must be nonzero")
        );
    }

    #[test]
    #[should_panic(expected = "ProtectionDefaults: yield_current_ma must read under oc_trip_ma")]
    fn the_protection_check_panics_with_the_rule() {
        with(|p| p.yield_current_ma = 2200).assert_valid(&DEV_SHUNT, &DEV_TAP);
    }

    #[test]
    fn a_rail_floor_the_rail_tap_cannot_read_over_is_refused() {
        let dev = |mv| rail_floor_violation(mv, &DEV_TAP);
        assert_eq!(dev(3500), None);
        // 16493 mV is 4094 counts at the rail tap, 16494 is the top code.
        assert_eq!(dev(16_493), None);
        let top =
            Some("rail_floor_violation: rail_floor_mv must read under the rail tap's full scale");
        assert_eq!(dev(16_494), top);
        assert_eq!(dev(u16::MAX), top);
        assert_eq!(
            dev(0),
            Some("rail_floor_violation: rail_floor_mv must be nonzero")
        );
        assert_eq!(
            rail_floor_violation(3500, &tap(6_400, 0, 3300)),
            Some("rail_floor_violation: rail.bot_ohm must be nonzero")
        );
        assert_eq!(
            rail_floor_violation(3500, &tap(6_400, 1_600, 0)),
            Some("rail_floor_violation: rail.vdd_mv must be nonzero")
        );
        assert_rail_floor(3500, &DEV_TAP);
    }
}
