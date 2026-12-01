//! The CALIB region: what identification learned about the motor and the
//! sensors, and the board's facts.

use control_table::{Block, Section};

use crate::table::config::ProtectionDefaults;

/// The position sensor's mechanical stops in raw ADC counts. They are the
/// ends of the angle map ([`CalibKinematics`]) and the range a position
/// table is checked against.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct CalibPot {
    pub raw_min: u16,
    pub raw_max: u16,
}

/// The sense-chain values a host converts raw counts with, as the board
/// states them. Divider legs are in ohms and the amplifier gain is times
/// 1000. `vdd_mv` is the board's VDD at the chip pin, which is also the
/// ADC's reference. `tick_hz` is the control tick rate, and the window
/// floors are in PWM timer ticks. `seed_calib_sense` writes each one into
/// its CALIB block.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct CalibSense {
    pub shunt_r_mohm: u16,
    pub shunt_gain_milli: u16,
    pub vmotor_div_top_ohm: u16,
    pub vmotor_div_bot_ohm: u16,
    pub vdd_mv: u16,
    pub tick_hz: u16,
    pub i_window_min_ticks: u16,
    pub v_window_min_ticks: u16,
}

/// What identification learned about the motor, in the form the firmware
/// uses.
///
/// - `r_q12` is the winding's resistance at 25.00 C, in vcounts per ccount,
///   Q4.12. 0 is never measured. A host converts its measurement to
///   25.00 C along copper's slope, with the board NTC's reading.
/// - `ke_vpc_q412` is Ke in vcounts per count per second, Q4.12, and
///   `recip_ke_q610` is its reciprocal in counts per second per vcount,
///   Q6.10. A host writes both, because the servo's chip has no divide
///   instruction. A small hobby servo is near 0.28 vcounts per count per
///   second, stored as about 1150.
/// - `b_i_q313` is the observer's current gain, Ts / J included, Q3.13.
/// - `fric_fc_counts` is the Coulomb friction in ccounts and
///   `fric_fv_q016` the viscous friction, Q0.16. The firmware uses them as
///   the drag in its observer and as the velocity loop's feedforward. The
///   Coulomb level is also the load past which the position hold keeps its
///   current.
/// - `r_brush_q12` is the resistance of the spinning brushes to a change
///   in current, beyond the winding's. It is in the units of `r_q12`, at
///   most `r_q12`, and not raised with temperature. `brush_cps` is the
///   speed it was identified at, where its weight is full. A size of 0, or
///   a speed too low for the firmware to use, turns the term off.
/// - `g_window_q016` is the motor's loss conductance across its
///   inductance, in ccounts per vcount, Q0.16. 0 turns the term off, and
///   so does an `r_q12` of 0 or a product `g_window_q016 x r_q12` over
///   2^25.
/// - `ke_uvs_per_rad`, Ke in microvolt seconds per radian, and
///   `fric_breakaway_counts`, the breakaway friction in ccounts, are
///   identification's record. The firmware never reads them.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct CalibMotor {
    pub r_q12: u16,
    pub ke_uvs_per_rad: u16,
    pub ke_vpc_q412: u16,
    pub recip_ke_q610: u16,
    pub b_i_q313: u16,
    pub fric_fc_counts: u16,
    pub fric_fv_q016: u16,
    pub fric_breakaway_counts: u16,
    #[ct_field(le = &addr::motor::R_Q12)]
    pub r_brush_q12: u16,
    pub brush_cps: u16,
    pub g_window_q016: u16,
    /// Reserved, so that the next block starts on a 4-byte boundary.
    #[ct_field(skip)]
    pub _rsvd_align: u16,
}

/// The scale between counts and angle, and the gearing. It is for hosts,
/// and the firmware never reads it. The two angles are in hundredths of a
/// degree at the stops `raw_min` and `raw_max`, which are also the
/// physical limits in CONFIG. 0 is the servo's center, so `angle_min_cdeg`
/// is not 0. `gear_ratio_centi` is motor turns per output turn, times 100.
/// All 0 is unset.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct CalibKinematics {
    pub angle_min_cdeg: i16,
    pub angle_max_cdeg: i16,
    pub gear_ratio_centi: u16,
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
    pub vbus_div_top_ohm: u16,
    pub vbus_div_bot_ohm: u16,
    pub ntc_pullup_ohm: u16,
    pub ntc_r25_ohm: u16,
    pub ntc_beta: u16,
    pub vmotor_bias_nom_counts: u16,
    /// The drop from the supply connector to the rail across the input
    /// diode at rest, in mV, so a host can estimate the supply voltage from
    /// `vbus_raw`.
    pub rail_drop_mv: u16,
    pub vmotor_bias_top_ohm: u16,
    pub vmotor_bias_bot_ohm: u16,
}

/// The constants of the winding estimate, written by a host for each servo
/// and board.
///
/// `th_rise_q016` is the rotor node's rise over the board NTC per count
/// squared of its heat, and `th_rise2_q016` is the body node's. Both are in
/// hundredths of a degree, Q0.16. Each is a thermal resistance times the
/// winding's resistance, in the board's ccounts. With the NTC on the motor
/// can the body gain is 0.
///
/// The other four are the board NTC's curve from counts to hundredths of a
/// degree, a quadratic about a reference point. A host derives it from the
/// NTC values in CALIB. With no curve there is no estimate, and
/// `t_winding_cc` reads `i16::MIN`, which is under every cutoff. A curve
/// with both gains at 0 reads the NTC alone.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct CalibThermal {
    pub th_rise_q016: u16,
    pub th_rise2_q016: u16,
    pub ntc_raw_ref: u16,
    pub ntc_t_ref_cc: i16,
    pub ntc_k1_q88: i16,
    pub ntc_k2_q24: u16,
}

/// The gear train's material, written by calibration for hosts to pick
/// limits from. The firmware never reads it. 0 is unknown, the state of a
/// servo that was never calibrated. 1 is plastic and 2 is metal.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct CalibGear {
    pub gear_class: u8,
}

/// The ADC's wide codes, written by calibration. Slot `k` belongs to the
/// code `(k << 8) | 0xff` on any channel. It holds half the span the
/// converter skips after that code, in Q4 counts. 0 is no wide code there.
/// See the [`adc`](crate::adc) module.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct CalibAdc {
    pub adc_wide_mid_q4: [u8; crate::adc::ADC_WIDE_SLOTS],
}

/// Where the board's NTC sits, the code of CALIB `ntc_site`. A register
/// value of 0 is no site.
#[repr(u8)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum NtcSite {
    /// In room air beside the bridge.
    Air = 1,
    /// On the motor can.
    Can = 2,
}

/// [`NtcSite`] as its code.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct CalibNtcSite {
    #[ct_field(access = ro)]
    pub ntc_site: u8,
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
    /// Where the shunt's crest sample sits in the drive window.
    pub crest_sample_ticks: u16,
    /// The slow-decay burst edges' lags: the shunt's and the tap's on
    /// edges, the off edge, and the shunt's settle.
    pub shunt_on_lag_q4: u16,
    pub tap_on_lag_q4: u16,
    pub off_lag_q4: u16,
    pub shunt_settle_q4: u16,
}

/// The settle table's words in CALIB.
pub const SETTLE_WORDS: usize = 24;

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

/// The board's NTC: its pull-up, R25 and beta.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct CalibNtc {
    #[ct_field(access = ro)]
    pub ntc_pullup_ohm: u16,
    #[ct_field(access = ro)]
    pub ntc_r25_ohm: u16,
    #[ct_field(access = ro)]
    pub ntc_beta: u16,
}

/// The board's supply: VDD at the chip pin, the input drop at rest, and the
/// source a stall may sag the rail through.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct CalibSupply {
    #[ct_field(access = ro)]
    pub vdd_mv: u16,
    /// The drop from the supply connector to the rail across the input
    /// diode at rest, in mV, so a host can estimate the supply voltage from
    /// `vbus_raw`.
    #[ct_field(access = ro)]
    pub rail_drop_mv: u16,
    #[ct_field(access = ro)]
    pub rail_source_mohm: u16,
}

/// The board's current sense: the shunt, the amplifier gain times 1000, and
/// the overcurrent trip CONFIG is seeded from.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct CalibCurrentSense {
    #[ct_field(access = ro)]
    pub shunt_r_mohm: u16,
    #[ct_field(access = ro)]
    pub shunt_gain_milli: u16,
    #[ct_field(access = ro)]
    pub oc_trip_ma: u16,
    #[ct_field(access = ro)]
    pub oc_trip_us: u16,
}

/// The board's voltage sense: the rail and terminal divider legs, the VDD
/// divider that biases the terminals, and the bias it makes nominally. The
/// bias measured at boot is `vmotor_bias_counts` in TELEMETRY.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct CalibVoltageSense {
    #[ct_field(access = ro)]
    pub vbus_div_top_ohm: u16,
    #[ct_field(access = ro)]
    pub vbus_div_bot_ohm: u16,
    #[ct_field(access = ro)]
    pub vmotor_div_top_ohm: u16,
    #[ct_field(access = ro)]
    pub vmotor_div_bot_ohm: u16,
    #[ct_field(access = ro)]
    pub vmotor_bias_top_ohm: u16,
    #[ct_field(access = ro)]
    pub vmotor_bias_bot_ohm: u16,
    #[ct_field(access = ro)]
    pub vmotor_bias_nom_counts: u16,
}

/// The board's timing: the control tick rate, the PWM period in timer
/// ticks, the bridge's shortest pulse and the window floors in timer
/// ticks. The period is the full scale of `duty_ticks` and of the window
/// floors.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct CalibTiming {
    #[ct_field(access = ro)]
    pub tick_hz: u16,
    #[ct_field(access = ro)]
    pub pwm_period_ticks: u16,
    #[ct_field(access = ro)]
    pub bridge_min_ticks: u16,
    #[ct_field(access = ro)]
    pub i_window_min_ticks: u16,
    #[ct_field(access = ro)]
    pub v_window_min_ticks: u16,
}

/// The board's settle table, 0 past its last band, and its
/// characterization. Both are published for hosts, and the firmware reads
/// none of it.
#[repr(C)]
#[derive(Copy, Clone, Debug, PartialEq, Eq, Block)]
pub struct CalibCharacterization {
    #[ct_field(access = ro)]
    pub i_settle_start_ticks: u16,
    #[ct_field(access = ro)]
    pub i_settle_q15: [u16; SETTLE_WORDS],
    #[ct_field(access = ro)]
    pub window_scale_q15: u16,
    #[ct_field(access = ro)]
    pub terminal_offset_q4: i16,
    #[ct_field(access = ro)]
    pub brake_loop_mohm: u16,
    #[ct_field(access = ro)]
    pub crest_sample_ticks: u16,
    #[ct_field(access = ro)]
    pub shunt_on_lag_q4: u16,
    #[ct_field(access = ro)]
    pub tap_on_lag_q4: u16,
    #[ct_field(access = ro)]
    pub off_lag_q4: u16,
    #[ct_field(access = ro)]
    pub shunt_settle_q4: u16,
}

/// The board facts that `seed_calib_board` writes: the bridge's shortest
/// pulse, the protection defaults CONFIG is seeded from, the settle table
/// and the characterization. The firmware never reads them back.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct CalibBoard {
    pub bridge_min_ticks: u16,
    pub oc_trip_ma: u16,
    pub oc_trip_us: u16,
    pub rail_source_mohm: u16,
    pub characterization: CalibCharacterization,
}

impl CalibBoard {
    /// Makes the block from the board's values. It keeps the first
    /// [`SETTLE_WORDS`] settle bands and the low 16 bits of
    /// `rail_source_mohm`, so the caller checks the values with
    /// [`Self::violation`] first.
    pub const fn from_board(
        bridge_min_ticks: u16,
        settle: &SettleGain,
        protection: &ProtectionDefaults,
        ch: &Characterization,
    ) -> Self {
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
            rail_source_mohm: protection.rail_source_mohm as u16,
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
    pub const fn violation(
        settle: &SettleGain,
        protection: &ProtectionDefaults,
        ch: &Characterization,
    ) -> Option<&'static str> {
        if settle.q15.len() > SETTLE_WORDS {
            return Some(
                "Calibration: calibration.i_settle_gain.q15 must hold at most 24 bands, \
                 CALIB's settle words",
            );
        }
        let mut i = 0;
        while i < settle.q15.len() {
            if settle.q15[i] == 0 {
                return Some(
                    "Calibration: calibration.i_settle_gain.q15 must hold no 0, \
                     which ends the table in CALIB",
                );
            }
            i += 1;
        }
        if protection.rail_source_mohm > u16::MAX as u32 {
            return Some("ProtectionDefaults: rail_source_mohm must fit CALIB's u16 word");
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
    pub const fn assert_valid(
        settle: &SettleGain,
        protection: &ProtectionDefaults,
        ch: &Characterization,
    ) {
        if let Some(rule) = Self::violation(settle, protection, ch) {
            panic!("{}", rule);
        }
    }
}

/// The CALIB region. A write to the calibration is always allowed and
/// changes the live table only, until MGMT SAVE stores it (protocol
/// sec 8.4).
#[repr(C)]
#[derive(Section)]
#[ct_section(
    base = crate::table::CALIB_BASE_ADDR,
    size = crate::table::CALIB_REGION_SIZE,
)]
pub struct CalibRegs {
    pub motor: CalibMotor,
    pub thermal: CalibThermal,
    pub pot: CalibPot,
    pub kinematics: CalibKinematics,
    pub gear: CalibGear,
    pub adc: CalibAdc,
    pub ntc_site: CalibNtcSite,
    pub ntc: CalibNtc,
    pub supply: CalibSupply,
    pub current_sense: CalibCurrentSense,
    pub voltage_sense: CalibVoltageSense,
    pub timing: CalibTiming,
    pub characterization: CalibCharacterization,
    #[ct_section(skip)]
    pub _rsvd_tail: [u8; 82],
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::table::config::TEST_PROTECTION;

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

    fn dev(settle: &SettleGain, ch: &Characterization) -> Option<&'static str> {
        CalibBoard::violation(settle, &TEST_PROTECTION, ch)
    }

    #[test]
    fn the_dev_board_and_a_board_with_no_stage_1_pass() {
        assert_eq!(dev(&SETTLE, &STAGE_1), None);
        assert_eq!(dev(&SETTLE, &NONE), None);
        assert_eq!(dev(&SettleGain::UNITY, &STAGE_1), None);
        CalibBoard::assert_valid(&SETTLE, &TEST_PROTECTION, &STAGE_1);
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
            dev(&over, &STAGE_1),
            Some(
                "Calibration: calibration.i_settle_gain.q15 must hold at most 24 bands, \
                 CALIB's settle words"
            )
        );
        let full = SettleGain {
            start_ticks: 40,
            q15: &LONG[..SETTLE_WORDS],
        };
        assert_eq!(dev(&full, &STAGE_1), None);
        let zero = SettleGain {
            start_ticks: 40,
            q15: &[37138, 0, 34342],
        };
        assert_eq!(
            dev(&zero, &STAGE_1),
            Some(
                "Calibration: calibration.i_settle_gain.q15 must hold no 0, \
                 which ends the table in CALIB"
            )
        );
    }

    #[test]
    fn a_source_resistance_over_the_word_is_refused() {
        let p = |mohm| ProtectionDefaults {
            rail_source_mohm: mohm,
            ..TEST_PROTECTION
        };
        assert_eq!(CalibBoard::violation(&SETTLE, &p(65_535), &STAGE_1), None);
        assert_eq!(
            CalibBoard::violation(&SETTLE, &p(65_536), &STAGE_1),
            Some("ProtectionDefaults: rail_source_mohm must fit CALIB's u16 word")
        );
    }

    #[test]
    fn a_half_stated_characterization_is_refused() {
        let refused = Some(
            "Characterization: window_scale_q15 0 states no characterization, \
             so every word must be 0",
        );
        assert_eq!(
            dev(
                &SETTLE,
                &Characterization {
                    window_scale_q15: 0,
                    ..STAGE_1
                }
            ),
            refused
        );
        assert_eq!(
            dev(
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
    fn assert_valid_panics_with_the_rule() {
        let ch = Characterization {
            shunt_settle_q4: 1,
            ..NONE
        };
        CalibBoard::assert_valid(&SETTLE, &TEST_PROTECTION, &ch);
    }
}
