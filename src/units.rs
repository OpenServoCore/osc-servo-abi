//! Conversions from physical units into the table's counts and ticks.
//!
//! The table holds raw ADC counts and control ticks, as "Units and names"
//! in the [`table`](crate::table) module states. These functions convert
//! milliamps, millivolts and times into them through a board's sense chain.
//! Each is a `const fn`, because the servo's chip has no divide
//! instruction, so a board's values are converted at build time.
//!
//! The module also states the copper slope and the temperature CALIB
//! `r_q12` is stated at, and how the heat nodes' time constants are stored
//! and run.

const ADC_COUNTS_PER_VDD: u64 = 4096;

/// Copper's resistance rise per hundredth of a degree, 0.00393 per degree,
/// Q26. CALIB `r_q12` is stated on this slope,
/// `r(T) = r_q12 x (1 + alpha x (T - 25.00 C))`, and the firmware raises it
/// along the same slope for `r_hat_q12`. A host converts a measured
/// resistance to [`R_REF_CC`] with it.
pub const COPPER_ALPHA_Q26: u32 = 2637;

/// The temperature CALIB `r_q12` is stated at, 25.00 C, in hundredths of a
/// degree.
pub const R_REF_CC: i32 = 2500;

/// Returns `ms` milliseconds in control ticks at
/// [`TICK_HZ`](crate::TICK_HZ). It saturates at `u32::MAX`.
pub const fn ms_ticks(ms: u32) -> u32 {
    ms.saturating_mul(crate::TICK_HZ / 1000)
}

const _: () = assert!(crate::TICK_HZ.is_multiple_of(1000));

/// Returns `us` microseconds in control ticks at
/// [`TICK_HZ`](crate::TICK_HZ), rounded.
pub const fn us_ticks(us: u16) -> u32 {
    ((us as u64 * crate::TICK_HZ as u64 + 500_000) / 1_000_000) as u32
}

/// Returns `us` microseconds in control ticks, rounded. It saturates at
/// 255.
pub const fn us_ticks_u8(us: u16) -> u8 {
    let ticks = us_ticks(us);
    if ticks > u8::MAX as u32 {
        u8::MAX
    } else {
        ticks as u8
    }
}

/// The step of the winding estimate's two heat nodes, in milliseconds. The
/// firmware updates them once every 32 medium periods.
pub const HEAT_PERIOD_MS: u32 = 16;

/// The longest leak a heat node runs, as a power of two of heat periods.
pub const HEAT_TAU_SHIFT_MAX: u32 = 15;

/// The longest time constant a heat node runs, in milliseconds. It is
/// 2^15 heat periods, 524.288 s. A stored time constant over it runs at
/// this.
pub const HEAT_TAU_MAX_MS: u32 = HEAT_PERIOD_MS << HEAT_TAU_SHIFT_MAX;

/// Returns the stored time constant of a heat node, the value of
/// `thermal_tau_s` or `thermal_tau2_s`, for `ms` milliseconds. The field
/// holds whole seconds, so `ms` is rounded to the nearest second. It
/// saturates at `u16::MAX`.
pub const fn heat_tau_s(ms: u32) -> u16 {
    let s = (ms as u64 + 500) / 1000;
    if s > u16::MAX as u64 {
        u16::MAX
    } else {
        s as u16
    }
}

/// Returns the leak shift the firmware runs a heat node at for the stored
/// time constant `tau_s`. The node's leak is 2^shift heat periods, the
/// power of two nearest to `tau_s`, so the time constant it runs is within
/// an octave of `tau_s`. It is 0, one period, for anything under two
/// periods, and at most [`HEAT_TAU_SHIFT_MAX`].
pub const fn heat_tau_shift(tau_s: u16) -> u8 {
    let periods = tau_s as u32 * 1000 / HEAT_PERIOD_MS;
    if periods < 2 {
        return 0;
    }
    let mut k = periods.ilog2();
    if periods - (1 << k) > (1 << k) >> 1 {
        k += 1;
    }
    if k > HEAT_TAU_SHIFT_MAX {
        HEAT_TAU_SHIFT_MAX as u8
    } else {
        k as u8
    }
}

/// Returns the time constant, in milliseconds, that the firmware runs a heat
/// node at for the stored time constant `tau_s`. It is
/// [`HEAT_PERIOD_MS`] times 2 to the power [`heat_tau_shift`], at most
/// [`HEAT_TAU_MAX_MS`].
pub const fn heat_tau_ms(tau_s: u16) -> u32 {
    HEAT_PERIOD_MS << heat_tau_shift(tau_s)
}

/// A current sense chain: a shunt, an amplifier and the 12-bit ADC, whose
/// reference is VDD.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ShuntChain {
    /// The shunt's resistance in milliohms.
    pub shunt_r_mohm: u16,
    /// The amplifier's gain times 1000.
    pub gain_milli: u16,
    /// VDD at the chip pin, the ADC's reference, in millivolts.
    pub vdd_mv: u16,
}

/// A resistor divider into the 12-bit ADC, whose reference is VDD.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct DividerTap {
    /// The leg from the measured voltage to the tap, in ohms.
    pub top_ohm: u32,
    /// The leg from the tap to ground, in ohms.
    pub bot_ohm: u32,
    /// VDD at the chip pin, the ADC's reference, in millivolts.
    pub vdd_mv: u16,
}

/// Returns `ma` milliamps in ADC counts through `shunt`, rounded. It
/// saturates at `u16::MAX`.
///
/// counts = mA x gain x R_shunt x 4096 / VDD. The sense chain puts
/// gain x R_shunt volts per amp onto a 12-bit ADC whose reference is VDD.
/// A 60 mOhm shunt with a gain of 14.884 at 3300 mV gives 1108.5 counts
/// per amp, so 500 mA is 554.
///
/// # Panics
///
/// When `shunt.vdd_mv` is 0.
pub const fn current_counts(ma: u16, shunt: &ShuntChain) -> u16 {
    let num = ma as u64 * shunt.gain_milli as u64 * shunt.shunt_r_mohm as u64 * ADC_COUNTS_PER_VDD;
    let den = shunt.vdd_mv as u64 * 1_000_000;
    let counts = (num + den / 2) / den;
    if counts > u16::MAX as u64 {
        u16::MAX
    } else {
        counts as u16
    }
}

/// Returns the rail fold's slope for a source of `z_mohm`, in ccounts per
/// vcount, Q8. It saturates at `u16::MAX`, and a source of 0 gives 0.
///
/// The slope is the shunt chain's counts per amp, over the terminal tap's
/// vcounts per volt, over the source resistance. 1108.5 counts per amp and
/// 248.3 vcounts per volt give 1430 at 800 mOhm.
///
/// # Panics
///
/// When `shunt.vdd_mv` or `terminal.vdd_mv` is 0, or both legs of
/// `terminal` are 0.
pub const fn rail_fold_q8(z_mohm: u16, shunt: &ShuntChain, terminal: &DividerTap) -> u16 {
    let counts_per_amp = current_counts(1000, shunt) as u64;
    let vcounts_per_volt = vmotor_counts(1000, terminal) as u64;
    let den = vcounts_per_volt * z_mohm as u64;
    if den == 0 {
        return 0;
    }
    let num = counts_per_amp * 1000 * 256;
    let slope = (num + den / 2) / den;
    if slope > u16::MAX as u64 {
        u16::MAX
    } else {
        slope as u16
    }
}

/// Returns `mv` millivolts in vcounts through `tap`, rounded. That is a
/// voltage as a divider tap reads it, the unit of `vbus_counts`. It
/// saturates at `u16::MAX`.
///
/// vcounts = mV x 4096 x bot / ((top + bot) x VDD). 3200 mV through a
/// 6.4 k / 1.6 k divider at 3300 mV is 794.
///
/// # Panics
///
/// When `tap.vdd_mv` is 0, or both legs are 0.
pub const fn vmotor_counts(mv: u16, tap: &DividerTap) -> u16 {
    let num = mv as u64 * ADC_COUNTS_PER_VDD * tap.bot_ohm as u64;
    let den = (tap.top_ohm as u64 + tap.bot_ohm as u64) * tap.vdd_mv as u64;
    let counts = (num + den / 2) / den;
    if counts > u16::MAX as u64 {
        u16::MAX
    } else {
        counts as u16
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 60 mOhm shunt at a gain of 14.884 and 3300 mV.
    const SHUNT: ShuntChain = ShuntChain {
        shunt_r_mohm: 60,
        gain_milli: 14_884,
        vdd_mv: 3300,
    };

    const fn tap(top_ohm: u32, bot_ohm: u32, vdd_mv: u16) -> DividerTap {
        DividerTap {
            top_ohm,
            bot_ohm,
            vdd_mv,
        }
    }

    /// A 6.4 k / 1.6 k divider at 3300 mV.
    const TERMINAL: DividerTap = tap(6_400, 1_600, 3300);

    #[test]
    fn burst_cap_in_vcounts_follows_the_terminal_divider() {
        assert_eq!(vmotor_counts(3200, &TERMINAL), 794);
        assert_eq!(vmotor_counts(0, &TERMINAL), 0);
        assert_eq!(vmotor_counts(u16::MAX, &tap(0, 1, 1)), u16::MAX);
    }

    #[test]
    fn rail_fold_slope_follows_both_chains() {
        assert_eq!(rail_fold_q8(800, &SHUNT, &TERMINAL), 1430);
        // 500 mA x 0.8 ohm: 554 counts, 99 vcounts (400 mV) over the floor
        assert_eq!((554u32 << 8) / 1430, 99);
        assert_eq!(rail_fold_q8(0, &SHUNT, &TERMINAL), 0);
        assert_eq!(rail_fold_q8(1, &SHUNT, &TERMINAL), u16::MAX);
    }

    #[test]
    fn rail_floor_in_vcounts_follows_the_terminal_divider() {
        assert_eq!(vmotor_counts(3500, &TERMINAL), 869);
        assert_eq!(vmotor_counts(3500, &tap(20_000, 10_000, 3300)), 1448);
    }

    #[test]
    fn bias_nominal_is_vdd_through_the_bias_divider_at_any_vdd() {
        assert_eq!(vmotor_counts(3300, &tap(430, 100, 3300)), 773);
        assert_eq!(vmotor_counts(3280, &tap(430, 100, 3280)), 773);
    }

    /// The slope is copper's 0.00393 per degree, rounded to Q26 per
    /// hundredth of a degree.
    #[test]
    fn copper_slope_is_the_handbook_value_in_q26() {
        // 393e-5 per degree is 393e-7 per hundredth.
        let q26 = ((393u64 << 26) + 5_000_000) / 10_000_000;
        assert_eq!(q26, COPPER_ALPHA_Q26 as u64);
        assert_eq!(R_REF_CC, 25_00);
    }

    /// 32 medium periods of 10 ticks at 20 kHz.
    #[test]
    fn the_heat_period_is_32_medium_periods() {
        let ticks = 32 * crate::MEDIUM_PERIOD_TICKS as u32;
        assert_eq!(HEAT_PERIOD_MS * crate::TICK_HZ, ticks * 1000);
        assert_eq!(HEAT_TAU_MAX_MS, 524_288);
    }

    #[test]
    fn a_heat_node_runs_the_nearest_octave_of_its_time_constant() {
        assert_eq!(heat_tau_shift(0), 0);
        // 1 s is 62 periods, nearer 64 than 32
        assert_eq!(heat_tau_shift(1), 6);
        assert_eq!(heat_tau_ms(1), 1024);
        // 4 s is 250 periods, nearer 256 than 128
        assert_eq!(heat_tau_shift(4), 8);
        assert_eq!(heat_tau_shift(66), 12);
        // 115 s is 7187 periods, nearer 8192 than 4096
        assert_eq!(heat_tau_shift(115), 13);
        assert_eq!(heat_tau_shift(262), 14);
        // 394 s is 24625 periods, past 16384 + 8192
        assert_eq!(heat_tau_shift(393), 14);
        assert_eq!(heat_tau_shift(394), 15);
        assert_eq!(heat_tau_shift(u16::MAX), HEAT_TAU_SHIFT_MAX as u8);
        assert_eq!(heat_tau_ms(u16::MAX), HEAT_TAU_MAX_MS);
    }

    /// The shift never falls as the time constant grows, so a longer
    /// stored time constant never runs a shorter leak.
    #[test]
    fn the_heat_leak_never_shortens_as_the_time_constant_grows() {
        let mut last = 0;
        for tau_s in 0..=u16::MAX {
            let k = heat_tau_shift(tau_s);
            assert!(k >= last, "{tau_s}");
            last = k;
        }
    }

    #[test]
    fn a_heat_time_constant_is_stored_in_whole_seconds() {
        assert_eq!(heat_tau_s(0), 0);
        assert_eq!(heat_tau_s(499), 0);
        assert_eq!(heat_tau_s(500), 1);
        assert_eq!(heat_tau_s(128_920), 129);
        assert_eq!(heat_tau_s(65_535_499), u16::MAX);
        assert_eq!(heat_tau_s(u32::MAX), u16::MAX);
    }

    #[test]
    fn trip_window_rounds_to_ticks_and_saturates() {
        // 12774 us rounds to 255 ticks at 20 kHz, 12775 to 256.
        assert_eq!(us_ticks(12_774), 255);
        assert_eq!(us_ticks(12_775), 256);
        assert_eq!(us_ticks(u16::MAX), 1311);
        assert_eq!(us_ticks_u8(12_775), u8::MAX);
        assert_eq!(us_ticks_u8(400), 8);
        assert_eq!(us_ticks_u8(0), 0);
        assert_eq!(us_ticks_u8(74), 1);
        assert_eq!(us_ticks_u8(u16::MAX), u8::MAX);
    }

    #[test]
    fn current_counts_scales_with_the_shunt_and_saturates() {
        assert_eq!(current_counts(500, &SHUNT), 554);
        assert_eq!(current_counts(0, &SHUNT), 0);
        let max = ShuntChain {
            shunt_r_mohm: u16::MAX,
            gain_milli: u16::MAX,
            vdd_mv: 1,
        };
        assert_eq!(current_counts(u16::MAX, &max), u16::MAX);
    }

    #[test]
    fn ms_ticks_scales_by_the_tick_rate_and_saturates() {
        assert_eq!(ms_ticks(0), 0);
        assert_eq!(ms_ticks(500), 10_000);
        assert_eq!(ms_ticks(214_748_364), 4_294_967_280);
        assert_eq!(ms_ticks(214_748_365), u32::MAX);
        assert_eq!(ms_ticks(u32::MAX), u32::MAX);
    }
}
