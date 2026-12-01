//! Conversions from physical units into the table's counts and ticks.
//!
//! The table holds raw ADC counts and control ticks, as "Units and names"
//! in the [`table`](crate::table) module states. These functions convert
//! milliamps, millivolts and times into them through a board's sense chain.
//! Each is a `const fn`, because the servo's chip has no divide
//! instruction, so a board's values are converted at build time.

const ADC_COUNTS_PER_VDD: u64 = 4096;

/// Returns `ms` milliseconds in control ticks at
/// [`TICK_HZ`](crate::TICK_HZ).
pub const fn ms_ticks(ms: u32) -> u32 {
    ms * (crate::TICK_HZ / 1000)
}

const _: () = assert!(crate::TICK_HZ.is_multiple_of(1000));

pub(crate) const fn us_ticks(us: u16) -> u64 {
    (us as u64 * crate::TICK_HZ as u64 + 500_000) / 1_000_000
}

/// Returns `us` microseconds in control ticks, rounded. It saturates at
/// 255.
pub const fn us_ticks_u8(us: u16) -> u8 {
    let ticks = us_ticks(us);
    if ticks > u8::MAX as u64 {
        u8::MAX
    } else {
        ticks as u8
    }
}

/// Returns `ma` milliamps in ADC counts, rounded. It saturates at
/// `u16::MAX`.
///
/// counts = mA x gain x R_shunt x 4096 / VDD. The sense chain puts
/// gain x R_shunt volts per amp onto a 12-bit ADC whose reference is VDD.
/// A 60 mOhm shunt with a gain of 14.884 at 3300 mV gives 1108.5 counts
/// per amp, so 500 mA is 554.
///
/// # Panics
///
/// When `vdd_mv` is 0.
pub const fn current_counts(ma: u16, shunt_r_mohm: u16, gain_milli: u16, vdd_mv: u16) -> u16 {
    let num = ma as u64 * gain_milli as u64 * shunt_r_mohm as u64 * ADC_COUNTS_PER_VDD;
    let den = vdd_mv as u64 * 1_000_000;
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
/// When `vdd_mv` is 0, or both divider legs are 0.
pub const fn rail_fold_q8(
    z_mohm: u16,
    shunt_r_mohm: u16,
    gain_milli: u16,
    vdd_mv: u16,
    div_top_ohm: u32,
    div_bot_ohm: u32,
) -> u16 {
    let counts_per_amp = current_counts(1000, shunt_r_mohm, gain_milli, vdd_mv) as u64;
    let vcounts_per_volt = vmotor_counts(1000, div_top_ohm, div_bot_ohm, vdd_mv) as u64;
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

/// Returns `mv` millivolts in vcounts, rounded. That is a voltage as a
/// divider tap reads it, the unit of `vbus_counts`. It saturates at
/// `u16::MAX`.
///
/// vcounts = mV x 4096 x bot / ((top + bot) x VDD). 3200 mV through a
/// 6.4 k / 1.6 k divider at 3300 mV is 794.
///
/// # Panics
///
/// When `vdd_mv` is 0, or both divider legs are 0.
pub const fn vmotor_counts(mv: u16, div_top_ohm: u32, div_bot_ohm: u32, vdd_mv: u16) -> u16 {
    let num = mv as u64 * ADC_COUNTS_PER_VDD * div_bot_ohm as u64;
    let den = (div_top_ohm as u64 + div_bot_ohm as u64) * vdd_mv as u64;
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

    #[test]
    fn burst_cap_in_vcounts_follows_the_terminal_divider() {
        assert_eq!(vmotor_counts(3200, 6_400, 1_600, 3300), 794);
        assert_eq!(vmotor_counts(0, 6_400, 1_600, 3300), 0);
        assert_eq!(vmotor_counts(u16::MAX, 0, 1, 1), u16::MAX);
    }

    #[test]
    fn rail_fold_slope_follows_both_chains() {
        assert_eq!(rail_fold_q8(800, 60, 14_884, 3300, 6_400, 1_600), 1430);
        // 500 mA x 0.8 ohm: 554 counts, 99 vcounts (400 mV) over the floor
        assert_eq!((554u32 << 8) / 1430, 99);
        assert_eq!(rail_fold_q8(0, 60, 14_884, 3300, 6_400, 1_600), 0);
        assert_eq!(rail_fold_q8(1, 60, 14_884, 3300, 6_400, 1_600), u16::MAX);
    }

    #[test]
    fn rail_floor_in_vcounts_follows_the_terminal_divider() {
        assert_eq!(vmotor_counts(3500, 6_400, 1_600, 3300), 869);
        assert_eq!(vmotor_counts(3500, 20_000, 10_000, 3300), 1448);
    }

    #[test]
    fn bias_nominal_is_vdd_through_the_bias_divider_at_any_vdd() {
        assert_eq!(vmotor_counts(3300, 430, 100, 3300), 773);
        assert_eq!(vmotor_counts(3280, 430, 100, 3280), 773);
    }

    #[test]
    fn trip_window_rounds_to_ticks_and_saturates() {
        assert_eq!(us_ticks_u8(400), 8);
        assert_eq!(us_ticks_u8(0), 0);
        assert_eq!(us_ticks_u8(74), 1);
        assert_eq!(us_ticks_u8(u16::MAX), u8::MAX);
    }

    #[test]
    fn current_counts_scales_with_the_shunt_and_saturates() {
        assert_eq!(current_counts(500, 60, 14_884, 3300), 554);
        assert_eq!(current_counts(0, 60, 14_884, 3300), 0);
        assert_eq!(current_counts(u16::MAX, u16::MAX, u16::MAX, 1), u16::MAX);
    }
}
