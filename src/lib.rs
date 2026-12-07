#![doc = include_str!("../docs/overview.md")]
#![no_std]

pub mod adc;
pub mod baud;
pub mod descriptors;
pub mod device;
pub mod models;
pub mod pos_lut;
pub mod table;
pub mod tel;
pub mod units;
pub mod version;

/// The control-table crate, whose `RegisterFile` trait reads and writes the table.
pub use control_table;

/// The servo's control tick rate in Hz. The table's times in control ticks
/// and the defaults in ticks are stated at this rate. A host reads the rate
/// of a servo from CALIB `tick_hz`.
pub const TICK_HZ: u32 = 20_000;

/// Control ticks per medium period. The firmware runs its slower loops once
/// a medium period, 0.5 ms at [`TICK_HZ`], and a field stated "per medium
/// period", such as `b_i_q313` or `accel_limit_q88`, is stated per this many
/// ticks.
pub const MEDIUM_PERIOD_TICKS: u8 = 10;

const _: () = assert!(TICK_HZ.is_multiple_of(MEDIUM_PERIOD_TICKS as u32));

#[cfg(test)]
mod tests {
    #[test]
    fn the_medium_period_is_half_a_millisecond() {
        let us = 1_000_000 * super::MEDIUM_PERIOD_TICKS as u32 / super::TICK_HZ;
        assert_eq!(us, 500);
    }
}

// The README's example is checked as a doctest.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct ReadmeDoctests;
