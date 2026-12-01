#![doc = include_str!("../docs/overview.md")]
#![no_std]

pub mod adc;
pub mod baud;
pub mod board;
pub mod descriptors;
#[doc = include_str!("../docs/device.md")]
pub mod device {}
pub mod models;
pub mod pos_lut;
pub mod table;
pub mod tel;
pub mod units;
pub mod version;

/// The servo's control tick rate in Hz. The table's times in control ticks
/// and the defaults in ticks are stated at this rate. A host reads the rate
/// of a servo from CALIB `tick_hz`.
pub const TICK_HZ: u32 = 20_000;

// The README's example is checked as a doctest.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct ReadmeDoctests;
