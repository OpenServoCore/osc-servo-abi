//! What an OpenServoCore servo is as seen from its bus: the control table's
//! layout, field rules and seeds, the constants those rules are stated in,
//! and the values its identity registers carry.
#![no_std]
#![feature(sync_unsafe_cell)]

pub mod adc;
pub mod models;
pub mod pos_lut;
pub mod table;
pub mod version;

/// The tick rate the table's tick-unit fields and defaults are stated in.
pub const TICK_HZ: u32 = 20_000;
