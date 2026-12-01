#![doc = include_str!("../docs/device.md")]

/// Bytes of the CH32V006's factory ID at the front of the UID (protocol
/// sec 8.2). The ID is 96 bits, and the last four bytes of the UID are 0.
pub const CHIP_UID_LEN: usize = 12;

/// The most trim steps one CAL train (protocol sec 8.3) moves the clock
/// trim, either way.
pub const CAL_TRAIN_STEPS_MAX: i8 = 4;

/// The most trim steps the clock trim strays from the factory trim, either
/// way. `trim_steps` holds the total.
pub const CAL_TOTAL_STEPS_MAX: i8 = 15;

/// A flash page erase on the CH32V006, typical, in microseconds.
pub const PAGE_ERASE_US: u32 = 2_500;

/// A flash page erase on the CH32V006, at most, in microseconds.
pub const PAGE_ERASE_MAX_US: u32 = 3_000;

/// A flash page program on the CH32V006, typical, in microseconds.
pub const PAGE_PROGRAM_US: u32 = 1_500;

/// A flash page program on the CH32V006, at most, in microseconds.
pub const PAGE_PROGRAM_MAX_US: u32 = 2_000;

const _: () = assert!(CHIP_UID_LEN <= osc_protocol::wire::UID_LEN);
// One train moves the trim by less than the total allows, so a train cannot
// jump the trim from one end to the other.
const _: () = assert!(0 < CAL_TRAIN_STEPS_MAX && CAL_TRAIN_STEPS_MAX < CAL_TOTAL_STEPS_MAX);
const _: () = assert!(PAGE_ERASE_US < PAGE_ERASE_MAX_US && PAGE_PROGRAM_US < PAGE_PROGRAM_MAX_US);

#[cfg(test)]
mod tests {
    #[test]
    fn the_chip_id_is_96_bits() {
        assert_eq!(super::CHIP_UID_LEN * 8, 96);
    }
}
