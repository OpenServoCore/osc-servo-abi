//! The ADC's code domain. The wide-code map in CALIB and the grid of the
//! position table are stated over it.

/// The ADC's resolution in bits.
pub const ADC_BITS: u32 = 12;
/// The highest ADC code.
pub const ADC_MASK: u16 = (1 << ADC_BITS) - 1;
/// A wide code has its low `ADC_WIDE_SHIFT` bits all set. Its slot is
/// `code >> ADC_WIDE_SHIFT`.
pub const ADC_WIDE_SHIFT: u32 = 8;
/// The low bits that are all set in a wide code.
pub const ADC_WIDE_MASK: u16 = (1 << ADC_WIDE_SHIFT) - 1;
/// Slots of the wide-code map.
pub const ADC_WIDE_SLOTS: usize = 1 << (ADC_BITS - ADC_WIDE_SHIFT);
/// Fraction bits of a slot and of a Q4 reading.
pub const ADC_Q4_SHIFT: u32 = 4;
