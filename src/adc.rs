//! The converter's code domain the CALIB wide-code map and the position
//! table's grid are stated over.

pub const ADC_BITS: u32 = 12;
pub const ADC_MASK: u16 = (1 << ADC_BITS) - 1;
/// A wide code has its low `ADC_WIDE_SHIFT` bits all set; its slot is
/// `code >> ADC_WIDE_SHIFT`.
pub const ADC_WIDE_SHIFT: u32 = 8;
pub const ADC_WIDE_MASK: u16 = (1 << ADC_WIDE_SHIFT) - 1;
pub const ADC_WIDE_SLOTS: usize = 1 << (ADC_BITS - ADC_WIDE_SHIFT);
/// Fraction bits of a slot and of a Q4 reading.
pub const ADC_Q4_SHIFT: u32 = 4;
