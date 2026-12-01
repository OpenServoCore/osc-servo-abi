//! The PROFILE region, the span words of the read profiles (protocol
//! sec 4.2). A READ or GREAD with the PROFILE flag names a slot, and the
//! reply carries the slot's spans back to back.
//!
//! A span word is `[addr:10][count:6]`. A count of 0 disables the word. A
//! disabled word is skipped and does not end the slot, so a host can turn
//! one span on or off with one write of 2 bytes. A slot of all zeros, as at
//! boot, is empty. Any `u16` is a valid word, so the region has no field
//! rules. The spans are checked when the slot is read (protocol sec 4.3).

use control_table::{Block, Section};

/// Profile slots in the region.
pub const PROFILE_SLOTS: u8 = 4;
/// Span words per slot.
pub const SPANS_PER_SLOT: usize = 8;

/// Packs a span word. The caller keeps `addr` at or under 1023 and `count`
/// at or under 63. A larger `addr` loses its high bits, and a larger
/// `count` is cut to its low 6 bits.
#[inline]
pub const fn span_word(addr: u16, count: u8) -> u16 {
    (addr << 6) | (count as u16 & 0x3F)
}

/// Unpacks a span word to `(addr, count)`. Returns `None` for a disabled
/// word.
#[inline]
pub const fn span_of(word: u16) -> Option<(u16, u16)> {
    let count = word & 0x3F;
    if count == 0 {
        return None;
    }
    Some((word >> 6, count))
}

/// Splits a span word into `(addr, count)`, a disabled word included.
pub const fn span_split(word: u16) -> (u16, u8) {
    (word >> 6, (word & 0x3F) as u8)
}

/// Returns the table address of the first span word of `slot`.
pub const fn slot_addr(slot: u8) -> u16 {
    crate::table::PROFILE_BASE_ADDR + slot as u16 * (SPANS_PER_SLOT as u16 * 2)
}

/// The span words of every slot, slot after slot.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct ProfileSlots {
    pub profile_words: [u16; PROFILE_SLOTS as usize * SPANS_PER_SLOT],
}

/// The PROFILE region.
#[repr(C)]
#[derive(Section)]
#[ct_section(
    base = crate::table::PROFILE_BASE_ADDR,
    size = crate::table::PROFILE_REGION_SIZE,
)]
pub struct ProfileRegs {
    pub slots: ProfileSlots,
}

impl ProfileRegs {
    /// Returns the span words of `slot`, or `None` past the last slot.
    #[inline]
    pub fn slot_words(&self, slot: u8) -> Option<&[u16; SPANS_PER_SLOT]> {
        if slot >= PROFILE_SLOTS {
            return None;
        }
        let at = slot as usize * SPANS_PER_SLOT;
        self.slots.profile_words[at..at + SPANS_PER_SLOT]
            .try_into()
            .ok()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The word is `[addr:10][count:6]`, the address in the high bits.
    #[test]
    fn span_word_puts_the_address_over_the_count() {
        assert_eq!(span_word(0x208, 63), 0x823F);
        assert_eq!(span_word(1, 0), 1 << 6);
        assert_eq!(span_word(0, 1), 1);
        assert_eq!((PROFILE_SLOTS, SPANS_PER_SLOT), (4, 8));
    }

    #[test]
    fn span_word_packs_and_unpacks() {
        assert_eq!(span_of(span_word(0x0200, 8)), Some((0x0200, 8)));
        assert_eq!(span_of(span_word(1023, 63)), Some((1023, 63)));
        assert_eq!(span_of(span_word(1, 1)), Some((1, 1)));
        // count 0 = disabled, at any address.
        assert_eq!(span_of(span_word(0x0200, 0)), None);
        assert_eq!(span_of(0), None);
    }

    #[test]
    fn slot_words_bounds() {
        let r = ProfileRegs::new();
        assert!(r.slot_words(0).is_some());
        assert!(r.slot_words(PROFILE_SLOTS - 1).is_some());
        assert!(r.slot_words(PROFILE_SLOTS).is_none());
    }

    #[test]
    fn profile_span_word_round_trips() {
        assert_eq!(span_split(span_word(0x208, 63)), (0x208, 63));
        assert_eq!(span_split(span_word(1023, 1)), (1023, 1));
        assert_eq!(span_split(span_word(0x200, 0)), (0x200, 0));
    }

    #[test]
    fn profile_slots_tile_the_region_exactly() {
        assert_eq!(slot_addr(0), 0x2C0);
        assert_eq!(slot_addr(PROFILE_SLOTS), 0x300);
    }
}
