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
pub const PROFILE_SLOTS: usize = 4;
/// Span words per slot.
pub const SPANS_PER_SLOT: usize = 8;

/// A span word, `[addr:10][count:6]`, the address in the high bits. It is
/// the type `get` and `set` take for an element of `profile_words`. Every
/// `u16` is a word, and [`from_bits`](Self::from_bits) and
/// [`to_bits`](Self::to_bits) convert without a check.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Default)]
pub struct SpanWord(u16);

impl SpanWord {
    /// The word with a count of 0, which the slot skips.
    pub const DISABLED: Self = Self(0);
    /// The highest address a word holds.
    pub const ADDR_MAX: u16 = 0x3FF;
    /// The highest count a word holds.
    pub const COUNT_MAX: u8 = 0x3F;

    /// Returns the word of `count` bytes from `addr`, or `None` when `addr`
    /// is over [`ADDR_MAX`](Self::ADDR_MAX) or `count` over
    /// [`COUNT_MAX`](Self::COUNT_MAX). A count of 0 gives a disabled word.
    #[inline]
    pub const fn new(addr: u16, count: u8) -> Option<Self> {
        if addr > Self::ADDR_MAX || count > Self::COUNT_MAX {
            return None;
        }
        Some(Self(addr << 6 | count as u16))
    }

    /// Returns the word with the bits `bits`.
    #[inline]
    pub const fn from_bits(bits: u16) -> Self {
        Self(bits)
    }

    /// Returns the bits of the word.
    #[inline]
    pub const fn to_bits(self) -> u16 {
        self.0
    }

    /// Returns the table address of the span, the high 10 bits.
    #[inline]
    pub const fn addr(self) -> u16 {
        self.0 >> 6
    }

    /// Returns the bytes of the span, the low 6 bits. 0 is a disabled
    /// word.
    #[inline]
    pub const fn count(self) -> u8 {
        (self.0 & Self::COUNT_MAX as u16) as u8
    }

    /// Returns `(addr, count)`, or `None` for a disabled word.
    #[inline]
    pub const fn span(self) -> Option<(u16, u8)> {
        match self.count() {
            0 => None,
            count => Some((self.addr(), count)),
        }
    }
}

impl From<u16> for SpanWord {
    #[inline]
    fn from(bits: u16) -> Self {
        Self(bits)
    }
}

impl From<SpanWord> for u16 {
    #[inline]
    fn from(word: SpanWord) -> u16 {
        word.0
    }
}

/// Returns the table address of the first span word of `slot`, or `None`
/// past the last slot.
pub const fn slot_addr(slot: u8) -> Option<u16> {
    if slot as usize >= PROFILE_SLOTS {
        return None;
    }
    Some(crate::table::PROFILE_BASE_ADDR + slot as u16 * (SPANS_PER_SLOT as u16 * 2))
}

/// The span words of every slot, slot after slot.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct ProfileSlots {
    /// The span words, [`SPANS_PER_SLOT`] per slot from slot 0 on. `get`
    /// and `set` take an element as a [`SpanWord`], and the plain table
    /// holds its bits.
    #[ct_field(as = SpanWord)]
    pub profile_words: [u16; PROFILE_SLOTS * SPANS_PER_SLOT],
}

/// The PROFILE region.
#[repr(C)]
#[derive(Debug, Section)]
#[ct_section(
    base = crate::table::PROFILE_BASE_ADDR,
    size = crate::table::PROFILE_REGION_SIZE,
)]
pub struct ProfileRegs {
    /// The slots, the whole region.
    pub slots: ProfileSlots,
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The word is `[addr:10][count:6]`, the address in the high bits.
    #[test]
    fn a_word_puts_the_address_over_the_count() {
        let bits = |a, c| SpanWord::new(a, c).unwrap().to_bits();
        assert_eq!(bits(0x208, 63), 0x823F);
        assert_eq!(bits(1, 0), 1 << 6);
        assert_eq!(bits(0, 1), 1);
        assert_eq!((PROFILE_SLOTS, SPANS_PER_SLOT), (4, 8));
    }

    #[test]
    fn a_word_packs_and_unpacks() {
        for (addr, count) in [(0x0200, 8), (1023, 63), (1, 1), (0x208, 0)] {
            let w = SpanWord::new(addr, count).unwrap();
            assert_eq!((w.addr(), w.count()), (addr, count));
            assert_eq!(SpanWord::from(u16::from(w)), w);
            assert_eq!(SpanWord::from_bits(w.to_bits()), w);
        }
        assert_eq!(SpanWord::new(0x0200, 8).unwrap().span(), Some((0x0200, 8)));
        // count 0 = disabled, at any address.
        assert_eq!(SpanWord::new(0x0200, 0).unwrap().span(), None);
        assert_eq!(SpanWord::DISABLED.span(), None);
        assert_eq!(SpanWord::default(), SpanWord::DISABLED);
    }

    /// A part that does not fit its bits gives no word, so no address or
    /// count is cut.
    #[test]
    fn a_part_past_its_bits_gives_no_word() {
        assert_eq!(SpanWord::new(1024, 1), None);
        assert_eq!(SpanWord::new(0, 64), None);
        assert!(SpanWord::new(SpanWord::ADDR_MAX, SpanWord::COUNT_MAX).is_some());
        assert_eq!(SpanWord::from_bits(u16::MAX).addr(), SpanWord::ADDR_MAX);
        assert_eq!(SpanWord::from_bits(u16::MAX).count(), SpanWord::COUNT_MAX);
    }

    /// The firmware moves an element as a word, and the plain table and a
    /// host read hold its bits.
    #[test]
    fn profile_words_are_moved_as_span_words() {
        use crate::table::{ControlTableCell, addr, field};
        use control_table::RegisterFile;

        let t = ControlTableCell::new();
        let w = SpanWord::new(0x150, 4).unwrap();
        t.set(field::profile::slots::PROFILE_WORDS.at(9).unwrap(), w);
        assert_eq!(
            t.get(field::profile::slots::PROFILE_WORDS.at(9).unwrap()),
            w
        );
        let mut bytes = [0u8; 2];
        t.read(addr::profile::slots::PROFILE_WORDS + 18, &mut bytes)
            .unwrap();
        assert_eq!(u16::from_le_bytes(bytes), w.to_bits());
        assert_eq!(t.into_inner().profile.slots.profile_words[9], w.to_bits());
    }

    #[test]
    fn profile_slots_tile_the_region_exactly() {
        let slot_bytes = SPANS_PER_SLOT as u16 * 2;
        assert_eq!(slot_addr(0), Some(0x2C0));
        assert_eq!(
            slot_addr(PROFILE_SLOTS as u8 - 1).map(|at| at + slot_bytes),
            Some(0x300)
        );
    }

    /// A slot past the region has no address, so no write meant for a
    /// slot lands in BURST or past the table.
    #[test]
    fn a_slot_past_the_region_has_no_address() {
        assert_eq!(slot_addr(PROFILE_SLOTS as u8), None);
        assert_eq!(slot_addr(u8::MAX), None);
    }
}
