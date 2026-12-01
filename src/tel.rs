//! The osc-servo's limits on a TEL burst (protocol sec 4.4): the one rate
//! a burst streams at, the longest row, the rows per frame and the check a
//! row has to pass. `Chunks` and `CHUNKS_MAX` are in `osc_protocol::tel`.

use crate::baud::BaudRate;
use crate::table::TABLE_BYTES;
use osc_protocol::tel::{Chunk, Chunks};

/// The one rate a burst streams at. Under it a frame of 16 rows of
/// [`ROW_BYTES_MAX`] bytes does not leave the wire before the next 16 rows
/// are ready.
pub const BAUD: BaudRate = BaudRate::B3000000;

/// The longest row: the chunks' total, bytes.
pub const ROW_BYTES_MAX: usize = 12;

/// The rows the servo puts in a frame. The last frame of a burst can hold
/// fewer. A host takes the number of rows from the frame's length and never
/// from this.
pub const STREAM_SAMPLES_MAX: usize = 16;

/// Even ends, inside the table, at most a row.
const fn fits(c: &Chunk) -> bool {
    (c.addr | c.len) & 1 == 0
        && c.len as usize <= ROW_BYTES_MAX
        && c.addr as u32 + c.len as u32 <= TABLE_BYTES as u32
}

/// The servo's check on a TEL row.
pub trait RowCheck {
    /// A row a burst arms with: each chunk even and inside the table, the
    /// first one nonempty, the row at most [`ROW_BYTES_MAX`]. An empty
    /// second chunk is checked too, so its address is even and inside the
    /// table.
    #[must_use]
    fn valid(&self) -> bool;
}

impl RowCheck for Chunks {
    fn valid(&self) -> bool {
        let [a, b] = self.0;
        a.len != 0 && fits(&a) && fits(&b) && self.row_bytes() <= ROW_BYTES_MAX
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chunks_admit_even_rows_inside_the_table() {
        assert!(Chunks::one(0x228, 12).valid());
        assert!(Chunks::two(Chunk::new(0x224, 6), Chunk::new(0x23E, 2)).valid());
        assert!(Chunks::one(TABLE_BYTES - 2, 2).valid());
        assert!(!Chunks::NONE.valid(), "no row");
        assert!(!Chunks::two(Chunk::new(0, 0), Chunk::new(0x224, 2)).valid());
        assert!(!Chunks::one(0x225, 2).valid(), "odd addr");
        assert!(!Chunks::one(0x224, 3).valid(), "odd len");
        assert!(!Chunks::one(0x224, 14).valid(), "over the row");
        assert!(!Chunks::two(Chunk::new(0x224, 8), Chunk::new(0x244, 6)).valid());
        assert!(!Chunks::one(TABLE_BYTES - 2, 4).valid(), "past the table");
        assert!(!Chunks::one(u16::MAX - 1, 2).valid());
    }
}
