//! The position table's grid and the values of its registers in CONTROL.
//!
//! The position table linearizes the position sensor. It holds one `i16`
//! correction against the identity per `GRID` ADC codes, and the firmware
//! interpolates between two points. A table of all zeros is the identity.
//! A host loads the table through the paged window of
//! [`ControlPosLut`](crate::table::control::ControlPosLut).

use crate::adc::ADC_BITS;

/// log2 of [`GRID`].
pub const GRID_SHIFT: u32 = 4;
/// ADC codes per interval of the table.
pub const GRID: usize = 1 << GRID_SHIFT;
/// Intervals over the ADC's code range.
pub const INTERVALS: usize = 1 << (ADC_BITS - GRID_SHIFT);
/// Points of the table, one more than its intervals.
pub const POINTS: usize = INTERVALS + 1;
/// Points per page of the window. A page is 64 bytes, so the page number,
/// the command and the points fit one WRITE.
pub const PAGE_POINTS: usize = 32;
/// Pages that cover the points a host writes. The last point is fixed and
/// has no page.
pub const PAGES: usize = INTERVALS / PAGE_POINTS;

/// The values of `pos_lut_state`.
pub mod state {
    /// The table corrects nothing.
    pub const IDENTITY: u8 = 0;
    /// Pages were stored since the last commit. The firmware applies the
    /// identity.
    pub const LOADING: u8 = 1;
    /// A committed table is applied.
    pub const LIVE: u8 = 2;
    pub const REJECT_TORQUE: u8 = 3;
    pub const REJECT_ENDS: u8 = 4;
    pub const REJECT_SHAPE: u8 = 5;
}

/// The values of `pos_lut_cmd`. The field's rule takes nothing above `MAX`.
/// A committed write that carries a command runs it, and the field then
/// reads `NONE`.
pub mod cmd {
    pub const NONE: u8 = 0;
    pub const STORE: u8 = 1;
    pub const FETCH: u8 = 2;
    pub const COMMIT: u8 = 3;
    pub const MAX: u8 = COMMIT;
}
