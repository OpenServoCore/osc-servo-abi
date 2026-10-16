//! The position table's grid and its paged window in CONTROL.

use crate::adc::ADC_BITS;

pub const GRID_SHIFT: u32 = 4;
pub const GRID: usize = 1 << GRID_SHIFT;
pub const INTERVALS: usize = 1 << (ADC_BITS - GRID_SHIFT);
pub const POINTS: usize = INTERVALS + 1;
/// Points per window page: 64 B, so page, command and points ride one WRITE.
pub const PAGE_POINTS: usize = 32;
/// Pages covering the host-written points; the fixed last point has none.
pub const PAGES: usize = INTERVALS / PAGE_POINTS;

/// `pos_lut_state` values. Plain consts, not an `Enum` derive: the field is
/// RO, so no discriminant validation ever runs on it.
pub mod state {
    pub const IDENTITY: u8 = 0;
    /// Pages landed since the last COMMIT; the kernel applies the identity.
    pub const LOADING: u8 = 1;
    pub const LIVE: u8 = 2;
    pub const REJECT_TORQUE: u8 = 3;
    pub const REJECT_ENDS: u8 = 4;
    pub const REJECT_SHAPE: u8 = 5;
}

/// `pos_lut_cmd` values; the field's `le` rule admits nothing above `MAX`.
/// A committed write carrying one runs it and reads back `NONE`.
pub mod cmd {
    pub const NONE: u8 = 0;
    pub const STORE: u8 = 1;
    pub const FETCH: u8 = 2;
    pub const COMMIT: u8 = 3;
    pub const MAX: u8 = COMMIT;
}
