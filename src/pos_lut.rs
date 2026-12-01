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

/// The largest gain an interval of the table may have, in sixteenths of
/// the identity's slope. An interval's gain is `GRID + c[k + 1] - c[k]`,
/// so the identity's is [`GRID`], 16. A committed table needs every
/// interval's gain in `1..=GAIN_Q4_MAX`, or its state reads
/// [`state::REJECT_SHAPE`].
pub const GAIN_Q4_MAX: u8 = 255;

/// The values of `pos_lut_state`.
pub mod state {
    /// The table corrects nothing.
    pub const IDENTITY: u8 = 0;
    /// Pages were stored since the last commit. The firmware applies the
    /// identity.
    pub const LOADING: u8 = 1;
    /// A committed table is applied.
    pub const LIVE: u8 = 2;
    /// A STORE or COMMIT came with torque on, or torque came on before a
    /// COMMIT was judged. The firmware applies the identity. From `LIVE`
    /// a STORE or COMMIT with torque on leaves `LIVE` standing instead.
    pub const REJECT_TORQUE: u8 = 3;
    /// A point that has to be 0 is not. These are the points at and beyond
    /// each stop, and also the nearest grid point inside a stop that does
    /// not sit on a grid code. In indices, every point
    /// `k <= (raw_min + 15) >> 4` and every point `k >= raw_max >> 4` is 0.
    /// The firmware applies the identity.
    pub const REJECT_ENDS: u8 = 4;
    /// An interval's gain `16 + c[k + 1] - c[k]` lies outside `1..=255`
    /// ([`GAIN_Q4_MAX`](super::GAIN_Q4_MAX)).
    /// Over that interval the table falls, stays flat, or rises 16 times
    /// as fast as the identity or more. The firmware applies the identity.
    pub const REJECT_SHAPE: u8 = 5;

    /// Returns the name of the state `state`, the name of its constant
    /// such as `"LIVE"`, or `None` for a value that is no state.
    pub const fn name(state: u8) -> Option<&'static str> {
        Some(match state {
            IDENTITY => "IDENTITY",
            LOADING => "LOADING",
            LIVE => "LIVE",
            REJECT_TORQUE => "REJECT_TORQUE",
            REJECT_ENDS => "REJECT_ENDS",
            REJECT_SHAPE => "REJECT_SHAPE",
            _ => return None,
        })
    }
}

/// The values of `pos_lut_cmd`. The field's rule takes nothing above `MAX`.
/// A committed write that carries a command runs it, and the field then
/// reads `NONE`.
pub mod cmd {
    /// No command.
    pub const NONE: u8 = 0;
    /// Copies the window into the page `pos_lut_page` names. The state
    /// then reads `LOADING`.
    pub const STORE: u8 = 1;
    /// Copies the page `pos_lut_page` names back into the window.
    pub const FETCH: u8 = 2;
    /// Judges the whole table. The state reads `LOADING` until the
    /// verdict, then `LIVE`, `IDENTITY` for a table that corrects nothing,
    /// or a `REJECT_*` value.
    pub const COMMIT: u8 = 3;
    /// The highest command.
    pub const MAX: u8 = COMMIT;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_state_has_the_name_of_its_constant() {
        let states = [
            (state::IDENTITY, "IDENTITY"),
            (state::LOADING, "LOADING"),
            (state::LIVE, "LIVE"),
            (state::REJECT_TORQUE, "REJECT_TORQUE"),
            (state::REJECT_ENDS, "REJECT_ENDS"),
            (state::REJECT_SHAPE, "REJECT_SHAPE"),
        ];
        for (value, name) in states {
            assert_eq!(state::name(value), Some(name));
        }
        for value in 6..=u8::MAX {
            assert_eq!(state::name(value), None);
        }
    }

    /// The bound is just under 16 times the identity's gain.
    #[test]
    fn the_gain_bound_is_under_sixteen_times_the_identity() {
        assert_eq!(GAIN_Q4_MAX as usize, 16 * GRID - 1);
    }
}
