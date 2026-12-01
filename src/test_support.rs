//! Test access to the whole control table.

use crate::table::{ControlTable, ControlTableCell};

/// The whole table, borrowed through `as_ptr` for the length of `f`. Sound
/// in a test: the run is single-threaded and nothing else touches the table
/// while `f` runs.
pub(crate) trait WholeTable {
    fn with_table_mut<R>(&self, f: impl FnOnce(&mut ControlTable) -> R) -> R;
}

impl WholeTable for ControlTableCell {
    fn with_table_mut<R>(&self, f: impl FnOnce(&mut ControlTable) -> R) -> R {
        // SAFETY: see the trait doc.
        f(unsafe { &mut *self.as_ptr() })
    }
}
