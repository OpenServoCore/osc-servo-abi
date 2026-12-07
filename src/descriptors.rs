#![doc = include_str!("../docs/descriptors.md")]

/// The version of the descriptor file format, the `format` key of every
/// descriptor this crate ships. A reader refuses a file of a format it does
/// not know.
pub const FORMAT: u32 = 2;

/// The descriptor of the layout this crate describes, the one of
/// [`LAYOUT_MAJOR`](crate::table::LAYOUT_MAJOR) and
/// [`LAYOUT_MINOR`](crate::table::LAYOUT_MINOR). It is the last entry of
/// [`ALL`].
pub const CURRENT: &str = include_str!("../descriptors/osc-servo/0.2.json");

/// Every descriptor this crate ships, oldest layout first.
pub const ALL: &[&str] = &[include_str!("../descriptors/osc-servo/0.1.json"), CURRENT];
