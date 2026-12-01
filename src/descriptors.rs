//! The device descriptions `table-export` writes from this crate's table,
//! one JSON text (format 2) per layout, from
//! `descriptors/<model>/<major>.<minor>.json`.

/// Every descriptor this crate ships, oldest layout first.
pub const ALL: &[&str] = &[
    include_str!("../descriptors/osc-servo/0.1.json"),
    include_str!("../descriptors/osc-servo/0.2.json"),
];
