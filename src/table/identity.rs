//! The IDENTITY region and its capability bits.

use control_table::{Block, Section};

/// `capability_flags` bit 0: `tel_row_bytes_max` and `tel_chunks_max` are
/// published.
pub const CAP_TEL_ROWS: u32 = 1 << 0;
/// `capability_flags` bit 1: the experiment image. It runs OpenLoop
/// alone, with no limiter and no stall permit, and its two protections are
/// the overcurrent trip and the bus dead-man.
pub const CAP_EXPERIMENT: u32 = 1 << 1;

/// The identity block, which says who the servo is. It is read-only and
/// sits at the table's front in every layout, so a host can name the
/// firmware of any servo. The firmware writes it at boot, and it is never
/// saved.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct IdentityCommon {
    /// A [`models`](crate::models) number.
    #[ct_field(access = ro)]
    pub model_number: u16,
    /// The firmware version, packed by
    /// [`pack_version`](crate::version::pack_version).
    #[ct_field(access = ro)]
    pub firmware_version: u16,
    /// The `CAP_*` bits.
    #[ct_field(access = ro)]
    pub capability_flags: u32,
    /// The revision of the board the firmware was built for, as its board
    /// file states it.
    #[ct_field(access = ro)]
    pub hardware_revision: u8,
    /// Reserved.
    #[ct_field(skip)]
    pub _rsvd_identity: u8,
    /// The longest TEL row in bytes.
    #[ct_field(access = ro)]
    pub tel_row_bytes_max: u8,
    /// The most chunks a TEL row has.
    #[ct_field(access = ro)]
    pub tel_chunks_max: u8,
    /// Reserved, room for more common registers. A `capability_flags` bit
    /// says when one is there.
    #[ct_field(skip)]
    pub _rsvd_tel: [u8; 4],
}

/// The IDENTITY region.
#[repr(C)]
#[derive(Debug, Section)]
#[ct_section(
    base = crate::table::IDENTITY_BASE_ADDR,
    size = crate::table::IDENTITY_REGION_SIZE,
)]
pub struct IdentityRegs {
    /// The identity block, the whole region.
    pub common: IdentityCommon,
}
