//! The IDENTITY region and its capability bits.

use bitflags::bitflags;
use control_table::{Block, Flags, Section};

/// The bits of `capability_flags`, what the firmware image offers.
#[derive(Copy, Clone, PartialEq, Eq, Hash, Default, Flags)]
pub struct CapabilityFlags(u32);

bitflags! {
    impl CapabilityFlags: u32 {
        /// Bit 0. `tel_row_bytes_max` and `tel_chunks_max` are published.
        const TEL_ROWS = 1 << 0;
        /// Bit 1. The image is the experiment image. It runs OpenLoop alone,
        /// with no limiter and no stall permit, and its two protections are
        /// the overcurrent trip and the bus dead-man.
        const EXPERIMENT = 1 << 1;
    }
}

flags_debug!(CapabilityFlags);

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
    /// What the firmware image offers.
    #[ct_field(access = ro)]
    pub capability_flags: CapabilityFlags,
    /// The revision of the board the firmware was built for, as its board
    /// config states it.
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
