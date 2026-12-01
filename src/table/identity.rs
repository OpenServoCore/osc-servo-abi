use control_table::{Block, Section};

/// `capability_flags` bit 0: `tel_row_bytes_max` and `tel_chunks_max` are
/// published.
pub const CAP_TEL_ROWS: u32 = 1 << 0;
/// `capability_flags` bit 1: the experiment image. It runs OpenLoop
/// alone, with no limiter and no stall permit, and its two protections are
/// the overcurrent trip and the bus dead-man.
pub const CAP_EXPERIMENT: u32 = 1 << 1;

/// protocol sec 5.4 identity block: who the servo is, read-only, at the
/// table's front on every firmware version, so a host of any version can
/// name the firmware it talks to. Stamped at boot and never saved.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct IdentityCommon {
    #[ct_field(access = ro)]
    pub model_number: u16,
    #[ct_field(access = ro)]
    pub firmware_version: u16,
    #[ct_field(access = ro)]
    pub capability_flags: u32,
    #[ct_field(access = ro)]
    pub hardware_revision: u8,
    #[ct_field(skip)]
    pub _rsvd_identity: u8,
    #[ct_field(access = ro)]
    pub tel_row_bytes_max: u8,
    #[ct_field(access = ro)]
    pub tel_chunks_max: u8,
    #[ct_field(skip)]
    pub _rsvd_tel: [u8; 4],
}

#[repr(C)]
#[derive(Section)]
#[ct_section(
    base = crate::table::IDENTITY_BASE_ADDR,
    size = crate::table::IDENTITY_REGION_SIZE,
)]
pub struct IdentityRegs {
    pub common: IdentityCommon,
}
