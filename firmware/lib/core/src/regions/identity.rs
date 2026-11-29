use control_table::{Block, Section};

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
    base = crate::regions::IDENTITY_BASE_ADDR,
    size = crate::regions::IDENTITY_REGION_SIZE,
)]
pub struct IdentityRegs {
    pub common: IdentityCommon,
}
