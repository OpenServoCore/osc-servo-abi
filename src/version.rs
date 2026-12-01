//! The encoding of the `firmware_version` register: `major.minor.patch`
//! packed into a `u16` with 5, 5 and 6 bits. The servo's bootloader,
//! [tinyboot](https://github.com/OpenServoCore/tinyboot), reports its
//! version in the same form.

/// Packs `major.minor.patch` as `[major:5][minor:5][patch:6]`. The caller
/// keeps `major` and `minor` under 32 and `patch` under 64. A larger
/// `minor` or `patch` runs into the part above it, and a larger `major`
/// loses its high bits.
pub const fn pack_version(major: u8, minor: u8, patch: u8) -> u16 {
    ((major as u16) << 11) | ((minor as u16) << 6) | (patch as u16)
}

/// Splits a packed version into `(major, minor, patch)`.
pub const fn unpack_version(v: u16) -> (u8, u8, u8) {
    (
        (v >> 11) as u8 & 0x1F,
        (v >> 6) as u8 & 0x1F,
        v as u8 & 0x3F,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pack_unpack_round_trips() {
        assert_eq!(unpack_version(pack_version(1, 2, 3)), (1, 2, 3));
        assert_eq!(unpack_version(pack_version(31, 31, 63)), (31, 31, 63));
        assert_eq!(unpack_version(pack_version(0, 0, 0)), (0, 0, 0));
    }

    #[test]
    fn layout_is_five_five_six() {
        assert_eq!(pack_version(1, 2, 3), 0x0883);
        assert_eq!(pack_version(0, 1, 0), 0x0040);
        assert_eq!(pack_version(31, 31, 63), 0xFFFF);
    }
}
