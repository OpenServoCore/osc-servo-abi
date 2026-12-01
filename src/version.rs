//! The encoding of the `firmware_version` register: `major.minor.patch`
//! packed into a `u16` with 5, 5 and 6 bits. The servo's bootloader,
//! [tinyboot](https://github.com/OpenServoCore/tinyboot), reports its
//! version in the same form.

/// Packs `major.minor.patch` as `[major:5][minor:5][patch:6]`.
///
/// # Panics
///
/// When `major` or `minor` is 32 or more, or `patch` is 64 or more. In a
/// `const` this fails the build.
pub const fn pack_version(major: u8, minor: u8, patch: u8) -> u16 {
    assert!(major < 32, "pack_version: major must be under 32");
    assert!(minor < 32, "pack_version: minor must be under 32");
    assert!(patch < 64, "pack_version: patch must be under 64");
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

    #[test]
    fn each_part_takes_its_largest_value() {
        assert_eq!(pack_version(31, 0, 0), 0xF800);
        assert_eq!(pack_version(0, 31, 0), 0x07C0);
        assert_eq!(pack_version(0, 0, 63), 0x003F);
    }

    #[test]
    #[should_panic(expected = "pack_version: major must be under 32")]
    fn a_major_of_32_is_refused() {
        pack_version(32, 0, 0);
    }

    #[test]
    #[should_panic(expected = "pack_version: minor must be under 32")]
    fn a_minor_of_32_is_refused() {
        pack_version(0, 32, 0);
    }

    #[test]
    #[should_panic(expected = "pack_version: patch must be under 64")]
    fn a_patch_of_64_is_refused() {
        pack_version(0, 0, 64);
    }
}
