//! The bus rates the osc-servo offers (protocol sec 2). The `baud_rate_idx`
//! register picks one of 0.5 M, 1 M, 2 M and 3 M. There is no slow rate to
//! fall back on, because a servo at an unknown rate is recovered with the
//! rescue break (protocol sec 8.1). The rescue rate is the lowest of the
//! four and not a fifth rate.

use control_table::Enum;

/// A bus rate. The discriminant is the value of the `baud_rate_idx`
/// register and the `baud_idx` of a REBOOT (protocol sec 8.5), so the order
/// is fixed. The default is the lowest rate. It is the type of the
/// `baud_rate_idx` field, so the table refuses any other byte there.
#[repr(u8)]
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Default, Enum)]
pub enum BaudRate {
    /// 500 000 baud.
    #[default]
    B500000 = 0,
    /// 1 000 000 baud.
    B1000000 = 1,
    /// 2 000 000 baud.
    B2000000 = 2,
    /// 3 000 000 baud.
    B3000000 = 3,
}

impl BaudRate {
    /// The rescue rate. A servo enters it only through the rescue break,
    /// and the register keeps its value.
    pub const RESCUE: Self = Self::B500000;

    /// Every rate, in index order: `ALL[i]` has the index `i`.
    pub const ALL: [Self; 4] = [
        Self::B500000,
        Self::B1000000,
        Self::B2000000,
        Self::B3000000,
    ];

    /// The rate index, the `baud_rate_idx` register value.
    pub const fn as_idx(self) -> u8 {
        self as u8
    }

    /// The rate in baud.
    pub const fn as_hz(self) -> u32 {
        match self {
            BaudRate::B500000 => 500_000,
            BaudRate::B1000000 => 1_000_000,
            BaudRate::B2000000 => 2_000_000,
            BaudRate::B3000000 => 3_000_000,
        }
    }

    /// Returns the rate of exactly `hz` baud, or `None`.
    pub const fn from_hz(hz: u32) -> Option<Self> {
        match hz {
            500_000 => Some(BaudRate::B500000),
            1_000_000 => Some(BaudRate::B1000000),
            2_000_000 => Some(BaudRate::B2000000),
            3_000_000 => Some(BaudRate::B3000000),
            _ => None,
        }
    }

    /// Returns the rate with the index `idx`, or `None` past 3.
    pub const fn from_idx(idx: u8) -> Option<Self> {
        match idx {
            0 => Some(BaudRate::B500000),
            1 => Some(BaudRate::B1000000),
            2 => Some(BaudRate::B2000000),
            3 => Some(BaudRate::B3000000),
            _ => None,
        }
    }
}

const _: () = assert!(BaudRate::RESCUE.as_hz() == osc_protocol::wire::RESCUE_BAUD_HZ);

/// The error of `BaudRate::try_from` for a byte that is no rate's index.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct BaudIndexError(u8);

impl BaudIndexError {
    /// Returns the byte that was refused.
    pub const fn index(self) -> u8 {
        self.0
    }
}

impl core::fmt::Display for BaudIndexError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "baud rate index {} is not one of 0 to 3", self.0)
    }
}

impl core::error::Error for BaudIndexError {}

/// Lets `osc_protocol::frame::RebootReq<BaudRate>` parse a rate index.
impl TryFrom<u8> for BaudRate {
    type Error = BaudIndexError;

    /// Returns the rate with the index `idx`.
    ///
    /// # Errors
    ///
    /// Returns [`BaudIndexError`] unless `idx` is `0..=3`.
    #[inline]
    fn try_from(idx: u8) -> Result<Self, BaudIndexError> {
        Self::from_idx(idx).ok_or(BaudIndexError(idx))
    }
}

/// Lets `osc_protocol::build::mgmt_reboot` take a `RebootReq<BaudRate>`.
impl From<BaudRate> for u8 {
    #[inline]
    fn from(rate: BaudRate) -> u8 {
        rate.as_idx()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use osc_protocol::FrameBytes;
    use osc_protocol::build::mgmt_reboot;
    use osc_protocol::frame::{MgmtReq, PayloadError, RebootReq as Reboot};
    use osc_protocol::wire::MgmtOp;

    fn fb(b: &[u8]) -> FrameBytes<'_> {
        FrameBytes::from(b)
    }

    /// The index is what a servo stores and a REBOOT carries, so each
    /// rate keeps its number.
    #[test]
    fn each_rate_keeps_its_index() {
        let rates = [
            (0, BaudRate::B500000, 500_000),
            (1, BaudRate::B1000000, 1_000_000),
            (2, BaudRate::B2000000, 2_000_000),
            (3, BaudRate::B3000000, 3_000_000),
        ];
        for (idx, rate, hz) in rates {
            assert_eq!(rate.as_idx(), idx);
            assert_eq!(BaudRate::from_idx(idx), Some(rate));
            assert_eq!(BaudRate::try_from(idx), Ok(rate));
            assert_eq!(u8::from(rate), idx);
            assert_eq!(rate.as_hz(), hz);
        }
        assert_eq!(BaudRate::from_idx(4), None);
        let refused = BaudRate::try_from(4).unwrap_err();
        assert_eq!(refused.index(), 4);
        assert_eq!(BaudRate::default(), BaudRate::RESCUE);
    }

    /// `baud_rate_idx` is a `BaudRate` field: the descriptor lists the
    /// four rates by index, and a host write of any other byte is refused.
    #[test]
    fn the_register_admits_the_rates_only() {
        use crate::table::{ControlTable, ControlTableCell, addr, field};
        use control_table::descriptor::{EnumVariant, FieldKind};
        use control_table::{Error, RegisterFile, ValidationKind};

        let d = ControlTable::FIELDS
            .iter()
            .find(|d| d.name == "baud_rate_idx")
            .unwrap();
        assert_eq!((d.min, d.max), (None, None));
        let FieldKind::Enum(variants) = d.kind else {
            panic!("baud_rate_idx is {:?}", d.kind)
        };
        let names = ["B500000", "B1000000", "B2000000", "B3000000"];
        for (idx, (v, name)) in variants.iter().zip(names).enumerate() {
            assert_eq!(
                *v,
                EnumVariant {
                    name,
                    value: idx as u8
                }
            );
            assert_eq!(
                BaudRate::from_idx(v.value).map(BaudRate::as_idx),
                Some(v.value)
            );
        }
        assert_eq!(variants.len(), 4);

        let t = ControlTableCell::new();
        let at = addr::config::common::BAUD_RATE_IDX;
        t.write(at, &[3]).unwrap();
        assert_eq!(
            t.get(field::config::common::BAUD_RATE_IDX),
            BaudRate::B3000000
        );
        assert_eq!(
            t.write(at, &[4]),
            Err(Error::Validation(ValidationKind::Enum))
        );
    }

    /// The error names the byte, and is an error a host can box.
    #[test]
    fn a_refused_index_says_which_byte() {
        extern crate std;
        use std::string::ToString;
        let e = BaudRate::try_from(7).unwrap_err();
        assert_eq!(e.to_string(), "baud rate index 7 is not one of 0 to 3");
        let boxed: std::boxed::Box<dyn core::error::Error> = std::boxed::Box::new(e);
        assert!(boxed.source().is_none());
    }

    /// `ALL` lists every rate `from_idx` knows, each at its index.
    #[test]
    fn all_lists_the_rates_in_index_order() {
        for (idx, rate) in BaudRate::ALL.into_iter().enumerate() {
            assert_eq!(BaudRate::from_idx(idx as u8), Some(rate));
            assert_eq!(rate.as_idx() as usize, idx);
        }
        assert_eq!(BaudRate::from_idx(BaudRate::ALL.len() as u8), None);
    }

    #[test]
    fn baud_from_hz_takes_catalog_rates_only() {
        for idx in 0..4 {
            let rate = BaudRate::from_idx(idx).unwrap();
            assert_eq!(BaudRate::from_hz(rate.as_hz()), Some(rate));
        }
        assert_eq!(BaudRate::from_hz(993_103), None);
        assert_eq!(BaudRate::from_hz(0), None);
    }

    #[test]
    fn mgmt_reboot_round_trips() {
        let mut b = [0u8; 8];
        for r in [Reboot::App, Reboot::Bootloader(BaudRate::B2000000)] {
            let n = mgmt_reboot(&mut b, r).unwrap();
            let m = MgmtReq::parse(fb(&b[..n])).unwrap();
            assert_eq!(m.op, MgmtOp::Reboot);
            assert_eq!(Reboot::parse(m.args), Ok(r));
        }
    }

    #[test]
    fn reboot_args_name_the_mode_and_the_bootloader_rate() {
        assert_eq!(Reboot::<BaudRate>::parse(fb(&[0])), Ok(Reboot::App));
        assert_eq!(
            Reboot::parse(fb(&[1, 3])),
            Ok(Reboot::Bootloader(BaudRate::B3000000))
        );
        for bad in [&[][..], &[1], &[1, 4], &[0, 0], &[2, 0], &[1, 3, 0]] {
            assert_eq!(
                Reboot::<BaudRate>::parse(fb(bad)),
                Err(PayloadError::Malformed),
                "{bad:?}"
            );
        }
    }
}
