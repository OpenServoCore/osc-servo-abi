//! The rates this servo offers (protocol sec 2): the `baud_rate_idx`
//! register picks one of 0.5 M, 1 M, 2 M and 3 M. No crawl-speed fallback
//! exists: recovery is the rescue break's job (protocol sec 9.1). The
//! rescue rate is the floor of the set, not a fifth rate: a bus that cannot
//! carry the lowest operational rate cannot run any configuration either.

/// Operational baud: four rates. `Default` is the lowest one, and a device
/// picks its own power-on rate. The discriminant IS the `baud_rate_idx`
/// config register value - wire ABI, do not reorder.
#[repr(u8)]
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default)]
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
    /// The rescue rate: the option floor, entered only via rescue
    /// break - volatile, config register untouched.
    pub const RESCUE: Self = Self::B500000;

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

    /// `None` unless `hz` is a catalog rate exactly.
    pub const fn from_hz(hz: u32) -> Option<Self> {
        match hz {
            500_000 => Some(BaudRate::B500000),
            1_000_000 => Some(BaudRate::B1000000),
            2_000_000 => Some(BaudRate::B2000000),
            3_000_000 => Some(BaudRate::B3000000),
            _ => None,
        }
    }

    /// `None` unless `idx` is `0..=3`.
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

/// For `osc_protocol::frame::RebootReq<BaudRate>`'s parse.
impl TryFrom<u8> for BaudRate {
    type Error = ();

    /// `Err` unless `idx` is `0..=3`.
    #[inline]
    fn try_from(idx: u8) -> Result<Self, ()> {
        Self::from_idx(idx).ok_or(())
    }
}

/// For `osc_protocol::build::mgmt_reboot` with a `RebootReq<BaudRate>`.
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
    use osc_protocol::frame::{MgmtReq, RebootReq as Reboot};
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
        assert_eq!(BaudRate::try_from(4), Err(()));
        assert_eq!(BaudRate::default(), BaudRate::RESCUE);
    }

    /// The `baud_rate_idx` rule admits the indexes that are rates and no
    /// other.
    #[test]
    fn the_register_rule_admits_the_rates_only() {
        let field = crate::table::ControlTable::FIELDS
            .iter()
            .find(|d| d.name == "baud_rate_idx")
            .unwrap();
        let max = field.max.unwrap() as u8;
        assert_eq!(field.min, None);
        assert!((0..=max).all(|idx| BaudRate::from_idx(idx).is_some()));
        assert_eq!(BaudRate::from_idx(max + 1), None);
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
            assert_eq!(Reboot::parse(m.args), Some(r));
        }
    }

    #[test]
    fn reboot_args_name_the_mode_and_the_bootloader_rate() {
        assert_eq!(Reboot::<BaudRate>::parse(fb(&[0])), Some(Reboot::App));
        assert_eq!(
            Reboot::parse(fb(&[1, 3])),
            Some(Reboot::Bootloader(BaudRate::B3000000))
        );
        for bad in [&[][..], &[1], &[1, 4], &[0, 0], &[2, 0], &[1, 3, 0]] {
            assert_eq!(Reboot::<BaudRate>::parse(fb(bad)), None, "{bad:?}");
        }
    }
}
