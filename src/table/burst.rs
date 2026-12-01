//! The BURST region, the readback of a high-rate shunt capture.
//!
//! A capture is `BURST_LEN` raw ADC codes, frame by frame. A frame is the
//! shunt and then each extra channel that `burst_chans` selected. The
//! capture is larger than one reply, so the region shows it one page at a
//! time. The host picks a page with `burst_page` in CONTROL, and one READ
//! from the region's base returns that page with its header. The fields
//! `burst_chans_echo` and `burst_frame_len` sit past that READ and hold for
//! the whole capture. The region is read-only.
//!
//! The page handshake takes no lock. The firmware writes [`PAGE_MID_COPY`]
//! to `burst_page_echo`, then the samples, then the page number. A READ
//! takes the fields in address order, so a `burst_page_echo` that equals
//! the page the host asked for means the samples behind it are that
//! page's. Any other value means a copy was under way, and the host reads
//! again.

use bitflags::bitflags;
use control_table::{Block, Flags, Section};

/// Samples per capture, a whole number of pages. At the ADC's conversion
/// period of 1.083 us it is a window of about 1.04 ms. Every frame length
/// divides it and its half, where the step is.
pub const BURST_LEN: usize = 960;
/// Samples per readback page: 240 B, which with the header fits one 252 B reply.
pub const PAGE_SAMPLES: usize = 120;
/// Readback pages covering the buffer.
pub const PAGES: usize = BURST_LEN / PAGE_SAMPLES;

/// `burst_page_echo` while the copier is mid-page: matches no valid page.
pub const PAGE_MID_COPY: u8 = 0xFF;

/// The values of `burst_state`.
pub mod state {
    /// No capture is asked for.
    pub const IDLE: u8 = 0;
    /// The arm was accepted. The capture starts 16 control ticks later.
    pub const ARMED: u8 = 1;
    /// The capture runs. The control loop does not tick meanwhile.
    pub const CAPTURING: u8 = 2;
    /// The capture is complete and its pages can be read.
    pub const DONE: u8 = 3;
    /// The arm was refused and nothing was driven. It holds until
    /// `burst_arm` reads 0.
    pub const REJECTED: u8 = 4;
}

/// The bits of `burst_chans`, the extra channels of a capture and their
/// layout. The shunt is slot 0 of every frame, and the selected extras
/// follow in bit order. [`INTERLEAVE`](Self::INTERLEAVE) puts one more
/// shunt slot ahead of every extra after the first, so the shunt keeps
/// every second conversion. `VMOTOR_A | VMOTOR_B | INTERLEAVE` is the frame
/// shunt, A, shunt, B.
#[derive(Copy, Clone, PartialEq, Eq, Hash, Default, Flags)]
pub struct BurstChans(u8);

bitflags! {
    impl BurstChans: u8 {
        /// Bit 0, the A terminal's tap.
        const VMOTOR_A = 1 << 0;
        /// Bit 1, the B terminal's tap.
        const VMOTOR_B = 1 << 1;
        /// Bit 2, the rail's tap.
        const VBUS = 1 << 2;
        /// Bit 3, a shunt slot ahead of every extra after the first.
        const INTERLEAVE = 1 << 3;
    }
}

flags_debug!(BurstChans);

impl BurstChans {
    /// The extra channels, every bit but [`INTERLEAVE`](Self::INTERLEAVE).
    pub const EXTRAS: Self = Self::VMOTOR_A.union(Self::VMOTOR_B).union(Self::VBUS);

    /// Returns the conversions per frame.
    #[inline]
    pub const fn frame_len(self) -> u8 {
        let n = self.intersection(Self::EXTRAS).bits().count_ones() as u8;
        if self.contains(Self::INTERLEAVE) && n > 0 {
            2 * n
        } else {
            1 + n
        }
    }
}

/// The widest frame: a shunt ahead of every extra.
pub const FRAME_MAX: usize = BurstChans::all().frame_len() as usize;

/// The values of `burst_start_dir` and `burst_restore_dir`: the direction
/// bit of the PWM timer as the chip holds it. With center-aligned PWM,
/// `DOWN` is the half from the crest to the trough.
pub mod dir {
    /// The counter counts up, from the trough to the crest.
    pub const UP: u8 = 0;
    /// The counter counts down, from the crest to the trough.
    pub const DOWN: u8 = 1;
}

/// Returns the sample index range `[start, end)` of readback `page`, or
/// `None` past the last page.
#[inline]
pub const fn page_span(page: u8) -> Option<(usize, usize)> {
    if page as usize >= PAGES {
        return None;
    }
    let at = page as usize * PAGE_SAMPLES;
    Some((at, at + PAGE_SAMPLES))
}

/// One page of the capture and its header. One READ from the region's base
/// returns the samples of the selected page and every header word of the
/// page. `burst_step_index` is the sample at which the duty step happened,
/// as measured. `burst_start_cnt`, `burst_start_dir` and
/// `burst_pwm_period_ticks` place the capture on the PWM period, as a check
/// on the PWM edges in the trace. `burst_restore_dir` is always `DOWN` and
/// is not measured.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct BurstWindow {
    /// The page `burst_samples` holds. It reads [`PAGE_MID_COPY`] while a
    /// copy runs, and from the start of a capture until the first page of
    /// it is copied.
    #[ct_field(access = ro)]
    pub burst_page_echo: u8,
    /// A [`state`] value.
    #[ct_field(access = ro)]
    pub burst_state: u8,
    /// The page's samples, raw ADC codes in capture order.
    #[ct_field(access = ro)]
    pub burst_samples: [u16; PAGE_SAMPLES],
    /// The samples in the capture, [`BURST_LEN`].
    #[ct_field(access = ro)]
    pub burst_samples_len: u16,
    /// The sample at which the firmware wrote the step's duty, in raw codes
    /// and not in frames. The bridge takes the new duty at the next update
    /// of the PWM timer, up to 25 us later.
    #[ct_field(access = ro)]
    pub burst_step_index: u16,
    /// The PWM counter at the capture's start, timer ticks.
    #[ct_field(access = ro)]
    pub burst_start_cnt: u16,
    /// The PWM period, timer ticks.
    #[ct_field(access = ro)]
    pub burst_pwm_period_ticks: u16,
    /// The PWM counter's [`dir`] at the capture's start.
    #[ct_field(access = ro)]
    pub burst_start_dir: u8,
    /// The counter's [`dir`] when the scan is restored, always `DOWN`.
    #[ct_field(access = ro)]
    pub burst_restore_dir: u8,
    /// The `burst_chans` the capture was armed with.
    #[ct_field(access = ro)]
    pub burst_chans_echo: BurstChans,
    /// The conversions per frame, the
    /// [`frame_len`](BurstChans::frame_len) of `burst_chans_echo`.
    #[ct_field(access = ro)]
    pub burst_frame_len: u8,
    /// Reserved.
    #[ct_field(skip)]
    pub _rsvd: [u8; 2],
}

/// The BURST region.
#[repr(C)]
#[derive(Debug, Section)]
#[ct_section(
    base = crate::table::BURST_BASE_ADDR,
    size = crate::table::BURST_REGION_SIZE,
)]
pub struct BurstRegs {
    /// The page window, the whole region.
    pub window: BurstWindow,
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The header must sit behind the samples so one 252 B READ from the
    /// section base carries the page AND every word describing it.
    #[test]
    fn one_read_covers_the_page_and_the_header() {
        use addr::window;
        assert_eq!(window::BURST_PAGE_ECHO, crate::table::BURST_BASE_ADDR);
        assert_eq!(window::BURST_SAMPLES, window::BURST_PAGE_ECHO + 2);
        assert_eq!(
            window::BURST_SAMPLES_LEN,
            window::BURST_SAMPLES + 2 * PAGE_SAMPLES as u16
        );
        assert_eq!(window::BURST_RESTORE_DIR, window::BURST_SAMPLES_LEN + 9);
        assert_eq!(
            window::BURST_RESTORE_DIR + 1 - window::BURST_PAGE_ECHO,
            osc_protocol::wire::MAX_PAYLOAD as u16
        );
    }

    /// The dir byte is the timer's own direction bit, so a host can compare
    /// it against the chip's reference manual.
    #[test]
    fn dir_encoding_is_the_timer_bit() {
        assert_eq!((dir::UP, dir::DOWN), (0, 1));
    }

    /// Slot 0 is the shunt, then one slot per selected extra, and under
    /// `INTERLEAVE` one more shunt ahead of each extra after the first; every
    /// frame length tiles the capture and lands the step half on a frame
    /// boundary.
    #[test]
    fn frame_len_counts_the_shunt_and_every_extra() {
        let expect = [1, 2, 2, 3, 2, 3, 3, 4, 1, 2, 2, 4, 2, 4, 4, 6];
        for (mask, &len) in expect.iter().enumerate() {
            let n = BurstChans::from_bits_retain(mask as u8).frame_len();
            assert_eq!(n, len, "chans {mask:#06b}");
            assert_eq!(BURST_LEN % n as usize, 0, "chans {mask:#06b}");
            assert_eq!((BURST_LEN / 2) % n as usize, 0, "chans {mask:#06b}");
        }
        assert_eq!(BurstChans::all().bits(), 15);
        assert_eq!(
            BurstChans::EXTRAS | BurstChans::INTERLEAVE,
            BurstChans::all()
        );
        assert_eq!(FRAME_MAX, 6);
    }

    #[test]
    fn pages_tile_the_buffer_exactly() {
        assert_eq!(PAGES * PAGE_SAMPLES, BURST_LEN);
        assert_eq!(page_span(0), Some((0, PAGE_SAMPLES)));
        assert_eq!(
            page_span(PAGES as u8 - 1),
            Some((BURST_LEN - PAGE_SAMPLES, BURST_LEN))
        );
        assert_eq!(page_span(PAGES as u8), None);
        assert_eq!(page_span(PAGE_MID_COPY), None);
    }
}
