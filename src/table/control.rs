//! The CONTROL region: the drive commands, the position table window, and
//! the registers that arm a TEL burst and a shunt capture.

use crate::table::config;
use control_table::{Block, Enum, Section};

/// The control mode. The table refuses any other byte.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Default, Enum)]
#[repr(u8)]
pub enum Mode {
    /// Drives `goal_duty`.
    #[default]
    OpenLoop = 0,
    /// Holds `goal_current`.
    Current = 1,
    /// Holds `goal_velocity`.
    Velocity = 2,
    /// Moves to `goal_position`.
    Position = 3,
}

impl Mode {
    /// Every mode, in code order.
    pub const ALL: [Self; 4] = [
        Self::OpenLoop,
        Self::Current,
        Self::Velocity,
        Self::Position,
    ];

    /// Returns the mode with the code `code`, or `None` past 3.
    pub const fn from_u8(code: u8) -> Option<Self> {
        Some(match code {
            0 => Self::OpenLoop,
            1 => Self::Current,
            2 => Self::Velocity,
            3 => Self::Position,
            _ => return None,
        })
    }
}

impl TryFrom<u8> for Mode {
    type Error = UnknownCode;

    /// Returns the mode with the code `code`.
    ///
    /// # Errors
    ///
    /// Returns [`UnknownCode`] unless `code` is `0..=3`.
    #[inline]
    fn try_from(code: u8) -> Result<Self, UnknownCode> {
        Self::from_u8(code).ok_or(UnknownCode(code))
    }
}

impl From<Mode> for u8 {
    #[inline]
    fn from(mode: Mode) -> u8 {
        mode as u8
    }
}

/// The error of a `TryFrom<u8>` of this module for a byte that is no code.
/// It holds the byte.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct UnknownCode(pub u8);

impl core::fmt::Display for UnknownCode {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "mode {} is not one of 0 to 3", self.0)
    }
}

impl core::error::Error for UnknownCode {}

/// The drive commands. A committed write that changes `mode` first puts
/// every goal at rest, so a host writes the mode first and the goals after
/// it.
#[repr(C)]
#[derive(Copy, Clone, Debug, Default, Block)]
#[ct_block(hooks = crate::table::hooks::ControlTableHookEvents)]
pub struct ControlLifecycle {
    /// true drives the motor in `mode` while no fault is latched, and false
    /// turns the drive off. The edge from false to true clears every
    /// latched fault (`fault_flags`). The servo reads it at its next medium
    /// period, within 0.5 ms.
    pub torque_enable: bool,
    /// The control mode. The servo reads it at its next medium period.
    pub mode: Mode,
    /// Lets the motor stall on purpose. It drops the stall trip and the
    /// endstop band and nothing else, so the peak, rail and goal ceilings
    /// still apply. Identification needs it to push into a hard stop. A
    /// write of true with torque on grants a lease of about a second, and
    /// a rewrite renews it. Torque off or a write of false ends it. The
    /// byte reads back the last request and not the grant, so a tool that
    /// dies cannot leave a servo unguarded for longer than the lease.
    pub stall_permit: bool,
    /// Reserved.
    #[ct_field(skip)]
    pub _rsvd_align: u8,
    /// The duty in OpenLoop, Q15 of full scale and signed. Positive duty
    /// raises the position counts whatever `drive_polarity` says. The
    /// servo applies less than the goal while a current limit holds it
    /// back (`limit_flags` bit 0).
    #[ct_field(le = &config::addr::loop_current::DUTY_MAX_Q15, abs)]
    pub goal_duty: i16,
    /// The current reference in Current mode, and a cap on the current's
    /// size in Velocity and Position, where 0 is no cap. A mode change
    /// sets it to 0, so a capped move writes it after the mode.
    #[ct_field(le = &config::addr::limits::CURRENT_LIMIT_COUNTS, abs)]
    pub goal_current: i16,
    /// The speed goal in Velocity mode, in counts per second. The servo
    /// clamps it at `speed_ceiling_cps`, ramps to it at `accel_limit_q88`
    /// and slows it near a soft limit it points at.
    pub goal_velocity: i32,
    /// A goal outside the physical limits is refused. A goal outside the
    /// soft limits is taken, and the move runs to the soft limit.
    #[ct_field(within = (
        &config::addr::pos_phys::POS_MIN_PHYS_COUNTS,
        &config::addr::pos_phys::POS_MAX_PHYS_COUNTS,
    ))]
    pub goal_position: i32,
    /// The bus dead-man in control ticks. 20000 is one second and 65535 is
    /// about 3.3 s. A nonzero value with torque on is a countdown. Every
    /// instruction addressed to this servo reloads it, and a TEL burst
    /// holds it. When it runs out the dead-man fault latches, and the
    /// drive coasts until the host enables torque again. Torque off clears
    /// the countdown, and the next enable starts it from this field. 0 is
    /// off.
    pub bus_deadman_ticks: u16,
    /// Reserved, room for one more drive command.
    #[ct_field(skip)]
    pub _rsvd_tail: u16,
}

/// The request for a shunt capture. `burst_arm` is a level and not an
/// edge. 1 asks for a capture and 0 releases the result, so a servo whose
/// host died mid-run only has to be told 0. `burst_page` picks the page of
/// the capture that the BURST region shows. `burst_chans` picks the extra
/// channels sampled behind the shunt and their layout
/// ([`BurstChans`](crate::table::burst::BurstChans)). It is latched with
/// `burst_duty_q15` at the arm.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct ControlBurst {
    /// The duty the capture steps to halfway through, Q15 and signed like
    /// `goal_duty`. An arm is refused when it would apply more than the
    /// board's volts cap at the present `vbus_counts`.
    #[ct_field(le = &config::addr::loop_current::DUTY_MAX_Q15, abs)]
    pub burst_duty_q15: i16,
    /// 1 asks for a capture and holds its result, 0 releases it. The arm
    /// is refused unless torque is on in OpenLoop with no fault latched,
    /// no TEL burst is armed, 100 ms have passed since the last accepted
    /// arm, and the position lies strictly inside the soft limits (the
    /// physical limits while those are off) or the stall permit is
    /// granted. `burst_state` says what became of it.
    pub burst_arm: u8,
    /// The page of a finished capture that the BURST region shows, from
    /// 0 to [`PAGES`](crate::table::burst::PAGES) - 1.
    pub burst_page: u8,
    /// The extra channels and their layout, read at the arm. A write with
    /// a bit the type does not define is refused.
    pub burst_chans: crate::table::burst::BurstChans,
    /// Reserved.
    #[ct_field(skip)]
    pub _rsvd_align: u8,
}

/// A flash of the status lamp, for marking a moment on a camera or a
/// scope. A committed nonzero write lights the lamp for that many control
/// ticks, over every other lamp rule, and then the field reads 0 again.
/// 2000 is 100 ms and 65535 is about 3.3 s. The lamp follows the write
/// within one pass of the firmware's main loop.
#[repr(C)]
#[derive(Copy, Clone, Debug, Default, Block)]
pub struct ControlStat {
    /// The flash's length in control ticks. 0 does nothing.
    pub bench_lamp_ticks: u16,
}

/// A paged window onto the position table in RAM (see
/// [`pos_lut`](crate::pos_lut)). `pos_lut_page` picks `PAGE_POINTS` points
/// of the table. A committed write that carries a `pos_lut_cmd` stores the
/// window into that page, fetches the page back or commits the whole
/// table. `pos_lut_state` reports what the firmware applies. The page, the
/// command and the points are contiguous, so one WRITE carries a page.
/// After a reboot the table is the identity until the saved CALIB image is
/// loaded.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct ControlPosLut {
    /// The page the window stores to or fetches from. Page `p` holds the
    /// points `32 p` to `32 p + 31`.
    #[ct_field(le = crate::pos_lut::PAGES as u8 - 1)]
    pub pos_lut_page: u8,
    /// A [`cmd`](crate::pos_lut::cmd) value. A committed write that covers
    /// it runs the command, and the field then reads `NONE`. STORE and
    /// COMMIT need torque off.
    #[ct_field(le = crate::pos_lut::cmd::MAX)]
    pub pos_lut_cmd: u8,
    /// The window, one page of points. A point is a correction in raw ADC
    /// counts of the position sensor, against the identity at its grid
    /// code.
    pub pos_lut_points: [i16; crate::pos_lut::PAGE_POINTS],
    /// A [`state`](crate::pos_lut::state) value, what the servo applies.
    /// After a COMMIT it reads `LOADING` until the servo's main loop has
    /// judged the table, so a host polls it past `LOADING`.
    #[ct_field(access = ro)]
    pub pos_lut_state: u8,
    /// Reserved.
    #[ct_field(skip)]
    pub _rsvd_align: u8,
}

/// The registers that arm a TEL burst (protocol sec 4.4): the row's chunks
/// of the table and then the count, so one WRITE sets the row and arms. A
/// row is chunk 0 and, when `tel_chunk1_len` is not 0, chunk 1 behind it.
/// The chunk registers have no rules. The arm takes a row that passes
/// [`RowCheck`](crate::tel::RowCheck) at the rate
/// [`BAUD`](crate::tel::BAUD) and disarms otherwise.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
#[ct_block(hooks = crate::table::hooks::ControlTableHookEvents)]
pub struct ControlTel {
    /// The table address of chunk 0. The arm needs it even.
    pub tel_chunk0_addr: u16,
    /// The bytes of chunk 0. The arm needs it even and not 0.
    pub tel_chunk0_len: u16,
    /// The table address of chunk 1. The arm needs it even.
    pub tel_chunk1_addr: u16,
    /// The bytes of chunk 1, 0 for a row of one chunk. The arm needs it
    /// even.
    pub tel_chunk1_len: u16,
    /// A committed nonzero write streams that many rows, one per control
    /// tick and 16 per frame, and then releases the line. 0 is disarmed.
    /// It works with HOLD and COMMIT, so a goal write and the arm apply at
    /// the same instant. Any count arms. The host is silent for the whole
    /// burst, and the servo's own limits bound the drive during it.
    #[ct_field(hook = on_tel_count_write)]
    pub tel_count: u16,
}

/// The loop-margin stimulus, a triangle on the velocity loop's reference in
/// Velocity mode. It rises and falls at `bench_inject_accel_q88`, in counts
/// per second per medium period, Q8.8, over halves of
/// `bench_inject_half_periods` medium periods. Its peak is
/// `bench_inject_accel_q88 x bench_inject_half_periods / 2`. It runs only
/// while a TEL burst streams under a loaded bus dead-man, with no limit
/// flag set but the permit. 0 in either field is off. The firmware reads
/// the slope at most [`INJECT_ACCEL_MAX_Q88`] and the half-period at most
/// [`INJECT_HALF_PERIODS_MAX`]. Only a firmware image built for loop-margin
/// tests reads the two fields. Every other image accepts and ignores them.
#[repr(C)]
#[derive(Copy, Clone, Debug, Default, Block)]
pub struct ControlInject {
    /// The triangle's slope, Q8.8 counts per second per medium period.
    pub bench_inject_accel_q88: u16,
    /// The triangle's half-period in medium periods.
    pub bench_inject_half_periods: u16,
}

/// The ceiling of `bench_inject_half_periods`. 512 half-periods is 1.95 Hz.
/// With both ceilings the triangle's peak stays under 2^23 in Q8.8.
pub const INJECT_HALF_PERIODS_MAX: u16 = 512;
/// The ceiling of `bench_inject_accel_q88`.
pub const INJECT_ACCEL_MAX_Q88: u16 = 0x7FFF;

/// The CONTROL region.
#[repr(C)]
#[derive(Debug, Section)]
#[ct_section(
    base = crate::table::CONTROL_BASE_ADDR,
    size = crate::table::CONTROL_REGION_SIZE,
)]
pub struct ControlRegs {
    /// The drive commands.
    pub lifecycle: ControlLifecycle,
    /// The position table window.
    pub pos_lut: ControlPosLut,
    /// The TEL burst registers.
    pub tel: ControlTel,
    /// The shunt capture request.
    pub burst: ControlBurst,
    /// The status lamp flash.
    pub stat: ControlStat,
    /// The loop-margin stimulus.
    pub inject: ControlInject,
    /// Reserved.
    #[ct_section(skip)]
    pub _rsvd_tail: [u8; 18],
}
