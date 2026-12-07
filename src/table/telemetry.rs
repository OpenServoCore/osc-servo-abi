//! The TELEMETRY region: the status block, the state, the estimates, the
//! samples of one tick and the servo's health, and the types of its flag
//! registers.

use crate::table::Mode;
use bitflags::bitflags;
use control_table::{Block, Enum, Flags, Section};

/// The bits of `fault_flags`, the alarm register (protocol sec 4.3). Each
/// bit is a fault that latched. The constants carry the names the firmware
/// gives the bits. Bit 5 is unassigned.
#[derive(Copy, Clone, PartialEq, Eq, Hash, Default, Flags)]
pub struct FaultFlags(u8);

bitflags! {
    impl FaultFlags: u8 {
        /// Bit 0. The current read over `oc_trip_counts` in size for
        /// `oc_trip_ticks` readings in a row.
        const OVER_CURRENT = 1 << 0;
        /// Bit 1. `t_winding_cc` read `cutoff_cc` or more.
        const OVER_TEMP = 1 << 1;
        /// Bit 2. A press or a collision under
        /// [`StallResponse::Fault`](crate::table::StallResponse::Fault).
        const STALL = 1 << 2;
        /// Bit 3. In Position, the profile and the position estimate were
        /// more than `pos_error_counts` apart, in either direction, for
        /// `pos_error_time_ticks`.
        const POSITION_ERROR = 1 << 3;
        /// Bit 4. The raw position jumped by more than `sensor_delta_max` on
        /// `sensor_bad_count` medium periods in a row, or the ADC scan a
        /// control tick waits for never arrived.
        const SENSOR = 1 << 4;
        /// Bit 6. Torque is on in a mode that `refused_modes` holds.
        const CONFIG = 1 << 6;
        /// Bit 7. The `bus_deadman_ticks` countdown ran out.
        const DEADMAN = 1 << 7;
    }
}

/// The value of `fault_code`, the kind of the fault that latched last.
/// Each kind but [`None`](Self::None) is the fault of one bit of
/// [`FaultFlags`], and [`flag`](Self::flag) gives that bit. Codes 6 and 8
/// are unassigned.
#[repr(u8)]
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Default, Enum)]
pub enum FaultCode {
    /// No fault latched since the acknowledgement.
    #[default]
    None = 0,
    /// The fault of [`FaultFlags::OVER_CURRENT`].
    OverCurrent = 1,
    /// The fault of [`FaultFlags::OVER_TEMP`].
    OverTemp = 2,
    /// The fault of [`FaultFlags::STALL`].
    Stall = 3,
    /// The fault of [`FaultFlags::POSITION_ERROR`].
    PositionError = 4,
    /// The fault of [`FaultFlags::SENSOR`].
    Sensor = 5,
    /// The fault of [`FaultFlags::CONFIG`].
    Config = 7,
    /// The fault of [`FaultFlags::DEADMAN`].
    Deadman = 9,
}

impl FaultCode {
    /// Every kind, in code order.
    pub const ALL: [Self; 8] = [
        Self::None,
        Self::OverCurrent,
        Self::OverTemp,
        Self::Stall,
        Self::PositionError,
        Self::Sensor,
        Self::Config,
        Self::Deadman,
    ];

    /// Returns the kind with the code `code`, or `None` for a code that is
    /// not assigned.
    pub const fn from_u8(code: u8) -> Option<Self> {
        Some(match code {
            0 => Self::None,
            1 => Self::OverCurrent,
            2 => Self::OverTemp,
            3 => Self::Stall,
            4 => Self::PositionError,
            5 => Self::Sensor,
            7 => Self::Config,
            9 => Self::Deadman,
            _ => return None,
        })
    }

    /// Returns the `fault_flags` bit of this kind, empty for
    /// [`None`](Self::None).
    pub const fn flag(self) -> FaultFlags {
        match self {
            Self::None => FaultFlags::empty(),
            Self::OverCurrent => FaultFlags::OVER_CURRENT,
            Self::OverTemp => FaultFlags::OVER_TEMP,
            Self::Stall => FaultFlags::STALL,
            Self::PositionError => FaultFlags::POSITION_ERROR,
            Self::Sensor => FaultFlags::SENSOR,
            Self::Config => FaultFlags::CONFIG,
            Self::Deadman => FaultFlags::DEADMAN,
        }
    }
}

impl TryFrom<u8> for FaultCode {
    type Error = UnknownCode;

    /// Returns the kind with the code `code`.
    ///
    /// # Errors
    ///
    /// Returns [`UnknownCode`] for a code that is not assigned.
    #[inline]
    fn try_from(code: u8) -> Result<Self, UnknownCode> {
        Self::from_u8(code).ok_or(UnknownCode(code))
    }
}

impl From<FaultCode> for u8 {
    #[inline]
    fn from(kind: FaultCode) -> u8 {
        kind as u8
    }
}

/// The error of a `TryFrom<u8>` of this module for a byte that is no code.
/// It holds the byte.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct UnknownCode(pub u8);

impl core::fmt::Display for UnknownCode {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "fault code {} is not assigned", self.0)
    }
}

impl core::error::Error for UnknownCode {}

/// The bits of `status_flags`, the state of the saved images. Bits 3 to 7
/// are reserved.
#[derive(Copy, Clone, PartialEq, Eq, Hash, Default, Flags)]
pub struct StatusFlags(u8);

bitflags! {
    impl StatusFlags: u8 {
        /// Bit 0. Since boot or the last SAVE, a committed write covered a
        /// byte of CONFIG, CALIB or PROFILE, an ASSIGN set the ID, or a
        /// position table STORE or COMMIT ran. A write of the value already
        /// there sets it too.
        const UNSAVED = 1 << 0;
        /// Bit 1. Boot loaded no CONFIG image, because the slots were blank,
        /// unreadable or of another layout, so the board's defaults run.
        const CONFIG_DEFAULTS = 1 << 1;
        /// Bit 2. Boot loaded no CALIB image, so the class defaults and the
        /// identity position table run.
        const CALIB_DEFAULTS = 1 << 2;
    }
}

impl StatusFlags {
    /// The bits a successful SAVE clears, all three. After it the table in
    /// RAM is the one stored, and the one the next boot loads.
    pub const SAVE_CLEARS: Self = Self::all();
}

/// A set of [`Mode`]s, one bit per mode at `1 << mode`. It is the type of
/// `refused_modes`.
#[derive(Copy, Clone, PartialEq, Eq, Hash, Default, Flags)]
pub struct ModeSet(u8);

bitflags! {
    impl ModeSet: u8 {
        /// Bit 0, [`Mode::OpenLoop`].
        const OPEN_LOOP = 1 << Mode::OpenLoop as u8;
        /// Bit 1, [`Mode::Current`].
        const CURRENT = 1 << Mode::Current as u8;
        /// Bit 2, [`Mode::Velocity`].
        const VELOCITY = 1 << Mode::Velocity as u8;
        /// Bit 3, [`Mode::Position`].
        const POSITION = 1 << Mode::Position as u8;
    }
}

impl ModeSet {
    /// Returns the set that holds `mode` alone.
    pub const fn of(mode: Mode) -> Self {
        Self::from_bits_retain(1 << mode as u8)
    }

    /// Returns `true` when the set holds `mode`.
    pub const fn holds(self, mode: Mode) -> bool {
        self.contains(Self::of(mode))
    }
}

/// The bits of `limit_flags`, the limits that hold the command back. The
/// constants carry the names the firmware gives the bits.
///
/// With neither [`RAIL`](Self::RAIL) nor [`GOAL`](Self::GOAL) set, the cap
/// `current_limit_counts` is the lowest of the three ceilings. A tie
/// between the rail fold and the goal under the cap sets both. A press
/// fold ([`YIELD`](Self::YIELD)) can hold `i_lim_counts` lower still.
#[derive(Copy, Clone, PartialEq, Eq, Hash, Default, Flags)]
pub struct LimitFlags(u8);

bitflags! {
    impl LimitFlags: u8 {
        /// Bit 0. The command sat at the current ceiling. In OpenLoop the
        /// duty ceiling held the duty under the goal, and in the closed
        /// loops the current reference sat at `i_lim_counts`.
        const CEILING = 1 << 0;
        /// Bit 1. A press or a collision folded the limit to
        /// `yield_current_counts`.
        const YIELD = 1 << 1;
        /// Bit 2. A soft limit, or a physical limit while the soft limits
        /// are off, closed the side of the band toward it.
        const ENDSTOP = 1 << 2;
        /// Bit 3. The `stall_permit` lease is live.
        const PERMIT = 1 << 3;
        /// Bit 4. In Current mode, the fold under `speed_ceiling_cps` sits
        /// under the composed limit.
        const SPEED = 1 << 4;
        /// Bit 5. `current_limit_counts` or `speed_ceiling_cps` is 0, so
        /// every closed-loop mode is refused.
        const UNSET = 1 << 5;
        /// Bit 6. The rail fold binds under the cap.
        const RAIL = 1 << 6;
        /// Bit 7. `goal_current` binds under the cap.
        const GOAL = 1 << 7;
    }
}

/// The bits of `tick_flags`, written every control tick.
#[derive(Copy, Clone, PartialEq, Eq, Hash, Default, Flags)]
pub struct TickFlags(u16);

bitflags! {
    impl TickFlags: u16 {
        /// Bit 0. The shunt read the window `duty_ticks` drove, so
        /// `i_tick_counts` is fresh and not held.
        const I_VALID = 1 << 0;
        /// Bit 1. A fault is latched.
        const FAULT = 1 << 1;
        /// Bit 2. The terminal taps read the window, so `vdiff_counts` is
        /// fresh.
        const V_VALID = 1 << 2;
    }
}

/// `t_winding_cc` while no NTC curve is set (`therm_flags` bit 0). It is
/// under every cutoff, so it never latches the overtemperature fault.
pub const T_WINDING_UNSET_CC: i16 = i16::MIN;

/// `t_winding_cc` on an NTC fault (`therm_flags` bit 1). It is at or over
/// every cutoff, so it latches the overtemperature fault.
pub const T_WINDING_NTC_FAULT_CC: i16 = i16::MAX;

/// The bits of `therm_flags`, the state of the winding estimate. Bits 2 to
/// 7 are reserved and 0.
#[derive(Copy, Clone, PartialEq, Eq, Hash, Default, Flags)]
pub struct ThermFlags(u8);

bitflags! {
    impl ThermFlags: u8 {
        /// Bit 0. No NTC curve is set (`ntc_k1_q88` is 0). `t_winding_cc`
        /// then reads [`T_WINDING_UNSET_CC`].
        const UNSET = 1 << 0;
        /// Bit 1. The NTC reads within 8 counts of a rail, with or without a
        /// curve, or the curve gives a temperature outside -40.00 C to
        /// 150.00 C. `t_winding_cc` then reads [`T_WINDING_NTC_FAULT_CC`].
        const NTC_FAULT = 1 << 1;
    }
}

flags_debug!(
    FaultFlags,
    StatusFlags,
    ModeSet,
    LimitFlags,
    TickFlags,
    ThermFlags
);

/// The TELEMETRY common block, at the front of the region. A host clears a
/// counter by writing 0. The firmware adds to a counter without a lock, so
/// a clear that meets an update can lose one of the two.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct TelemetryCommon {
    /// The alarm register (protocol sec 4.3), one bit per latched fault. A
    /// host reads it when a status has ALERT set. Any set bit turns the
    /// drive off. The `torque_enable` edge from false to true is the only
    /// acknowledgement. It clears every bit, and a condition still present
    /// latches again.
    #[ct_field(access = ro)]
    pub fault_flags: FaultFlags,
    /// The state of the saved images. A successful SAVE clears every bit.
    #[ct_field(access = ro)]
    pub status_flags: StatusFlags,
    /// The clock trim the servo has applied (protocol sec 8.3), in signed
    /// trim steps of the chip from its factory setting. Positive is
    /// slower. It is not saved.
    #[ct_field(access = ro)]
    pub trim_steps: i8,
    /// Reserved.
    #[ct_field(skip)]
    pub _rsvd_align: u8,
    /// Frames dropped for a bad CRC.
    #[ct_field(access = rw)]
    pub crc_fail_count: u32,
    /// Frames dropped for bad framing.
    #[ct_field(access = rw)]
    pub framing_drop_count: u32,
    /// Reserved, room for more common registers.
    #[ct_field(skip)]
    pub _rsvd_tail: [u8; 20],
}

/// The state a user checks first: the active mode, the fault code, the
/// refused modes and the limit flags.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct TelemetryState {
    /// The [`Mode`] value the servo read from `mode` at
    /// its last medium period, torque on or off. An image built for
    /// experiments always reads `OpenLoop`.
    #[ct_field(access = ro)]
    pub mode_active: u8,
    /// The kind of the fault that latched last since the acknowledgement,
    /// or [`FaultCode::None`]. A fault whose bit is already set does not
    /// change it.
    #[ct_field(access = ro)]
    pub fault_code: FaultCode,
    /// The modes the servo refuses now. It follows a write that changes
    /// it within a medium period, torque on or off. The experiment image
    /// refuses nothing and reads empty.
    ///
    /// - Velocity and Position are refused while `ke_vpc_q412` or
    ///   `recip_ke_q610` is 0.
    /// - Current, Velocity and Position are refused while
    ///   `current_limit_counts` or `speed_ceiling_cps` is 0.
    /// - OpenLoop is never refused.
    #[ct_field(access = ro)]
    pub refused_modes: ModeSet,
    /// Which limit holds the command back, one bit per reason. Empty is
    /// none. It is updated every medium period, torque on or off.
    #[ct_field(access = ro)]
    pub limit_flags: LimitFlags,
}

/// The samples of one control tick, in counts. All of its fields belong to
/// the same tick, which `sample_tick` numbers, so a TEL row (protocol
/// sec 4.4) that takes its fields from this block is consistent. The ADC
/// writes its two scans of a PWM period into the front of the block, one
/// at the trough of the PWM counter and one at the crest. `_scan` is where
/// the raw scans arrive, and it is not a field.
#[repr(C)]
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Block)]
pub struct TelemetryTick {
    /// Where the ADC's DMA writes the raw scans. It is not a field.
    #[ct_field(skip)]
    pub _scan: [u16; 9],
    /// The position sensor's raw ADC code at the crest of the PWM
    /// counter. It is neither linearized nor corrected for a wide code.
    #[ct_field(access = ro)]
    pub pos: u16,
    /// Direct supply divider tap (the rail `vbus_counts` derives from).
    #[ct_field(access = ro)]
    pub vbus_raw: u16,
    /// NTC divider tap.
    #[ct_field(access = ro)]
    pub ntc_raw: u16,
    /// The shunt at the crest of the PWM counter.
    #[ct_field(access = ro)]
    pub current_raw: u16,
    /// The A terminal's tap at the crest of the PWM counter, raw ADC
    /// counts.
    #[ct_field(access = ro)]
    pub vmotor_a: u16,
    /// The B terminal's tap at the crest of the PWM counter, raw ADC
    /// counts.
    #[ct_field(access = ro)]
    pub vmotor_b: u16,
    /// The PWM compare width the window measured was driven at, negative
    /// in reverse. Full scale is CALIB `pwm_period_ticks`.
    #[ct_field(access = ro)]
    pub duty_ticks: i16,
    /// The shunt in the trough of the PWM counter, raw ADC counts.
    #[ct_field(access = ro)]
    pub current_trough: u16,
    /// The winding's current, signed. It is the shunt sample of the drive
    /// window with the bias taken off, the settle gain applied and the
    /// window term taken off. It is 0 from the first tick nothing drives.
    /// Through a window the shunt cannot read, it holds its value in
    /// OpenLoop and is the current reference in the closed-loop modes.
    #[ct_field(access = ro)]
    pub i_tick_counts: i16,
    /// Drive-window `va - vb`, logical sign, held through windows the
    /// terminal taps cannot read.
    #[ct_field(access = ro)]
    pub vdiff_counts: i16,
    /// The A terminal's tap in the trough of the PWM counter, raw ADC
    /// counts.
    #[ct_field(access = ro)]
    pub vmotor_a_trough: u16,
    /// The B terminal's tap in the trough of the PWM counter, raw ADC
    /// counts.
    #[ct_field(access = ro)]
    pub vmotor_b_trough: u16,
    /// Whether the shunt window was read, a fault is latched and the
    /// terminal window was read.
    #[ct_field(access = ro)]
    pub tick_flags: TickFlags,
    /// The count of control ticks that ran since boot. It wraps, and it
    /// does not count while a shunt capture runs. Its low 16 bits are the
    /// `tick` of a TEL frame (protocol sec 4.4).
    #[ct_field(access = ro)]
    pub sample_tick: u32,
}

/// The estimates, in counts, updated every medium period.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct TelemetryEstimates {
    /// The fused position in position counts, Q16.
    #[ct_field(access = ro)]
    pub theta_hat_q16: i32,
    /// The velocity loop's feedback in counts per second, Q16. It is the
    /// position observer's speed plus the fast part of the back-EMF
    /// speed.
    #[ct_field(access = ro)]
    pub omega_hat_q16: i32,
    /// Disturbance-torque estimate, current counts.
    #[ct_field(access = ro)]
    pub tau_d_counts: i16,
    /// Effective current ceiling after limit folds.
    #[ct_field(access = ro)]
    pub i_lim_counts: u16,
    /// The supply rail in vcounts, the scale of the motor-terminal taps.
    /// It is `vbus_raw` taken through the two dividers onto that scale and
    /// averaged with a weight of 1/8 per medium period.
    #[ct_field(access = ro)]
    pub vbus_counts: u16,
    /// The winding estimate in hundredths of a degree: the board NTC plus
    /// the rise on the two heat nodes. It reads [`T_WINDING_UNSET_CC`]
    /// while no NTC curve is set (`therm_flags` bit 0), and
    /// [`T_WINDING_NTC_FAULT_CC`] on a railed NTC or a reading outside the
    /// band (bit 1).
    #[ct_field(access = ro)]
    pub t_winding_cc: i16,
    /// The board NTC as the firmware converts it, centi-C: the winding
    /// estimate's base.
    #[ct_field(access = ro)]
    pub t_ntc_cc: i16,
    /// The state of the winding estimate.
    #[ct_field(access = ro)]
    pub therm_flags: ThermFlags,
    /// 1 when a back-EMF measurement fed the velocity loop's speed this
    /// period, and `omega_bemf_cps` is that measurement. 0 when there was
    /// none.
    #[ct_field(access = ro)]
    pub omega_hat_src: u8,
    /// The back-EMF speed in whole counts per second. 0 while there is
    /// none, and `omega_hat_src` then reads 0.
    #[ct_field(access = ro)]
    pub omega_bemf_cps: i16,
    /// The winding resistance the control loops use, in vcounts per
    /// ccount, Q4.12. It is CALIB `r_q12` raised along copper's slope by
    /// the winding estimate's rise over the NTC. It comes from the heat
    /// model and is not a measurement. It is `r_q12` itself with no heat,
    /// with no NTC curve and on an NTC fault, and 0 for a winding that was
    /// never identified.
    #[ct_field(access = ro)]
    pub r_hat_q12: u16,
}

/// The references the raw frame is read against.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct TelemetryRefs {
    /// The output of the current sense at zero current, in raw ADC
    /// counts. It starts as the measurement at boot and is then tracked
    /// while the shunt carries no current.
    #[ct_field(access = ro)]
    pub current_bias_counts: u16,
    /// The motor-terminal divider bias measured at boot, in raw ADC counts.
    /// A terminal tap reads it while the driver is off and its terminal
    /// floats. It is `vmotor_bias_nom_counts` when the boot measurement
    /// fails.
    #[ct_field(access = ro)]
    pub vmotor_bias_counts: u16,
    /// The chip's 1.2 V internal reference, counted against VDD, which is
    /// the ADC reference: VDD = 1.2 V x 4096 / vref_raw. It is read once at
    /// boot. 0 is no reading.
    #[ct_field(access = ro)]
    pub vref_raw: u16,
    /// The smallest duty whose drive window the shunt can read, Q15. 0
    /// until the firmware's first control tick.
    #[ct_field(access = ro)]
    pub window_floor_q15: u16,
    /// The smallest duty whose drive window the terminal taps can read,
    /// Q15. A drive that needs `vdiff_counts` runs at or above the higher
    /// of the two floors.
    #[ct_field(access = ro)]
    pub window_v_floor_q15: u16,
}

/// The servo's health. A host clears a counter by writing 0, as in
/// [`TelemetryCommon`].
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct TelemetryHealth {
    /// The mean share of the control period that the tick interrupt took
    /// over the last 4000 ticks, Q15. 32768 is the whole period.
    #[ct_field(access = ro)]
    pub tick_load_mean_q15: u16,
    /// Control ticks whose interrupt took longer than one period. Updated
    /// every 20 ticks. Wraps.
    #[ct_field(access = rw)]
    pub tick_over_count: u16,
    /// Control ticks that never ran, because the tick before was still
    /// running or a SAVE stalled the chip. One hold-off counts at most 16,
    /// however long it lasts. Updated every 20 ticks. Wraps.
    #[ct_field(access = rw)]
    pub tick_lost_count: u16,
    /// Control ticks whose motor command reached the PWM timer late, so
    /// one pulse was split between two commands and its window read no
    /// current. Wraps.
    #[ct_field(access = rw)]
    pub write_late_count: u16,
    /// TEL stream rows dropped because both stream buffers were waiting for
    /// the wire. Wraps.
    #[ct_field(access = rw)]
    pub tel_drop_count: u16,
    /// Smallest free stack seen since boot, bytes.
    #[ct_field(access = ro)]
    pub stack_free_min: u16,
}

/// The velocity loop's reference in the units of `omega_hat_q16`, for the
/// loop-margin stimulus. Only a firmware image built for loop-margin tests
/// writes it. It reads 0 on every other image.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct TelemetryInject {
    /// The reference, in counts per second, Q16.
    #[ct_field(access = ro)]
    pub bench_omega_ref_q16: i32,
}

/// The TELEMETRY region.
#[repr(C)]
#[derive(Debug, Section)]
#[ct_section(base = crate::table::TELEMETRY_BASE_ADDR, size = crate::table::TELEMETRY_REGION_SIZE)]
pub struct TelemetryRegs {
    /// The common block.
    pub common: TelemetryCommon,
    /// The state block.
    pub state: TelemetryState,
    /// The estimates.
    pub estimates: TelemetryEstimates,
    /// The samples of one control tick.
    pub tick: TelemetryTick,
    /// The references.
    pub refs: TelemetryRefs,
    /// The health counters.
    pub health: TelemetryHealth,
    /// Reserved.
    #[ct_section(skip)]
    pub _rsvd_align: [u8; 2],
    /// The loop-margin reference.
    pub inject: TelemetryInject,
    /// Reserved.
    #[ct_section(skip)]
    pub _rsvd_tail: [u8; 56],
}
