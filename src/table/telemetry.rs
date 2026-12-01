//! The TELEMETRY region: the status block, the state, the estimates, the
//! samples of one tick and the servo's health.

use control_table::{Block, Section};

/// `status_flags` bit 0: unsaved, a persisted byte (CONFIG, PROFILE,
/// CALIB or the position table) modified since boot or the last SAVE.
pub const STATUS_FLAG_UNSAVED: u8 = 1 << 0;
/// `status_flags` bit 1: boot loaded no CONFIG image (blank, unreadable
/// or of another layout), so the board's defaults run.
pub const STATUS_FLAG_CONFIG_DEFAULTS: u8 = 1 << 1;
/// `status_flags` bit 2: boot loaded no CALIB image, so the class
/// defaults and the identity position table run.
pub const STATUS_FLAG_CALIB_DEFAULTS: u8 = 1 << 2;
/// The bits a successful SAVE clears. After it the table in RAM is the one
/// stored, and the one the next boot loads.
pub const STATUS_SAVE_CLEARS: u8 =
    STATUS_FLAG_UNSAVED | STATUS_FLAG_CONFIG_DEFAULTS | STATUS_FLAG_CALIB_DEFAULTS;

/// The TELEMETRY common block, at the front of the region. A host clears a
/// counter by writing 0. The firmware adds to a counter without a lock, so
/// a clear that meets an update can lose one of the two.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct TelemetryCommon {
    /// The alarm register (protocol sec 4.3). A host reads it when a
    /// status has ALERT set.
    #[ct_field(access = ro)]
    pub fault_flags: u8,
    /// The `STATUS_FLAG_*` bits. Bit 0 is set when a committed write
    /// changes CONFIG, CALIB or PROFILE, or a position table store or
    /// commit runs. Bits 1 and 2 say that boot loaded no CONFIG image and
    /// no CALIB image. A successful SAVE clears all three. Bits 3 to 7 are
    /// reserved.
    #[ct_field(access = ro)]
    pub status_flags: u8,
    /// The clock trim the servo has applied (protocol sec 8.3), in signed
    /// trim steps of the chip from its factory setting. Positive is
    /// slower. It is not saved.
    #[ct_field(access = ro)]
    pub trim_steps: i8,
    #[ct_field(skip)]
    pub _rsvd_align: u8,
    /// Frames dropped for a bad CRC.
    #[ct_field(access = rw)]
    pub crc_fail_count: u32,
    /// Frames dropped for bad framing.
    #[ct_field(access = rw)]
    pub framing_drop_count: u32,
    #[ct_field(skip)]
    pub _rsvd_tail: [u8; 20],
}

/// The state a user checks first: the active mode, the fault code, the
/// refused modes and the limit flags.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct TelemetryState {
    #[ct_field(access = ro)]
    pub mode_active: u8,
    #[ct_field(access = ro)]
    pub fault_code: u8,
    /// The modes the servo refuses now, one bit per
    /// [`Mode`](crate::table::Mode) at `1 << mode`. It follows a write that
    /// changes it within a medium period, torque on or off. The experiment
    /// image refuses nothing and reads 0.
    #[ct_field(access = ro)]
    pub refused_modes: u8,
    /// Which limit holds the command back, one bit per reason. 0 is none.
    /// It is updated every medium period.
    #[ct_field(access = ro)]
    pub limit_flags: u8,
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
    #[ct_field(skip)]
    pub _scan: [u16; 9],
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
    #[ct_field(access = ro)]
    pub vmotor_a: u16,
    #[ct_field(access = ro)]
    pub vmotor_b: u16,
    /// The PWM compare width the window measured was driven at, negative
    /// in reverse. Full scale is CALIB `pwm_period_ticks`.
    #[ct_field(access = ro)]
    pub duty_ticks: i16,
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
    #[ct_field(access = ro)]
    pub vmotor_a_trough: u16,
    #[ct_field(access = ro)]
    pub vmotor_b_trough: u16,
    /// [`tick_flag`] bits: the shunt window was read, a fault is
    /// latched, the terminal window was read.
    #[ct_field(access = ro)]
    pub tick_flags: u16,
    #[ct_field(access = ro)]
    pub sample_tick: u32,
}

/// `TelemetryTick::tick_flags` bits, written every tick.
pub mod tick_flag {
    /// The shunt read the window `duty_ticks` drove: `i_tick_counts` is
    /// fresh, not held.
    pub const I_VALID: u16 = 1 << 0;
    /// A fault is latched.
    pub const FAULT: u16 = 1 << 1;
    /// The terminal taps read the window: `vdiff_counts` is fresh.
    pub const V_VALID: u16 = 1 << 2;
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
    #[ct_field(access = ro)]
    pub vbus_counts: u16,
    /// The winding estimate in hundredths of a degree: the board NTC plus
    /// the rise on the two heat nodes. It reads `i16::MIN` while no NTC
    /// curve is set (`therm_flags` bit 0), and `i16::MAX` on a railed NTC
    /// or a reading outside the band (bit 1).
    #[ct_field(access = ro)]
    pub t_winding_cc: i16,
    /// The board NTC as the firmware converts it, centi-C: the winding
    /// estimate's base.
    #[ct_field(access = ro)]
    pub t_ntc_cc: i16,
    /// Bit 0 is set while no NTC curve is set, and bit 1 on an NTC fault.
    /// Bits 2 to 7 are reserved and 0.
    #[ct_field(access = ro)]
    pub therm_flags: u8,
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
    /// The terminal taps read this with the rail at 0.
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
    /// running or a SAVE stalled the chip. Updated every 20 ticks. Wraps.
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
    #[ct_field(access = ro)]
    pub bench_omega_ref_q16: i32,
}

/// The TELEMETRY region.
#[repr(C)]
#[derive(Debug, Section)]
#[ct_section(base = crate::table::TELEMETRY_BASE_ADDR, size = crate::table::TELEMETRY_REGION_SIZE)]
pub struct TelemetryRegs {
    pub common: TelemetryCommon,
    pub state: TelemetryState,
    pub estimates: TelemetryEstimates,
    pub tick: TelemetryTick,
    pub refs: TelemetryRefs,
    pub health: TelemetryHealth,
    #[ct_section(skip)]
    pub _rsvd_align: [u8; 2],
    pub inject: TelemetryInject,
    #[ct_section(skip)]
    pub _rsvd_tail: [u8; 56],
}
