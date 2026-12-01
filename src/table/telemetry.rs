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
    /// The alarm register (protocol sec 4.3), one bit per latched fault. A
    /// host reads it when a status has ALERT set. Any set bit turns the
    /// drive off. The `torque_enable` edge from false to true is the only
    /// acknowledgement. It clears every bit, and a condition still present
    /// latches again. The bits, by their names in the firmware:
    ///
    /// - bit 0 `BIT_OVER_CURRENT`: the current read over `oc_trip_counts`
    ///   in size for `oc_trip_ticks` readings in a row.
    /// - bit 1 `BIT_OVER_TEMP`: `t_winding_cc` read `cutoff_cc` or more.
    /// - bit 2 `BIT_STALL`: a press or a collision under
    ///   [`StallResponse::Fault`](crate::table::StallResponse::Fault).
    /// - bit 3 `BIT_POSITION_ERROR`: in Position, the profile and the
    ///   position estimate were more than `pos_error_counts` apart, in
    ///   either direction, for `pos_error_time_ticks`.
    /// - bit 4 `BIT_SENSOR`: the raw position jumped by more than
    ///   `sensor_delta_max` on `sensor_bad_count` medium periods in a row,
    ///   or the ADC scan a control tick waits for never arrived.
    /// - bit 5: unassigned.
    /// - bit 6 `BIT_CONFIG`: torque is on in a mode `refused_modes` holds.
    /// - bit 7 `BIT_DEADMAN`: the `bus_deadman_ticks` countdown ran out.
    #[ct_field(access = ro)]
    pub fault_flags: u8,
    /// The `STATUS_FLAG_*` bits:
    ///
    /// - bit 0 [`STATUS_FLAG_UNSAVED`]: since boot or the last SAVE, a
    ///   committed write covered a byte of CONFIG, CALIB or PROFILE, an
    ///   ASSIGN set the ID, or a position table STORE or COMMIT ran. A
    ///   write of the value already there sets it too.
    /// - bit 1 [`STATUS_FLAG_CONFIG_DEFAULTS`]: boot loaded no CONFIG
    ///   image.
    /// - bit 2 [`STATUS_FLAG_CALIB_DEFAULTS`]: boot loaded no CALIB image.
    /// - bits 3 to 7: reserved.
    ///
    /// A successful SAVE clears all three.
    #[ct_field(access = ro)]
    pub status_flags: u8,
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
    /// The [`Mode`](crate::table::Mode) value the servo read from `mode` at
    /// its last medium period, torque on or off. An image built for
    /// experiments always reads `OpenLoop`.
    #[ct_field(access = ro)]
    pub mode_active: u8,
    /// The kind of the fault that latched last since the acknowledgement,
    /// or 0. A fault whose bit is already set does not change it. The
    /// codes, by their names in the firmware:
    ///
    /// - 0 `CODE_NONE`: no fault.
    /// - 1 `CODE_OVER_CURRENT`, 2 `CODE_OVER_TEMP`, 3 `CODE_STALL`,
    ///   4 `CODE_POSITION_ERROR`, 5 `CODE_SENSOR`: the fault of
    ///   `fault_flags` bit 0 to 4.
    /// - 7 `CODE_CONFIG`: the fault of bit 6.
    /// - 9 `CODE_DEADMAN`: the fault of bit 7.
    ///
    /// Codes 6 and 8 are unassigned.
    #[ct_field(access = ro)]
    pub fault_code: u8,
    /// The modes the servo refuses now, one bit per
    /// [`Mode`](crate::table::Mode) at `1 << mode`. It follows a write that
    /// changes it within a medium period, torque on or off. The experiment
    /// image refuses nothing and reads 0.
    ///
    /// - bits 2 and 3 (Velocity, Position): `ke_vpc_q412` or
    ///   `recip_ke_q610` is 0.
    /// - bits 1 to 3 (Current, Velocity, Position): `current_limit_counts`
    ///   or `speed_ceiling_cps` is 0.
    /// - bit 0 (OpenLoop) is never set.
    #[ct_field(access = ro)]
    pub refused_modes: u8,
    /// Which limit holds the command back, one bit per reason. 0 is none.
    /// It is updated every medium period, torque on or off. The bits, by
    /// their names in the firmware:
    ///
    /// - bit 0 `CEILING`: the command sat at the current ceiling. In
    ///   OpenLoop the duty ceiling held the duty under the goal, and in
    ///   the closed loops the current reference sat at `i_lim_counts`.
    /// - bit 1 `YIELD`: a press or a collision folded the limit to
    ///   `yield_current_counts`.
    /// - bit 2 `ENDSTOP`: a soft limit, or a physical limit while the soft
    ///   limits are off, closed the side of the band toward it.
    /// - bit 3 `PERMIT`: the `stall_permit` lease is live.
    /// - bit 4 `SPEED`: in Current mode, the fold under
    ///   `speed_ceiling_cps` sits under the composed limit.
    /// - bit 5 `UNSET`: `current_limit_counts` or `speed_ceiling_cps` is 0,
    ///   so every closed-loop mode is refused.
    /// - bit 6 `RAIL`: the rail fold binds under the cap.
    /// - bit 7 `GOAL`: `goal_current` binds under the cap.
    ///
    /// With neither bit 6 nor bit 7 set, the cap `current_limit_counts` is
    /// the lowest of the three ceilings. A tie between the rail fold and
    /// the goal under the cap sets both. A press fold (bit 1) can hold
    /// `i_lim_counts` lower still.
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
    /// [`tick_flag`] bits: the shunt window was read, a fault is
    /// latched, the terminal window was read.
    #[ct_field(access = ro)]
    pub tick_flags: u16,
    /// The count of control ticks that ran since boot. It wraps, and it
    /// does not count while a shunt capture runs. Its low 16 bits are the
    /// `tick` of a TEL frame (protocol sec 4.4).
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
    /// The supply rail in vcounts, the scale of the motor-terminal taps.
    /// It is `vbus_raw` taken through the two dividers onto that scale and
    /// averaged with a weight of 1/8 per medium period.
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
    /// The state of the winding estimate:
    ///
    /// - bit 0 `UNSET`: no NTC curve is set (`ntc_k1_q88` is 0).
    ///   `t_winding_cc` then reads `i16::MIN`.
    /// - bit 1 `NTC_FAULT`: the NTC reads within 8 counts of a rail, with
    ///   or without a curve, or the curve gives a temperature outside
    ///   -40.00 C to 150.00 C.
    /// - bits 2 to 7: reserved and 0.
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
