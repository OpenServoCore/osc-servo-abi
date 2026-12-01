//! The CALIB region: what identification learned about the motor and the
//! sensors, and the board's facts.

use control_table::{Block, Section};

/// The position sensor's mechanical stops in raw ADC counts. They are the
/// ends of the angle map ([`CalibKinematics`]) and the range a position
/// table is checked against.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct CalibPot {
    pub raw_min: u16,
    pub raw_max: u16,
}

/// What identification learned about the motor, in the form the firmware
/// uses.
///
/// - `r_q12` is the winding's resistance at 25.00 C, in vcounts per ccount,
///   Q4.12. 0 is never measured. A host converts its measurement to
///   25.00 C along copper's slope, with the board NTC's reading.
/// - `ke_vpc_q412` is Ke in vcounts per count per second, Q4.12, and
///   `recip_ke_q610` is its reciprocal in counts per second per vcount,
///   Q6.10. A host writes both, because the servo's chip has no divide
///   instruction. A small hobby servo is near 0.28 vcounts per count per
///   second, stored as about 1150.
/// - `b_i_q313` is the observer's current gain, Ts / J included, Q3.13.
/// - `fric_fc_counts` is the Coulomb friction in ccounts and
///   `fric_fv_q016` the viscous friction, Q0.16. The firmware uses them as
///   the drag in its observer and as the velocity loop's feedforward. The
///   Coulomb level is also the load past which the position hold keeps its
///   current.
/// - `r_brush_q12` is the resistance of the spinning brushes to a change
///   in current, beyond the winding's. It is in the units of `r_q12`, at
///   most `r_q12`, and not raised with temperature. `brush_cps` is the
///   speed it was identified at, where its weight is full. A size of 0, or
///   a speed too low for the firmware to use, turns the term off.
/// - `g_window_q016` is the motor's loss conductance across its
///   inductance, in ccounts per vcount, Q0.16. 0 turns the term off, and
///   so does an `r_q12` of 0 or a product `g_window_q016 x r_q12` over
///   2^25.
/// - `ke_uvs_per_rad`, Ke in microvolt seconds per radian, and
///   `fric_breakaway_counts`, the breakaway friction in ccounts, are
///   identification's record. The firmware never reads them.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct CalibMotor {
    pub r_q12: u16,
    pub ke_uvs_per_rad: u16,
    pub ke_vpc_q412: u16,
    pub recip_ke_q610: u16,
    pub b_i_q313: u16,
    pub fric_fc_counts: u16,
    pub fric_fv_q016: u16,
    pub fric_breakaway_counts: u16,
    #[ct_field(le = &addr::motor::R_Q12)]
    pub r_brush_q12: u16,
    pub brush_cps: u16,
    pub g_window_q016: u16,
    /// Reserved, so that the next block starts on a 4-byte boundary.
    #[ct_field(skip)]
    pub _rsvd_align: u16,
}

/// The scale between counts and angle, and the gearing. It is for hosts,
/// and the firmware never reads it. The two angles are in hundredths of a
/// degree at the stops `raw_min` and `raw_max`, which are also the
/// physical limits in CONFIG. 0 is the servo's center, so `angle_min_cdeg`
/// is not 0. `gear_ratio_centi` is motor turns per output turn, times 100.
/// All 0 is unset.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct CalibKinematics {
    pub angle_min_cdeg: i16,
    pub angle_max_cdeg: i16,
    pub gear_ratio_centi: u16,
}

/// The constants of the winding estimate, written by a host for each servo
/// and board.
///
/// `th_rise_q016` is the rotor node's rise over the board NTC per count
/// squared of its heat, and `th_rise2_q016` is the body node's. Both are in
/// hundredths of a degree, Q0.16. Each is a thermal resistance times the
/// winding's resistance, in the board's ccounts. With the NTC on the motor
/// can the body gain is 0.
///
/// The other four are the board NTC's curve from counts to hundredths of a
/// degree, a quadratic about a reference point. A host derives it from the
/// NTC values in CALIB. With no curve there is no estimate, and
/// `t_winding_cc` reads `i16::MIN`, which is under every cutoff. A curve
/// with both gains at 0 reads the NTC alone.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct CalibThermal {
    pub th_rise_q016: u16,
    pub th_rise2_q016: u16,
    pub ntc_raw_ref: u16,
    pub ntc_t_ref_cc: i16,
    pub ntc_k1_q88: i16,
    pub ntc_k2_q24: u16,
}

/// The gear train's material, written by calibration for hosts to pick
/// limits from. The firmware never reads it. 0 is unknown, the state of a
/// servo that was never calibrated. 1 is plastic and 2 is metal.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct CalibGear {
    pub gear_class: u8,
}

/// The ADC's wide codes, written by calibration. Slot `k` belongs to the
/// code `(k << 8) | 0xff` on any channel. It holds half the span the
/// converter skips after that code, in Q4 counts. 0 is no wide code there.
/// See the [`adc`](crate::adc) module.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct CalibAdc {
    pub adc_wide_mid_q4: [u8; crate::adc::ADC_WIDE_SLOTS],
}

/// Where the board's NTC sits, the code of CALIB `ntc_site`. A register
/// value of 0 is no site.
#[repr(u8)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum NtcSite {
    /// In room air beside the bridge.
    Air = 1,
    /// On the motor can.
    Can = 2,
}

/// [`NtcSite`] as its code.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct CalibNtcSite {
    #[ct_field(access = ro)]
    pub ntc_site: u8,
}

/// The settle table's words in CALIB.
pub const SETTLE_WORDS: usize = 24;

/// The board's NTC: its pull-up, R25 and beta.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct CalibNtc {
    #[ct_field(access = ro)]
    pub ntc_pullup_ohm: u16,
    #[ct_field(access = ro)]
    pub ntc_r25_ohm: u16,
    #[ct_field(access = ro)]
    pub ntc_beta: u16,
}

/// The board's supply: VDD at the chip pin, the input drop at rest, and the
/// source a stall may sag the rail through.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct CalibSupply {
    #[ct_field(access = ro)]
    pub vdd_mv: u16,
    /// The drop from the supply connector to the rail across the input
    /// diode at rest, in mV, so a host can estimate the supply voltage from
    /// `vbus_raw`.
    #[ct_field(access = ro)]
    pub rail_drop_mv: u16,
    #[ct_field(access = ro)]
    pub rail_source_mohm: u16,
}

/// The board's current sense: the shunt, the amplifier gain times 1000, and
/// the overcurrent trip CONFIG is seeded from.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct CalibCurrentSense {
    #[ct_field(access = ro)]
    pub shunt_r_mohm: u16,
    #[ct_field(access = ro)]
    pub shunt_gain_milli: u16,
    #[ct_field(access = ro)]
    pub oc_trip_ma: u16,
    #[ct_field(access = ro)]
    pub oc_trip_us: u16,
}

/// The board's voltage sense: the rail and terminal divider legs, the VDD
/// divider that biases the terminals, and the bias it makes nominally. The
/// bias measured at boot is `vmotor_bias_counts` in TELEMETRY.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct CalibVoltageSense {
    #[ct_field(access = ro)]
    pub vbus_div_top_ohm: u16,
    #[ct_field(access = ro)]
    pub vbus_div_bot_ohm: u16,
    #[ct_field(access = ro)]
    pub vmotor_div_top_ohm: u16,
    #[ct_field(access = ro)]
    pub vmotor_div_bot_ohm: u16,
    #[ct_field(access = ro)]
    pub vmotor_bias_top_ohm: u16,
    #[ct_field(access = ro)]
    pub vmotor_bias_bot_ohm: u16,
    #[ct_field(access = ro)]
    pub vmotor_bias_nom_counts: u16,
}

/// The board's timing: the control tick rate, the PWM period in timer
/// ticks, the bridge's shortest pulse and the window floors in timer
/// ticks. The period is the full scale of `duty_ticks` and of the window
/// floors.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct CalibTiming {
    #[ct_field(access = ro)]
    pub tick_hz: u16,
    #[ct_field(access = ro)]
    pub pwm_period_ticks: u16,
    #[ct_field(access = ro)]
    pub bridge_min_ticks: u16,
    #[ct_field(access = ro)]
    pub i_window_min_ticks: u16,
    #[ct_field(access = ro)]
    pub v_window_min_ticks: u16,
}

/// The board's settle table, 0 past its last band, and its
/// characterization. Both are published for hosts, and the firmware reads
/// none of it.
#[repr(C)]
#[derive(Copy, Clone, Debug, PartialEq, Eq, Block)]
pub struct CalibCharacterization {
    #[ct_field(access = ro)]
    pub i_settle_start_ticks: u16,
    #[ct_field(access = ro)]
    pub i_settle_q15: [u16; SETTLE_WORDS],
    #[ct_field(access = ro)]
    pub window_scale_q15: u16,
    #[ct_field(access = ro)]
    pub terminal_offset_q4: i16,
    #[ct_field(access = ro)]
    pub brake_loop_mohm: u16,
    #[ct_field(access = ro)]
    pub crest_sample_ticks: u16,
    #[ct_field(access = ro)]
    pub shunt_on_lag_q4: u16,
    #[ct_field(access = ro)]
    pub tap_on_lag_q4: u16,
    #[ct_field(access = ro)]
    pub off_lag_q4: u16,
    #[ct_field(access = ro)]
    pub shunt_settle_q4: u16,
}

/// The CALIB region. A write to the calibration is always allowed and
/// changes the live table only, until MGMT SAVE stores it (protocol
/// sec 8.4).
#[repr(C)]
#[derive(Debug, Section)]
#[ct_section(
    base = crate::table::CALIB_BASE_ADDR,
    size = crate::table::CALIB_REGION_SIZE,
)]
pub struct CalibRegs {
    pub motor: CalibMotor,
    pub thermal: CalibThermal,
    pub pot: CalibPot,
    pub kinematics: CalibKinematics,
    pub gear: CalibGear,
    pub adc: CalibAdc,
    pub ntc_site: CalibNtcSite,
    pub ntc: CalibNtc,
    pub supply: CalibSupply,
    pub current_sense: CalibCurrentSense,
    pub voltage_sense: CalibVoltageSense,
    pub timing: CalibTiming,
    pub characterization: CalibCharacterization,
    #[ct_section(skip)]
    pub _rsvd_tail: [u8; 82],
}
