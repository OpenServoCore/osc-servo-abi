//! The CONFIG region: the bus settings, the travel, the limits and the loop
//! gains, with the defaults a servo boots with.

use control_table::{Block, Enum, Section};

/// The bound of a position goal in whole counts, on both sides of 0. The
/// soft limits' rule holds them inside it.
pub const GOAL_LIM_COUNTS: i32 = 1 << 13;

/// The highest speed a servo can be set to, in counts per second. It is the
/// bound of `speed_ceiling_cps`, and through it of `velocity_limit_cps`.
pub const VEL_CAP_CPS: u16 = 32767;

use crate::units::ms_ticks;

/// The response deadline a servo boots with, in microseconds (protocol
/// sec 6). The chain reclaim and the host's timeout use it. It is a bound
/// on the servo's turnaround and on the pauses inside its reply, and not
/// the time a reply takes.
pub const DEFAULT_RESPONSE_DEADLINE_US: u16 = 1000;

/// What a stall does. The table refuses any other byte.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Default, Enum)]
#[repr(u8)]
pub enum StallResponse {
    /// Latches the stall fault.
    #[default]
    Fault = 0,
    /// Folds the current limit to `yield_current_counts`.
    Yield = 1,
}

impl StallResponse {
    /// Every response, in code order.
    pub const ALL: [Self; 2] = [Self::Fault, Self::Yield];

    /// Returns the response with the code `code`, or `None` past 1.
    pub const fn from_u8(code: u8) -> Option<Self> {
        Some(match code {
            0 => Self::Fault,
            1 => Self::Yield,
            _ => return None,
        })
    }
}

impl TryFrom<u8> for StallResponse {
    type Error = UnknownCode;

    /// Returns the response with the code `code`.
    ///
    /// # Errors
    ///
    /// Returns [`UnknownCode`] unless `code` is 0 or 1.
    #[inline]
    fn try_from(code: u8) -> Result<Self, UnknownCode> {
        Self::from_u8(code).ok_or(UnknownCode(code))
    }
}

impl From<StallResponse> for u8 {
    #[inline]
    fn from(response: StallResponse) -> u8 {
        response as u8
    }
}

/// The error of a `TryFrom<u8>` of this module for a byte that is no code.
/// It holds the byte.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct UnknownCode(pub u8);

impl core::fmt::Display for UnknownCode {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "stall response {} is not 0 or 1", self.0)
    }
}

impl core::error::Error for UnknownCode {}

/// The CONFIG common block, which holds how the servo talks on the bus. It
/// sits at the front of the region with reserved bytes behind it.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
#[ct_block(hooks = crate::table::hooks::ControlTableHookEvents)]
pub struct ConfigCommon {
    /// The servo's unicast ID.
    #[ct_field(within = (1u8, 249u8), hook = on_id_write)]
    pub id: u8,
    /// The bus rate, stored as its index. A write of a byte that is no
    /// rate's index is refused. A table that was never seeded holds the
    /// lowest rate. The rate a servo boots with is `ConfigDefaults::baud`.
    #[ct_field(hook = on_baud_rate_idx_write)]
    pub baud_rate_idx: crate::baud::BaudRate,
    /// The response deadline in microseconds (protocol sec 6).
    #[ct_field(hook = on_response_deadline_us_write)]
    pub response_deadline_us: u16,
    /// Reserved, room for more common registers.
    #[ct_field(skip)]
    pub _rsvd_tail: [u8; 12],
}

/// The physical limits of travel in position counts, the lower one under
/// the upper one.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct ConfigPosPhys {
    /// The lower physical limit. A `goal_position` under it is refused.
    #[ct_field(lt = &addr::pos_phys::POS_MAX_PHYS_COUNTS)]
    pub pos_min_phys_counts: i32,
    /// The upper physical limit. A `goal_position` over it is refused.
    #[ct_field(gt = &addr::pos_phys::POS_MIN_PHYS_COUNTS)]
    pub pos_max_phys_counts: i32,
}

/// An application's narrower travel, inside the physical limits and inside
/// [`GOAL_LIM_COUNTS`]. 0 / 0 is off, and the physical limits then apply.
/// A host writes both sides in one write, because each side is checked
/// against the other side as stored.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct ConfigPosSoft {
    #[ct_field(
        within = (&addr::pos_phys::POS_MIN_PHYS_COUNTS, &addr::pos_phys::POS_MAX_PHYS_COUNTS),
        lt = &addr::pos_soft::POS_MAX_SOFT_COUNTS,
        within = (-GOAL_LIM_COUNTS, GOAL_LIM_COUNTS),
        off_pair,
    )]
    /// The lower soft limit in position counts.
    pub pos_min_soft_counts: i32,
    #[ct_field(
        within = (&addr::pos_phys::POS_MIN_PHYS_COUNTS, &addr::pos_phys::POS_MAX_PHYS_COUNTS),
        gt = &addr::pos_soft::POS_MIN_SOFT_COUNTS,
        within = (-GOAL_LIM_COUNTS, GOAL_LIM_COUNTS),
        off_pair,
    )]
    /// The upper soft limit in position counts.
    pub pos_max_soft_counts: i32,
}

impl ConfigPosSoft {
    /// Returns the travel these limits hold to. That is the limits as
    /// stored, or `phys` while they are 0 / 0.
    #[inline(always)]
    pub fn or_stops(self, phys: &ConfigPosPhys) -> Self {
        if self.pos_min_soft_counts | self.pos_max_soft_counts == 0 {
            Self {
                pos_min_soft_counts: phys.pos_min_phys_counts,
                pos_max_soft_counts: phys.pos_max_phys_counts,
            }
        } else {
            self
        }
    }
}

// `off_pair` finds each side's partner at `addr ^ 4`.
const _: () = assert!(
    addr::pos_soft::POS_MIN_SOFT_COUNTS.is_multiple_of(8)
        && addr::pos_soft::POS_MAX_SOFT_COUNTS == addr::pos_soft::POS_MIN_SOFT_COUNTS + 4
);

/// The current loop's PI gains, its anti-windup gain and the duty ceiling.
/// A gain's prefix names its loop (`i_`, `v_` or `p_`), because field names
/// are unique across the table.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct ConfigLoopCurrent {
    /// The proportional gain, vcounts per ccount of current error, Q8.8.
    pub i_kp_q88: u16,
    /// The integral gain, vcounts per ccount of current error per control
    /// tick, Q4.12.
    pub i_ki_q412: u16,
    /// The anti-windup gain, the share of the clamped-off volts taken
    /// back from the integral per control tick, Q4.12.
    pub i_kaw_q412: u16,
    /// The duty ceiling in every mode, Q15 of full scale. The current loop
    /// clamps its volts at this share of the rail, and OpenLoop clamps
    /// `goal_duty` at it.
    #[ct_field(le = 32767u16)]
    pub duty_max_q15: u16,
}

/// The duty ceiling a servo boots with, full scale. The gains boot at 0, so
/// no loop drives until they are set.
pub const DEFAULT_DUTY_MAX_Q15: u16 = 32767;

/// The velocity loop's PI gains, its anti-windup gain and the inertia
/// feedforward.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct ConfigLoopVelocity {
    /// The proportional gain, ccounts per count per second of speed
    /// error, Q8.8.
    pub v_kp_q88: u16,
    /// The integral gain, ccounts per count per second of speed error per
    /// medium period, Q4.12.
    pub v_ki_q412: u16,
    /// The anti-windup gain, the share of the clamped-off current taken
    /// back from the integral per medium period, Q4.12.
    pub v_kaw_q412: u16,
    /// The inertia feedforward, ccounts per count per second of the
    /// profile's speed change in one medium period, Q8.8. 0 turns it off.
    pub j_ff_q88: u16,
}

/// The speed ceiling, the move speed, the profile's acceleration, the hold
/// deadband and the position P gain.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct ConfigLoopPosition {
    /// The hard speed limit, written by calibration. The position loop's
    /// output and a Velocity goal are clamped at it, and the current of
    /// Current mode folds under it. 0 is unset, and every closed-loop mode
    /// is then refused. It sits ahead of `velocity_limit_cps`, so a host
    /// that writes CONFIG in address order stores it before the rule that
    /// reads it.
    #[ct_field(le = VEL_CAP_CPS)]
    pub speed_ceiling_cps: u16,
    /// The speed of a Position move. 0 is the ceiling.
    #[ct_field(le = &addr::loop_position::SPEED_CEILING_CPS)]
    pub velocity_limit_cps: u16,
    /// The profile's acceleration in counts per second per medium period,
    /// Q8.8. The medium period is 0.5 ms, [`MEDIUM_PERIOD_TICKS`](crate::MEDIUM_PERIOD_TICKS)
    /// control ticks.
    pub accel_limit_q88: u16,
    /// The hold deadband in raw counts of the position sensor. Inside it
    /// the position loop holds and does not chase the sensor's noise. A
    /// shaft whose load estimate is within `fric_fc_counts` is braked, and
    /// a loaded one keeps its current. 0 turns the hold off.
    pub pos_deadband_counts: u16,
    /// The position loop's gain, counts per second of speed per count of
    /// position error, Q8.8.
    pub p_kp_q88: u16,
}

/// The acceleration a servo boots with, 15 counts per second per medium
/// period. That is 0 to 1500 counts per second in 50 ms. At 0 a move would
/// never leave rest, so the default is not 0.
pub const DEFAULT_ACCEL_LIMIT_Q88: u16 = 3840;

/// The hold deadband a servo boots with. It is about the size of the
/// position sensor's noise, and identification sets it from the noise it
/// measures.
pub const DEFAULT_POS_DEADBAND_COUNTS: u16 = 12;

/// The motor's polarity and its brake at zero duty, the hard peak cap,
/// the overcurrent trip, the stall policy and the collision trip.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct ConfigLimits {
    /// false when the motor is wired in reverse. The firmware then negates
    /// its motor output, so positive duty and current still raise the
    /// position counts.
    pub drive_polarity: bool,
    /// true brakes the motor at a duty of 0 in OpenLoop. false, the
    /// default, lets it coast.
    pub openloop_zero_brake: bool,
    /// The hard cap on the current, the motor's rated stall current. No
    /// other limit raises it. 0 is unset. Every closed-loop mode is then
    /// refused, and OpenLoop runs under `oc_trip_counts`.
    pub current_limit_counts: u16,
    /// The overcurrent trip. A current over it in size for `oc_trip_ticks`
    /// readings in a row latches the overcurrent fault, and the drive
    /// coasts.
    pub oc_trip_counts: u16,
    /// The overcurrent trip's window in control ticks. See
    /// `oc_trip_counts`.
    pub oc_trip_ticks: u8,
    /// What a press or a collision does.
    pub stall_response: StallResponse,
    /// The yield current. A current held over it for `stall_time_ticks`
    /// with the shaft still is a press, and under [`StallResponse::Yield`]
    /// the limit folds to it. It is not a thermal rating, because
    /// `cutoff_cc` is the one thermal limit. 0 reads as
    /// `current_limit_counts`.
    pub yield_current_counts: u16,
    /// The speed under which the shaft counts as still for a press, in
    /// counts per second of the position estimate.
    pub stall_omega_max_cps: u16,
    /// How long a press lasts before it counts, in control ticks at CALIB
    /// `tick_hz`. The servo counts it in steps of a medium period.
    pub stall_time_ticks: u32,
    /// The press fold lets go once the held current reads under this.
    pub stall_release_counts: u16,
    /// The collision trip. A disturbance estimate `tau_d_counts` over it
    /// in size is torque the model does not explain. `u16::MAX` trips
    /// nothing.
    pub collision_trip_counts: u16,
}

/// The speed under which the shaft counts as still for the press detector,
/// as a servo boots.
pub const DEFAULT_STALL_OMEGA_MAX_CPS: u16 = 500;
/// How long a press is held before it counts, as a servo boots.
pub const DEFAULT_STALL_TIME_TICKS: u32 = ms_ticks(500);
/// The `collision_trip_counts` value that turns the collision trip off, the
/// one a servo boots with. Identification sets the trip from the noise it
/// measures in `tau_d_counts`.
pub const COLLISION_TRIP_OFF: u16 = u16::MAX;

/// The winding estimate's cutoff and the time constants of its two heat
/// nodes.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct ConfigThermal {
    /// The one thermal limit. The overtemperature fault latches while
    /// `t_winding_cc` reads this or more, and it cannot be cleared until
    /// the estimate reads less.
    pub cutoff_cc: i16,
    /// The rotor heat node's time constant in seconds. The firmware runs
    /// it at the nearest power of two of its 16 ms period, up to 524 s. 0
    /// runs one period, and 1 s runs 64 periods, 1.02 s.
    /// [`heat_tau_ms`](crate::units::heat_tau_ms) gives the time constant
    /// it runs.
    pub thermal_tau_s: u16,
    /// The body heat node's time constant, in the same form. 0 is no body
    /// node.
    pub thermal_tau2_s: u16,
}

/// The position observer's correction gains, and the two current terms of
/// the position reading. The two terms are tuning for the load at hand, in
/// linearized position counts per amp of the current reference. 0 turns a
/// term off.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct ConfigFusion {
    /// The position correction, the share of the position innovation
    /// added to the estimate per medium period, Q0.16.
    pub l1_q016: u16,
    /// The speed correction, counts per second per count of position
    /// innovation per medium period, Q8.8.
    pub l2_q88: u16,
    /// The disturbance correction, ccounts per count of position
    /// innovation per medium period, Q8.8.
    pub l3_q88: u16,
    /// Credits a steady push: counts per amp of the current's slow average.
    #[ct_field(le = POT_COUNTS_PER_A_MAX)]
    pub pot_steady_counts_per_a: u16,
    /// Follows a current change: counts per amp of the fast average's lead
    /// over the slow one.
    #[ct_field(le = POT_COUNTS_PER_A_MAX)]
    pub pot_fast_counts_per_a: u16,
}

/// The bound on both current terms. Under it the firmware's arithmetic
/// fits an `i32`.
pub const POT_COUNTS_PER_A_MAX: u16 = 2000;

/// The observer gains a servo boots with. They are not 0, because an
/// observer with no correction integrates the current alone and runs away
/// within a second of drive. Identification sets them for the motor.
pub const DEFAULT_L1_Q016: u16 = 16384;
/// See [`DEFAULT_L1_Q016`].
pub const DEFAULT_L2_Q88: u16 = 1024;
/// See [`DEFAULT_L1_Q016`].
pub const DEFAULT_L3_Q88: u16 = 128;

/// Fault thresholds: the rail fold's slope, the position-error window and
/// the sensor-delta screen.
#[repr(C)]
#[derive(Copy, Clone, Debug, Block)]
pub struct ConfigFaultCfg {
    /// The slope of the rail fold, Q8. The current ceiling is this many
    /// ccounts per vcount that the rail reads over the board's rail floor.
    /// It is 0 at the floor, so a sagging supply folds the torque before
    /// the chip browns out. 0 turns the fold off.
    pub rail_fold_q8: u16,
    /// The position error window in position counts. In Position mode
    /// with the drive on, a gap between the profile and the position
    /// estimate, in either direction, wider than this for
    /// `pos_error_time_ticks` latches the position-error fault. The timer
    /// starts over while a press fold holds the limit.
    pub pos_error_counts: u16,
    /// How long the position error lasts before it latches, in control
    /// ticks at CALIB `tick_hz`.
    pub pos_error_time_ticks: u32,
    /// The largest change of the raw position `pos` from one medium period
    /// to the next that is not a jump, in raw ADC counts.
    pub sensor_delta_max: u16,
    /// The jumps in a row that latch the sensor fault. The screen runs in
    /// every mode, torque off included.
    pub sensor_bad_count: u8,
    /// Reserved.
    #[ct_field(skip)]
    pub _rsvd_align: u8,
}

/// The position-error screen a servo boots with. The fault screens boot
/// wide, so that healthy motion never trips them.
pub const DEFAULT_POS_ERROR_COUNTS: u16 = 400;
/// The position error time a servo boots with, 500 ms.
pub const DEFAULT_POS_ERROR_TIME_TICKS: u32 = ms_ticks(500);
/// The sensor-delta screen a servo boots with, in raw ADC counts.
pub const DEFAULT_SENSOR_DELTA_MAX: u16 = 256;
/// The jumps in a row that latch the sensor fault, as a servo boots.
pub const DEFAULT_SENSOR_BAD_COUNT: u8 = 4;

/// The CONFIG region. A write is always allowed and changes the live table
/// only, until MGMT SAVE stores it (protocol sec 8.4).
#[repr(C)]
#[derive(Debug, Section)]
#[ct_section(
    base = crate::table::CONFIG_BASE_ADDR,
    size = crate::table::CONFIG_REGION_SIZE,
)]
pub struct ConfigRegs {
    /// The common block.
    pub common: ConfigCommon,
    /// The physical limits of travel.
    pub pos_phys: ConfigPosPhys,
    /// The soft limits of travel.
    pub pos_soft: ConfigPosSoft,
    /// The current limits and the stall policy.
    pub limits: ConfigLimits,
    /// The fault thresholds.
    pub fault_cfg: ConfigFaultCfg,
    /// The winding estimate's cutoff and time constants.
    pub thermal: ConfigThermal,
    /// The position loop and its profile.
    pub loop_position: ConfigLoopPosition,
    /// The velocity loop.
    pub loop_velocity: ConfigLoopVelocity,
    /// The current loop.
    pub loop_current: ConfigLoopCurrent,
    /// The position observer and the position reading's current terms.
    pub fusion: ConfigFusion,
    /// Reserved.
    #[ct_section(skip)]
    pub _rsvd_tail: [u8; 6],
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The soft limits as one write over stops at 100..=3000: 0 / 0 is off
    /// and taken, and every other pair, one side 0 among them, goes by the
    /// rules.
    #[test]
    fn soft_limits_take_0_0_as_off_and_every_other_pair_by_the_rules() {
        use control_table::{Error, RegisterFile, ValidationKind};
        let t = crate::table::ControlTableCell::new();
        t.set(field::pos_phys::POS_MIN_PHYS_COUNTS, 100);
        t.set(field::pos_phys::POS_MAX_PHYS_COUNTS, 3000);
        let write = |lo: i32, hi: i32| {
            let mut b = [0u8; 8];
            b[..4].copy_from_slice(&lo.to_le_bytes());
            b[4..].copy_from_slice(&hi.to_le_bytes());
            t.write(addr::pos_soft::POS_MIN_SOFT_COUNTS, &b)
        };
        let refused = Err(Error::Validation(ValidationKind::Compare));
        assert_eq!(write(0, 0), Ok(()), "off");
        assert_eq!(write(0, 500), refused, "0 is under the low stop");
        assert_eq!(write(500, 0), refused);
        assert_eq!(write(200, 2800), Ok(()));
        assert_eq!(write(2800, 200), refused);
        assert_eq!(write(50, 2800), refused);
        assert_eq!(write(200, 3100), refused);
        // stops around 0: (0, 500) is a narrower travel and passes
        t.set(field::pos_phys::POS_MIN_PHYS_COUNTS, -100);
        assert_eq!(write(0, 500), Ok(()));
        assert_eq!(write(-50, 0), Ok(()));
        assert_eq!(write(0, 0), Ok(()), "off");
        // one side to 0 alone is checked against the stored other side
        assert_eq!(write(200, 2800), Ok(()));
        assert_eq!(
            t.write(addr::pos_soft::POS_MAX_SOFT_COUNTS, &0i32.to_le_bytes()),
            refused
        );
    }

    #[test]
    fn soft_limits_of_0_0_stand_for_the_physical_stops() {
        let phys = ConfigPosPhys {
            pos_min_phys_counts: 100,
            pos_max_phys_counts: 3000,
        };
        let soft = |lo, hi| ConfigPosSoft {
            pos_min_soft_counts: lo,
            pos_max_soft_counts: hi,
        };
        let limits = |s: ConfigPosSoft| {
            let s = s.or_stops(&phys);
            (s.pos_min_soft_counts, s.pos_max_soft_counts)
        };
        assert_eq!(limits(soft(0, 0)), (100, 3000));
        assert_eq!(limits(soft(200, 2800)), (200, 2800));
        assert_eq!(limits(soft(0, 500)), (0, 500), "one side at 0 is a limit");
        assert_eq!(limits(soft(-50, 0)), (-50, 0));
    }
}
