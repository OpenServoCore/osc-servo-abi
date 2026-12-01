//! The CONFIG region: the bus settings, the travel, the limits and the loop
//! gains, with the defaults a servo boots with.

use control_table::{Block, Enum, Section};

use crate::table::calib::CalibSense;

/// The bound of a position goal in whole counts, on both sides of 0. The
/// soft limits' rule holds them inside it.
pub const GOAL_LIM_COUNTS: i32 = 1 << 13;

/// The highest speed a servo can be set to, in counts per second. It is the
/// bound of `speed_ceiling_cps`, and through it of `velocity_limit_cps`.
pub const VEL_CAP_CPS: u16 = 32767;

pub use crate::baud::BaudRate;

/// The response deadline a servo boots with, in microseconds (protocol
/// sec 6). The chain reclaim and the host's timeout use it. It is a bound
/// on the servo's turnaround and on the pauses inside its reply, and not
/// the time a reply takes.
pub const DEFAULT_RESPONSE_DEADLINE_US: u16 = 1000;

/// What a stall does. The table refuses any other byte.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default, Enum)]
#[repr(u8)]
pub enum StallResponse {
    /// Latches the stall fault.
    #[default]
    Fault = 0,
    /// Folds the current limit to `yield_current_counts`.
    Yield = 1,
}

/// The CONFIG common block, which holds how the servo talks on the bus. It
/// sits at the front of the region with reserved bytes behind it.
#[repr(C)]
#[derive(Copy, Clone, Block)]
#[ct_block(hooks = crate::table::hooks::ControlTableHookEvents)]
pub struct ConfigCommon {
    /// The servo's unicast ID.
    #[ct_field(within = (1u8, 249u8), hook = on_id_write)]
    pub id: u8,
    /// The index of the bus rate, a [`BaudRate`]. A table that was never
    /// seeded holds 0, the lowest rate. The rate a servo boots with is
    /// `ConfigDefaults::baud`.
    #[ct_field(le = 3u8, hook = on_baud_rate_idx_write)]
    pub baud_rate_idx: u8,
    /// The response deadline in microseconds (protocol sec 6).
    #[ct_field(hook = on_response_deadline_us_write)]
    pub response_deadline_us: u16,
    #[ct_field(skip)]
    pub _rsvd_tail: [u8; 12],
}

/// The physical limits of travel in position counts, the lower one under
/// the upper one.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct ConfigPosPhys {
    #[ct_field(lt = &addr::pos_phys::POS_MAX_PHYS_COUNTS)]
    pub pos_min_phys_counts: i32,
    #[ct_field(gt = &addr::pos_phys::POS_MIN_PHYS_COUNTS)]
    pub pos_max_phys_counts: i32,
}

/// An application's narrower travel, inside the physical limits and inside
/// [`GOAL_LIM_COUNTS`]. 0 / 0 is off, and the physical limits then apply.
/// A host writes both sides in one write, because each side is checked
/// against the other side as stored.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct ConfigPosSoft {
    #[ct_field(
        within = (&addr::pos_phys::POS_MIN_PHYS_COUNTS, &addr::pos_phys::POS_MAX_PHYS_COUNTS),
        lt = &addr::pos_soft::POS_MAX_SOFT_COUNTS,
        within = (-GOAL_LIM_COUNTS, GOAL_LIM_COUNTS),
        off_pair,
    )]
    pub pos_min_soft_counts: i32,
    #[ct_field(
        within = (&addr::pos_phys::POS_MIN_PHYS_COUNTS, &addr::pos_phys::POS_MAX_PHYS_COUNTS),
        gt = &addr::pos_soft::POS_MIN_SOFT_COUNTS,
        within = (-GOAL_LIM_COUNTS, GOAL_LIM_COUNTS),
        off_pair,
    )]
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
#[derive(Copy, Clone, Block)]
pub struct ConfigLoopCurrent {
    pub i_kp_q88: u16,
    pub i_ki_q412: u16,
    pub i_kaw_q412: u16,
    #[ct_field(le = 32767u16)]
    pub duty_max_q15: u16,
}

/// The duty ceiling a servo boots with, full scale. The gains boot at 0, so
/// no loop drives until they are set.
pub const DEFAULT_DUTY_MAX_Q15: u16 = 32767;

/// The velocity loop's PI gains, its anti-windup gain and the inertia
/// feedforward.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct ConfigLoopVelocity {
    pub v_kp_q88: u16,
    pub v_ki_q412: u16,
    pub v_kaw_q412: u16,
    pub j_ff_q88: u16,
}

/// The speed ceiling, the move speed, the profile's acceleration, the hold
/// deadband and the position P gain.
#[repr(C)]
#[derive(Copy, Clone, Block)]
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
    /// Q8.8. The medium period is 0.5 ms.
    pub accel_limit_q88: u16,
    /// The hold deadband in raw counts of the position sensor. Inside it
    /// the position loop holds and does not chase the sensor's noise. A
    /// shaft whose load estimate is within `fric_fc_counts` is braked, and
    /// a loaded one keeps its current. 0 turns the hold off.
    pub pos_deadband_counts: u16,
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
#[derive(Copy, Clone, Block)]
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
    pub stall_response: StallResponse,
    /// The yield current. A current held over it for `stall_time_ticks`
    /// with the shaft still is a press, and under [`StallResponse::Yield`]
    /// the limit folds to it. It is not a thermal rating, because
    /// `cutoff_cc` is the one thermal limit. 0 reads as
    /// `current_limit_counts`.
    pub yield_current_counts: u16,
    pub stall_omega_max_cps: u16,
    /// In control ticks at CALIB `tick_hz`.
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
/// The collision trip a servo boots with, off. Identification sets it from
/// the noise it measures in `tau_d_counts`.
pub const STALL_TAU_TRIP_OFF: u16 = u16::MAX;

/// The winding estimate's cutoff and the time constants of its two heat
/// nodes.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct ConfigThermal {
    /// The one thermal limit. The overtemperature fault latches while
    /// `t_winding_cc` reads this or more, and it cannot be cleared until
    /// the estimate reads less.
    pub cutoff_cc: i16,
    /// The rotor heat node's time constant in seconds. The firmware runs
    /// it at the nearest power of two of its 16 ms period, up to 524 s. 0
    /// runs one period, and 1 s runs 64 periods, 1.02 s.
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
#[derive(Copy, Clone, Block)]
pub struct ConfigFusion {
    pub l1_q016: u16,
    pub l2_q88: u16,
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
#[derive(Copy, Clone, Block)]
pub struct ConfigFaultCfg {
    /// The slope of the rail fold, Q8. The current ceiling is this many
    /// ccounts per vcount that the rail reads over the board's rail floor.
    /// It is 0 at the floor, so a sagging supply folds the torque before
    /// the chip browns out. 0 turns the fold off.
    pub rail_fold_q8: u16,
    pub pos_error_counts: u16,
    /// In control ticks at CALIB `tick_hz`.
    pub pos_error_time_ticks: u32,
    pub sensor_delta_max: u16,
    pub sensor_bad_count: u8,
    #[ct_field(skip)]
    pub _rsvd_align: u8,
}

/// The position-error screen a servo boots with. The fault screens boot
/// wide, so that healthy motion never trips them.
pub const DEFAULT_POS_ERROR_COUNTS: u16 = 400;
pub const DEFAULT_POS_ERROR_TIME_TICKS: u32 = ms_ticks(500);
pub const DEFAULT_SENSOR_DELTA_MAX: u16 = 256;
pub const DEFAULT_SENSOR_BAD_COUNT: u8 = 4;

/// The CONFIG region. A write is always allowed and changes the live table
/// only, until MGMT SAVE stores it (protocol sec 8.4).
#[repr(C)]
#[derive(Section)]
#[ct_section(
    base = crate::table::CONFIG_BASE_ADDR,
    size = crate::table::CONFIG_REGION_SIZE,
)]
pub struct ConfigRegs {
    pub common: ConfigCommon,
    pub pos_phys: ConfigPosPhys,
    pub pos_soft: ConfigPosSoft,
    pub limits: ConfigLimits,
    pub fault_cfg: ConfigFaultCfg,
    pub thermal: ConfigThermal,
    pub loop_position: ConfigLoopPosition,
    pub loop_velocity: ConfigLoopVelocity,
    pub loop_current: ConfigLoopCurrent,
    pub fusion: ConfigFusion,
    #[ct_section(skip)]
    pub _rsvd_tail: [u8; 6],
}

/// What `seed_config_defaults` takes from the board. The host owns the
/// fields after boot.
#[derive(Copy, Clone, Debug, Default)]
pub struct ConfigDefaults {
    pub pos_min_phys_counts: i32,
    pub pos_max_phys_counts: i32,
    pub id: u8,
    pub baud: BaudRate,
    pub response_deadline_us: u16,
}

/// A board's protection defaults in physical units. They are what its
/// motor, its supply and its sense chain can stand. Every board states
/// each field, and [`ProtectionSeed`] converts them for CONFIG.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ProtectionDefaults {
    /// The press trigger and Yield fold level, `yield_current_counts`.
    pub yield_current_ma: u16,
    /// `stall_release_counts`, under `yield_current_ma` so a held press stays
    /// folded.
    pub stall_release_ma: u16,
    pub oc_trip_ma: u16,
    /// The overcurrent trip window, `oc_trip_ticks`.
    pub oc_trip_us: u16,
    pub thermal_tau_s: u16,
    /// Deg C x100.
    pub cutoff_cc: i16,
    /// The source a stall may sag the rail through, `rail_fold_q8`.
    pub rail_source_mohm: u32,
    /// false = the motor leads are wired reversed.
    pub drive_polarity: bool,
}

/// [`ProtectionDefaults`] in the table's units, through the board's shunt
/// chain and motor-terminal divider. It is made in a `const`, because its
/// math divides and the servo's chip has no divide instruction.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ProtectionSeed {
    pub yield_current_counts: u16,
    pub stall_release_counts: u16,
    pub oc_trip_counts: u16,
    pub oc_trip_ticks: u8,
    pub thermal_tau_s: u16,
    pub cutoff_cc: i16,
    pub rail_fold_q8: u16,
    pub drive_polarity: bool,
}

impl ProtectionSeed {
    /// Converts `p` through a shunt of `shunt_r_mohm`, an amplifier gain of
    /// `gain_milli` / 1000, a supply of `vdd_mv` and the motor-terminal
    /// divider.
    ///
    /// # Panics
    ///
    /// When `vdd_mv` is 0, or both divider legs are 0.
    pub const fn from_chain(
        p: &ProtectionDefaults,
        shunt_r_mohm: u16,
        gain_milli: u16,
        vdd_mv: u16,
        div_top_ohm: u32,
        div_bot_ohm: u32,
    ) -> Self {
        Self {
            yield_current_counts: current_counts(
                p.yield_current_ma,
                shunt_r_mohm,
                gain_milli,
                vdd_mv,
            ),
            stall_release_counts: current_counts(
                p.stall_release_ma,
                shunt_r_mohm,
                gain_milli,
                vdd_mv,
            ),
            oc_trip_counts: current_counts(p.oc_trip_ma, shunt_r_mohm, gain_milli, vdd_mv),
            oc_trip_ticks: us_ticks_u8(p.oc_trip_us),
            thermal_tau_s: p.thermal_tau_s,
            cutoff_cc: p.cutoff_cc,
            rail_fold_q8: rail_fold_q8(
                p.rail_source_mohm,
                shunt_r_mohm,
                gain_milli,
                vdd_mv,
                div_top_ohm,
                div_bot_ohm,
            ),
            drive_polarity: p.drive_polarity,
        }
    }

    /// The same, through the chains as CALIB holds them.
    pub const fn from_sense(p: &ProtectionDefaults, sense: &CalibSense) -> Self {
        Self::from_chain(
            p,
            sense.shunt_r_mohm,
            sense.shunt_gain_milli,
            sense.vdd_mv,
            sense.vmotor_div_top_ohm as u32,
            sense.vmotor_div_bot_ohm as u32,
        )
    }
}

/// The highest code of the 12-bit ADC.
const ADC_TOP_CODE: u16 = 4095;

impl ProtectionDefaults {
    /// Returns the rule these defaults break, or `None`. The arguments are
    /// those of [`ProtectionSeed::from_chain`]. The order rules compare the
    /// values in counts, as the firmware does.
    #[must_use]
    pub const fn violation(
        &self,
        shunt_r_mohm: u16,
        gain_milli: u16,
        vdd_mv: u16,
        div_top_ohm: u32,
        div_bot_ohm: u32,
    ) -> Option<&'static str> {
        // Ahead of the seed: a zero vdd divides by zero in `current_counts`.
        if shunt_r_mohm == 0 {
            return Some("ProtectionDefaults: calibration.shunt_r_mohm must be nonzero");
        }
        if gain_milli == 0 {
            return Some("ProtectionDefaults: wiring.current_sense.gain_milli must be nonzero");
        }
        if vdd_mv == 0 {
            return Some("ProtectionDefaults: calibration.vdd_mv must be nonzero");
        }
        if div_bot_ohm == 0 {
            return Some("ProtectionDefaults: calibration.vmotor_divider.bot_ohm must be nonzero");
        }
        let s = ProtectionSeed::from_chain(
            self,
            shunt_r_mohm,
            gain_milli,
            vdd_mv,
            div_top_ohm,
            div_bot_ohm,
        );
        // 0 reads as the cap, and the cap boots unset, so the trip is the
        // limit.
        if s.yield_current_counts == 0 {
            if s.stall_release_counts >= s.oc_trip_counts {
                return Some(
                    "ProtectionDefaults: stall_release_ma must read under oc_trip_ma \
                     while yield_current_ma is 0, or a held press unfolds",
                );
            }
        } else {
            if s.stall_release_counts >= s.yield_current_counts {
                return Some(
                    "ProtectionDefaults: stall_release_ma must read under yield_current_ma, \
                     or a held press unfolds",
                );
            }
            if s.yield_current_counts >= s.oc_trip_counts {
                return Some(
                    "ProtectionDefaults: yield_current_ma must read under oc_trip_ma, \
                     or the trip latches before the press",
                );
            }
        }
        // A necessary check only: the amplifier's zero and its saturation
        // take more of the range.
        if s.oc_trip_counts > ADC_TOP_CODE {
            return Some(
                "ProtectionDefaults: oc_trip_ma must read under the ADC's full scale \
                 through the sense chain, or the trip never fires",
            );
        }
        if us_ticks(self.oc_trip_us) > u8::MAX as u64 {
            return Some("ProtectionDefaults: oc_trip_us must round to at most 255 kernel ticks");
        }
        None
    }

    /// Panics with the rule [`Self::violation`] returns. In a `const` this
    /// fails the build.
    pub const fn assert_valid(
        &self,
        shunt_r_mohm: u16,
        gain_milli: u16,
        vdd_mv: u16,
        div_top_ohm: u32,
        div_bot_ohm: u32,
    ) {
        if let Some(rule) =
            self.violation(shunt_r_mohm, gain_milli, vdd_mv, div_top_ohm, div_bot_ohm)
        {
            panic!("{}", rule);
        }
    }
}

/// Returns the rule a board's rail floor breaks through its rail divider,
/// or `None`. The floor is where the rail fold reaches 0. At 0 mV it guards
/// nothing, and at the rail tap's full scale no rail reads over it, so the
/// fold would hold the drive at 0.
#[must_use]
pub const fn rail_floor_violation(
    rail_floor_mv: u16,
    div_top_ohm: u32,
    div_bot_ohm: u32,
    vdd_mv: u16,
) -> Option<&'static str> {
    if div_bot_ohm == 0 {
        return Some("Calibration: calibration.vbus_divider.bot_ohm must be nonzero");
    }
    if vdd_mv == 0 {
        return Some("Calibration: calibration.vdd_mv must be nonzero");
    }
    if rail_floor_mv == 0 {
        return Some("Calibration: calibration.rail_floor_mv must be nonzero");
    }
    if vmotor_counts(rail_floor_mv, div_top_ohm, div_bot_ohm, vdd_mv) >= ADC_TOP_CODE {
        return Some(
            "Calibration: calibration.rail_floor_mv must read under the rail tap's full scale",
        );
    }
    None
}

/// Panics with the rule [`rail_floor_violation`] returns. In a `const` this
/// fails the build.
pub const fn assert_rail_floor(
    rail_floor_mv: u16,
    div_top_ohm: u32,
    div_bot_ohm: u32,
    vdd_mv: u16,
) {
    if let Some(rule) = rail_floor_violation(rail_floor_mv, div_top_ohm, div_bot_ohm, vdd_mv) {
        panic!("{}", rule);
    }
}

/// A set of defaults that passes every rule, for the tests.
#[cfg(test)]
pub(crate) const TEST_PROTECTION: ProtectionDefaults = ProtectionDefaults {
    yield_current_ma: 250,
    stall_release_ma: 90,
    oc_trip_ma: 2200,
    oc_trip_us: 400,
    thermal_tau_s: 4,
    cutoff_cc: 9000,
    rail_source_mohm: 800,
    drive_polarity: true,
};

const ADC_COUNTS_PER_VDD: u64 = 4096;

/// Returns `ms` milliseconds in control ticks at
/// [`TICK_HZ`](crate::TICK_HZ).
pub const fn ms_ticks(ms: u32) -> u32 {
    ms * (crate::TICK_HZ / 1000)
}

const _: () = assert!(crate::TICK_HZ.is_multiple_of(1000));

const fn us_ticks(us: u16) -> u64 {
    (us as u64 * crate::TICK_HZ as u64 + 500_000) / 1_000_000
}

/// Returns `us` microseconds in control ticks, rounded. It saturates at
/// 255.
pub const fn us_ticks_u8(us: u16) -> u8 {
    let ticks = us_ticks(us);
    if ticks > u8::MAX as u64 {
        u8::MAX
    } else {
        ticks as u8
    }
}

/// Returns `ma` milliamps in ADC counts, rounded. It saturates at
/// `u16::MAX`.
///
/// counts = mA x gain x R_shunt x 4096 / VDD. The sense chain puts
/// gain x R_shunt volts per amp onto a 12-bit ADC whose reference is VDD.
/// A 60 mOhm shunt with a gain of 14.884 at 3300 mV gives 1108.5 counts
/// per amp, so 500 mA is 554.
///
/// # Panics
///
/// When `vdd_mv` is 0.
pub const fn current_counts(ma: u16, shunt_r_mohm: u16, gain_milli: u16, vdd_mv: u16) -> u16 {
    let num = ma as u64 * gain_milli as u64 * shunt_r_mohm as u64 * ADC_COUNTS_PER_VDD;
    let den = vdd_mv as u64 * 1_000_000;
    let counts = (num + den / 2) / den;
    if counts > u16::MAX as u64 {
        u16::MAX
    } else {
        counts as u16
    }
}

/// Returns the rail fold's slope for a source of `z_mohm`, in ccounts per
/// vcount, Q8. It saturates at `u16::MAX`, and a source of 0 gives 0.
///
/// The slope is the shunt chain's counts per amp, over the terminal tap's
/// vcounts per volt, over the source resistance. 1108.5 counts per amp and
/// 248.3 vcounts per volt give 1430 at 800 mOhm.
///
/// # Panics
///
/// When `vdd_mv` is 0, or both divider legs are 0.
pub const fn rail_fold_q8(
    z_mohm: u32,
    shunt_r_mohm: u16,
    gain_milli: u16,
    vdd_mv: u16,
    div_top_ohm: u32,
    div_bot_ohm: u32,
) -> u16 {
    let counts_per_amp = current_counts(1000, shunt_r_mohm, gain_milli, vdd_mv) as u64;
    let vcounts_per_volt = vmotor_counts(1000, div_top_ohm, div_bot_ohm, vdd_mv) as u64;
    let den = vcounts_per_volt * z_mohm as u64;
    if den == 0 {
        return 0;
    }
    let num = counts_per_amp * 1000 * 256;
    let slope = (num + den / 2) / den;
    if slope > u16::MAX as u64 {
        u16::MAX
    } else {
        slope as u16
    }
}

/// Returns `mv` millivolts in vcounts, rounded. That is a voltage as a
/// divider tap reads it, the unit of `vbus_counts`. It saturates at
/// `u16::MAX`.
///
/// vcounts = mV x 4096 x bot / ((top + bot) x VDD). 3200 mV through a
/// 6.4 k / 1.6 k divider at 3300 mV is 794.
///
/// # Panics
///
/// When `vdd_mv` is 0, or both divider legs are 0.
pub const fn vmotor_counts(mv: u16, div_top_ohm: u32, div_bot_ohm: u32, vdd_mv: u16) -> u16 {
    let num = mv as u64 * ADC_COUNTS_PER_VDD * div_bot_ohm as u64;
    let den = (div_top_ohm as u64 + div_bot_ohm as u64) * vdd_mv as u64;
    let counts = (num + den / 2) / den;
    if counts > u16::MAX as u64 {
        u16::MAX
    } else {
        counts as u16
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn burst_cap_in_vcounts_follows_the_terminal_divider() {
        assert_eq!(vmotor_counts(3200, 6_400, 1_600, 3300), 794);
        assert_eq!(vmotor_counts(0, 6_400, 1_600, 3300), 0);
        assert_eq!(vmotor_counts(u16::MAX, 0, 1, 1), u16::MAX);
    }

    #[test]
    fn rail_fold_slope_follows_both_chains() {
        assert_eq!(rail_fold_q8(800, 60, 14_884, 3300, 6_400, 1_600), 1430);
        // 500 mA x 0.8 ohm: 554 counts, 99 vcounts (400 mV) over the floor
        assert_eq!((554u32 << 8) / 1430, 99);
        assert_eq!(rail_fold_q8(0, 60, 14_884, 3300, 6_400, 1_600), 0);
        assert_eq!(rail_fold_q8(1, 60, 14_884, 3300, 6_400, 1_600), u16::MAX);
    }

    #[test]
    fn rail_floor_in_vcounts_follows_the_terminal_divider() {
        assert_eq!(vmotor_counts(3500, 6_400, 1_600, 3300), 869);
        assert_eq!(vmotor_counts(3500, 20_000, 10_000, 3300), 1448);
    }

    #[test]
    fn bias_nominal_is_vdd_through_the_bias_divider_at_any_vdd() {
        assert_eq!(vmotor_counts(3300, 430, 100, 3300), 773);
        assert_eq!(vmotor_counts(3280, 430, 100, 3280), 773);
    }

    #[test]
    fn a_33_mohm_chain_gives_its_count_seeds() {
        let d = ProtectionSeed::from_chain(&TEST_PROTECTION, 33, 15_000, 3300, 20_000, 10_000);
        assert_eq!(d.yield_current_counts, 154);
        assert_eq!(d.stall_release_counts, 55);
        assert_eq!(d.oc_trip_counts, 1352);
    }

    #[test]
    fn trip_window_rounds_to_ticks_and_saturates() {
        assert_eq!(us_ticks_u8(400), 8);
        assert_eq!(us_ticks_u8(0), 0);
        assert_eq!(us_ticks_u8(74), 1);
        assert_eq!(us_ticks_u8(u16::MAX), u8::MAX);
    }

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

    #[test]
    fn current_counts_scales_with_the_shunt_and_saturates() {
        assert_eq!(current_counts(500, 60, 14_884, 3300), 554);
        assert_eq!(current_counts(0, 60, 14_884, 3300), 0);
        assert_eq!(current_counts(u16::MAX, u16::MAX, u16::MAX, 1), u16::MAX);
    }

    /// A chain of 60 mOhm, a gain of 14.884, 3300 mV and 6.4 k / 1.6 k taps.
    fn dev(p: ProtectionDefaults) -> Option<&'static str> {
        p.violation(60, 14_884, 3300, 6_400, 1_600)
    }

    fn with(f: fn(&mut ProtectionDefaults)) -> ProtectionDefaults {
        let mut p = TEST_PROTECTION;
        f(&mut p);
        p
    }

    #[test]
    fn the_test_defaults_pass_every_rule() {
        assert_eq!(dev(TEST_PROTECTION), None);
        TEST_PROTECTION.assert_valid(60, 14_884, 3300, 6_400, 1_600);
    }

    const UNFOLDS: Option<&str> = Some(
        "ProtectionDefaults: stall_release_ma must read under yield_current_ma, \
         or a held press unfolds",
    );

    #[test]
    fn a_release_at_or_over_the_yield_current_is_refused() {
        assert_eq!(dev(with(|p| p.stall_release_ma = 250)), UNFOLDS);
        assert_eq!(dev(with(|p| p.stall_release_ma = 400)), UNFOLDS);
        assert_eq!(dev(with(|p| p.stall_release_ma = 249)), None);
        // Under in mA, equal in counts on a 33 mOhm chain (61 and 61).
        let p = ProtectionDefaults {
            yield_current_ma: 100,
            stall_release_ma: 99,
            ..TEST_PROTECTION
        };
        assert_eq!(p.violation(33, 15_000, 3300, 20_000, 10_000), UNFOLDS);
    }

    #[test]
    fn a_release_at_or_over_the_trip_is_refused_while_the_yield_current_is_the_cap() {
        let refused = Some(
            "ProtectionDefaults: stall_release_ma must read under oc_trip_ma \
             while yield_current_ma is 0, or a held press unfolds",
        );
        let at_cap = |release| ProtectionDefaults {
            yield_current_ma: 0,
            stall_release_ma: release,
            ..TEST_PROTECTION
        };
        assert_eq!(dev(at_cap(2200)), refused);
        assert_eq!(dev(at_cap(2199)), None);
        assert_eq!(dev(at_cap(90)), None);
    }

    #[test]
    fn a_yield_current_at_or_over_the_trip_is_refused() {
        let refused = Some(
            "ProtectionDefaults: yield_current_ma must read under oc_trip_ma, \
             or the trip latches before the press",
        );
        assert_eq!(dev(with(|p| p.yield_current_ma = 2200)), refused);
        assert_eq!(dev(with(|p| p.yield_current_ma = 3000)), refused);
        assert_eq!(dev(with(|p| p.yield_current_ma = 2199)), None);
    }

    #[test]
    fn a_trip_over_the_adc_full_scale_is_refused() {
        let refused = Some(
            "ProtectionDefaults: oc_trip_ma must read under the ADC's full scale \
             through the sense chain, or the trip never fires",
        );
        // 3694 mA is 4095 counts on the dev chain, 3695 is 4096.
        assert_eq!(dev(with(|p| p.oc_trip_ma = 3694)), None);
        assert_eq!(dev(with(|p| p.oc_trip_ma = 3695)), refused);
        assert_eq!(dev(with(|p| p.oc_trip_ma = u16::MAX)), refused);
    }

    #[test]
    fn a_trip_window_past_the_tick_field_is_refused() {
        let refused = Some("ProtectionDefaults: oc_trip_us must round to at most 255 kernel ticks");
        // 12774 us rounds to 255 ticks at 20 kHz, 12775 to 256.
        assert_eq!(dev(with(|p| p.oc_trip_us = 12_774)), None);
        assert_eq!(dev(with(|p| p.oc_trip_us = 12_775)), refused);
        assert_eq!(dev(with(|p| p.oc_trip_us = u16::MAX)), refused);
    }

    #[test]
    fn a_zero_in_the_sense_chain_is_refused() {
        let p = TEST_PROTECTION;
        assert_eq!(
            p.violation(0, 14_884, 3300, 6_400, 1_600),
            Some("ProtectionDefaults: calibration.shunt_r_mohm must be nonzero")
        );
        assert_eq!(
            p.violation(60, 0, 3300, 6_400, 1_600),
            Some("ProtectionDefaults: wiring.current_sense.gain_milli must be nonzero")
        );
        assert_eq!(
            p.violation(60, 14_884, 0, 6_400, 1_600),
            Some("ProtectionDefaults: calibration.vdd_mv must be nonzero")
        );
        assert_eq!(
            p.violation(60, 14_884, 3300, 6_400, 0),
            Some("ProtectionDefaults: calibration.vmotor_divider.bot_ohm must be nonzero")
        );
    }

    #[test]
    #[should_panic(expected = "ProtectionDefaults: yield_current_ma must read under oc_trip_ma")]
    fn assert_valid_panics_with_the_rule() {
        with(|p| p.yield_current_ma = 2200).assert_valid(60, 14_884, 3300, 6_400, 1_600);
    }

    #[test]
    fn a_rail_floor_the_rail_tap_cannot_read_over_is_refused() {
        let dev = |mv| rail_floor_violation(mv, 6_400, 1_600, 3300);
        assert_eq!(dev(3500), None);
        // 16493 mV is 4094 counts at the rail tap, 16494 is the top code.
        assert_eq!(dev(16_493), None);
        let top = Some(
            "Calibration: calibration.rail_floor_mv must read under the rail tap's full scale",
        );
        assert_eq!(dev(16_494), top);
        assert_eq!(dev(u16::MAX), top);
        assert_eq!(
            dev(0),
            Some("Calibration: calibration.rail_floor_mv must be nonzero")
        );
        assert_eq!(
            rail_floor_violation(3500, 6_400, 0, 3300),
            Some("Calibration: calibration.vbus_divider.bot_ohm must be nonzero")
        );
        assert_eq!(
            rail_floor_violation(3500, 6_400, 1_600, 0),
            Some("Calibration: calibration.vdd_mv must be nonzero")
        );
        assert_rail_floor(3500, 6_400, 1_600, 3300);
    }
}
