use control_table::{Block, Section};

/// protocol sec 5.4 TELEMETRY-COMMON block, at the region front. Counters:
/// host can Write zero to clear (bench instrumentation); the chip publishes
/// deltas via raw pointer, bypassing the regmap, so a concurrent host clear +
/// publish may drop one update -- acceptable for bench. `trim_steps`
/// (sec 9.3) is the trim loop's applied total in signed chip trim steps from
/// the factory default (positive = slowed), volatile by design -- every boot
/// re-converges from live traffic.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct TelemetryCommon {
    /// The sec 5.3 alarm register -- ALERT's read target.
    #[ct_field(access = ro)]
    pub fault_flags: u8,
    /// sec 5.4 / 9.4, `osc_protocol::table::STATUS_FLAG_*`. Bit 0 unsaved:
    /// set when a committed write lands in CONFIG, CALIB or PROFILE or a
    /// position table STORE or COMMIT runs. Bits 1 and 2: boot loaded no
    /// CONFIG, no CALIB image, and defaults run. A successful SAVE clears
    /// all three. Bits 3-7 reserved. Written by boot and bus dispatch.
    #[ct_field(access = ro)]
    pub status_flags: u8,
    #[ct_field(access = ro)]
    pub trim_steps: i8,
    #[ct_field(skip)]
    pub _rsvd_align: u8,
    #[ct_field(access = rw)]
    pub crc_fail_count: u32,
    #[ct_field(access = rw)]
    pub framing_drop_count: u32,
    #[ct_field(skip)]
    pub _rsvd_tail: [u8; 20],
}

/// Model-specific state: sec 5.4 keeps only the alarm byte common; which
/// faults exist and what the codes mean vary by node. The four bytes a
/// user checks first, together.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct TelemetryState {
    #[ct_field(access = ro)]
    pub mode_active: u8,
    #[ct_field(access = ro)]
    pub fault_code: u8,
    /// The modes the belt refuses now (`kernel::config::belt`): bit
    /// `mode as u8` set. Published at every configuration take, so it
    /// reads within a medium period of the write that moved it, torque on
    /// or off; 0 on the experiment image, which refuses nothing.
    #[ct_field(access = ro)]
    pub refused_modes: u8,
    /// Which limit governs the command, published at the medium boundary:
    /// one bit per reason (`kernel::phases::loops::limits::flag`), 0 =
    /// nothing holds it back.
    #[ct_field(access = ro)]
    pub limit_flags: u8,
}

/// One control tick (protocol sec 5.6). The chip's ADC DMA lands both scans
/// of each PWM period at the front: the trough scan and the crest scan's
/// taps and shunt in `_scan`, the crest's `pos` to `ntc_raw` on their
/// fields. The DMA writes the taps in sample order, so no published name
/// lies in its way: the tick ISR stamps `sample_tick`, copies the injected
/// group's shunt and the trough's samples out, and once the crest scan has
/// landed writes each crest tap under its terminal's name; the kernel
/// writes its conclusions on the window the scan measured, and the TEL row
/// is copied. The next scans land mid-tick and a period on
/// (`budget::NEXT_TROUGH`, `budget::NEXT_CREST`), after every read of this
/// one, so inside the tick every field is this tick's. Counts-domain
/// throughout.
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
    /// The shunt at the counter peak, from the injected group.
    #[ct_field(access = ro)]
    pub current_raw: u16,
    #[ct_field(access = ro)]
    pub vmotor_a: u16,
    #[ct_field(access = ro)]
    pub vmotor_b: u16,
    /// The PWM compare width the window measured was driven at, negative
    /// in reverse; full scale is CALIB `pwm_period_ticks`.
    #[ct_field(access = ro)]
    pub duty_ticks: i16,
    #[ct_field(access = ro)]
    pub current_trough: u16,
    /// Window-selected, bias-subtracted, settle-gained, signed current
    /// (`window::i_from_frame`) less the window term
    /// (`window::WindowTerm`): the winding's current, 0 from the first tick
    /// nothing drives. Through windows the shunt cannot read it holds under
    /// OpenLoop and is the current reference under the closed loops.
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

/// Estimator outputs, published at the medium boundary. Counts-domain
/// throughout; conversion is the host's job.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct TelemetryEstimates {
    /// Fused position, cQ16 (pot counts x 2^16).
    #[ct_field(access = ro)]
    pub theta_hat_q16: i32,
    /// Velocity-loop feedback, raw csQ16 ((counts/s) x 2^16) - published
    /// unshifted: the pot observer's omega plus the back-EMF boxcar's
    /// fast part (`estimator::OmegaBlend`).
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
    /// Winding estimate, centi-C: the board NTC plus the rise on the two
    /// heat nodes; `i16::MIN` while no NTC curve is set (`therm_flags` bit
    /// 0), `i16::MAX` on a railed NTC or a reading outside the band (bit 1).
    #[ct_field(access = ro)]
    pub t_winding_cc: i16,
    /// The board NTC as the kernel converts it, centi-C: the winding
    /// estimate's base.
    #[ct_field(access = ro)]
    pub t_ntc_cc: i16,
    /// `estimator::thermal::flag`: bit 0 unset, bit 1 NTC fault; bits 2-7
    /// reserved 0.
    #[ct_field(access = ro)]
    pub therm_flags: u8,
    /// Whether a back-EMF boxcar fed the velocity loop's speed this
    /// period (`estimator::OmegaBlend`): 1 = `omega_bemf_cps` is that
    /// boxcar, 0 = none closed.
    #[ct_field(access = ro)]
    pub omega_hat_src: u8,
    /// Back-EMF boxcar, whole c/s; 0 while none closed (`omega_hat_src`
    /// reads 0 beside it).
    #[ct_field(access = ro)]
    pub omega_bemf_cps: i16,
    /// The winding resistance the control path reads, Q4.12 vcounts per
    /// ccount: CALIB `r_q12` raised by copper's slope on the winding
    /// estimate's rise over the NTC, saturating. The heat model's number,
    /// not a measurement: `r_q12` itself with no heat, while no NTC curve
    /// is set and on a failed NTC, 0 for an unidentified winding. Published
    /// at the SLOW finish and at a configuration take.
    #[ct_field(access = ro)]
    pub r_hat_q12: u16,
}

/// The references the raw frame is read against.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct TelemetryRefs {
    /// Zero-current sense-chain output in use, raw ADC counts, driver
    /// awake: the boot rest measurement, then tracked from one sample a
    /// control period while the shunt carries no current - torque off, a
    /// settled brake or coast, a drive's settled brake trough
    /// (`estimator::bias`). Published at the medium boundary.
    #[ct_field(access = ro)]
    pub current_bias_counts: u16,
    /// Boot-measured motor-terminal divider bias (terminals high-impedance),
    /// raw ADC counts; the terminal taps read this with the rail at 0.
    #[ct_field(access = ro)]
    pub vmotor_bias_counts: u16,
    /// The chip's 1.2 V internal reference, counted against VDD, which is
    /// the ADC reference: VDD = 1.2 V x 4096 / vref_raw. Read once at
    /// boot, alone, the driver parked; 0 = no reading.
    #[ct_field(access = ro)]
    pub vref_raw: u16,
    /// Smallest duty whose drive window the shunt reads
    /// (`window::floor_duty`), Q15: where the OpenLoop ceiling restarts and
    /// its blind band begins. Published once, at the kernel's first tick:
    /// its input is read-only. 0 until then.
    #[ct_field(access = ro)]
    pub window_floor_q15: u16,
    /// Smallest duty whose drive window the terminal taps read
    /// (`window::floor_duty` of `v_window_min_ticks`), Q15: a drive whose
    /// fit needs `va - vb` runs at or above the higher of the two floors.
    /// Published at the kernel's first tick and at every configuration
    /// refresh.
    #[ct_field(access = ro)]
    pub window_v_floor_q15: u16,
}

/// Servo health, written by the chip side (the tick interrupt, the main
/// loop), never by the kernel. The `rw` counters follow the
/// `TelemetryCommon` clear contract: the host writes zero to clear.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct TelemetryHealth {
    /// Mean share of the kernel period the tick interrupt took over the
    /// last 4000 ticks (0.2 s at 20 kHz), Q15: 32768 = the whole period.
    #[ct_field(access = ro)]
    pub tick_load_mean_q15: u16,
    /// Kernel ticks whose interrupt took longer than one period; nothing
    /// preempts the tick, so every count is the kernel overrunning by
    /// itself. Updated every 20 ticks. Wraps.
    #[ct_field(access = rw)]
    pub tick_over_count: u16,
    /// Kernel ticks that never ran: the previous tick was still running, or
    /// a flash SAVE stalled the core; updated every 20 ticks. Wraps.
    #[ct_field(access = rw)]
    pub tick_lost_count: u16,
    /// Kernel ticks whose motor write landed after the trough, so the
    /// width loaded at the next crest and split that pulse between two
    /// commands; the window it drove read no current. Wraps.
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

/// The velocity loop's reference as its VELOCITY phase reads it, raw csQ16
/// as `omega_hat_q16`, published at PUBLISH beside the estimates by an
/// image built with `loop-margin`; 0 on the production and experiment
/// images.
#[repr(C)]
#[derive(Copy, Clone, Block)]
pub struct TelemetryInject {
    #[ct_field(access = ro)]
    pub bench_omega_ref_q16: i32,
}

#[repr(C)]
#[derive(Section)]
#[ct_section(base = crate::regions::TELEMETRY_BASE_ADDR, size = crate::regions::TELEMETRY_REGION_SIZE)]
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
