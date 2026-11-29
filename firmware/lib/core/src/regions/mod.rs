//! Host-visible register state as a flat 1024-byte map. Sections carve
//! contiguous byte ranges; every address in `[0, 1024)` reads back (reserved
//! and skip bytes read as stored: an overlaid image may carry other bytes
//! there; SAVE writes the CONFIG and CALIB ones as zero). Writes to
//! non-writable bytes fail with `AccessError`; addresses past the map end
//! fail with `DataRange`.
//!
//!   CONFIG    0x000..0x080  (128 B) - persistent via MGMT SAVE
//!   CALIB     0x080..0x180  (256 B) - persistent via MGMT SAVE, own image
//!   CONTROL   0x180..0x200  (128 B) - RW volatile
//!   TELEMETRY 0x200..0x280  (128 B) - RO from host
//!   PROFILE   0x280..0x2C0  ( 64 B) - read-profile span words (sec 5.2)
//!   BURST     0x2C0..0x3C0  (256 B) - RO paged shunt-capture readback
//!   TELEMETRY-EXT 0x3C0..0x400 (64 B) - RO from host: health, the taps'
//!                                       floor, the winding estimate, the
//!                                       velocity reference
//!
//! Owners go through `RegionStorage::with`/`with_mut` on the storage cell.
//! Cross-domain readers that must avoid forming `&T` (aliasing-sensitive
//! paths) use raw-pointer reads via `RegionStorageRaw::region_ptr`.

pub mod burst;
pub mod calib;
pub mod config;
pub mod control;
pub(crate) mod hooks;
pub mod profile;
pub mod telemetry;
pub mod telemetry_ext;

pub use burst::{BurstRegs, BurstWindow};
pub use calib::{
    CalibBoard, CalibGear, CalibKinematics, CalibMotor, CalibMotorExt, CalibPot, CalibRegs,
    CalibSense, CalibSenseExt, CalibThermal, Characterization, NtcSite,
};
pub use config::{
    BaudRate, ConfigCommon, ConfigFaultCfg, ConfigFusion, ConfigLimits, ConfigLoopCurrent,
    ConfigLoopPosition, ConfigLoopVelocity, ConfigPosPhys, ConfigPosSoft, ConfigRegs,
    ConfigThermal, StallResponse,
};
pub use control::{ControlBurst, ControlLifecycle, ControlRegs, Mode};
pub use profile::{PROFILE_SLOTS, ProfileRegs, ProfileSlots, SPANS_PER_SLOT};
pub use telemetry::{
    TelemetryCommon, TelemetryEstimates, TelemetryMode, TelemetryRefs, TelemetryRegs, TelemetryTick,
};
pub use telemetry_ext::TelemetryExtRegs;

use crate::regions::config::{ConfigDefaults, ProtectionSeed};
use control_table::{RegionStorage, Table};
use osc_protocol::table;

pub const CONFIG_REGION_SIZE: u16 = 128;
pub const CALIB_REGION_SIZE: u16 = 256;
pub const CONTROL_REGION_SIZE: u16 = 128;
pub const TELEMETRY_REGION_SIZE: u16 = 128;
pub const PROFILE_REGION_SIZE: u16 = 64;
pub const BURST_REGION_SIZE: u16 = 256;
pub const TELEMETRY_EXT_REGION_SIZE: u16 = 64;

pub const CONFIG_BASE_ADDR: u16 = 0x000;
pub const CALIB_BASE_ADDR: u16 = 0x080;
pub const CONTROL_BASE_ADDR: u16 = 0x180;
pub const TELEMETRY_BASE_ADDR: u16 = 0x200;
pub const PROFILE_BASE_ADDR: u16 = 0x280;
pub const BURST_BASE_ADDR: u16 = 0x2C0;
pub const TELEMETRY_EXT_BASE_ADDR: u16 = 0x3C0;

#[repr(C)]
#[derive(Table)]
#[ct_table(size = 1024, hooks = crate::regions::hooks::ControlTableHookEvents)]
pub struct ControlTable {
    pub config: ConfigRegs,
    pub calib: CalibRegs,
    pub control: ControlRegs,
    pub telemetry: TelemetryRegs,
    pub profile: ProfileRegs,
    pub burst: BurstRegs,
    pub telemetry_ext: TelemetryExtRegs,
}

impl ControlTableCell {
    /// The soft limits stay 0 / 0, off. `protection` is the board's
    /// `config::ProtectionDefaults` through its chains. Caller must be sole
    /// writer (install-time, pre-IRQ).
    pub fn seed_config_defaults(&self, defaults: &ConfigDefaults, protection: &ProtectionSeed) {
        crate::log::debug!(
            "seed CONFIG: phys=[{}, {}] counts  id={}  baud_idx={}",
            defaults.pos_min_phys_counts,
            defaults.pos_max_phys_counts,
            defaults.id,
            defaults.baud.as_idx(),
        );
        // SAFETY: install-time, pre-IRQ, sole writer.
        self.with_mut(|t| {
            let cfg = &mut t.config;
            cfg.pos_phys.pos_min_phys_counts = defaults.pos_min_phys_counts;
            cfg.pos_phys.pos_max_phys_counts = defaults.pos_max_phys_counts;
            cfg.common.id = defaults.id;
            cfg.common.baud_rate_idx = defaults.baud.as_idx();
            cfg.common.response_deadline_us = defaults.response_deadline_us;
            // Core-owned safe defaults; gains stay at their zero seed so
            // every loop boots inert. Enum defaults are discriminant 0. The
            // current cap and the speed ceiling stay 0, unset: no compiled
            // value is right for an unknown motor, so every closed mode is
            // refused until calibration writes them.
            cfg.loop_current.duty_max_q15 = config::DEFAULT_DUTY_MAX_Q15;
            cfg.loop_position.accel_limit_q88 = config::DEFAULT_ACCEL_LIMIT_Q88;
            cfg.loop_position.pos_deadband_counts = config::DEFAULT_POS_DEADBAND_COUNTS;
            cfg.fusion.l1_q016 = config::DEFAULT_L1_Q016;
            cfg.fusion.l2_q88 = config::DEFAULT_L2_Q88;
            cfg.fusion.l3_q88 = config::DEFAULT_L3_Q88;
            let p = protection;
            cfg.limits.drive_polarity = p.drive_polarity;
            cfg.limits.stall_omega_max_cps = config::DEFAULT_STALL_OMEGA_MAX_CPS;
            cfg.limits.stall_time_ticks = config::DEFAULT_STALL_TIME_TICKS;
            cfg.limits.yield_current_counts = p.yield_current_counts;
            cfg.limits.stall_release_counts = p.stall_release_counts;
            cfg.limits.collision_trip_counts = config::STALL_TAU_TRIP_OFF;
            cfg.limits.oc_trip_counts = p.oc_trip_counts;
            cfg.limits.oc_trip_ticks = p.oc_trip_ticks;
            cfg.limits.thermal_tau_s = p.thermal_tau_s;
            cfg.thermal.cutoff_cc = p.cutoff_cc;
            cfg.fault_cfg.pos_error_counts = config::DEFAULT_POS_ERROR_COUNTS;
            cfg.fault_cfg.pos_error_time_ticks = config::DEFAULT_POS_ERROR_TIME_TICKS;
            cfg.fault_cfg.sensor_delta_max = config::DEFAULT_SENSOR_DELTA_MAX;
            cfg.fault_cfg.sensor_bad_count = config::DEFAULT_SENSOR_BAD_COUNT;
            cfg.fault_cfg.rail_fold_q8 = p.rail_fold_q8;
        });
    }

    /// Stamp the RO identity block (protocol sec 5.4). `firmware_version` and
    /// the TEL row facts are not caller arguments: they are compiled-in facts
    /// of this build, so a board cannot claim what it is not running.
    /// Caller must be sole writer (install-time, pre-IRQ).
    pub fn seed_identity(&self, model: u16, hw_rev: u8) {
        // SAFETY: install-time, pre-IRQ, sole writer.
        self.with_mut(|t| {
            let common = &mut t.config.common;
            common.model_number = model;
            common.hardware_revision = hw_rev;
            common.firmware_version = crate::FIRMWARE_VERSION;
            common.capability_flags = table::CAP_TEL_ROWS;
            #[cfg(feature = "experiment")]
            {
                common.capability_flags |= table::CAP_EXPERIMENT;
            }
            common.tel_row_bytes_max = crate::tel::ROW_BYTES_MAX as u8;
            common.tel_chunks_max = crate::tel::CHUNKS_MAX as u8;
        });
    }

    /// Stamp the RO sense primitives the host converts raw counts with
    /// (protocol sec 5.5) -- board facts, not host-writable state.
    /// Caller must be sole writer (install-time, pre-IRQ).
    pub fn seed_calib_sense(&self, sense: &CalibSense, ext: &CalibSenseExt, pwm_period_ticks: u16) {
        // SAFETY: install-time, pre-IRQ, sole writer.
        self.with_mut(|t| {
            t.calib.sense = *sense;
            t.calib.sense_ext = *ext;
            t.calib.pwm.pwm_period_ticks = pwm_period_ticks;
        });
    }

    /// Stamp the RO board facts block (protocol sec 5.5). Caller must be
    /// sole writer (install-time, pre-IRQ), after the calib overlay.
    #[inline(never)]
    pub fn seed_calib_board(&self, board: &CalibBoard, ntc_site: NtcSite) {
        // SAFETY: install-time, pre-IRQ, sole writer.
        self.with_mut(|t| {
            t.calib.ntc_site.ntc_site = ntc_site as u8;
            let dst = core::ptr::from_mut(&mut t.calib.board).cast::<u16>();
            let src = core::ptr::from_ref(board).cast::<u16>();
            // The opaque count keeps the copy a loop (unrolled, it is a
            // load and a store per word); the volatile store keeps it from
            // becoming the memcpy a struct assignment lowers to, which the
            // no-mem gate refuses outside bringup.
            let words = core::hint::black_box(core::mem::size_of::<CalibBoard>() / 2);
            for i in 0..words {
                // SAFETY: CalibBoard is repr(C) halfwords; `i` is inside both.
                unsafe { dst.add(i).write_volatile(src.add(i).read()) };
            }
        });
    }

    /// Stamp the boot-measured zero-current output of the sense chain, in raw
    /// ADC counts: the seed the kernel's bias tracker starts from.
    /// Caller must be sole writer (install-time, pre-IRQ).
    pub fn seed_current_bias(&self, counts: u16) {
        crate::log::debug!("seed current bias: {} counts", counts);
        // SAFETY: install-time, pre-IRQ, sole writer.
        self.with_mut(|t| t.telemetry.refs.current_bias_counts = counts);
    }

    /// Stamp the boot-measured motor-terminal divider bias (both terminals
    /// high-impedance, driver disabled), in raw ADC counts.
    /// Caller must be sole writer (install-time, pre-IRQ).
    pub fn seed_vmotor_bias(&self, counts: u16) {
        crate::log::debug!("seed vmotor bias: {} counts", counts);
        // SAFETY: install-time, pre-IRQ, sole writer.
        self.with_mut(|t| t.telemetry.refs.vmotor_bias_counts = counts);
    }

    /// Stamp the boot reading of the chip's 1.2 V reference, in raw ADC
    /// counts; 0 = no reading.
    /// Caller must be sole writer (install-time, pre-IRQ).
    pub fn seed_vref(&self, counts: u16) {
        crate::log::debug!("seed vref: {} counts", counts);
        // SAFETY: install-time, pre-IRQ, sole writer.
        self.with_mut(|t| t.telemetry.refs.vref_raw = counts);
    }
}

#[cfg(test)]
mod within_tests;

#[cfg(test)]
mod tests {
    use super::ControlTable;
    use super::config::addr as config_addr;
    use super::table;
    use super::telemetry::addr as telemetry_addr;
    use control_table::RegionStorage;
    use control_table::descriptor::{EnumVariant, FieldKind};

    #[test]
    fn seed_identity_stamps_the_block() {
        let table = crate::ControlTableCell::new();
        table.seed_identity(0x0101, 3);
        table.with(|t| {
            assert_eq!(t.config.common.model_number, 0x0101);
            assert_eq!(t.config.common.hardware_revision, 3);
            assert_eq!(t.config.common.firmware_version, crate::FIRMWARE_VERSION);
            assert_ne!(t.config.common.capability_flags & table::CAP_TEL_ROWS, 0);
            assert_eq!(
                t.config.common.capability_flags & table::CAP_EXPERIMENT != 0,
                cfg!(feature = "experiment")
            );
            assert_eq!(t.config.common.tel_row_bytes_max, 12);
            assert_eq!(t.config.common.tel_chunks_max, 2);
        });
    }

    /// Pins the struct layout to the protocol sec 5.4 common register block:
    /// every generated field address equals its protocol const, and the
    /// model-specific space begins exactly at each block's end.
    #[test]
    fn common_register_block_offsets_match_the_protocol() {
        assert_eq!(config_addr::common::MODEL_NUMBER, table::MODEL_NUMBER);
        assert_eq!(
            config_addr::common::FIRMWARE_VERSION,
            table::FIRMWARE_VERSION
        );
        assert_eq!(
            config_addr::common::HARDWARE_REVISION,
            table::HARDWARE_REVISION
        );
        assert_eq!(
            config_addr::common::CAPABILITY_FLAGS,
            table::CAPABILITY_FLAGS
        );
        assert_eq!(
            config_addr::common::TEL_ROW_BYTES_MAX,
            table::TEL_ROW_BYTES_MAX
        );
        assert_eq!(config_addr::common::TEL_CHUNKS_MAX, table::TEL_CHUNKS_MAX);
        assert_eq!(config_addr::common::ID, table::ID);
        assert_eq!(config_addr::common::BAUD_RATE_IDX, table::BAUD_RATE_IDX);
        assert_eq!(
            config_addr::common::RESPONSE_DEADLINE_US,
            table::RESPONSE_DEADLINE_US
        );
        assert_eq!(
            config_addr::pos_phys::POS_MIN_PHYS_COUNTS,
            table::CONFIG_COMMON_END
        );

        assert_eq!(telemetry_addr::common::FAULT_FLAGS, table::FAULT_FLAGS);
        assert_eq!(telemetry_addr::common::STATUS_FLAGS, table::STATUS_FLAGS);
        assert_eq!(telemetry_addr::common::TRIM_STEPS, table::TRIM_STEPS);
        assert_eq!(
            telemetry_addr::common::CRC_FAIL_COUNT,
            table::CRC_FAIL_COUNT
        );
        assert_eq!(
            telemetry_addr::common::FRAMING_DROP_COUNT,
            table::FRAMING_DROP_COUNT
        );
        assert_eq!(
            telemetry_addr::mode::MODE_ACTIVE,
            table::TELEMETRY_COMMON_END
        );
    }

    /// The commit stores each naturally aligned unit whole
    /// (`control_table` `copy_units`), so a field the kernel reads during a
    /// commit is whole only if it is naturally aligned in memory.
    #[test]
    fn every_multibyte_field_is_naturally_aligned() {
        assert_eq!(core::mem::align_of::<ControlTable>(), 4);
        for d in ControlTable::FIELDS {
            if matches!(d.width, 2 | 4) {
                assert_eq!(d.addr % d.width, 0, "{} at {:#x}", d.name, d.addr);
            }
        }
    }

    /// Pins the exported field descriptors against the protocol consts: names
    /// unique, addresses ascending, and the load-bearing identity/enum/bounds
    /// facts a device-description exporter would rely on.
    #[test]
    fn field_descriptors_match_the_protocol() {
        let f = ControlTable::FIELDS;
        let by = |n: &str| f.iter().find(|d| d.name == n).unwrap();

        // Names unique, addresses strictly ascending.
        for (i, d) in f.iter().enumerate() {
            assert!(
                f[i + 1..].iter().all(|o| o.name != d.name),
                "duplicate field name {}",
                d.name
            );
        }
        for w in f.windows(2) {
            assert!(
                w[0].addr < w[1].addr,
                "addrs not ascending at {}",
                w[1].name
            );
        }

        let id = by("id");
        assert_eq!(id.addr, table::ID);
        assert_eq!(id.width, 1);
        assert!(id.writable);
        assert_eq!(id.min, Some(1));
        assert_eq!(id.max, Some(249));

        let model = by("model_number");
        assert_eq!(model.addr, table::MODEL_NUMBER);
        assert_eq!(model.width, 2);
        assert!(!model.writable);
        assert_eq!(model.kind, FieldKind::UInt);

        assert_eq!(
            by("stall_response").kind,
            FieldKind::Enum(&[
                EnumVariant {
                    name: "Fault",
                    value: 0
                },
                EnumVariant {
                    name: "Yield",
                    value: 1
                },
            ])
        );

        // goal_position's bounds are register-RHS (phys limits); they must not
        // export as scalar bounds.
        let goal = by("goal_position");
        assert!(goal.writable);
        assert_eq!((goal.min, goal.max), (None, None));

        // The burst page is a byte blob, not a scalar: a host reads it as
        // 120 LE u16 codes, and no field rule may be inferred from it.
        let samples = by("burst_samples");
        assert_eq!(samples.addr, super::BURST_BASE_ADDR + 2);
        assert_eq!(samples.kind, FieldKind::Bytes);
        assert_eq!(samples.width, 2 * super::burst::PAGE_SAMPLES as u16);
        assert!(!samples.writable);
        for name in [
            "burst_page_echo",
            "burst_state",
            "burst_samples_len",
            "burst_step_index",
            "burst_restore_dir",
            "burst_chans_echo",
            "burst_frame_len",
        ] {
            assert!(!by(name).writable, "{name} must stay RO");
        }

        // The arm surface is the writable half of the pair.
        let duty = by("burst_duty_q15");
        assert!(duty.writable);
        assert_eq!(duty.kind, FieldKind::Int);
        // Register-RHS abs bound (duty_max_q15): no scalar bounds export.
        assert_eq!((duty.min, duty.max), (None, None));
        assert!(by("burst_arm").writable);
        assert!(by("burst_page").writable);

        // The extras mask: a scalar with an immediate ceiling, so the bound
        // exports and a host can read it off the descriptor.
        let chans = by("burst_chans");
        assert!(chans.writable);
        assert_eq!(chans.kind, FieldKind::UInt);
        assert_eq!(chans.width, 1);
        assert_eq!(
            (chans.min, chans.max),
            (None, Some(super::burst::chans::ALL as i32))
        );
    }

    /// Pins the CALIB layout: the kernel's blocks at the region front, then
    /// the rest of the host-written blocks contiguous through the
    /// kinematics, the RO board facts right behind them, then the gear
    /// class.
    #[test]
    fn calib_layout_keeps_the_host_written_blocks_contiguous() {
        use super::calib::addr::{
            gear, kinematics, motor, motor_ext, pot, pwm, sense, sense_ext, thermal,
        };
        assert_eq!(motor::R_Q12, super::CALIB_BASE_ADDR);
        assert_eq!(motor::KE_VPC_Q412, 0x08A);
        assert_eq!(motor::R_BRUSH_Q12, 0x08C);
        assert_eq!(motor::BRUSH_CPS, 0x08E);
        assert_eq!(motor::G_WINDOW_Q016, 0x090);
        assert_eq!(thermal::TH_RISE_Q016, 0x094);
        assert_eq!(thermal::NTC_K2_Q24, 0x09E);
        assert_eq!(motor_ext::KE_UVS_PER_RAD, 0x0A0);
        assert_eq!(pot::RAW_MIN, 0x0A4);
        assert_eq!(kinematics::GEAR_RATIO_CENTI, 0x0AC);
        assert_eq!(sense::SHUNT_R_MOHM, 0x0AE);
        assert_eq!(sense_ext::RAIL_DROP_MV, 0x0CA);
        assert_eq!(sense_ext::VMOTOR_BIAS_TOP_OHM, 0x0CC);
        assert_eq!(sense_ext::VMOTOR_BIAS_BOT_OHM, 0x0CE);
        assert_eq!(pwm::PWM_PERIOD_TICKS, 0x0D0);
        assert_eq!(gear::GEAR_CLASS, 0x0D2);
        let f = ControlTable::FIELDS;
        let rw = |lo: u16, hi: u16| {
            f.iter()
                .filter(|d| d.addr >= lo && d.addr < hi)
                .all(|d| d.writable)
        };
        assert!(rw(motor::R_Q12, kinematics::GEAR_RATIO_CENTI + 2));
        assert!(!rw(sense::SHUNT_R_MOHM, pwm::PWM_PERIOD_TICKS + 2));
        assert!(rw(gear::GEAR_CLASS, gear::GEAR_CLASS + 1));
    }

    /// The ADC wide-code map takes the reserved bytes right behind the gear
    /// class, one byte per slot, host-written; the board facts follow it,
    /// read-only, and the rest of the tail from 0x12E stays reserved, so the
    /// region keeps its size.
    #[test]
    fn calib_adc_appends_after_gear() {
        use super::calib::addr::{adc, board, gear, ntc_site};
        use super::calib::{CalibBoard, SETTLE_WORDS};
        use crate::adc::ADC_WIDE_SLOTS;
        assert_eq!(gear::GEAR_CLASS, 0x0D2);
        assert_eq!(adc::ADC_WIDE_MID_Q4, 0x0D3);
        let f = ControlTable::FIELDS;
        let w = f.iter().find(|d| d.name == "adc_wide_mid_q4").unwrap();
        assert_eq!(w.addr, 0x0D3);
        assert_eq!(w.width, ADC_WIDE_SLOTS as u16);
        assert_eq!(w.kind, FieldKind::Bytes);
        assert!(w.writable);
        assert_eq!(ntc_site::NTC_SITE, 0x0E3);
        assert_eq!(
            [
                board::BRIDGE_MIN_TICKS,
                board::I_SETTLE_START_TICKS,
                board::I_SETTLE_Q15,
                board::OC_TRIP_MA,
                board::OC_TRIP_US,
                board::RAIL_SOURCE_MOHM,
                board::WINDOW_SCALE_Q15,
                board::TERMINAL_OFFSET_Q4,
                board::BRAKE_LOOP_MOHM,
                board::CREST_SAMPLE_TICKS,
                board::SHUNT_ON_LAG_Q4,
                board::TAP_ON_LAG_Q4,
                board::OFF_LAG_Q4,
                board::SHUNT_SETTLE_Q4,
            ],
            [
                0x0E4, 0x0E6, 0x0E8, 0x118, 0x11A, 0x11C, 0x11E, 0x120, 0x122, 0x124, 0x126, 0x128,
                0x12A, 0x12C,
            ]
        );
        let s = f.iter().find(|d| d.name == "i_settle_q15").unwrap();
        assert_eq!(s.width, 2 * SETTLE_WORDS as u16);
        assert_eq!(s.kind, FieldKind::Bytes);
        let tail = 0x12E;
        assert_eq!(
            board::BRIDGE_MIN_TICKS + core::mem::size_of::<CalibBoard>() as u16,
            tail
        );
        assert!(
            f.iter()
                .filter(|d| (ntc_site::NTC_SITE..tail).contains(&d.addr))
                .all(|d| !d.writable),
            "every board fact is read-only"
        );
        let calib_end = super::CALIB_BASE_ADDR + super::CALIB_REGION_SIZE;
        assert!(
            f.iter()
                .all(|d| d.addr + d.width <= tail || d.addr >= calib_end),
            "the rest of the tail stays reserved"
        );
    }

    /// The position reading's current terms close the fusion block, ahead
    /// of the fault thresholds, which run to the region's end; both export
    /// their bound, as tuning parameters.
    #[test]
    fn config_current_terms_close_the_fusion_block() {
        use super::config::addr::{fault_cfg, fusion};
        use super::config::{ConfigRegs, POT_COUNTS_PER_A_MAX};
        assert_eq!(fusion::L3_Q88, 0x06E);
        assert_eq!(
            [
                fusion::POT_STEADY_COUNTS_PER_A,
                fusion::POT_FAST_COUNTS_PER_A
            ],
            [0x070, 0x072]
        );
        assert_eq!(fault_cfg::POS_ERROR_TIME_TICKS, 0x074);
        assert_eq!(fault_cfg::RAIL_FOLD_Q8 + 2, super::CALIB_BASE_ADDR);
        assert_eq!(
            core::mem::size_of::<ConfigRegs>(),
            super::CONFIG_REGION_SIZE as usize
        );
        let f = ControlTable::FIELDS;
        for name in ["pot_steady_counts_per_a", "pot_fast_counts_per_a"] {
            let d = f.iter().find(|d| d.name == name).unwrap();
            assert!(d.writable, "{name}");
            assert_eq!(d.kind, FieldKind::UInt, "{name}");
            assert_eq!(
                (d.min, d.max),
                (None, Some(POT_COUNTS_PER_A_MAX as i32)),
                "{name}"
            );
        }
    }

    /// The burst block is an ABI pin: it stays put behind the two reserved
    /// bytes `boot_mode` left, two-byte aligned without repr(C) inserting
    /// invisible padding.
    #[test]
    fn control_burst_stays_behind_the_reserved_system_bytes() {
        use super::control::addr::burst;
        assert_eq!(burst::BURST_DUTY_Q15, 0x196);
        assert_eq!(burst::BURST_ARM, 0x198);
        assert_eq!(burst::BURST_PAGE, 0x199);
        assert_eq!(burst::BURST_CHANS, 0x19A);
    }

    /// The position table window appends after the burst block: page, command
    /// and points contiguous so one WRITE carries a page, the state RO behind
    /// them, the points a writable byte blob with no scalar rule.
    #[test]
    fn control_pos_lut_window_appends_after_burst() {
        use super::control::addr::pos_lut;
        use crate::pos_lut::{PAGE_POINTS, PAGES, cmd};
        assert_eq!(pos_lut::POS_LUT_PAGE, 0x19C);
        assert_eq!(pos_lut::POS_LUT_CMD, 0x19D);
        assert_eq!(pos_lut::POS_LUT_POINTS, 0x19E);
        assert_eq!(pos_lut::POS_LUT_STATE, 0x1DE);
        let f = ControlTable::FIELDS;
        let by = |n: &str| f.iter().find(|d| d.name == n).unwrap();
        let page = by("pos_lut_page");
        assert!(page.writable);
        assert_eq!(page.max, Some(PAGES as i32 - 1));
        let cmd = by("pos_lut_cmd");
        assert!(cmd.writable);
        assert_eq!(cmd.max, Some(cmd::MAX as i32));
        let points = by("pos_lut_points");
        assert!(points.writable);
        assert_eq!(points.kind, FieldKind::Bytes);
        assert_eq!(points.width, 2 * PAGE_POINTS as u16);
        assert!(!by("pos_lut_state").writable);
    }

    /// The TEL arm appends after the position table window out of the
    /// reserved tail, past the deleted ident switch's byte: chunks then
    /// count, so one WRITE sets the row and arms; every earlier address and
    /// the region size stay put, and a write to the old switch is refused.
    /// The loop-margin stimulus's two fields follow the count, the last
    /// CONTROL fields.
    #[test]
    fn control_tel_arm_appends_after_pos_lut() {
        use super::control::addr::{inject, pos_lut, tel};
        assert_eq!(pos_lut::POS_LUT_STATE, 0x1DE);
        assert_eq!(
            [
                tel::TEL_CHUNK0_ADDR,
                tel::TEL_CHUNK0_LEN,
                tel::TEL_CHUNK1_ADDR,
                tel::TEL_CHUNK1_LEN,
                tel::TEL_COUNT
            ],
            [0x1E2, 0x1E4, 0x1E6, 0x1E8, 0x1EA]
        );
        assert_eq!(
            core::mem::size_of::<super::ControlRegs>(),
            super::CONTROL_REGION_SIZE as usize
        );
        let f = ControlTable::FIELDS;
        let by = |n: &str| f.iter().find(|d| d.name == n).unwrap();
        assert!(f.iter().all(|d| d.addr != 0x1E0 && d.name != "ident_agg"));
        for name in [
            "tel_chunk0_addr",
            "tel_chunk0_len",
            "tel_chunk1_addr",
            "tel_chunk1_len",
            "tel_count",
            "bench_inject_accel_q88",
            "bench_inject_half_periods",
        ] {
            assert!(by(name).writable, "{name}");
        }
        assert_eq!(
            [
                inject::BENCH_INJECT_ACCEL_Q88,
                inject::BENCH_INJECT_HALF_PERIODS
            ],
            [0x1EC, 0x1EE]
        );
        assert!(
            f.iter()
                .all(|d| d.addr <= inject::BENCH_INJECT_HALF_PERIODS || d.addr >= 0x200)
        );
    }

    /// TELEMETRY behind the sec 5.4 common block and the mode bytes: the
    /// tick block first, 4-aligned, the ADC's two scans at its front in
    /// slot order, the published shunt and taps behind them, then the
    /// medium-rate blocks; health, the taps' floor and the estimate in
    /// TELEMETRY-EXT. The common row sets are each at most two chunks of
    /// 12 B: the ident four (pos, then duty to vdiff), the default six (pos,
    /// then current_raw to current_trough), the R/L set (vbus_raw to duty).
    #[test]
    fn telemetry_lands_the_scans_at_the_tick_block_front() {
        use super::telemetry::addr::{estimates, limits, refs, tick};
        use super::telemetry_ext::addr::{health, inject, limits_ext, therm};
        assert_eq!(
            [tick::POS, tick::VBUS_RAW, tick::NTC_RAW],
            [0x224 + 18, 0x238, 0x23A]
        );
        assert_eq!(
            [tick::CURRENT_RAW, tick::VMOTOR_A, tick::VMOTOR_B],
            [0x23C, 0x23E, 0x240]
        );
        assert_eq!(
            [
                tick::DUTY_TICKS,
                tick::CURRENT_TROUGH,
                tick::I_TICK_COUNTS,
                tick::VDIFF_COUNTS
            ],
            [0x242, 0x244, 0x246, 0x248]
        );
        assert_eq!(
            [
                tick::VMOTOR_A_TROUGH,
                tick::VMOTOR_B_TROUGH,
                tick::TICK_FLAGS
            ],
            [0x24A, 0x24C, 0x24E]
        );
        assert_eq!(tick::SAMPLE_TICK, 0x250);
        assert_eq!(estimates::THETA_HAT_Q16, 0x258);
        assert_eq!(estimates::R_HAT_Q12, 0x26A);
        assert_eq!(refs::CURRENT_BIAS_COUNTS, 0x26C);
        assert_eq!(refs::ENC_B, 0x272);
        assert_eq!(refs::VREF_RAW, 0x274);
        assert_eq!(limits::LIMIT_FLAGS, 0x27C);
        assert_eq!(limits::WINDOW_FLOOR_Q15, 0x27E);
        assert_eq!(super::TELEMETRY_EXT_BASE_ADDR, 0x3C0);
        assert_eq!(health::TICK_LOAD_MEAN_Q15, 0x3C0);
        assert_eq!(health::WRITE_LATE_COUNT, 0x3C8);
        assert_eq!(health::STACK_FREE_MIN, 0x3CA);
        assert_eq!(limits_ext::WINDOW_V_FLOOR_Q15, 0x3CC);
        assert_eq!([therm::T_NTC_CC, therm::THERM_FLAGS], [0x3D0, 0x3D2]);
        assert_eq!(inject::BENCH_OMEGA_REF_Q16, 0x3D4);
        assert_eq!(
            core::mem::size_of::<super::TelemetryRegs>(),
            super::TELEMETRY_REGION_SIZE as usize
        );
        let f = ControlTable::FIELDS;
        let by = |n: &str| f.iter().find(|d| d.name == n).unwrap();
        for name in [
            "tick_over_count",
            "tick_lost_count",
            "tel_drop_count",
            "write_late_count",
        ] {
            assert!(by(name).writable, "{name} is host-clearable");
        }
        for name in [
            "tick_load_mean_q15",
            "stack_free_min",
            "pos",
            "tick_flags",
            "bench_omega_ref_q16",
        ] {
            assert!(!by(name).writable, "{name} must stay RO");
        }
    }

    /// Pins the BURST section to its base and its one-READ geometry.
    #[test]
    fn burst_region_is_one_read_wide() {
        use super::burst::{self, addr::window};
        assert_eq!(super::BURST_BASE_ADDR, 0x2C0);
        assert_eq!(window::BURST_PAGE_ECHO, super::BURST_BASE_ADDR);
        assert_eq!(window::BURST_SAMPLES_LEN, 0x3B2);
        assert_eq!(window::BURST_RESTORE_DIR, 0x3BB);
        assert_eq!(window::BURST_CHANS_ECHO, 0x3BC);
        assert_eq!(window::BURST_FRAME_LEN, 0x3BD);
        assert_eq!(burst::BURST_LEN, burst::PAGES * burst::PAGE_SAMPLES);
    }

    /// Pins the profile region to its protocol sec 5.4 address pin and its
    /// sec 5.2 slot geometry.
    #[test]
    fn profile_region_matches_the_protocol() {
        use super::profile;
        assert_eq!(super::PROFILE_BASE_ADDR, table::PROFILE_START);
        assert_eq!(
            super::PROFILE_BASE_ADDR + super::PROFILE_REGION_SIZE,
            table::PROFILE_END
        );
        assert_eq!(profile::PROFILE_SLOTS, table::PROFILE_SLOTS);
        assert_eq!(profile::SPANS_PER_SLOT, table::PROFILE_SPANS_PER_SLOT);
        assert_eq!(
            profile::span_word(0x208, 63),
            table::profile_span_word(0x208, 63)
        );
    }

    /// The validate walk starts each rule array at its chunk's `*_FROM` entry
    /// and stops at the first rule past the write: over every write the table
    /// can hold, it must visit exactly the rules a full scan finds overlapping,
    /// in the same order.
    #[test]
    fn rule_walk_visits_exactly_the_overlapping_rules() {
        use control_table::RegisterMap;
        use control_table::map::for_each_rule;
        use heapless::Vec;
        type C = crate::ControlTableCell;
        let allowed = <C as RegisterMap>::ALLOWED_RULES;
        let cmp = <C as RegisterMap>::CMP_RULES;
        assert!(!allowed.is_empty() && !cmp.is_empty());
        for lo in 0..C::SIZE {
            for hi in lo + 1..=C::SIZE {
                let mut got_a: Vec<(u16, *const u8), 32> = Vec::new();
                let mut got_c: Vec<(u16, u16, u32), 32> = Vec::new();
                let walked = for_each_rule::<C>(
                    lo,
                    hi,
                    |r| {
                        got_a.push((r.addr, r.allowed.as_ptr())).unwrap();
                        Ok(())
                    },
                    |r| {
                        got_c.push((r.addr, r.spec, r.val)).unwrap();
                        Ok(())
                    },
                );
                assert!(walked.is_ok());
                let want_a = allowed
                    .iter()
                    .filter(|r| (lo..hi).contains(&(r.addr as usize)))
                    .map(|r| (r.addr, r.allowed.as_ptr()));
                let want_c = cmp
                    .iter()
                    .filter(|r| (r.addr as usize) < hi && r.end() > lo)
                    .map(|r| (r.addr, r.spec, r.val));
                assert!(
                    got_a.iter().copied().eq(want_a),
                    "allowed [{lo:#x}, {hi:#x})"
                );
                assert!(got_c.iter().copied().eq(want_c), "cmp [{lo:#x}, {hi:#x})");
            }
        }
    }
}
