//! Host-visible register state as a flat 1024-byte map. Sections carve
//! contiguous byte ranges; every address in `[0, 1024)` reads back (reserved
//! and skip bytes read as stored: an overlaid image may carry other bytes
//! there; SAVE writes the CONFIG and CALIB ones as zero). Writes to
//! non-writable bytes fail with `AccessError`; addresses past the map end
//! fail with `DataRange`.
//!
//!   IDENTITY  0x000..0x010  ( 16 B) - RO, stamped at boot, never saved
//!   TELEMETRY 0x010..0x0D0  (192 B) - RO from host but the clearable counters
//!   CONTROL   0x0D0..0x150  (128 B) - RW volatile
//!   CONFIG    0x150..0x1C0  (112 B) - persistent via MGMT SAVE
//!   CALIB     0x1C0..0x2C0  (256 B) - persistent via MGMT SAVE, own image
//!   PROFILE   0x2C0..0x300  ( 64 B) - read-profile span words (sec 5.2),
//!                                     saved with CONFIG
//!   BURST     0x300..0x400  (256 B) - RO paged shunt-capture readback
//!
//! Everything a SAVE keeps is one run, `CONFIG_BASE_ADDR..BURST_BASE_ADDR`;
//! everything in front of it is live.
//!
//! Owners go through `RegionStorage::with`/`with_mut` on the storage cell.
//! Cross-domain readers that must avoid forming `&T` (aliasing-sensitive
//! paths) use raw-pointer reads via `RegionStorageRaw::region_ptr`.

pub mod burst;
pub mod calib;
pub mod config;
pub mod control;
pub(crate) mod hooks;
pub mod identity;
pub mod profile;
pub mod telemetry;

pub use burst::{BurstRegs, BurstWindow};
pub use calib::{
    CalibBoard, CalibCharacterization, CalibCurrentSense, CalibGear, CalibKinematics, CalibMotor,
    CalibNtc, CalibPot, CalibRegs, CalibSense, CalibSenseExt, CalibSupply, CalibThermal,
    CalibTiming, CalibVoltageSense, Characterization, NtcSite,
};
pub use config::{
    BaudRate, ConfigCommon, ConfigFaultCfg, ConfigFusion, ConfigLimits, ConfigLoopCurrent,
    ConfigLoopPosition, ConfigLoopVelocity, ConfigPosPhys, ConfigPosSoft, ConfigRegs,
    ConfigThermal, StallResponse,
};
pub use control::{ControlBurst, ControlLifecycle, ControlRegs, Mode};
pub use identity::{IdentityCommon, IdentityRegs};
pub use profile::{PROFILE_SLOTS, ProfileRegs, ProfileSlots, SPANS_PER_SLOT};
pub use telemetry::{
    TelemetryCommon, TelemetryEstimates, TelemetryHealth, TelemetryRefs, TelemetryRegs,
    TelemetryState, TelemetryTick,
};

use crate::regions::config::{ConfigDefaults, ProtectionSeed};
use control_table::{RegionStorage, Table};
use osc_protocol::table;

pub const IDENTITY_REGION_SIZE: u16 = 16;
pub const TELEMETRY_REGION_SIZE: u16 = 192;
pub const CONTROL_REGION_SIZE: u16 = 128;
pub const CONFIG_REGION_SIZE: u16 = 112;
pub const CALIB_REGION_SIZE: u16 = 256;
pub const PROFILE_REGION_SIZE: u16 = 64;
pub const BURST_REGION_SIZE: u16 = 256;

pub const IDENTITY_BASE_ADDR: u16 = 0x000;
pub const TELEMETRY_BASE_ADDR: u16 = 0x010;
pub const CONTROL_BASE_ADDR: u16 = 0x0D0;
pub const CONFIG_BASE_ADDR: u16 = 0x150;
pub const CALIB_BASE_ADDR: u16 = 0x1C0;
pub const PROFILE_BASE_ADDR: u16 = 0x2C0;
pub const BURST_BASE_ADDR: u16 = 0x300;

/// The saved run: CONFIG, CALIB and PROFILE, adjacent in that order.
pub const SAVED_START: u16 = CONFIG_BASE_ADDR;
/// Exclusive end of the saved run.
pub const SAVED_END: u16 = PROFILE_BASE_ADDR + PROFILE_REGION_SIZE;

const _: () = assert!(
    CALIB_BASE_ADDR == CONFIG_BASE_ADDR + CONFIG_REGION_SIZE
        && PROFILE_BASE_ADDR == CALIB_BASE_ADDR + CALIB_REGION_SIZE,
    "the saved regions are adjacent: CONFIG, CALIB, PROFILE"
);

#[repr(C)]
#[derive(Table)]
#[ct_table(size = 1024, hooks = crate::regions::hooks::ControlTableHookEvents)]
pub struct ControlTable {
    pub identity: IdentityRegs,
    pub telemetry: TelemetryRegs,
    pub control: ControlRegs,
    pub config: ConfigRegs,
    pub calib: CalibRegs,
    pub profile: ProfileRegs,
    pub burst: BurstRegs,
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
            cfg.thermal.thermal_tau_s = p.thermal_tau_s;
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
            let common = &mut t.identity.common;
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
    /// (protocol sec 5.5), each into its CALIB block - board facts, not
    /// host-writable state. Caller must be sole writer (install-time,
    /// pre-IRQ).
    pub fn seed_calib_sense(&self, sense: &CalibSense, ext: &CalibSenseExt, pwm_period_ticks: u16) {
        // SAFETY: install-time, pre-IRQ, sole writer.
        self.with_mut(|t| {
            let c = &mut t.calib;
            c.ntc.ntc_pullup_ohm = ext.ntc_pullup_ohm;
            c.ntc.ntc_r25_ohm = ext.ntc_r25_ohm;
            c.ntc.ntc_beta = ext.ntc_beta;
            c.supply.vdd_mv = sense.vdd_mv;
            c.supply.rail_drop_mv = ext.rail_drop_mv;
            c.current_sense.shunt_r_mohm = sense.shunt_r_mohm;
            c.current_sense.shunt_gain_milli = sense.shunt_gain_milli;
            let v = &mut c.voltage_sense;
            v.vbus_div_top_ohm = ext.vbus_div_top_ohm;
            v.vbus_div_bot_ohm = ext.vbus_div_bot_ohm;
            v.vmotor_div_top_ohm = sense.vmotor_div_top_ohm;
            v.vmotor_div_bot_ohm = sense.vmotor_div_bot_ohm;
            v.vmotor_bias_top_ohm = ext.vmotor_bias_top_ohm;
            v.vmotor_bias_bot_ohm = ext.vmotor_bias_bot_ohm;
            v.vmotor_bias_nom_counts = ext.vmotor_bias_nom_counts;
            let tm = &mut c.timing;
            tm.tick_hz = sense.tick_hz;
            tm.pwm_period_ticks = pwm_period_ticks;
            tm.i_window_min_ticks = sense.i_window_min_ticks;
            tm.v_window_min_ticks = sense.v_window_min_ticks;
        });
    }

    /// Stamp the RO board facts (protocol sec 5.5), each into its CALIB
    /// block. Caller must be sole writer (install-time, pre-IRQ), after the
    /// calib overlay.
    #[inline(never)]
    pub fn seed_calib_board(&self, board: &CalibBoard, ntc_site: NtcSite) {
        // SAFETY: install-time, pre-IRQ, sole writer.
        self.with_mut(|t| {
            let c = &mut t.calib;
            c.ntc_site.ntc_site = ntc_site as u8;
            c.supply.rail_source_mohm = board.rail_source_mohm;
            c.current_sense.oc_trip_ma = board.oc_trip_ma;
            c.current_sense.oc_trip_us = board.oc_trip_us;
            c.timing.bridge_min_ticks = board.bridge_min_ticks;
            let dst = core::ptr::from_mut(&mut c.characterization).cast::<u16>();
            let src = core::ptr::from_ref(&board.characterization).cast::<u16>();
            // The opaque count keeps the copy a loop (unrolled, it is a
            // load and a store per word); the volatile store keeps it from
            // becoming the memcpy a struct assignment lowers to, which the
            // no-mem gate refuses outside bringup.
            let words = core::hint::black_box(core::mem::size_of::<CalibCharacterization>() / 2);
            for i in 0..words {
                // SAFETY: CalibCharacterization is repr(C) halfwords; `i` is
                // inside both.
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
    use super::identity::addr as identity_addr;
    use super::table;
    use super::telemetry::addr as telemetry_addr;
    use control_table::RegionStorage;
    use control_table::descriptor::{EnumVariant, FieldKind};

    #[test]
    fn seed_identity_stamps_the_block() {
        let table = crate::ControlTableCell::new();
        table.seed_identity(0x0101, 3);
        table.with(|t| {
            assert_eq!(t.identity.common.model_number, 0x0101);
            assert_eq!(t.identity.common.hardware_revision, 3);
            assert_eq!(t.identity.common.firmware_version, crate::FIRMWARE_VERSION);
            assert_ne!(t.identity.common.capability_flags & table::CAP_TEL_ROWS, 0);
            assert_eq!(
                t.identity.common.capability_flags & table::CAP_EXPERIMENT != 0,
                cfg!(feature = "experiment")
            );
            assert_eq!(t.identity.common.tel_row_bytes_max, 12);
            assert_eq!(t.identity.common.tel_chunks_max, 2);
        });
    }

    /// Pins the struct layout to the protocol sec 5.4 common register
    /// blocks: identity at the table's front, status at TELEMETRY's front,
    /// the bus settings at CONFIG's front. Every generated field address
    /// equals its protocol const, and each block starts and ends where the
    /// protocol says.
    #[test]
    fn common_register_block_offsets_match_the_protocol() {
        // protocol sec 5.4: three blocks, each at its region's front
        assert_eq!((table::IDENTITY_START, table::IDENTITY_END), (0x000, 0x010));
        assert_eq!(
            (table::TELEMETRY_COMMON_START, table::TELEMETRY_COMMON_END),
            (0x010, 0x030)
        );
        assert_eq!(
            (table::CONFIG_COMMON_START, table::CONFIG_COMMON_END),
            (0x150, 0x160)
        );
        assert_eq!((table::PROFILE_START, table::PROFILE_END), (0x2C0, 0x300));
        assert_eq!(super::IDENTITY_BASE_ADDR, table::IDENTITY_START);
        assert_eq!(
            super::IDENTITY_BASE_ADDR + super::IDENTITY_REGION_SIZE,
            table::IDENTITY_END
        );
        assert_eq!(identity_addr::common::MODEL_NUMBER, table::MODEL_NUMBER);
        assert_eq!(
            identity_addr::common::FIRMWARE_VERSION,
            table::FIRMWARE_VERSION
        );
        assert_eq!(
            identity_addr::common::HARDWARE_REVISION,
            table::HARDWARE_REVISION
        );
        assert_eq!(
            identity_addr::common::CAPABILITY_FLAGS,
            table::CAPABILITY_FLAGS
        );
        assert_eq!(
            identity_addr::common::TEL_ROW_BYTES_MAX,
            table::TEL_ROW_BYTES_MAX
        );
        assert_eq!(identity_addr::common::TEL_CHUNKS_MAX, table::TEL_CHUNKS_MAX);

        assert_eq!(super::TELEMETRY_BASE_ADDR, table::TELEMETRY_COMMON_START);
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
            telemetry_addr::state::MODE_ACTIVE,
            table::TELEMETRY_COMMON_END
        );

        assert_eq!(super::CONFIG_BASE_ADDR, table::CONFIG_COMMON_START);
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

    fn at(name: &str) -> u16 {
        ControlTable::FIELDS
            .iter()
            .find(|d| d.name == name)
            .unwrap_or_else(|| panic!("no field {name}"))
            .addr
    }

    /// The first field of each group in `region`, in the outline's order,
    /// and nothing of the region in front of the first.
    fn groups(base: u16, size: u16, starts: &[(&str, u16)]) {
        assert!(starts[0].1 >= base);
        for (name, addr) in starts {
            assert_eq!(at(name), *addr, "{name}");
            assert!((base..base + size).contains(addr), "{name}");
        }
        for w in starts.windows(2) {
            assert!(w[0].1 < w[1].1, "{} before {}", w[0].0, w[1].0);
        }
    }

    /// The regions in the order a user meets a servo: who it is, what it is
    /// doing, what it is told, how it is set up, what it learned; then the
    /// two tools. Each starts on 16 B and the seven tile the table.
    #[test]
    fn the_regions_read_in_the_users_order() {
        use super::*;
        let regions = [
            (IDENTITY_BASE_ADDR, IDENTITY_REGION_SIZE, 0x000, 16),
            (TELEMETRY_BASE_ADDR, TELEMETRY_REGION_SIZE, 0x010, 192),
            (CONTROL_BASE_ADDR, CONTROL_REGION_SIZE, 0x0D0, 128),
            (CONFIG_BASE_ADDR, CONFIG_REGION_SIZE, 0x150, 112),
            (CALIB_BASE_ADDR, CALIB_REGION_SIZE, 0x1C0, 256),
            (PROFILE_BASE_ADDR, PROFILE_REGION_SIZE, 0x2C0, 64),
            (BURST_BASE_ADDR, BURST_REGION_SIZE, 0x300, 256),
        ];
        let mut end = 0;
        for (base, size, want_base, want_size) in regions {
            assert_eq!((base, size), (want_base, want_size));
            assert_eq!(base, end, "regions are adjacent");
            assert!(base.is_multiple_of(16));
            end = base + size;
        }
        assert_eq!(end as usize, core::mem::size_of::<ControlTable>());
    }

    /// TELEMETRY is one region behind the status block: state, estimates,
    /// the tick block, references, chip health, the bench readback. The
    /// tick block keeps the ADC's two scans at its front, so `pos` sits
    /// 18 B in and the common rows are each at most two chunks of 12 B.
    #[test]
    fn telemetry_is_one_region() {
        use super::telemetry::addr::tick;
        groups(
            super::TELEMETRY_BASE_ADDR,
            super::TELEMETRY_REGION_SIZE,
            &[
                ("fault_flags", 0x010),
                ("mode_active", 0x030),
                ("theta_hat_q16", 0x034),
                ("pos", 0x05E),
                ("current_bias_counts", 0x07C),
                ("tick_load_mean_q15", 0x086),
                ("bench_omega_ref_q16", 0x094),
            ],
        );
        assert_eq!(super::telemetry::addr::tick::POS, tick::POS);
        assert_eq!(
            offset_of_tick_pos(),
            18,
            "the scans land ahead of pos at the tick block's front"
        );
        assert_eq!(tick::SAMPLE_TICK, 0x078);
        assert_eq!(
            [at("t_ntc_cc"), at("therm_flags"), at("omega_hat_src")],
            [0x044, 0x046, 0x047]
        );
        assert_eq!(
            [at("write_late_count"), at("tel_drop_count")],
            [0x08C, 0x08E]
        );
        assert_eq!(
            core::mem::size_of::<super::TelemetryRegs>(),
            super::TELEMETRY_REGION_SIZE as usize
        );
        let f = ControlTable::FIELDS;
        let by = |n: &str| f.iter().find(|d| d.name == n).unwrap();
        for name in [
            "crc_fail_count",
            "framing_drop_count",
            "tick_over_count",
            "tick_lost_count",
            "tel_drop_count",
            "write_late_count",
        ] {
            assert!(by(name).writable, "{name} is host-clearable");
        }
        let lo = super::TELEMETRY_BASE_ADDR;
        let hi = lo + super::TELEMETRY_REGION_SIZE;
        for d in f.iter().filter(|d| (lo..hi).contains(&d.addr)) {
            if !d.name.ends_with("_count") {
                assert!(!d.writable, "{} must stay RO", d.name);
            }
        }
    }

    fn offset_of_tick_pos() -> u16 {
        super::telemetry::addr::tick::POS
            - core::mem::offset_of!(ControlTable, telemetry.tick) as u16
    }

    /// CONTROL: the drive commands (the kernel's 20 B copy), the position
    /// table window, the TEL arm, the burst arm, the bench block.
    #[test]
    fn control_reads_in_the_outlines_order() {
        groups(
            super::CONTROL_BASE_ADDR,
            super::CONTROL_REGION_SIZE,
            &[
                ("torque_enable", 0x0D0),
                ("pos_lut_page", 0x0E4),
                ("tel_chunk0_addr", 0x128),
                ("burst_duty_q15", 0x132),
                ("bench_lamp_ticks", 0x138),
            ],
        );
        assert_eq!(
            [
                at("mode"),
                at("stall_permit"),
                at("goal_duty"),
                at("goal_current"),
                at("goal_velocity"),
                at("goal_position"),
                at("bus_deadman_ticks"),
            ],
            [0x0D1, 0x0D2, 0x0D4, 0x0D6, 0x0D8, 0x0DC, 0x0E0]
        );
        assert_eq!(core::mem::size_of::<super::ControlLifecycle>(), 20);
        assert_eq!(
            [at("pos_lut_points"), at("pos_lut_state"), at("tel_count")],
            [0x0E6, 0x126, 0x130]
        );
        assert_eq!(at("bench_inject_half_periods"), 0x13C);
        assert_eq!(
            core::mem::size_of::<super::ControlRegs>(),
            super::CONTROL_REGION_SIZE as usize
        );
        let f = ControlTable::FIELDS;
        let by = |n: &str| f.iter().find(|d| d.name == n).unwrap();
        assert!(!by("pos_lut_state").writable);
        assert_eq!(by("pos_lut_points").kind, FieldKind::Bytes);
    }

    /// CONFIG: the bus settings, then the settings in the outline's order:
    /// travel, drive, protection, motion, tuning. The soft pair sits on a
    /// multiple of 8 (`off_pair`).
    #[test]
    fn config_reads_in_the_outlines_order() {
        groups(
            super::CONFIG_BASE_ADDR,
            super::CONFIG_REGION_SIZE,
            &[
                ("id", 0x150),
                ("pos_min_phys_counts", 0x160),
                ("drive_polarity", 0x170),
                ("current_limit_counts", 0x172),
                ("stall_response", 0x177),
                ("rail_fold_q8", 0x184),
                ("pos_error_counts", 0x186),
                ("sensor_delta_max", 0x18C),
                ("cutoff_cc", 0x190),
                ("speed_ceiling_cps", 0x196),
                ("p_kp_q88", 0x19E),
                ("v_kp_q88", 0x1A0),
                ("i_kp_q88", 0x1A8),
                ("l1_q016", 0x1B0),
            ],
        );
        assert_eq!(at("pos_min_soft_counts"), 0x168);
        assert_eq!(at("pot_fast_counts_per_a"), 0x1B8);
        assert_eq!(
            core::mem::size_of::<super::ConfigRegs>(),
            super::CONFIG_REGION_SIZE as usize
        );
        let f = ControlTable::FIELDS;
        for name in ["pot_steady_counts_per_a", "pot_fast_counts_per_a"] {
            let d = f.iter().find(|d| d.name == name).unwrap();
            assert!(d.writable, "{name}");
            assert_eq!(
                (d.min, d.max),
                (None, Some(super::config::POT_COUNTS_PER_A_MAX as i32)),
                "{name}"
            );
        }
    }

    /// CALIB: the motor, the thermal model, the position sensor, the gear,
    /// the ADC, then the read-only board facts by subject. The kernel's
    /// span ends on a word at the thermal model's end.
    #[test]
    fn calib_reads_in_the_outlines_order() {
        use super::calib::{CalibCharacterization, SETTLE_WORDS};
        groups(
            super::CALIB_BASE_ADDR,
            super::CALIB_REGION_SIZE,
            &[
                ("r_q12", 0x1C0),
                ("th_rise_q016", 0x1D8),
                ("raw_min", 0x1E4),
                ("gear_ratio_centi", 0x1EC),
                ("adc_wide_mid_q4", 0x1EF),
                ("ntc_site", 0x1FF),
                ("vdd_mv", 0x206),
                ("shunt_r_mohm", 0x20C),
                ("vbus_div_top_ohm", 0x214),
                ("tick_hz", 0x222),
                ("i_settle_start_ticks", 0x22C),
            ],
        );
        assert_eq!(
            [
                at("ke_uvs_per_rad"),
                at("ke_vpc_q412"),
                at("recip_ke_q610"),
                at("fric_breakaway_counts"),
                at("g_window_q016"),
            ],
            [0x1C2, 0x1C4, 0x1C6, 0x1CE, 0x1D4]
        );
        assert_eq!(crate::kernel::SPAN_END, 0x1E4);
        let f = ControlTable::FIELDS;
        let d = f.iter().find(|d| d.name == "adc_wide_mid_q4").unwrap();
        assert_eq!(d.width, crate::adc::ADC_WIDE_SLOTS as u16);
        assert!(d.writable);
        let s = f.iter().find(|d| d.name == "i_settle_q15").unwrap();
        assert_eq!(s.width, 2 * SETTLE_WORDS as u16);
        let tail = 0x22C + core::mem::size_of::<CalibCharacterization>() as u16;
        assert_eq!(tail, 0x26E);
        let rw_end = at("ntc_site");
        assert!(
            f.iter()
                .filter(|d| (super::CALIB_BASE_ADDR..rw_end).contains(&d.addr))
                .all(|d| d.writable),
            "what identification learned is host-written"
        );
        assert!(
            f.iter()
                .filter(|d| (rw_end..tail).contains(&d.addr))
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

    /// Pins the BURST section to its base and its one-READ geometry: the
    /// identification instrument is the last region.
    #[test]
    fn burst_region_is_one_read_wide() {
        use super::burst::{self, addr::window};
        assert_eq!(super::BURST_BASE_ADDR, 0x300);
        assert_eq!(window::BURST_PAGE_ECHO, super::BURST_BASE_ADDR);
        assert_eq!(window::BURST_SAMPLES_LEN, 0x3F2);
        assert_eq!(window::BURST_RESTORE_DIR, 0x3FB);
        assert_eq!(window::BURST_CHANS_ECHO, 0x3FC);
        assert_eq!(window::BURST_FRAME_LEN, 0x3FD);
        assert_eq!(burst::BURST_LEN, burst::PAGES * burst::PAGE_SAMPLES);
    }

    /// Inside every region, outside the protocol blocks' reserved bytes,
    /// the ADC's scan landing and the tails, no gap between two fields is
    /// wider than alignment needs: 1 B, or the 2 B that put an i32 on 4.
    #[test]
    fn no_hole_is_wider_than_alignment_needs() {
        use super::*;
        let f = ControlTable::FIELDS;
        // (gap start, width): the protocol blocks' reserved bytes, the
        // ADC's landing ahead of `pos`, the room the kernel's 20 B drive
        // copy holds and the pad that ends its span on a word.
        let allowed: [(u16, u16); 7] = [
            (0x009, 1),
            (0x00C, 4),
            (0x01C, 20),
            (0x04C, 18),
            (0x0E2, 2),
            (0x154, 12),
            (0x1D6, 2),
        ];
        let ends = [
            TELEMETRY_BASE_ADDR,
            CONTROL_BASE_ADDR,
            CONFIG_BASE_ADDR,
            CALIB_BASE_ADDR,
            PROFILE_BASE_ADDR,
            BURST_BASE_ADDR,
            1024,
        ];
        for w in f.windows(2) {
            let (gap, width) = (w[0].addr + w[0].width, w[1].addr - (w[0].addr + w[0].width));
            if width == 0 || allowed.contains(&(gap, width)) {
                continue;
            }
            if ends.iter().any(|&e| w[1].addr >= e && gap < e) {
                // a region's tail: the next field opens the next region
                assert!(ends.contains(&w[1].addr), "{} opens no region", w[1].name);
                continue;
            }
            assert!(
                width == 1 || (width == 2 && w[1].width == 4),
                "{width} B hole at {gap:#05x} ahead of {}",
                w[1].name
            );
        }
    }

    #[test]
    fn no_field_names_the_encoder_words() {
        assert!(
            ControlTable::FIELDS
                .iter()
                .all(|d| d.name != "enc_a" && d.name != "enc_b")
        );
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
