//! A virgin servo on the class defaults: board data and the boot seed only,
//! nothing identified, nothing saved. The kernel drives the MG90-scale R-L
//! plant rig on the osc-dev-v006 sense chain (60 mohm, G 14.884).

use osc_integration::plant::{BIAS, FakeIo, RlPlant, TIMING, duty_of, kernel};
use osc_integration::sim::{
    DEV_V006_DEFAULTS as DEFAULTS, DEV_V006_PROTECTION as PROTECTION, DEV_V006_SENSE as SENSE,
    DEV_V006_SENSE_EXT as SENSE_EXT,
};
use osc_servo_core::kernel::phases::loops::faults::{CODE_CONFIG, CODE_NONE};
use osc_servo_core::regions::config::{STALL_TAU_TRIP_OFF, current_counts};
use osc_servo_core::{BaudRate, ImageState, Kernel, Mode, ProtectionSeed, RegionStorage, Shared};

/// `limit_flags` bit 5: the cap or the speed ceiling is unset.
const FLAG_UNSET: u8 = 1 << 5;
const GOAL_64: i16 = 20971;
const MID: u16 = 2050;

/// Boot as the chip does with both images erased: defaults, board data,
/// the measured shunt bias, both images on their defaults.
fn virgin() -> Shared {
    let sh = Shared::new();
    sh.table
        .seed_config_defaults(&DEFAULTS, &ProtectionSeed::from_sense(&PROTECTION, &SENSE));
    sh.table
        .seed_calib_sense(&SENSE, &SENSE_EXT, TIMING.pwm_arr);
    sh.table.seed_current_bias(BIAS);
    sh.publish_data_state(ImageState::Defaults, ImageState::Defaults);
    sh.table
        .with_mut(|t| t.control.lifecycle.mode = Mode::OpenLoop);
    sh
}

/// Per tick: the plant steps under the kernel's last write, the kernel
/// ticks on the frame. Returns (applied duty, winding current) per tick.
fn run(k: &mut Kernel<FakeIo>, sh: &Shared, p: &mut RlPlant, ticks: u32) -> Vec<(i16, i32)> {
    (0..ticks)
        .map(|_| {
            let duty = duty_of(k);
            k.on_scan(p.step(duty), sh);
            (duty_of(k), p.current())
        })
        .collect()
}

fn drive(sh: &Shared, goal: i16) {
    sh.table.with_mut(|t| {
        t.control.lifecycle.goal_duty = goal;
        t.control.lifecycle.torque_enable = true;
    });
}

fn faults(sh: &Shared) -> u8 {
    sh.table.with(|t| t.telemetry.common.fault_flags)
}

fn limit_flags(sh: &Shared) -> u8 {
    sh.table.with(|t| t.telemetry.state.limit_flags)
}

#[test]
fn virgin_openloop_run_never_collision_trips() {
    let sh = virgin();
    assert_eq!(
        sh.table.with(|t| t.config.limits.collision_trip_counts),
        STALL_TAU_TRIP_OFF
    );
    let mut k = kernel();
    let mut p = RlPlant::new(600);
    run(&mut k, &sh, &mut p, 400);
    for goal in [GOAL_64, -GOAL_64, 9830, 0] {
        let from = p.pos();
        drive(&sh, goal);
        let r = run(&mut k, &sh, &mut p, 3_000);
        assert_eq!(faults(&sh), 0, "goal {goal}");
        if goal != 0 {
            assert!(r.iter().any(|&(d, _)| d == goal), "goal {goal}: reached");
            assert!((p.pos() - from).abs() > 100, "goal {goal}: moved");
        }
        let tau_d = sh.table.with(|t| t.telemetry.estimates.tau_d_counts);
        assert_eq!(tau_d, 0, "goal {goal}");
    }
}

/// Every CONFIG field the osc-dev-v006 boot seed writes: the board's
/// protection values through its sense chain, and the core's own.
#[test]
fn the_dev_v006_boot_seed_is_pinned() {
    let sh = virgin();
    sh.table.with(|t| {
        let c = &t.config;
        let (phys, soft) = (&c.pos_phys, &c.pos_soft);
        assert_eq!(
            (phys.pos_min_phys_counts, phys.pos_max_phys_counts),
            (0, 4095)
        );
        assert_eq!((soft.pos_min_soft_counts, soft.pos_max_soft_counts), (0, 0));
        let common = &c.common;
        assert_eq!(
            (common.id, common.baud_rate_idx, common.response_deadline_us),
            (1, BaudRate::B1000000.as_idx(), 1000)
        );
        assert_eq!(c.loop_current.duty_max_q15, 32767);
        let p = &c.loop_position;
        assert_eq!((p.accel_limit_q88, p.pos_deadband_counts), (3840, 12));
        assert_eq!((p.speed_ceiling_cps, p.velocity_limit_cps), (0, 0));
        let f = &c.fusion;
        assert_eq!((f.l1_q016, f.l2_q88, f.l3_q88), (16384, 1024, 128));
        let l = &c.limits;
        assert_eq!(l.current_limit_counts, 0);
        assert!(l.drive_polarity);
        assert_eq!((l.stall_omega_max_cps, l.stall_time_ticks), (500, 10_000));
        assert_eq!((l.yield_current_counts, l.stall_release_counts), (277, 100));
        assert_eq!(l.collision_trip_counts, u16::MAX);
        assert_eq!((l.oc_trip_counts, l.oc_trip_ticks), (2439, 8));
        let th = &c.thermal;
        assert_eq!(
            (th.cutoff_cc, th.thermal_tau_s, th.thermal_tau2_s),
            (9000, 4, 0)
        );
        // the fold's floor is no CONFIG field: 3.5 V on the terminal taps,
        // over the 857-862 counts the rail reading stops at
        assert_eq!(osc_integration::sim::DEV_V006_RAIL_FLOOR_COUNTS, 869);
        let fc = &c.fault_cfg;
        assert_eq!(
            (fc.pos_error_counts, fc.pos_error_time_ticks),
            (400, 10_000)
        );
        assert_eq!((fc.sensor_delta_max, fc.sensor_bad_count), (256, 4));
        assert_eq!(fc.rail_fold_q8, 1430);
    });
}

/// One thermal limit, 90.00 C on the winding estimate.
#[test]
fn virgin_servo_cuts_off_at_90_c() {
    let sh = virgin();
    assert_eq!(sh.table.with(|t| t.config.thermal.cutoff_cc), 9000);
}

/// No cap is compiled in: a virgin servo's OpenLoop limiter runs under the
/// board's overcurrent trip, so a locked rotor takes the goal's duty in
/// full and draws what it drives, under the trip, with no fault inside
/// `stall_time_ticks`; `limit_flags` says a limit is unset.
#[test]
fn virgin_servo_stalls_under_the_board_trip() {
    for goal in [GOAL_64, -GOAL_64] {
        let sh = virgin();
        let (cap, trip) = sh.table.with(|t| {
            let l = &t.config.limits;
            (l.current_limit_counts, l.oc_trip_counts as i32)
        });
        assert_eq!(cap, 0, "unset");
        let mut k = kernel();
        let mut p = RlPlant::new(MID);
        p.locked = true;
        run(&mut k, &sh, &mut p, 400);
        drive(&sh, goal);
        // inside stall_time_ticks: the boot stall response is not under test
        let r = run(&mut k, &sh, &mut p, 8_000);
        let peak = r.iter().map(|&(_, i)| i.abs()).max().unwrap_or(0);
        assert!(r.iter().any(|&(d, _)| d == goal), "goal {goal}: applied");
        assert!(peak <= trip, "goal {goal}: peak {peak}");
        let (i_lim, flags) = sh.table.with(|t| {
            (
                t.telemetry.estimates.i_lim_counts as i32,
                t.telemetry.state.limit_flags,
            )
        });
        assert_eq!(i_lim, trip, "goal {goal}: the band is the trip");
        assert_ne!(flags & FLAG_UNSET, 0, "goal {goal}");
        assert_eq!(faults(&sh), 0, "goal {goal}");
    }
}

/// The factory block as a host meets it: `limit_flags` names the unset
/// limits with torque off, every closed mode is refused with the data
/// fault, and the cap alone does not lift it. Once calibration has written
/// both limits the flag clears and Current mode, which the virgin data
/// state leaves open, is admitted; Velocity stays refused on the virgin
/// data until a set is identified and saved.
#[test]
fn virgin_servo_admits_current_mode_once_both_limits_are_written() {
    let sh = virgin();
    let mut k = kernel();
    let mut p = RlPlant::new(MID);
    run(&mut k, &sh, &mut p, 400);
    assert_ne!(limit_flags(&sh) & FLAG_UNSET, 0, "torque off");
    let enable = |k: &mut Kernel<FakeIo>, p: &mut RlPlant, mode: Mode| {
        sh.table.with_mut(|t| {
            t.control.lifecycle.mode = mode;
            t.control.lifecycle.torque_enable = true;
        });
        run(k, &sh, p, 400);
        let code = sh.table.with(|t| t.telemetry.state.fault_code);
        sh.table
            .with_mut(|t| t.control.lifecycle.torque_enable = false);
        run(k, &sh, p, 40);
        code
    };
    for mode in [Mode::Current, Mode::Velocity, Mode::Position] {
        assert_eq!(enable(&mut k, &mut p, mode), CODE_CONFIG, "{mode:?}");
    }
    let commit = |f: &dyn Fn(&mut osc_servo_core::ControlTable)| {
        sh.config_commit_begin();
        sh.table.with_mut(f);
        sh.config_commit_end();
    };
    let cap = current_counts(
        500,
        SENSE.shunt_r_mohm,
        SENSE.shunt_gain_milli,
        SENSE.vdd_mv,
    );
    commit(&|t| t.config.limits.current_limit_counts = cap);
    run(&mut k, &sh, &mut p, 40);
    assert_ne!(limit_flags(&sh) & FLAG_UNSET, 0, "the cap alone");
    assert_eq!(
        enable(&mut k, &mut p, Mode::Current),
        CODE_CONFIG,
        "the cap alone"
    );
    commit(&|t| t.config.loop_position.speed_ceiling_cps = 1500);
    run(&mut k, &sh, &mut p, 40);
    assert_eq!(limit_flags(&sh) & FLAG_UNSET, 0, "both written");
    assert_eq!(enable(&mut k, &mut p, Mode::Current), CODE_NONE, "Current");
    assert_eq!(
        enable(&mut k, &mut p, Mode::Velocity),
        CODE_CONFIG,
        "Velocity"
    );
}
