//! A mode change starts the new mode at rest, whatever an earlier mode left
//! in the goals (protocol sec 5.7): the commit that changes `mode` puts
//! `goal_duty`, `goal_current` and `goal_velocity` at 0 and `goal_position`
//! at the present position, and a goal the same write carries lands over
//! that. Every host action here goes through the production dispatcher, on
//! the servo of record's rig (`mg90_d`).

use osc_integration::mg90::{self, Mg90};
use osc_integration::mg90_d;
use osc_integration::plant::FakeIo;
use osc_protocol::FrameBytes;
use osc_protocol::wire::ResultCode;
use osc_servo_core::kernel::phases::loops::faults::CODE_NONE;
use osc_servo_core::kernel::phases::loops::limits::flag;
use osc_servo_core::regions::control::addr::lifecycle::{
    GOAL_CURRENT, GOAL_DUTY, GOAL_POSITION, GOAL_VELOCITY, MODE, TORQUE_ENABLE,
};
use osc_servo_core::tel::Chunks;
use osc_servo_core::{
    BaudRate, ControlTable, Dispatch, Dispatched, Kernel, Mode, MotorCmd, Reboot, RegionStorage,
    Reply, Request, RequestCtx, SendError, Session, Shared, Status,
};

const MS: u32 = 20;
const SEED: u64 = 1;
/// The current a Current-mode run left behind: the bench report's.
const LEFT_CURRENT: i16 = -84;
/// The speed a Velocity-mode run left behind: the bench report's.
const LEFT_VELOCITY: i32 = -449;
/// A duty an OpenLoop run left behind, toward the low stop.
const LEFT_DUTY_Q15: i16 = -6000;
/// How far a shaft at rest may read from where it stood, counts: the
/// observer's noise and a hold's settle, well under any move.
const STILL_COUNTS: f64 = 20.0;

/// Acks nothing anywhere: these writes are judged by the table.
struct Quiet(Option<ResultCode>);

impl Reply for Quiet {
    fn send_status(&mut self, status: Status<'_>) -> Result<(), SendError> {
        self.0 = Some(status.result);
        Ok(())
    }
    fn send_status_gather(&mut self, r: ResultCode, _: bool, _: &[&[u8]]) -> Result<(), SendError> {
        self.0 = Some(r);
        Ok(())
    }
    fn stage_id(&mut self, _: u8) {}
    fn set_id(&mut self, _: u8) {}
    fn stage_baud(&mut self, _: BaudRate) {}
    fn set_response_deadline(&mut self, _: u16) {}
    fn tel_arm(&mut self, _: Chunks, _: u16) {}
    fn stage_reboot(&mut self, _: Reboot) {}
    fn begin_clock_cal(&mut self, _: u16, _: u8) {}
}

struct Rig {
    sh: Shared,
    k: Kernel<FakeIo>,
    p: Mg90,
    session: Session,
    mid: i32,
}

impl Rig {
    /// At the soft range's middle, the goal there, `cfg` over the set of
    /// record, torque off.
    fn new(cfg: impl FnOnce(&mut ControlTable)) -> Self {
        let sh = mg90_d::rig(cfg);
        let mid = sh.table.with(|t| {
            let s = &t.config.pos_soft;
            s.pos_min_soft_counts + (s.pos_max_soft_counts - s.pos_min_soft_counts) / 2
        });
        let mut r = Self {
            sh,
            k: mg90::kernel(),
            p: mg90_d::plant(mid as f64, SEED),
            session: Session::new(),
            mid,
        };
        r.write(GOAL_POSITION, &mid.to_le_bytes());
        r.run(20 * MS);
        r
    }

    /// One plain WRITE through the dispatcher, the verdict a pass.
    fn write(&mut self, addr: u16, data: &[u8]) {
        let mut reply = Quiet(None);
        let mut d = self.session.dispatcher(&self.sh);
        let req = Request::Write {
            addr,
            data: FrameBytes::from(data),
            hold: false,
        };
        if matches!(
            d.dispatch(&req, RequestCtx { may_reply: true }, &mut reply),
            Dispatched::Pending
        ) {
            // SAFETY: the request bytes outlive the verdict.
            unsafe { d.commit(&mut reply) };
        }
        assert_eq!(reply.0, Some(ResultCode::Ok), "write at {addr:#05x}");
    }

    fn run(&mut self, ticks: u32) {
        for _ in 0..ticks {
            let f = self.p.step(self.k.io.motor.last);
            self.k.on_scan(f, &self.sh);
        }
    }

    /// Ticks of `ticks` that drove the bridge: a zero width coasts.
    fn driven(&mut self, ticks: u32) -> u32 {
        (0..ticks)
            .map(|_| {
                self.run(1);
                matches!(self.k.io.motor.last, Some(MotorCmd::Drive { ticks, .. }) if ticks != 0)
                    as u32
            })
            .sum()
    }

    fn read<T>(&self, f: impl FnOnce(&ControlTable) -> T) -> T {
        self.sh.table.with(f)
    }

    fn code(&self) -> u8 {
        self.read(|t| t.telemetry.state.fault_code)
    }

    fn theta(&self) -> f64 {
        self.read(|t| t.telemetry.estimates.theta_hat_q16 as f64 / 65536.0)
    }
}

/// The bench report's trap: a Current-mode run leaves `goal_current` at
/// -84, the user picks Position and moves. The move runs under the cap
/// only if the cap is written after the mode, so here it runs at the full
/// limit: no GOAL flag, no position error, and the shaft lands within the
/// zone (twice the deadband) of the goal.
#[test]
fn a_current_goal_left_behind_does_not_cap_the_next_position_move() {
    let mut r = Rig::new(|t| t.control.lifecycle.mode = Mode::Current);
    r.write(TORQUE_ENABLE, &[1]);
    r.write(GOAL_CURRENT, &LEFT_CURRENT.to_le_bytes());
    r.run(100 * MS);
    r.write(MODE, &[Mode::Position as u8]);
    let goal = r.mid + 600;
    r.write(GOAL_POSITION, &goal.to_le_bytes());
    let mut capped = None;
    for n in 0..1500 {
        r.run(MS);
        let (flags, lim) = r.read(|t| {
            (
                t.telemetry.state.limit_flags,
                t.telemetry.estimates.i_lim_counts,
            )
        });
        if flags & flag::GOAL != 0 {
            capped.get_or_insert((n, lim));
        }
        assert_eq!(
            r.code(),
            CODE_NONE,
            "latched {n} ms into the move to {goal}, at {:.1}; capped from {capped:?} (ms, i_lim_counts)",
            r.theta()
        );
    }
    assert_eq!(
        capped, None,
        "a goal_current cap bound the move (ms, i_lim_counts)"
    );
    assert_eq!(r.read(|t| t.control.lifecycle.goal_current), 0);
    let zone = 2.0 * r.read(|t| t.config.loop_position.pos_deadband_counts) as f64;
    let at = r.p.sensed();
    assert!(
        (at - goal as f64).abs() <= zone,
        "rests at {at:.1}, goal {goal}"
    );
}

/// A cap written after the mode is the capped move: the GOAL flag names it
/// and `i_lim_counts` reads it.
#[test]
fn a_current_goal_written_after_the_mode_caps_the_move() {
    let mut r = Rig::new(|t| t.control.lifecycle.mode = Mode::Current);
    r.write(MODE, &[Mode::Position as u8]);
    r.write(GOAL_CURRENT, &LEFT_CURRENT.to_le_bytes());
    r.write(TORQUE_ENABLE, &[1]);
    r.run(50 * MS);
    r.write(GOAL_POSITION, &(r.mid + 600).to_le_bytes());
    r.run(50 * MS);
    let (flags, lim) = r.read(|t| {
        (
            t.telemetry.state.limit_flags,
            t.telemetry.estimates.i_lim_counts,
        )
    });
    assert_ne!(flags & flag::GOAL, 0, "limit_flags {flags:#04x}");
    assert_eq!(lim, LEFT_CURRENT.unsigned_abs());
}

/// Torque on in Position at the middle, then a Velocity run at the speed
/// the bench report left behind, which carries the shaft well off the
/// middle.
fn after_a_velocity_run() -> (Rig, f64) {
    let mut r = Rig::new(|_| {});
    r.write(MODE, &[Mode::Position as u8]);
    r.write(GOAL_POSITION, &r.mid.to_le_bytes());
    r.write(TORQUE_ENABLE, &[1]);
    r.run(200 * MS);
    r.write(MODE, &[Mode::Velocity as u8]);
    r.write(GOAL_VELOCITY, &LEFT_VELOCITY.to_le_bytes());
    r.run(400 * MS);
    let left = r.theta();
    assert!(
        r.mid as f64 - left > 100.0,
        "velocity moved the shaft only to {left:.1} from {}",
        r.mid
    );
    (r, left)
}

/// Position entered from Velocity holds where Velocity left the shaft: the
/// goal written before the Velocity run is not a move anyone asked for now.
#[test]
fn entering_position_holds_where_the_last_mode_left_the_shaft() {
    let (mut r, left) = after_a_velocity_run();
    r.write(MODE, &[Mode::Position as u8]);
    r.run(300 * MS);
    let held = r.theta();
    assert!(
        (held - left).abs() <= STILL_COUNTS,
        "entering Position moved the shaft from {left:.1} to {held:.1} (the goal before Velocity was {})",
        r.mid
    );
    assert_eq!(r.code(), CODE_NONE);
}

/// Velocity entered again after a detour through Position holds still: the
/// speed the first run left behind is not a speed anyone asked for now.
#[test]
fn entering_velocity_holds_still_until_a_speed_is_written() {
    let (mut r, _) = after_a_velocity_run();
    r.write(MODE, &[Mode::Position as u8]);
    r.run(300 * MS);
    let held = r.theta();
    r.write(MODE, &[Mode::Velocity as u8]);
    r.run(300 * MS);
    let still = r.theta();
    assert!(
        (still - held).abs() <= STILL_COUNTS,
        "entering Velocity moved the shaft from {held:.1} to {still:.1}"
    );
    assert_eq!(r.code(), CODE_NONE);
}

/// OpenLoop entered again after a detour through Position drives nothing:
/// the duty the first run left behind is not a drive anyone asked for now.
#[test]
fn entering_open_loop_drives_nothing_until_a_duty_is_written() {
    let mut r = Rig::new(|_| {});
    r.write(MODE, &[Mode::Position as u8]);
    r.write(TORQUE_ENABLE, &[1]);
    r.run(100 * MS);
    r.write(MODE, &[Mode::OpenLoop as u8]);
    r.write(GOAL_DUTY, &LEFT_DUTY_Q15.to_le_bytes());
    assert_ne!(
        r.driven(100 * MS),
        0,
        "the first OpenLoop run drove nothing"
    );
    r.write(MODE, &[Mode::Position as u8]);
    r.run(300 * MS);
    r.write(MODE, &[Mode::OpenLoop as u8]);
    let driven = r.driven(100 * MS);
    assert_eq!(driven, 0, "entering OpenLoop drove {driven} of 2000 ticks");
    assert_eq!(r.code(), CODE_NONE);
}
