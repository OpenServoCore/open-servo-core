//! Request-level spec tests for the single-shot [`Dispatcher`]. Each case
//! drives one decoded [`Request`] with a recording [`FakeReply`] and asserts on
//! the decoded reply shape (result / alert / data) plus any staged side effect.

use heapless::Vec;

use osc_protocol::FrameBytes;
use osc_protocol::table::STATUS_FLAG_UNSAVED;
use osc_protocol::wire::{MgmtOp, ResultCode};

use crate::regions::CONTROL_BASE_ADDR;
use crate::regions::config::BaudRate;
use crate::services::bus::Dispatcher;
use crate::tel::{Chunk, Chunks};
use crate::traits::{Dispatch, Dispatched, Reboot, Reply, Request, RequestCtx, SendError, Status};
use crate::{RegionStorage, Shared, StagedWrites};

/// One recorded `send_status` call.
struct Sent {
    result: ResultCode,
    alert: bool,
    data: Vec<u8, 256>,
}

struct FakeReply {
    sends: Vec<Sent, 8>,
    /// Span count of the last `send_status_gather` (0 = none seen).
    gather_spans: usize,
    staged_id: Option<u8>,
    /// `set_id` value, plus the send count at that instant -- ASSIGN must
    /// apply the id BEFORE its ack so the ack leaves from the new id (sec 9.2).
    set_id: Option<(u8, usize)>,
    staged_baud: Option<BaudRate>,
    response_deadline: Option<u16>,
    tel_arm: Option<(Chunks, u16)>,
    reboot: Option<Reboot>,
    clock_cal: Option<(u16, u8)>,
}

impl FakeReply {
    fn new() -> Self {
        Self {
            sends: Vec::new(),
            gather_spans: 0,
            staged_id: None,
            set_id: None,
            staged_baud: None,
            response_deadline: None,
            tel_arm: None,
            reboot: None,
            clock_cal: None,
        }
    }

    fn count(&self) -> usize {
        self.sends.len()
    }

    fn last(&self) -> &Sent {
        self.sends.last().expect("a status was sent")
    }
}

impl Reply for FakeReply {
    fn send_status(&mut self, status: Status<'_>) -> Result<(), SendError> {
        let mut data = Vec::new();
        data.extend_from_slice(status.data)
            .map_err(|_| SendError::Overflow)?;
        self.sends
            .push(Sent {
                result: status.result,
                alert: status.alert,
                data,
            })
            .map_err(|_| SendError::Overflow)?;
        Ok(())
    }

    fn send_status_gather(
        &mut self,
        result: ResultCode,
        alert: bool,
        spans: &[&[u8]],
    ) -> Result<(), SendError> {
        let mut data = Vec::new();
        for s in spans {
            data.extend_from_slice(s).map_err(|_| SendError::Overflow)?;
        }
        self.gather_spans = spans.len();
        self.sends
            .push(Sent {
                result,
                alert,
                data,
            })
            .map_err(|_| SendError::Overflow)?;
        Ok(())
    }

    fn stage_id(&mut self, id: u8) {
        self.staged_id = Some(id);
    }

    fn set_id(&mut self, id: u8) {
        self.set_id = Some((id, self.sends.len()));
    }

    fn stage_baud(&mut self, baud: BaudRate) {
        self.staged_baud = Some(baud);
    }

    fn set_response_deadline(&mut self, us: u16) {
        self.response_deadline = Some(us);
    }

    fn tel_arm(&mut self, chunks: Chunks, count: u16) {
        self.tel_arm = Some((chunks, count));
    }

    fn stage_reboot(&mut self, reboot: Reboot) {
        self.reboot = Some(reboot);
    }

    fn begin_clock_cal(&mut self, gap_us: u16, gaps: u8) {
        self.clock_cal = Some((gap_us, gaps));
    }
}

/// Dispatch one request and deliver a PASS verdict -- the common whole-exchange
/// shape (dispatch stages effects; the verdict commit promotes a staged table
/// effect, exactly as the bus does after a clean CRC).
fn go(shared: &Shared, staged: &mut StagedWrites, req: Request<'_>, may_reply: bool) -> FakeReply {
    let mut reply = FakeReply::new();
    let mut pending = None;
    let mut d = Dispatcher::new(shared, staged, &mut pending);
    if matches!(
        d.dispatch(&req, RequestCtx { may_reply }, &mut reply),
        Dispatched::Pending
    ) {
        // SAFETY: the request bytes outlive the verdict.
        unsafe { d.commit(&mut reply) };
    }
    reply
}

fn enable_torque(shared: &Shared) {
    shared
        .table
        .with_mut(|t| t.control.lifecycle.torque_enable = true);
}

// --- Ping -----------------------------------------------------------------

#[test]
fn ping_replies_model_and_firmware() {
    let shared = Shared::new();
    shared.table.with_mut(|t| {
        t.identity.common.model_number = 0x1234;
        t.identity.common.firmware_version = 0x7856;
    });
    let mut staged = StagedWrites::new();
    let reply = go(&shared, &mut staged, Request::Ping, true);
    assert_eq!(reply.count(), 1);
    assert_eq!(reply.last().result, ResultCode::Ok);
    assert_eq!(&reply.last().data[..], &[0x34, 0x12, 0x56, 0x78]);
}

#[test]
fn ping_silent_when_may_reply_false() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let reply = go(&shared, &mut staged, Request::Ping, false);
    assert_eq!(reply.count(), 0);
}

// --- Read -----------------------------------------------------------------

#[test]
fn read_returns_table_slice() {
    let shared = Shared::new();
    shared
        .table
        .with_mut(|t| t.identity.common.model_number = 0xABCD);
    let mut staged = StagedWrites::new();
    let reply = go(
        &shared,
        &mut staged,
        Request::Read { addr: 0, count: 2 },
        true,
    );
    assert_eq!(reply.last().result, ResultCode::Ok);
    assert_eq!(&reply.last().data[..], &[0xCD, 0xAB]);
}

#[test]
fn read_count_zero_rejects_range() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let reply = go(
        &shared,
        &mut staged,
        Request::Read { addr: 0, count: 0 },
        true,
    );
    assert_eq!(reply.last().result, ResultCode::Range);
    assert!(reply.last().data.is_empty());
}

#[test]
fn read_odd_addr_serves_bytes() {
    // sec 5: any read address is legal -- odd-addressed spans stage through the
    // chip CRC provider's copy path (sec 3.2); dispatch is parity-blind.
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let reply = go(
        &shared,
        &mut staged,
        Request::Read { addr: 1, count: 2 },
        true,
    );
    assert_eq!(reply.last().result, ResultCode::Ok);
    assert_eq!(reply.last().data.len(), 2);
}

#[test]
fn read_over_ceiling_rejects_limit() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let reply = go(
        &shared,
        &mut staged,
        Request::Read {
            addr: 0,
            count: 253,
        },
        true,
    );
    assert_eq!(reply.last().result, ResultCode::Limit);
}

#[test]
fn read_out_of_bounds_rejects_range() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let reply = go(
        &shared,
        &mut staged,
        Request::Read {
            addr: 0xFFFE,
            count: 1,
        },
        true,
    );
    assert_eq!(reply.last().result, ResultCode::Range);
}

#[test]
fn read_silent_when_may_reply_false() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let reply = go(
        &shared,
        &mut staged,
        Request::Read { addr: 0, count: 2 },
        false,
    );
    assert_eq!(reply.count(), 0);
}

// --- Profile read (sec 5.2) ---------------------------------------------------

use crate::regions::profile::span_word;

/// Slot 0 -> two spans: model_number (2 B at 0x000) and comms id (1 B).
fn seed_profile_slot0(shared: &Shared) {
    use crate::regions::config::addr::common::ID;
    shared.table.with_mut(|t| {
        t.identity.common.model_number = 0xABCD;
        t.config.common.id = 7;
        t.profile.slots.profile_words[0] = span_word(0, 2);
        t.profile.slots.profile_words[1] = span_word(ID, 1);
    });
}

#[test]
fn profile_read_gathers_spans_in_order() {
    let shared = Shared::new();
    seed_profile_slot0(&shared);
    let mut staged = StagedWrites::new();
    let reply = go(&shared, &mut staged, Request::ReadProfile { slot: 0 }, true);
    assert_eq!(reply.last().result, ResultCode::Ok);
    assert_eq!(&reply.last().data[..], &[0xCD, 0xAB, 7]);
    assert_eq!(reply.gather_spans, 2);
}

#[test]
fn profile_read_skips_disabled_words() {
    let shared = Shared::new();
    shared.table.with_mut(|t| {
        t.identity.common.model_number = 0xABCD;
        // Hole at word 0 and word 2: disabled words are skipped, not
        // terminators (sec 5.2).
        t.profile.slots.profile_words[1] = span_word(0, 1);
        t.profile.slots.profile_words[3] = span_word(1, 1);
    });
    let mut staged = StagedWrites::new();
    let reply = go(&shared, &mut staged, Request::ReadProfile { slot: 0 }, true);
    assert_eq!(reply.last().result, ResultCode::Ok);
    assert_eq!(&reply.last().data[..], &[0xCD, 0xAB]);
    assert_eq!(reply.gather_spans, 2);
}

#[test]
fn profile_read_bad_slot_rejects_range() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let reply = go(&shared, &mut staged, Request::ReadProfile { slot: 4 }, true);
    assert_eq!(reply.last().result, ResultCode::Range);
    assert!(reply.last().data.is_empty());
}

#[test]
fn profile_read_empty_slot_rejects_range() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let reply = go(&shared, &mut staged, Request::ReadProfile { slot: 1 }, true);
    assert_eq!(reply.last().result, ResultCode::Range);
}

#[test]
fn profile_read_oob_span_rejects_range() {
    let shared = Shared::new();
    // addr 1020 + count 8 overruns the 1024 B table.
    shared
        .table
        .with_mut(|t| t.profile.slots.profile_words[0] = span_word(1020, 8));
    let mut staged = StagedWrites::new();
    let reply = go(&shared, &mut staged, Request::ReadProfile { slot: 0 }, true);
    assert_eq!(reply.last().result, ResultCode::Range);
}

#[test]
fn profile_read_over_ceiling_rejects_limit() {
    let shared = Shared::new();
    // 5 x 63 B = 315 B > MAX_PAYLOAD.
    shared.table.with_mut(|t| {
        for w in &mut t.profile.slots.profile_words[..5] {
            *w = span_word(0, 63);
        }
    });
    let mut staged = StagedWrites::new();
    let reply = go(&shared, &mut staged, Request::ReadProfile { slot: 0 }, true);
    assert_eq!(reply.last().result, ResultCode::Limit);
}

#[test]
fn profile_read_silent_when_may_reply_false() {
    let shared = Shared::new();
    seed_profile_slot0(&shared);
    let mut staged = StagedWrites::new();
    let reply = go(
        &shared,
        &mut staged,
        Request::ReadProfile { slot: 0 },
        false,
    );
    assert_eq!(reply.count(), 0);
}

// --- Write ----------------------------------------------------------------

#[test]
fn write_acks_ok_and_mutates() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let reply = go(
        &shared,
        &mut staged,
        Request::Write {
            addr: CONTROL_BASE_ADDR,
            data: FrameBytes::from(&[1][..]),
            hold: false,
        },
        true,
    );
    assert_eq!(reply.last().result, ResultCode::Ok);
    assert!(reply.last().data.is_empty());
    assert!(shared.table.with(|t| t.control.lifecycle.torque_enable));
}

#[test]
fn write_validation_reject_maps_to_validation() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    // 2 is outside a bool field's allowed {0, 1} -- a field-rule rejection.
    let reply = go(
        &shared,
        &mut staged,
        Request::Write {
            addr: CONTROL_BASE_ADDR,
            data: FrameBytes::from(&[2][..]),
            hold: false,
        },
        true,
    );
    assert_eq!(reply.last().result, ResultCode::Validation);
}

/// The brush resistance is refused over the stored winding's: the rule
/// reads `r_q12` as it stands, so a write that carries both lands the
/// winding first.
#[test]
fn a_brush_resistance_over_the_winding_is_refused() {
    use crate::regions::calib::addr::motor::{R_BRUSH_Q12, R_Q12};
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let mut go = |addr, data: &[u8]| go(&shared, &mut staged, write(addr, data, false), true);
    assert_eq!(
        go(R_BRUSH_Q12, &1u16.to_le_bytes()).last().result,
        ResultCode::Validation,
        "no winding stored"
    );
    assert_eq!(go(R_BRUSH_Q12, &[0, 0]).last().result, ResultCode::Ok);
    assert_eq!(
        go(R_Q12, &3725u16.to_le_bytes()).last().result,
        ResultCode::Ok
    );
    for (x, want) in [
        (1093u16, ResultCode::Ok),
        (3725, ResultCode::Ok),
        (3726, ResultCode::Validation),
        (u16::MAX, ResultCode::Validation),
    ] {
        assert_eq!(go(R_BRUSH_Q12, &x.to_le_bytes()).last().result, want, "{x}");
    }
    assert_eq!(shared.table.with(|t| t.calib.motor.r_brush_q12), 3725);
    // r_q12 through ke_vpc_q412, then the pair, in one write
    let at = (R_BRUSH_Q12 - R_Q12) as usize;
    let mut set = [0u8; 64];
    set[..2].copy_from_slice(&5000u16.to_le_bytes());
    set[at..at + 4].copy_from_slice(&[0x88, 0x13, 0xec, 0x09]);
    let set = &set[..at + 4];
    assert_eq!(go(R_Q12, set).last().result, ResultCode::Ok);
    let m = shared.table.with(|t| t.calib.motor);
    assert_eq!((m.r_q12, m.r_brush_q12, m.brush_cps), (5000, 5000, 2540));
}

/// The position reading's current terms take their bound and refuse a
/// value over it, leaving the stored one.
#[test]
fn the_current_terms_are_refused_over_their_bound() {
    use crate::regions::config::POT_COUNTS_PER_A_MAX;
    use crate::regions::config::addr::fusion::{POT_FAST_COUNTS_PER_A, POT_STEADY_COUNTS_PER_A};
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let mut go = |addr, data: &[u8]| go(&shared, &mut staged, write(addr, data, false), true);
    for addr in [POT_STEADY_COUNTS_PER_A, POT_FAST_COUNTS_PER_A] {
        for (x, want) in [
            (POT_COUNTS_PER_A_MAX, ResultCode::Ok),
            (POT_COUNTS_PER_A_MAX + 1, ResultCode::Validation),
            (u16::MAX, ResultCode::Validation),
        ] {
            assert_eq!(go(addr, &x.to_le_bytes()).last().result, want, "{addr} {x}");
        }
    }
    let f = shared.table.with(|t| t.config.fusion);
    assert_eq!(
        (f.pot_steady_counts_per_a, f.pot_fast_counts_per_a),
        (POT_COUNTS_PER_A_MAX, POT_COUNTS_PER_A_MAX)
    );
}

/// osc separates write from persistence (sec 9.4): config writes are never
/// torque-gated -- only MGMT SAVE is.
#[test]
fn write_config_allowed_with_torque_on() {
    use crate::regions::config::addr::common::ID;
    let shared = Shared::new();
    enable_torque(&shared);
    let mut staged = StagedWrites::new();
    let reply = go(
        &shared,
        &mut staged,
        Request::Write {
            addr: ID,
            data: FrameBytes::from(&[5][..]),
            hold: false,
        },
        true,
    );
    assert_eq!(reply.last().result, ResultCode::Ok);
    assert_eq!(shared.table.with(|t| t.config.common.id), 5);
    assert_eq!(reply.staged_id, Some(5));
}

#[test]
fn write_applies_even_when_may_reply_false() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let reply = go(
        &shared,
        &mut staged,
        Request::Write {
            addr: CONTROL_BASE_ADDR,
            data: FrameBytes::from(&[1][..]),
            hold: false,
        },
        false,
    );
    assert_eq!(reply.count(), 0);
    assert!(shared.table.with(|t| t.control.lifecycle.torque_enable));
}

#[test]
fn write_id_stages_via_reply() {
    use crate::regions::config::addr::common::ID;
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let reply = go(
        &shared,
        &mut staged,
        Request::Write {
            addr: ID,
            data: FrameBytes::from(&[42][..]),
            hold: false,
        },
        true,
    );
    assert_eq!(reply.last().result, ResultCode::Ok);
    assert_eq!(reply.staged_id, Some(42));
}

#[test]
fn write_baud_stages_via_reply() {
    use crate::regions::config::addr::common::BAUD_RATE_IDX;
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let reply = go(
        &shared,
        &mut staged,
        Request::Write {
            addr: BAUD_RATE_IDX,
            data: FrameBytes::from(&[BaudRate::B2000000 as u8][..]),
            hold: false,
        },
        true,
    );
    assert_eq!(reply.last().result, ResultCode::Ok);
    assert_eq!(reply.staged_baud, Some(BaudRate::B2000000));
}

#[test]
fn write_response_deadline_sets_via_reply() {
    use crate::regions::config::addr::common::RESPONSE_DEADLINE_US;
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let reply = go(
        &shared,
        &mut staged,
        Request::Write {
            addr: RESPONSE_DEADLINE_US,
            data: FrameBytes::from(&200u16.to_le_bytes()[..]),
            hold: false,
        },
        true,
    );
    assert_eq!(reply.last().result, ResultCode::Ok);
    assert_eq!(reply.response_deadline, Some(200));
}

// --- Hold write + commit --------------------------------------------------

#[test]
fn hold_write_stages_without_touching_live_table() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let reply = go(
        &shared,
        &mut staged,
        Request::Write {
            addr: CONTROL_BASE_ADDR,
            data: FrameBytes::from(&[1][..]),
            hold: true,
        },
        true,
    );
    assert_eq!(reply.last().result, ResultCode::Ok);
    assert!(!shared.table.with(|t| t.control.lifecycle.torque_enable));

    let reply = go(&shared, &mut staged, Request::Commit, true);
    assert_eq!(reply.last().result, ResultCode::Ok);
    assert!(shared.table.with(|t| t.control.lifecycle.torque_enable));
}

#[test]
fn commit_silent_when_may_reply_false() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    go(
        &shared,
        &mut staged,
        Request::Write {
            addr: CONTROL_BASE_ADDR,
            data: FrameBytes::from(&[1][..]),
            hold: true,
        },
        false,
    );
    let reply = go(&shared, &mut staged, Request::Commit, false);
    assert_eq!(reply.count(), 0);
    assert!(shared.table.with(|t| t.control.lifecycle.torque_enable));
}

// --- Mgmt -----------------------------------------------------------------

fn reboot_req(args: &[u8]) -> Request<'_> {
    Request::Mgmt {
        op: MgmtOp::Reboot,
        args: FrameBytes::from(args),
    }
}

#[test]
fn mgmt_reboot_acks_and_stages_the_app() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let reply = go(&shared, &mut staged, reboot_req(&[Reboot::MODE_APP]), true);
    assert_eq!(reply.last().result, ResultCode::Ok);
    assert!(reply.last().data.is_empty());
    assert_eq!(reply.reboot, Some(Reboot::App));
}

#[test]
fn mgmt_reboot_stages_without_ack_when_silent() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let reply = go(&shared, &mut staged, reboot_req(&[Reboot::MODE_APP]), false);
    assert_eq!(reply.count(), 0);
    assert_eq!(reply.reboot, Some(Reboot::App));
}

#[test]
fn mgmt_reboot_into_the_bootloader_stages_the_named_rate() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let args = [Reboot::MODE_BOOTLOADER, BaudRate::B1000000.as_idx()];
    let reply = go(&shared, &mut staged, reboot_req(&args), true);
    assert_eq!(reply.last().result, ResultCode::Ok);
    assert_eq!(reply.reboot, Some(Reboot::Bootloader(BaudRate::B1000000)));
}

#[test]
fn mgmt_reboot_without_its_args_nacks_range_and_stays_up() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    for args in [&[][..], &[1], &[1, 4], &[2, 0], &[0, 0]] {
        let reply = go(&shared, &mut staged, reboot_req(args), true);
        assert_eq!(reply.last().result, ResultCode::Range, "args {args:?}");
        assert_eq!(reply.reboot, None, "args {args:?}");
    }
}

#[test]
fn mgmt_wrapped_enum_assign_reply_instruction() {
    // ENUM/ASSIGN decode to dedicated Request variants; the Mgmt-wrapped
    // form is a bus bug, answered like any unknown op.
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    for op in [MgmtOp::Enum, MgmtOp::Assign] {
        let reply = go(
            &shared,
            &mut staged,
            Request::Mgmt {
                op,
                args: FrameBytes::from(&[][..]),
            },
            true,
        );
        assert_eq!(reply.last().result, ResultCode::Instruction);
    }
}

// --- Save / Factory (sec 9.4/sec 9.5) ---------------------------------------------

use core::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};

use crate::persist::{CALIB_LEN, CONFIG_LEN, ConfigStore, PROFILE_LEN, StoreError};
use crate::pos_lut::INTERVALS;

/// Atomics-only recording store (these tests are no_std): counts calls,
/// fingerprints the saved bytes by CRC, arms failure via `fail`.
struct FakeStore {
    saves: AtomicUsize,
    wipes: AtomicUsize,
    fail: AtomicBool,
    saved_crc: AtomicU32,
}

impl FakeStore {
    const fn new() -> Self {
        Self {
            saves: AtomicUsize::new(0),
            wipes: AtomicUsize::new(0),
            fail: AtomicBool::new(false),
            saved_crc: AtomicU32::new(0),
        }
    }
}

impl ConfigStore for FakeStore {
    fn save(
        &self,
        config: &[u8; CONFIG_LEN],
        profile: &[u8; PROFILE_LEN],
        calib: &[u8; CALIB_LEN],
        lut: &[i16; INTERVALS],
    ) -> Result<(), StoreError> {
        if self.fail.load(Ordering::Relaxed) {
            return Err(StoreError);
        }
        let mut crc = osc_protocol::crc::osc_crc_continue(
            osc_protocol::crc::osc_crc_continue(osc_protocol::crc::osc_crc(config), profile),
            calib,
        );
        for c in lut {
            crc = osc_protocol::crc::osc_crc_continue(crc, &c.to_le_bytes());
        }
        self.saved_crc.store(crc as u32, Ordering::Relaxed);
        self.saves.fetch_add(1, Ordering::Relaxed);
        Ok(())
    }

    fn wipe(&self) -> Result<(), StoreError> {
        if self.fail.load(Ordering::Relaxed) {
            return Err(StoreError);
        }
        self.wipes.fetch_add(1, Ordering::Relaxed);
        Ok(())
    }
}

fn mgmt_req(op: MgmtOp) -> Request<'static> {
    Request::Mgmt {
        op,
        args: FrameBytes::from(&[][..]),
    }
}

fn dirty(shared: &Shared) -> u8 {
    shared
        .table
        .with(|t| t.telemetry.common.status_flags & STATUS_FLAG_UNSAVED)
}

/// CRC fingerprint of the live persisted regions, mirroring FakeStore::save.
fn table_crc(shared: &Shared) -> u32 {
    use crate::regions::{
        CALIB_BASE_ADDR, CALIB_REGION_SIZE, CONFIG_BASE_ADDR, CONFIG_REGION_SIZE,
        PROFILE_BASE_ADDR, PROFILE_REGION_SIZE,
    };
    use control_table::RegisterFile;
    let config = RegisterFile::read(&shared.table, CONFIG_BASE_ADDR, CONFIG_REGION_SIZE).unwrap();
    let profile =
        RegisterFile::read(&shared.table, PROFILE_BASE_ADDR, PROFILE_REGION_SIZE).unwrap();
    let calib = RegisterFile::read(&shared.table, CALIB_BASE_ADDR, CALIB_REGION_SIZE).unwrap();
    let mut crc = osc_protocol::crc::osc_crc_continue(
        osc_protocol::crc::osc_crc_continue(osc_protocol::crc::osc_crc(config), profile),
        calib,
    );
    shared.with_pos_lut(|k| {
        for c in &k[..INTERVALS] {
            crc = osc_protocol::crc::osc_crc_continue(crc, &c.to_le_bytes());
        }
    });
    crc as u32
}

/// Every writable field of the table, written its own bytes back, one
/// write each: UNSAVED is set by the writes inside the saved run, CONFIG,
/// CALIB and PROFILE (`0x150..0x300`), and by no other.
#[test]
fn a_write_sets_unsaved_exactly_inside_the_saved_run() {
    use crate::ControlTable;
    use control_table::RegisterFile;
    let shared = Shared::new();
    shared.table.seed_config_defaults(
        &crate::ConfigDefaults {
            pos_min_phys_counts: 100,
            pos_max_phys_counts: 4000,
            id: 1,
            ..Default::default()
        },
        &crate::ProtectionSeed::from_chain(
            &crate::regions::config::TEST_PROTECTION,
            60,
            14_884,
            3300,
            6_400,
            1_600,
        ),
    );
    shared.table.with_mut(|t| {
        t.calib.pot.raw_min = 100;
        t.calib.pot.raw_max = 4000;
        t.control.lifecycle.goal_position = 2000;
    });
    let mut staged = StagedWrites::new();
    let (mut inside, mut outside) = (0, 0);
    for f in ControlTable::FIELDS.iter().filter(|f| f.writable) {
        shared
            .table
            .with_mut(|t| t.telemetry.common.status_flags &= !STATUS_FLAG_UNSAVED);
        let held = RegisterFile::read(&shared.table, f.addr, f.width)
            .unwrap()
            .to_vec();
        let reply = go(&shared, &mut staged, write(f.addr, &held, false), true);
        assert_eq!(reply.last().result, ResultCode::Ok, "{}", f.name);
        let saved = (0x150..0x300).contains(&f.addr);
        inside += saved as u32;
        outside += !saved as u32;
        assert_eq!(dirty(&shared) != 0, saved, "{} at {:#05x}", f.name, f.addr);
    }
    assert!(
        inside > 60 && outside > 20,
        "{inside} saved, {outside} live"
    );
}

/// `vdd_mv` is a read-only board fact: a write is refused and changes
/// nothing.
#[test]
fn a_write_to_vdd_mv_is_refused() {
    use crate::regions::calib::addr::supply::VDD_MV;
    let shared = Shared::new();
    shared.table.with_mut(|t| t.calib.supply.vdd_mv = 3300);
    let mut staged = StagedWrites::new();
    let reply = go(
        &shared,
        &mut staged,
        write(VDD_MV, &3000u16.to_le_bytes(), false),
        true,
    );
    assert_eq!(reply.last().result, ResultCode::Access);
    assert_eq!(shared.table.with(|t| t.calib.supply.vdd_mv), 3300);
    assert_eq!(dirty(&shared), 0);
}

fn write_at(shared: &Shared, staged: &mut StagedWrites, addr: u16, data: &[u8]) {
    let reply = go(
        shared,
        staged,
        Request::Write {
            addr,
            data: FrameBytes::from(data),
            hold: false,
        },
        true,
    );
    assert_eq!(reply.last().result, ResultCode::Ok);
}

#[test]
fn save_streams_the_table_and_acks_after() {
    use crate::regions::config::addr::common::RESPONSE_DEADLINE_US;
    static STORE: FakeStore = FakeStore::new();
    let shared = Shared::new();
    shared.seed_store(&STORE);
    let mut staged = StagedWrites::new();
    write_at(
        &shared,
        &mut staged,
        RESPONSE_DEADLINE_US,
        &200u16.to_le_bytes(),
    );
    assert_eq!(dirty(&shared), 1, "config write marks modified-since-save");

    let reply = go(&shared, &mut staged, mgmt_req(MgmtOp::Save), true);
    assert_eq!(reply.last().result, ResultCode::Ok);
    assert!(reply.last().data.is_empty());
    assert_eq!(STORE.saves.load(Ordering::Relaxed), 1);
    assert_eq!(
        STORE.saved_crc.load(Ordering::Relaxed),
        table_crc(&shared),
        "the saved bytes are the live table's persisted regions"
    );
    assert_eq!(dirty(&shared), 0, "a successful SAVE clears the dirty bit");
}

#[test]
fn save_with_torque_on_nacks_access() {
    static STORE: FakeStore = FakeStore::new();
    let shared = Shared::new();
    shared.seed_store(&STORE);
    enable_torque(&shared);
    let mut staged = StagedWrites::new();
    let reply = go(&shared, &mut staged, mgmt_req(MgmtOp::Save), true);
    assert_eq!(reply.last().result, ResultCode::Access);
    assert_eq!(STORE.saves.load(Ordering::Relaxed), 0);
}

#[test]
fn save_store_failure_nacks_hardware_and_stays_dirty() {
    use crate::regions::config::addr::common::RESPONSE_DEADLINE_US;
    static STORE: FakeStore = FakeStore::new();
    STORE.fail.store(true, Ordering::Relaxed);
    let shared = Shared::new();
    shared.seed_store(&STORE);
    let mut staged = StagedWrites::new();
    write_at(
        &shared,
        &mut staged,
        RESPONSE_DEADLINE_US,
        &200u16.to_le_bytes(),
    );
    let reply = go(&shared, &mut staged, mgmt_req(MgmtOp::Save), true);
    assert_eq!(reply.last().result, ResultCode::Hardware);
    assert_eq!(dirty(&shared), 1);
}

#[test]
fn save_without_store_nacks_hardware() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let reply = go(&shared, &mut staged, mgmt_req(MgmtOp::Save), true);
    assert_eq!(reply.last().result, ResultCode::Hardware);
}

#[test]
fn noreply_save_still_saves() {
    static STORE: FakeStore = FakeStore::new();
    let shared = Shared::new();
    shared.seed_store(&STORE);
    let mut staged = StagedWrites::new();
    let reply = go(&shared, &mut staged, mgmt_req(MgmtOp::Save), false);
    assert_eq!(reply.count(), 0);
    assert_eq!(STORE.saves.load(Ordering::Relaxed), 1);
}

#[test]
fn factory_wipes_acks_and_stages_reboot() {
    static STORE: FakeStore = FakeStore::new();
    let shared = Shared::new();
    shared.seed_store(&STORE);
    let mut staged = StagedWrites::new();
    let reply = go(&shared, &mut staged, mgmt_req(MgmtOp::Factory), true);
    assert_eq!(reply.last().result, ResultCode::Ok);
    assert_eq!(STORE.wipes.load(Ordering::Relaxed), 1);
    assert_eq!(reply.reboot, Some(Reboot::App));
}

#[test]
fn factory_with_torque_on_nacks_access() {
    static STORE: FakeStore = FakeStore::new();
    let shared = Shared::new();
    shared.seed_store(&STORE);
    enable_torque(&shared);
    let mut staged = StagedWrites::new();
    let reply = go(&shared, &mut staged, mgmt_req(MgmtOp::Factory), true);
    assert_eq!(reply.last().result, ResultCode::Access);
    assert_eq!(STORE.wipes.load(Ordering::Relaxed), 0);
    assert_eq!(reply.reboot, None);
}

#[test]
fn factory_wipe_failure_nacks_hardware_without_reboot() {
    static STORE: FakeStore = FakeStore::new();
    STORE.fail.store(true, Ordering::Relaxed);
    let shared = Shared::new();
    shared.seed_store(&STORE);
    let mut staged = StagedWrites::new();
    let reply = go(&shared, &mut staged, mgmt_req(MgmtOp::Factory), true);
    assert_eq!(reply.last().result, ResultCode::Hardware);
    assert_eq!(reply.reboot, None);
}

#[test]
fn dirty_bit_tracks_persistent_regions_only() {
    use crate::regions::PROFILE_BASE_ADDR;
    use crate::regions::config::addr::common::RESPONSE_DEADLINE_US;
    static STORE: FakeStore = FakeStore::new();
    let shared = Shared::new();
    shared.seed_store(&STORE);
    let mut staged = StagedWrites::new();
    assert_eq!(dirty(&shared), 0, "boot state is clean");

    write_at(&shared, &mut staged, CONTROL_BASE_ADDR, &[1]);
    assert_eq!(dirty(&shared), 0, "volatile CONTROL writes don't mark");
    shared
        .table
        .with_mut(|t| t.control.lifecycle.torque_enable = false);

    write_at(
        &shared,
        &mut staged,
        RESPONSE_DEADLINE_US,
        &200u16.to_le_bytes(),
    );
    assert_eq!(dirty(&shared), 1);
    go(&shared, &mut staged, mgmt_req(MgmtOp::Save), true);
    assert_eq!(dirty(&shared), 0);

    write_at(&shared, &mut staged, PROFILE_BASE_ADDR, &[0x41, 0x00]);
    assert_eq!(dirty(&shared), 1, "PROFILE writes mark too");
}

/// An install writes CALIB and the position table, and both are persisted:
/// each marks the servo unsaved, so a set written but never saved reads
/// so until SAVE.
#[test]
fn a_calib_write_or_a_table_commit_marks_unsaved() {
    use crate::pos_lut::cmd;
    use crate::regions::calib::addr::adc::ADC_WIDE_MID_Q4;
    use crate::regions::calib::addr::motor::RECIP_KE_Q610;
    use crate::regions::control::addr::pos_lut::{POS_LUT_CMD, POS_LUT_POINTS};
    static STORE: FakeStore = FakeStore::new();
    let shared = Shared::new();
    shared.seed_store(&STORE);
    shared.table.with_mut(|t| {
        t.calib.pot.raw_min = 200;
        t.calib.pot.raw_max = 3800;
    });
    let mut staged = StagedWrites::new();
    let save = |shared: &Shared, staged: &mut StagedWrites| {
        go(shared, staged, mgmt_req(MgmtOp::Save), true);
        assert_eq!(dirty(shared), 0);
    };
    save(&shared, &mut staged);

    write_at(&shared, &mut staged, RECIP_KE_Q610, &3700u16.to_le_bytes());
    assert_eq!(dirty(&shared), 1, "a CALIB write of the kernel's span");
    save(&shared, &mut staged);
    write_at(&shared, &mut staged, ADC_WIDE_MID_Q4, &[3; 16]);
    assert_eq!(dirty(&shared), 1, "a CALIB write past it");
    save(&shared, &mut staged);

    write_at(&shared, &mut staged, POS_LUT_POINTS, &[0; 64]);
    assert_eq!(dirty(&shared), 0, "the window alone is volatile");
    write_at(&shared, &mut staged, POS_LUT_CMD, &[cmd::STORE]);
    assert_eq!(dirty(&shared), 1, "a table STORE");
    save(&shared, &mut staged);
    write_at(&shared, &mut staged, POS_LUT_CMD, &[cmd::FETCH]);
    assert_eq!(dirty(&shared), 0, "a FETCH changes nothing");
    write_at(&shared, &mut staged, POS_LUT_CMD, &[cmd::COMMIT]);
    assert_eq!(dirty(&shared), 1, "a table COMMIT");
}

#[test]
fn held_write_marks_dirty_at_commit_not_before() {
    use crate::regions::config::addr::common::RESPONSE_DEADLINE_US;
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let reply = go(
        &shared,
        &mut staged,
        Request::Write {
            addr: RESPONSE_DEADLINE_US,
            data: FrameBytes::from(&200u16.to_le_bytes()[..]),
            hold: true,
        },
        true,
    );
    assert_eq!(reply.last().result, ResultCode::Ok);
    assert_eq!(dirty(&shared), 0, "held entries aren't applied yet");
    go(&shared, &mut staged, Request::Commit, true);
    assert_eq!(dirty(&shared), 1);
}

// --- Enumerate / Assign (sec 9.2) ----------------------------------------------

const UID: [u8; 16] = [0xA5, 0x5A, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 0xF0];

fn shared_with_uid() -> Shared {
    let shared = Shared::new();
    shared.seed_uid(UID);
    shared
}

fn prefix_of(bits: u8) -> [u8; 16] {
    // A prefix that matches UID for any length: UID itself, masked by parse
    // semantics (the dispatcher only compares the first `bits` bits).
    let mut p = UID;
    if bits < 128 {
        let full = (bits / 8) as usize;
        for b in p.iter_mut().skip(full + 1) {
            *b = 0;
        }
        p[full] &= (1u8 << (bits % 8)).wrapping_sub(1);
    }
    p
}

#[test]
fn enumerate_matching_prefix_replies_full_uid() {
    let shared = shared_with_uid();
    let mut staged = StagedWrites::new();
    for bits in [0u8, 1, 8, 127, 128] {
        let prefix = prefix_of(bits);
        let reply = go(
            &shared,
            &mut staged,
            Request::Enumerate {
                prefix_len: bits,
                prefix: FrameBytes::from(&prefix[..]),
            },
            true,
        );
        assert_eq!(reply.last().result, ResultCode::Ok, "prefix_len {bits}");
        assert_eq!(reply.last().data, UID, "prefix_len {bits}");
    }
}

#[test]
fn enumerate_mismatch_is_silent() {
    let shared = shared_with_uid();
    let mut staged = StagedWrites::new();
    let mut prefix = prefix_of(1);
    prefix[0] ^= 1; // flip the queried bit
    let reply = go(
        &shared,
        &mut staged,
        Request::Enumerate {
            prefix_len: 1,
            prefix: FrameBytes::from(&prefix[..]),
        },
        true,
    );
    assert_eq!(reply.count(), 0, "a mismatch draws no reply, not a nack");
}

#[test]
fn assign_matching_uid_sets_id_before_ack() {
    let shared = shared_with_uid();
    let mut staged = StagedWrites::new();
    let reply = go(
        &shared,
        &mut staged,
        Request::Assign {
            uid: FrameBytes::from(&UID[..]),
            new_id: 42,
        },
        true,
    );
    assert_eq!(reply.last().result, ResultCode::Ok);
    // The id applies immediately and BEFORE the ack stages, so the ack
    // already leaves from the new id (sec 9.2).
    assert_eq!(reply.set_id, Some((42, 0)));
    assert_eq!(reply.staged_id, None, "immediate, not deferred");
    // Mirrored into the config table so a later SAVE persists it -- which
    // also marks modified-since-save (sec 9.4).
    assert_eq!(shared.table.with(|t| t.config.common.id), 42);
    assert_eq!(dirty(&shared), 1);
    assert_eq!(shared.config_seq(), 0, "the kernel reads no id");
}

#[test]
fn assign_foreign_uid_is_silent_and_inert() {
    let shared = shared_with_uid();
    let mut staged = StagedWrites::new();
    let before = shared.table.with(|t| t.config.common.id);
    let mut uid = UID;
    uid[15] ^= 0x80;
    let reply = go(
        &shared,
        &mut staged,
        Request::Assign {
            uid: FrameBytes::from(&uid[..]),
            new_id: 42,
        },
        true,
    );
    assert_eq!(reply.count(), 0);
    assert_eq!(reply.set_id, None);
    assert_eq!(shared.table.with(|t| t.config.common.id), before);
}

#[test]
fn assign_invalid_id_nacks_validation() {
    let shared = shared_with_uid();
    let mut staged = StagedWrites::new();
    for bad in [0u8, 250, 254, 255] {
        let reply = go(
            &shared,
            &mut staged,
            Request::Assign {
                uid: FrameBytes::from(&UID[..]),
                new_id: bad,
            },
            true,
        );
        assert_eq!(reply.last().result, ResultCode::Validation, "id {bad}");
        assert_eq!(reply.set_id, None, "id {bad}");
    }
}

#[test]
fn assign_noreply_still_applies() {
    let shared = shared_with_uid();
    let mut staged = StagedWrites::new();
    let reply = go(
        &shared,
        &mut staged,
        Request::Assign {
            uid: FrameBytes::from(&UID[..]),
            new_id: 9,
        },
        false,
    );
    assert_eq!(reply.count(), 0);
    assert_eq!(reply.set_id, Some((9, 0)));
    assert_eq!(shared.table.with(|t| t.config.common.id), 9);
}

// --- Unsupported ----------------------------------------------------------

#[test]
fn unsupported_replies_instruction() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let reply = go(&shared, &mut staged, Request::Unsupported, true);
    assert_eq!(reply.last().result, ResultCode::Instruction);
}

#[test]
fn unsupported_silent_when_may_reply_false() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let reply = go(&shared, &mut staged, Request::Unsupported, false);
    assert_eq!(reply.count(), 0);
}

// --- Alert bit ------------------------------------------------------------

#[test]
fn alert_bit_set_when_fault_flags_nonzero() {
    let shared = Shared::new();
    shared
        .table
        .with_mut(|t| t.telemetry.common.fault_flags = 0x04);
    let mut staged = StagedWrites::new();
    let reply = go(&shared, &mut staged, Request::Ping, true);
    assert!(reply.last().alert);
}

#[test]
fn alert_bit_clear_when_no_fault() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let reply = go(&shared, &mut staged, Request::Ping, true);
    assert!(!reply.last().alert);
}

// --- The verdict gate (dispatch stages; commit/revert resolve) -------------

use crate::regions::control::addr::lifecycle::GOAL_VELOCITY;

fn write(addr: u16, data: &[u8], hold: bool) -> Request<'_> {
    Request::Write {
        addr,
        data: FrameBytes::from(data),
        hold,
    }
}

/// A fresh dispatcher over the same session-owned `staged` + `pending` --
/// mirrors the bus rebuilding one per wake.
fn disp<'a>(
    shared: &'a Shared,
    staged: &'a mut StagedWrites,
    pending: &'a mut Option<crate::services::bus::PendingWrite>,
) -> Dispatcher<'a> {
    Dispatcher::new(shared, staged, pending)
}

#[test]
fn write_stages_then_commit_applies() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let mut pending = None;
    let mut reply = FakeReply::new();

    let out = disp(&shared, &mut staged, &mut pending).dispatch(
        &write(CONTROL_BASE_ADDR, &[1], false),
        RequestCtx { may_reply: true },
        &mut reply,
    );
    assert!(matches!(out, Dispatched::Pending));
    assert_eq!(reply.last().result, ResultCode::Ok);
    // Staged only -- the live table is untouched until the verdict commits.
    assert!(!shared.table.with(|t| t.control.lifecycle.torque_enable));

    // SAFETY: the request bytes outlive the verdict.

    unsafe { disp(&shared, &mut staged, &mut pending).commit(&mut reply) };
    assert!(shared.table.with(|t| t.control.lifecycle.torque_enable));
    assert!(pending.is_none());
    assert!(
        staged.is_empty(),
        "a plain write clears its staging on commit"
    );
}

#[test]
fn write_reverts_on_fail_verdict() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let mut pending = None;
    let mut reply = FakeReply::new();

    let out = disp(&shared, &mut staged, &mut pending).dispatch(
        &write(CONTROL_BASE_ADDR, &[1], false),
        RequestCtx { may_reply: true },
        &mut reply,
    );
    assert!(matches!(out, Dispatched::Pending));

    // CRC failed: revert -- the table and staging are byte-identical to before.
    disp(&shared, &mut staged, &mut pending).revert();
    assert!(pending.is_none());
    assert!(staged.is_empty());
    assert!(!shared.table.with(|t| t.control.lifecycle.torque_enable));
}

#[test]
fn write_validation_reject_nacks_nothing_staged() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let mut pending = None;
    let mut reply = FakeReply::new();

    // 2 is outside a bool field's allowed {0, 1}: validation reject.
    let out = disp(&shared, &mut staged, &mut pending).dispatch(
        &write(CONTROL_BASE_ADDR, &[2], false),
        RequestCtx { may_reply: true },
        &mut reply,
    );
    assert!(matches!(out, Dispatched::Done), "a reject owes no verdict");
    assert_eq!(reply.last().result, ResultCode::Validation);
    assert!(staged.is_empty());
    assert!(pending.is_none());
}

#[test]
fn held_write_staging_full_nacks_busy_nothing_staged() {
    use control_table::STAGE_DATA_CAP;
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    // Fill the staging data buffer to capacity (direct push bypasses validate).
    staged
        .push(CONTROL_BASE_ADDR, &[0u8; STAGE_DATA_CAP])
        .unwrap();

    let mut pending = None;
    let mut reply = FakeReply::new();
    let out = disp(&shared, &mut staged, &mut pending).dispatch(
        &write(CONTROL_BASE_ADDR, &[1], true),
        RequestCtx { may_reply: true },
        &mut reply,
    );
    assert!(matches!(out, Dispatched::Done));
    // Held entries filled the buffer -- a COMMIT drains it, so Busy is honest.
    assert_eq!(reply.last().result, ResultCode::Busy);
    assert!(pending.is_none());
    // Nothing staged on top: only the pre-existing filler entry remains.
    assert_eq!(staged.iter_all().count(), 1);
}

/// A plain write commits from its request bytes, so held entries filling the
/// staging buffer do not refuse it, and it leaves them staged.
#[test]
fn plain_write_needs_no_staging_room() {
    use control_table::STAGE_DATA_CAP;
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    staged
        .push(CONTROL_BASE_ADDR, &[0u8; STAGE_DATA_CAP])
        .unwrap();

    let mut pending = None;
    let mut reply = FakeReply::new();
    let gv = 7i32.to_le_bytes();
    let out = disp(&shared, &mut staged, &mut pending).dispatch(
        &write(GOAL_VELOCITY, &gv, false),
        RequestCtx { may_reply: true },
        &mut reply,
    );
    assert!(matches!(out, Dispatched::Pending));
    assert_eq!(reply.last().result, ResultCode::Ok);
    // SAFETY: the request bytes outlive the verdict.
    unsafe { disp(&shared, &mut staged, &mut pending).commit(&mut reply) };
    assert_eq!(shared.table.with(|t| t.control.lifecycle.goal_velocity), 7);
    assert_eq!(staged.iter_all().count(), 1);
}

#[test]
fn dangling_pending_write_auto_reverts_on_next_dispatch() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let mut pending = None;
    let mut reply = FakeReply::new();

    // A plain and a held write, each never committed nor reverted (frame died
    // with no verdict): the plain one stages nothing, the held one stages.
    for hold in [false, true] {
        disp(&shared, &mut staged, &mut pending).dispatch(
            &write(CONTROL_BASE_ADDR, &[1], hold),
            RequestCtx { may_reply: true },
            &mut reply,
        );
        assert!(pending.is_some());
        assert_eq!(staged.is_empty(), !hold);

        // A following dispatch drops the dangling write before running.
        let mut reply2 = FakeReply::new();
        disp(&shared, &mut staged, &mut pending).dispatch(
            &Request::Ping,
            RequestCtx { may_reply: true },
            &mut reply2,
        );
        assert!(pending.is_none());
        assert!(staged.is_empty());
        assert!(!shared.table.with(|t| t.control.lifecycle.torque_enable));
    }
}

#[test]
fn real_commit_after_dangling_write_applies_only_held_entries() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let mut pending = None;
    let mut reply = FakeReply::new();

    // A HOLD write stages torque_enable=1 and gets its PASS verdict (the held
    // entry persists across frames, awaiting COMMIT).
    disp(&shared, &mut staged, &mut pending).dispatch(
        &write(CONTROL_BASE_ADDR, &[1], true),
        RequestCtx { may_reply: true },
        &mut reply,
    );
    // SAFETY: the request bytes outlive the verdict.
    unsafe { disp(&shared, &mut staged, &mut pending).commit(&mut reply) };
    // A write on top stages goal_velocity, then dies (dangling -- no verdict).
    let gv = 5i32.to_le_bytes();
    disp(&shared, &mut staged, &mut pending).dispatch(
        &write(GOAL_VELOCITY, &gv, false),
        RequestCtx { may_reply: true },
        &mut reply,
    );
    assert!(pending.is_some());

    // Real COMMIT auto-reverts the dangling write, then applies only the held
    // torque_enable -- the phantom goal_velocity is gone.
    disp(&shared, &mut staged, &mut pending).dispatch(
        &Request::Commit,
        RequestCtx { may_reply: true },
        &mut reply,
    );
    assert!(shared.table.with(|t| t.control.lifecycle.torque_enable));
    assert_eq!(shared.table.with(|t| t.control.lifecycle.goal_velocity), 0);
}

#[test]
fn held_write_keeps_entries_through_its_verdict() {
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let mut pending = None;
    let mut reply = FakeReply::new();

    let out = disp(&shared, &mut staged, &mut pending).dispatch(
        &write(CONTROL_BASE_ADDR, &[1], true),
        RequestCtx { may_reply: true },
        &mut reply,
    );
    assert!(matches!(out, Dispatched::Pending));
    assert_eq!(reply.last().result, ResultCode::Ok);

    // CRC passed: a held write keeps its entry staged (it applies on COMMIT).
    // SAFETY: the request bytes outlive the verdict.
    unsafe { disp(&shared, &mut staged, &mut pending).commit(&mut reply) };
    assert!(pending.is_none());
    assert!(
        !staged.is_empty(),
        "the held entry survives its own verdict"
    );
    assert!(!shared.table.with(|t| t.control.lifecycle.torque_enable));

    // A real COMMIT lands it.
    disp(&shared, &mut staged, &mut pending).dispatch(
        &Request::Commit,
        RequestCtx { may_reply: true },
        &mut reply,
    );
    assert!(shared.table.with(|t| t.control.lifecycle.torque_enable));
}

#[test]
fn hooks_fire_on_write_commit() {
    use crate::regions::config::addr::common::ID;
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let mut pending = None;
    let mut reply = FakeReply::new();

    disp(&shared, &mut staged, &mut pending).dispatch(
        &write(ID, &[42], false),
        RequestCtx { may_reply: true },
        &mut reply,
    );
    // Hooks are deferred to the verdict -- nothing staged through the reply yet.
    assert_eq!(reply.staged_id, None);

    // SAFETY: the request bytes outlive the verdict.

    unsafe { disp(&shared, &mut staged, &mut pending).commit(&mut reply) };
    assert_eq!(reply.staged_id, Some(42));
}

#[test]
fn hooks_fire_on_real_commit() {
    // A real COMMIT of a held hooked field fires its hook.
    use crate::regions::config::addr::common::ID;
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let mut pending = None;
    let mut reply = FakeReply::new();

    disp(&shared, &mut staged, &mut pending).dispatch(
        &write(ID, &[42], true),
        RequestCtx { may_reply: true },
        &mut reply,
    );
    assert_eq!(reply.staged_id, None, "HOLD stages, no hook yet");
    // SAFETY: the request bytes outlive the verdict.
    unsafe { disp(&shared, &mut staged, &mut pending).commit(&mut reply) };
    assert_eq!(reply.staged_id, None, "held verdict defers to COMMIT");

    disp(&shared, &mut staged, &mut pending).dispatch(
        &Request::Commit,
        RequestCtx { may_reply: true },
        &mut reply,
    );
    assert_eq!(reply.staged_id, Some(42), "COMMIT fires the deferred hook");
}

/// Dispatch through a fresh dispatcher over shared session state, delivering
/// a PASS verdict into the caller's recording reply.
fn pass(
    shared: &Shared,
    staged: &mut StagedWrites,
    pending: &mut Option<crate::services::bus::PendingWrite>,
    reply: &mut FakeReply,
    req: Request<'_>,
) {
    let mut d = disp(shared, staged, pending);
    if matches!(
        d.dispatch(&req, RequestCtx { may_reply: true }, reply),
        Dispatched::Pending
    ) {
        // SAFETY: the request bytes outlive the verdict.
        unsafe { d.commit(reply) };
    }
}

/// The CONTROL chunks a test row copies: the ident four, and the rail
/// estimate behind them.
fn ident_rail() -> Chunks {
    use crate::regions::telemetry::addr::{estimates, tick};
    Chunks::two(
        Chunk::new(tick::I_TICK_COUNTS, 8),
        Chunk::new(estimates::VBUS_COUNTS, 2),
    )
}

fn write_chunks(b: &[u8; 8], hold: bool) -> Request<'_> {
    write(crate::regions::control::addr::tel::TEL_CHUNK0_ADDR, b, hold)
}

#[test]
fn tel_count_write_arms_with_the_live_chunks() {
    use crate::regions::control::addr::tel::TEL_COUNT;
    let (rail, none) = (ident_rail().to_le_bytes(), Chunks::NONE.to_le_bytes());
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let mut pending = None;
    let mut reply = FakeReply::new();
    let mut go = |reply: &mut FakeReply, req| pass(&shared, &mut staged, &mut pending, reply, req);

    go(&mut reply, write_chunks(&rail, false));
    assert_eq!(reply.tel_arm, None, "a chunk write alone never signals");

    let count = 320u16.to_le_bytes();
    go(&mut reply, write(TEL_COUNT, &count, false));
    assert_eq!(reply.tel_arm, Some((ident_rail(), 320)));

    // count 0 is the disarm
    go(&mut reply, write(TEL_COUNT, &[0, 0], false));
    assert_eq!(reply.tel_arm, Some((ident_rail(), 0)));

    // no row cannot arm: the signal degrades to a disarm
    go(&mut reply, write_chunks(&none, false));
    go(&mut reply, write(TEL_COUNT, &[5, 0], false));
    assert_eq!(reply.tel_arm, Some((Chunks::NONE, 0)));
}

/// One WRITE carries the chunks and the count: the arm sees the chunks it
/// wrote.
#[test]
fn one_write_sets_the_row_and_arms() {
    use crate::regions::control::addr::tel::TEL_CHUNK0_ADDR;
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let mut pending = None;
    let mut reply = FakeReply::new();
    let mut arm = [0u8; 10];
    arm[..8].copy_from_slice(&ident_rail().to_le_bytes());
    arm[8..].copy_from_slice(&64u16.to_le_bytes());
    pass(
        &shared,
        &mut staged,
        &mut pending,
        &mut reply,
        write(TEL_CHUNK0_ADDR, &arm, false),
    );
    assert_eq!(reply.tel_arm, Some((ident_rail(), 64)));
}

/// The chunks carry no rules: any value lands, and a count over chunks
/// that are no row (odd, outside the table, over a row) arms as a disarm.
#[test]
fn chunk_writes_land_and_an_arm_over_no_row_disarms() {
    use crate::regions::control::addr::tel::{TEL_CHUNK0_ADDR, TEL_CHUNK0_LEN, TEL_COUNT};
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let mut pending = None;
    let mut reply = FakeReply::new();
    let row = ident_rail().to_le_bytes();
    for (addr, v) in [
        (TEL_CHUNK0_ADDR, 0x225u16),
        (TEL_CHUNK0_ADDR, 0x3FC),
        (TEL_CHUNK0_LEN, 3),
        (TEL_CHUNK0_LEN, 14),
    ] {
        let v = v.to_le_bytes();
        let mut go = |req| pass(&shared, &mut staged, &mut pending, &mut reply, req);
        go(write_chunks(&row, false));
        go(write(addr, &v, false));
        go(write(TEL_COUNT, &[5, 0], false));
        let t = shared.table.with(|t| t.control.tel);
        let got = if addr == TEL_CHUNK0_ADDR {
            t.tel_chunk0_addr
        } else {
            t.tel_chunk0_len
        };
        assert_eq!(got.to_le_bytes(), v, "{addr:#x}");
        assert_eq!(reply.tel_arm.map(|(_, n)| n), Some(0), "{addr:#x}");
    }
}

#[test]
fn held_chunks_and_count_arm_together_at_commit() {
    use crate::regions::control::addr::tel::TEL_COUNT;
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let mut pending = None;
    let mut reply = FakeReply::new();

    pass(
        &shared,
        &mut staged,
        &mut pending,
        &mut reply,
        write_chunks(&ident_rail().to_le_bytes(), true),
    );
    pass(
        &shared,
        &mut staged,
        &mut pending,
        &mut reply,
        write(TEL_COUNT, &[16, 0], true),
    );
    assert_eq!(reply.tel_arm, None, "held entries stay silent");

    disp(&shared, &mut staged, &mut pending).dispatch(
        &Request::Commit,
        RequestCtx { may_reply: true },
        &mut reply,
    );
    assert_eq!(
        reply.tel_arm,
        Some((ident_rail(), 16)),
        "arm sees the chunks from the same COMMIT"
    );
}

/// A shunt arm committed beside a TEL arm, or ahead of it and not yet
/// judged by the kernel (burst IDLE, `burst_arm` at 1): the kernel's next tick
/// can land before the TEL lend, so the TEL arm parks as a disarm.
#[test]
fn a_tel_arm_beside_an_unjudged_shunt_arm_parks() {
    use crate::regions::control::addr::burst::BURST_ARM;
    use crate::regions::control::addr::tel::TEL_COUNT;
    let rail = ident_rail().to_le_bytes();
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let mut pending = None;
    let mut reply = FakeReply::new();
    let mut go = |reply: &mut FakeReply, req| pass(&shared, &mut staged, &mut pending, reply, req);
    go(&mut reply, write_chunks(&rail, false));
    go(&mut reply, write(TEL_COUNT, &[16, 0], true));
    go(&mut reply, write(BURST_ARM, &[1], true));
    assert_eq!(reply.tel_arm, None, "held entries stay silent");
    drop(go);
    disp(&shared, &mut staged, &mut pending).dispatch(
        &Request::Commit,
        RequestCtx { may_reply: true },
        &mut reply,
    );
    assert_eq!(reply.tel_arm, Some((Chunks::NONE, 0)), "same COMMIT");

    // back to back: the shunt arm committed, the kernel not yet ticked
    let mut go = |reply: &mut FakeReply, req| pass(&shared, &mut staged, &mut pending, reply, req);
    go(&mut reply, write(TEL_COUNT, &[16, 0], false));
    assert_eq!(reply.tel_arm, Some((Chunks::NONE, 0)), "back to back");

    // judged and released, the TEL arm goes
    go(&mut reply, write(BURST_ARM, &[0], false));
    go(&mut reply, write(TEL_COUNT, &[16, 0], false));
    assert_eq!(reply.tel_arm, Some((ident_rail(), 16)));
}

#[test]
fn permit_write_bumps_the_generation_only_when_set() {
    use crate::regions::control::addr::lifecycle::{GOAL_DUTY, STALL_PERMIT, TORQUE_ENABLE};
    let shared = Shared::new();
    let mut staged = StagedWrites::new();
    let mut pending = None;
    let mut reply = FakeReply::new();
    let mut go = |req| pass(&shared, &mut staged, &mut pending, &mut reply, req);

    go(write(STALL_PERMIT, &[1], false));
    assert_eq!(shared.permit_gen(), 0, "a request under torque off");

    go(write(TORQUE_ENABLE, &[1], false));
    assert_eq!(shared.permit_gen(), 0, "torque on alone grants nothing");
    go(write(STALL_PERMIT, &[1], false));
    assert_eq!(shared.permit_gen(), 1);
    go(write(STALL_PERMIT, &[1], false));
    assert_eq!(shared.permit_gen(), 2, "every rewrite of true renews");
    go(write(STALL_PERMIT, &[0], false));
    assert_eq!(shared.permit_gen(), 2, "false is no grant");
    go(write(GOAL_DUTY, &[0, 0], false));
    assert_eq!(shared.permit_gen(), 2, "a span that misses the byte");

    // one span over torque, mode and permit judges the committed pair
    go(write(TORQUE_ENABLE, &[1, 0, 1], false));
    assert_eq!(shared.permit_gen(), 3);
    go(write(TORQUE_ENABLE, &[0, 0, 1], false));
    assert_eq!(shared.permit_gen(), 3, "torque off in the same span");

    // a held permit grants at its COMMIT, not at the staging
    go(write(TORQUE_ENABLE, &[1], false));
    go(write(STALL_PERMIT, &[1], true));
    assert_eq!(shared.permit_gen(), 3, "staged, not committed");
    go(Request::Commit);
    assert_eq!(shared.permit_gen(), 4);
}

/// One committed plain write, as the bus lands it after a clean CRC.
#[cfg(not(feature = "experiment"))]
pub(crate) fn write_committed(shared: &Shared, addr: u16, data: &[u8]) {
    let mut staged = StagedWrites::new();
    let reply = go(shared, &mut staged, write(addr, data, false), true);
    assert_eq!(reply.last().result, ResultCode::Ok);
}

/// Every frame that commits a kernel input moves the configuration count
/// by one odd/even pair, however many spans its COMMIT carries; nothing
/// else moves it.
#[test]
fn config_commits_step_the_count_one_pair_per_frame() {
    use crate::regions::calib::addr::kinematics::GEAR_RATIO_CENTI;
    use crate::regions::calib::addr::motor::R_Q12;
    use crate::regions::calib::addr::thermal::NTC_K2_Q24;
    use crate::regions::config::addr::loop_current::DUTY_MAX_Q15;
    use crate::regions::config::addr::pos_phys::POS_MIN_PHYS_COUNTS;
    use crate::regions::control::addr::lifecycle::GOAL_DUTY;
    let shared = Shared::new();
    shared.table.with_mut(|t| {
        t.config.pos_phys.pos_max_phys_counts = 4095;
        t.config.pos_soft.pos_max_soft_counts = 4095;
    });
    let mut staged = StagedWrites::new();
    let mut pending = None;
    let mut reply = FakeReply::new();
    let mut go = |req| pass(&shared, &mut staged, &mut pending, &mut reply, req);

    go(write(GOAL_DUTY, &[0, 1], false));
    assert_eq!(shared.config_seq(), 0, "CONTROL is not configuration");
    go(write(DUTY_MAX_Q15, &[0, 1], false));
    assert_eq!(shared.config_seq(), 2);
    go(write(R_Q12, &[0, 1], false));
    assert_eq!(shared.config_seq(), 4, "CALIB is");
    go(write(GEAR_RATIO_CENTI, &[0, 1], false));
    assert_eq!(shared.config_seq(), 4, "the kinematics sit past the span");

    // held writes move it at their COMMIT, once for the frame
    go(write(DUTY_MAX_Q15, &[0, 2], true));
    go(write(NTC_K2_Q24, &[0, 2], true));
    go(write(GOAL_DUTY, &[0, 2], true));
    assert_eq!(shared.config_seq(), 4, "staged, not committed");
    go(Request::Commit);
    assert_eq!(shared.config_seq(), 6);
    go(write(NTC_K2_Q24, &[0, 1], false));
    assert_eq!(shared.config_seq(), 8, "the last kernel input");
    go(write(POS_MIN_PHYS_COUNTS, &[1, 0, 0, 0], false));
    assert_eq!(
        shared.config_seq(),
        10,
        "the first: the stops stand in for off soft limits"
    );
}

#[test]
fn a_common_block_write_leaves_the_kernel_configuration_alone() {
    use crate::regions::config::addr::common::{BAUD_RATE_IDX, ID, RESPONSE_DEADLINE_US};
    let shared = shared_with_uid();
    let mut staged = StagedWrites::new();
    let mut pending = None;
    let mut reply = FakeReply::new();
    let mut go = |req| pass(&shared, &mut staged, &mut pending, &mut reply, req);

    go(write(ID, &[7], false));
    go(write(BAUD_RATE_IDX, &[1], false));
    go(write(RESPONSE_DEADLINE_US, &[100, 0], false));
    go(Request::Assign {
        uid: FrameBytes::from(&UID[..]),
        new_id: 42,
    });
    shared.table.with(|t| {
        let c = &t.config;
        assert_eq!(
            (c.common.baud_rate_idx, c.common.response_deadline_us),
            (1, 100)
        );
        assert_eq!(c.common.id, 42);
    });
    assert_eq!(shared.config_seq(), 0);
}

// --- A mode change resets the goals -----------------------------------------

/// Current mode with every goal off its rest, the stops at 128..3760, the
/// cap at 901, the estimate at `theta_q16`.
fn left_behind(shared: &Shared, torque: bool, theta_q16: i32) {
    use crate::Mode;
    shared.table.with_mut(|t| {
        t.config.limits.current_limit_counts = 901;
        t.config.pos_phys.pos_min_phys_counts = 128;
        t.config.pos_phys.pos_max_phys_counts = 3760;
        let l = &mut t.control.lifecycle;
        l.torque_enable = torque;
        l.mode = Mode::Current;
        l.goal_duty = 500;
        l.goal_current = -84;
        l.goal_velocity = -449;
        l.goal_position = 2000;
        t.telemetry.estimates.theta_hat_q16 = theta_q16;
    });
}

/// (goal_duty, goal_current, goal_velocity, goal_position).
fn goals(shared: &Shared) -> (i16, i16, i32, i32) {
    shared.table.with(|t| {
        let l = &t.control.lifecycle;
        (
            l.goal_duty,
            l.goal_current,
            l.goal_velocity,
            l.goal_position,
        )
    })
}

/// A committed write that changes `mode`, torque on or off, from a WRITE
/// or a GWRITE's silent slice: `goal_duty`, `goal_current` and
/// `goal_velocity` read 0 and `goal_position` the present position, the
/// estimate rounded to the count and held inside the physical stops.
#[test]
fn a_mode_change_resets_every_goal_it_does_not_carry() {
    use crate::Mode;
    use crate::regions::control::addr::lifecycle::MODE;
    let at = |c: i32| c << 16;
    for torque in [false, true] {
        for may_reply in [true, false] {
            for (theta_q16, seed) in [
                (at(1234) + 0x9000, 1235),
                (at(1234) + 0x7000, 1234),
                (at(100), 128),
                (at(4000), 3760),
            ] {
                let case = (torque, may_reply, theta_q16);
                let shared = Shared::new();
                left_behind(&shared, torque, theta_q16);
                let mut staged = StagedWrites::new();
                go(
                    &shared,
                    &mut staged,
                    write(MODE, &[Mode::Position as u8], false),
                    may_reply,
                );
                assert_eq!(
                    shared.table.with(|t| t.control.lifecycle.mode),
                    Mode::Position,
                    "{case:?}"
                );
                assert_eq!(goals(&shared), (0, 0, 0, seed), "{case:?}");
            }
        }
    }
}

/// Held writes reach the rule at their COMMIT, as one set: a goal staged
/// ahead of the mode survives it, and the goals no entry carries reset.
/// This is the one frame sequence that carries a mode and a goal together:
/// a single WRITE from `mode` to a goal crosses the reserved byte at
/// 0x0D3, which refuses it with `access`.
#[test]
fn a_commit_keeps_the_goals_its_held_writes_carry() {
    use crate::Mode;
    use crate::regions::control::addr::lifecycle::{GOAL_CURRENT, MODE};
    let shared = Shared::new();
    left_behind(&shared, true, 1500 << 16);
    let mut staged = StagedWrites::new();
    let mut pending = None;
    let mut reply = FakeReply::new();
    let mut go = |req| pass(&shared, &mut staged, &mut pending, &mut reply, req);
    let cap = 200i16.to_le_bytes();
    go(write(GOAL_CURRENT, &cap, true));
    go(write(MODE, &[Mode::Position as u8], true));
    assert_eq!(
        goals(&shared),
        (500, -84, -449, 2000),
        "staged, not committed"
    );
    go(Request::Commit);
    assert_eq!(
        shared.table.with(|t| t.control.lifecycle.mode),
        Mode::Position
    );
    assert_eq!(goals(&shared), (0, 200, 0, 1500));
}

/// A write of the mode in force is no change: every goal stands.
#[test]
fn a_write_of_the_mode_in_force_resets_nothing() {
    use crate::Mode;
    use crate::regions::control::addr::lifecycle::MODE;
    let shared = Shared::new();
    left_behind(&shared, true, 1500 << 16);
    let mut staged = StagedWrites::new();
    go(
        &shared,
        &mut staged,
        write(MODE, &[Mode::Current as u8], false),
        true,
    );
    assert_eq!(goals(&shared), (500, -84, -449, 2000));
}
