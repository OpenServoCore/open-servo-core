use core::mem::MaybeUninit;

use control_table::{RegisterFile, Snapshot};
use heapless::Vec;
use osc_protocol::FrameBytes;
use osc_protocol::frame::uid_prefix_matches;
use osc_protocol::table::{STATUS_FLAG_UNSAVED, STATUS_SAVE_CLEARS};
use osc_protocol::wire::{Id, MAX_PAYLOAD, MgmtOp, ResultCode};

use crate::kernel;
use crate::persist::{CALIB_LEN, CONFIG_LEN, PROFILE_LEN, StoreError};
use crate::regions::burst::state as burst_state;
use crate::regions::control::addr::lifecycle::MODE;
use crate::regions::hooks::ControlTableHooks;
use crate::regions::{
    CALIB_BASE_ADDR, CALIB_REGION_SIZE, CONFIG_BASE_ADDR, CONFIG_REGION_SIZE, PROFILE_BASE_ADDR,
    PROFILE_REGION_SIZE, SAVED_END, SAVED_START,
};
use crate::tel::{Chunk, Chunks};
use crate::traits::{Dispatch, Dispatched, GATHER_MAX, Reboot, Reply, Request, RequestCtx, Status};
use crate::{Error, RegionStorage, Shared, StagedWrites};
use control_table::STAGE_ENTRY_CAP;

/// A span overlapping the kernel's inputs: its commit runs under an odd
/// configuration count (`Shared::config_commit_begin`).
fn reaches_the_kernel(addr: u16, len: u16) -> bool {
    addr < kernel::SPAN_END && addr + len > kernel::SPAN_START
}

/// The `mode` byte a write `[addr, ..)` of `head` then `tail` lands, if it
/// covers it.
fn mode_in(addr: u16, head: &[u8], tail: &[u8]) -> Option<u8> {
    let off = MODE.wrapping_sub(addr) as usize;
    head.get(off)
        .or_else(|| tail.get(off.wrapping_sub(head.len())))
        .copied()
}

/// Map a control-table write/stage failure onto an osc-native result code
/// (sec 5.3 layer 2). Read-only writes are `Access`; field-rule rejections are
/// `Validation`; the rest (bounds, staging-full) are `Range`.
fn error_to_result(e: Error) -> ResultCode {
    match e {
        Error::AccessError => ResultCode::Access,
        Error::ValidationError(_) => ResultCode::Validation,
        _ => ResultCode::Range,
    }
}

/// A write checked before its CRC verdict (the dispatch spine). The bus
/// rebuilds the [`Dispatcher`] each wake, so this lives in the [`Session`]
/// and outlives the dispatcher that checked it.
///
/// [`Session`]: super::session::Session
pub(crate) enum PendingWrite {
    /// The verdict stores the request bytes in place (the
    /// [`Dispatch::commit`] contract keeps them readable until then).
    Plain {
        addr: u16,
        head: *const [u8],
        tail: *const [u8],
    },
    /// Staged above `snap`; the verdict keeps it for a later COMMIT.
    Held { snap: Snapshot },
}

// SAFETY: the pointers are plain data until `Dispatch::commit` reads them,
// on the bus, under its contract.
unsafe impl Sync for PendingWrite {}

/// Stateless single-shot dispatcher. Holds only borrowed shared state, the
/// HOLD-write staging buffer, and the pending-write slot -- no per-frame
/// reassembly; each [`Dispatch::dispatch`] call carries its whole payload.
pub struct Dispatcher<'a> {
    shared: &'a Shared,
    staged: &'a mut StagedWrites,
    pending: &'a mut Option<PendingWrite>,
}

impl<'a> Dispatcher<'a> {
    pub(crate) fn new(
        shared: &'a Shared,
        staged: &'a mut StagedWrites,
        pending: &'a mut Option<PendingWrite>,
    ) -> Self {
        Self {
            shared,
            staged,
            pending,
        }
    }

    /// Discard a pending write left dangling by a frame that died before its
    /// CRC verdict (the bus has no dispatcher in the break ISR, so cleanup is
    /// lazy). MUST run before any path that reads the staging buffer from the
    /// zero watermark -- otherwise a real COMMIT would apply the phantom bytes.
    fn revert_dangling(&mut self) {
        if let Some(PendingWrite::Held { snap }) = self.pending.take() {
            self.staged.revert_to(&snap);
        }
    }

    /// Device-level ALERT bit: set on every status while the alarm register is
    /// nonzero (sec 5.3 layer 3).
    fn alert(&self) -> bool {
        self.shared
            .table
            .with(|t| t.telemetry.common.fault_flags != 0)
    }
}

impl Dispatch for Dispatcher<'_> {
    fn dispatch<R: Reply>(
        &mut self,
        req: &Request<'_>,
        ctx: RequestCtx,
        reply: &mut R,
    ) -> Dispatched {
        // A prior frame that died without its verdict left a dangling pending
        // write -- drop it here (see revert_dangling) before this frame reads
        // or stages anything.
        self.revert_dangling();
        let alert = self.alert();
        let dispatched = match *req {
            Request::Ping => {
                self.ping(alert, &ctx, reply);
                Dispatched::Done
            }
            Request::Read { addr, count } => {
                self.read(alert, &ctx, addr, count, reply);
                Dispatched::Done
            }
            Request::ReadProfile { slot } => {
                self.read_profile(alert, &ctx, slot, reply);
                Dispatched::Done
            }
            Request::Write { addr, data, hold } => self.write(alert, &ctx, addr, data, hold, reply),
            // Verdict-first ops (trait contract): the bus CRC-checked the
            // frame before dispatching, so applying directly is sound.
            Request::Commit => {
                self.apply_commit(alert, &ctx, reply);
                Dispatched::Done
            }
            Request::Enumerate { prefix_len, prefix } => {
                self.enumerate(alert, &ctx, prefix_len, prefix, reply);
                Dispatched::Done
            }
            Request::Assign { uid, new_id } => {
                self.assign(alert, &ctx, uid, new_id, reply);
                Dispatched::Done
            }
            // sec 9.3: broadcast-only (decode enforces), so no ack precedes the
            // train -- an ack's own break would count as a ruler mark.
            Request::Calibrate { gap_us, gaps } => {
                reply.begin_clock_cal(gap_us, gaps);
                Dispatched::Done
            }
            Request::Mgmt { op, args } => {
                self.mgmt(alert, &ctx, op, args, reply);
                Dispatched::Done
            }
            Request::Unsupported => {
                self.instruction_error(alert, &ctx, reply);
                Dispatched::Done
            }
        };
        // behind the arms: a COMMIT applies inside them, and the dead-man
        // takes a field under the step that follows its store
        self.shared.bus_touch();
        dispatched
    }

    unsafe fn commit<R: Reply>(&mut self, reply: &mut R) {
        // Held entries stay staged until a real COMMIT.
        let Some(PendingWrite::Plain { addr, head, tail }) = self.pending.take() else {
            return;
        };
        // SAFETY: the caller keeps the request bytes readable and unchanged
        // until this verdict (trait contract).
        let (head, tail) = unsafe { (&*head, &*tail) };
        let len = (head.len() + tail.len()) as u16;
        let config = reaches_the_kernel(addr, len);
        if let Some(mode) = mode_in(addr, head, tail) {
            self.shared.goals_at_rest_before(mode);
        }
        if config {
            self.shared.config_commit_begin();
        }
        self.shared.table.store_split(addr, head, tail);
        if config {
            self.shared.config_commit_end();
        }
        self.shared.bus_touch();
        self.after_commit(addr, len);
        let mut hooks = ControlTableHooks::new(reply);
        self.shared
            .table
            .with(|t| t.dispatch_events(addr, len, &mut hooks));
        hooks.finish(|| self.tel_chunks());
    }

    fn revert(&mut self) {
        self.revert_dangling();
    }
}

impl Dispatcher<'_> {
    /// The row a `tel_count` write arms with: none while a shunt burst is
    /// ARMED or CAPTURING, or its arm is committed and the kernel has not
    /// judged it yet (IDLE with `burst_arm` at 1: the kernel judges at its next
    /// tick, which can land before this arm's lend), so the arm parks and
    /// the write still acks. DONE holds nothing: the capture is over.
    fn tel_chunks(&self) -> Chunks {
        self.shared
            .table
            .with(|t| match t.burst.window.burst_state {
                burst_state::ARMED | burst_state::CAPTURING => Chunks::NONE,
                burst_state::IDLE if t.control.burst.burst_arm == 1 => Chunks::NONE,
                _ => {
                    let c = &t.control.tel;
                    Chunks::two(
                        Chunk::new(c.tel_chunk0_addr, c.tel_chunk0_len),
                        Chunk::new(c.tel_chunk1_addr, c.tel_chunk1_len),
                    )
                }
            })
    }

    fn send<R: Reply>(reply: &mut R, status: Status<'_>) {
        // TX overflow is a sizing bug, not a runtime error -- bench telemetry
        // catches it at integration.
        let _ = reply.send_status(status);
    }

    /// Empty-payload status gated on the reply contract (sec 5.3 layer 2).
    fn ack<R: Reply>(alert: bool, ctx: &RequestCtx, result: Result<(), Error>, reply: &mut R) {
        let code = match result {
            Ok(()) => ResultCode::Ok,
            Err(e) => error_to_result(e),
        };
        Self::ack_code(alert, ctx, code, reply);
    }

    /// As [`Self::ack`] with an explicit result code (the store's `hardware`
    /// verdict has no `Error` mapping).
    fn ack_code<R: Reply>(alert: bool, ctx: &RequestCtx, code: ResultCode, reply: &mut R) {
        if !ctx.may_reply {
            return;
        }
        Self::send(
            reply,
            Status {
                result: code,
                alert,
                data: &[],
            },
        );
    }

    /// The post-commit bookkeeping every committed span gets: the unsaved
    /// bit, a position table command, a stall permit grant, then the
    /// generation a posted COMMIT's verdict is judged under.
    fn after_commit(&self, addr: u16, len: u16) {
        self.mark_unsaved_if_persistent(addr, len);
        self.shared.pos_lut_after_commit(addr, len);
        self.shared.permit_after_commit(addr, len);
        self.shared.data_state_after_commit(addr, len);
    }

    /// sec 9.4 unsaved: a committed span landing in CONFIG, CALIB or
    /// PROFILE sets the telemetry unsaved bit (a successful SAVE clears
    /// it); a position table STORE or COMMIT marks it at its run
    /// (`pos_lut_after_commit`).
    fn mark_unsaved_if_persistent(&self, addr: u16, len: u16) {
        // CONFIG, CALIB and PROFILE are adjacent (`regions::SAVED_START`),
        // so one range is their whole intersect test.
        let end = addr.saturating_add(len);
        if addr < SAVED_END && end > SAVED_START {
            self.shared
                .table
                .with_mut(|t| t.telemetry.common.status_flags |= STATUS_FLAG_UNSAVED);
        }
    }

    fn instruction_error<R: Reply>(&mut self, alert: bool, ctx: &RequestCtx, reply: &mut R) {
        if !ctx.may_reply {
            return;
        }
        Self::send(
            reply,
            Status {
                result: ResultCode::Instruction,
                alert,
                data: &[],
            },
        );
    }

    fn ping<R: Reply>(&mut self, alert: bool, ctx: &RequestCtx, reply: &mut R) {
        if !ctx.may_reply {
            return;
        }
        // model_number + firmware_version are contiguous at the common-block
        // front, 4-aligned: the TX engine copies them with one word load.
        let data = RegisterFile::read(
            &self.shared.table,
            crate::regions::identity::addr::common::MODEL_NUMBER,
            4,
        )
        .unwrap_or(&[]);
        Self::send(
            reply,
            Status {
                result: ResultCode::Ok,
                alert,
                data,
            },
        );
    }

    fn read<R: Reply>(
        &mut self,
        alert: bool,
        ctx: &RequestCtx,
        addr: u16,
        count: u16,
        reply: &mut R,
    ) {
        if !ctx.may_reply {
            return;
        }
        if count == 0 {
            return Self::send(
                reply,
                Status {
                    result: ResultCode::Range,
                    alert,
                    data: &[],
                },
            );
        }
        if count > MAX_PAYLOAD as u16 {
            return Self::send(
                reply,
                Status {
                    result: ResultCode::Limit,
                    alert,
                    data: &[],
                },
            );
        }
        match RegisterFile::read(&self.shared.table, addr, count) {
            Ok(data) => Self::send(
                reply,
                Status {
                    result: ResultCode::Ok,
                    alert,
                    data,
                },
            ),
            Err(_) => Self::send(
                reply,
                Status {
                    result: ResultCode::Range,
                    alert,
                    data: &[],
                },
            ),
        }
    }

    /// PROFILE read (sec 5.2): resolve the slot's span words against the live
    /// table and gather-send the concatenation. Errors are read-time (sec 5.3):
    /// a bad slot index, an empty slot, or an out-of-bounds span is `range`;
    /// a total past the frame ceiling is `limit`.
    fn read_profile<R: Reply>(&mut self, alert: bool, ctx: &RequestCtx, slot: u8, reply: &mut R) {
        if !ctx.may_reply {
            return;
        }
        let nack = |reply: &mut R, result: ResultCode| {
            Self::send(
                reply,
                Status {
                    result,
                    alert,
                    data: &[],
                },
            )
        };
        let words = self
            .shared
            .table
            .with(|t| t.profile.slot_words(slot).copied());
        let Some(words) = words else {
            return nack(reply, ResultCode::Range);
        };
        let mut spans = [const { MaybeUninit::<&[u8]>::uninit() }; GATHER_MAX];
        let mut n = 0;
        let mut total: u16 = 0;
        for w in words {
            let Some((addr, count)) = crate::regions::profile::span_of(w) else {
                continue; // disabled word: skipped, not a terminator (sec 5.2)
            };
            let Ok(data) = RegisterFile::read(&self.shared.table, addr, count) else {
                return nack(reply, ResultCode::Range);
            };
            spans[n].write(data);
            n += 1;
            total += count;
        }
        if n == 0 {
            return nack(reply, ResultCode::Range);
        }
        if total > MAX_PAYLOAD as u16 {
            return nack(reply, ResultCode::Limit);
        }
        // SAFETY: the loop wrote `spans[i]` for every `i < n` it counted.
        let spans = unsafe { spans[..n].assume_init_ref() };
        let _ = reply.send_status_gather(ResultCode::Ok, alert, spans);
    }

    /// Write, the spine way: check it (a held write also stages above a
    /// watermark), ack per the reply contract, but leave the live table
    /// untouched until the verdict's [`Dispatch::commit`]. A validation reject
    /// nacks with nothing staged (`Done`, no commit owed); a held write
    /// overflowing the staging buffer (a COMMIT drains it) nacks `Busy`,
    /// nothing staged.
    fn write<R: Reply>(
        &mut self,
        alert: bool,
        ctx: &RequestCtx,
        addr: u16,
        data: FrameBytes<'_>,
        hold: bool,
        reply: &mut R,
    ) -> Dispatched {
        let (head, tail) = data.segments();
        let mut checked = self.shared.table.check_split(addr, head, tail);
        let pending = if hold {
            let snap = self.staged.snapshot();
            if checked.is_ok() {
                checked = self.staged.push_split(addr, head, tail);
            }
            PendingWrite::Held { snap }
        } else {
            PendingWrite::Plain { addr, head, tail }
        };
        match checked {
            Ok(()) => {
                Self::ack(alert, ctx, Ok(()), reply);
                *self.pending = Some(pending);
                Dispatched::Pending
            }
            Err(Error::StagingFull) => {
                if ctx.may_reply {
                    Self::send(
                        reply,
                        Status {
                            result: ResultCode::Busy,
                            alert,
                            data: &[],
                        },
                    );
                }
                Dispatched::Done
            }
            // Bounds / rule / lock reject: validate pushed nothing. Nack now;
            // the error reply is sequenced iff the CRC passes.
            Err(e) => {
                Self::ack(alert, ctx, Err(e), reply);
                Dispatched::Done
            }
        }
    }

    fn apply_commit<R: Reply>(&mut self, alert: bool, ctx: &RequestCtx, reply: &mut R) {
        // Capture each entry's span before commit_staged clears the buffer, so
        // hooks fire on the applied values (apply-then-events, mirroring write).
        let mut spans: Vec<(u16, u16), STAGE_ENTRY_CAP> = Vec::new();
        let mut config = false;
        let mut mode = None;
        for (addr, data) in self.staged.iter_all() {
            let len = data.len() as u16;
            config |= reaches_the_kernel(addr, len);
            mode = mode_in(addr, data, &[]).or(mode);
            let _ = spans.push((addr, len));
        }
        if let Some(mode) = mode {
            self.shared.goals_at_rest_before(mode);
        }
        // one count pair per frame: every span of the COMMIT is one set
        if config {
            self.shared.config_commit_begin();
        }
        self.shared.table.commit_staged(self.staged);
        Self::ack(alert, ctx, Ok(()), reply);
        let mut hooks = ControlTableHooks::new(reply);
        for &(addr, len) in &spans {
            self.after_commit(addr, len);
            self.shared
                .table
                .with(|t| t.dispatch_events(addr, len, &mut hooks));
        }
        hooks.finish(|| self.tel_chunks());
        // closed after the hooks, not right behind the stores: the ack
        // between would be compiled twice, once per outcome
        if config {
            self.shared.config_commit_end();
        }
    }

    /// sec 9.2 ENUM: reply with the full UID iff ours begins with the queried
    /// prefix. A mismatch stays silent -- on the broadcast wire, silence and
    /// collision garbage are the host's two tree-descent signals, and a nack
    /// would only manufacture collisions.
    fn enumerate<R: Reply>(
        &mut self,
        alert: bool,
        ctx: &RequestCtx,
        prefix_len: u8,
        prefix: FrameBytes<'_>,
        reply: &mut R,
    ) {
        if !ctx.may_reply {
            return;
        }
        let uid = self.shared.uid();
        if !uid_prefix_matches(uid, prefix_len, prefix) {
            return;
        }
        Self::send(
            reply,
            Status {
                result: ResultCode::Ok,
                alert,
                data: uid,
            },
        );
    }

    /// sec 9.2 ASSIGN: the servo whose UID matches takes the id -- applied
    /// immediately (`set_id`, not the deferred `stage_id`) so the ack leaves
    /// from the new id, and mirrored into the config ID register so a later
    /// SAVE persists it (volatile until then). Non-matching servos stay
    /// silent; the sole matching servo can nack without colliding.
    fn assign<R: Reply>(
        &mut self,
        alert: bool,
        ctx: &RequestCtx,
        uid: FrameBytes<'_>,
        new_id: u8,
        reply: &mut R,
    ) {
        if uid != FrameBytes::from(&self.shared.uid()[..]) {
            return;
        }
        if Id::try_unicast(new_id).is_none() {
            let e = Error::ValidationError(control_table::ValidationKind::Compare);
            return Self::ack(alert, ctx, Err(e), reply);
        }
        self.shared.table.with_mut(|t| {
            t.config.common.id = new_id;
            t.telemetry.common.status_flags |= STATUS_FLAG_UNSAVED;
        });
        reply.set_id(new_id);
        Self::ack(alert, ctx, Ok(()), reply);
    }

    fn mgmt<R: Reply>(
        &mut self,
        alert: bool,
        ctx: &RequestCtx,
        op: MgmtOp,
        args: FrameBytes,
        reply: &mut R,
    ) {
        match op {
            MgmtOp::Save => self.save(alert, ctx, reply),
            MgmtOp::Factory => self.factory(alert, ctx, reply),
            MgmtOp::Reboot => self.reboot(alert, ctx, args, reply),
            // ENUM/ASSIGN/CAL decode to dedicated Request variants; one
            // arriving Mgmt-wrapped is answered like any unknown op.
            MgmtOp::Enum | MgmtOp::Assign | MgmtOp::Cal => {
                self.instruction_error(alert, ctx, reply)
            }
        }
    }

    /// sec 9.4 SAVE -- the only flash-touching operation. Torque gates it (the
    /// ms-scale program stall is the mid-motion hazard, not the data), and
    /// the ack leaves AFTER the store returns: ack == durable, and a failed
    /// program surfaces as `hardware` instead of a lie. A posted data job
    /// runs here first (a COMMIT the main loop has not judged yet must not
    /// persist as the identity) and the position table settles to what the
    /// kernel applies; success clears the unsaved bit and both store bits
    /// (`STATUS_SAVE_CLEARS`).
    fn save<R: Reply>(&mut self, alert: bool, ctx: &RequestCtx, reply: &mut R) {
        if self
            .shared
            .table
            .with(|t| t.control.lifecycle.torque_enable)
        {
            return Self::ack(alert, ctx, Err(Error::AccessError), reply);
        }
        self.shared.data_job_service();
        self.shared.pos_lut_settle();
        let saved = self.persist_table();
        let code = match saved {
            Ok(()) => {
                self.shared
                    .table
                    .with_mut(|t| t.telemetry.common.status_flags &= !STATUS_SAVE_CLEARS);
                ResultCode::Ok
            }
            Err(StoreError) => ResultCode::Hardware,
        };
        Self::ack_code(alert, ctx, code, reply);
    }

    /// Stream the persisted regions into the store -- the slices borrow the
    /// table in place (no staging copy, sec 9.4); blocking for the erase +
    /// program duration.
    fn persist_table(&self) -> Result<(), StoreError> {
        let store = self.shared.store().ok_or(StoreError)?;
        self.shared.table.zero_reserved_persistent();
        // Bounded by the region consts -- the reads cannot fail; the fallback
        // keeps the no-panic contract.
        let config: &[u8; CONFIG_LEN] =
            RegisterFile::read(&self.shared.table, CONFIG_BASE_ADDR, CONFIG_REGION_SIZE)
                .ok()
                .and_then(|s| s.try_into().ok())
                .ok_or(StoreError)?;
        let profile: &[u8; PROFILE_LEN] =
            RegisterFile::read(&self.shared.table, PROFILE_BASE_ADDR, PROFILE_REGION_SIZE)
                .ok()
                .and_then(|s| s.try_into().ok())
                .ok_or(StoreError)?;
        let calib: &[u8; CALIB_LEN] =
            RegisterFile::read(&self.shared.table, CALIB_BASE_ADDR, CALIB_REGION_SIZE)
                .ok()
                .and_then(|s| s.try_into().ok())
                .ok_or(StoreError)?;
        self.shared.with_pos_lut(|k| {
            let lut = k.first_chunk().ok_or(StoreError)?;
            store.save(config, profile, calib, lut)
        })
    }

    /// sec 9.5 REBOOT: the mode, and the bootloader's rate (sec 9.6), are
    /// required args; without them the REBOOT nacks `range` and the servo
    /// stays up.
    fn reboot<R: Reply>(&mut self, alert: bool, ctx: &RequestCtx, args: FrameBytes, reply: &mut R) {
        let Some(reboot) = Reboot::parse(args) else {
            return Self::ack_code(alert, ctx, ResultCode::Range, reply);
        };
        Self::ack(alert, ctx, Ok(()), reply);
        reply.stage_reboot(reboot);
    }

    /// sec 9.5 FACTORY: wipe both saved slots, ack, then stage the reboot that
    /// re-seeds board defaults -- the erased store IS the factory state.
    /// Same torque gate as SAVE (erase is the same stall class, and it ends
    /// in a reboot); a failed wipe nacks `hardware` and does NOT reboot.
    fn factory<R: Reply>(&mut self, alert: bool, ctx: &RequestCtx, reply: &mut R) {
        if self
            .shared
            .table
            .with(|t| t.control.lifecycle.torque_enable)
        {
            return Self::ack(alert, ctx, Err(Error::AccessError), reply);
        }
        let wiped = self.shared.store().ok_or(StoreError).and_then(|s| s.wipe());
        match wiped {
            Ok(()) => {
                Self::ack(alert, ctx, Ok(()), reply);
                // FACTORY takes no args: it always comes back as the app.
                reply.stage_reboot(Reboot::App);
            }
            Err(StoreError) => Self::ack_code(alert, ctx, ResultCode::Hardware, reply),
        }
    }
}
