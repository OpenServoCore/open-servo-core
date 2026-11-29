//! The async client: one adapter, one command in flight, typed digests over
//! the raw record stream. Payloads come from `osc_protocol::build`, so a
//! client cannot emit a malformed instruction; the engine re-validates and
//! its rejections surface as [`Error::Link`].

use std::collections::BTreeMap;
use std::time::Duration;

use futures_lite::future;
use osc_host::engine::{Command, Outcome, TbExpect};
use osc_host::link::record::{self as rec, ExchangeResult};
use osc_protocol::build;
use osc_protocol::table;
use osc_protocol::version::unpack_version;
use osc_protocol::wire::{BaudRate, Id, Inst, Opcode, ResultCode};

use crate::error::{Error, LinkError, RejectReason};
use crate::pipe::{Pipe, PipeError};
use crate::session::{BusMode, LinkInfo, Record, Session, Tag};

/// One decoded status frame: the responder's verdict plus payload.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Status {
    /// GREAD list position; 0 for unicast; arrival order under ENUM collect.
    pub slot: u8,
    pub id: u8,
    /// `None` only for a reserved result-code pattern (kept visible rather
    /// than dropped -- a rogue-frame symptom).
    pub result: Option<ResultCode>,
    /// Device-level alarm (protocol sec 5.3 layer 3): the node's fault
    /// register is nonzero. Orthogonal to `result`.
    pub alert: bool,
    pub payload: Vec<u8>,
}

/// The raw digest of one command: streamed statuses plus its terminal.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Reply {
    pub statuses: Vec<Status>,
    pub outcome: Outcome,
    /// Adapter tick at the DONE; [`Client::ticks`] converts.
    pub tick: u32,
    /// Ring bytes that anchored no clean status during the await.
    pub garble: u16,
    /// Garble after the last clean frame (the sec 9.2 trailing-energy bit).
    pub trailing: bool,
    /// Whole adapter RX rings lost unread (the PC stopped draining USB);
    /// the garble and seq holes that follow are their wreckage.
    pub laps: u16,
}

/// One collected TEL burst. `frames` are the CRC-clean `Stream` statuses in
/// arrival order (payload byte 0 is the stream_seq -- a corrupt frame is
/// dropped by the adapter and shows up as `garble` plus a seq gap).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StreamReply {
    /// The arm's own ack, when the instruction owed one (a broadcast or
    /// NOREPLY arm owes none).
    pub ack: Option<Status>,
    pub frames: Vec<Status>,
    /// `Complete` at the LAST-flagged frame; `Timeout` when the window
    /// expired first.
    pub outcome: Outcome,
    pub tick: u32,
    /// Engine-counted clean statuses (ack + frames) -- a cross-check
    /// against record loss.
    pub statuses: u16,
    pub garble: u16,
    pub trailing: bool,
    /// See [`Reply::laps`].
    pub laps: u16,
}

/// One clean tinyboot reply (link sec 7.1), sync word, length and CRC
/// stripped.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TbFrame {
    pub slot: u8,
    pub cmd: u8,
    pub status: u8,
    pub addr: u32,
    pub flags: u8,
    pub data: Vec<u8>,
}

impl TbFrame {
    pub(crate) fn parse(slot: u8, frame: &[u8]) -> Result<Self, Error> {
        match *frame {
            [cmd, status, a0, a1, a2, flags, ref data @ ..] => Ok(Self {
                slot,
                cmd,
                status,
                addr: u32::from_le_bytes([a0, a1, a2, 0]),
                flags,
                data: data.to_vec(),
            }),
            _ => Err(Error::Link(LinkError::Malformed)),
        }
    }
}

/// The digest of one TB_EXCHANGE: its clean replies plus its terminal.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TbReply {
    pub frames: Vec<TbFrame>,
    pub outcome: Outcome,
    pub tick: u32,
    pub garble: u16,
    pub trailing: bool,
    pub laps: u16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ping {
    pub model: u16,
    pub fw: u16,
    pub alert: bool,
}

/// A GREAD chain digest. Chain-level trouble is data, not `Err`: a silent
/// slot truncates `statuses` and names itself, `predecessor-silent` arrives
/// as a per-slot result.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Chain {
    pub statuses: Vec<Status>,
    /// The slot that produced nothing, when the chain timed out.
    pub timeout_slot: Option<u8>,
}

/// Client-side watchdog on pipe delivery: catches a dead adapter, carries
/// no protocol meaning (the engine owns every protocol window), so it sits
/// orders of magnitude above them.
pub const DEFAULT_GUARD: Duration = Duration::from_secs(2);

pub struct Client<P: Pipe> {
    pub(crate) pipe: P,
    pub(crate) session: Session,
    #[cfg(feature = "bench")]
    pub(crate) anchor: crate::wire::EdgeAnchor,
    info: LinkInfo,
    guard: Duration,
    resend: bool,
    resent: u32,
    /// Each id's packed firmware version as its last PING or identity read
    /// reported it this session; a discover or a timeout forgets it.
    versions: BTreeMap<u8, u16>,
}

/// Whether a servo of packed version `fw` has the protocol blocks where
/// `osc_protocol::table` puts them (protocol sec 5.4): the same major and,
/// while the major is 0, the exact minor; past 0 a later minor only adds.
pub fn layout_matches(fw: u16) -> bool {
    let (major, minor, _) = unpack_version(fw);
    major == table::LAYOUT_MAJOR
        && (minor == table::LAYOUT_MINOR || (major != 0 && minor > table::LAYOUT_MINOR))
}

impl<P: Pipe> Client<P> {
    /// The session's first request is GET_INFO (link sec 2); its INFO
    /// carries the tick rate results are counted in.
    pub async fn connect(pipe: P) -> Result<Self, Error> {
        let mut c = Self {
            pipe,
            session: Session::new(),
            #[cfg(feature = "bench")]
            anchor: Default::default(),
            info: LinkInfo {
                ticks_per_us: 1,
                ..Default::default()
            },
            guard: DEFAULT_GUARD,
            resend: false,
            resent: 0,
            versions: BTreeMap::new(),
        };
        let mut out = Vec::new();
        let tag = c.session.encode_get_info(&mut out);
        let result = c.request_done(&out, tag).await?;
        c.info = LinkInfo::parse(&result).ok_or(LinkError::Malformed)?;
        Ok(c)
    }

    pub fn info(&self) -> LinkInfo {
        self.info
    }

    /// Reach the transport (the fake backend's sim hooks live there).
    pub fn pipe_mut(&mut self) -> &mut P {
        &mut self.pipe
    }

    pub fn set_guard(&mut self, guard: Duration) {
        self.guard = guard;
    }

    pub fn guard(&self) -> Duration {
        self.guard
    }

    /// Send a unicast READ or WRITE once more when it draws no reply: a
    /// frame the servo dropped draws none, and the host's timeout and retry
    /// close the loop (protocol sec 5.3). Off until a caller turns it on.
    /// Only those two instructions go again: each leaves the table as one
    /// receipt does. MGMT, PING, the TEL carrier, group and broadcast
    /// instructions never do, nor a write over `id` or `baud_rate_idx`
    /// (protocol sec 8).
    pub fn set_resend(&mut self, on: bool) {
        self.resend = on;
    }

    /// The instructions sent once more since the last take.
    pub fn take_resent(&mut self) -> u32 {
        std::mem::take(&mut self.resent)
    }

    /// Give the transport back (to close a pipe that closes by value).
    pub fn into_pipe(self) -> P {
        self.pipe
    }

    /// Convert a terminal tick count (a span, not an instant) to wall time.
    pub fn ticks(&self, span: u32) -> Duration {
        Duration::from_nanos(span as u64 * 1_000 / self.info.ticks_per_us as u64)
    }

    async fn recv_guarded(&mut self) -> Result<Vec<u8>, Error> {
        let recv = async { Some(self.pipe.recv().await) };
        let lapse = async {
            futures_timer::Delay::new(self.guard).await;
            None
        };
        match future::or(recv, lapse).await {
            Some(chunk) => Ok(chunk?),
            None => Err(Error::Pipe(PipeError::Stalled)),
        }
    }

    pub(crate) async fn next_record(&mut self) -> Result<Record, Error> {
        loop {
            if let Some(record) = self.session.next_record()? {
                return Ok(record);
            }
            let chunk = self.recv_guarded().await?;
            self.session.on_bytes(&chunk);
        }
    }

    /// Send one encoded request and gather it to its DONE: the FRAMEs on
    /// its seq (as `slot, frame`), then the DONE's result. An ERROR on the
    /// seq, or the framing ERROR no seq owns, is the adapter refusing it.
    pub(crate) async fn request(
        &mut self,
        out: &[u8],
        tag: Tag,
    ) -> Result<(Vec<(u8, Vec<u8>)>, Vec<u8>), Error> {
        self.pipe.send(out).await?;
        let mut frames = Vec::new();
        loop {
            match self.next_record().await? {
                Record::Frame { seq, slot, bytes } if seq == tag.seq => frames.push((slot, bytes)),
                Record::Done { seq, kind, result } if seq == tag.seq && kind == tag.kind => {
                    return Ok((frames, result));
                }
                Record::Error { seq, kind, code }
                    if (seq, kind) == (tag.seq, tag.kind)
                        || (seq, kind) == (rec::SEQ_NONE, rec::KIND_NONE) =>
                {
                    return Err(Error::Link(LinkError::Rejected(RejectReason::from_byte(
                        code,
                    ))));
                }
                other => return Err(desync(&format!("a response to {tag:?}"), &other)),
            }
        }
    }

    /// [`Self::request`] for a kind that streams no FRAMEs.
    pub(crate) async fn request_done(&mut self, out: &[u8], tag: Tag) -> Result<Vec<u8>, Error> {
        match self.request(out, tag).await? {
            (frames, result) if frames.is_empty() => Ok(result),
            (frames, _) => Err(desync_msg(format!(
                "{} FRAMEs ahead of a DONE that owes none",
                frames.len()
            ))),
        }
    }

    /// Run one exchange-shaped command (OSC_EXCHANGE, OSC_RESCUE) to its
    /// DONE.
    async fn run_exchange(
        &mut self,
        cmd: Command<'_>,
    ) -> Result<(Vec<Status>, ExchangeResult), Error> {
        let mut out = Vec::new();
        let tag = self.session.encode_submit(&mut out, &cmd);
        let (frames, result) = self.request(&out, tag).await?;
        let statuses = frames
            .into_iter()
            .map(|(slot, frame)| match frame[..] {
                [id, inst, ..] => {
                    let inst = Inst(inst);
                    Ok(Status {
                        slot,
                        id,
                        result: inst.result(),
                        alert: inst.alert(),
                        payload: frame[2..].to_vec(),
                    })
                }
                _ => Err(Error::Link(LinkError::Malformed)),
            })
            .collect::<Result<Vec<_>, _>>()?;
        let x = ExchangeResult::parse(&result).ok_or(LinkError::Malformed)?;
        Ok((statuses, x))
    }

    pub async fn exchange(&mut self, id: Id, inst: Inst, payload: &[u8]) -> Result<Reply, Error> {
        let (statuses, x) = self
            .run_exchange(Command::Exchange { id, inst, payload })
            .await?;
        if matches!(x.outcome, Outcome::Timeout { .. }) && id.is_unicast() {
            self.versions.remove(&id.as_byte());
        }
        Ok(Reply {
            statuses,
            outcome: x.outcome,
            tick: x.tick,
            garble: x.garble,
            trailing: x.trailing,
            laps: x.laps,
        })
    }

    /// Stream-tagged exchange (TEL burst carrier): submit `inst`, then keep
    /// collecting until the LAST-flagged frame or until `window` -- the
    /// whole-burst allowance the adapter enforces -- expires (the reply then
    /// carries `Outcome::Timeout`). The pipe guard must exceed `window` for
    /// a burst that goes quiet mid-stream ([`Client::set_guard`]).
    pub async fn exchange_stream(
        &mut self,
        id: Id,
        inst: Inst,
        payload: &[u8],
        window: Duration,
    ) -> Result<StreamReply, Error> {
        let window_us = u32::try_from(window.as_micros()).unwrap_or(u32::MAX);
        let (mut statuses, t) = self
            .run_exchange(Command::ExchangeStream {
                id,
                inst,
                payload,
                window_us,
            })
            .await?;
        let ack = match statuses.first() {
            Some(s) if s.result != Some(ResultCode::Stream) => Some(statuses.remove(0)),
            _ => None,
        };
        Ok(StreamReply {
            ack,
            frames: statuses,
            outcome: t.outcome,
            tick: t.tick,
            statuses: t.frames,
            garble: t.garble,
            trailing: t.trailing,
            laps: t.laps,
        })
    }

    /// Quiet bus time (the sec 8 pacing primitive): wall time on hardware,
    /// sim time on the fake adapter.
    pub async fn pause(&mut self, d: Duration) {
        self.pipe.pause(d).await;
    }

    /// Digest a single-status reply: exactly one OK status or an error.
    fn sole_ok(reply: Reply) -> Result<Status, Error> {
        if let Outcome::Timeout { slot } = reply.outcome {
            return Err(Error::Timeout { slot });
        }
        let [status] = <[Status; 1]>::try_from(reply.statuses)
            .map_err(|got| desync_msg(format!("one status, got {}", got.len())))?;
        match status.result {
            Some(ResultCode::Ok) => Ok(status),
            Some(code) => Err(Error::Servo(code)),
            None => Err(desync_msg("reserved result code".into())),
        }
    }

    pub async fn ping(&mut self, id: Id) -> Result<Ping, Error> {
        let inst = Inst::instruction(Opcode::Ping, 0);
        let status = Self::sole_ok(self.exchange(id, inst, &[]).await?)?;
        if status.payload.len() < 4 {
            return Err(desync_msg("short PING payload".into()));
        }
        let fw = u16::from_le_bytes([status.payload[2], status.payload[3]]);
        self.note_version(id, fw);
        Ok(Ping {
            model: u16::from_le_bytes([status.payload[0], status.payload[1]]),
            fw,
            alert: status.alert,
        })
    }

    /// Note the packed firmware version `id` reported (PING or identity).
    pub(crate) fn note_version(&mut self, id: Id, fw: u16) {
        if id.is_unicast() {
            self.versions.insert(id.as_byte(), fw);
        }
    }

    /// Forget every id's version: after a discover any id may be another
    /// servo.
    pub fn forget_versions(&mut self) {
        self.versions.clear();
    }

    /// Stand a protocol block call (protocol sec 5.4: status, counters,
    /// the bus settings) behind the servo's layout: the version noted this
    /// session, or one PING where there is none. A servo of another layout
    /// gets [`Error::Layout`] and nothing more is sent: its blocks lie
    /// elsewhere, and only the firmware update reaches it.
    pub async fn check_layout(&mut self, id: Id) -> Result<(), Error> {
        let fw = match self.versions.get(&id.as_byte()) {
            Some(&fw) => fw,
            None => self.ping(id).await?.fw,
        };
        if layout_matches(fw) {
            Ok(())
        } else {
            Err(Error::Layout { fw })
        }
    }

    pub async fn read(&mut self, id: Id, addr: u16, count: u16) -> Result<Vec<u8>, Error> {
        let mut p = [0u8; 8];
        let n = build::read(&mut p, addr, count).ok_or(Error::Servo(ResultCode::Range))?;
        let inst = Inst::instruction(Opcode::Read, 0);
        let status = Self::sole_ok(self.exchange_again(id, inst, &p[..n]).await?)?;
        Ok(status.payload)
    }

    /// [`Self::exchange`], sent once more on a timeout while resend is on.
    async fn exchange_again(&mut self, id: Id, inst: Inst, payload: &[u8]) -> Result<Reply, Error> {
        let reply = self.exchange(id, inst, payload).await?;
        if !self.resend || !matches!(reply.outcome, Outcome::Timeout { .. }) {
            return Ok(reply);
        }
        self.resent += 1;
        self.exchange(id, inst, payload).await
    }

    /// Read `[lo, hi)` in as many status-frame-sized READs as it takes.
    pub async fn read_span(&mut self, id: Id, lo: u16, hi: u16) -> Result<Vec<u8>, Error> {
        const CHUNK: u16 = 252;
        let mut out = Vec::with_capacity(hi.saturating_sub(lo) as usize);
        let mut addr = lo;
        while addr < hi {
            let len = CHUNK.min(hi - addr);
            let b = self.read(id, addr, len).await?;
            if b.len() < len as usize {
                return Err(desync_msg(format!("short read at {addr:#06x}")));
            }
            out.extend_from_slice(&b[..len as usize]);
            addr += len;
        }
        Ok(out)
    }

    /// Single-target PROFILE read (sec 5.2): the payload names a slot the
    /// target pre-configured; the reply streams its gathered spans.
    pub async fn read_profile(&mut self, id: Id, slot: u8) -> Result<Vec<u8>, Error> {
        let mut p = [0u8; 1];
        let n = build::read_profile(&mut p, slot).ok_or(Error::Servo(ResultCode::Range))?;
        let inst = Inst::instruction(Opcode::Read, Inst::FLAG_PROFILE);
        let status = Self::sole_ok(self.exchange_again(id, inst, &p[..n]).await?)?;
        Ok(status.payload)
    }

    pub async fn write(&mut self, id: Id, addr: u16, data: &[u8]) -> Result<(), Error> {
        self.write_flags(id, addr, data, 0).await
    }

    /// HOLD-staged write: applied by the next COMMIT.
    pub async fn write_hold(&mut self, id: Id, addr: u16, data: &[u8]) -> Result<(), Error> {
        self.write_flags(id, addr, data, Inst::FLAG_HOLD).await
    }

    async fn write_flags(
        &mut self,
        id: Id,
        addr: u16,
        data: &[u8],
        flags: u8,
    ) -> Result<(), Error> {
        let mut p = vec![0u8; data.len() + 4];
        let n = build::write(&mut p, addr, data).ok_or(Error::Servo(ResultCode::Limit))?;
        let inst = Inst::instruction(Opcode::Write, flags);
        // The servo moves its address or rate after the reply: a lost reply
        // may hide a move it made, and a resend can only garble it.
        let moves = addr <= table::BAUD_RATE_IDX && addr as usize + data.len() > table::ID as usize;
        let reply = if moves {
            self.exchange(id, inst, &p[..n]).await?
        } else {
            self.exchange_again(id, inst, &p[..n]).await?
        };
        Self::sole_ok(reply)?;
        Ok(())
    }

    /// Fire-and-forget write: completes at wire-TX end, no status owed.
    pub async fn write_noreply(&mut self, id: Id, addr: u16, data: &[u8]) -> Result<(), Error> {
        let mut p = vec![0u8; data.len() + 4];
        let n = build::write(&mut p, addr, data).ok_or(Error::Servo(ResultCode::Limit))?;
        let inst = Inst::instruction(Opcode::Write, Inst::FLAG_NOREPLY);
        self.exchange(id, inst, &p[..n]).await?;
        Ok(())
    }

    pub async fn gread(&mut self, ids: &[Id], addr: u16, count: u16) -> Result<Chain, Error> {
        let mut p = vec![0u8; ids.len() + 8];
        let n = build::gread_uniform(&mut p, addr, count, ids)
            .ok_or(Error::Servo(ResultCode::Limit))?;
        let inst = Inst::instruction(Opcode::Gread, 0);
        let reply = self.exchange(Id::BROADCAST, inst, &p[..n]).await?;
        Ok(chain_digest(reply))
    }

    /// Uniform profile-slot GREAD (sec 5.2): each target streams the span
    /// list it pre-configured for `slot`.
    pub async fn gread_profile(&mut self, ids: &[Id], slot: u8) -> Result<Chain, Error> {
        let mut p = vec![0u8; ids.len() + 4];
        let n = build::gread_profile_uniform(&mut p, slot, ids)
            .ok_or(Error::Servo(ResultCode::Limit))?;
        let inst = Inst::instruction(Opcode::Gread, Inst::FLAG_PROFILE);
        let reply = self.exchange(Id::BROADCAST, inst, &p[..n]).await?;
        Ok(chain_digest(reply))
    }

    /// Uniform GWRITE (silent unless a slice is missing -- completes at TX
    /// end). `count` is the per-target data width; every pair must match it.
    pub async fn gwrite(
        &mut self,
        addr: u16,
        count: u8,
        pairs: &[(Id, &[u8])],
    ) -> Result<(), Error> {
        self.gwrite_flags(addr, count, pairs, 0).await
    }

    /// HOLD-staged uniform GWRITE: the fleet applies on the next COMMIT.
    pub async fn gwrite_hold(
        &mut self,
        addr: u16,
        count: u8,
        pairs: &[(Id, &[u8])],
    ) -> Result<(), Error> {
        self.gwrite_flags(addr, count, pairs, Inst::FLAG_HOLD).await
    }

    async fn gwrite_flags(
        &mut self,
        addr: u16,
        count: u8,
        pairs: &[(Id, &[u8])],
        flags: u8,
    ) -> Result<(), Error> {
        let mut p = vec![0u8; 4 + pairs.len() * (1 + count as usize)];
        let mut b = build::GwriteUniform::new(&mut p, addr, count)
            .ok_or(Error::Servo(ResultCode::Limit))?;
        for (id, data) in pairs {
            b.push(*id, data).ok_or(Error::Servo(ResultCode::Limit))?;
        }
        let n = b.finish().ok_or(Error::Servo(ResultCode::Limit))?;
        let inst = Inst::instruction(Opcode::Gwrite, flags);
        self.exchange(Id::BROADCAST, inst, &p[..n]).await?;
        Ok(())
    }

    /// Broadcast COMMIT: applies every held write in the same instant.
    pub async fn commit(&mut self) -> Result<(), Error> {
        let inst = Inst::instruction(Opcode::Commit, 0);
        self.exchange(Id::BROADCAST, inst, &[]).await?;
        Ok(())
    }

    /// Rescue pulse; the host UART lands at 0.5M with the rescued fleet.
    pub async fn rescue(&mut self) -> Result<(), Error> {
        self.run_exchange(Command::Rescue).await?;
        self.info.bps = BaudRate::RESCUE.as_hz();
        Ok(())
    }

    /// Host-side UART rate only (SET_BUS in osc mode); servo-first
    /// ordering is [`crate::mgmt::set_baud`]'s job.
    pub async fn host_baud(&mut self, rate: BaudRate) -> Result<(), Error> {
        self.set_bus(BusMode::Osc, rate.as_hz()).await
    }

    /// SET_BUS (link sec 5): the bus mode and the adapter's rate, together.
    pub async fn set_bus(&mut self, mode: BusMode, bps: u32) -> Result<(), Error> {
        let mut out = Vec::new();
        let tag = self.session.encode_set_bus(&mut out, mode, bps);
        match self.request_done(&out, tag).await?[..] {
            [m, b0, b1, b2, b3]
                if m == mode.byte() && u32::from_le_bytes([b0, b1, b2, b3]) == bps =>
            {
                self.info.mode = m;
                self.info.bps = bps;
                Ok(())
            }
            ref other => Err(desync_msg(format!(
                "SET_BUS to {mode:?} at {bps} bps answered {other:?}"
            ))),
        }
    }

    /// One tinyboot frame, sent with no break (link sec 7). `window` is the
    /// whole reply allowance in whole microseconds, saturating; zero for
    /// [`TbExpect::None`]. The pipe guard must exceed it. `addr` is 24 bits
    /// on the wire; a wider one is refused as `MALFORMED`, never truncated.
    pub async fn tb_exchange(
        &mut self,
        expect: TbExpect,
        window: Duration,
        cmd: u8,
        addr: u32,
        flags: u8,
        data: &[u8],
    ) -> Result<TbReply, Error> {
        if addr > 0xFF_FFFF {
            return Err(Error::Link(LinkError::Rejected(RejectReason::Malformed)));
        }
        let window_us = u32::try_from(window.as_micros()).unwrap_or(u32::MAX);
        let mut out = Vec::new();
        let tag = self.session.encode_submit(
            &mut out,
            &Command::TbExchange {
                cmd,
                addr,
                flags,
                data,
                expect,
                window_us,
            },
        );
        let (frames, result) = self.request(&out, tag).await?;
        let frames = frames
            .into_iter()
            .map(|(slot, frame)| TbFrame::parse(slot, &frame))
            .collect::<Result<Vec<_>, _>>()?;
        let x = ExchangeResult::parse(&result).ok_or(LinkError::Malformed)?;
        Ok(TbReply {
            frames,
            outcome: x.outcome,
            tick: x.tick,
            garble: x.garble,
            trailing: x.trailing,
            laps: x.laps,
        })
    }

    /// The adapter's copy of the fleet's RESPONSE_DEADLINE register.
    pub async fn set_response_deadline(&mut self, us: u16) -> Result<(), Error> {
        let mut out = Vec::new();
        let tag = self
            .session
            .encode_submit(&mut out, &Command::SetResponseDeadline { us });
        self.request_empty(&out, tag).await
    }

    /// Drive both DUT power rails (absolute state); returns the rails'
    /// `(3V3, 5V)` state after the change.
    pub async fn set_rails(&mut self, v3v3: bool, v5: bool) -> Result<(bool, bool), Error> {
        self.rails_op(v3v3 as u8 | (v5 as u8) << 1, 0b11).await
    }

    /// Drive the 3V3 rail, 5V untouched.
    pub async fn set_rail_3v3(&mut self, on: bool) -> Result<(bool, bool), Error> {
        self.rails_op(on as u8, 0b01).await
    }

    /// Drive the 5V rail, 3V3 untouched.
    pub async fn set_rail_5v(&mut self, on: bool) -> Result<(bool, bool), Error> {
        self.rails_op((on as u8) << 1, 0b10).await
    }

    /// Read the rails without driving them.
    pub async fn rails(&mut self) -> Result<(bool, bool), Error> {
        self.rails_op(0, 0).await
    }

    async fn rails_op(&mut self, state: u8, mask: u8) -> Result<(bool, bool), Error> {
        let mut out = Vec::new();
        let tag = self.session.encode_rails(&mut out, state, mask);
        match self.request_done(&out, tag).await?[..] {
            [state] => Ok((state & 1 != 0, state & 2 != 0)),
            _ => Err(Error::Link(LinkError::Malformed)),
        }
    }

    /// Hand the adapter to its resident bootloader; the DONE is the last
    /// record this session delivers.
    pub async fn enter_bootloader(&mut self) -> Result<(), Error> {
        let mut out = Vec::new();
        let tag = self.session.encode_adapter_iap(&mut out);
        self.request_empty(&out, tag).await
    }

    /// [`Self::request_done`] for a kind whose DONE carries no result.
    pub(crate) async fn request_empty(&mut self, out: &[u8], tag: Tag) -> Result<(), Error> {
        if self.request_done(out, tag).await?.is_empty() {
            Ok(())
        } else {
            Err(Error::Link(LinkError::Malformed))
        }
    }
}

fn chain_digest(reply: Reply) -> Chain {
    Chain {
        statuses: reply.statuses,
        timeout_slot: match reply.outcome {
            Outcome::Timeout { slot } => Some(slot),
            _ => None,
        },
    }
}

pub(crate) fn desync(expected: &str, got: &Record) -> Error {
    desync_msg(format!("expected {expected}, got {got:?}"))
}

pub(crate) fn desync_msg(msg: String) -> Error {
    Error::Link(LinkError::Desync(msg))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tb_frame_parses_the_link_body() {
        assert_eq!(
            TbFrame::parse(2, &[3, 1, 0x00, 0x04, 0x08, 0x01, 0xDE, 0xAD]),
            Ok(TbFrame {
                slot: 2,
                cmd: 3,
                status: 1,
                addr: 0x0008_0400,
                flags: 0x01,
                data: vec![0xDE, 0xAD],
            })
        );
        assert_eq!(
            TbFrame::parse(0, &[3, 1, 0, 0, 0, 0]).map(|f| f.data),
            Ok(vec![])
        );
    }

    #[test]
    fn tb_frame_shorter_than_its_header_is_malformed() {
        assert_eq!(
            TbFrame::parse(0, &[3, 1, 0, 0, 0]),
            Err(Error::Link(LinkError::Malformed))
        );
    }
}
