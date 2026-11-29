//! `osc-bus` - the bus driver CLI for an osc-native bus, driven through the
//! osc-adapter: discovery, rescue, id/baud management, firmware updates,
//! persistence, profiles, one-shot reads/writes, typed get/set/dump, and the
//! adapter's own management verbs (rails, bootloader). A thin surface over
//! osc-client - every choreography lives in the library. `osc-ident` is
//! the identification, calibration and tuning tool; wire measurement is the
//! bench `tool-*` binaries' job.

// clap's derive parses every Cmd variant in one generated function, and an allow on the
// enum does not reach it.
#![allow(clippy::large_unopt_stack_frames)]

mod boot;
mod bus;
mod descriptor;
mod state;

use anyhow::{Context, Result, bail};
use clap::{Parser, Subcommand};
use osc_client::blocking::Client;
use osc_client::calib::GearClass;
use osc_client::mgmt::{Found, Uid};
use osc_client::nusb::NusbPipe;
use osc_client::pipe::Pipe;
use osc_client::record::{self, Diag};
use osc_client::session::LinkInfo;
use osc_client::{BaudRate, Id, Inst, Opcode, ResultCode};
use osc_protocol::build;
use osc_protocol::table::{
    MODEL_NUMBER, PROFILE_SPANS_PER_SLOT, profile_slot_addr, profile_span_split, profile_span_word,
};
use osc_protocol::wire::UID_LEN;

#[derive(Parser, Debug)]
#[command(
    name = "osc-bus",
    about = "The bus driver CLI: drive an osc-native servo bus through the osc-adapter. osc-ident is the identification, calibration and tuning tool."
)]
struct Cli {
    #[command(flatten)]
    bus: bus::Bus,
    /// Servo id for the unicast verbs.
    #[arg(short, long, global = true, default_value_t = 1)]
    id: u8,
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand, Debug)]
enum Cmd {
    /// Adapter link info (version, tick rate).
    Info,
    /// Read the DUT power rail state (3V3 / 5V) without driving it.
    Rails,
    /// Drive the 3V3 rail, 5V untouched.
    #[command(name = "3v3")]
    Rail3v3 {
        #[arg(value_parser = on_off, action = clap::ArgAction::Set)]
        on: bool,
    },
    /// Drive the 5V rail, 3V3 untouched.
    #[command(name = "5v")]
    Rail5v {
        #[arg(value_parser = on_off, action = clap::ArgAction::Set)]
        on: bool,
    },
    /// Hand the adapter to the WCH bootloader (4348:55e0, wlink-iap).
    Bootloader,
    /// Install a firmware image on the roster servos in one session with
    /// each in its bootloader; one reset ends it. Bootloaders with no app
    /// are left to `osc-bus boot`.
    Flash(boot::FlashArgs),
    /// Firmware update one step at a time: check, enter, list, flash, reset.
    ///
    /// Preferred procedure for a firmware update:
    ///
    ///   1. Rest the robot: every servo goes limp.
    ///   2. `osc-bus boot check` prints each servo's rate; bring any odd one
    ///      to the common rate with `osc-bus baud`.
    ///   3. `osc-bus boot enter --rate R`
    ///   4. `osc-bus boot check` exits 0: every servo is in its bootloader.
    ///   5. `osc-bus boot list --rate R`
    ///   6. `osc-bus boot flash <bin> --rate R <uid>...` for each image.
    ///   7. `osc-bus boot reset --rate R`
    ///   8. `osc-bus discover` shows every servo again; confirm the versions
    ///      (`osc-bus ping`).
    ///
    /// For a single image on a fleet of one board type, `osc-bus flash <bin>
    /// --rate R` runs steps 3 to 8 in one go. Bootloaders with no app
    /// (fresh boards, a failed install) take the steps above.
    #[command(verbatim_doc_comment)]
    Boot {
        #[command(subcommand)]
        cmd: boot::BootCmd,
    },
    /// One raw tinyboot exchange at --rate, the bus back in osc mode after.
    Tb(boot::TbArgs),
    /// Enumerate every servo (id + UID) -- all supported bauds, or just --baud.
    Discover,
    /// Rescue-pulse the bus to 0.5 M and enumerate whoever answers.
    Rescue {
        /// After the rescue, migrate every found servo to this rate.
        #[arg(long)]
        set_baud: Option<String>,
        /// Persist each rescued servo's config with MGMT SAVE (torque must
        /// be off).
        #[arg(long)]
        save: bool,
    },
    /// One broadcast ENUM query (LSB-first bit prefix, protocol sec 9.2);
    /// prints the raw reply evidence.
    Enum {
        /// Prefix length in bits (0..=128).
        #[arg(long, default_value_t = 0)]
        prefix_len: u8,
        /// Prefix bytes as hex (`ceil(prefix_len/8)` bytes, wire order).
        #[arg(long, default_value = "")]
        prefix: String,
    },
    /// Move the servo with this UID to a new id (broadcast ASSIGN).
    Assign {
        /// Target UID: 16 hex bytes as printed by discover.
        uid: String,
        /// New id (1..=249). Volatile until SAVE.
        new_id: u8,
    },
    /// Fleet baud migration, servo-first, with the reunion roster.
    Baud {
        /// Target baud.
        to: String,
        /// Servos to migrate; defaults to --id.
        #[arg(long, value_delimiter = ',')]
        ids: Vec<u8>,
    },
    /// Persist the live config + profiles (protocol sec 9.4; torque must be off).
    Save,
    /// Wipe both saved slots; the servo reboots itself to board defaults.
    Factory,
    /// Ack, then reset once the ack has drained.
    Reboot {
        /// Reset into the bootloader instead, which then runs at this rate.
        #[arg(long, value_name = "BAUD")]
        bootloader: Option<String>,
    },
    /// Report a servo's stored state and, with --from, restore a saved
    /// table and SAVE; --factory wipes the saved images first.
    Recover(state::RecoverArgs),
    /// Read or configure a protocol sec 5.2 profile slot.
    Profile {
        #[command(subcommand)]
        cmd: ProfileCmd,
    },
    /// Broadcast CAL break trains (protocol sec 9.3) with per-servo
    /// convergence readback.
    Syntonize {
        /// Trains to send (>= 2 per the sec 9.3 boot guidance).
        #[arg(long, default_value_t = 3)]
        trains: u8,
        /// Break spacing in us, crystal-paced by the adapter.
        #[arg(long, default_value_t = 400)]
        gap_us: u16,
        /// Measured gaps per train (the adapter sends gaps + 1 breaks).
        #[arg(long, default_value_t = 8)]
        gaps: u8,
        /// Servos to trace trim_steps on; defaults to --id.
        #[arg(long, value_delimiter = ',')]
        ids: Vec<u8>,
    },
    /// One ping: model, firmware, the ALERT bit.
    Ping,
    /// Identity + health from the common register block (protocol sec 5.4),
    /// then the stored state, the refused modes, the latched fault and the
    /// servo's own health (protocol sec 5.9).
    Status,
    /// Zero the telemetry transport counters (rw-clear).
    Clear {
        /// Servos to clear; defaults to --id.
        #[arg(long, value_delimiter = ',')]
        ids: Vec<u8>,
    },
    /// Read a control-table span, hex-dumped.
    Read {
        /// Table address (0x-hex or decimal).
        addr: String,
        /// Byte count (single status frame: <= 252).
        #[arg(default_value_t = 4)]
        len: u16,
    },
    /// Write hex bytes at a control-table address.
    Write {
        /// Table address (0x-hex or decimal).
        addr: String,
        /// Payload as hex bytes.
        data: String,
        /// Stage under HOLD; applied by the next COMMIT.
        #[arg(long)]
        hold: bool,
        /// Fire-and-forget: no status frame owed.
        #[arg(long, conflicts_with = "hold")]
        noreply: bool,
    },
    /// Uniform group read: one status chain in list order (protocol sec 6).
    Gread {
        /// Table address (0x-hex or decimal).
        addr: String,
        /// Bytes per target.
        #[arg(default_value_t = 4)]
        count: u16,
        /// Targets in chain order; defaults to --id.
        #[arg(long, value_delimiter = ',')]
        ids: Vec<u8>,
    },
    /// Uniform group write: the same data to every target, no replies.
    Gwrite {
        /// Table address (0x-hex or decimal).
        addr: String,
        /// Per-target data as hex bytes.
        data: String,
        /// Targets; defaults to --id.
        #[arg(long, value_delimiter = ',')]
        ids: Vec<u8>,
        /// Stage under HOLD; the fleet applies on COMMIT.
        #[arg(long)]
        hold: bool,
    },
    /// Broadcast COMMIT: every held write applies in the same instant.
    Commit,
    /// Read one register by name, decoded per the device descriptor.
    Get {
        /// Register name (see `dump` for the roster).
        field: String,
    },
    /// Write one register by name, encoded per the device descriptor.
    Set {
        /// Register name.
        field: String,
        /// Value: decimal/0x-hex int, on|off for bool, variant name or number
        /// for enum, hex bytes for a bytes field.
        #[arg(allow_hyphen_values = true)]
        value: String,
        /// Stage under HOLD; applied by the next COMMIT.
        #[arg(long)]
        hold: bool,
        /// Fire-and-forget: no status frame owed.
        #[arg(long, conflicts_with = "hold")]
        noreply: bool,
    },
    /// Read the whole control table, one decoded line per descriptor field.
    Dump,
    /// Flash the STAT lamp at logged moments, the bench clapper: one CSV
    /// line per flash on stdout, `flash,t_before,t_after` in Unix seconds
    /// taken either side of the write.
    Clapper {
        /// Number of flashes.
        #[arg(long, default_value_t = 12)]
        flashes: u32,
        /// Flash length in control ticks (20 kHz, so 2000 is 100 ms).
        #[arg(long, default_value_t = 2000)]
        ticks: u16,
    },
}

#[derive(Subcommand, Debug)]
enum ProfileCmd {
    /// Decode a slot's span words and read the gathered bytes.
    Get {
        #[arg(default_value_t = 0)]
        slot: u8,
    },
    /// Configure a slot's spans (`addr:count`, comma-separated); no spans
    /// clears the slot.
    Set {
        slot: u8,
        #[arg(value_delimiter = ',')]
        spans: Vec<String>,
    },
}

impl Cmd {
    /// The servos a bus verb addresses by id; the broadcast verbs address
    /// none.
    fn targets(&self, id: u8) -> Vec<Id> {
        match self {
            Cmd::Baud { ids, .. }
            | Cmd::Syntonize { ids, .. }
            | Cmd::Clear { ids }
            | Cmd::Gread { ids, .. }
            | Cmd::Gwrite { ids, .. } => ids_or_default(ids, id),
            Cmd::Enum { .. } | Cmd::Assign { .. } | Cmd::Commit => Vec::new(),
            _ => vec![Id::new(id)],
        }
    }
}

fn on_off(s: &str) -> Result<bool, String> {
    match s {
        "on" => Ok(true),
        "off" => Ok(false),
        other => Err(format!("expected on|off, got {other:?}")),
    }
}

fn print_rails((v3v3, v5): (bool, bool)) -> Result<()> {
    println!(
        "rails: 3V3 {} / 5V {}",
        if v3v3 { "on" } else { "off" },
        if v5 { "on" } else { "off" },
    );
    Ok(())
}

fn print_info(info: &LinkInfo) {
    const FEATURES: [(u16, &str); 4] = [
        (record::FEATURE_INSTRUMENT, "instrument"),
        (record::FEATURE_RAILS, "rails"),
        (record::FEATURE_ADAPTER_IAP, "adapter-iap"),
        (record::FEATURE_TINYBOOT, "tinyboot"),
    ];
    let mut names: Vec<String> = FEATURES
        .iter()
        .filter(|(bit, _)| info.features & bit != 0)
        .map(|(_, name)| name.to_string())
        .collect();
    let known = FEATURES.iter().fold(0, |m, (bit, _)| m | bit);
    if info.features & !known != 0 {
        names.push(format!("{:#06x}", info.features & !known));
    }
    if names.is_empty() {
        names.push("none".into());
    }
    let mode = match info.mode {
        record::MODE_OSC => "osc".to_string(),
        record::MODE_TINYBOOT => "tinyboot".to_string(),
        other => format!("{other:#04x}"),
    };
    println!("osc-adapter: {} ticks/us", info.ticks_per_us);
    println!("features: {}", names.join(" "));
    println!(
        "limits: request {} B, response {} B, tinyboot payload {} B",
        info.max_request, info.max_response, info.max_tb_payload
    );
    println!(
        "bus: {mode} at {} bps, response deadline {} us",
        info.bps, info.deadline_us
    );
    print_diag(&info.diag);
}

fn print_diag(d: &Diag) {
    const RESETS: [(u8, &str); 6] = [
        (record::RESET_PIN, "PIN"),
        (record::RESET_POR, "POR"),
        (record::RESET_SFT, "SFT"),
        (record::RESET_IWDG, "IWDG"),
        (record::RESET_WWDG, "WWDG"),
        (record::RESET_LPWR, "LPWR"),
    ];
    let mut causes: Vec<&str> = RESETS
        .iter()
        .filter(|(bit, _)| d.reset & bit != 0)
        .map(|(_, name)| *name)
        .collect();
    if causes.is_empty() {
        causes.push("none");
    }
    let phase = match d.phase {
        record::PHASE_NONE => "none".to_string(),
        record::PHASE_BRINGUP => "bringup".to_string(),
        record::PHASE_USB_POLL => "usb-poll".to_string(),
        record::PHASE_PIPE => "pipe".to_string(),
        record::PHASE_ADAPTER_REQ => "adapter-req".to_string(),
        record::PHASE_PUMP => "pump".to_string(),
        record::PHASE_USB_TX => "usb-tx".to_string(),
        record::PHASE_HSE_FAIL => "hse-fail".to_string(),
        other => format!("{other:#04x}"),
    };
    println!("uptime: {}", fmt_uptime(d.uptime_ms));
    println!("resets since power-on: {}", d.resets);
    println!(
        "last reset: {} at phase {phase}; hse failures {}",
        causes.join("+"),
        d.hse_fail
    );
    if d.crash_seq == 0 {
        println!("crash record: none");
    } else {
        println!(
            "crash record: #{} mcause {:#010x} mepc {:#010x} mtval {:#010x}",
            d.crash_seq, d.mcause, d.mepc, d.mtval
        );
    }
}

/// `1h02m13s`, leading zero units dropped (`5s`, `2m05s`).
fn fmt_uptime(ms: u32) -> String {
    let s = ms / 1_000;
    let (h, m, s) = (s / 3_600, s / 60 % 60, s % 60);
    match (h, m) {
        (0, 0) => format!("{s}s"),
        (0, _) => format!("{m}m{s:02}s"),
        _ => format!("{h}h{m:02}m{s:02}s"),
    }
}

fn hex(bytes: &[u8]) -> String {
    bytes
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect::<Vec<_>>()
        .join(" ")
}

fn parse_hex(s: &str) -> Result<Vec<u8>> {
    let s: String = s.chars().filter(|c| !c.is_whitespace()).collect();
    if !s.len().is_multiple_of(2) {
        bail!("hex payload needs an even digit count");
    }
    (0..s.len())
        .step_by(2)
        .map(|i| Ok(u8::from_str_radix(&s[i..i + 2], 16)?))
        .collect()
}

pub(crate) fn parse_u16(s: &str) -> Result<u16> {
    Ok(match s.strip_prefix("0x") {
        Some(h) => u16::from_str_radix(h, 16)?,
        None => s.parse()?,
    })
}

fn parse_rate(s: &str) -> Result<BaudRate> {
    let bps: u32 = s.parse().context("baud is an integer rate or `auto`")?;
    [
        BaudRate::B500000,
        BaudRate::B1000000,
        BaudRate::B2000000,
        BaudRate::B3000000,
    ]
    .into_iter()
    .find(|r| r.as_hz() == bps)
    .ok_or_else(|| anyhow::anyhow!("unsupported baud {bps} (500000/1000000/2000000/3000000)"))
}

/// Parse a UID in discover's print order (most significant byte first).
fn parse_uid(s: &str) -> Result<Uid> {
    let bytes = parse_hex(s)?;
    let mut uid: [u8; UID_LEN] = bytes
        .try_into()
        .map_err(|b: Vec<u8>| anyhow::anyhow!("uid is 16 hex bytes, got {}", b.len()))?;
    uid.reverse();
    Ok(Uid(uid))
}

/// Parse one profile span given as `addr:count` (protocol sec 5.2 bounds).
fn parse_span(s: &str) -> Result<(u16, u8)> {
    let (a, c) = s
        .split_once(':')
        .ok_or_else(|| anyhow::anyhow!("span is `addr:count`"))?;
    let addr = parse_u16(a)?;
    let count: u8 = c.parse()?;
    if addr > 1023 || count == 0 || count > 63 {
        bail!("span {s}: addr caps at 1023, count at 1..=63");
    }
    Ok((addr, count))
}

fn ids_or_default(ids: &[u8], id: u8) -> Vec<Id> {
    if ids.is_empty() {
        vec![Id::new(id)]
    } else {
        ids.iter().map(|&i| Id::new(i)).collect()
    }
}

fn connect() -> Result<Client<NusbPipe>> {
    Ok(Client::connect(NusbPipe::open()?)?)
}

fn connect_bus(cli: &Cli) -> Result<Client<NusbPipe>> {
    bus::connect(&cli.bus, &cli.cmd.targets(cli.id))
}

fn discover(cli: &Cli) -> Result<()> {
    let mut c = connect()?;
    let rates: Vec<BaudRate> = match cli.bus.baud.as_str() {
        "auto" => vec![
            BaudRate::B500000,
            BaudRate::B1000000,
            BaudRate::B2000000,
            BaudRate::B3000000,
        ],
        s => vec![parse_rate(s)?],
    };
    let mut total = 0;
    for (rate, found) in sweep(&mut c, &rates)? {
        if found.is_empty() {
            println!("{:>8}: -", rate.as_hz());
        }
        for f in &found {
            println!(
                "{:>8}: id {:<3} uid {:?}",
                rate.as_hz(),
                f.id.as_byte(),
                f.uid
            );
        }
        total += found.len();
    }
    println!("{total} servo(s)");
    Ok(())
}

/// One discovery per rate, then one throwaway root ENUM and a pause at each
/// rate that found a servo. Leaves the host at the last rate flushed, or at
/// the last rate walked when there is nothing to flush.
fn sweep<P: Pipe>(c: &mut Client<P>, rates: &[BaudRate]) -> Result<Vec<(BaudRate, Vec<Found>)>> {
    let mut out = Vec::with_capacity(rates.len());
    for &rate in rates {
        c.host_baud(rate)?;
        out.push((rate, c.discover()?));
    }
    // Faster-rate frames a slower servo cannot frame ring at it as junk, which
    // the next real frame's break ends (protocol sec 3.4): the first unicast
    // after a sweep answers on time. One throwaway frame and a pause per found
    // rate stay as margin, not correctness: a servo without the break stamp
    // holds that junk past the first unicast's window, and silence alone does
    // not clear it.
    if rates.len() > 1 {
        let mut p = [0u8; 2 + UID_LEN];
        let n = build::mgmt_enum(&mut p, 0, &[0u8; UID_LEN]).expect("root enum fits");
        for (rate, found) in &out {
            if found.is_empty() {
                continue;
            }
            c.host_baud(*rate)?;
            c.exchange(Id::BROADCAST, Inst::instruction(Opcode::Mgmt, 0), &p[..n])?;
            c.pause(SWEEP_FLUSH_PAUSE);
        }
    }
    Ok(out)
}

/// 2.5x the 20 ms bound on that hold at a servo without the break stamp (an
/// adapter window that long answered every first unicast after a sweep), so
/// the throwaway's late reply lands in the pause.
const SWEEP_FLUSH_PAUSE: std::time::Duration = std::time::Duration::from_millis(50);

fn rescue(set_baud: Option<&str>, do_save: bool) -> Result<()> {
    let mut c = connect()?;
    c.rescue()?;
    // Servo-side confirm completes ~100 us after the pulse ends.
    c.pause(std::time::Duration::from_millis(2));
    let found = c.discover()?;
    if found.is_empty() {
        bail!("rescue pulse sent but nothing answers at the rescue baud");
    }
    for f in &found {
        println!("rescued: id {:<3} uid {:?}", f.id.as_byte(), f.uid);
    }
    let ids: Vec<Id> = found.iter().map(|f| f.id).collect();
    if let Some(to) = set_baud {
        migrate(&mut c, &ids, parse_rate(to)?)?;
    } else {
        println!(
            "bus is at {} baud until reboot (volatile)",
            BaudRate::RESCUE.as_hz()
        );
    }
    if do_save {
        for &id in &ids {
            save(&mut c, id)?;
        }
    }
    Ok(())
}

/// Servo-first migration; the reunion roster is the verdict.
fn migrate(c: &mut Client<NusbPipe>, ids: &[Id], rate: BaudRate) -> Result<()> {
    let roster = c.set_baud(ids, rate)?;
    let mut lost = 0;
    for (id, alive) in roster {
        if !alive {
            println!("id {}: NOT answering at {}", id.as_byte(), rate.as_hz());
            lost += 1;
        }
    }
    if lost > 0 {
        bail!("{lost} servo(s) missing after migration (rescue recovers)");
    }
    println!("answering at {} baud (volatile until SAVE)", rate.as_hz());
    Ok(())
}

/// SAVE, never refused on the stored state: what the servo holds becomes
/// what it boots.
fn save(c: &mut Client<NusbPipe>, id: Id) -> Result<()> {
    state::check(c, id)?;
    match c.save(id) {
        Ok(()) => {
            println!("id {}: saved", id.as_byte());
            Ok(())
        }
        Err(osc_client::Error::Servo(ResultCode::Access)) => {
            bail!(
                "id {}: SAVE needs torque disabled (protocol sec 9.4)",
                id.as_byte()
            )
        }
        Err(e) => Err(e.into()),
    }
}

fn enum_probe(c: &mut Client<NusbPipe>, prefix_len: u8, prefix_hex: &str) -> Result<()> {
    let bytes = parse_hex(prefix_hex)?;
    if prefix_len > 128 || bytes.len() != (prefix_len as usize).div_ceil(8) {
        bail!("prefix carries ceil(prefix_len/8) bytes, prefix_len <= 128");
    }
    let mut prefix = [0u8; UID_LEN];
    prefix[..bytes.len()].copy_from_slice(&bytes);
    let mut p = [0u8; 2 + UID_LEN];
    let n = build::mgmt_enum(&mut p, prefix_len, &prefix)
        .ok_or_else(|| anyhow::anyhow!("bad prefix"))?;
    let reply = c.exchange(Id::BROADCAST, Inst::instruction(Opcode::Mgmt, 0), &p[..n])?;
    for s in &reply.statuses {
        println!(
            "status: id {:<3} {:?} payload {}",
            s.id,
            s.result,
            hex(&s.payload)
        );
    }
    println!(
        "evidence: {} status(es), garble {}, trailing {}",
        reply.statuses.len(),
        reply.garble,
        reply.trailing
    );
    let clean = reply.garble == 0 && !reply.trailing;
    match (reply.statuses.len(), clean) {
        (0, true) => println!("verdict: silent (empty subtree)"),
        (1, true) => println!("verdict: one clean match"),
        _ => println!("verdict: collision (descend the prefix tree)"),
    }
    Ok(())
}

fn status(c: &mut Client<NusbPipe>, id: Id) -> Result<()> {
    let i = c.identity(id)?;
    let h = c.health(id)?;
    println!(
        "id {}: model {:#06x}  fw {}  hw {}  cap {:#010x}",
        id.as_byte(),
        i.model,
        i.fw,
        i.hw,
        i.capabilities,
    );
    println!(
        "      fault {:#04x}  unsaved {}  trim {}  crc_fail {}  framing_drop {}",
        h.fault_flags, h.unsaved, h.trim_steps, h.crc_fail_count, h.framing_drop_count,
    );
    let d = state::descriptor(c, id)?;
    state::report(c, id, &d)?;
    match c.gear_class(id, &d) {
        Ok(g) => println!("      gears {}", g.name()),
        Err(osc_client::Error::Descriptor(_)) => {}
        Err(e) => return Err(e.into()),
    }
    println!("{}", health_line(c, id, &d)?);
    Ok(())
}

/// The health block (protocol sec 5.9) in one line. Firmware without it
/// reads 0 there: the block sits in bytes that were reserved.
fn health_line<P: osc_client::pipe::Pipe>(
    c: &mut Client<P>,
    id: Id,
    d: &descriptor::Descriptor,
) -> Result<String> {
    let mut read = |name: &str| -> Result<u16> {
        let f = descriptor::field(d, name)?;
        let b = c.read(id, f.addr, 2)?;
        match b.as_slice() {
            [lo, hi, ..] => Ok(u16::from_le_bytes([*lo, *hi])),
            _ => bail!("{name} read returned {} B, expected 2", b.len()),
        }
    };
    let load = read("tick_load_mean_q15")? as f64 * 100.0 / 32768.0;
    Ok(format!(
        "      load  {load:.1}%  over_period {}  lost {}  rows_dropped {}  stack_free {} B",
        read("tick_over_count")?,
        read("tick_lost_count")?,
        read("tel_drop_count")?,
        read("stack_free_min")?,
    ))
}

fn profile(c: &mut Client<NusbPipe>, id: Id, cmd: &ProfileCmd) -> Result<()> {
    match cmd {
        ProfileCmd::Get { slot } => {
            let words = c.read(
                id,
                profile_slot_addr(*slot),
                PROFILE_SPANS_PER_SLOT as u16 * 2,
            )?;
            let mut total = 0u16;
            for pair in words.as_chunks::<2>().0 {
                let (addr, count) = profile_span_split(u16::from_le_bytes(*pair));
                if count != 0 {
                    println!("slot {slot}: {addr:#06x}:{count}");
                    total += count as u16;
                }
            }
            if total == 0 {
                println!("slot {slot}: empty");
                return Ok(());
            }
            let data = c.read_profile(id, *slot)?;
            println!("data ({total} B): {}", hex(&data));
            Ok(())
        }
        ProfileCmd::Set { slot, spans } => {
            let spans: Vec<(u16, u8)> =
                spans.iter().map(|s| parse_span(s)).collect::<Result<_>>()?;
            if spans.len() > PROFILE_SPANS_PER_SLOT {
                bail!("a slot holds at most {PROFILE_SPANS_PER_SLOT} spans");
            }
            let mut data = Vec::with_capacity(PROFILE_SPANS_PER_SLOT * 2);
            for &(addr, count) in &spans {
                data.extend_from_slice(&profile_span_word(addr, count).to_le_bytes());
            }
            data.resize(PROFILE_SPANS_PER_SLOT * 2, 0);
            c.write(id, profile_slot_addr(*slot), &data)?;
            if spans.is_empty() {
                println!("slot {slot}: cleared");
            } else {
                let total: u16 = spans.iter().map(|&(_, c)| c as u16).sum();
                println!("slot {slot}: {} span(s), {total} B", spans.len());
            }
            Ok(())
        }
    }
}

/// Identity read (protocol sec 5.4 front) plus descriptor selection. Prints
/// any advisory note at the call site so the codec stays print-free.
pub(crate) fn select_descriptor<'a, P: osc_client::pipe::Pipe>(
    c: &mut Client<P>,
    id: Id,
    reg: &'a descriptor::Registry,
) -> Result<&'a descriptor::Descriptor> {
    let b = c.read(id, MODEL_NUMBER, 4)?;
    if b.len() < 4 {
        bail!("identity read returned {} B, expected 4", b.len());
    }
    let model = u16::from_le_bytes([b[0], b[1]]);
    let fw = u16::from_le_bytes([b[2], b[3]]);
    let (d, note) = descriptor::select(reg, model, fw)?;
    if let Some(note) = note {
        println!("{note}");
    }
    Ok(d)
}

fn get(c: &mut Client<NusbPipe>, id: Id, d: &descriptor::Descriptor, name: &str) -> Result<()> {
    let f = descriptor::field(d, name)?;
    let bytes = c.read(id, f.addr, f.width)?;
    println!(
        "{} = {}  (addr {:#06x}, {} B, raw {})",
        f.name,
        descriptor::decode(f, &bytes)?,
        f.addr,
        f.width,
        hex(&bytes),
    );
    Ok(())
}

/// A hand edit: it runs as written and reads unsaved until `osc-bus save`.
fn set(
    c: &mut Client<NusbPipe>,
    id: Id,
    d: &descriptor::Descriptor,
    name: &str,
    value: &str,
    hold: bool,
    noreply: bool,
) -> Result<()> {
    let f = descriptor::field(d, name)?;
    let data = descriptor::encode(f, value)?;
    if hold {
        c.write_hold(id, f.addr, &data)?;
        println!(
            "staged {} = {value} at {:#06x} (HOLD; COMMIT applies)",
            f.name, f.addr
        );
    } else if noreply {
        c.write_noreply(id, f.addr, &data)?;
        println!("sent {} = {value} at {:#06x} (NOREPLY)", f.name, f.addr);
    } else {
        c.write(id, f.addr, &data)?;
        println!("wrote {} = {value} at {:#06x}", f.name, f.addr);
    }
    Ok(())
}

/// The gaps between flashes, irregular on purpose so the flashes in a
/// recording match the log in one way only; none shorter than a flash.
const CLAPPER_GAPS_MS: [u64; 8] = [900, 1700, 800, 2300, 1200, 3100, 1000, 1500];

fn unix_now() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

fn clapper(
    c: &mut Client<NusbPipe>,
    id: Id,
    d: &descriptor::Descriptor,
    flashes: u32,
    ticks: u16,
) -> Result<()> {
    let f = descriptor::field(d, "bench_lamp_ticks")?;
    let data = ticks.to_le_bytes();
    println!("flash,t_before,t_after");
    for k in 0..flashes {
        std::thread::sleep(std::time::Duration::from_millis(
            CLAPPER_GAPS_MS[k as usize % CLAPPER_GAPS_MS.len()],
        ));
        let before = unix_now();
        c.write(id, f.addr, &data)?;
        let after = unix_now();
        println!("{k},{before:.4},{after:.4}");
    }
    Ok(())
}

fn dump(c: &mut Client<NusbPipe>, id: Id, d: &descriptor::Descriptor) -> Result<()> {
    // A status frame carries <= 252 payload bytes; walk the table in chunks
    // and slice each field's bytes out of the flat image.
    const CHUNK: u16 = 252;
    let mut table = vec![0u8; d.table_size as usize];
    let mut addr = 0u16;
    while addr < d.table_size {
        let len = CHUNK.min(d.table_size - addr);
        let bytes = c.read(id, addr, len)?;
        let start = addr as usize;
        table[start..start + bytes.len()].copy_from_slice(&bytes);
        addr += len;
    }
    for f in &d.fields {
        let bytes = &table[f.addr as usize..f.end() as usize];
        let mut value = descriptor::decode(f, bytes)?;
        if let ("gear_class", [b]) = (f.name.as_str(), bytes) {
            value = format!("{value} ({})", GearClass::from_byte(*b).name());
        }
        println!(
            "{:#06x}  {:<28} {:<2}  {value}",
            f.addr,
            f.name,
            f.access.as_str(),
        );
    }
    Ok(())
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    let id = Id::new(cli.id);
    match &cli.cmd {
        Cmd::Info => {
            let c = connect()?;
            print_info(&c.info());
            Ok(())
        }
        Cmd::Rails => print_rails(connect()?.rails()?),
        Cmd::Rail3v3 { on } => print_rails(connect()?.set_rail_3v3(*on)?),
        Cmd::Rail5v { on } => print_rails(connect()?.set_rail_5v(*on)?),
        Cmd::Bootloader => {
            let mut c = connect()?;
            c.enter_bootloader()?;
            println!("adapter resets to the WCH bootloader (4348:55e0); use wlink-iap");
            Ok(())
        }
        Cmd::Flash(a) => boot::flash(a, &cli.bus),
        Cmd::Boot { cmd } => boot::boot(cmd, &cli.bus),
        Cmd::Tb(a) => boot::tb(a),
        Cmd::Discover => discover(&cli),
        Cmd::Rescue { set_baud, save } => rescue(set_baud.as_deref(), *save),
        Cmd::Enum { prefix_len, prefix } => {
            enum_probe(&mut connect_bus(&cli)?, *prefix_len, prefix)
        }
        Cmd::Assign { uid, new_id } => {
            let mut c = connect_bus(&cli)?;
            c.assign(&parse_uid(uid)?, Id::new(*new_id))?;
            println!("id {new_id} (volatile until SAVE)");
            Ok(())
        }
        Cmd::Baud { to, ids } => migrate(
            &mut connect_bus(&cli)?,
            &ids_or_default(ids, cli.id),
            parse_rate(to)?,
        ),
        Cmd::Save => save(&mut connect_bus(&cli)?, id),
        Cmd::Factory => {
            let mut c = connect_bus(&cli)?;
            state::check(&mut c, id)?;
            c.factory(id)?;
            println!(
                "id {}: slots wiped, rebooting to board defaults",
                id.as_byte()
            );
            Ok(())
        }
        Cmd::Recover(args) => state::recover(args, cli.bus.clone(), cli.id),
        Cmd::Reboot { bootloader } => {
            let mut c = connect_bus(&cli)?;
            state::check(&mut c, id)?;
            match bootloader {
                None => {
                    c.reboot(id)?;
                    println!(
                        "id {}: rebooting (back at its configured baud)",
                        id.as_byte()
                    );
                }
                Some(rate) => {
                    let rate = parse_rate(rate)?;
                    c.reboot_bootloader(id, rate)?;
                    println!(
                        "id {}: rebooting into the bootloader at {} baud",
                        id.as_byte(),
                        rate.as_hz()
                    );
                }
            }
            Ok(())
        }
        Cmd::Syntonize {
            trains,
            gap_us,
            gaps,
            ids,
        } => {
            let mut c = connect_bus(&cli)?;
            state::check_each(&mut c, &ids_or_default(ids, cli.id))?;
            let traces = c.cal_verify(&ids_or_default(ids, cli.id), *trains, *gap_us, *gaps)?;
            println!("{trains} train(s) x {gaps} gaps x {gap_us} us");
            for t in traces {
                let steps: Vec<String> = t.trims.iter().map(|v| v.to_string()).collect();
                println!(
                    "id {:<3} trim_steps {} ({})",
                    t.id.as_byte(),
                    steps.join(" -> "),
                    if t.converged() { "converged" } else { "MOVING" },
                );
            }
            Ok(())
        }
        Cmd::Ping => {
            let mut c = connect_bus(&cli)?;
            let p = c.ping(id)?;
            println!(
                "id {}  model {:#06x}  fw {}{}",
                id.as_byte(),
                p.model,
                p.fw,
                if p.alert { "  ALERT" } else { "" },
            );
            if p.alert {
                state::alert(&mut c, id)?;
            } else {
                state::check(&mut c, id)?;
            }
            Ok(())
        }
        Cmd::Status => status(&mut connect_bus(&cli)?, id),
        Cmd::Clear { ids } => {
            let mut c = connect_bus(&cli)?;
            state::check_each(&mut c, &ids_or_default(ids, cli.id))?;
            for &id in &ids_or_default(ids, cli.id) {
                c.clear_counters(id)?;
                println!("id {}: counters cleared", id.as_byte());
            }
            Ok(())
        }
        Cmd::Read { addr, len } => {
            let mut c = connect_bus(&cli)?;
            state::check(&mut c, id)?;
            let addr = parse_u16(addr)?;
            let data = c.read(id, addr, *len)?;
            for (i, chunk) in data.chunks(16).enumerate() {
                println!("{:#06x}  {}", addr as usize + i * 16, hex(chunk));
            }
            Ok(())
        }
        Cmd::Write {
            addr,
            data,
            hold,
            noreply,
        } => {
            let mut c = connect_bus(&cli)?;
            state::check(&mut c, id)?;
            let data = parse_hex(data)?;
            let a = parse_u16(addr)?;
            if *hold {
                c.write_hold(id, a, &data)?;
                println!("staged {} B at {addr} (HOLD; COMMIT applies)", data.len());
            } else if *noreply {
                c.write_noreply(id, a, &data)?;
                println!("sent {} B at {addr} (NOREPLY)", data.len());
            } else {
                c.write(id, a, &data)?;
                println!("wrote {} B at {addr}", data.len());
            }
            Ok(())
        }
        Cmd::Gread { addr, count, ids } => {
            let mut c = connect_bus(&cli)?;
            let ids = ids_or_default(ids, cli.id);
            state::check_each(&mut c, &ids)?;
            let chain = c.gread(&ids, parse_u16(addr)?, *count)?;
            for s in &chain.statuses {
                println!(
                    "slot {} id {:<3} {:?}{}  {}",
                    s.slot,
                    s.id,
                    s.result,
                    if s.alert { " ALERT" } else { "" },
                    hex(&s.payload),
                );
            }
            for s in chain.statuses.iter().filter(|s| s.alert) {
                state::alert(&mut c, Id::new(s.id))?;
            }
            match chain.timeout_slot {
                Some(slot) => bail!("chain timed out at slot {slot}"),
                None => Ok(()),
            }
        }
        Cmd::Gwrite {
            addr,
            data,
            ids,
            hold,
        } => {
            let mut c = connect_bus(&cli)?;
            let ids = ids_or_default(ids, cli.id);
            state::check_each(&mut c, &ids)?;
            let data = parse_hex(data)?;
            let pairs: Vec<(Id, &[u8])> = ids.iter().map(|&id| (id, data.as_slice())).collect();
            let a = parse_u16(addr)?;
            if *hold {
                c.gwrite_hold(a, data.len() as u8, &pairs)?;
                println!(
                    "staged {} B x {} target(s) at {addr} (HOLD; COMMIT applies)",
                    data.len(),
                    pairs.len(),
                );
            } else {
                c.gwrite(a, data.len() as u8, &pairs)?;
                println!(
                    "sent {} B x {} target(s) at {addr}",
                    data.len(),
                    pairs.len()
                );
            }
            Ok(())
        }
        Cmd::Commit => {
            connect_bus(&cli)?.commit()?;
            println!("committed");
            Ok(())
        }
        Cmd::Profile { cmd } => {
            let mut c = connect_bus(&cli)?;
            state::check(&mut c, id)?;
            profile(&mut c, id, cmd)
        }
        Cmd::Get { field } => {
            let mut c = connect_bus(&cli)?;
            let d = state::descriptor(&mut c, id)?;
            state::warn(&mut c, id, &d)?;
            get(&mut c, id, &d, field)
        }
        Cmd::Set {
            field,
            value,
            hold,
            noreply,
        } => {
            let mut c = connect_bus(&cli)?;
            let d = state::descriptor(&mut c, id)?;
            state::warn(&mut c, id, &d)?;
            set(&mut c, id, &d, field, value, *hold, *noreply)
        }
        Cmd::Dump => {
            let mut c = connect_bus(&cli)?;
            let d = state::descriptor(&mut c, id)?;
            state::warn(&mut c, id, &d)?;
            dump(&mut c, id, &d)
        }
        Cmd::Clapper { flashes, ticks } => {
            let mut c = connect_bus(&cli)?;
            let d = state::descriptor(&mut c, id)?;
            state::warn(&mut c, id, &d)?;
            clapper(&mut c, id, &d, *flashes, *ticks)
        }
    }
}

#[cfg(test)]
mod tests {
    use osc_client::blocking::Client;
    use osc_client::fake::FakePipe;
    use osc_client::{BaudRate, Id, MgmtOp};
    use osc_protocol::table::BAUD_RATE_IDX;

    use super::{fmt_uptime, health_line, sweep};

    /// After the walks, each rate that found a servo gets one root ENUM
    /// (answered by the servo at that rate) and then 50 ms of quiet before
    /// the next frame; a single-rate discover sends no flush.
    #[test]
    fn a_sweep_flushes_each_found_rate_with_an_enum_then_a_pause() {
        const ALL: [BaudRate; 4] = [
            BaudRate::B500000,
            BaudRate::B1000000,
            BaudRate::B2000000,
            BaudRate::B3000000,
        ];
        let mut c = Client::connect(FakePipe::new(BaudRate::B1000000, &[1, 2])).unwrap();
        c.write(Id::new(2), BAUD_RATE_IDX, &[BaudRate::B3000000.as_idx()])
            .unwrap();
        c.pipe_mut().take_frames();

        let found: Vec<(u32, Vec<u8>)> = sweep(&mut c, &ALL)
            .unwrap()
            .iter()
            .map(|(r, f)| (r.as_hz(), f.iter().map(|f| f.id.as_byte()).collect()))
            .collect();
        assert_eq!(
            found,
            [
                (500_000, vec![]),
                (1_000_000, vec![1]),
                (2_000_000, vec![]),
                (3_000_000, vec![2])
            ]
        );
        let end_us = c.pipe_mut().sim_mut().now_us();
        let frames = c.pipe_mut().take_frames();
        let us = |ticks: u64| ticks / 48; // sim ticks
        // Ring image: break 0x00, ID, LEN, INST, then MGMT op and prefix_len.
        let root_enum =
            |b: &[u8]| b[1] == Id::BROADCAST.as_byte() && b[4] == MgmtOp::Enum as u8 && b[5] == 0;
        let host: Vec<usize> = (0..frames.len())
            .filter(|&k| frames[k].bytes[1] == Id::BROADCAST.as_byte())
            .collect();
        let flush = &host[host.len() - 2..];
        let gap = |a: u64, b: u64| us(b).saturating_sub(us(a));
        for (n, &k) in flush.iter().enumerate() {
            assert!(root_enum(&frames[k].bytes), "flush {n} is a root ENUM");
            let reply = &frames[k + 1];
            assert_eq!(reply.bytes[1], [1, 2][n], "the servo at that rate answers");
            let quiet = frames
                .get(k + 2)
                .map_or(end_us.saturating_sub(us(reply.end)), |f| {
                    gap(reply.end, f.at)
                });
            assert!(
                quiet >= 50_000,
                "flush {n}: 50 ms of quiet after it, got {quiet} us"
            );
        }
        let longest =
            |spans: Vec<(u64, u64)>| spans.windows(2).map(|w| gap(w[0].1, w[1].0)).max().unwrap();
        let walks = frames[..flush[0]].iter().map(|f| (f.at, f.end)).collect();
        assert!(longest(walks) < 50_000, "no flush pause inside the walks");

        c.pipe_mut().take_frames();
        sweep(&mut c, &[BaudRate::B3000000]).unwrap();
        let single = c
            .pipe_mut()
            .take_frames()
            .iter()
            .map(|f| (f.at, f.end))
            .collect();
        assert!(
            longest(single) < 50_000,
            "a single-rate discover sends no flush"
        );
    }

    #[test]
    fn uptime_drops_leading_zero_units() {
        assert_eq!(fmt_uptime(999), "0s");
        assert_eq!(fmt_uptime(5_400), "5s");
        assert_eq!(fmt_uptime(125_000), "2m05s");
        assert_eq!(fmt_uptime(3_733_000), "1h02m13s");
        assert_eq!(fmt_uptime(u32::MAX), "1193h02m47s");
    }

    #[test]
    fn status_prints_the_health_block() {
        let mut pipe = FakePipe::new(BaudRate::B1000000, &[1]);
        pipe.seed_calibrated(0);
        let (mut c, id) = (Client::connect(pipe).unwrap(), Id::new(1));
        let d = crate::state::descriptor(&mut c, id).unwrap();
        assert_eq!(
            health_line(&mut c, id, &d).unwrap(),
            "      load  0.0%  over_period 0  lost 0  rows_dropped 0  stack_free 0 B",
            "a fresh table reads zeros"
        );
        c.pipe_mut().sim_mut().servo_table_mut(0, |t| {
            let h = &mut t.telemetry_ext.health;
            h.tick_load_mean_q15 = 11928;
            h.tick_over_count = 12;
            h.tick_lost_count = 3;
            h.tel_drop_count = 27;
            h.stack_free_min = 1516;
        });
        assert_eq!(
            health_line(&mut c, id, &d).unwrap(),
            "      load  36.4%  over_period 12  lost 3  rows_dropped 27  stack_free 1516 B"
        );
    }
}
