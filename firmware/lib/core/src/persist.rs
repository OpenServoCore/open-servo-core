//! Config persistence (osc-native sec 9.4/sec 9.5): the saved-image codec, the
//! boot-time A/B pick + overlay, and the [`ConfigStore`] port the chip's
//! flash provider (or the sim's RAM fake) implements.
//!
//! One image fits a single 256 B fast-erase page:
//!
//!   [0]    magic
//!   [1]    layout version
//!   [2..4] seq u16 LE -- A/B alternation picks the wrapping-newest
//!   [4..6] body len u16 LE (= config + profile)
//!   [6..8] CRC-16/ARC u16 LE over bytes 0..6 ++ 8..IMAGE_LEN
//!   [8..]  config region (112 B) ++ profile region (64 B), raw table bytes
//!
//! The CRC sits in the header (not the tail) so every segment is a whole
//! number of words -- the flash provider streams header/config/profile
//! straight into the page buffer with no byte packing and no staging copy.
//!
//! The CALIB region persists as its own image (same header layout, magic
//! `b'K'`, own version and A/B seq) together with its tables: body = the
//! raw 256 B region ++ the position table's 256 host-written points i16 LE
//! (`pos_lut` module; the fixed last point is not stored), so the 776 B
//! image spans four pages per slot. One image, one CRC: calibration and
//! the tables it validates are written and loaded as one unit, so a save
//! never tears between them. Separate from the config image so that
//! identification rewrites calib without touching config, and a config
//! layout bump does not orphan a stored calibration.
//!
//! SAVE stores what the kernel applies: the array while LIVE, the identity
//! otherwise. Boot loads the points beside the calibration and validates
//! them against the stops it just overlaid: a table that fails, or is all
//! zero, is the identity. An image that does not load leaves the identity
//! too, under `CALIB_DEFAULTS`; a table lost that way is the host's check
//! against its set to name.

use control_table::{RegisterFile, RegisterMap};
use osc_protocol::crc::{osc_crc, osc_crc_continue};

use crate::data_state::ImageState;
use crate::pos_lut::{self, INTERVALS, state};
use crate::regions::{
    CALIB_BASE_ADDR, CALIB_REGION_SIZE, CONFIG_BASE_ADDR, CONFIG_REGION_SIZE, PROFILE_BASE_ADDR,
    PROFILE_REGION_SIZE,
};
use crate::{ControlTable, ControlTableCell, RegionStorage, Shared};

pub const CONFIG_LEN: usize = CONFIG_REGION_SIZE as usize;
pub const PROFILE_LEN: usize = PROFILE_REGION_SIZE as usize;
pub const CALIB_LEN: usize = CALIB_REGION_SIZE as usize;
pub const LUT_LEN: usize = 2 * INTERVALS;
pub const HEADER_LEN: usize = 8;
pub const IMAGE_LEN: usize = HEADER_LEN + CONFIG_LEN + PROFILE_LEN;
pub const CALIB_IMAGE_LEN: usize = HEADER_LEN + CALIB_LEN + LUT_LEN;

pub const IMAGE_MAGIC: u8 = b'C';
/// Bump on any CONFIG/PROFILE layout or unit change; a mismatched image boots
/// `ImageState::Defaults` (board defaults stand) rather than migrating.
pub const IMAGE_VERSION: u8 = 13;

pub const CALIB_IMAGE_MAGIC: u8 = b'K';
/// Bump on any CALIB layout or table grid change; independent of
/// [`IMAGE_VERSION`].
pub const CALIB_IMAGE_VERSION: u8 = 9;

/// Store failure (erase/program/verify); dispatch answers `hardware` (sec 5.3).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct StoreError;

/// sec 9.4 persistence port. Both methods are cold and blocking: on flash,
/// `save` stalls the caller for the erase + program time (ms-scale) -- the
/// torque gate in dispatch is what makes that stall safe.
pub trait ConfigStore: Sync {
    /// Persist the two images (config+profile, calib+tables) in that
    /// order, each into its own A/B slot pair.
    fn save(
        &self,
        config: &[u8; CONFIG_LEN],
        profile: &[u8; PROFILE_LEN],
        calib: &[u8; CALIB_LEN],
        lut: &[i16; INTERVALS],
    ) -> Result<(), StoreError>;
    /// FACTORY (sec 9.5): invalidate every slot -- the erased store IS the
    /// factory state; the follow-up reboot re-seeds board defaults.
    fn wipe(&self) -> Result<(), StoreError>;
}

/// A/B slot names; the store impl maps them to its two pages.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Slot {
    A,
    B,
}

impl Slot {
    pub fn other(self) -> Slot {
        match self {
            Slot::A => Slot::B,
            Slot::B => Slot::A,
        }
    }
}

/// Boot-time store state handed to the [`ConfigStore`] impl: the slot the
/// next SAVE programs (the older or invalid one) and the seq it carries.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct BootPick {
    pub next_slot: Slot,
    pub next_seq: u16,
    /// `Loaded` = a valid image was overlaid; `Defaults` leaves the board
    /// defaults standing (`data_state`).
    pub state: ImageState,
}

impl BootPick {
    const DEFAULTS: Self = Self {
        next_slot: Slot::A,
        next_seq: 1,
        state: ImageState::Defaults,
    };
}

/// Wrapping-newest of two validated slot images: the winner overlays, the
/// loser's slot takes the next SAVE.
fn pick_newest<T>(a: Option<T>, b: Option<T>, seq: impl Fn(&T) -> u16) -> (Option<T>, Slot) {
    match (a, b) {
        (Some(a), Some(b)) => {
            if (seq(&a).wrapping_sub(seq(&b)) as i16) > 0 {
                (Some(a), Slot::B)
            } else {
                (Some(b), Slot::A)
            }
        }
        (Some(a), None) => (Some(a), Slot::B),
        (None, b) => (b, Slot::A),
    }
}

/// Build the 8-byte header for an image whose body is `config ++ profile`.
pub fn header(
    seq: u16,
    config: &[u8; CONFIG_LEN],
    profile: &[u8; PROFILE_LEN],
) -> [u8; HEADER_LEN] {
    let body_len = (CONFIG_LEN + PROFILE_LEN) as u16;
    let mut h = [0u8; HEADER_LEN];
    h[0] = IMAGE_MAGIC;
    h[1] = IMAGE_VERSION;
    h[2..4].copy_from_slice(&seq.to_le_bytes());
    h[4..6].copy_from_slice(&body_len.to_le_bytes());
    let crc = osc_crc_continue(osc_crc_continue(osc_crc(&h[..6]), config), profile);
    h[6..8].copy_from_slice(&crc.to_le_bytes());
    h
}

/// Assemble a whole image in RAM -- for hosts, fakes, and tests; the chip
/// provider streams the three segments instead (no staging buffer).
pub fn assemble(
    out: &mut [u8; IMAGE_LEN],
    seq: u16,
    config: &[u8; CONFIG_LEN],
    profile: &[u8; PROFILE_LEN],
) {
    out[..HEADER_LEN].copy_from_slice(&header(seq, config, profile));
    out[HEADER_LEN..HEADER_LEN + CONFIG_LEN].copy_from_slice(config);
    out[HEADER_LEN + CONFIG_LEN..].copy_from_slice(profile);
}

/// A validated stored image; region refs borrow the slot bytes in place.
pub struct Image<'a> {
    pub seq: u16,
    pub config: &'a [u8; CONFIG_LEN],
    pub profile: &'a [u8; PROFILE_LEN],
}

impl<'a> Image<'a> {
    /// Validate a slot (extra bytes past `IMAGE_LEN` -- the rest of the page --
    /// are ignored). Magic, version, len, and CRC gate integrity; the
    /// allowed-rules pass gates safety: overlay writes raw bytes into
    /// enum/bool-typed table fields, and an out-of-range discriminant there
    /// is UB, so a CRC-valid image must still never carry one.
    pub fn parse(slot: &'a [u8]) -> Option<Image<'a>> {
        let bytes = slot.get(..IMAGE_LEN)?;
        if bytes[0] != IMAGE_MAGIC || bytes[1] != IMAGE_VERSION {
            return None;
        }
        let seq = u16::from_le_bytes([bytes[2], bytes[3]]);
        if u16::from_le_bytes([bytes[4], bytes[5]]) != (CONFIG_LEN + PROFILE_LEN) as u16 {
            return None;
        }
        let crc = u16::from_le_bytes([bytes[6], bytes[7]]);
        if osc_crc_continue(osc_crc(&bytes[..6]), &bytes[HEADER_LEN..]) != crc {
            return None;
        }
        let img = Image {
            seq,
            config: bytes[HEADER_LEN..HEADER_LEN + CONFIG_LEN].try_into().ok()?,
            profile: bytes[HEADER_LEN + CONFIG_LEN..].try_into().ok()?,
        };
        img.fields_allowed().then_some(img)
    }

    /// Every enum/bool rule whose field lies in a persisted region must hold
    /// an allowed byte. Driven by the table's generated rule data, so new
    /// enum fields are covered without touching this code.
    fn fields_allowed(&self) -> bool {
        <ControlTableCell as RegisterMap>::ALLOWED_RULES
            .iter()
            .all(|r| match self.persisted_byte(r.addr) {
                Some(b) => r.allowed.contains(&b),
                None => true,
            })
    }

    fn persisted_byte(&self, addr: u16) -> Option<u8> {
        if (CONFIG_BASE_ADDR..CONFIG_BASE_ADDR + CONFIG_REGION_SIZE).contains(&addr) {
            Some(self.config[(addr - CONFIG_BASE_ADDR) as usize])
        } else if (PROFILE_BASE_ADDR..PROFILE_BASE_ADDR + PROFILE_REGION_SIZE).contains(&addr) {
            Some(self.profile[(addr - PROFILE_BASE_ADDR) as usize])
        } else {
            None
        }
    }
}

/// Build the 8-byte header for a calib image (body = the raw CALIB region
/// ++ the position table points i16 LE).
pub fn calib_header(
    seq: u16,
    calib: &[u8; CALIB_LEN],
    lut_points: &[i16; INTERVALS],
) -> [u8; HEADER_LEN] {
    let mut h = [0u8; HEADER_LEN];
    h[0] = CALIB_IMAGE_MAGIC;
    h[1] = CALIB_IMAGE_VERSION;
    h[2..4].copy_from_slice(&seq.to_le_bytes());
    h[4..6].copy_from_slice(&((CALIB_LEN + LUT_LEN) as u16).to_le_bytes());
    let mut crc = osc_crc_continue(osc_crc(&h[..6]), calib);
    for c in lut_points {
        crc = osc_crc_continue(crc, &c.to_le_bytes());
    }
    h[6..8].copy_from_slice(&crc.to_le_bytes());
    h
}

/// Assemble a whole calib image in RAM - hosts, fakes, and tests; the chip
/// provider streams header + region + array across its four pages instead.
pub fn calib_assemble(
    out: &mut [u8; CALIB_IMAGE_LEN],
    seq: u16,
    calib: &[u8; CALIB_LEN],
    lut_points: &[i16; INTERVALS],
) {
    out[..HEADER_LEN].copy_from_slice(&calib_header(seq, calib, lut_points));
    out[HEADER_LEN..HEADER_LEN + CALIB_LEN].copy_from_slice(calib);
    for (d, c) in out[HEADER_LEN + CALIB_LEN..]
        .as_chunks_mut::<2>()
        .0
        .iter_mut()
        .zip(lut_points)
    {
        *d = c.to_le_bytes();
    }
}

/// A validated stored calib image; the region and point refs borrow the
/// slot bytes.
pub struct CalibImage<'a> {
    pub seq: u16,
    pub calib: &'a [u8; CALIB_LEN],
    pub lut_points: &'a [u8; LUT_LEN],
}

impl<'a> CalibImage<'a> {
    /// Validate a slot (extra bytes past `CALIB_IMAGE_LEN` - the rest of the
    /// fourth page - are ignored). Same gates as [`Image::parse`]; the
    /// allowed-rules pass covers CALIB enum/bool fields if any are ever
    /// added (today the region carries none, so it is vacuously true). The
    /// physics gate on the points (`pos_lut::validate`) runs at load,
    /// against the stops this same image carries.
    pub fn parse(slot: &'a [u8]) -> Option<CalibImage<'a>> {
        let bytes = slot.get(..CALIB_IMAGE_LEN)?;
        if bytes[0] != CALIB_IMAGE_MAGIC || bytes[1] != CALIB_IMAGE_VERSION {
            return None;
        }
        let seq = u16::from_le_bytes([bytes[2], bytes[3]]);
        if u16::from_le_bytes([bytes[4], bytes[5]]) != (CALIB_LEN + LUT_LEN) as u16 {
            return None;
        }
        let crc = u16::from_le_bytes([bytes[6], bytes[7]]);
        if osc_crc_continue(osc_crc(&bytes[..6]), &bytes[HEADER_LEN..]) != crc {
            return None;
        }
        let img = CalibImage {
            seq,
            calib: bytes[HEADER_LEN..HEADER_LEN + CALIB_LEN].try_into().ok()?,
            lut_points: bytes[HEADER_LEN + CALIB_LEN..].try_into().ok()?,
        };
        img.fields_allowed().then_some(img)
    }

    fn fields_allowed(&self) -> bool {
        <ControlTableCell as RegisterMap>::ALLOWED_RULES
            .iter()
            .all(|r| match self.persisted_byte(r.addr) {
                Some(b) => r.allowed.contains(&b),
                None => true,
            })
    }

    fn persisted_byte(&self, addr: u16) -> Option<u8> {
        (CALIB_BASE_ADDR..CALIB_BASE_ADDR + CALIB_REGION_SIZE)
            .contains(&addr)
            .then(|| self.calib[(addr - CALIB_BASE_ADDR) as usize])
    }
}

/// CONFIG ++ CALIB, adjacent: bit `i % 32` of word `i / 32` set = a field
/// covers address `CONFIG_BASE_ADDR + i`.
const SEALED_LEN: usize = (CONFIG_REGION_SIZE + CALIB_REGION_SIZE) as usize;
const FIELD_WORDS: [u32; SEALED_LEN.div_ceil(32)] = {
    assert!(CALIB_BASE_ADDR == CONFIG_BASE_ADDR + CONFIG_REGION_SIZE);
    let base = CONFIG_BASE_ADDR as usize;
    let mut w = [0u32; SEALED_LEN.div_ceil(32)];
    let f = &ControlTable::FIELDS;
    let mut n = 0;
    while n < f.len() {
        let mut a = f[n].addr as usize;
        while a < f[n].addr as usize + f[n].width as usize {
            if a >= base && a < base + SEALED_LEN {
                w[(a - base) / 32] |= 1 << ((a - base) % 32);
            }
            a += 1;
        }
        n += 1;
    }
    w
};

impl ControlTableCell {
    /// SAVE: every CONFIG and CALIB byte no field covers (skip, padding)
    /// to zero, so no earlier image's leftovers are sealed again. Nothing
    /// else writes or reads those bytes.
    #[inline(never)]
    pub fn zero_reserved_persistent(&self) {
        // SAFETY: CONFIG_BASE_ADDR is inside the flat map (RegisterMap
        // contract).
        let base = unsafe { RegisterMap::base(self).add(CONFIG_BASE_ADDR as usize) };
        // black_box keeps the bit loop a loop: folded, it unrolls to one
        // store per reserved byte (+0.6 KB of flash)
        let words = core::hint::black_box(&FIELD_WORDS);
        for i in 0..SEALED_LEN {
            if words[i / 32] & (1 << (i % 32)) == 0 {
                // SAFETY: i < SEALED_LEN, so the byte lies in CONFIG or
                // CALIB, inside the flat map; no field aliases it.
                unsafe { base.add(i).write(0) };
            }
        }
    }

    /// Overlay a validated image onto the live table -- raw byte copy,
    /// deliberately bypassing ro masks and field rules (`Image::parse`
    /// already gated the UB-critical bytes; everything else was rule-valid
    /// when saved). The image holds no identity byte: IDENTITY lies outside
    /// the saved regions, so model and firmware always reflect the flashed
    /// firmware. Bringup-only, pre-IRQ; sole writer (the
    /// `seed_config_defaults` contract).
    pub fn overlay_persistent(&self, config: &[u8; CONFIG_LEN], profile: &[u8; PROFILE_LEN]) {
        self.store_split(CONFIG_BASE_ADDR, config, &[]);
        self.store_split(PROFILE_BASE_ADDR, profile, &[]);
    }

    /// Overlay a validated calib image -- whole region, nothing skipped: every
    /// field is data. RO board facts (`seed_calib_sense`, `seed_calib_board`) must be
    /// re-seeded by install AFTER this overlay so board data always wins over
    /// a stale image. Bringup-only, pre-IRQ; sole writer.
    pub fn overlay_persistent_calib(&self, calib: &[u8; CALIB_LEN]) {
        self.store_split(CALIB_BASE_ADDR, calib, &[]);
    }
}

/// Boot-time load: parse both slots, overlay the wrapping-newest valid image
/// (board defaults, already seeded, stand when neither validates), and hand
/// back the store state for the impl. Bringup-only, pre-IRQ.
pub fn boot_overlay(table: &ControlTableCell, slot_a: &[u8], slot_b: &[u8]) -> BootPick {
    let (img, next_slot) = pick_newest(Image::parse(slot_a), Image::parse(slot_b), |i| i.seq);
    match img {
        Some(img) => {
            table.overlay_persistent(img.config, img.profile);
            BootPick {
                next_slot,
                next_seq: img.seq.wrapping_add(1),
                state: ImageState::Loaded,
            }
        }
        None => BootPick::DEFAULTS,
    }
}

/// Boot-time calib load: same A/B rule as [`boot_overlay`], own slots and
/// seq. The image's points land in the array beside its calibration and go
/// LIVE only if they validate against the stops just overlaid and correct
/// something, the rule a COMMIT lands by (`pos_lut::verdict`: the all-zero
/// image SAVE persists for the identity reads IDENTITY); otherwise the
/// array returns to the identity. Bringup-only, pre-IRQ; caller re-seeds
/// RO board facts after.
pub fn boot_overlay_calib(shared: &Shared, slot_a: &[u8], slot_b: &[u8]) -> BootPick {
    let (img, next_slot) = pick_newest(CalibImage::parse(slot_a), CalibImage::parse(slot_b), |i| {
        i.seq
    });
    match img {
        Some(img) => {
            shared.table.overlay_persistent_calib(img.calib);
            let (raw_min, raw_max) = shared
                .table
                .with(|t| (t.calib.pot.raw_min, t.calib.pot.raw_max));
            let live = shared.with_pos_lut_mut(|k| {
                let points = img.lut_points.as_chunks::<2>().0;
                pos_lut::store_points(k, points.iter().map(|&b| i16::from_le_bytes(b)));
                let live = pos_lut::verdict(k, raw_min, raw_max) == state::LIVE;
                if !live {
                    pos_lut::store_points(k, core::iter::repeat(0));
                }
                live
            });
            shared.table.with_mut(|t| {
                t.control.pos_lut.pos_lut_state = if live { state::LIVE } else { state::IDENTITY }
            });
            BootPick {
                next_slot,
                next_seq: img.seq.wrapping_add(1),
                state: ImageState::Loaded,
            }
        }
        None => BootPick::DEFAULTS,
    }
}

/// A fresh servo booted on the CALIB image a SAVE of `shared` stores, its
/// calibration and the points in its array. CONFIG is not carried.
#[cfg(test)]
pub(crate) fn rebooted(shared: &Shared) -> Shared {
    let calib: &[u8; CALIB_LEN] =
        RegisterFile::read(&shared.table, CALIB_BASE_ADDR, CALIB_REGION_SIZE)
            .unwrap()
            .try_into()
            .unwrap();
    let mut img = [0u8; CALIB_IMAGE_LEN];
    shared.with_pos_lut(|k| calib_assemble(&mut img, 1, calib, k.first_chunk().unwrap()));
    let booted = Shared::new();
    let pick = boot_overlay_calib(&booted, &img, &[0xFF; CALIB_IMAGE_LEN]);
    assert_eq!(pick.state, ImageState::Loaded);
    booted.publish_data_state(ImageState::Loaded, ImageState::Loaded);
    booted
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::regions::config::TEST_PROTECTION;
    use crate::regions::config::addr;
    use crate::{ConfigDefaults, ProtectionSeed, RegionStorage};

    /// A plausible table snapshot: pattern data in rule-free fields, valid
    /// (zero) bytes in every enum/bool field.
    fn body() -> ([u8; CONFIG_LEN], [u8; PROFILE_LEN]) {
        let mut config = [0u8; CONFIG_LEN];
        config[c(addr::common::ID)] = 7;
        config[c(addr::common::RESPONSE_DEADLINE_US)] = 99;
        let mut profile = [0u8; PROFILE_LEN];
        profile[0] = 0xAA;
        profile[PROFILE_LEN - 1] = 0x55;
        (config, profile)
    }

    /// The index of table address `addr` in a CONFIG image's body.
    fn c(addr: u16) -> usize {
        (addr - CONFIG_BASE_ADDR) as usize
    }

    fn image_of(seq: u16) -> [u8; IMAGE_LEN] {
        let (config, profile) = body();
        let mut img = [0u8; IMAGE_LEN];
        assemble(&mut img, seq, &config, &profile);
        img
    }

    #[test]
    fn image_round_trips() {
        let (config, profile) = body();
        let img = image_of(9);
        let parsed = Image::parse(&img).expect("valid image");
        assert_eq!(parsed.seq, 9);
        assert_eq!(parsed.config, &config);
        assert_eq!(parsed.profile, &profile);
    }

    #[test]
    fn parse_rejects_each_gate() {
        let img = image_of(1);
        assert!(Image::parse(&img[..IMAGE_LEN - 1]).is_none(), "short slot");
        for (i, name) in [(0, "magic"), (1, "version"), (4, "len"), (6, "crc")] {
            let mut bad = img;
            bad[i] ^= 0x01;
            assert!(Image::parse(&bad).is_none(), "{name} must gate");
        }
        // Erased flash (all 0xFF) is the common invalid slot.
        assert!(Image::parse(&[0xFF; IMAGE_LEN]).is_none());
        // Extra bytes past IMAGE_LEN (the rest of the page) are ignored.
        let mut page = [0xFF; 256];
        page[..IMAGE_LEN].copy_from_slice(&img);
        assert!(Image::parse(&page).is_some());
    }

    #[test]
    fn parse_rejects_disallowed_enum_byte() {
        // A CRC-valid image planting an out-of-range discriminant must not
        // parse -- overlay would construct an invalid enum (UB).
        let (mut config, profile) = body();
        config[c(addr::limits::STALL_RESPONSE)] = 2;
        let mut img = [0u8; IMAGE_LEN];
        assemble(&mut img, 1, &config, &profile);
        assert!(Image::parse(&img).is_none());
    }

    fn seed(table: &ControlTableCell) {
        table.seed_config_defaults(
            &ConfigDefaults {
                id: 1,
                ..Default::default()
            },
            &ProtectionSeed::from_chain(&TEST_PROTECTION, 33, 15_000, 3300, 20_000, 10_000),
        );
    }

    fn seeded_table() -> ControlTableCell {
        let table = ControlTableCell::new();
        seed(&table);
        table
    }

    fn seeded_servo() -> Shared {
        let sh = Shared::new();
        seed(&sh.table);
        sh
    }

    #[test]
    fn boot_overlay_picks_the_newest_and_programs_the_other() {
        let table = seeded_table();
        let newer = {
            let (mut config, profile) = body();
            config[c(addr::common::ID)] = 8;
            let mut img = [0u8; IMAGE_LEN];
            assemble(&mut img, 6, &config, &profile);
            img
        };
        let pick = boot_overlay(&table, &image_of(5), &newer);
        assert_eq!(
            pick,
            BootPick {
                next_slot: Slot::A,
                next_seq: 7,
                state: ImageState::Loaded
            }
        );
        assert_eq!(table.with(|t| t.config.common.id), 8);
        assert_eq!(table.with(|t| t.profile.slots.profile_words[0]), 0x00AA);
    }

    #[test]
    fn boot_overlay_seq_compare_wraps() {
        let table = seeded_table();
        let pick = boot_overlay(&table, &image_of(0xFFFF), &image_of(0));
        // 0 is wrapping-newer than 0xFFFF: slot B wins, A is next.
        assert_eq!(pick.next_slot, Slot::A);
        assert_eq!(pick.next_seq, 1);
    }

    #[test]
    fn boot_overlay_single_valid_slot_wins_either_side() {
        for (a, b, next) in [
            (&image_of(3)[..], &[0xFF; IMAGE_LEN][..], Slot::B),
            (&[0xFF; IMAGE_LEN][..], &image_of(3)[..], Slot::A),
        ] {
            let table = seeded_table();
            let pick = boot_overlay(&table, a, b);
            assert_eq!(
                (pick.next_slot, pick.next_seq, pick.state),
                (next, 4, ImageState::Loaded)
            );
            assert_eq!(table.with(|t| t.config.common.id), 7);
        }
    }

    #[test]
    fn boot_overlay_without_valid_image_keeps_defaults() {
        let table = seeded_table();
        let pick = boot_overlay(&table, &[0xFF; IMAGE_LEN], &[0u8; IMAGE_LEN]);
        assert_eq!(
            pick,
            BootPick {
                next_slot: Slot::A,
                next_seq: 1,
                state: ImageState::Defaults
            }
        );
        assert_eq!(table.with(|t| t.config.common.id), 1);
    }

    /// CONFIG, CALIB and PROFILE are adjacent in that order: what a SAVE
    /// keeps is one run of the table, and everything in front of it is
    /// live.
    #[test]
    fn the_saved_regions_are_one_run() {
        use crate::regions::{SAVED_END, SAVED_START};
        assert_eq!(CALIB_BASE_ADDR, CONFIG_BASE_ADDR + CONFIG_REGION_SIZE);
        assert_eq!(PROFILE_BASE_ADDR, CALIB_BASE_ADDR + CALIB_REGION_SIZE);
        assert_eq!((SAVED_START, SAVED_END), (0x150, 0x300));
        assert_eq!(
            (SAVED_END - SAVED_START) as usize,
            CONFIG_LEN + CALIB_LEN + PROFILE_LEN
        );
        let f = &ControlTable::FIELDS;
        let first = f.iter().position(|d| d.addr >= SAVED_START).unwrap();
        assert_eq!(f[first].name, "id");
        let last = f.iter().rposition(|d| d.addr < SAVED_END).unwrap();
        assert_eq!(f[last].name, "profile_words");
    }

    /// The CONFIG image is the bus settings, the settings and the read
    /// profiles, 184 B: no identity byte is stored, so the overlay has
    /// nothing to skip and the flashed firmware's identity always stands.
    #[test]
    fn a_config_image_holds_no_identity_byte() {
        use crate::regions::{IDENTITY_BASE_ADDR, IDENTITY_REGION_SIZE};
        assert_eq!((CONFIG_LEN, PROFILE_LEN, IMAGE_LEN), (112, 64, 184));
        const { assert!(IDENTITY_BASE_ADDR + IDENTITY_REGION_SIZE <= CONFIG_BASE_ADDR) };
        let table = seeded_table();
        table.seed_identity(0x0101, 3);
        let (mut config, profile) = body();
        config.fill(0xEE);
        config[c(addr::limits::STALL_RESPONSE)] = 0;
        config[c(addr::limits::DRIVE_POLARITY)] = 1;
        config[c(addr::limits::OPENLOOP_ZERO_BRAKE)] = 0;
        let mut img = [0u8; IMAGE_LEN];
        assemble(&mut img, 1, &config, &profile);
        let before = table.with(|t| t.identity.common);
        assert_eq!(
            boot_overlay(&table, &img, &[0xFF; IMAGE_LEN]).state,
            ImageState::Loaded
        );
        table.with(|t| {
            assert_eq!(t.config.common.id, 0xEE, "the image's first byte is id");
            let after = t.identity.common;
            assert_eq!(
                (
                    after.model_number,
                    after.firmware_version,
                    after.hardware_revision,
                    after.capability_flags
                ),
                (
                    before.model_number,
                    before.firmware_version,
                    before.hardware_revision,
                    before.capability_flags
                )
            );
        });
    }

    /// Images SAVEd under the 0.1 layout (CONFIG 12, CALIB 8: identity
    /// stored at the image front, every block at another address) boot on
    /// defaults, whatever their bytes.
    #[test]
    fn config_images_of_the_0_1_layout_boot_on_defaults() {
        let mut old = [0u8; 200];
        old[0] = IMAGE_MAGIC;
        old[1] = 12;
        old[4..6].copy_from_slice(&192u16.to_le_bytes());
        old[HEADER_LEN + 0x10] = 7;
        let crc = osc_crc_continue(osc_crc(&old[..6]), &old[HEADER_LEN..]);
        old[6..8].copy_from_slice(&crc.to_le_bytes());
        let table = seeded_table();
        assert_eq!(boot_overlay(&table, &old, &[0xFF; 256]), BootPick::DEFAULTS);
        assert_eq!(table.with(|t| t.config.common.id), 1, "defaults stand");
        let mut ours = image_of(3);
        reseal_version(&mut ours, 12);
        assert_eq!(
            boot_overlay(&seeded_table(), &ours, &[0xFF; IMAGE_LEN]).state,
            ImageState::Defaults
        );
    }

    #[test]
    fn calib_images_of_the_0_1_layout_boot_on_defaults() {
        let mut old = calib_image_of(7);
        reseal_version(&mut old, 8);
        let sh = seeded_servo();
        assert_eq!(
            boot_overlay_calib(&sh, &old, &[0xFF; CALIB_IMAGE_LEN]).state,
            ImageState::Defaults
        );
        assert_eq!(sh.table.with(|t| t.calib.motor.r_q12), 0, "seeds stand");
        assert_eq!(pos_lut_state(&sh), state::IDENTITY);
    }

    use crate::pos_lut::POINTS;

    const STOPS: (u16, u16) = (209, 3849);

    /// Pattern data in rule-free fields under the mg90-a stops.
    fn calib_body() -> [u8; CALIB_LEN] {
        use crate::regions::calib::addr;
        let mut calib = [0u8; CALIB_LEN];
        calib[(addr::pot::RAW_MIN - CALIB_BASE_ADDR) as usize..][..2]
            .copy_from_slice(&STOPS.0.to_le_bytes());
        calib[(addr::pot::RAW_MAX - CALIB_BASE_ADDR) as usize..][..2]
            .copy_from_slice(&STOPS.1.to_le_bytes());
        calib[(addr::timing::TICK_HZ - CALIB_BASE_ADDR) as usize] = 0x20;
        calib[(addr::motor::R_Q12 - CALIB_BASE_ADDR) as usize..][..2]
            .copy_from_slice(&13800u16.to_le_bytes());
        calib[CALIB_LEN - 1] = 0x55;
        calib
    }

    /// A few points inside the stops, valid against them.
    fn lut_body() -> [i16; INTERVALS] {
        let mut k = [0i16; INTERVALS];
        k[20] = 3;
        k[21] = 5;
        k[100] = -7;
        k
    }

    fn calib_image_of(seq: u16) -> [u8; CALIB_IMAGE_LEN] {
        let mut img = [0u8; CALIB_IMAGE_LEN];
        calib_assemble(&mut img, seq, &calib_body(), &lut_body());
        img
    }

    fn array(sh: &Shared) -> [i16; POINTS] {
        sh.with_pos_lut(|k| *k)
    }

    fn pos_lut_state(sh: &Shared) -> u8 {
        sh.table.with(|t| t.control.pos_lut.pos_lut_state)
    }

    #[test]
    fn calib_image_round_trips() {
        let img = calib_image_of(9);
        let parsed = CalibImage::parse(&img).expect("valid image");
        assert_eq!(parsed.seq, 9);
        assert_eq!(parsed.calib, &calib_body());
        for (bytes, c) in parsed.lut_points.as_chunks::<2>().0.iter().zip(&lut_body()) {
            assert_eq!(i16::from_le_bytes(*bytes), *c);
        }
    }

    #[test]
    fn calib_parse_rejects_each_gate() {
        let img = calib_image_of(1);
        assert!(
            CalibImage::parse(&img[..CALIB_IMAGE_LEN - 1]).is_none(),
            "short slot"
        );
        for (i, name) in [(0, "magic"), (1, "version"), (4, "len"), (6, "crc")] {
            let mut bad = img;
            bad[i] ^= 0x01;
            assert!(CalibImage::parse(&bad).is_none(), "{name} must gate");
        }
        let mut torn = img;
        torn[CALIB_IMAGE_LEN - 1] ^= 0x80;
        assert!(
            CalibImage::parse(&torn).is_none(),
            "the last point is under the crc"
        );
        // A config image in a calib slot fails on magic, not by accident.
        assert!(CalibImage::parse(&image_of(1)).is_none());
        assert!(CalibImage::parse(&[0xFF; CALIB_IMAGE_LEN]).is_none());
        // Extra bytes past CALIB_IMAGE_LEN (rest of the fourth page) ignored.
        let mut pages = [0xFF; 1024];
        pages[..CALIB_IMAGE_LEN].copy_from_slice(&img);
        assert!(CalibImage::parse(&pages).is_some());
    }

    #[test]
    fn calib_boot_overlay_picks_newest_and_lands_fields_and_points() {
        let sh = seeded_servo();
        let newer = {
            let mut calib = calib_body();
            calib[(crate::regions::calib::addr::motor::R_Q12 - CALIB_BASE_ADDR) as usize..][..2]
                .copy_from_slice(&14000u16.to_le_bytes());
            let mut k = lut_body();
            k[100] = -9;
            let mut img = [0u8; CALIB_IMAGE_LEN];
            calib_assemble(&mut img, 6, &calib, &k);
            (img, k)
        };
        let pick = boot_overlay_calib(&sh, &calib_image_of(5), &newer.0);
        assert_eq!(
            pick,
            BootPick {
                next_slot: Slot::A,
                next_seq: 7,
                state: ImageState::Loaded
            }
        );
        assert_eq!(sh.table.with(|t| t.calib.motor.r_q12), 14000);
        assert_eq!(sh.table.with(|t| t.calib.timing.tick_hz), 0x20);
        assert_eq!(pos_lut_state(&sh), state::LIVE);
        assert_eq!(array(&sh)[..INTERVALS], newer.1);
        assert_eq!(array(&sh)[INTERVALS], 0, "the fixed last point");
    }

    #[test]
    fn calib_boot_overlay_seq_compare_wraps() {
        let sh = seeded_servo();
        let pick = boot_overlay_calib(&sh, &calib_image_of(0xFFFF), &calib_image_of(0));
        assert_eq!(pick.next_slot, Slot::A);
        assert_eq!(pick.next_seq, 1);
    }

    #[test]
    fn calib_boot_overlay_single_valid_slot_wins_either_side() {
        for (a, b, next) in [
            (
                &calib_image_of(3)[..],
                &[0xFF; CALIB_IMAGE_LEN][..],
                Slot::B,
            ),
            (
                &[0xFF; CALIB_IMAGE_LEN][..],
                &calib_image_of(3)[..],
                Slot::A,
            ),
        ] {
            let sh = seeded_servo();
            let pick = boot_overlay_calib(&sh, a, b);
            assert_eq!(
                (pick.next_slot, pick.next_seq, pick.state),
                (next, 4, ImageState::Loaded)
            );
            assert_eq!(sh.table.with(|t| t.calib.motor.r_q12), 13800);
            assert_eq!(pos_lut_state(&sh), state::LIVE);
        }
    }

    /// The stops in the image reject its own points (a table left beside a
    /// re-cal): the calibration lands, the identity runs, and the slot
    /// still alternates. The all-zero table SAVE persists for the identity
    /// is sound, loaded, and nothing to apply.
    #[test]
    fn calib_boot_overlay_rejects_points_against_its_stops_and_stays_identity() {
        use crate::regions::calib::addr::pot::RAW_MAX;
        let sh = seeded_servo();
        let mut calib = calib_body();
        calib[(RAW_MAX - CALIB_BASE_ADDR) as usize..][..2].copy_from_slice(&1000u16.to_le_bytes());
        let mut img = [0u8; CALIB_IMAGE_LEN];
        calib_assemble(&mut img, 2, &calib, &lut_body());
        let pick = boot_overlay_calib(&sh, &img, &[0xFF; CALIB_IMAGE_LEN]);
        assert_eq!(
            pick,
            BootPick {
                next_slot: Slot::B,
                next_seq: 3,
                state: ImageState::Loaded
            }
        );
        assert_eq!(sh.table.with(|t| t.calib.pot.raw_max), 1000);
        assert_eq!(pos_lut_state(&sh), state::IDENTITY);
        assert_eq!(array(&sh), [0; POINTS]);

        let sh = seeded_servo();
        let mut img = [0u8; CALIB_IMAGE_LEN];
        calib_assemble(&mut img, 5, &calib_body(), &[0; INTERVALS]);
        let pick = boot_overlay_calib(&sh, &[0xFF; CALIB_IMAGE_LEN], &img);
        assert_eq!((pick.next_slot, pick.next_seq), (Slot::A, 6));
        assert_eq!(sh.table.with(|t| t.calib.motor.r_q12), 13800);
        assert_eq!(pos_lut_state(&sh), state::IDENTITY);
    }

    #[test]
    fn calib_boot_overlay_without_valid_image_keeps_seeds() {
        let sh = seeded_servo();
        let table = &sh.table;
        table.seed_calib_sense(
            &crate::regions::calib::CalibSense {
                shunt_r_mohm: 0,
                shunt_gain_milli: 0,
                vmotor_div_top_ohm: 0,
                vmotor_div_bot_ohm: 0,
                vdd_mv: 0,
                tick_hz: 20000,
                i_window_min_ticks: 0,
                v_window_min_ticks: 0,
            },
            &crate::regions::calib::CalibSenseExt {
                vbus_div_top_ohm: 0,
                vbus_div_bot_ohm: 0,
                ntc_pullup_ohm: 0,
                ntc_r25_ohm: 0,
                ntc_beta: 0,
                vmotor_bias_nom_counts: 0,
                rail_drop_mv: 0,
                vmotor_bias_top_ohm: 0,
                vmotor_bias_bot_ohm: 0,
            },
            0,
        );
        let pick = boot_overlay_calib(&sh, &[0xFF; CALIB_IMAGE_LEN], &[0u8; CALIB_IMAGE_LEN]);
        assert_eq!(
            pick,
            BootPick {
                next_slot: Slot::A,
                next_seq: 1,
                state: ImageState::Defaults
            }
        );
        assert_eq!(table.with(|t| t.calib.timing.tick_hz), 20000);
        assert_eq!(pos_lut_state(&sh), state::IDENTITY);
        assert_eq!(array(&sh), [0; POINTS]);
    }

    #[test]
    fn seeded_identity_survives_a_boot_overlay() {
        // Boot order: seed identity, then overlay a valid saved image. The
        // image holds no identity, so the firmware's stamped identity stands
        // while comms overlay.
        let table = seeded_table();
        table.seed_identity(0x0101, 3);
        boot_overlay(&table, &image_of(1), &[0xFF; IMAGE_LEN]);
        table.with(|t| {
            assert_eq!(t.identity.common.model_number, 0x0101);
            assert_eq!(t.identity.common.hardware_revision, 3);
            assert_eq!(t.identity.common.firmware_version, crate::FIRMWARE_VERSION);
            assert_eq!(t.config.common.id, 7, "comms overlaid");
        });
    }

    /// The image re-sealed under another layout version: CRC-valid, so it
    /// is a real save this firmware cannot read.
    fn reseal_version(img: &mut [u8], version: u8) {
        img[1] = version;
        let crc = osc_crc_continue(osc_crc(&img[..6]), &img[HEADER_LEN..]);
        img[6..8].copy_from_slice(&crc.to_le_bytes());
    }

    #[test]
    fn boot_runs_on_defaults_for_erased_and_garbage_alike() {
        let erased = [0xFF; IMAGE_LEN];
        let zeros = [0u8; IMAGE_LEN];
        let mut torn = image_of(1);
        torn[HEADER_LEN + 3] ^= 0x80;
        for (a, b) in [
            (&erased[..], &erased[..]),
            (&erased[..], &zeros[..]),
            (&torn[..], &erased[..]),
            (&torn[..], &zeros[..]),
        ] {
            let table = seeded_table();
            let pick = boot_overlay(&table, a, b);
            assert_eq!(pick, BootPick::DEFAULTS);
            assert_eq!(table.with(|t| t.config.common.id), 1, "defaults stand");
        }
        // One valid slot loads whatever sits beside it.
        let table = seeded_table();
        assert_eq!(
            boot_overlay(&table, &torn, &image_of(2)).state,
            ImageState::Loaded
        );
        // The same verdict for the calib image, a tear in the points
        // included; the identity stands under each.
        let calib_erased = [0xFF; CALIB_IMAGE_LEN];
        let mut calib_torn = calib_image_of(1);
        calib_torn[HEADER_LEN] ^= 0x01;
        let mut lut_torn = calib_image_of(1);
        lut_torn[HEADER_LEN + CALIB_LEN + 40] ^= 0x01;
        for (a, b) in [
            (&calib_erased[..], &calib_erased[..]),
            (&calib_torn[..], &calib_erased[..]),
            (&lut_torn[..], &calib_erased[..]),
        ] {
            let sh = seeded_servo();
            assert_eq!(boot_overlay_calib(&sh, a, b), BootPick::DEFAULTS);
            assert_eq!(pos_lut_state(&sh), state::IDENTITY);
            assert_eq!(array(&sh), [0; POINTS]);
        }
        let sh = seeded_servo();
        assert_eq!(
            boot_overlay_calib(&sh, &lut_torn, &calib_image_of(2)).state,
            ImageState::Loaded,
            "one valid slot loads whatever sits beside it"
        );
        assert_eq!(pos_lut_state(&sh), state::LIVE);
    }

    #[test]
    fn another_layout_boots_on_defaults() {
        let mut old = image_of(4);
        reseal_version(&mut old, IMAGE_VERSION.wrapping_add(1));
        assert!(
            Image::parse(&old).is_none(),
            "another version never overlays"
        );
        let erased = [0xFF; IMAGE_LEN];
        let mut torn = image_of(1);
        torn[HEADER_LEN] ^= 0x01;
        for (a, b) in [
            (&old[..], &erased[..]),
            (&erased[..], &old[..]),
            (&old[..], &torn[..]),
        ] {
            let table = seeded_table();
            let pick = boot_overlay(&table, a, b);
            assert_eq!(pick, BootPick::DEFAULTS);
            assert_eq!(table.with(|t| t.config.common.id), 1, "defaults stand");
        }
        // A newer valid image beside another layout's loads as usual.
        let table = seeded_table();
        assert_eq!(
            boot_overlay(&table, &old, &image_of(1)),
            BootPick {
                next_slot: Slot::A,
                next_seq: 2,
                state: ImageState::Loaded
            }
        );
        // The same bytes with the old CRC: unreadable, the same verdict.
        let mut unsealed = image_of(4);
        unsealed[1] = IMAGE_VERSION.wrapping_add(1);
        assert_eq!(
            boot_overlay(&seeded_table(), &unsealed, &erased).state,
            ImageState::Defaults
        );
        // Calib: same rule.
        let mut old_calib = calib_image_of(2);
        reseal_version(&mut old_calib, CALIB_IMAGE_VERSION.wrapping_add(1));
        let sh = seeded_servo();
        assert_eq!(
            boot_overlay_calib(&sh, &old_calib, &[0xFF; CALIB_IMAGE_LEN]).state,
            ImageState::Defaults
        );
        assert_eq!(pos_lut_state(&sh), state::IDENTITY);
    }

    /// Images SAVEd before the kernel's inputs became one span (CONFIG 5,
    /// CALIB 3) boot on defaults: the seeds stand until the host recovers
    /// the set by field name.
    #[test]
    fn images_before_the_kernel_span_boot_on_defaults() {
        let mut old = image_of(7);
        reseal_version(&mut old, 5);
        assert_eq!(
            boot_overlay(&seeded_table(), &old, &[0xFF; IMAGE_LEN]).state,
            ImageState::Defaults
        );
        let mut old = calib_image_of(7);
        reseal_version(&mut old, 3);
        let sh = seeded_servo();
        assert_eq!(
            boot_overlay_calib(&sh, &old, &[0xFF; CALIB_IMAGE_LEN]).state,
            ImageState::Defaults
        );
        assert_eq!(sh.table.with(|t| t.calib.motor.r_q12), 0, "seeds stand");
    }

    /// CALIB images SAVEd while `r_q12` was the resistance as measured
    /// (CALIB 4, `r0_q12` beside it) boot on defaults: their `r_q12` is at
    /// another temperature and the blocks behind it sit at other addresses.
    #[test]
    fn calib_images_of_the_as_measured_resistance_boot_on_defaults() {
        let mut old = calib_image_of(7);
        reseal_version(&mut old, 4);
        let sh = seeded_servo();
        assert_eq!(
            boot_overlay_calib(&sh, &old, &[0xFF; CALIB_IMAGE_LEN]).state,
            ImageState::Defaults
        );
        assert_eq!(sh.table.with(|t| t.calib.motor.r_q12), 0, "seeds stand");
        assert_eq!(pos_lut_state(&sh), state::IDENTITY);
    }

    /// CALIB images SAVEd before the brush term (CALIB 5) boot on defaults:
    /// the blocks behind the motor block sit 4 B earlier there.
    #[test]
    fn calib_images_before_the_brush_term_boot_on_defaults() {
        use crate::regions::calib::addr::motor::{BRUSH_CPS, R_BRUSH_Q12};
        let mut old = calib_image_of(7);
        for (at, v) in [(R_BRUSH_Q12, 1093u16), (BRUSH_CPS, 2540)] {
            old[HEADER_LEN + (at - CALIB_BASE_ADDR) as usize..][..2]
                .copy_from_slice(&v.to_le_bytes());
        }
        reseal_version(&mut old, 5);
        let sh = seeded_servo();
        assert_eq!(
            boot_overlay_calib(&sh, &old, &[0xFF; CALIB_IMAGE_LEN]).state,
            ImageState::Defaults
        );
        let m = sh.table.with(|t| t.calib.motor);
        assert_eq!(
            (m.r_q12, m.r_brush_q12, m.brush_cps),
            (0, 0, 0),
            "seeds stand"
        );
        assert_eq!(pos_lut_state(&sh), state::IDENTITY);
    }

    /// CALIB images SAVEd before the window term (CALIB 6) boot on
    /// defaults: the blocks behind the motor block sit 4 B earlier there.
    #[test]
    fn calib_images_before_the_window_term_boot_on_defaults() {
        use crate::regions::calib::addr::motor::G_WINDOW_Q016;
        let mut old = calib_image_of(7);
        old[HEADER_LEN + (G_WINDOW_Q016 - CALIB_BASE_ADDR) as usize..][..2]
            .copy_from_slice(&1423u16.to_le_bytes());
        reseal_version(&mut old, 6);
        let sh = seeded_servo();
        assert_eq!(
            boot_overlay_calib(&sh, &old, &[0xFF; CALIB_IMAGE_LEN]).state,
            ImageState::Defaults
        );
        let m = sh.table.with(|t| t.calib.motor);
        assert_eq!((m.r_q12, m.g_window_q016), (0, 0), "seeds stand");
        assert_eq!(pos_lut_state(&sh), state::IDENTITY);
    }

    /// CALIB images SAVEd with the plant stamp (CALIB 7, `plant_stamp` at
    /// 0x0AE) boot on defaults: the gear class and the ADC wide-code map sit 2 B
    /// later there.
    #[test]
    fn calib_images_of_the_stamp_layout_boot_on_defaults() {
        use crate::regions::calib::addr::gear::GEAR_CLASS;
        let mut old = calib_image_of(7);
        old[HEADER_LEN + (GEAR_CLASS + 2 - CALIB_BASE_ADDR) as usize] = 2;
        reseal_version(&mut old, 7);
        let sh = seeded_servo();
        assert_eq!(
            boot_overlay_calib(&sh, &old, &[0xFF; CALIB_IMAGE_LEN]).state,
            ImageState::Defaults
        );
        let seeded = seeded_servo().table.with(|t| t.calib.gear.gear_class);
        assert_ne!(seeded, 2);
        assert_eq!(
            sh.table.with(|t| t.calib.gear.gear_class),
            seeded,
            "seeds stand"
        );
        assert_eq!(pos_lut_state(&sh), state::IDENTITY);
    }

    /// CONFIG images SAVEd with one speed (CONFIG 10: `velocity_limit_cps`
    /// at 0x044, both the cruise and the position loop's clamp, no ceiling)
    /// boot on defaults: their speed would load as the ceiling and every block
    /// behind it sits 4 B off.
    #[test]
    fn config_images_of_the_single_speed_boot_on_defaults() {
        let (mut config, profile) = body();
        let at = c(addr::loop_position::SPEED_CEILING_CPS);
        config[at..at + 2].copy_from_slice(&4000u16.to_le_bytes());
        let mut old = [0u8; IMAGE_LEN];
        assemble(&mut old, 7, &config, &profile);
        reseal_version(&mut old, 10);
        let table = seeded_table();
        assert_eq!(
            boot_overlay(&table, &old, &[0xFF; IMAGE_LEN]).state,
            ImageState::Defaults
        );
        let lp = table.with(|t| t.config.loop_position);
        assert_eq!(
            (lp.speed_ceiling_cps, lp.velocity_limit_cps),
            (0, 0),
            "seeds stand"
        );
        assert_eq!(table.with(|t| t.config.common.id), 1);
    }

    /// The layout before the tables joined the image: the region alone as
    /// the body, in a slot that then held two pages: defaults, like any
    /// image that does not parse.
    #[test]
    fn previous_calib_layout_boots_on_defaults() {
        let mut old = [0xFF; CALIB_IMAGE_LEN];
        old[0] = CALIB_IMAGE_MAGIC;
        old[1] = 2;
        old[2..4].copy_from_slice(&4u16.to_le_bytes());
        old[4..6].copy_from_slice(&(CALIB_LEN as u16).to_le_bytes());
        old[HEADER_LEN..HEADER_LEN + CALIB_LEN].copy_from_slice(&calib_body());
        let crc = osc_crc_continue(osc_crc(&old[..6]), &old[HEADER_LEN..HEADER_LEN + CALIB_LEN]);
        old[6..8].copy_from_slice(&crc.to_le_bytes());
        let sh = seeded_servo();
        assert_eq!(
            boot_overlay_calib(&sh, &old, &[0xFF; CALIB_IMAGE_LEN]),
            BootPick::DEFAULTS
        );
        assert_eq!(sh.table.with(|t| t.calib.motor.r_q12), 0, "seeds stand");
        assert_eq!(pos_lut_state(&sh), state::IDENTITY);
        // a length claim alone: the same verdict
        old[4] ^= 0x01;
        assert_eq!(
            boot_overlay_calib(&seeded_servo(), &old, &[0xFF; CALIB_IMAGE_LEN]).state,
            ImageState::Defaults
        );
    }
}
