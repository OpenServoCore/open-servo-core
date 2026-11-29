//! Common register blocks (sec 5.4): the model-agnostic register set every
//! node carries at fixed addresses. Everything outside these three blocks
//! is per-model ABI and never named here.

/// The table layout minor these constants were written for (sec 5.4):
/// while the major is 0 the blocks below sit where this minor puts them,
/// so a host takes a servo of this minor only (the identity block alone
/// is at the same place on every version).
pub const LAYOUT_MAJOR: u8 = 0;
/// See [`LAYOUT_MAJOR`].
pub const LAYOUT_MINOR: u8 = 2;

/// Identity span (sec 5.4): RO, never saved, at the same address on every
/// firmware version.
pub const IDENTITY_START: u16 = 0x000;
/// Exclusive end.
pub const IDENTITY_END: u16 = 0x010;

/// u16 RO: keys the per-model register map.
pub const MODEL_NUMBER: u16 = 0x000;
/// u16 RO: semver packed 5.5.6 (`version::pack_version`).
pub const FIRMWARE_VERSION: u16 = 0x002;
/// u32 RO: reserved-slot extension signal; bits below.
pub const CAPABILITY_FLAGS: u16 = 0x004;
/// u8 RO.
pub const HARDWARE_REVISION: u16 = 0x008;
/// u8 RO, sec 5.6: the longest TEL row, bytes; present under
/// `CAP_TEL_ROWS`.
pub const TEL_ROW_BYTES_MAX: u16 = 0x00A;
/// u8 RO, sec 5.6: the chunks a TEL row copies at most; present under
/// `CAP_TEL_ROWS`.
pub const TEL_CHUNKS_MAX: u16 = 0x00B;

/// `CAPABILITY_FLAGS` bit 0: `TEL_ROW_BYTES_MAX` and `TEL_CHUNKS_MAX` are
/// published.
pub const CAP_TEL_ROWS: u32 = 1 << 0;
/// `CAPABILITY_FLAGS` bit 1: the experiment image (kernel sec 2.7): OpenLoop
/// alone, no limiter and no stall permit, the overcurrent trip and the bus
/// dead-man its two protections.
pub const CAP_EXPERIMENT: u32 = 1 << 1;
/// TELEMETRY-COMMON span (sec 5.4): volatile.
pub const TELEMETRY_COMMON_START: u16 = 0x010;
/// Exclusive end; `TELEMETRY_COMMON_END..` is model-specific telemetry space.
pub const TELEMETRY_COMMON_END: u16 = 0x030;

/// u8 RO: the sec 5.3 alarm register, ALERT's read target.
pub const FAULT_FLAGS: u16 = 0x010;
/// u8 RO: common node state bits; see the `STATUS_FLAG_*` bits.
pub const STATUS_FLAGS: u16 = 0x011;
/// i8 RO: applied clock-trim total in chip trim steps (sec 9.3).
pub const TRIM_STEPS: u16 = 0x012;
/// u32 RW: sec 5.3 frame-level counter; hosts write 0 to clear.
pub const CRC_FAIL_COUNT: u16 = 0x014;
/// u32 RW: sec 5.3 frame-level counter; hosts write 0 to clear.
pub const FRAMING_DROP_COUNT: u16 = 0x018;

/// CONFIG-COMMON span (sec 5.4): SAVE-persisted, RW: how the servo talks.
pub const CONFIG_COMMON_START: u16 = 0x150;
/// Exclusive end; `CONFIG_COMMON_END..` is model-specific config space.
pub const CONFIG_COMMON_END: u16 = 0x160;

/// u8 RW: unicast address, 0x01..=0xF9 (sec 3.1).
pub const ID: u16 = 0x150;
/// u8 RW: sec 2 rate index (`BaudRate` discriminant).
pub const BAUD_RATE_IDX: u16 = 0x151;
/// u16 RW: sec 7 reclaim window.
pub const RESPONSE_DEADLINE_US: u16 = 0x152;

/// `STATUS_FLAGS` bit 0: unsaved, a persisted byte (CONFIG, PROFILE,
/// CALIB or the position table) modified since boot or the last SAVE
/// (sec 9.4).
pub const STATUS_FLAG_UNSAVED: u8 = 1 << 0;
/// `STATUS_FLAGS` bit 1: boot loaded no CONFIG image (blank, unreadable
/// or of another layout), so the board's defaults run (sec 9.4).
pub const STATUS_FLAG_CONFIG_DEFAULTS: u8 = 1 << 1;
/// `STATUS_FLAGS` bit 2: boot loaded no CALIB image, so the class
/// defaults and the identity position table run (sec 9.4).
pub const STATUS_FLAG_CALIB_DEFAULTS: u8 = 1 << 2;
/// The bits a successful SAVE clears: the table in RAM is now the one
/// stored and the one the next boot loads.
pub const STATUS_SAVE_CLEARS: u8 =
    STATUS_FLAG_UNSAVED | STATUS_FLAG_CONFIG_DEFAULTS | STATUS_FLAG_CALIB_DEFAULTS;

/// PROFILE region span (sec 5.2, pinned by sec 5.4): read-profile slots.
pub const PROFILE_START: u16 = 0x2C0;
/// Exclusive end.
pub const PROFILE_END: u16 = 0x300;

/// Slots in the region.
pub const PROFILE_SLOTS: u8 = 4;
/// Span words per slot.
pub const PROFILE_SPANS_PER_SLOT: usize = 8;

/// Pack a span word `[addr:10][count:6]` (sec 5.2). `addr` caps at 10 bits
/// (1023), `count` at 6 bits (63); `count = 0` disables the word.
pub const fn profile_span_word(addr: u16, count: u8) -> u16 {
    (addr << 6) | (count as u16 & 0x3F)
}

/// Split a packed span word back into `(addr, count)`.
pub const fn profile_span_split(word: u16) -> (u16, u8) {
    (word >> 6, (word & 0x3F) as u8)
}

/// Table byte address of `slot`'s first span word.
pub const fn profile_slot_addr(slot: u8) -> u16 {
    PROFILE_START + slot as u16 * (PROFILE_SPANS_PER_SLOT as u16 * 2)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn profile_span_word_round_trips() {
        assert_eq!(
            profile_span_split(profile_span_word(0x208, 63)),
            (0x208, 63)
        );
        assert_eq!(profile_span_split(profile_span_word(1023, 1)), (1023, 1));
        assert_eq!(profile_span_split(profile_span_word(0x200, 0)), (0x200, 0));
    }

    #[test]
    fn profile_slots_tile_the_region_exactly() {
        assert_eq!(profile_slot_addr(0), PROFILE_START);
        assert_eq!(profile_slot_addr(PROFILE_SLOTS), PROFILE_END);
    }
}
