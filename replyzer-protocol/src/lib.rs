//! Replyzer USB wire protocol (analyzer firmware <-> PC).
//!
//! Shared by the RP2040 firmware (`no_std`) and the PC application.
//!
//! Layers:
//! - [`frame`]: COBS framing with a trailing CRC-16 and a `0x00` delimiter.
//! - [`msg`]: typed host→device commands and device→host messages.
//! - [`tick`]: restoring 64-bit tick timestamps from the 24-bit PIO counter.
//!
//! All multi-byte integers are little-endian.
#![cfg_attr(not(test), no_std)]

pub mod analog;
pub mod frame;
pub mod msg;
pub mod seq;
pub mod sigrok;
pub mod tick;
pub mod trigger;
pub mod wave;

/// `a × b` as 64 bits from four 16 × 16 products. On the RP2040 (Cortex-M0+, no 32 × 32 → 64
/// multiply instruction) `a as u64 * b as u64` is a call of `__aeabi_lmul` in flash; code that
/// runs for every sample in RAM uses this instead so that it never waits for the flash.
#[inline(always)]
pub const fn mul32x32(a: u32, b: u32) -> u64 {
    let (ah, al, bh, bl) = (a >> 16, a & 0xFFFF, b >> 16, b & 0xFFFF);
    let mid = (ah * bl) as u64 + (al * bh) as u64;
    (((ah * bh) as u64) << 32) + (mid << 16) + (al * bl) as u64
}

/// Protocol version reported in `HelloAck`. Bump the major byte on breaking changes.
pub const PROTOCOL_VERSION: u16 = 0x000E;

/// USB VID/PID used by the firmware (pid.codes test range; replace before distribution).
pub const USB_VID: u16 = 0x1209;
pub const USB_PID: u16 = 0x0001;

/// PIO base tick rate at sysclk 100 MHz with 10 instructions per tick and divider 1.
pub const BASE_TICK_HZ: u32 = 10_000_000;

/// Allowed PIO integer dividers. tick_hz = BASE_TICK_HZ / div.
pub const TICK_DIVIDERS: [u16; 7] = [1, 2, 5, 10, 20, 50, 100];

/// Shortest analog (FPGA SPI) frame period in nanoseconds (64-bit frame at 6.25 MHz + CS gap).
pub const MIN_ANALOG_PERIOD_NS: u32 = 20_000;

/// Number of digital inputs / outputs and analog channels.
pub const DI_CHANNELS: usize = 8;
pub const DO_CHANNELS: usize = 8;
pub const ANALOG_CHANNELS: usize = 2;
/// Bit mask of all DO channels (bit n = DO n).
pub const DO_MASK: u8 = ((1u16 << DO_CHANNELS) - 1) as u8;

/// Largest payload (before CRC/COBS) of one frame.
pub const MAX_PAYLOAD: usize = 1024;
/// Largest encoded frame including COBS overhead, CRC and delimiter.
pub const MAX_FRAME: usize = frame::max_encoded_len(MAX_PAYLOAD);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Output buffer too small.
    BufferFull,
    /// Payload is shorter than its message type requires.
    Truncated,
    /// Unknown message type byte.
    UnknownType(u8),
    /// A field value is out of range.
    Invalid,
    /// COBS structure is broken.
    Cobs,
    /// CRC mismatch.
    Crc,
}
