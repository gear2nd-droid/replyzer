//! Typed messages. Byte 0 of every payload is the message type.
//!
//! Host → device types are `0x01..=0x7F`, device → host types are `0x80..=0xFF`.
//! All ticks are 64-bit counts of the capture tick (`tick_hz`), 0 = capture start.

use crate::trigger::{Action, Edge, Event, MAX_PATTERN, MAX_STEPS, NO_PIN, Rule, RuleMask};
use crate::seq::{MAX_SEQ_EVENTS, MAX_SEQ_SLOTS, SEQ_CHUNK, SeqEv};
use crate::wave::{WAVE_CHUNK, WAVE_CHUNKS, WaveCfg};
use crate::{ANALOG_CHANNELS, DO_MASK, Error, MAX_PAYLOAD};

// ---- type bytes ---------------------------------------------------------------

pub mod ty {
    pub const HELLO: u8 = 0x01;
    pub const GET_STATUS: u8 = 0x02;
    pub const START: u8 = 0x11;
    pub const STOP: u8 = 0x12;
    pub const SET_DO: u8 = 0x20;
    pub const SET_DA: u8 = 0x21;
    pub const DI_PULL: u8 = 0x22;
    pub const SET_RULE: u8 = 0x30;
    pub const ARM: u8 = 0x31;
    pub const SET_WAVE_TABLE: u8 = 0x40;
    pub const SET_WAVE: u8 = 0x41;
    pub const WAVE: u8 = 0x42;
    pub const DO_CONFIG: u8 = 0x50;
    pub const SET_SEQ: u8 = 0x51;
    pub const SEQ_DATA: u8 = 0x52;
    pub const PLAY_SEQ: u8 = 0x53;
    pub const REBOOT: u8 = 0x60;
    pub const SET_CAL: u8 = 0x61;
    pub const CRASH_TEST: u8 = 0x62;

    pub const HELLO_ACK: u8 = 0x81;
    pub const STATUS: u8 = 0x82;
    pub const CAPTURE_STARTED: u8 = 0x83;
    pub const CAPTURE_STOPPED: u8 = 0x84;
    pub const CAL_SAVED: u8 = 0x85;
    pub const DI_BLOCK: u8 = 0x90;
    pub const ANALOG_BLOCK: u8 = 0x91;
    pub const HEARTBEAT: u8 = 0x92;
    pub const DO_EVENT: u8 = 0x93;
    pub const DA_EVENT: u8 = 0x94;
    pub const TRIGGER_FIRED: u8 = 0x95;
    pub const WAVE_EVENT: u8 = 0x96;
    pub const SEQ_PLAYED: u8 = 0x97;
    pub const NACK: u8 = 0xE0;
    pub const LOG: u8 = 0xE1;
}

/// Size of the DI block header (type + base_tick).
pub const DI_BLOCK_HEADER: usize = 1 + 8;
/// Records per full DI block.
pub const DI_BLOCK_MAX_RECORDS: usize = (MAX_PAYLOAD - DI_BLOCK_HEADER) / 4;
/// Size of the analog block header (type + first_tick + period_ticks).
pub const ANALOG_BLOCK_HEADER: usize = 1 + 8 + 4;
/// Bytes per analog sample (all channels, u16 each).
pub const ANALOG_SAMPLE_BYTES: usize = 2 * ANALOG_CHANNELS;
/// Samples per full analog block.
pub const ANALOG_BLOCK_MAX_SAMPLES: usize = (MAX_PAYLOAD - ANALOG_BLOCK_HEADER) / ANALOG_SAMPLE_BYTES;

// ---- payload structs -----------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CaptureConfig {
    /// PIO divider, one of [`crate::TICK_DIVIDERS`]. tick_hz = BASE_TICK_HZ / tick_div.
    pub tick_div: u16,
    /// Record the AD channels (at [`crate::analog::ANALOG_HZ`]). The device answers with the
    /// sample period in ticks in `CaptureStarted` (0 = off).
    pub analog: bool,
}

impl CaptureConfig {
    pub const fn tick_hz(&self) -> u32 {
        crate::BASE_TICK_HZ / self.tick_div as u32
    }
}

impl Default for CaptureConfig {
    fn default() -> Self {
        // 10 MHz DI, AD on
        Self { tick_div: 1, analog: true }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DeviceInfo {
    pub protocol: u16,
    pub firmware: u16,
    pub fpga: u16,
    pub base_tick_hz: u32,
    /// Operating mode chosen by the MODE switches at boot, see [`mode`].
    pub mode: u8,
    /// Unique ID of the board (flash chip ID). Also the USB serial number (hex).
    pub board_id: [u8; 8],
    /// AD/DA calibration stored in the board's flash (None: not calibrated yet).
    pub cal: Option<Calibration>,
    /// Why the device restarted before this run, when it was a crash (reported until the next reset).
    pub crash: Option<CrashInfo>,
}

/// Longest crash message (panic text with its source location).
pub const CRASH_MSG: usize = 160;

/// [`CrashInfo::kind`] values.
pub mod crash {
    /// Rust panic; `msg` has the text and the source location.
    pub const PANIC: u8 = 1;
    /// CPU fault; `pc` / `lr` are the faulting code addresses.
    pub const HARD_FAULT: u8 = 2;
    /// The watchdog reset the chip: core0 stopped running its loop.
    pub const WATCHDOG: u8 = 3;
    /// core0 found core1 (USB) not running its loop any more.
    pub const CORE1_STALL: u8 = 4;
}

/// A crash that restarted the device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CrashInfo {
    /// See [`crash`].
    pub kind: u8,
    /// Core that crashed (0 / 1).
    pub core: u8,
    pub pc: u32,
    pub lr: u32,
    /// Time since power-up / the previous reset, in ms.
    pub uptime_ms: u32,
    pub msg_len: u8,
    pub msg: [u8; CRASH_MSG],
}

impl CrashInfo {
    pub fn message(&self) -> &[u8] {
        &self.msg[..(self.msg_len as usize).min(CRASH_MSG)]
    }
}

/// Two-point calibration of one channel: `true volts = gain × nominal volts + offset`.
/// Fixed point so the firmware stores it without floats.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CalLine {
    /// Gain × 1 000 000.
    pub gain_micro: i32,
    /// Offset in µV.
    pub offset_uv: i32,
}

impl CalLine {
    pub const IDENTITY: CalLine = CalLine { gain_micro: 1_000_000, offset_uv: 0 };
}

/// AD/DA calibration of a board. Calculated by the PC (calibration wizard), stored in the
/// device's flash with [`HostMsg::SetCal`], and reported in [`DeviceInfo::cal`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Calibration {
    /// AD input: true input voltage from the nominal reading.
    pub ad: [CalLine; ANALOG_CHANNELS],
    /// DA output: true output voltage from the nominal code voltage.
    pub da: [CalLine; ANALOG_CHANNELS],
}

impl Calibration {
    /// Encoded size: ad[0], ad[1], da[0], da[1], each gain i32 + offset i32.
    pub const BYTES: usize = 8 * 2 * ANALOG_CHANNELS;

    pub fn to_bytes(&self) -> [u8; Self::BYTES] {
        let mut b = [0u8; Self::BYTES];
        for (i, l) in self.ad.iter().chain(&self.da).enumerate() {
            b[8 * i..8 * i + 4].copy_from_slice(&l.gain_micro.to_le_bytes());
            b[8 * i + 4..8 * i + 8].copy_from_slice(&l.offset_uv.to_le_bytes());
        }
        b
    }

    pub fn from_bytes(b: &[u8; Self::BYTES]) -> Self {
        let line = |i: usize| CalLine {
            gain_micro: i32::from_le_bytes(b[8 * i..8 * i + 4].try_into().unwrap()),
            offset_uv: i32::from_le_bytes(b[8 * i + 4..8 * i + 8].try_into().unwrap()),
        };
        Self { ad: [line(0), line(1)], da: [line(2), line(3)] }
    }
}

/// [`DeviceInfo::mode`] flags.
pub mod mode {
    /// MODE0 on: fast DI only (8 ch at 50 MHz, one PIO state machine per channel).
    /// DO, AD, DA, waveforms and triggers are not available.
    pub const FAST_DI: u8 = 1 << 0;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Status {
    pub running: bool,
    /// Bit flags, see [`overflow`].
    pub overflow: u8,
    /// DI records dropped because the USB side could not keep up.
    pub dropped_di: u32,
    /// Analog samples dropped.
    pub dropped_analog: u32,
    /// Current DI pin levels (read directly, also while idle).
    pub di: u8,
    /// Analog SPI frames received since the PIOs were (re)started.
    pub an_frames: u32,
    /// Last raw MISO frame (`[w0, w1]`, see [`crate::analog::parse_miso`]). For bring-up.
    pub miso: [u32; 2],
    /// Armed trigger rules (bit n = rule n).
    pub armed: RuleMask,
    /// Trigger actions output later than scheduled (offset shorter than the processing latency).
    pub late: u32,
}

pub mod overflow {
    pub const DI: u8 = 1 << 0;
    pub const ANALOG: u8 = 1 << 1;
    pub const USB: u8 = 1 << 2;
}

pub mod nack {
    pub const UNKNOWN_COMMAND: u8 = 1;
    pub const BAD_ARGUMENT: u8 = 2;
    pub const BUSY: u8 = 3;
    /// Not available in the current mode (e.g. DO/DA in fast DI mode).
    pub const UNSUPPORTED: u8 = 4;
    /// Writing the flash failed (read-back did not match).
    pub const FLASH: u8 = 5;
    /// SetSeq: the sequences together would not fit the device's pool (`seq::SEQ_POOL_EVENTS`).
    pub const NO_ROOM: u8 = 6;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HostMsg {
    Hello,
    GetStatus,
    /// Start a capture with these settings (restarts a running one). The settings travel with
    /// the start so that two programs on one device (GUI and MCP through the bridge) cannot mix a
    /// configuration of one with the start of the other. Reply: `CaptureStarted` with the values in use.
    Start(CaptureConfig),
    Stop,
    /// Set DO levels immediately (bit n = DO n).
    SetDo { levels: u8 },
    /// Hold DAC `ch` at `value` (stops a running waveform on that channel).
    SetDa { ch: u8, value: u16 },
    /// Internal pull resistors of the DI pins (bit n = DI n; a bit may not be in both).
    /// Neither = no pull. At boot every DI has its pull-down on. Applies at once, also while capturing.
    DiPull { up: u8, down: u8 },
    /// Store (Some) or delete (None) trigger rule `idx`. The rule is disarmed.
    SetRule { idx: u8, rule: Option<Rule> },
    /// Arm exactly the rules in `mask` (0 = disarm all). Rules run while capturing.
    Arm { mask: RuleMask },
    /// Part `chunk` (0..4) of the 256-point waveform table of DAC `ch`.
    SetWaveTable { ch: u8, chunk: u8, data: [u16; WAVE_CHUNK] },
    /// Waveform settings of DAC `ch` (used by the next start).
    SetWave { ch: u8, cfg: WaveCfg },
    /// Start (`on`) or stop the waveform on DAC `ch` now. After a stop the DAC holds its SetDa value.
    Wave { ch: u8, on: bool },
    /// DO bits in `open_drain` drive low only and release for high (I2C). Applies to every DO output.
    DoConfig { open_drain: u8 },
    /// Clear DO sequence `slot` and set its length; the events follow in `SeqData`.
    SetSeq { slot: u8, len: u16 },
    /// Events `index .. index + n` of sequence `slot`.
    SeqData { slot: u8, index: u16, n: u8, ev: [SeqEv; SEQ_CHUNK] },
    /// Play sequence `slot` as soon as possible (about 0.1 ms later).
    PlaySeq { slot: u8 },
    /// Restart the device; `bootsel`: into the RP2040 USB bootloader (drive RPI-RP2) for a
    /// firmware update. There is no reply; the USB connection drops.
    Reboot { bootsel: bool },
    /// Store the calibration in the device's flash (not while capturing: Nack BUSY).
    /// Reply: `CalSaved`, or Nack FLASH. USB stalls for about 50 ms while the flash is written.
    SetCal(Calibration),
    /// Self-test of the crash report: crash on purpose (`kind` = one of [`crash`]; WATCHDOG =
    /// core0 stops, CORE1_STALL = core1 stops). The device restarts and reports it in HelloAck.
    CrashTest { kind: u8 },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DevMsg<'a> {
    HelloAck(DeviceInfo),
    Status(Status),
    CaptureStarted { tick_hz: u32, analog_period_ticks: u32 },
    CaptureStopped { tick: u64 },
    /// The calibration of `SetCal` is in the flash (read back and checked).
    CalSaved,
    /// DI change records. Use [`DevMsg::di_records`].
    DiBlock { base_tick: u64, raw: &'a [u8] },
    /// Equally spaced analog samples. Use [`DevMsg::analog_samples`].
    AnalogBlock { first_tick: u64, period_ticks: u32, raw: &'a [u8] },
    /// Capture is complete up to `tick`; `di` is the current DI level.
    Heartbeat { tick: u64, di: u8 },
    DoEvent { tick: u64, levels: u8 },
    DaEvent { tick: u64, ch: [u16; ANALOG_CHANNELS] },
    /// Rule `rule` fired at `tick` (the tick of the triggering DI record / AD sample).
    TriggerFired { rule: u8, tick: u64 },
    /// Waveform on DAC `ch` started / stopped (also at the end of the configured cycles) at `tick`.
    WaveEvent { tick: u64, ch: u8, on: bool },
    /// Sequence `slot` started at `tick` (its first event is at `tick + offset`).
    SeqPlayed { slot: u8, tick: u64 },
    Nack { cmd: u8, code: u8 },
    Log(&'a [u8]),
}

// ---- cursor helpers ------------------------------------------------------------

struct W<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl<'a> W<'a> {
    fn new(buf: &'a mut [u8]) -> Self {
        Self { buf, pos: 0 }
    }
    #[inline(always)]
    fn bytes(&mut self, b: &[u8]) -> Result<(), Error> {
        let end = self.pos + b.len();
        if end > self.buf.len() {
            return Err(Error::BufferFull);
        }
        // byte loop: `copy_from_slice` of a run-time length is a memcpy call (in flash on the
        // RP2040, and this runs for every message)
        for (d, &v) in self.buf[self.pos..end].iter_mut().zip(b) {
            *d = v;
            core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
        }
        self.pos = end;
        Ok(())
    }
    #[inline(always)]
    fn u8(&mut self, v: u8) -> Result<(), Error> {
        self.bytes(&[v])
    }
    #[inline(always)]
    fn u16(&mut self, v: u16) -> Result<(), Error> {
        self.bytes(&v.to_le_bytes())
    }
    #[inline(always)]
    fn u32(&mut self, v: u32) -> Result<(), Error> {
        self.bytes(&v.to_le_bytes())
    }
    #[inline(always)]
    fn u64(&mut self, v: u64) -> Result<(), Error> {
        self.bytes(&v.to_le_bytes())
    }
}

struct R<'a> {
    buf: &'a [u8],
}

impl<'a> R<'a> {
    fn take(&mut self, n: usize) -> Result<&'a [u8], Error> {
        if self.buf.len() < n {
            return Err(Error::Truncated);
        }
        let (a, b) = self.buf.split_at(n);
        self.buf = b;
        Ok(a)
    }
    fn u8(&mut self) -> Result<u8, Error> {
        Ok(self.take(1)?[0])
    }
    fn u16(&mut self) -> Result<u16, Error> {
        Ok(u16::from_le_bytes(self.take(2)?.try_into().unwrap()))
    }
    fn u32(&mut self) -> Result<u32, Error> {
        Ok(u32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }
    fn u64(&mut self) -> Result<u64, Error> {
        Ok(u64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }
    fn rest(&mut self) -> &'a [u8] {
        core::mem::take(&mut self.buf)
    }
}

// ---- host messages -------------------------------------------------------------

impl HostMsg {
    pub fn encode(&self, buf: &mut [u8]) -> Result<usize, Error> {
        let mut w = W::new(buf);
        match *self {
            HostMsg::Hello => w.u8(ty::HELLO)?,
            HostMsg::GetStatus => w.u8(ty::GET_STATUS)?,
            HostMsg::Start(c) => {
                w.u8(ty::START)?;
                w.u16(c.tick_div)?;
                w.u8(c.analog as u8)?;
            }
            HostMsg::Stop => w.u8(ty::STOP)?,
            HostMsg::SetDo { levels } => {
                w.u8(ty::SET_DO)?;
                w.u8(levels)?;
            }
            HostMsg::SetDa { ch, value } => {
                w.u8(ty::SET_DA)?;
                w.u8(ch)?;
                w.u16(value)?;
            }
            HostMsg::DiPull { up, down } => w.bytes(&[ty::DI_PULL, up, down])?,
            HostMsg::SetRule { idx, rule } => {
                w.u8(ty::SET_RULE)?;
                w.u8(idx)?;
                match rule {
                    None => w.u8(0)?,
                    Some(r) => {
                        w.u8(1)?;
                        w.rule(&r)?;
                    }
                }
            }
            HostMsg::Arm { mask } => {
                w.u8(ty::ARM)?;
                w.u16(mask)?;
            }
            HostMsg::SetWaveTable { ch, chunk, data } => {
                w.bytes(&[ty::SET_WAVE_TABLE, ch, chunk])?;
                for v in data {
                    w.u16(v)?;
                }
            }
            HostMsg::SetWave { ch, cfg } => {
                w.bytes(&[ty::SET_WAVE, ch])?;
                w.u32(cfg.phase_inc)?;
                w.u32(cfg.phase0)?;
                w.u32(cfg.cycles)?;
                w.u8(cfg.interp as u8)?;
            }
            HostMsg::Wave { ch, on } => w.bytes(&[ty::WAVE, ch, on as u8])?,
            HostMsg::DoConfig { open_drain } => w.bytes(&[ty::DO_CONFIG, open_drain])?,
            HostMsg::SetSeq { slot, len } => {
                w.bytes(&[ty::SET_SEQ, slot])?;
                w.u16(len)?;
            }
            HostMsg::SeqData { slot, index, n, ev } => {
                w.bytes(&[ty::SEQ_DATA, slot])?;
                w.u16(index)?;
                w.u8(n)?;
                for e in &ev[..(n as usize).min(SEQ_CHUNK)] {
                    w.u32(e.offset)?;
                    w.bytes(&[e.mask, e.levels])?;
                }
            }
            HostMsg::PlaySeq { slot } => w.bytes(&[ty::PLAY_SEQ, slot])?,
            HostMsg::Reboot { bootsel } => w.bytes(&[ty::REBOOT, bootsel as u8])?,
            HostMsg::SetCal(c) => {
                w.u8(ty::SET_CAL)?;
                w.bytes(&c.to_bytes())?;
            }
            HostMsg::CrashTest { kind } => w.bytes(&[ty::CRASH_TEST, kind])?,
        }
        Ok(w.pos)
    }

    pub fn decode(payload: &[u8]) -> Result<Self, Error> {
        let mut r = R { buf: payload };
        let t = r.u8()?;
        Ok(match t {
            ty::HELLO => HostMsg::Hello,
            ty::GET_STATUS => HostMsg::GetStatus,
            ty::START => {
                let c = CaptureConfig { tick_div: r.u16()?, analog: r.bool()? };
                if !crate::TICK_DIVIDERS.contains(&c.tick_div) {
                    return Err(Error::Invalid);
                }
                HostMsg::Start(c)
            }
            ty::STOP => HostMsg::Stop,
            ty::SET_DO => HostMsg::SetDo { levels: r.u8()? & DO_MASK },
            ty::SET_DA => HostMsg::SetDa { ch: r.da_ch()?, value: r.u16()? },
            ty::DI_PULL => {
                let (up, down) = (r.u8()?, r.u8()?);
                if up & down != 0 {
                    return Err(Error::Invalid);
                }
                HostMsg::DiPull { up, down }
            }
            ty::SET_RULE => {
                let idx = r.u8()?;
                let rule = match r.u8()? {
                    0 => None,
                    1 => Some(r.rule()?),
                    _ => return Err(Error::Invalid),
                };
                HostMsg::SetRule { idx, rule }
            }
            ty::ARM => HostMsg::Arm { mask: r.u16()? },
            ty::SET_WAVE_TABLE => {
                let ch = r.da_ch()?;
                let chunk = r.u8()?;
                if chunk as usize >= WAVE_CHUNKS {
                    return Err(Error::Invalid);
                }
                let mut data = [0u16; WAVE_CHUNK];
                for v in &mut data {
                    *v = r.u16()?;
                }
                HostMsg::SetWaveTable { ch, chunk, data }
            }
            ty::SET_WAVE => HostMsg::SetWave {
                ch: r.da_ch()?,
                cfg: WaveCfg { phase_inc: r.u32()?, phase0: r.u32()?, cycles: r.u32()?, interp: r.bool()? },
            },
            ty::WAVE => HostMsg::Wave { ch: r.da_ch()?, on: r.bool()? },
            ty::DO_CONFIG => HostMsg::DoConfig { open_drain: r.u8()? & DO_MASK },
            ty::SET_SEQ => {
                let slot = r.seq_slot()?;
                let len = r.u16()?;
                if len as usize > MAX_SEQ_EVENTS {
                    return Err(Error::Invalid);
                }
                HostMsg::SetSeq { slot, len }
            }
            ty::SEQ_DATA => {
                let slot = r.seq_slot()?;
                let index = r.u16()?;
                let n = r.u8()?;
                if n as usize > SEQ_CHUNK || index as usize + n as usize > MAX_SEQ_EVENTS {
                    return Err(Error::Invalid);
                }
                let mut ev = [SeqEv::default(); SEQ_CHUNK];
                for e in &mut ev[..n as usize] {
                    *e = SeqEv { offset: r.u32()?, mask: r.u8()? & DO_MASK, levels: r.u8()? & DO_MASK };
                }
                HostMsg::SeqData { slot, index, n, ev }
            }
            ty::PLAY_SEQ => HostMsg::PlaySeq { slot: r.seq_slot()? },
            ty::REBOOT => HostMsg::Reboot { bootsel: r.bool()? },
            ty::SET_CAL => HostMsg::SetCal(r.cal()?),
            ty::CRASH_TEST => HostMsg::CrashTest { kind: r.u8()? },
            other => return Err(Error::UnknownType(other)),
        })
    }
}

// ---- trigger rule encoding -------------------------------------------------------
//
// event:  kind u8 + params
//   1 DiEdge    ch u8, edge u8 (0 rising, 1 falling, 2 both)
//   2 DiPattern mask u8, value u8
//   3 DiPulse   ch u8, high u8, min u32, max u32
//   4 AdCross   ch u8, rising u8, level u16, hyst u16
//   5 AdWindow  ch u8, enter u8, lo u16, hi u16
// then qual_mask u8, qual_value u8, once u8, holdoff u32, n u8,
// n × step: offset u32, kind u8 (1 DO: mask u8, levels u8 / 2 DA: ch u8, value u16)

impl W<'_> {
    fn rule(&mut self, r: &Rule) -> Result<(), Error> {
        match r.event {
            Event::DiEdge { ch, edge } => {
                self.bytes(&[1, ch, match edge { Edge::Rising => 0, Edge::Falling => 1, Edge::Both => 2 }])?
            }
            Event::DiPattern { mask, value } => self.bytes(&[2, mask, value])?,
            Event::DiPulse { ch, high, min, max } => {
                self.bytes(&[3, ch, high as u8])?;
                self.u32(min)?;
                self.u32(max)?;
            }
            Event::AdCross { ch, rising, level, hyst } => {
                self.bytes(&[4, ch, rising as u8])?;
                self.u16(level)?;
                self.u16(hyst)?;
            }
            Event::AdWindow { ch, enter, lo, hi } => {
                self.bytes(&[5, ch, enter as u8])?;
                self.u16(lo)?;
                self.u16(hi)?;
            }
            Event::UartMatch { ch, invert, parity, bit_x256, pattern, len } => {
                self.bytes(&[6, ch, invert as u8, parity as u8])?;
                self.u32(bit_x256)?;
                let n = (len as usize).min(MAX_PATTERN);
                self.u8(n as u8)?;
                self.bytes(&pattern[..n])?;
            }
            Event::SpiMatch { cs, sck, mosi, cpol, cpha, msb_first, pattern, len } => {
                let flags = cpol as u8 | (cpha as u8) << 1 | (msb_first as u8) << 2;
                let n = (len as usize).min(MAX_PATTERN);
                self.bytes(&[7, cs, sck, mosi, flags, n as u8])?;
                self.bytes(&pattern[..n])?;
            }
            Event::I2cMatch { scl, sda, pattern, len } => {
                let n = (len as usize).min(MAX_PATTERN);
                self.bytes(&[8, scl, sda, n as u8])?;
                self.bytes(&pattern[..n])?;
            }
        }
        self.bytes(&[r.qual_mask, r.qual_value, r.once as u8])?;
        self.u32(r.holdoff)?;
        self.u8(r.n_steps)?;
        for s in r.steps() {
            self.u32(s.offset)?;
            match s.action {
                Action::Do { mask, levels } => self.bytes(&[1, mask, levels])?,
                Action::Da { ch, value } => {
                    self.bytes(&[2, ch])?;
                    self.u16(value)?;
                }
                Action::Wave { ch, on } => self.bytes(&[3, ch, on as u8])?,
                Action::Seq { slot } => self.bytes(&[4, slot])?,
            }
        }
        Ok(())
    }
}

impl R<'_> {
    fn pattern(&mut self) -> Result<([u8; MAX_PATTERN], u8), Error> {
        let len = self.u8()?;
        if len as usize > MAX_PATTERN {
            return Err(Error::Invalid);
        }
        let mut p = [0u8; MAX_PATTERN];
        p[..len as usize].copy_from_slice(self.take(len as usize)?);
        Ok((p, len))
    }

    fn seq_slot(&mut self) -> Result<u8, Error> {
        let s = self.u8()?;
        if s as usize >= MAX_SEQ_SLOTS {
            return Err(Error::Invalid);
        }
        Ok(s)
    }

    fn da_ch(&mut self) -> Result<u8, Error> {
        let ch = self.u8()?;
        if ch as usize >= ANALOG_CHANNELS {
            return Err(Error::Invalid);
        }
        Ok(ch)
    }

    fn crash(&mut self) -> Result<CrashInfo, Error> {
        let (kind, core) = (self.u8()?, self.u8()?);
        let (pc, lr, uptime_ms) = (self.u32()?, self.u32()?, self.u32()?);
        let n = self.u8()? as usize;
        if n > CRASH_MSG {
            return Err(Error::Invalid);
        }
        let mut msg = [0u8; CRASH_MSG];
        msg[..n].copy_from_slice(self.take(n)?);
        Ok(CrashInfo { kind, core, pc, lr, uptime_ms, msg_len: n as u8, msg })
    }

    fn cal(&mut self) -> Result<Calibration, Error> {
        Ok(Calibration::from_bytes(self.take(Calibration::BYTES)?.try_into().unwrap()))
    }

    fn bool(&mut self) -> Result<bool, Error> {
        match self.u8()? {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(Error::Invalid),
        }
    }

    fn rule(&mut self) -> Result<Rule, Error> {
        let event = match self.u8()? {
            1 => {
                let ch = self.u8()?;
                let edge = match self.u8()? {
                    0 => Edge::Rising,
                    1 => Edge::Falling,
                    2 => Edge::Both,
                    _ => return Err(Error::Invalid),
                };
                Event::DiEdge { ch, edge }
            }
            2 => Event::DiPattern { mask: self.u8()?, value: self.u8()? },
            3 => Event::DiPulse { ch: self.u8()?, high: self.bool()?, min: self.u32()?, max: self.u32()? },
            4 => Event::AdCross { ch: self.u8()?, rising: self.bool()?, level: self.u16()?, hyst: self.u16()? },
            5 => Event::AdWindow { ch: self.u8()?, enter: self.bool()?, lo: self.u16()?, hi: self.u16()? },
            6 => {
                let ch = self.u8()?;
                let invert = self.bool()?;
                let parity = self.bool()?;
                let bit_x256 = self.u32()?;
                let len = self.u8()?;
                if len as usize > MAX_PATTERN {
                    return Err(Error::Invalid);
                }
                let mut pattern = [0u8; MAX_PATTERN];
                pattern[..len as usize].copy_from_slice(self.take(len as usize)?);
                Event::UartMatch { ch, invert, parity, bit_x256, pattern, len }
            }
            7 => {
                let (cs, sck, mosi, flags) = (self.u8()?, self.u8()?, self.u8()?, self.u8()?);
                let (pattern, len) = self.pattern()?;
                let cs = if cs == NO_PIN { NO_PIN } else { cs };
                Event::SpiMatch {
                    cs,
                    sck,
                    mosi,
                    cpol: flags & 1 != 0,
                    cpha: flags & 2 != 0,
                    msb_first: flags & 4 != 0,
                    pattern,
                    len,
                }
            }
            8 => {
                let (scl, sda) = (self.u8()?, self.u8()?);
                let (pattern, len) = self.pattern()?;
                Event::I2cMatch { scl, sda, pattern, len }
            }
            _ => return Err(Error::Invalid),
        };
        let mut r = Rule::new(event);
        r.qual_mask = self.u8()?;
        r.qual_value = self.u8()?;
        r.once = self.bool()?;
        r.holdoff = self.u32()?;
        let n = self.u8()?;
        if n as usize > MAX_STEPS {
            return Err(Error::Invalid);
        }
        for _ in 0..n {
            let offset = self.u32()?;
            let action = match self.u8()? {
                1 => Action::Do { mask: self.u8()?, levels: self.u8()? },
                2 => Action::Da { ch: self.u8()?, value: self.u16()? },
                3 => Action::Wave { ch: self.u8()?, on: self.bool()? },
                4 => Action::Seq { slot: self.u8()? },
                _ => return Err(Error::Invalid),
            };
            r.push_step(offset, action);
        }
        if !r.is_valid() {
            return Err(Error::Invalid);
        }
        Ok(r)
    }
}

// ---- device messages -----------------------------------------------------------

impl<'a> DevMsg<'a> {
    #[cfg_attr(all(target_arch = "arm", target_os = "none"), unsafe(link_section = ".data.ram_func"))]
    pub fn encode(&self, buf: &mut [u8]) -> Result<usize, Error> {
        let mut w = W::new(buf);
        match *self {
            DevMsg::HelloAck(i) => {
                w.u8(ty::HELLO_ACK)?;
                w.u16(i.protocol)?;
                w.u16(i.firmware)?;
                w.u16(i.fpga)?;
                w.u32(i.base_tick_hz)?;
                w.u8(i.mode)?;
                w.bytes(&i.board_id)?;
                match i.cal {
                    None => w.u8(0)?,
                    Some(c) => {
                        w.u8(1)?;
                        w.bytes(&c.to_bytes())?;
                    }
                }
                match i.crash {
                    None => w.u8(0)?,
                    Some(c) => {
                        w.bytes(&[1, c.kind, c.core])?;
                        w.u32(c.pc)?;
                        w.u32(c.lr)?;
                        w.u32(c.uptime_ms)?;
                        let m = c.message();
                        w.u8(m.len() as u8)?;
                        w.bytes(m)?;
                    }
                }
            }
            DevMsg::CalSaved => w.u8(ty::CAL_SAVED)?,
            DevMsg::Status(s) => {
                w.u8(ty::STATUS)?;
                w.u8(s.running as u8)?;
                w.u8(s.overflow)?;
                w.u32(s.dropped_di)?;
                w.u32(s.dropped_analog)?;
                w.u8(s.di)?;
                w.u32(s.an_frames)?;
                w.u32(s.miso[0])?;
                w.u32(s.miso[1])?;
                w.u16(s.armed)?;
                w.u32(s.late)?;
            }
            DevMsg::CaptureStarted { tick_hz, analog_period_ticks } => {
                w.u8(ty::CAPTURE_STARTED)?;
                w.u32(tick_hz)?;
                w.u32(analog_period_ticks)?;
            }
            DevMsg::CaptureStopped { tick } => {
                w.u8(ty::CAPTURE_STOPPED)?;
                w.u64(tick)?;
            }
            DevMsg::DiBlock { base_tick, raw } => {
                if raw.len() % 4 != 0 {
                    return Err(Error::Invalid);
                }
                w.u8(ty::DI_BLOCK)?;
                w.u64(base_tick)?;
                w.bytes(raw)?;
            }
            DevMsg::AnalogBlock { first_tick, period_ticks, raw } => {
                if raw.len() % ANALOG_SAMPLE_BYTES != 0 {
                    return Err(Error::Invalid);
                }
                w.u8(ty::ANALOG_BLOCK)?;
                w.u64(first_tick)?;
                w.u32(period_ticks)?;
                w.bytes(raw)?;
            }
            DevMsg::Heartbeat { tick, di } => {
                w.u8(ty::HEARTBEAT)?;
                w.u64(tick)?;
                w.u8(di)?;
            }
            DevMsg::DoEvent { tick, levels } => {
                w.u8(ty::DO_EVENT)?;
                w.u64(tick)?;
                w.u8(levels)?;
            }
            DevMsg::DaEvent { tick, ch } => {
                w.u8(ty::DA_EVENT)?;
                w.u64(tick)?;
                for v in ch {
                    w.u16(v)?;
                }
            }
            DevMsg::TriggerFired { rule, tick } => {
                w.u8(ty::TRIGGER_FIRED)?;
                w.u8(rule)?;
                w.u64(tick)?;
            }
            DevMsg::WaveEvent { tick, ch, on } => {
                w.u8(ty::WAVE_EVENT)?;
                w.u64(tick)?;
                w.bytes(&[ch, on as u8])?;
            }
            DevMsg::SeqPlayed { slot, tick } => {
                w.bytes(&[ty::SEQ_PLAYED, slot])?;
                w.u64(tick)?;
            }
            DevMsg::Nack { cmd, code } => {
                w.u8(ty::NACK)?;
                w.u8(cmd)?;
                w.u8(code)?;
            }
            DevMsg::Log(text) => {
                w.u8(ty::LOG)?;
                w.bytes(text)?;
            }
        }
        Ok(w.pos)
    }

    pub fn decode(payload: &'a [u8]) -> Result<Self, Error> {
        let mut r = R { buf: payload };
        let t = r.u8()?;
        Ok(match t {
            ty::HELLO_ACK => DevMsg::HelloAck(DeviceInfo {
                protocol: r.u16()?,
                firmware: r.u16()?,
                fpga: r.u16()?,
                base_tick_hz: r.u32()?,
                mode: r.u8()?,
                board_id: r.take(8)?.try_into().unwrap(),
                cal: if r.bool()? { Some(r.cal()?) } else { None },
                crash: if r.bool()? { Some(r.crash()?) } else { None },
            }),
            ty::CAL_SAVED => DevMsg::CalSaved,
            ty::STATUS => DevMsg::Status(Status {
                running: r.u8()? != 0,
                overflow: r.u8()?,
                dropped_di: r.u32()?,
                dropped_analog: r.u32()?,
                di: r.u8()?,
                an_frames: r.u32()?,
                miso: [r.u32()?, r.u32()?],
                armed: r.u16()?,
                late: r.u32()?,
            }),
            ty::CAPTURE_STARTED => {
                DevMsg::CaptureStarted { tick_hz: r.u32()?, analog_period_ticks: r.u32()? }
            }
            ty::CAPTURE_STOPPED => DevMsg::CaptureStopped { tick: r.u64()? },
            ty::DI_BLOCK => {
                let base_tick = r.u64()?;
                let raw = r.rest();
                if raw.len() % 4 != 0 {
                    return Err(Error::Truncated);
                }
                DevMsg::DiBlock { base_tick, raw }
            }
            ty::ANALOG_BLOCK => {
                let first_tick = r.u64()?;
                let period_ticks = r.u32()?;
                let raw = r.rest();
                if raw.len() % ANALOG_SAMPLE_BYTES != 0 {
                    return Err(Error::Truncated);
                }
                DevMsg::AnalogBlock { first_tick, period_ticks, raw }
            }
            ty::HEARTBEAT => DevMsg::Heartbeat { tick: r.u64()?, di: r.u8()? },
            ty::DO_EVENT => DevMsg::DoEvent { tick: r.u64()?, levels: r.u8()? },
            ty::DA_EVENT => DevMsg::DaEvent { tick: r.u64()?, ch: [r.u16()?, r.u16()?] },
            ty::TRIGGER_FIRED => DevMsg::TriggerFired { rule: r.u8()?, tick: r.u64()? },
            ty::WAVE_EVENT => DevMsg::WaveEvent { tick: r.u64()?, ch: r.u8()?, on: r.bool()? },
            ty::SEQ_PLAYED => DevMsg::SeqPlayed { slot: r.u8()?, tick: r.u64()? },
            ty::NACK => DevMsg::Nack { cmd: r.u8()?, code: r.u8()? },
            ty::LOG => DevMsg::Log(r.rest()),
            other => return Err(Error::UnknownType(other)),
        })
    }

    /// Iterate `(tick, di_levels)` of a [`DevMsg::DiBlock`]. Empty for other messages.
    pub fn di_records(&self) -> impl Iterator<Item = (u64, u8)> + 'a {
        let (base, raw): (u64, &'a [u8]) = match *self {
            DevMsg::DiBlock { base_tick, raw } => (base_tick, raw),
            _ => (0, &[]),
        };
        raw.chunks_exact(4).map(move |c| {
            let v = u32::from_le_bytes([c[0], c[1], c[2], c[3]]);
            (base + (v >> 8) as u64, v as u8)
        })
    }

    /// Iterate `(tick, [ch0, ch1])` of a [`DevMsg::AnalogBlock`]. Empty for other messages.
    pub fn analog_samples(&self) -> impl Iterator<Item = (u64, [u16; ANALOG_CHANNELS])> + 'a {
        let (first, period, raw): (u64, u64, &'a [u8]) = match *self {
            DevMsg::AnalogBlock { first_tick, period_ticks, raw } => {
                (first_tick, period_ticks as u64, raw)
            }
            _ => (0, 0, &[]),
        };
        raw.chunks_exact(ANALOG_SAMPLE_BYTES).enumerate().map(move |(i, c)| {
            (
                first + i as u64 * period,
                [u16::from_le_bytes([c[0], c[1]]), u16::from_le_bytes([c[2], c[3]])],
            )
        })
    }
}

/// Packs one DI record for a [`DevMsg::DiBlock`]. `delta` = tick - base_tick, must be < 2^24.
pub const fn di_record(delta: u32, levels: u8) -> [u8; 4] {
    ((delta << 8) | levels as u32).to_le_bytes()
}

/// Incrementally builds a DI block payload in a caller buffer (firmware side, zero copy).
pub struct DiBlockBuilder<'b> {
    buf: &'b mut [u8],
    base_tick: u64,
    len: usize,
}

impl<'b> DiBlockBuilder<'b> {
    /// `buf` must hold at least `DI_BLOCK_HEADER + 4` bytes.
    pub fn new(buf: &'b mut [u8], base_tick: u64) -> Self {
        buf[0] = ty::DI_BLOCK;
        buf[1..9].copy_from_slice(&base_tick.to_le_bytes());
        let cap = buf.len().min(MAX_PAYLOAD);
        let buf = &mut buf[..cap];
        Self { buf, base_tick, len: DI_BLOCK_HEADER }
    }

    pub fn base_tick(&self) -> u64 {
        self.base_tick
    }

    pub fn is_empty(&self) -> bool {
        self.len == DI_BLOCK_HEADER
    }

    /// Returns false (and stores nothing) if the block is full or `tick` is out of range.
    pub fn push(&mut self, tick: u64, levels: u8) -> bool {
        let Some(delta) = tick.checked_sub(self.base_tick) else { return false };
        if delta > crate::tick::TICK24_MASK || self.len + 4 > self.buf.len() {
            return false;
        }
        self.buf[self.len..self.len + 4].copy_from_slice(&di_record(delta as u32, levels));
        self.len += 4;
        true
    }

    /// Finished payload.
    pub fn payload(&self) -> &[u8] {
        &self.buf[..self.len]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn host_roundtrip() {
        let msgs = [
            HostMsg::Hello,
            HostMsg::GetStatus,
            HostMsg::Start(CaptureConfig { tick_div: 5, analog: true }),
            HostMsg::Stop,
            HostMsg::SetDo { levels: 0x55 },
            HostMsg::SetDa { ch: 1, value: 0xFEDC },
            HostMsg::DiPull { up: 0x80, down: 0x0F },
            HostMsg::SetWaveTable { ch: 1, chunk: 3, data: core::array::from_fn(|i| i as u16 * 1000) },
            HostMsg::SetWave { ch: 0, cfg: WaveCfg { phase_inc: 0x0123_4567, phase0: 9, cycles: 5, interp: true } },
            HostMsg::Wave { ch: 1, on: true },
            HostMsg::DoConfig { open_drain: 0b0110000 },
            HostMsg::SetSeq { slot: 3, len: 1024 },
            HostMsg::SeqData {
                slot: 2,
                index: 992,
                n: 32,
                ev: core::array::from_fn(|i| SeqEv { offset: i as u32 * 7, mask: DO_MASK, levels: (i as u8).wrapping_mul(37) }),
            },
            HostMsg::PlaySeq { slot: 1 },
            HostMsg::Reboot { bootsel: true },
            HostMsg::SetCal(test_cal()),
            HostMsg::CrashTest { kind: crash::HARD_FAULT },
            HostMsg::SetRule { idx: 3, rule: None },
            HostMsg::SetRule { idx: 0, rule: Some(full_rule()) },
            HostMsg::Arm { mask: 0x8001 },
        ];
        let mut buf = [0u8; 256];
        for m in msgs {
            let n = m.encode(&mut buf).unwrap();
            assert_eq!(HostMsg::decode(&buf[..n]).unwrap(), m);
        }
    }

    fn test_cal() -> Calibration {
        Calibration {
            ad: [CalLine { gain_micro: 1_012_345, offset_uv: -4_321 }, CalLine { gain_micro: 987_654, offset_uv: 12 }],
            da: [CalLine { gain_micro: i32::MAX, offset_uv: i32::MIN }, CalLine::IDENTITY],
        }
    }

    fn full_rule() -> Rule {
        let mut r = Rule::new(Event::DiPulse { ch: 7, high: false, min: 100, max: 0xFFFF_FFFF });
        r.qual_mask = 0x0F;
        r.qual_value = 0x05;
        r.once = true;
        r.holdoff = 12_345;
        for k in 0..MAX_STEPS as u32 {
            let a = if k % 2 == 0 {
                Action::Do { mask: DO_MASK, levels: 0x80 | k as u8 }
            } else if k % 4 == 1 {
                Action::Da { ch: 1, value: 0xFFFF }
            } else {
                Action::Wave { ch: 0, on: true }
            };
            assert!(r.push_step(3000 + k, a));
        }
        r
    }

    #[test]
    fn all_trigger_events_roundtrip() {
        let events = [
            Event::DiEdge { ch: 0, edge: Edge::Falling },
            Event::DiPattern { mask: 0xF0, value: 0xA0 },
            Event::AdCross { ch: 1, rising: false, level: 30_000, hyst: 500 },
            Event::AdWindow { ch: 0, enter: true, lo: 100, hi: 200 },
            Event::UartMatch {
                ch: 7,
                invert: true,
                parity: true,
                bit_x256: 22_222,
                pattern: core::array::from_fn(|i| i as u8 * 3),
                len: 16,
            },
            Event::SpiMatch {
                cs: NO_PIN,
                sck: 1,
                mosi: 2,
                cpol: true,
                cpha: false,
                msb_first: true,
                pattern: core::array::from_fn(|i| if i < 3 { i as u8 } else { 0 }),
                len: 3,
            },
            Event::I2cMatch { scl: 4, sda: 5, pattern: core::array::from_fn(|i| if i < 2 { 0xA0 + i as u8 } else { 0 }), len: 2 },
        ];
        let mut buf = [0u8; 256];
        for ev in events {
            let m = HostMsg::SetRule { idx: 1, rule: Some(Rule::new(ev)) };
            let n = m.encode(&mut buf).unwrap();
            assert_eq!(HostMsg::decode(&buf[..n]).unwrap(), m);
        }
        // the largest command still fits a small buffer
        let n = HostMsg::SetRule { idx: 0, rule: Some(full_rule()) }.encode(&mut buf).unwrap();
        assert!(n <= 128, "{n}");
        // out-of-range channel is rejected on decode
        let bad = HostMsg::SetRule { idx: 0, rule: Some(Rule::new(Event::DiEdge { ch: 9, edge: Edge::Both })) };
        let n = bad.encode(&mut buf).unwrap();
        assert_eq!(HostMsg::decode(&buf[..n]), Err(Error::Invalid));
    }

    /// The firmware encodes replies into 256 bytes: the largest HelloAck must fit.
    #[test]
    fn largest_hello_ack_fits_256() {
        let m = DevMsg::HelloAck(DeviceInfo {
            protocol: 1,
            firmware: 2,
            fpga: 3,
            base_tick_hz: 4,
            mode: 5,
            board_id: [6; 8],
            cal: Some(test_cal()),
            crash: Some(CrashInfo { kind: 1, core: 1, pc: 1, lr: 1, uptime_ms: 1, msg_len: CRASH_MSG as u8, msg: [b'x'; CRASH_MSG] }),
        });
        let mut buf = [0u8; 256];
        let n = m.encode(&mut buf).unwrap();
        assert_eq!(DevMsg::decode(&buf[..n]).unwrap(), m);
    }

    #[test]
    fn invalid_divider_rejected() {
        let mut buf = [0u8; 16];
        let n = HostMsg::Start(CaptureConfig { tick_div: 3, analog: false })
            .encode(&mut buf)
            .unwrap();
        assert_eq!(HostMsg::decode(&buf[..n]), Err(Error::Invalid));
    }

    #[test]
    fn di_block_builder_and_iter() {
        let mut buf = [0u8; MAX_PAYLOAD];
        let mut b = DiBlockBuilder::new(&mut buf, 1_000_000);
        assert!(b.push(1_000_000, 0x01));
        assert!(b.push(1_000_010, 0x03));
        assert!(!b.push(999_999, 0x00));
        assert!(!b.push(1_000_000 + (1 << 24), 0x00));
        let payload = b.payload();
        let m = DevMsg::decode(payload).unwrap();
        let recs: [(u64, u8); 2] = {
            let mut it = m.di_records();
            [it.next().unwrap(), it.next().unwrap()]
        };
        assert_eq!(recs, [(1_000_000, 0x01), (1_000_010, 0x03)]);
    }

    #[test]
    fn di_block_capacity() {
        let mut buf = [0u8; MAX_PAYLOAD];
        let mut b = DiBlockBuilder::new(&mut buf, 0);
        let mut n = 0;
        while b.push(n as u64, 0) {
            n += 1;
        }
        assert_eq!(n, DI_BLOCK_MAX_RECORDS);
    }

    #[test]
    fn dev_roundtrip() {
        let raw_di = [di_record(5, 0xAA), di_record(9, 0x55)].concat();
        let raw_an = [1u8, 0, 2, 0, 3, 0, 4, 0];
        let msgs = [
            DevMsg::HelloAck(DeviceInfo {
                protocol: 1,
                firmware: 2,
                fpga: 0x100,
                base_tick_hz: 10_000_000,
                mode: mode::FAST_DI,
                board_id: [1, 2, 3, 4, 5, 6, 7, 8],
                cal: None,
                crash: None,
            }),
            DevMsg::HelloAck(DeviceInfo {
                protocol: 1,
                firmware: 2,
                fpga: 0x100,
                base_tick_hz: 10_000_000,
                mode: 0,
                board_id: [8; 8],
                cal: Some(test_cal()),
                crash: Some(CrashInfo {
                    kind: crash::PANIC,
                    core: 1,
                    pc: 0x1000_1234,
                    lr: 0x2000_0001,
                    uptime_ms: 123_456,
                    msg_len: 5,
                    msg: core::array::from_fn(|i| if i < 5 { b"panic"[i] } else { 0 }),
                }),
            }),
            DevMsg::CalSaved,
            DevMsg::Status(Status {
                running: true,
                overflow: 3,
                dropped_di: 7,
                dropped_analog: 9,
                di: 0xA5,
                an_frames: 123_456,
                miso: [0x1234_5678, 0x9ABC_DEF0],
                armed: 0xA005,
                late: 3,
            }),
            DevMsg::TriggerFired { rule: 2, tick: 1 << 33 },
            DevMsg::CaptureStarted { tick_hz: 1_000_000, analog_period_ticks: 20 },
            DevMsg::CaptureStopped { tick: 123 },
            DevMsg::DiBlock { base_tick: 1 << 40, raw: &raw_di },
            DevMsg::AnalogBlock { first_tick: 77, period_ticks: 200, raw: &raw_an },
            DevMsg::Heartbeat { tick: 99, di: 0x0F },
            DevMsg::DoEvent { tick: 5, levels: 0xFF },
            DevMsg::DaEvent { tick: 6, ch: [1, 2] },
            DevMsg::WaveEvent { tick: 7, ch: 1, on: false },
            DevMsg::SeqPlayed { slot: 3, tick: 1 << 40 },
            DevMsg::Nack { cmd: 0x10, code: nack::BAD_ARGUMENT },
            DevMsg::Log(b"hi"),
        ];
        let mut buf = [0u8; 256];
        for m in msgs {
            let n = m.encode(&mut buf).unwrap();
            assert_eq!(DevMsg::decode(&buf[..n]).unwrap(), m);
        }
        let m = DevMsg::AnalogBlock { first_tick: 77, period_ticks: 200, raw: &raw_an };
        let mut it = m.analog_samples();
        assert_eq!(it.next(), Some((77, [1, 2])));
        assert_eq!(it.next(), Some((277, [3, 4])));
        assert_eq!(it.next(), None);
    }
}
