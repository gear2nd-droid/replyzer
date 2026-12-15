//! Trigger → action engine (shared by the firmware, the demo device and tests).
//!
//! A [`Rule`] watches one [`Event`] on the DI or AD stream, optionally qualified by a DI level
//! pattern, and when it fires schedules its [`Step`]s at `trigger tick + offset`. Because the
//! trigger tick comes from the hardware timestamp, the output timing is exact as long as the
//! offset is longer than the firmware's processing latency ([`MIN_ACTION_DELAY_US`]); otherwise the
//! step is output as soon as possible and counted as late.
//!
//! - OR of conditions = several rules with the same action.
//! - AND with a DI level = the qualifier (`qual_mask` / `qual_value`).

use crate::{ANALOG_CHANNELS, DI_CHANNELS};

pub const MAX_RULES: usize = 16;
/// Bit n = rule n (armed rules, `HostMsg::Arm`).
pub type RuleMask = u16;
pub const MAX_STEPS: usize = 8;
/// Recommended minimum offset between a trigger and its first output.
pub const MIN_ACTION_DELAY_US: u32 = 300;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Edge {
    Rising,
    Falling,
    Both,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    /// Edge on DI `ch`.
    DiEdge { ch: u8, edge: Edge },
    /// DI levels become `levels & mask == value` (fires on entering the pattern).
    DiPattern { mask: u8, value: u8 },
    /// A pulse on DI `ch` (`high` = high pulse) whose width in ticks is within `min..=max`.
    /// Fires at the end of the pulse.
    DiPulse { ch: u8, high: bool, min: u32, max: u32 },
    /// AD `ch` crosses `level` (`rising` or falling). Re-armed after moving `hyst` back.
    AdCross { ch: u8, rising: bool, level: u16, hyst: u16 },
    /// AD `ch` enters (`enter`) or leaves the window `lo..=hi`.
    AdWindow { ch: u8, enter: bool, lo: u16, hi: u16 },
    /// UART on DI `ch` (8 data bits, optional parity bit, 1 stop bit) received `pattern[..len]`.
    /// `bit_x256` = bit time in 1/256 ticks. Fires at the middle of the last stop bit.
    UartMatch { ch: u8, invert: bool, parity: bool, bit_x256: u32, pattern: [u8; MAX_PATTERN], len: u8 },
    /// SPI (MOSI) bytes `pattern[..len]`, bit alignment reset when CS goes low (`cs` = [`NO_PIN`]
    /// for no CS). Fires on the sampling edge of the last bit.
    SpiMatch { cs: u8, sck: u8, mosi: u8, cpol: bool, cpha: bool, msb_first: bool, pattern: [u8; MAX_PATTERN], len: u8 },
    /// I2C bytes since the last START (the address byte included, e.g. `[0xA0, 0x00]`).
    /// Fires on the SCL rising edge of the ACK bit of the last byte.
    I2cMatch { scl: u8, sda: u8, pattern: [u8; MAX_PATTERN], len: u8 },
}

/// "No pin" for an optional pin (SPI CS).
pub const NO_PIN: u8 = 0xFF;

/// Longest byte pattern of [`Event::UartMatch`].
pub const MAX_PATTERN: usize = 16;


#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// Set DO bits in `mask` to `levels` (other bits keep their state).
    Do { mask: u8, levels: u8 },
    /// Set DA `ch` (stops its waveform).
    Da { ch: u8, value: u16 },
    /// Start / stop the waveform on DA `ch` (see [`crate::wave`]).
    Wave { ch: u8, on: bool },
    /// Play DO sequence `slot` (a UART / SPI / I2C message, see [`crate::seq`]).
    Seq { slot: u8 },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Step {
    /// Ticks after the trigger tick.
    pub offset: u32,
    pub action: Action,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rule {
    pub event: Event,
    /// DI levels that must hold when the event happens (`mask` 0 = no condition).
    pub qual_mask: u8,
    pub qual_value: u8,
    /// Disarm after the first fire (otherwise re-arm automatically).
    pub once: bool,
    /// Minimum ticks between two fires.
    pub holdoff: u32,
    pub steps: [Step; MAX_STEPS],
    pub n_steps: u8,
}

impl Rule {
    pub fn new(event: Event) -> Self {
        Self {
            event,
            qual_mask: 0,
            qual_value: 0,
            once: false,
            holdoff: 0,
            steps: [Step { offset: 0, action: Action::Do { mask: 0, levels: 0 } }; MAX_STEPS],
            n_steps: 0,
        }
    }

    pub fn steps(&self) -> &[Step] {
        &self.steps[..(self.n_steps as usize).min(MAX_STEPS)]
    }

    /// Appends a step; false if full.
    pub fn push_step(&mut self, offset: u32, action: Action) -> bool {
        let n = self.n_steps as usize;
        if n >= MAX_STEPS {
            return false;
        }
        self.steps[n] = Step { offset, action };
        self.n_steps += 1;
        true
    }

    /// Range checks for values coming from the wire.
    pub fn is_valid(&self) -> bool {
        let di = |ch: u8| (ch as usize) < DI_CHANNELS;
        let ad = |ch: u8| (ch as usize) < ANALOG_CHANNELS;
        let ev_ok = match self.event {
            Event::DiEdge { ch, .. } => di(ch),
            Event::DiPattern { mask, .. } => mask != 0,
            Event::DiPulse { ch, min, max, .. } => di(ch) && min <= max,
            Event::AdCross { ch, .. } => ad(ch),
            Event::AdWindow { ch, lo, hi, .. } => ad(ch) && lo <= hi,
            Event::UartMatch { ch, bit_x256, len, .. } => {
                di(ch) && (1..=MAX_PATTERN as u8).contains(&len) && bit_x256 >= 4 * 256
            }
            Event::SpiMatch { cs, sck, mosi, len, .. } => {
                (cs == NO_PIN || di(cs)) && di(sck) && di(mosi) && (1..=MAX_PATTERN as u8).contains(&len)
            }
            Event::I2cMatch { scl, sda, len, .. } => di(scl) && di(sda) && (1..=MAX_PATTERN as u8).contains(&len),
        };
        let steps_ok = self.n_steps as usize <= MAX_STEPS
            && self.steps().iter().all(|s| match s.action {
                Action::Do { .. } => true,
                Action::Da { ch, .. } | Action::Wave { ch, .. } => ad(ch),
                Action::Seq { slot } => (slot as usize) < crate::seq::MAX_SEQ_SLOTS,
            });
        ev_ok && steps_ok
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct RuleState {
    /// AD: the first sample has been seen.
    ad_init: bool,
    /// AdCross: armed (signal was on the far side of the hysteresis). AdWindow: inside.
    ad_flag: bool,
    last_fire: Option<u64>,
    uart: UartRx,
    /// SPI / I2C receivers (bit position, byte, history)
    bus: BusRx,
}

/// Received bytes and the match against a pattern (shared by the bus receivers).
#[derive(Debug, Clone, Copy, Default)]
struct History {
    hist: [u8; MAX_PATTERN],
    /// Where the next byte goes.
    pos: u8,
    /// Bytes held (up to MAX_PATTERN).
    filled: u8,
}

impl History {
    const NEW: History = History { hist: [0; MAX_PATTERN], pos: 0, filled: 0 };

    /// Forget the bytes (only the counters: a copy of `NEW` is a memset call into flash).
    #[inline(always)]
    fn clear(&mut self) {
        self.pos = 0;
        self.filled = 0;
    }

    /// Adds a byte; true if the last `len` bytes equal the pattern. Compares from the newest
    /// byte, so a byte that is not the pattern's last one costs one comparison (every member of
    /// a UART group checks every received byte).
    // in RAM on the device: runs for every DI change (see Engine::ad)
    #[cfg_attr(all(target_arch = "arm", target_os = "none"), unsafe(link_section = ".data.ram_func"))]
    fn push(&mut self, b: u8, pattern: &[u8; MAX_PATTERN], len: u8) -> bool {
        const M: usize = MAX_PATTERN - 1;
        let last = self.pos as usize & M;
        self.hist[last] = b;
        self.pos = ((last + 1) & M) as u8;
        if (self.filled as usize) < MAX_PATTERN {
            self.filled += 1;
        }
        let n = len as usize;
        if n == 0 || n > MAX_PATTERN || (self.filled as usize) < n {
            return false;
        }
        let mut k = 0;
        while k < n {
            if self.hist[last.wrapping_sub(k) & M] != pattern[n - 1 - k] {
                return false;
            }
            k += 1;
        }
        true
    }
}

/// What a SPI / I2C decoder saw at one DI record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BusEv {
    None,
    /// I2C START / repeated START: patterns count bytes from here.
    Start,
    Byte(u8),
}

/// SPI / I2C byte decoder fed with DI records. Rules with the same lines and mode share one
/// decoder (the first of them; see `Engine::bus_lead`) and each rule keeps its own `hist`, like
/// the UART rules: decoding the same lines once per rule overloaded the firmware (SPI at
/// 100 kHz is about 200k DI changes per second).
#[derive(Debug, Clone, Copy, Default)]
struct BusRx {
    /// SPI: CS asserted (or no CS). I2C: inside a transfer (after START).
    active: bool,
    bit: u8,
    byte: u8,
    /// Bytes received for this rule's pattern (filled by the group's decoder).
    hist: History,
}

impl BusRx {
    const NEW: BusRx = BusRx { active: false, bit: 0, byte: 0, hist: History::NEW };

    fn begin(&mut self) {
        self.active = true;
        self.bit = 0;
        self.byte = 0;
    }

    /// One DI record.
    // in RAM on the device: runs for every DI change (see Engine::ad)
    #[cfg_attr(all(target_arch = "arm", target_os = "none"), unsafe(link_section = ".data.ram_func"))]
    fn feed(&mut self, ev: &Event, prev: u8, levels: u8) -> BusEv {
        let at = |l: u8, p: u8| l >> p & 1 != 0;
        let changed = prev ^ levels;
        match *ev {
            Event::SpiMatch { cs, sck, mosi, cpol, cpha, msb_first, .. } => {
                if cs == NO_PIN {
                    self.active = true;
                } else if changed >> cs & 1 != 0 {
                    if !at(levels, cs) {
                        self.begin();
                    } else {
                        self.active = false;
                    }
                }
                if !self.active || changed >> sck & 1 == 0 {
                    return BusEv::None;
                }
                // leading edge = away from the idle level; CPHA 0 samples on it, CPHA 1 on the trailing one
                let leading = at(levels, sck) != cpol;
                if leading == cpha {
                    return BusEv::None;
                }
                let v = at(levels, mosi) as u8;
                self.byte = if msb_first { self.byte << 1 | v } else { self.byte | v << self.bit };
                self.bit += 1;
                if self.bit == 8 {
                    let b = self.byte;
                    self.bit = 0;
                    self.byte = 0;
                    return BusEv::Byte(b);
                }
                BusEv::None
            }
            Event::I2cMatch { scl, sda, .. } => {
                let scl_high = at(prev, scl) && at(levels, scl);
                if changed >> sda & 1 != 0 && changed >> scl & 1 == 0 && scl_high {
                    if !at(levels, sda) {
                        // START / repeated START: count bytes from here
                        self.begin();
                        return BusEv::Start;
                    }
                    self.active = false; // STOP
                    return BusEv::None;
                }
                if !self.active || !(changed >> scl & 1 != 0 && at(levels, scl)) {
                    return BusEv::None;
                }
                // SCL rising: data bits 0..7, then the ACK bit
                if self.bit < 8 {
                    self.byte = self.byte << 1 | at(levels, sda) as u8;
                    self.bit += 1;
                    BusEv::None
                } else {
                    let b = self.byte;
                    self.bit = 0;
                    self.byte = 0;
                    BusEv::Byte(b)
                }
            }
            _ => BusEv::None,
        }
    }
}

/// Software UART decoder fed with line changes (UartMatch). Rules with the same line settings
/// (channel, inversion, parity, bit time) share one decoder: the first of them decodes, and every
/// byte goes to each rule's own `hist` (see `Engine::uart_tab`). Decoding the same line once per
/// rule (10 rules for "0".."9") overloaded the firmware.
///
/// The decoder is fed only with the changes of its own line, so the level before a change is
/// always the opposite of the new one: it keeps no level of its own.
#[derive(Debug, Clone, Copy, Default)]
struct UartRx {
    /// Receiving a character that started (falling edge) at `start`.
    active: bool,
    start: u64,
    /// Middle of the next bit to sample, in 1/256 ticks after `start`: added up bit by bit
    /// (32-bit, no product or division per DI change).
    next_mid: u32,
    /// Next bit to sample: 0 = start bit, 1..=8 data, then parity, then stop.
    bit: u8,
    byte: u8,
    /// Bytes received for this rule's pattern (filled by the group's decoder).
    hist: History,
}

impl UartRx {
    const NEW: UartRx = UartRx { active: false, start: 0, next_mid: 0, bit: 0, byte: 0, hist: History::NEW };

    /// Samples, with the logical line level `v`, every bit whose middle lies before `tick`. A
    /// complete character comes back with the tick of its stop bit (at most one per call: the
    /// decoder stops after the stop bit until the next start edge).
    #[inline(always)]
    fn run_until(&mut self, tick: u64, v: bool, parity: bool, bit_x256: u32) -> Option<(u8, u64)> {
        // `advance` may come with a tick before the start edge just decoded (its time was taken
        // before that record was read): nothing to sample yet
        if !self.active || tick <= self.start {
            return None;
        }
        // ticks since the start bit, in 1/256 ticks (a character is far shorter than 2^24 ticks)
        let d = tick - self.start;
        let d8 = if d >> 24 != 0 { u32::MAX } else { (d as u32) << 8 };
        let stop_bit = 9 + parity as u8;
        while self.next_mid < d8 {
            match self.bit {
                0 if v => {
                    // glitch, not a start bit
                    self.active = false;
                    return None;
                }
                1..=8 => self.byte |= (v as u8) << (self.bit - 1),
                b if b == stop_bit => {
                    self.active = false;
                    let t = self.start + (self.next_mid >> 8) as u64;
                    return v.then_some((self.byte, t));
                }
                _ => {} // start bit ok / parity bit (not checked)
            }
            self.bit += 1;
            self.next_mid = self.next_mid.saturating_add(bit_x256);
        }
        None
    }

    /// The line changes to `level` (logical) at `tick`.
    #[inline(always)]
    fn edge(&mut self, tick: u64, level: bool, parity: bool, bit_x256: u32) -> Option<(u8, u64)> {
        let got = self.run_until(tick, !level, parity, bit_x256);
        if !self.active && !level {
            self.active = true;
            self.start = tick;
            self.bit = 0;
            self.byte = 0;
            self.next_mid = bit_x256 / 2;
        }
        got
    }
}

/// One UART decoder: the line setting of a group of UART rules (see `Engine::group_uart`).
#[derive(Debug, Clone, Copy)]
struct UartGroup {
    /// The rule whose state decodes for the group.
    lead: u8,
    ch: u8,
    invert: bool,
    parity: bool,
    bit_x256: u32,
    members: RuleMask,
}

impl UartGroup {
    const NONE: UartGroup = UartGroup { lead: 0, ch: 0, invert: false, parity: false, bit_x256: 0, members: 0 };
}

/// Evaluates the rules on the DI / AD streams. Call [`Engine::reset`] at capture start.
#[derive(Debug, Clone)]
pub struct Engine {
    rules: [Option<Rule>; MAX_RULES],
    state: [RuleState; MAX_RULES],
    armed: RuleMask,
    /// Rules by kind of event (set in `set_rule`): each stream visits only its own rules. With
    /// 16 rules the AD check (50k frames/s) visited every armed rule and copied its event,
    /// which overloaded the firmware.
    kind_ad: RuleMask,
    kind_di: RuleMask,
    kind_uart: RuleMask,
    kind_bus: RuleMask,
    /// UART rules that decode for their group (the first rule of each line setting), and each
    /// group's members (indexed by the leading rule).
    uart_lead: RuleMask,
    uart_group: [RuleMask; MAX_RULES],
    /// The groups as a packed table for the DI path (`n_uart` entries), and the DI channels they
    /// decode: a DI change of another channel skips the UART decoding.
    uart_tab: [UartGroup; MAX_RULES],
    n_uart: u8,
    uart_chs: u8,
    /// DI channels the DI rules and the SPI / I2C decoders react to (other changes skip them).
    di_chs: u8,
    /// Channels of the DiPulse rules: only their changes need `edge_tick`.
    pulse_chs: u8,
    /// Tick of the last DI record (a pulse rule armed later measures from here).
    last_tick: u64,
    bus_chs: u8,
    /// The same for the SPI / I2C rules (same lines and mode).
    bus_lead: RuleMask,
    bus_group: [RuleMask; MAX_RULES],
    di_prev: Option<u8>,
    edge_tick: [u64; DI_CHANNELS],
}

impl Default for Engine {
    fn default() -> Self {
        Self::new()
    }
}

impl Engine {
    pub const fn new() -> Self {
        Self {
            rules: [None; MAX_RULES],
            state: [RuleState { ad_init: false, ad_flag: false, last_fire: None, uart: UartRx::NEW, bus: BusRx::NEW };
                MAX_RULES],
            armed: 0,
            kind_ad: 0,
            kind_di: 0,
            kind_uart: 0,
            kind_bus: 0,
            uart_lead: 0,
            uart_group: [0; MAX_RULES],
            uart_tab: [UartGroup::NONE; MAX_RULES],
            n_uart: 0,
            uart_chs: 0,
            di_chs: 0,
            pulse_chs: 0,
            last_tick: 0,
            bus_chs: 0,
            bus_lead: 0,
            bus_group: [0; MAX_RULES],
            di_prev: None,
            edge_tick: [0; DI_CHANNELS],
        }
    }

    #[inline(always)]
    pub fn rule(&self, i: usize) -> Option<&Rule> {
        self.rules.get(i)?.as_ref()
    }

    /// Replaces rule `i` (None = delete). The rule is disarmed.
    pub fn set_rule(&mut self, i: usize, rule: Option<Rule>) -> bool {
        if i >= MAX_RULES || rule.is_some_and(|r| !r.is_valid()) {
            return false;
        }
        self.rules[i] = rule;
        self.state[i] = RuleState::default();
        let bit: RuleMask = 1 << i;
        self.armed &= !bit;
        for m in [&mut self.kind_ad, &mut self.kind_di, &mut self.kind_uart, &mut self.kind_bus] {
            *m &= !bit;
        }
        match rule.map(|r| r.event) {
            Some(Event::AdCross { .. } | Event::AdWindow { .. }) => self.kind_ad |= bit,
            Some(Event::DiEdge { .. } | Event::DiPattern { .. } | Event::DiPulse { .. }) => self.kind_di |= bit,
            Some(Event::UartMatch { .. }) => self.kind_uart |= bit,
            Some(Event::SpiMatch { .. } | Event::I2cMatch { .. }) => self.kind_bus |= bit,
            None => {}
        }
        self.group_uart();
        self.group_bus();
        self.di_chs = 0;
        self.pulse_chs = 0;
        for i in 0..MAX_RULES {
            self.di_chs |= match self.rules[i].as_ref().map(|r| r.event) {
                Some(Event::DiEdge { ch, .. } | Event::DiPulse { ch, .. }) => 1 << ch,
                Some(Event::DiPattern { mask, .. }) => mask,
                _ => 0,
            };
            if let Some(Event::DiPulse { ch, .. }) = self.rules[i].as_ref().map(|r| r.event) {
                self.pulse_chs |= 1 << ch;
            }
        }
        true
    }

    /// Arms exactly the rules in `mask` (bits of empty slots are ignored).
    pub fn arm(&mut self, mask: RuleMask) {
        for i in 0..MAX_RULES {
            if mask & (1 << i) != 0 && self.armed & (1 << i) == 0 {
                self.state[i] = RuleState::default();
            }
        }
        self.armed = mask & self.present_mask();
        // edge_tick follows only the channels of the pulse rules: a channel that got one now
        // measures from the last record (its earlier edges were not kept)
        for ch in 0..DI_CHANNELS {
            if self.pulse_chs >> ch & 1 != 0 && self.edge_tick[ch] < self.last_tick {
                self.edge_tick[ch] = self.last_tick;
            }
        }
    }

    pub fn armed(&self) -> RuleMask {
        self.armed
    }

    /// The AD rules (AdCross / AdWindow).
    pub fn ad_rules(&self) -> RuleMask {
        self.kind_ad
    }

    /// The DI levels the AD rules' qualifiers see, for an engine that gets no DI records (the
    /// firmware checks the AD rules on the other core and passes the pins' levels).
    pub fn set_di_levels(&mut self, levels: u8) {
        self.di_prev = Some(levels);
    }

    /// True when an armed rule needs the AD samples (AD crossing / window events).
    pub fn wants_ad(&self) -> bool {
        self.armed & self.kind_ad != 0
    }

    fn present_mask(&self) -> RuleMask {
        (0..MAX_RULES).filter(|&i| self.rules[i].is_some()).fold(0, |m, i| m | 1 << i)
    }

    /// Forget the signal history (capture start). Rules and the armed mask are kept.
    pub fn reset(&mut self) {
        self.di_prev = None;
        self.edge_tick = [0; DI_CHANNELS];
        self.last_tick = 0;
        for s in &mut self.state {
            *s = RuleState::default();
        }
    }

    // in RAM on the device: runs for every DI change (see Engine::ad)
    #[cfg_attr(all(target_arch = "arm", target_os = "none"), unsafe(link_section = ".data.ram_func"))]
    fn try_fire(&mut self, i: usize, tick: u64, di: u8, fire: &mut impl FnMut(usize, u64)) {
        let r = self.rules[i].as_ref().expect("armed rule exists");
        if di & r.qual_mask != r.qual_value & r.qual_mask {
            return;
        }
        let st = &mut self.state[i];
        if let Some(last) = st.last_fire {
            if tick < last + r.holdoff as u64 {
                return;
            }
        }
        st.last_fire = Some(tick);
        if r.once {
            self.armed &= !(1 << i);
        }
        fire(i, tick);
    }

    /// One DI record (`levels` valid from `tick` on). The first record of a capture only sets the state.
    ///
    /// Runs for every DI change: a small entry that calls each part only for the changes it
    /// reacts to. One large function with every part inlined spilled most of its registers on
    /// every call (about 200 cycles with no rule at all on the RP2040).
    // in RAM on the device: runs for every DI change (see Engine::ad)
    #[cfg_attr(all(target_arch = "arm", target_os = "none"), unsafe(link_section = ".data.ram_func"))]
    pub fn di(&mut self, tick: u64, levels: u8, fire: &mut impl FnMut(usize, u64)) {
        let Some(prev) = self.di_prev.replace(levels) else {
            self.edge_tick = [tick; DI_CHANNELS];
            return;
        };
        self.last_tick = tick;
        let changed = prev ^ levels;
        if changed == 0 {
            return;
        }
        if changed & self.di_chs != 0 && self.armed & self.kind_di != 0 {
            self.di_rules(tick, prev, levels, fire);
        }
        let mut c = changed & self.pulse_chs;
        while c != 0 {
            self.edge_tick[c.trailing_zeros() as usize] = tick;
            c &= c - 1;
        }
        if changed & self.uart_chs != 0 {
            self.uart_edges(tick, levels, changed, fire);
        }
        if changed & self.bus_chs != 0 {
            self.bus_edges(tick, prev, levels, fire);
        }
    }

    /// DI edge / pattern / pulse rules.
    #[cfg_attr(all(target_arch = "arm", target_os = "none"), unsafe(link_section = ".data.ram_func"))]
    #[inline(never)]
    fn di_rules(&mut self, tick: u64, prev: u8, levels: u8, fire: &mut impl FnMut(usize, u64)) {
        let changed = prev ^ levels;
        let mut armed = self.armed & self.kind_di;
        while armed != 0 {
            let i = armed.trailing_zeros() as usize;
            armed &= armed - 1;
            let ev = self.rules[i].as_ref().map(|r| r.event);
            let hit = match ev {
                Some(Event::DiEdge { ch, edge }) => {
                    let b = 1u8 << ch;
                    changed & b != 0
                        && match edge {
                            Edge::Rising => levels & b != 0,
                            Edge::Falling => levels & b == 0,
                            Edge::Both => true,
                        }
                }
                Some(Event::DiPattern { mask, value }) => {
                    levels & mask == value & mask && prev & mask != value & mask
                }
                Some(Event::DiPulse { ch, high, min, max }) => {
                    let b = 1u8 << ch;
                    // edge_tick is updated after the rules: still the previous change here
                    let width = tick - self.edge_tick[ch as usize];
                    changed & b != 0
                        && (prev & b != 0) == high
                        && (min as u64..=max as u64).contains(&width)
                }
                _ => false,
            };
            if hit {
                self.try_fire(i, tick, levels, fire);
            }
        }
    }

    /// SPI / I2C decoders (one per lines and mode).
    #[cfg_attr(all(target_arch = "arm", target_os = "none"), unsafe(link_section = ".data.ram_func"))]
    #[inline(never)]
    fn bus_edges(&mut self, tick: u64, prev: u8, levels: u8, fire: &mut impl FnMut(usize, u64)) {
        let mut leads = self.bus_lead;
        while leads != 0 {
            let i = leads.trailing_zeros() as usize;
            leads &= leads - 1;
            let members = self.bus_group[i];
            if members & self.armed == 0 {
                continue;
            }
            let got = match self.rules[i].as_ref() {
                Some(r) => self.state[i].bus.feed(&r.event, prev, levels),
                None => continue,
            };
            match got {
                BusEv::None => {}
                BusEv::Start => {
                    let mut m = members;
                    while m != 0 {
                        let j = m.trailing_zeros() as usize;
                        m &= m - 1;
                        self.state[j].bus.hist.clear();
                    }
                }
                BusEv::Byte(b) => self.bus_byte(members, b, tick, levels, fire),
            }
        }
    }

    /// Lines and mode of a SPI / I2C rule (rules with equal keys share a decoder).
    #[inline(always)]
    fn bus_cfg(&self, i: usize) -> Option<[u8; 7]> {
        match self.rules[i].as_ref().map(|r| &r.event) {
            Some(&Event::SpiMatch { cs, sck, mosi, cpol, cpha, msb_first, .. }) => {
                Some([7, cs, sck, mosi, cpol as u8, cpha as u8, msb_first as u8])
            }
            Some(&Event::I2cMatch { scl, sda, .. }) => Some([8, scl, sda, 0, 0, 0, 0]),
            _ => None,
        }
    }

    /// Groups the SPI / I2C rules by lines and mode (after a rule changed).
    fn group_bus(&mut self) {
        self.bus_lead = 0;
        self.bus_group = [0; MAX_RULES];
        self.bus_chs = 0;
        for i in 0..MAX_RULES {
            if self.kind_bus >> i & 1 == 0 {
                continue;
            }
            // the decoder acts on CS / SCK (SPI) and SCL / SDA (I2C) changes; MOSI is only sampled
            let line = |p: u8| if p == NO_PIN { 0 } else { 1u8 << p };
            self.bus_chs |= match self.rules[i].as_ref().map(|r| r.event) {
                Some(Event::SpiMatch { cs, sck, .. }) => line(cs) | line(sck),
                Some(Event::I2cMatch { scl, sda, .. }) => line(scl) | line(sda),
                _ => 0,
            };
            let cfg = self.bus_cfg(i);
            match (0..i).find(|&j| self.bus_lead >> j & 1 != 0 && self.bus_cfg(j) == cfg) {
                Some(j) => self.bus_group[j] |= 1 << i,
                None => {
                    self.bus_lead |= 1 << i;
                    self.bus_group[i] = 1 << i;
                }
            }
        }
    }

    /// A byte from a group's SPI / I2C decoder: each armed member checks its pattern.
    // in RAM on the device: runs for every DI change (see Engine::ad)
    #[cfg_attr(all(target_arch = "arm", target_os = "none"), unsafe(link_section = ".data.ram_func"))]
    fn bus_byte(&mut self, members: RuleMask, b: u8, tick: u64, di: u8, fire: &mut impl FnMut(usize, u64)) {
        let mut m = members & self.armed;
        while m != 0 {
            let j = m.trailing_zeros() as usize;
            m &= m - 1;
            let hit = match self.rules[j].as_ref().map(|r| &r.event) {
                Some(Event::SpiMatch { pattern, len, .. } | Event::I2cMatch { pattern, len, .. }) => {
                    self.state[j].bus.hist.push(b, pattern, *len)
                }
                _ => false,
            };
            if hit {
                self.try_fire(j, tick, di, fire);
            }
        }
    }

    /// Line settings of a UART rule.
    #[inline(always)]
    fn uart_cfg(&self, i: usize) -> Option<(u8, bool, bool, u32)> {
        match self.rules[i].as_ref().map(|r| &r.event) {
            Some(&Event::UartMatch { ch, invert, parity, bit_x256, .. }) => Some((ch, invert, parity, bit_x256)),
            _ => None,
        }
    }

    /// Groups the UART rules by line setting (after a rule changed).
    fn group_uart(&mut self) {
        self.uart_lead = 0;
        self.uart_group = [0; MAX_RULES];
        for i in 0..MAX_RULES {
            if self.kind_uart >> i & 1 == 0 {
                continue;
            }
            let cfg = self.uart_cfg(i);
            match (0..i).find(|&j| self.uart_lead >> j & 1 != 0 && self.uart_cfg(j) == cfg) {
                Some(j) => self.uart_group[j] |= 1 << i,
                None => {
                    self.uart_lead |= 1 << i;
                    self.uart_group[i] = 1 << i;
                }
            }
        }
        self.n_uart = 0;
        self.uart_chs = 0;
        for i in 0..MAX_RULES {
            if self.uart_lead >> i & 1 == 0 {
                continue;
            }
            let Some((ch, invert, parity, bit_x256)) = self.uart_cfg(i) else { continue };
            let members = self.uart_group[i];
            self.uart_tab[self.n_uart as usize] = UartGroup { lead: i as u8, ch, invert, parity, bit_x256, members };
            self.n_uart += 1;
            self.uart_chs |= 1 << ch;
        }
    }

    /// Bytes from a group's decoder: each armed member checks its pattern.
    // in RAM on the device: runs for every DI change (see Engine::ad)
    #[cfg_attr(all(target_arch = "arm", target_os = "none"), unsafe(link_section = ".data.ram_func"))]
    fn uart_byte(&mut self, members: RuleMask, b: u8, t: u64, di: u8, fire: &mut impl FnMut(usize, u64)) {
        let mut m = members & self.armed;
        while m != 0 {
            let j = m.trailing_zeros() as usize;
            m &= m - 1;
            let hit = match self.rules[j].as_ref().map(|r| &r.event) {
                Some(Event::UartMatch { pattern, len, .. }) => self.state[j].uart.hist.push(b, pattern, *len),
                _ => false,
            };
            if hit {
                self.try_fire(j, t, di, fire);
            }
        }
    }

    /// UART decoders (one per line setting): line changes of their channel.
    // in RAM on the device: runs for every DI change (see Engine::ad)
    #[cfg_attr(all(target_arch = "arm", target_os = "none"), unsafe(link_section = ".data.ram_func"))]
    #[inline(never)]
    fn uart_edges(&mut self, tick: u64, levels: u8, changed: u8, fire: &mut impl FnMut(usize, u64)) {
        let armed = self.armed;
        for g in 0..self.n_uart as usize {
            let gr = &self.uart_tab[g];
            let (ch, members) = (gr.ch, gr.members);
            if members & armed == 0 || changed >> ch & 1 == 0 {
                continue;
            }
            let level = (levels >> ch & 1 != 0) != gr.invert;
            let (parity, bit_x256, lead) = (gr.parity, gr.bit_x256, gr.lead as usize);
            if let Some((b, t)) = self.state[lead].uart.edge(tick, level, parity, bit_x256) {
                self.uart_byte(members, b, t, levels, fire);
            }
        }
    }

    /// No DI change up to `tick`: completes UART characters whose stop bit has passed.
    /// Call regularly (e.g. with the heartbeat tick).
    // in RAM on the device: runs for every DI change (see Engine::ad)
    #[cfg_attr(all(target_arch = "arm", target_os = "none"), unsafe(link_section = ".data.ram_func"))]
    pub fn advance(&mut self, tick: u64, fire: &mut impl FnMut(usize, u64)) {
        let di = self.di_prev.unwrap_or(0);
        for g in 0..self.n_uart as usize {
            let UartGroup { lead, ch, invert, parity, bit_x256, members } = self.uart_tab[g];
            if members & self.armed == 0 {
                continue;
            }
            let level = (di >> ch & 1 != 0) != invert;
            if let Some((b, t)) = self.state[lead as usize].uart.run_until(tick, level, parity, bit_x256) {
                self.uart_byte(members, b, t, di, fire);
            }
        }
    }

    /// One AD sample (all channels). DI qualifiers use the last DI levels seen.
    /// In RAM on the device (called for every frame, 50k/s).
    #[cfg_attr(all(target_arch = "arm", target_os = "none"), unsafe(link_section = ".data.ram_func"))]
    pub fn ad(&mut self, tick: u64, v: [u16; ANALOG_CHANNELS], fire: &mut impl FnMut(usize, u64)) {
        let di = self.di_prev.unwrap_or(0);
        // runs for every frame (50k/s): only the armed AD rules, and only their few numbers are
        // copied (an Event is about 28 bytes because of the message patterns)
        let mut armed = self.armed & self.kind_ad;
        while armed != 0 {
            let i = armed.trailing_zeros() as usize;
            armed &= armed - 1;
            let ev = match self.rules[i].as_ref().map(|r| &r.event) {
                Some(&Event::AdCross { ch, rising, level, hyst }) => Event::AdCross { ch, rising, level, hyst },
                Some(&Event::AdWindow { ch, enter, lo, hi }) => Event::AdWindow { ch, enter, lo, hi },
                _ => continue,
            };
            let st = &mut self.state[i];
            let hit = match ev {
                Event::AdCross { ch, rising, level, hyst } => {
                    let x = v[ch as usize];
                    // armed once the signal is beyond the hysteresis on the starting side
                    let rearm = if rising { x <= level.saturating_sub(hyst) } else { x >= level.saturating_add(hyst) };
                    let crossed = if rising { x >= level } else { x <= level };
                    if !st.ad_init {
                        st.ad_init = true;
                        st.ad_flag = rearm;
                        false
                    } else if st.ad_flag && crossed {
                        st.ad_flag = false;
                        true
                    } else {
                        if rearm {
                            st.ad_flag = true;
                        }
                        false
                    }
                }
                Event::AdWindow { ch, enter, lo, hi } => {
                    let inside = (lo..=hi).contains(&v[ch as usize]);
                    let was = core::mem::replace(&mut st.ad_flag, inside);
                    let first = !core::mem::replace(&mut st.ad_init, true);
                    !first && inside != was && inside == enter
                }
                _ => false,
            };
            if hit {
                self.try_fire(i, tick, di, fire);
            }
        }
    }
}

/// Time-ordered queue of pending steps (firmware scheduler, fixed capacity).
#[derive(Debug, Clone)]
pub struct Schedule<const N: usize> {
    /// Entries `head .. head + len`, in tick order. Taking the first is O(1) and a new entry
    /// later than all others is appended without moving any (the usual case for outputs).
    items: [(u64, Action); N],
    head: usize,
    len: usize,
}

impl<const N: usize> Default for Schedule<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> Schedule<N> {
    pub const fn new() -> Self {
        Self { items: [(0, Action::Do { mask: 0, levels: 0 }); N], head: 0, len: 0 }
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn clear(&mut self) {
        self.head = 0;
        self.len = 0;
    }

    /// Moves `items[from]` to `items[to]` one by one. The fence keeps the compiler from turning
    /// the loop into a `memmove` call (in flash on the RP2040).
    #[inline(always)]
    fn copy_one(&mut self, from: usize, to: usize) {
        self.items[to] = self.items[from];
        core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
    }

    /// Inserts keeping tick order (FIFO among equal ticks). False if full.
    #[cfg_attr(all(target_arch = "arm", target_os = "none"), unsafe(link_section = ".data.ram_func"))]
    pub fn push(&mut self, tick: u64, a: Action) -> bool {
        if self.len == N {
            return false;
        }
        if self.head + self.len == N {
            // no room at the end: move everything to the front
            for i in 0..self.len {
                self.copy_one(self.head + i, i);
            }
            self.head = 0;
        }
        let end = self.head + self.len;
        let pos = self.head + self.items[self.head..end].partition_point(|e| e.0 <= tick);
        let mut i = end;
        while i > pos {
            self.copy_one(i - 1, i);
            i -= 1;
        }
        self.items[pos] = (tick, a);
        self.len += 1;
        true
    }

    pub fn peek(&self) -> Option<(u64, Action)> {
        (self.len > 0).then(|| self.items[self.head])
    }

    #[cfg_attr(all(target_arch = "arm", target_os = "none"), unsafe(link_section = ".data.ram_func"))]
    pub fn pop(&mut self) -> Option<(u64, Action)> {
        let first = self.peek()?;
        self.len -= 1;
        self.head = if self.len == 0 { 0 } else { self.head + 1 };
        Some(first)
    }

    /// Keeps only the entries for which `keep` is true (order unchanged).
    pub fn retain(&mut self, mut keep: impl FnMut(&(u64, Action)) -> bool) {
        let mut w = self.head;
        for r in self.head..self.head + self.len {
            if keep(&self.items[r]) {
                self.copy_one(r, w);
                w += 1;
            }
        }
        self.len = w - self.head;
        if self.len == 0 {
            self.head = 0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fires(e: &mut Engine, di: &[(u64, u8)]) -> Vec<(usize, u64)> {
        let mut out = Vec::new();
        for &(t, l) in di {
            e.di(t, l, &mut |i, t| out.push((i, t)));
        }
        out
    }

    #[test]
    fn edge_pattern_and_qualifier() {
        let mut e = Engine::new();
        e.set_rule(0, Some(Rule::new(Event::DiEdge { ch: 1, edge: Edge::Rising })));
        let mut r = Rule::new(Event::DiPattern { mask: 0b101, value: 0b101 });
        r.qual_mask = 0x80;
        r.qual_value = 0x80;
        e.set_rule(1, Some(r));
        e.arm(0b11);
        let got = fires(&mut e, &[(0, 0x02), (10, 0x00), (20, 0x02), (30, 0x05), (40, 0x00), (50, 0x85)]);
        // initial high level is not an edge; pattern at 30 lacks the qualifier
        assert_eq!(got, [(0, 20), (1, 50)]);
    }

    #[test]
    fn pulse_width_once_and_holdoff() {
        let mut e = Engine::new();
        let mut r = Rule::new(Event::DiPulse { ch: 0, high: true, min: 10, max: 20 });
        r.holdoff = 100;
        e.set_rule(0, Some(r));
        e.arm(1);
        let got = fires(&mut e, &[(0, 0), (100, 1), (105, 0), (200, 1), (215, 0), (220, 1), (230, 0), (400, 1), (412, 0)]);
        // 5: too short, 15: ok, 10 at 230: within holdoff, 12 at 412: ok
        assert_eq!(got, [(0, 215), (0, 412)]);

        let mut r = Rule::new(Event::DiEdge { ch: 0, edge: Edge::Both });
        r.once = true;
        e.set_rule(1, Some(r));
        e.arm(0b10);
        e.reset();
        assert_eq!(fires(&mut e, &[(0, 0), (5, 1), (6, 0)]), [(1, 5)]);
        assert_eq!(e.armed(), 0);
    }

    #[test]
    fn analog_cross_with_hysteresis_and_window() {
        let mut e = Engine::new();
        e.set_rule(0, Some(Rule::new(Event::AdCross { ch: 0, rising: true, level: 1000, hyst: 100 })));
        e.set_rule(1, Some(Rule::new(Event::AdWindow { ch: 1, enter: false, lo: 10, hi: 20 })));
        e.arm(0b11);
        let ch0 = [1000, 500, 999, 1000, 950, 1001, 850, 1200];
        let ch1 = [15, 15, 30, 15, 15, 5, 5, 5];
        let mut out = Vec::new();
        for (k, (&a, &b)) in ch0.iter().zip(&ch1).enumerate() {
            e.ad(k as u64, [a, b], &mut |i, t| out.push((i, t)));
        }
        // ch0: starts at the level (not armed), arms at 500, fires at 1000 (k=3); 950 is inside the
        // hysteresis so 1001 does not fire; arms at 850, fires at 1200.
        // ch1: leaves the window at k=2 and k=5.
        assert_eq!(out, [(1, 2), (0, 3), (1, 5), (0, 7)]);
    }

    /// UART edges of `bytes` (8N1, idle high) starting at `t0`, `bt` ticks per bit, on channel `ch`.
    fn uart_edges(bytes: &[u8], t0: u64, bt: u64, ch: u8) -> Vec<(u64, u8)> {
        let mut out = Vec::new();
        let mut level = true;
        let mut t = t0;
        for &b in bytes {
            let mut bits = vec![false];
            bits.extend((0..8).map(|i| b >> i & 1 != 0));
            bits.push(true);
            for v in bits {
                if v != level {
                    out.push((t, if v { 1 << ch } else { 0 }));
                    level = v;
                }
                t += bt;
            }
        }
        out
    }

    #[test]
    fn uart_pattern_match() {
        let bt = 87; // 115200 baud at 10 MHz ≈ 86.8 ticks
        let mut pat = [0u8; MAX_PATTERN];
        pat[..3].copy_from_slice(b"OK\r");
        let ev = Event::UartMatch { ch: 2, invert: false, parity: false, bit_x256: 86 * 256 + 205, pattern: pat, len: 3 };
        let mut e = Engine::new();
        assert!(e.set_rule(0, Some(Rule::new(ev))));
        e.arm(1);
        let mut recs = vec![(0u64, 0b100u8)];
        recs.extend(uart_edges(b"xOK\rOK\n", 1000, bt, 2));
        let mut fired = Vec::new();
        for &(t, l) in &recs {
            e.di(t, l, &mut |i, t| fired.push((i, t)));
        }
        // the last stop bit has no edge after it: advance time
        e.advance(100_000, &mut |i, t| fired.push((i, t)));
        // only "OK\r" (chars 1..3) matches; fires at the middle of the stop bit of '\r' (char index 3)
        let stop_mid = 1000 + 3 * 10 * bt + 9 * bt + bt / 2;
        assert_eq!(fired.len(), 1, "{fired:?}");
        assert!(fired[0].1.abs_diff(stop_mid) <= 3, "{fired:?} vs {stop_mid}");
    }

    #[test]
    fn uart_match_on_the_last_character_needs_advance() {
        let mut pat = [0u8; MAX_PATTERN];
        pat[0] = 0xFF; // 0xFF: only the start bit is low, the line stays high to the end
        let ev = Event::UartMatch { ch: 0, invert: false, parity: false, bit_x256: 100 * 256, pattern: pat, len: 1 };
        let mut e = Engine::new();
        e.set_rule(0, Some(Rule::new(ev)));
        e.arm(1);
        let mut fired = Vec::new();
        for &(t, l) in [(0u64, 1u8)].iter().chain(uart_edges(&[0xFF], 500, 100, 0).iter()) {
            e.di(t, l, &mut |i, t| fired.push((i, t)));
        }
        assert!(fired.is_empty());
        e.advance(500 + 940, &mut |i, t| fired.push((i, t)));
        assert!(fired.is_empty(), "stop bit middle (1450) not reached yet");
        e.advance(500 + 960, &mut |i, t| fired.push((i, t)));
        assert_eq!(fired, [(0, 1450)]);
    }

    /// Ten rules on the same line share one decoder; each still fires on its own byte, also when
    /// the decoding (first) rule is disarmed by `once`. A rule on another bit time decodes alone.
    #[test]
    fn uart_rules_share_a_decoder() {
        let mut e = Engine::new();
        for d in 0..10u8 {
            let (p, len) = pat(&[b'0' + d]);
            let mut r = Rule::new(Event::UartMatch { ch: 0, invert: false, parity: false, bit_x256: 100 * 256, pattern: p, len });
            r.once = d == 0;
            assert!(e.set_rule(d as usize, Some(r)));
        }
        // same pattern "5" but twice the bit time: never matches this 100-tick line
        let (p, len) = pat(b"5");
        e.set_rule(10, Some(Rule::new(Event::UartMatch { ch: 0, invert: false, parity: false, bit_x256: 200 * 256, pattern: p, len })));
        assert_eq!(e.uart_lead, 1 | 1 << 10);
        assert_eq!(e.uart_group[0], 0x3FF);
        e.arm(0x7FF);
        let text = b"0123456789 0 5";
        let mut fired = Vec::new();
        for &(t, l) in [(0u64, 1u8)].iter().chain(uart_edges(text, 500, 100, 0).iter()) {
            e.di(t, l, &mut |i, t| fired.push((i, t)));
        }
        e.advance(500 + 1000 * text.len() as u64 + 2000, &mut |i, t| fired.push((i, t)));
        let rules: Vec<usize> = fired.iter().map(|f| f.0).collect();
        // rule 0 fires once only; "5" fires again at the end; rule 10 never
        assert_eq!(rules, [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 5]);
        // each at the stop bit middle of its character (1000 ticks per character)
        for (k, &(i, t)) in fired.iter().take(10).enumerate() {
            assert_eq!((i, t), (k, 500 + 1000 * k as u64 + 950));
        }
    }

    /// Single-byte and longer patterns in one group (the firmware's load test: "H", "Hello" and
    /// the ten digits on one line): each member keeps its own history.
    #[test]
    fn uart_group_with_long_and_short_patterns() {
        let mut e = Engine::new();
        let words: [&[u8]; 12] = [b"H", b"Hello", b"0", b"1", b"2", b"3", b"4", b"5", b"6", b"7", b"8", b"9"];
        for (i, w) in words.iter().enumerate() {
            let (p, len) = pat(w);
            assert!(e.set_rule(i, Some(Rule::new(Event::UartMatch { ch: 0, invert: false, parity: false, bit_x256: 100 * 256, pattern: p, len }))));
        }
        e.arm(0xFFF);
        let text = b"HelloWorld0123456789";
        let mut fired = Vec::new();
        for &(t, l) in [(0u64, 1u8)].iter().chain(uart_edges(text, 500, 100, 0).iter()) {
            e.di(t, l, &mut |i, t| fired.push((i, t)));
        }
        e.advance(500 + 1000 * text.len() as u64 + 2000, &mut |i, t| fired.push((i, t)));
        let rules: Vec<usize> = fired.iter().map(|f| f.0).collect();
        assert_eq!(rules, [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]);
        // "Hello" at the stop bit of its 'o' (character 4)
        assert_eq!(fired[1].1, 500 + 1000 * 4 + 950);
    }

    /// `advance` with a tick before the start edge of the character being received (the firmware
    /// takes that tick before it reads the last records) must not touch the character.
    #[test]
    fn uart_advance_before_the_start_edge() {
        let mut e = Engine::new();
        let (p, len) = pat(b"A");
        e.set_rule(0, Some(Rule::new(Event::UartMatch { ch: 0, invert: false, parity: false, bit_x256: 100 * 256, pattern: p, len })));
        e.arm(1);
        let mut fired = Vec::new();
        let recs = uart_edges(b"A", 500, 100, 0);
        e.di(0, 1, &mut |i, t| fired.push((i, t)));
        e.di(recs[0].0, recs[0].1, &mut |i, t| fired.push((i, t))); // start edge at 500
        e.advance(400, &mut |i, t| fired.push((i, t)));
        for &(t, l) in &recs[1..] {
            e.di(t, l, &mut |i, t| fired.push((i, t)));
        }
        e.advance(3000, &mut |i, t| fired.push((i, t)));
        assert_eq!(fired, [(0, 1450)]);
    }

    fn pat(bytes: &[u8]) -> ([u8; MAX_PATTERN], u8) {
        let mut p = [0u8; MAX_PATTERN];
        p[..bytes.len()].copy_from_slice(bytes);
        (p, bytes.len() as u8)
    }

    /// Records of an SPI mode-0 MSB-first transfer: CS=bit0, SCK=bit1, MOSI=bit2, 10 ticks per half.
    fn spi_records(bytes: &[u8], t0: u64) -> Vec<(u64, u8)> {
        let mut out = vec![(t0, 0b001u8), (t0 + 10, 0b000)];
        let mut t = t0 + 20;
        for &b in bytes {
            for i in (0..8).rev() {
                let d = if b >> i & 1 != 0 { 0b100 } else { 0 };
                out.push((t, d)); // data, SCK low
                out.push((t + 10, d | 0b010)); // SCK rising: sample
                t += 20;
            }
        }
        out.push((t, 0b000));
        out.push((t + 10, 0b001)); // CS high
        out
    }

    #[test]
    fn spi_pattern_match() {
        let (pattern, len) = pat(&[0x9F, 0x01]);
        let ev = Event::SpiMatch { cs: 0, sck: 1, mosi: 2, cpol: false, cpha: false, msb_first: true, pattern, len };
        let mut e = Engine::new();
        assert!(e.set_rule(0, Some(Rule::new(ev))));
        e.arm(1);
        let mut fired = Vec::new();
        let mut recs = vec![(0u64, 0b001u8)];
        recs.extend(spi_records(&[0x00, 0x9F, 0x01, 0x9F], 100));
        // a second transfer: the bit alignment restarts at CS low
        recs.extend(spi_records(&[0x9F, 0x01], 2000));
        for &(t, l) in &recs {
            e.di(t, l, &mut |i, t| fired.push((i, t)));
        }
        // byte 2 of the first transfer ends on its 8th rising edge
        let first = 100 + 20 + 2 * 160 + 7 * 20 + 10;
        let second = 2000 + 20 + 160 + 7 * 20 + 10;
        assert_eq!(fired, [(0, first), (0, second)]);
    }

    /// Ten SPI rules on the same lines share one decoder; each fires on its own byte, also after
    /// the decoding (first) rule was disarmed by `once`. A rule in another mode decodes alone.
    #[test]
    fn spi_rules_share_a_decoder() {
        let mut e = Engine::new();
        for d in 0..10u8 {
            let (pattern, len) = pat(&[b'0' + d]);
            let mut r = Rule::new(Event::SpiMatch { cs: 0, sck: 1, mosi: 2, cpol: false, cpha: false, msb_first: true, pattern, len });
            r.once = d == 0;
            assert!(e.set_rule(d as usize, Some(r)));
        }
        // same lines, CPHA 1: samples on the other edge, so it sees different bits
        let (pattern, len) = pat(b"5");
        e.set_rule(10, Some(Rule::new(Event::SpiMatch { cs: 0, sck: 1, mosi: 2, cpol: false, cpha: true, msb_first: true, pattern, len })));
        assert_eq!(e.bus_lead, 1 | 1 << 10);
        assert_eq!(e.bus_group[0], 0x3FF);
        e.arm(0x7FF);
        let mut recs = vec![(0u64, 0b001u8)];
        recs.extend(spi_records(b"0123456789", 100));
        recs.extend(spi_records(b"05", 5000));
        let mut fired = Vec::new();
        for &(t, l) in &recs {
            e.di(t, l, &mut |i, t| fired.push((i, t)));
        }
        let rules: Vec<usize> = fired.iter().map(|f| f.0).collect();
        assert_eq!(rules, [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 5]);
        // byte k ends on its 8th rising SCK edge
        for (k, &(_, t)) in fired.iter().take(10).enumerate() {
            assert_eq!(t, 100 + 20 + 160 * k as u64 + 7 * 20 + 10);
        }
    }

    /// Two I2C rules on the same lines share a decoder; a (repeated) START restarts the byte count
    /// of both, so neither matches across it.
    #[test]
    fn i2c_rules_share_a_decoder() {
        let mut recs = vec![(0u64, 0b11u8)];
        let mut t = 100u64;
        let mut ack = Vec::new();
        let mut push = |recs: &mut Vec<(u64, u8)>, t: &mut u64, l: u8| {
            recs.push((*t, l));
            *t += 10;
        };
        let mut start = |recs: &mut Vec<(u64, u8)>, t: &mut u64| {
            push(recs, t, 0b11);
            push(recs, t, 0b01);
            push(recs, t, 0b00);
        };
        let mut byte = |recs: &mut Vec<(u64, u8)>, t: &mut u64, b: u8, ack: &mut Vec<u64>| {
            for i in (0..9).rev() {
                let v = if i == 0 { 0 } else { (b >> (i - 1)) & 1 };
                recs.push((*t, v << 1));
                *t += 10;
                if i == 0 {
                    ack.push(*t);
                }
                recs.push((*t, v << 1 | 1));
                *t += 10;
                recs.push((*t, v << 1));
                *t += 10;
            }
        };
        start(&mut recs, &mut t);
        byte(&mut recs, &mut t, 0xA0, &mut ack);
        byte(&mut recs, &mut t, 0x00, &mut ack);
        byte(&mut recs, &mut t, 0x12, &mut ack);
        start(&mut recs, &mut t); // repeated START
        byte(&mut recs, &mut t, 0x00, &mut ack);
        let mut e = Engine::new();
        let (p0, l0) = pat(&[0xA0, 0x00]);
        let (p1, l1) = pat(&[0x12, 0x00]); // only across the START: must not match
        e.set_rule(3, Some(Rule::new(Event::I2cMatch { scl: 0, sda: 1, pattern: p0, len: l0 })));
        e.set_rule(7, Some(Rule::new(Event::I2cMatch { scl: 0, sda: 1, pattern: p1, len: l1 })));
        assert_eq!((e.bus_lead, e.bus_group[3]), (1 << 3, 1 << 3 | 1 << 7));
        e.arm(1 << 3 | 1 << 7);
        let mut fired = Vec::new();
        for &(t, l) in &recs {
            e.di(t, l, &mut |i, t| fired.push((i, t)));
        }
        assert_eq!(fired, [(3, ack[1])]);
    }

    #[test]
    fn i2c_pattern_match() {
        // SCL = bit 0, SDA = bit 1. bytes with ACK after START
        let mut recs = vec![(0u64, 0b11u8)];
        let mut t = 100u64;
        let mut push = |recs: &mut Vec<(u64, u8)>, t: &mut u64, l: u8| {
            recs.push((*t, l));
            *t += 10;
        };
        let start = |recs: &mut Vec<(u64, u8)>, t: &mut u64, push: &mut dyn FnMut(&mut Vec<(u64, u8)>, &mut u64, u8)| {
            push(recs, t, 0b11);
            push(recs, t, 0b01); // SDA falls, SCL high
            push(recs, t, 0b00);
        };
        let mut ack_ticks = Vec::new();
        let mut byte = |recs: &mut Vec<(u64, u8)>, t: &mut u64, b: u8, push: &mut dyn FnMut(&mut Vec<(u64, u8)>, &mut u64, u8)| {
            for i in (0..9).rev() {
                let v = if i == 0 { 0 } else { (b >> (i - 1)) & 1 }; // ACK = 0
                push(recs, t, v << 1); // SDA with SCL low
                if i == 0 {
                    ack_ticks.push(*t);
                }
                push(recs, t, v << 1 | 1); // SCL high
                push(recs, t, v << 1); // SCL low
            }
        };
        start(&mut recs, &mut t, &mut push);
        byte(&mut recs, &mut t, 0xA0, &mut push);
        byte(&mut recs, &mut t, 0x00, &mut push);
        byte(&mut recs, &mut t, 0x12, &mut push);
        start(&mut recs, &mut t, &mut push); // repeated START
        byte(&mut recs, &mut t, 0x00, &mut push); // "A0 00" must not match across a START
        let (pattern, len) = pat(&[0xA0, 0x00]);
        let mut e = Engine::new();
        assert!(e.set_rule(0, Some(Rule::new(Event::I2cMatch { scl: 0, sda: 1, pattern, len }))));
        e.arm(1);
        let mut fired = Vec::new();
        for &(t, l) in &recs {
            e.di(t, l, &mut |i, t| fired.push((i, t)));
        }
        assert_eq!(fired, [(0, ack_ticks[1])]);
    }

    #[test]
    fn invalid_rules_rejected() {
        let mut e = Engine::new();
        assert!(!e.set_rule(0, Some(Rule::new(Event::DiEdge { ch: 8, edge: Edge::Both }))));
        assert!(!e.set_rule(0, Some(Rule::new(Event::AdWindow { ch: 0, enter: true, lo: 5, hi: 4 }))));
        let mut r = Rule::new(Event::DiPattern { mask: 1, value: 1 });
        r.push_step(0, Action::Da { ch: 2, value: 0 });
        assert!(!e.set_rule(0, Some(r)));
        assert!(!e.set_rule(MAX_RULES, None));
        e.arm(RuleMask::MAX);
        assert_eq!(e.armed(), 0);
    }

    /// All MAX_RULES rules work, the last one too; unarmed rules in between are skipped.
    #[test]
    fn all_rule_slots_fire() {
        let mut e = Engine::new();
        for i in 0..MAX_RULES {
            let mut r = Rule::new(Event::DiEdge { ch: (i % 8) as u8, edge: Edge::Rising });
            r.push_step(0, Action::Do { mask: 1, levels: 1 });
            assert!(e.set_rule(i, Some(r)));
        }
        let last = MAX_RULES - 1;
        e.arm(1 << last | 1 << 3);
        assert_eq!(e.armed(), 1 << last | 1 << 3);
        let mut fired = Vec::new();
        e.di(0, 0x00, &mut |i, t| fired.push((i, t)));
        // DI7 rising: rule 15 (ch 7); DI3 rising: rule 3 (ch 3). Rules 7 and 11 are not armed.
        e.di(10, 0x80, &mut |i, t| fired.push((i, t)));
        e.di(20, 0x88, &mut |i, t| fired.push((i, t)));
        assert_eq!(fired, [(last, 10), (3, 20)]);
    }

    /// Pops move the head; when the end is reached the entries move to the front. The order is
    /// always by tick (FIFO among equal ticks), checked against a sorted Vec.
    #[test]
    fn schedule_head_and_compaction() {
        let mut s = Schedule::<8>::new();
        let mut model: Vec<(u64, u8)> = Vec::new();
        let mut seed = 12345u32;
        let mut rnd = |m: u32| {
            seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12_345);
            (seed >> 16) % m
        };
        let mut serial = 0u8;
        for _ in 0..2000 {
            if rnd(3) != 0 && model.len() < 8 {
                let t = rnd(50) as u64;
                serial = serial.wrapping_add(1);
                assert!(s.push(t, Action::Seq { slot: serial }));
                let pos = model.partition_point(|e| e.0 <= t);
                model.insert(pos, (t, serial));
            } else if let Some((t, a)) = s.pop() {
                let (mt, ms) = model.remove(0);
                assert_eq!((t, a), (mt, Action::Seq { slot: ms }));
            } else {
                assert!(model.is_empty());
            }
            assert_eq!(s.len(), model.len());
        }
        // full: refused
        while s.len() < 8 {
            s.push(1, Action::Seq { slot: 0 });
        }
        assert!(!s.push(1, Action::Seq { slot: 0 }));
    }

    #[test]
    fn schedule_retain() {
        let mut s = Schedule::<8>::new();
        for (t, slot) in [(30, 1), (10, 2), (20, 1), (40, 3)] {
            assert!(s.push(t, Action::Seq { slot }));
        }
        s.retain(|e| e.1 != Action::Seq { slot: 1 });
        assert_eq!(s.pop(), Some((10, Action::Seq { slot: 2 })));
        assert_eq!(s.pop(), Some((40, Action::Seq { slot: 3 })));
        assert_eq!(s.pop(), None);
    }

    #[test]
    fn schedule_keeps_order() {
        let mut s = Schedule::<4>::new();
        let a = |l| Action::Do { mask: crate::DO_MASK, levels: l };
        assert!(s.push(30, a(3)));
        assert!(s.push(10, a(1)));
        assert!(s.push(30, a(4)));
        assert!(s.push(20, a(2)));
        assert!(!s.push(5, a(0)));
        let order: Vec<_> = core::iter::from_fn(|| s.pop()).map(|e| e.0).collect();
        assert_eq!(order, [10, 20, 30, 30]);
    }
}

