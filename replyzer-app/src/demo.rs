//! Simulated device speaking the real wire protocol (for UI development without hardware).
//!
//! DI0 UART 115200 / DI1-3 SPI (CS,SCK,MOSI) 1 MHz / DI4-5 I2C (SCL,SDA) 100 kHz /
//! DI6 PWM 2 kHz 30 % / DI7 1 kHz square.
//! ADC0: 200 Hz sine, ADC1: DA0 through a 100 µs RC (loopback).
//!
//! Loopback mode (for `replyzer-test --demo`): DO0..7 are wired to DI0..7 (1 tick delay).

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::Receiver;
use std::time::{Duration, Instant};

use replyzer_protocol::analog::{self, MisoFrame};
use replyzer_protocol::frame::{self, FrameReceiver};
use replyzer_protocol::msg::{
    ANALOG_BLOCK_MAX_SAMPLES, CaptureConfig, DevMsg, DeviceInfo, DiBlockBuilder, HostMsg, Status,
    nack, ty,
};
use replyzer_protocol::trigger::{Action, Engine};
use replyzer_protocol::wave::{WAVE_CHUNK, WAVE_POINTS, WaveCfg};
use replyzer_protocol::{BASE_TICK_HZ, DO_MASK, MAX_FRAME, MAX_PAYLOAD, PROTOCOL_VERSION};

use crate::link::Pump;

const PERIOD_S: f64 = 0.010;
/// Same lead time as the firmware's SetDo.
const DO_LEAD_S: f64 = 100e-6;

struct Pattern {
    period: u64,
    initial: u8,
    /// (offset, levels) within one period, sorted, offset > 0.
    records: Vec<(u64, u8)>,
}

#[derive(Default)]
struct Sig {
    edges: Vec<(f64, bool)>,
    level: bool,
}

impl Sig {
    fn idle(level: bool) -> Self {
        Self { edges: Vec::new(), level }
    }
    fn set(&mut self, t: f64, v: bool) {
        if v != self.level {
            self.edges.push((t, v));
            self.level = v;
        }
    }
}

fn build_pattern(tick_hz: u32) -> Pattern {
    let mut sig: Vec<Sig> = vec![
        Sig::idle(true),  // 0 UART
        Sig::idle(true),  // 1 CS
        Sig::idle(false), // 2 SCK
        Sig::idle(false), // 3 MOSI
        Sig::idle(true),  // 4 SCL
        Sig::idle(true),  // 5 SDA
        Sig::idle(false), // 6 PWM
        Sig::idle(false), // 7 square
    ];
    let initial: u8 = sig.iter().enumerate().map(|(i, s)| (s.level as u8) << i).sum();

    // UART
    let bt = 1.0 / 115_200.0;
    let mut t = 0.5e-3;
    for &b in b"Hello Shrike!\r\n" {
        let mut bits = vec![false];
        bits.extend((0..8).map(|i| b >> i & 1 != 0));
        bits.push(true);
        for v in bits {
            sig[0].set(t, v);
            t += bt;
        }
        t += bt; // one idle bit
    }

    // SPI mode 0, 1 MHz
    let half = 0.5e-6;
    let mut t = 2.0e-3;
    sig[1].set(t, false);
    for &b in &[0x9Fu8, 0xEF, 0x40, 0x18] {
        for i in (0..8).rev() {
            sig[2].set(t, false);
            sig[3].set(t, b >> i & 1 != 0);
            sig[2].set(t + half, true);
            t += 2.0 * half;
        }
    }
    sig[2].set(t, false);
    sig[1].set(t + half, true);
    sig[3].set(t + half, false);

    // I2C 100 kHz: write 0x50 [00 12], then read 0x50 -> A5 (NACK)
    let q = 2.5e-6;
    let i2c_tx = |sig: &mut Vec<Sig>, mut t: f64, bytes: &[(u8, bool)]| -> f64 {
        sig[5].set(t, false); // START
        t += 2.0 * q;
        sig[4].set(t, false);
        for &(b, ack) in bytes {
            for bit in (0..9).rev() {
                let v = if bit == 0 { !ack } else { b >> (bit - 1) & 1 != 0 };
                sig[5].set(t + q, v);
                sig[4].set(t + 2.0 * q, true);
                sig[4].set(t + 4.0 * q, false);
                t += 4.0 * q;
            }
        }
        sig[5].set(t + q, false);
        sig[4].set(t + 2.0 * q, true);
        sig[5].set(t + 4.0 * q, true); // STOP
        t + 4.0 * q
    };
    i2c_tx(&mut sig, 4.0e-3, &[(0xA0, true), (0x00, true), (0x12, true)]);
    i2c_tx(&mut sig, 6.0e-3, &[(0xA1, true), (0xA5, false)]);

    // PWM 2 kHz 30 %, square 1 kHz
    for k in 0..20 {
        let t = k as f64 * 0.5e-3;
        sig[6].set(t + 1e-9, true);
        sig[6].set(t + 0.15e-3, false);
    }
    for k in 0..10 {
        let t = k as f64 * 1e-3;
        sig[7].set(t + 1e-9, true);
        sig[7].set(t + 0.5e-3, false);
    }

    let mut all: Vec<(u64, u8, bool)> = Vec::new();
    for (ch, s) in sig.iter().enumerate() {
        for &(t, v) in &s.edges {
            let tick = ((t * tick_hz as f64).round() as u64).max(1);
            all.push((tick, ch as u8, v));
        }
    }
    all.sort_by_key(|e| e.0);
    let mut records: Vec<(u64, u8)> = Vec::new();
    let mut lv = initial;
    for (t, ch, v) in all {
        lv = if v { lv | 1 << ch } else { lv & !(1 << ch) };
        match records.last_mut() {
            Some(last) if last.0 == t => last.1 = lv,
            _ => records.push((t, lv)),
        }
    }
    Pattern { period: (PERIOD_S * tick_hz as f64).round() as u64, initial, records }
}

struct Device {
    pump: Pump,
    loopback: bool,
    /// Scheduled DO changes (tick, levels) not yet reflected on DI (loopback mode).
    do_pending: Vec<(u64, u8)>,
    booted: Instant,
    cfg: CaptureConfig,
    running: bool,
    t_start: Instant,
    gen_until: u64,
    next_analog: u64,
    pattern: Pattern,
    last_di: u8,
    da: [u16; 2],
    adc1_state: f64,
    rng: u32,
    buf: Vec<u8>,
    engine: Engine,
    do_level: u8,
    /// DA / waveform actions scheduled by triggers.
    da_pending: Vec<(u64, Action)>,
    wave_table: [[u16; WAVE_POINTS]; 2],
    wave_cfg: [WaveCfg; 2],
    /// Start tick of the running waveform per channel.
    wave_on: [Option<u64>; 2],
    /// Send time of the command being handled.
    cmd_time: Option<Instant>,
    /// DO sequences (UART / SPI / I2C transmit), as uploaded.
    seqs: [Vec<replyzer_protocol::seq::SeqEv>; replyzer_protocol::seq::MAX_SEQ_SLOTS],
    /// Calibration stored with SetCal (the board keeps it in its flash).
    cal: Option<replyzer_protocol::msg::Calibration>,
}

impl Device {
    fn send(&mut self, m: &DevMsg) {
        let mut payload = [0u8; MAX_PAYLOAD];
        let n = m.encode(&mut payload).expect("encode");
        self.send_payload(&payload[..n]);
    }

    fn send_payload(&mut self, payload: &[u8]) {
        self.buf.resize(MAX_FRAME, 0);
        let n = frame::encode(payload, &mut self.buf).expect("frame");
        let bytes = self.buf[..n].to_vec();
        self.pump.feed(&bytes);
    }

    fn tick_hz(&self) -> u32 {
        self.cfg.tick_hz()
    }

    /// Current tick; while a command is handled, the tick at which it was sent (the firmware
    /// handles commands as they arrive, the demo thread only every few ms).
    fn now_tick(&self) -> u64 {
        let at = self.cmd_time.unwrap_or_else(Instant::now);
        (at.saturating_duration_since(self.t_start).as_secs_f64() * self.tick_hz() as f64) as u64
    }

    fn noise(&mut self) -> f64 {
        self.rng = self.rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        (self.rng >> 8) as f64 / (1u32 << 24) as f64 - 0.5
    }

    fn handle(&mut self, m: HostMsg) {
        match m {
            HostMsg::Hello => self.send(&DevMsg::HelloAck(DeviceInfo {
                protocol: PROTOCOL_VERSION,
                firmware: 0xDE00,
                fpga: analog::FPGA_FRAME_VERSION,
                base_tick_hz: BASE_TICK_HZ,
                mode: 0,
                board_id: *b"DEMO0001",
                cal: self.cal,
                crash: None,
            })),
            HostMsg::GetStatus => {
                // FPGA frames run all the time at 50k/s with ~1000-clock windows
                let frames = (self.booted.elapsed().as_secs_f64() * 50_000.0) as u32;
                // the simulated inputs now, as the FPGA's triangle sums (W = 1000 * 1001 for two 1000-clock windows)
                let t = self.booted.elapsed().as_secs_f64();
                let a0 = 1.65 + 1.2 * (2.0 * std::f64::consts::PI * 200.0 * t).sin();
                let w = 1000 * 1001u64;
                let tri = [a0, self.adc1_state].map(|v| {
                    let raw = crate::capture::volts_to_raw(v) as u64;
                    (w - raw * w / 65535) as u32
                });
                let miso = analog::pack_miso(&MisoFrame { seq: frames as u8 & 0xF, window_len: 1000, tri });
                let di = if self.running || !self.loopback {
                    self.last_di
                } else {
                    self.do_pending.last().map_or(self.last_di, |e| e.1 & DO_MASK)
                };
                self.send(&DevMsg::Status(Status {
                    running: self.running,
                    di,
                    an_frames: frames,
                    miso,
                    armed: self.engine.armed(),
                    ..Default::default()
                }))
            }
            HostMsg::Start(c) => {
                self.cfg = c;
                self.running = true;
                self.t_start = self.cmd_time.unwrap_or_else(Instant::now);
                self.gen_until = 0;
                self.next_analog = 0;
                self.engine.reset();
                self.da_pending.clear();
                self.pattern = build_pattern(self.tick_hz());
                if self.loopback {
                    // keep the DI level that the current DO drives
                    if let Some(&(_, lv)) = self.do_pending.last() {
                        self.last_di = lv & DO_MASK;
                    }
                    self.do_pending.clear();
                    self.pattern.initial = self.last_di;
                } else {
                    self.last_di = self.pattern.initial;
                }
                self.send(&DevMsg::CaptureStarted {
                    tick_hz: self.tick_hz(),
                    analog_period_ticks: self.analog_period(),
                });
                let mut b = [0u8; 16];
                let mut db = DiBlockBuilder::new(&mut b, 0);
                db.push(0, self.pattern.initial);
                let p = db.payload().to_vec();
                self.send_payload(&p);
                let da = self.da;
                self.send(&DevMsg::DaEvent { tick: 0, ch: da });
                // like the firmware: a running waveform restarts with the capture
                for ch in 0..2u8 {
                    if self.wave_on[ch as usize].is_some() {
                        self.wave_on[ch as usize] = Some(0);
                        self.send(&DevMsg::WaveEvent { tick: 0, ch, on: true });
                    }
                }
            }
            HostMsg::Stop => {
                if self.running {
                    self.generate();
                    self.running = false;
                    let tick = self.gen_until;
                    self.send(&DevMsg::CaptureStopped { tick });
                }
            }
            HostMsg::SetRule { idx, rule } => {
                if !self.engine.set_rule(idx as usize, rule) {
                    self.send(&DevMsg::Nack { cmd: ty::SET_RULE, code: nack::BAD_ARGUMENT });
                }
            }
            HostMsg::Arm { mask } => self.engine.arm(mask),
            HostMsg::SetDo { levels } => {
                self.do_level = levels & DO_MASK;
                if self.running {
                    let tick = self.now_tick() + (DO_LEAD_S * self.tick_hz() as f64) as u64;
                    self.do_pending.push((tick, levels));
                    self.send(&DevMsg::DoEvent { tick, levels });
                } else {
                    // idle: remember only the latest level
                    self.do_pending = vec![(0, levels)];
                }
            }
            HostMsg::SetDa { ch, value } => {
                let tick = self.now_tick();
                self.apply_da(tick, Action::Da { ch, value });
            }
            HostMsg::Wave { ch, on } => {
                let tick = self.now_tick();
                self.apply_da(tick, Action::Wave { ch, on });
            }
            HostMsg::SetWaveTable { ch, chunk, data } => {
                let at = chunk as usize * WAVE_CHUNK;
                self.wave_table[ch as usize][at..at + WAVE_CHUNK].copy_from_slice(&data);
            }
            HostMsg::SetWave { ch, cfg } => self.wave_cfg[ch as usize] = cfg,
            // open-drain only matters electrically; the demo shows logical levels
            HostMsg::DoConfig { .. } => {}
            HostMsg::SetSeq { slot, len } => {
                self.seqs[slot as usize].clear();
                // all sequences share one pool, as on the device
                let others: usize = self.seqs.iter().map(Vec::len).sum();
                if others + len as usize > replyzer_protocol::seq::SEQ_POOL_EVENTS {
                    self.send(&DevMsg::Nack { cmd: replyzer_protocol::msg::ty::SET_SEQ, code: nack::NO_ROOM });
                } else {
                    self.seqs[slot as usize].resize(len as usize, Default::default());
                }
            }
            HostMsg::SeqData { slot, index, n, ev } => {
                let s = &mut self.seqs[slot as usize];
                for (k, e) in ev[..n as usize].iter().enumerate() {
                    if let Some(d) = s.get_mut(index as usize + k) {
                        *d = *e;
                    }
                }
            }
            // the demo has no bootloader
            HostMsg::Reboot { .. } => {}
            // the simulated inputs are always driven
            HostMsg::DiPull { .. } => {}
            // the demo does not crash
            HostMsg::CrashTest { .. } => {}
            // kept while the demo runs, as the board keeps it in its flash
            HostMsg::SetCal(c) => {
                if self.running {
                    self.send(&DevMsg::Nack { cmd: replyzer_protocol::msg::ty::SET_CAL, code: nack::BUSY });
                } else {
                    self.cal = Some(c);
                    self.send(&DevMsg::CalSaved);
                }
            }
            HostMsg::PlaySeq { slot } => {
                let tick = self.now_tick() + (DO_LEAD_S * self.tick_hz() as f64) as u64;
                self.play_seq(slot, tick);
            }
        }
    }

    fn generate(&mut self) {
        let now = self.now_tick();
        if now <= self.gen_until {
            return;
        }
        let (from, to) = (self.gen_until, now);

        // DI: replay the periodic pattern over (from, to], or follow DO in loopback mode.
        // Every DI change goes through the trigger engine; in loopback mode a triggered DO
        // change feeds back into DI within the same pass (time order is kept).
        let period = self.pattern.period.max(1);
        let mut events: Vec<(u64, u8)> = Vec::new();
        if self.loopback {
            loop {
                self.do_pending.sort_by_key(|e| e.0);
                let next = self.do_pending.first().copied().filter(|e| e.0 < to);
                // UART receive conditions fire without a DI change: check them in time order so
                // their actions land in this pass instead of being squeezed into the next one
                let mut fired = Vec::new();
                self.engine.advance(next.map_or(to, |e| e.0), &mut |i, t| fired.push((i, t)));
                if !fired.is_empty() {
                    for (i, t) in fired {
                        self.on_fire(i, t);
                    }
                    continue;
                }
                match next {
                    Some((t, lv)) => {
                        self.do_pending.remove(0);
                        let lv = lv & DO_MASK;
                        if lv != self.last_di {
                            self.last_di = lv;
                            let tick = (t + 1).max(from + 1);
                            events.push((tick, lv));
                            self.trigger_di(tick, lv);
                        }
                    }
                    _ => break,
                }
            }
        } else {
            let mut k = from / period;
            'outer: while k * period < to {
                let base = k * period;
                for &(off, lv) in &self.pattern.records {
                    let t = base + off;
                    if t <= from {
                        continue;
                    }
                    if t > to {
                        break 'outer;
                    }
                    if lv != self.last_di {
                        self.last_di = lv;
                        events.push((t, lv));
                    }
                }
                k += 1;
            }
            for &(t, lv) in &events {
                self.trigger_di(t, lv);
            }
        }
        let mut i = 0;
        while i < events.len() {
            let mut buf = [0u8; MAX_PAYLOAD];
            let mut b = DiBlockBuilder::new(&mut buf, events[i].0);
            while i < events.len() && b.push(events[i].0, events[i].1) {
                i += 1;
            }
            let p = b.payload().to_vec();
            self.send_payload(&p);
        }

        // Analog
        let ap = self.analog_period() as u64;
        if ap > 0 {
            let hz = self.tick_hz() as f64;
            let alpha = 1.0 - (-(ap as f64 / hz) / 100e-6).exp();
            while self.next_analog <= to {
                let first = self.next_analog;
                let mut raw = Vec::with_capacity(ANALOG_BLOCK_MAX_SAMPLES * 4);
                let mut n = 0;
                while n < ANALOG_BLOCK_MAX_SAMPLES && self.next_analog <= to {
                    self.apply_da_pending(self.next_analog);
                    let t = self.next_analog as f64 / hz;
                    let a0 = 1.65 + 1.2 * (2.0 * std::f64::consts::PI * 200.0 * t).sin()
                        + 0.004 * self.noise();
                    let target = self.da_value(self.next_analog, 0) as f64 / 65535.0 * 3.3;
                    self.adc1_state += (target - self.adc1_state) * alpha;
                    let a1 = self.adc1_state + 0.002 * self.noise();
                    let s = [a0, a1].map(crate::capture::volts_to_raw);
                    for r in s {
                        raw.extend_from_slice(&r.to_le_bytes());
                    }
                    self.trigger_ad(self.next_analog, s);
                    self.next_analog += ap;
                    n += 1;
                }
                let m = DevMsg::AnalogBlock { first_tick: first, period_ticks: ap as u32, raw: &raw };
                let mut payload = [0u8; MAX_PAYLOAD];
                let len = m.encode(&mut payload).expect("analog");
                self.send_payload(&payload[..len]);
            }
        }

        self.apply_da_pending(to);
        // UART receive conditions: complete characters whose stop bit has passed
        let mut fired = Vec::new();
        self.engine.advance(to, &mut |i, t| fired.push((i, t)));
        for (i, t) in fired {
            self.on_fire(i, t);
        }
        self.gen_until = to;
        let di = self.last_di;
        self.send(&DevMsg::Heartbeat { tick: to, di });
    }

    fn trigger_di(&mut self, tick: u64, levels: u8) {
        let mut fired = Vec::new();
        self.engine.di(tick, levels, &mut |i, t| fired.push((i, t)));
        for (i, t) in fired {
            self.on_fire(i, t);
        }
    }

    fn trigger_ad(&mut self, tick: u64, v: [u16; 2]) {
        let mut fired = Vec::new();
        self.engine.ad(tick, v, &mut |i, t| fired.push((i, t)));
        for (i, t) in fired {
            self.on_fire(i, t);
        }
    }

    /// Same behaviour as the firmware: report the fire and schedule the rule's steps.
    fn on_fire(&mut self, rule: usize, tick: u64) {
        self.send(&DevMsg::TriggerFired { rule: rule as u8, tick });
        let Some(r) = self.engine.rule(rule).copied() else { return };
        for s in r.steps() {
            let t = tick + s.offset as u64;
            match s.action {
                Action::Do { mask, levels } => {
                    self.do_level = ((self.do_level & !mask) | (levels & mask)) & DO_MASK;
                    if self.loopback {
                        self.do_pending.push((t, self.do_level));
                    }
                    let levels = self.do_level;
                    self.send(&DevMsg::DoEvent { tick: t, levels });
                }
                Action::Da { .. } | Action::Wave { .. } => self.da_pending.push((t, s.action)),
                Action::Seq { slot } => self.play_seq(slot, t),
            }
        }
    }

    fn apply_da_pending(&mut self, upto: u64) {
        self.da_pending.sort_by_key(|e| e.0);
        while let Some(&(t, a)) = self.da_pending.first().filter(|e| e.0 <= upto) {
            self.da_pending.remove(0);
            self.apply_da(t, a);
        }
    }

    /// Same rules as the firmware: SetDa stops the waveform of its channel.
    fn apply_da(&mut self, tick: u64, a: Action) {
        match a {
            Action::Da { ch, value } => {
                let c = ch as usize & 1;
                if self.wave_on[c].take().is_some() && self.running {
                    self.send(&DevMsg::WaveEvent { tick, ch, on: false });
                }
                self.da[c] = value;
                if self.running {
                    let ch = self.da;
                    self.send(&DevMsg::DaEvent { tick, ch });
                }
            }
            Action::Wave { ch, on } => {
                let c = ch as usize & 1;
                let was = self.wave_on[c].is_some();
                self.wave_on[c] = on.then_some(tick);
                if self.running && (on || was) {
                    self.send(&DevMsg::WaveEvent { tick, ch, on });
                }
            }
            Action::Do { .. } | Action::Seq { .. } => {}
        }
    }

    /// Like the firmware: report the start; in loopback mode the DO changes appear on DI.
    fn play_seq(&mut self, slot: u8, tick: u64) {
        let Some(ev) = self.seqs.get_mut(slot as usize).map(std::mem::take) else { return };
        for e in &ev {
            self.do_level = ((self.do_level & !e.mask) | (e.levels & e.mask)) & DO_MASK;
            if self.loopback {
                self.do_pending.push((tick + e.offset as u64, self.do_level));
            }
        }
        self.seqs[slot as usize] = ev;
        if self.running {
            self.send(&DevMsg::SeqPlayed { slot, tick });
        }
    }

    /// AD sample period in ticks (one sample per ANALOG_DECIM frames, like the device), 0 = off.
    fn analog_period(&self) -> u32 {
        if self.cfg.analog {
            replyzer_protocol::analog::ANALOG_DECIM * replyzer_protocol::analog::frame_ticks(self.cfg.tick_div)
        } else {
            0
        }
    }

    /// DA output of `ch` at `tick` (waveform or held value). Ends the waveform after its cycles.
    fn da_value(&mut self, tick: u64, ch: usize) -> u16 {
        let Some(start) = self.wave_on[ch] else { return self.da[ch] };
        let ft = self.tick_hz() as f64 / replyzer_protocol::analog::FRAME_HZ as f64;
        let k = (tick.saturating_sub(start) as f64 / ft) as u64;
        match self.wave_cfg[ch].value_at_frame(&self.wave_table[ch], k) {
            Some(v) => v,
            None => {
                self.wave_on[ch] = None;
                let n = self.wave_cfg[ch].length_frames().unwrap_or(0);
                let end = start + (n as f64 * ft) as u64;
                if self.running {
                    self.send(&DevMsg::WaveEvent { tick: end, ch: ch as u8, on: false });
                }
                self.da[ch]
            }
        }
    }
}

pub fn run(cmd_rx: Receiver<(Instant, Vec<u8>)>, pump: Pump, stop: Arc<AtomicBool>, loopback: bool) {
    let cfg = CaptureConfig::default();
    let mut dev = Device {
        pump,
        loopback,
        do_pending: Vec::new(),
        booted: Instant::now(),
        cfg,
        running: false,
        t_start: Instant::now(),
        gen_until: 0,
        next_analog: 0,
        pattern: build_pattern(cfg.tick_hz()),
        last_di: 0,
        da: [0, 0],
        adc1_state: 0.0,
        rng: 1,
        buf: Vec::new(),
        engine: Engine::new(),
        do_level: 0,
        da_pending: Vec::new(),
        wave_table: [[0; WAVE_POINTS]; 2],
        wave_cfg: [WaveCfg::default(); 2],
        wave_on: [None; 2],
        cmd_time: None,
        seqs: Default::default(),
        cal: None,
    };
    let mut rx = Box::new(FrameReceiver::<{ MAX_FRAME }>::new());
    while !stop.load(Ordering::Relaxed) {
        while let Ok((at, bytes)) = cmd_rx.try_recv() {
            let mut msgs = Vec::new();
            rx.feed(&bytes, |r| {
                if let Ok(m) = r.and_then(HostMsg::decode) {
                    msgs.push(m);
                }
            });
            dev.cmd_time = Some(at);
            for m in msgs {
                dev.handle(m);
            }
            dev.cmd_time = None;
        }
        if dev.running {
            dev.generate();
        }
        std::thread::sleep(Duration::from_millis(1));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pattern_is_periodic_and_decodable() {
        let p = build_pattern(10_000_000);
        assert_eq!(p.period, 100_000);
        assert!(p.records.iter().all(|r| r.0 > 0 && r.0 < p.period));
        assert_eq!(p.records.last().unwrap().1, p.initial);

        let mut recs = vec![(0u64, p.initial)];
        recs.extend(p.records.iter().copied());
        let mut uart = crate::decode::Config::Uart(Default::default()).build(10_000_000);
        let ev = crate::decode::testutil::run(uart.as_mut(), &recs, p.period);
        let text: String = ev.iter().map(|e| e.value.unwrap() as u8 as char).collect();
        assert_eq!(text, "Hello Shrike!\r\n");

        let mut i2c = crate::decode::Config::I2c(Default::default()).build(10_000_000);
        let ev = crate::decode::testutil::run(i2c.as_mut(), &recs, p.period);
        let texts: Vec<_> = ev.iter().map(|e| e.text.as_str()).collect();
        assert_eq!(texts, ["S", "Addr 50 W A", "00 A", "12 A", "P", "S", "Addr 50 R A", "A5 N", "P"]);
    }
}
