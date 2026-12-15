//! In-memory capture data. All times are 64-bit ticks of `tick_hz`.

use replyzer_protocol::ANALOG_CHANNELS;
use replyzer_protocol::analog::FRAME_HZ;

use crate::fgen::SentWave;

pub type AnalogSample = (u64, [u16; ANALOG_CHANNELS]);

/// Function generator output on one DAC channel between `start` and `end` (open while running).
#[derive(Debug, Clone)]
pub struct WaveSeg {
    pub ch: u8,
    pub start: u64,
    pub end: Option<u64>,
    pub wave: SentWave,
}

/// Keep at most this many DI records / analog samples (oldest half is dropped).
const MAX_DI: usize = 20_000_000;
const MAX_ANALOG: usize = 20_000_000;
const MAX_FIRED: usize = 1_000_000;

pub struct Capture {
    pub tick_hz: u32,
    pub analog_period: u32,
    /// DI change records `(tick, levels)`, sorted.
    pub di: Vec<(u64, u8)>,
    pub analog: Vec<AnalogSample>,
    pub do_ev: Vec<(u64, u8)>,
    pub da_ev: Vec<AnalogSample>,
    /// Trigger fires `(tick, rule)`.
    pub fired: Vec<(u64, u8)>,
    /// Function generator segments, in start order.
    pub waves: Vec<WaveSeg>,
    /// Data is complete up to this tick.
    pub end_tick: u64,
    /// Data before this tick has been discarded.
    pub begin_tick: u64,
}

impl Capture {
    pub fn new(tick_hz: u32, analog_period: u32) -> Self {
        Self {
            tick_hz: tick_hz.max(1),
            analog_period,
            di: Vec::new(),
            analog: Vec::new(),
            do_ev: Vec::new(),
            da_ev: Vec::new(),
            fired: Vec::new(),
            waves: Vec::new(),
            end_tick: 0,
            begin_tick: 0,
        }
    }

    /// DAC update period (one analog frame) in ticks.
    pub fn frame_ticks(&self) -> f64 {
        self.tick_hz as f64 / FRAME_HZ as f64
    }

    /// Waveform started / stopped on `ch`. `wave` = what the device was loaded with.
    pub fn wave_event(&mut self, tick: u64, ch: u8, on: bool, wave: Option<SentWave>) {
        // a start or a stop closes the running segment of this channel
        if let Some(seg) = self.waves.iter_mut().rev().find(|s| s.ch == ch && s.end.is_none()) {
            seg.end = Some(tick);
        }
        if let (true, Some(wave)) = (on, wave) {
            self.waves.push(WaveSeg { ch, start: tick, end: None, wave });
        }
    }

    pub fn is_empty(&self) -> bool {
        self.di.is_empty() && self.analog.is_empty()
    }

    pub fn seconds(&self, ticks: f64) -> f64 {
        ticks / self.tick_hz as f64
    }

    pub fn push_di(&mut self, tick: u64, levels: u8) {
        if let Some(&(t, l)) = self.di.last() {
            if l == levels || tick < t {
                return;
            }
        }
        self.di.push((tick, levels));
        self.end_tick = self.end_tick.max(tick);
    }

    pub fn push_analog(&mut self, s: AnalogSample) {
        if self.analog.last().is_some_and(|l| l.0 >= s.0) {
            return;
        }
        self.analog.push(s);
        self.end_tick = self.end_tick.max(s.0);
    }

    pub fn heartbeat(&mut self, tick: u64) {
        self.end_tick = self.end_tick.max(tick);
    }

    /// Drop the oldest half when over the limit. Returns the number of DI records removed.
    pub fn trim(&mut self) -> usize {
        let mut removed = 0;
        if self.di.len() > MAX_DI {
            removed = self.di.len() / 2;
            self.di.drain(..removed);
            self.begin_tick = self.begin_tick.max(self.di[0].0);
        }
        if self.analog.len() > MAX_ANALOG {
            let n = self.analog.len() / 2;
            self.analog.drain(..n);
            self.begin_tick = self.begin_tick.max(self.analog[0].0);
        }
        if self.fired.len() > MAX_FIRED {
            self.fired.drain(..self.fired.len() / 2);
        }
        removed
    }

    /// Drops everything older than `tick`; the DI / DO / DA state just before it is kept.
    /// Returns the number of DI records removed (decoders adjust their position).
    pub fn drop_before(&mut self, tick: u64) -> usize {
        fn keep_state<T>(v: &mut Vec<(u64, T)>, tick: u64) -> usize {
            let n = v.partition_point(|r| r.0 < tick).saturating_sub(1);
            v.drain(..n);
            n
        }
        let removed = keep_state(&mut self.di, tick);
        keep_state(&mut self.do_ev, tick);
        keep_state(&mut self.da_ev, tick);
        let a = self.analog.partition_point(|r| r.0 < tick);
        self.analog.drain(..a);
        let f = self.fired.partition_point(|r| r.0 < tick);
        self.fired.drain(..f);
        self.waves.retain(|w| w.end.is_none_or(|e| e >= tick));
        self.begin_tick = self.begin_tick.max(tick);
        removed
    }

    /// Drops everything after `tick` (end of a single-shot or timed capture).
    pub fn drop_after(&mut self, tick: u64) {
        let i = self.di.partition_point(|r| r.0 <= tick);
        self.di.truncate(i);
        let i = self.analog.partition_point(|r| r.0 <= tick);
        self.analog.truncate(i);
        let i = self.do_ev.partition_point(|r| r.0 <= tick);
        self.do_ev.truncate(i);
        let i = self.da_ev.partition_point(|r| r.0 <= tick);
        self.da_ev.truncate(i);
        let i = self.fired.partition_point(|r| r.0 <= tick);
        self.fired.truncate(i);
        self.waves.retain(|w| w.start <= tick);
        for w in &mut self.waves {
            if w.end.is_none_or(|e| e > tick) {
                w.end = Some(tick);
            }
        }
        self.end_tick = self.end_tick.min(tick);
    }

    /// DI state at `tick`.
    pub fn di_at(&self, tick: u64) -> u8 {
        let i = self.di.partition_point(|r| r.0 <= tick);
        if i == 0 { self.di.first().map(|r| r.1).unwrap_or(0) } else { self.di[i - 1].1 }
    }

    pub fn analog_range(&self, t0: f64, t1: f64) -> std::ops::Range<usize> {
        let a = self.analog.partition_point(|r| (r.0 as f64) < t0).saturating_sub(1);
        let b = (self.analog.partition_point(|r| (r.0 as f64) < t1) + 1).min(self.analog.len());
        a..b.max(a)
    }
}

/// Human readable time with an SI prefix.
pub fn fmt_time(s: f64) -> String {
    let a = s.abs();
    let (v, unit) = if a >= 1.0 || a == 0.0 {
        (s, "s")
    } else if a >= 1e-3 {
        (s * 1e3, "ms")
    } else if a >= 1e-6 {
        (s * 1e6, "µs")
    } else {
        (s * 1e9, "ns")
    };
    let txt = format!("{v:.3}");
    let txt = txt.trim_end_matches('0').trim_end_matches('.');
    format!("{txt} {unit}")
}

/// Absolute time in seconds with resolution matching the tick (for tables).
pub fn fmt_time_abs(s: f64, tick_hz: u32) -> String {
    let digits = (tick_hz as f64).log10().ceil().clamp(0.0, 9.0) as usize;
    format!("{s:.digits$} s")
}

pub fn fmt_freq(hz: f64) -> String {
    let a = hz.abs();
    let (v, unit) = if a >= 1e6 {
        (hz / 1e6, "MHz")
    } else if a >= 1e3 {
        (hz / 1e3, "kHz")
    } else {
        (hz, "Hz")
    };
    let txt = format!("{v:.3}");
    let txt = txt.trim_end_matches('0').trim_end_matches('.');
    format!("{txt} {unit}")
}

pub const ADC_FULL_SCALE_V: f64 = 3.3;

pub fn raw_to_volts(raw: u16) -> f64 {
    raw as f64 / 65535.0 * ADC_FULL_SCALE_V
}

pub fn volts_to_raw(v: f64) -> u16 {
    (v / ADC_FULL_SCALE_V * 65535.0).round().clamp(0.0, 65535.0) as u16
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn time_format() {
        assert_eq!(fmt_time(0.0015), "1.5 ms");
        assert_eq!(fmt_time(2.0), "2 s");
        assert_eq!(fmt_time(1e-7), "100 ns");
    }

    #[test]
    fn di_lookup() {
        let mut c = Capture::new(10, 0);
        c.push_di(0, 1);
        c.push_di(10, 2);
        c.push_di(20, 3);
        assert_eq!(c.di_at(15), 2);
        assert_eq!(c.di_at(25), 3);
        c.push_di(30, 3); // unchanged level is not stored
        assert_eq!(c.di.len(), 3);
    }

    #[test]
    fn single_shot_window() {
        let mut c = Capture::new(1000, 10);
        for t in 0..10u64 {
            c.push_di(t * 100, (t % 2) as u8);
            c.push_analog((t * 100, [t as u16, 0]));
        }
        c.do_ev = vec![(50, 1), (450, 0), (950, 1)];
        c.fired = vec![(300, 0), (600, 1)];
        c.end_tick = 1000;
        // window 350..=650 around a trigger at 500
        let removed = c.drop_before(350);
        c.drop_after(650);
        // the record at 300 stays: it gives the DI level at 350
        assert_eq!(removed, 3);
        assert_eq!(c.di.first().unwrap().0, 300);
        assert_eq!(c.di.last().unwrap().0, 600);
        assert_eq!(c.di_at(350), 1);
        assert_eq!(c.analog.iter().map(|s| s.0).collect::<Vec<_>>(), [400, 500, 600]);
        assert_eq!(c.do_ev, [(50, 1), (450, 0)]);
        assert_eq!(c.fired, [(600, 1)]);
        assert_eq!((c.begin_tick, c.end_tick), (350, 650));
    }
}

// ---- calibration ---------------------------------------------------------------------

/// Two-point calibration per channel: `true = gain × nominal + offset` (volts).
/// Calculated by the assembly check / calibration wizard and stored in the board's flash;
/// the device reports it when it connects (`DeviceInfo::cal`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Calibration {
    /// AD input: true input voltage from the nominal reading.
    pub ad: [(f64, f64); 2],
    /// DA output: true output voltage from the nominal code voltage.
    pub da: [(f64, f64); 2],
}

impl Default for Calibration {
    fn default() -> Self {
        Self { ad: [(1.0, 0.0); 2], da: [(1.0, 0.0); 2] }
    }
}

impl Calibration {
    /// From the device's fixed-point form.
    pub fn from_device(c: &replyzer_protocol::msg::Calibration) -> Self {
        let f = |l: replyzer_protocol::msg::CalLine| (l.gain_micro as f64 * 1e-6, l.offset_uv as f64 * 1e-6);
        Self { ad: c.ad.map(f), da: c.da.map(f) }
    }

    /// To the device's fixed-point form (gain 1 ppm, offset 1 µV).
    pub fn to_device(&self) -> replyzer_protocol::msg::Calibration {
        let f = |(g, o): (f64, f64)| replyzer_protocol::msg::CalLine {
            gain_micro: (g * 1e6).round() as i32,
            offset_uv: (o * 1e6).round() as i32,
        };
        replyzer_protocol::msg::Calibration { ad: self.ad.map(f), da: self.da.map(f) }
    }
}

static CAL: std::sync::RwLock<Calibration> = std::sync::RwLock::new(Calibration { ad: [(1.0, 0.0); 2], da: [(1.0, 0.0); 2] });

/// Sets the calibration of the connected board.
pub fn set_calibration(c: Calibration) {
    *CAL.write().unwrap() = c;
}

pub fn calibration() -> Calibration {
    *CAL.read().unwrap()
}

/// AD `ch` reading → input voltage.
pub fn ad_volts(ch: usize, raw: u16) -> f64 {
    let (g, o) = calibration().ad[ch & 1];
    g * raw_to_volts(raw) + o
}

/// Input voltage → AD `ch` reading (trigger thresholds).
pub fn ad_raw(ch: usize, volts: f64) -> u16 {
    let (g, o) = calibration().ad[ch & 1];
    volts_to_raw((volts - o) / g)
}

/// Voltage difference → AD `ch` reading difference (hysteresis).
pub fn ad_raw_delta(ch: usize, volts: f64) -> u16 {
    let (g, _) = calibration().ad[ch & 1];
    volts_to_raw(volts / g)
}

/// Wanted DA `ch` output voltage → code.
pub fn da_code(ch: usize, volts: f64) -> u16 {
    let (g, o) = calibration().da[ch & 1];
    volts_to_raw((volts - o) / g)
}

/// DA `ch` code → output voltage.
pub fn da_volts(ch: usize, code: u16) -> f64 {
    let (g, o) = calibration().da[ch & 1];
    g * raw_to_volts(code) + o
}

/// Gain and offset from two points (nominal → true).
pub fn two_point(nominal: (f64, f64), truth: (f64, f64)) -> Option<(f64, f64)> {
    let dn = nominal.1 - nominal.0;
    if dn.abs() < 1e-6 {
        return None;
    }
    let g = (truth.1 - truth.0) / dn;
    (0.5..2.0).contains(&g).then(|| (g, truth.0 - g * nominal.0))
}
