//! DAC function generator: a 256-point table read by a 32-bit phase accumulator (DDS),
//! one sample per [`ANALOG_DECIM`] frames ([`ANALOG_HZ`], 10 kS/s): each value is held for that
//! many 20 µs frames. A waveform starts at any frame; its samples follow from there.
//!
//! The PC renders any shape (sine, square, ..., arbitrary) into the table with amplitude and
//! offset already applied, so the firmware only steps the phase. The same [`WaveCfg::value_at`]
//! lets the PC redraw exactly what the device output.

pub use crate::analog::{ANALOG_DECIM, ANALOG_HZ};

pub const WAVE_POINTS: usize = 256;
/// Table points per `SetWaveTable` message.
pub const WAVE_CHUNK: usize = 64;
pub const WAVE_CHUNKS: usize = WAVE_POINTS / WAVE_CHUNK;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct WaveCfg {
    /// Phase step per sample (2^32 = one table period; see [`ANALOG_HZ`]).
    pub phase_inc: u32,
    /// Phase at the first sample.
    pub phase0: u32,
    /// Number of periods to output, 0 = until stopped.
    pub cycles: u32,
    /// Linear interpolation between table points (off for square waves).
    pub interp: bool,
}

/// `phase_inc` for `freq_hz` at `sample_hz` samples per second.
pub fn phase_inc(freq_hz: f64, sample_hz: f64) -> u32 {
    // no_std: no f64::round; the value is clamped to be non-negative first
    let v = (freq_hz / sample_hz * 4_294_967_296.0).clamp(0.0, u32::MAX as f64);
    (v + 0.5).min(u32::MAX as f64) as u32
}

/// Actual output frequency of a `phase_inc`.
pub fn freq_of(inc: u32, sample_hz: f64) -> f64 {
    inc as f64 * sample_hz / 4_294_967_296.0
}

#[inline]
fn lookup(table: &[u16; WAVE_POINTS], phase: u32, interp: bool) -> u16 {
    let i = (phase >> 24) as usize;
    let a = table[i];
    if !interp {
        return a;
    }
    let b = table[(i + 1) % WAVE_POINTS] as i32;
    let frac = ((phase >> 8) & 0xFFFF) as i32; // 16-bit fraction
    (a as i32 + (((b - a as i32) * frac) >> 16)) as u16
}

impl WaveCfg {
    /// Output `f` frames after the start (each sample is held for [`ANALOG_DECIM`] frames).
    pub fn value_at_frame(&self, table: &[u16; WAVE_POINTS], f: u64) -> Option<u16> {
        self.value_at(table, f / ANALOG_DECIM as u64)
    }

    /// Sample `k` (samples after the start; closed form, for drawing). `None` after the last cycle.
    pub fn value_at(&self, table: &[u16; WAVE_POINTS], k: u64) -> Option<u16> {
        let total = self.phase0 as u64 + k * self.phase_inc as u64;
        if self.cycles != 0 && (total >> 32) >= self.cycles as u64 {
            return None;
        }
        Some(lookup(table, total as u32, self.interp))
    }

    /// Samples until the last cycle ends (`None` = continuous).
    pub fn length_samples(&self) -> Option<u64> {
        if self.cycles == 0 || self.phase_inc == 0 {
            return None;
        }
        let end = ((self.cycles as u64) << 32).saturating_sub(self.phase0 as u64);
        Some(end.div_ceil(self.phase_inc as u64))
    }

    /// Frames until the last cycle ends (`None` = continuous).
    pub fn length_frames(&self) -> Option<u64> {
        self.length_samples().map(|n| n * ANALOG_DECIM as u64)
    }
}

/// Incremental generator (firmware): same output as [`WaveCfg::value_at_frame`] without 64-bit
/// math, one call per frame; the table is read once per sample.
#[derive(Debug, Clone, Copy, Default)]
pub struct WaveRun {
    phase: u32,
    done_cycles: u32,
    /// Frames the held sample still lasts (0: the next frame takes a new sample).
    left: u8,
    held: u16,
}

impl WaveRun {
    pub fn start(cfg: &WaveCfg) -> Self {
        Self { phase: cfg.phase0, done_cycles: 0, left: 0, held: 0 }
    }

    /// Output of the next frame, or `None` when the configured number of cycles is complete.
    /// Inlined into the DAC loop (two per frame, 50k/s): a held sample costs a decrement.
    #[inline(always)]
    pub fn frame(&mut self, cfg: &WaveCfg, table: &[u16; WAVE_POINTS]) -> Option<u16> {
        if self.left == 0 {
            return self.new_sample(cfg, table);
        }
        self.left -= 1;
        Some(self.held)
    }

    /// The first frame of a sample.
    #[cfg_attr(all(target_arch = "arm", target_os = "none"), unsafe(link_section = ".data.ram_func"))]
    #[inline(never)]
    fn new_sample(&mut self, cfg: &WaveCfg, table: &[u16; WAVE_POINTS]) -> Option<u16> {
        self.held = self.next(cfg, table)?;
        self.left = ANALOG_DECIM as u8 - 1;
        Some(self.held)
    }

    /// Skips `n` frames (frames that could not be written in time): the output stays on the
    /// same time line as [`WaveCfg::value_at_frame`], which is what the PC draws.
    pub fn skip_frames(&mut self, cfg: &WaveCfg, table: &[u16; WAVE_POINTS], n: u32) {
        let held = n.min(self.left as u32);
        self.left -= held as u8;
        let n = n - held;
        if n == 0 {
            return;
        }
        // whole samples, then into the next one
        let d = ANALOG_DECIM;
        self.skip(cfg, n / d);
        if n % d != 0 {
            if let Some(v) = self.next(cfg, table) {
                self.held = v;
                self.left = (d - n % d) as u8;
            }
        }
    }

    /// Next sample, or `None` when the configured number of cycles is complete.
    #[inline(always)]
    pub fn next(&mut self, cfg: &WaveCfg, table: &[u16; WAVE_POINTS]) -> Option<u16> {
        if cfg.cycles != 0 && self.done_cycles >= cfg.cycles {
            return None;
        }
        let v = lookup(table, self.phase, cfg.interp);
        let (p, wrapped) = self.phase.overflowing_add(cfg.phase_inc);
        self.phase = p;
        self.done_cycles += wrapped as u32;
        Some(v)
    }

    /// Skips `n` samples.
    pub fn skip(&mut self, cfg: &WaveCfg, n: u32) {
        let total = self.phase as u64 + cfg.phase_inc as u64 * n as u64;
        self.phase = total as u32;
        self.done_cycles = self.done_cycles.saturating_add((total >> 32) as u32);
    }
}

#[cfg(test)]
mod skip_tests {
    use super::*;

    #[test]
    fn frames_hold_each_sample() {
        let table: [u16; WAVE_POINTS] = core::array::from_fn(|i| i as u16 * 100);
        let cfg = WaveCfg { phase_inc: phase_inc(733.0, ANALOG_HZ as f64), phase0: 0x1234_5678, cycles: 3, interp: true };
        let mut r = WaveRun::start(&cfg);
        let n = cfg.length_frames().unwrap();
        for f in 0..n + 20 {
            assert_eq!(r.frame(&cfg, &table), cfg.value_at_frame(&table, f), "frame {f}");
        }
        // skipping any number of frames keeps the time line
        for skip in [1u32, 3, 4, 5, 6, 12, 101] {
            let mut r = WaveRun::start(&cfg);
            for _ in 0..7 {
                r.frame(&cfg, &table);
            }
            r.skip_frames(&cfg, &table, skip);
            for f in 7 + skip as u64..7 + skip as u64 + 12 {
                assert_eq!(r.frame(&cfg, &table), cfg.value_at_frame(&table, f), "skip {skip} frame {f}");
            }
        }
    }

    #[test]
    fn skip_keeps_the_time_line() {
        let table: [u16; WAVE_POINTS] = core::array::from_fn(|i| i as u16 * 100);
        let cfg = WaveCfg { phase_inc: phase_inc(73.3, ANALOG_HZ as f64), phase0: 0x1234_5678, cycles: 40, interp: true };
        let mut r = WaveRun::start(&cfg);
        for _ in 0..10 {
            r.next(&cfg, &table);
        }
        r.skip(&cfg, 1234);
        assert_eq!(r.next(&cfg, &table), cfg.value_at(&table, 10 + 1234));
        // past the last cycle: stays done
        r.skip(&cfg, 1_000_000);
        assert_eq!(r.next(&cfg, &table), None);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ramp() -> [u16; WAVE_POINTS] {
        core::array::from_fn(|i| (i * 256) as u16)
    }

    #[test]
    fn incremental_matches_closed_form() {
        let t = ramp();
        for cfg in [
            WaveCfg { phase_inc: phase_inc(100.0, ANALOG_HZ as f64), phase0: 0, cycles: 3, interp: true },
            WaveCfg { phase_inc: phase_inc(33.3, ANALOG_HZ as f64), phase0: 0x8000_0000, cycles: 2, interp: false },
            WaveCfg { phase_inc: 12_345_678, phase0: 7, cycles: 0, interp: true },
        ] {
            let mut run = WaveRun::start(&cfg);
            for k in 0..1000u64 {
                assert_eq!(run.next(&cfg, &t), cfg.value_at(&t, k), "k={k} {cfg:?}");
            }
        }
    }

    #[test]
    fn cycle_count_and_length() {
        let t = ramp();
        // 100 Hz at 10 kS/s = 100 samples per cycle, 3 cycles = 300 samples = 1500 frames
        let cfg = WaveCfg { phase_inc: phase_inc(100.0, ANALOG_HZ as f64), phase0: 0, cycles: 3, interp: false };
        assert_eq!(cfg.length_samples(), Some(300));
        assert_eq!(cfg.length_frames(), Some(1500));
        assert!(cfg.value_at(&t, 299).is_some());
        assert!(cfg.value_at(&t, 300).is_none());
        assert!(cfg.value_at_frame(&t, 1499).is_some());
        assert!(cfg.value_at_frame(&t, 1500).is_none());
        assert!((freq_of(cfg.phase_inc, ANALOG_HZ as f64) - 100.0).abs() < 1e-3);
    }

    #[test]
    fn interpolation_is_between_points() {
        let t = ramp();
        let cfg = WaveCfg { phase_inc: 1 << 23, phase0: 0, cycles: 0, interp: true };
        // half a table step per sample
        assert_eq!(cfg.value_at(&t, 1), Some(128));
        assert_eq!(cfg.value_at(&t, 2), Some(256));
    }
}
