//! Function generator settings (what the user edits) → 256-point table + DDS config for the device.

use std::sync::Arc;

use serde::{Deserialize, Serialize};
use replyzer_protocol::analog::ANALOG_HZ;
use replyzer_protocol::msg::HostMsg;
use replyzer_protocol::wave::{self, WAVE_CHUNK, WAVE_CHUNKS, WAVE_POINTS, WaveCfg};

use crate::capture::{ADC_FULL_SCALE_V, da_code};
use crate::tr;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Shape {
    Sine,
    Square,
    Triangle,
    Saw,
    /// User points (CSV), resampled to the table
    Arbitrary,
}

impl Shape {
    pub const ALL: [Shape; 5] = [Shape::Sine, Shape::Square, Shape::Triangle, Shape::Saw, Shape::Arbitrary];
    pub fn name(self) -> &'static str {
        match self {
            Shape::Sine => tr!("Sine"),
            Shape::Square => tr!("Square"),
            Shape::Triangle => tr!("Triangle"),
            Shape::Saw => tr!("Sawtooth"),
            Shape::Arbitrary => tr!("Arbitrary"),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FgSettings {
    pub shape: Shape,
    pub freq_hz: f64,
    /// Peak amplitude (half of p-p) in volts. For `Arbitrary` the points are scaled by amp/offset too.
    pub amp_v: f64,
    pub offset_v: f64,
    /// Square: high time in percent of the period.
    pub duty_pct: f64,
    pub phase_deg: f64,
    /// Periods to output, 0 = until stopped.
    pub cycles: u32,
    /// Arbitrary shape points, -1..1 (scaled by amp, shifted by offset).
    pub points: Vec<f64>,
}

impl Default for FgSettings {
    fn default() -> Self {
        Self {
            shape: Shape::Sine,
            freq_hz: 100.0,
            amp_v: 1.0,
            offset_v: 1.65,
            duty_pct: 50.0,
            phase_deg: 0.0,
            cycles: 0,
            points: vec![0.0, 1.0, 0.0, -1.0],
        }
    }
}

impl FgSettings {
    /// Normalized shape value (-1..1) at table position x (0..1).
    fn unit(&self, x: f64) -> f64 {
        match self.shape {
            Shape::Sine => (2.0 * std::f64::consts::PI * x).sin(),
            Shape::Square => {
                if x < self.duty_pct.clamp(0.0, 100.0) / 100.0 { 1.0 } else { -1.0 }
            }
            Shape::Triangle => {
                if x < 0.25 {
                    4.0 * x
                } else if x < 0.75 {
                    2.0 - 4.0 * x
                } else {
                    4.0 * x - 4.0
                }
            }
            Shape::Saw => 2.0 * x - 1.0,
            Shape::Arbitrary => {
                let p = &self.points;
                match p.len() {
                    0 => 0.0,
                    1 => p[0],
                    n => {
                        // the points cover one period; linear between neighbours, wrapping
                        let f = x * n as f64;
                        let i = (f.floor() as usize).min(n - 1);
                        let t = f - i as f64;
                        p[i] * (1.0 - t) + p[(i + 1) % n] * t
                    }
                }
            }
        }
    }

    /// Table for DA `ch` (its calibration applied).
    pub fn table(&self, ch: usize) -> [u16; WAVE_POINTS] {
        std::array::from_fn(|i| {
            let x = i as f64 / WAVE_POINTS as f64;
            da_code(ch, self.offset_v + self.amp_v * self.unit(x).clamp(-1.0, 1.0))
        })
    }

    pub fn cfg(&self) -> WaveCfg {
        let phase0 = ((self.phase_deg.rem_euclid(360.0) / 360.0) * 4_294_967_296.0) as u64 as u32;
        WaveCfg {
            phase_inc: wave::phase_inc(self.freq_hz, ANALOG_HZ as f64),
            phase0,
            cycles: self.cycles,
            // square edges must stay sharp; the rest is smoother interpolated
            interp: self.shape != Shape::Square,
        }
    }

    /// Actual output frequency (DDS resolution).
    pub fn actual_freq(&self) -> f64 {
        wave::freq_of(self.cfg().phase_inc, ANALOG_HZ as f64)
    }

    /// Values that do not fit the DAC (0..3.3 V) are clipped.
    pub fn clips(&self) -> bool {
        self.offset_v - self.amp_v.abs() < -1e-9 || self.offset_v + self.amp_v.abs() > ADC_FULL_SCALE_V + 1e-9
    }

    /// Messages that load these settings into DAC `ch` (does not start it).
    pub fn messages(&self, ch: u8) -> (Vec<HostMsg>, SentWave) {
        let table = self.table(ch as usize);
        let cfg = self.cfg();
        let mut v: Vec<HostMsg> = (0..WAVE_CHUNKS)
            .map(|c| HostMsg::SetWaveTable {
                ch,
                chunk: c as u8,
                data: std::array::from_fn(|i| table[c * WAVE_CHUNK + i]),
            })
            .collect();
        v.push(HostMsg::SetWave { ch, cfg });
        (v, SentWave { table: Arc::new(table), cfg })
    }

    /// Loads points from text: one number per line or comma/space separated. Values are scaled so
    /// that the min..max range maps to -1..1.
    pub fn load_points(&mut self, text: &str) -> Result<usize, String> {
        let v: Vec<f64> = text
            .split(|c: char| c == ',' || c == ';' || c.is_whitespace())
            .filter(|s| !s.is_empty())
            .map(|s| s.parse::<f64>().map_err(|_| tr!("Not a number: {s}", s = s)))
            .collect::<Result<_, _>>()?;
        if v.len() < 2 {
            return Err(tr!("At least 2 points are needed").into());
        }
        let (lo, hi) = v.iter().fold((f64::MAX, f64::MIN), |(a, b), &x| (a.min(x), b.max(x)));
        let span = (hi - lo).max(1e-12);
        self.points = v.iter().map(|x| (x - lo) / span * 2.0 - 1.0).collect();
        Ok(self.points.len())
    }
}

/// What the device holds for a channel (used to redraw the waveform).
#[derive(Debug, Clone, PartialEq)]
pub struct SentWave {
    pub table: Arc<[u16; WAVE_POINTS]>,
    pub cfg: WaveCfg,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::capture::raw_to_volts;

    #[test]
    fn sine_table_and_frequency() {
        let s = FgSettings { freq_hz: 1000.0, amp_v: 1.0, offset_v: 1.65, ..Default::default() };
        let t = s.table(0);
        assert!((raw_to_volts(t[0]) - 1.65).abs() < 1e-3);
        assert!((raw_to_volts(t[64]) - 2.65).abs() < 1e-3);
        assert!((raw_to_volts(t[192]) - 0.65).abs() < 1e-3);
        assert!((s.actual_freq() - 1000.0).abs() < 0.01);
        assert!(!s.clips());
        // 1 kHz at 10 kS/s: 10 samples per period
        let c = s.cfg();
        assert!(c.interp);
        let v0 = c.value_at(&t, 0);
        assert_eq!(c.value_at(&t, 10), v0);
    }

    #[test]
    fn square_duty_and_phase() {
        let s = FgSettings { shape: Shape::Square, duty_pct: 25.0, amp_v: 1.65, offset_v: 1.65, phase_deg: 90.0, ..Default::default() };
        let t = s.table(0);
        assert_eq!(t[0], 65535);
        assert_eq!(t[63], 65535);
        assert_eq!(t[64], 0);
        let c = s.cfg();
        assert!(!c.interp);
        assert_eq!(c.phase0, 0x4000_0000);
    }

    #[test]
    fn arbitrary_points_from_text() {
        let mut s = FgSettings { shape: Shape::Arbitrary, amp_v: 1.0, offset_v: 1.0, ..Default::default() };
        assert_eq!(s.load_points("0\n10\n0, 5"), Ok(4));
        assert_eq!(s.points, vec![-1.0, 1.0, -1.0, 0.0]);
        let t = s.table(0);
        assert!((raw_to_volts(t[0]) - 0.0).abs() < 1e-3);
        assert!((raw_to_volts(t[64]) - 2.0).abs() < 1e-3);
        assert!(s.load_points("1 x").is_err());
    }

    #[test]
    fn messages_cover_the_table() {
        let (m, sent) = FgSettings::default().messages(1);
        assert_eq!(m.len(), WAVE_CHUNKS + 1);
        let HostMsg::SetWaveTable { chunk: 3, data, .. } = m[3] else { panic!() };
        assert_eq!(data[63], sent.table[255]);
    }
}
