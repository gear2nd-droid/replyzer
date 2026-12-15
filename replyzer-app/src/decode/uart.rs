use super::{Decoder, Event, Kind, Parity, bit};

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct UartConfig {
    pub ch: u8,
    pub baud: u32,
    pub data_bits: u8,
    pub parity: Parity,
    pub stop_bits: u8,
    /// Idle low (inverted logic).
    pub invert: bool,
}

impl Default for UartConfig {
    fn default() -> Self {
        Self { ch: 0, baud: 115_200, data_bits: 8, parity: Parity::None, stop_bits: 1, invert: false }
    }
}

struct Frame {
    start: f64,
    /// Index of the next sample: 0 = start bit, 1..=data_bits = data, then parity, then stop.
    idx: u32,
    value: u32,
    error: Option<&'static str>,
}

pub struct Uart {
    cfg: UartConfig,
    bit_ticks: f64,
    level: Option<bool>,
    frame: Option<Frame>,
    /// A new start bit is accepted from this tick (middle of the previous stop bit).
    ready_at: f64,
}

impl Uart {
    pub fn new(cfg: UartConfig, tick_hz: u32) -> Self {
        let bit_ticks = tick_hz as f64 / cfg.baud.max(1) as f64;
        Self { cfg, bit_ticks, level: None, frame: None, ready_at: 0.0 }
    }

    fn samples(&self) -> u32 {
        1 + self.cfg.data_bits as u32 + (self.cfg.parity != Parity::None) as u32 + 1
    }

    fn frame_bits(&self) -> f64 {
        self.samples() as f64 - 1.0 + self.cfg.stop_bits as f64
    }

    /// Resolve all sample points strictly before `t` using the current line level.
    fn run_until(&mut self, t: f64, out: &mut Vec<Event>) {
        let Some(level) = self.level else { return };
        let total = self.samples();
        let db = self.cfg.data_bits as u32;
        let frame_ticks = self.frame_bits() * self.bit_ticks;
        while let Some(f) = self.frame.as_mut() {
            let ts = f.start + (f.idx as f64 + 0.5) * self.bit_ticks;
            if ts >= t {
                return;
            }
            match f.idx {
                0 => {
                    if level {
                        // glitch, not a start bit
                        self.frame = None;
                        return;
                    }
                }
                i if i <= db => {
                    if level {
                        f.value |= 1 << (i - 1);
                    }
                }
                i if i < total - 1 => {
                    let ones = f.value.count_ones() + level as u32;
                    let ok = match self.cfg.parity {
                        Parity::Even => ones % 2 == 0,
                        Parity::Odd => ones % 2 == 1,
                        Parity::None => true,
                    };
                    if !ok {
                        f.error = Some("parity");
                    }
                }
                _ => {
                    if !level {
                        f.error = Some("framing");
                    }
                }
            }
            f.idx += 1;
            if f.idx == total {
                let end = f.start + frame_ticks;
                let (kind, text) = match f.error {
                    None => (Kind::Data, format!("{:02X}", f.value)),
                    Some(e) => (Kind::Error, format!("{:02X} {e}", f.value)),
                };
                out.push(Event {
                    start: f.start as u64,
                    end: end as u64,
                    lane: 0,
                    kind,
                    value: Some(f.value),
                    text,
                });
                self.ready_at = ts;
                self.frame = None;
            }
        }
    }
}

impl Decoder for Uart {
    fn feed(&mut self, tick: u64, _prev: u8, levels: u8, out: &mut Vec<Event>) {
        let v = bit(levels, self.cfg.ch) ^ self.cfg.invert;
        match self.level {
            None => {
                self.level = Some(v);
                return;
            }
            Some(cur) if cur == v => return,
            _ => {}
        }
        let t = tick as f64;
        self.run_until(t, out);
        self.level = Some(v);
        if !v && self.frame.is_none() && t >= self.ready_at {
            self.frame = Some(Frame { start: t, idx: 0, value: 0, error: None });
        }
    }

    fn advance(&mut self, tick: u64, out: &mut Vec<Event>) {
        self.run_until(tick as f64, out);
    }
}

#[cfg(test)]
mod tests {
    use super::super::testutil::{merge, run};
    use super::*;

    fn tx(bytes: &[u8], bit: u64, parity: Parity) -> Vec<(u64, u8, bool)> {
        let mut e = Vec::new();
        let mut t = 100;
        for &b in bytes {
            let mut bits = vec![false];
            bits.extend((0..8).map(|i| b >> i & 1 != 0));
            match parity {
                Parity::Even => bits.push(b.count_ones() % 2 == 1),
                Parity::Odd => bits.push(b.count_ones() % 2 == 0),
                Parity::None => {}
            }
            bits.push(true);
            for v in bits {
                e.push((t, 0, v));
                t += bit;
            }
        }
        e
    }

    #[test]
    fn decodes_bytes() {
        let recs = merge(1, &tx(b"Hi\x00\xFF", 87, Parity::None));
        let mut d = Uart::new(UartConfig::default(), 10_000_000);
        let ev = run(&mut d, &recs, 100_000);
        let vals: Vec<_> = ev.iter().map(|e| e.value.unwrap()).collect();
        assert_eq!(vals, vec![b'H' as u32, b'i' as u32, 0x00, 0xFF]);
        assert!(ev.iter().all(|e| e.kind == Kind::Data));
    }

    #[test]
    fn parity_error_detected() {
        let recs = merge(1, &tx(b"A", 87, Parity::Odd));
        let cfg = UartConfig { parity: Parity::Even, ..Default::default() };
        let mut d = Uart::new(cfg, 10_000_000);
        let ev = run(&mut d, &recs, 100_000);
        assert_eq!(ev.len(), 1);
        assert_eq!(ev[0].kind, Kind::Error);
    }
}
