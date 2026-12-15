use super::{Decoder, Event, Kind, bit};

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SpiConfig {
    /// Chip select (active low). None = always selected.
    pub cs: Option<u8>,
    pub sck: u8,
    pub mosi: Option<u8>,
    pub miso: Option<u8>,
    pub cpol: bool,
    pub cpha: bool,
    pub msb_first: bool,
    pub bits: u8,
}

impl Default for SpiConfig {
    fn default() -> Self {
        Self { cs: Some(1), sck: 2, mosi: Some(3), miso: None, cpol: false, cpha: false, msb_first: true, bits: 8 }
    }
}

pub struct Spi {
    cfg: SpiConfig,
    count: u8,
    mosi: u32,
    miso: u32,
    word_start: u64,
    last_edge: u64,
}

impl Spi {
    pub fn new(cfg: SpiConfig) -> Self {
        Self { cfg, count: 0, mosi: 0, miso: 0, word_start: 0, last_edge: 0 }
    }

    fn shift(&self, acc: u32, v: bool) -> u32 {
        if self.cfg.msb_first { (acc << 1) | v as u32 } else { acc | (v as u32) << self.count }
    }

    fn emit(&mut self, end: u64, out: &mut Vec<Event>) {
        for (lane, ch, v) in [(0u8, self.cfg.mosi, self.mosi), (1, self.cfg.miso, self.miso)] {
            if ch.is_some() {
                out.push(Event {
                    start: self.word_start,
                    end,
                    lane,
                    kind: Kind::Data,
                    value: Some(v),
                    text: format!("{v:02X}"),
                });
            }
        }
        self.count = 0;
        self.mosi = 0;
        self.miso = 0;
    }
}

impl Decoder for Spi {
    fn feed(&mut self, tick: u64, prev: u8, levels: u8, out: &mut Vec<Event>) {
        if let Some(cs) = self.cfg.cs {
            let (was, now) = (!bit(prev, cs), !bit(levels, cs));
            if was != now {
                if self.count > 0 {
                    out.push(Event {
                        start: self.word_start,
                        end: tick,
                        lane: 0,
                        kind: Kind::Error,
                        value: None,
                        text: format!("{} bit", self.count),
                    });
                }
                self.count = 0;
                self.mosi = 0;
                self.miso = 0;
                self.last_edge = tick;
            }
            if !now {
                return;
            }
        }
        let (s0, s1) = (bit(prev, self.cfg.sck), bit(levels, self.cfg.sck));
        if s0 == s1 {
            return;
        }
        let sample_on_rising = self.cfg.cpol == self.cfg.cpha;
        if s1 == sample_on_rising {
            if self.count == 0 {
                self.word_start = self.last_edge.min(tick);
            }
            // Data is set up before the sampling edge: use the state just before it.
            if let Some(ch) = self.cfg.mosi {
                self.mosi = self.shift(self.mosi, bit(prev, ch));
            }
            if let Some(ch) = self.cfg.miso {
                self.miso = self.shift(self.miso, bit(prev, ch));
            }
            self.count += 1;
            if self.count >= self.cfg.bits {
                self.emit(tick, out);
            }
        }
        self.last_edge = tick;
    }
}

#[cfg(test)]
mod tests {
    use super::super::testutil::{merge, run};
    use super::*;

    #[test]
    fn mode0_msb_first() {
        // CS=1, SCK=2, MOSI=3
        let mut e = vec![(10, 1, false)];
        let mut t = 20;
        for &b in &[0x9Fu8, 0x01] {
            for i in (0..8).rev() {
                e.push((t, 3, b >> i & 1 != 0));
                e.push((t + 5, 2, true));
                e.push((t + 10, 2, false));
                t += 10;
            }
        }
        e.push((t + 5, 1, true));
        let recs = merge(0b0000_0010, &e);
        let mut d = Spi::new(SpiConfig::default());
        let ev = run(&mut d, &recs, t + 100);
        let vals: Vec<_> = ev.iter().map(|e| e.value.unwrap()).collect();
        assert_eq!(vals, vec![0x9F, 0x01]);
    }
}
