use super::{Decoder, Event, Kind, bit};

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct I2cConfig {
    pub scl: u8,
    pub sda: u8,
}

impl Default for I2cConfig {
    fn default() -> Self {
        Self { scl: 4, sda: 5 }
    }
}

pub struct I2c {
    cfg: I2cConfig,
    active: bool,
    address_next: bool,
    count: u8,
    byte: u32,
    byte_start: u64,
}

impl I2c {
    pub fn new(cfg: I2cConfig) -> Self {
        Self { cfg, active: false, address_next: false, count: 0, byte: 0, byte_start: 0 }
    }

    fn control(tick: u64, text: &str, kind: Kind, out: &mut Vec<Event>) {
        out.push(Event { start: tick, end: tick, lane: 0, kind, value: None, text: text.into() });
    }
}

impl Decoder for I2c {
    fn feed(&mut self, tick: u64, prev: u8, levels: u8, out: &mut Vec<Event>) {
        let (c0, c1) = (bit(prev, self.cfg.scl), bit(levels, self.cfg.scl));
        let (d0, d1) = (bit(prev, self.cfg.sda), bit(levels, self.cfg.sda));
        if c0 && c1 && d0 != d1 {
            if !d1 {
                Self::control(tick, if self.active { "Sr" } else { "S" }, Kind::Control, out);
                self.active = true;
                self.address_next = true;
            } else {
                Self::control(tick, "P", Kind::Control, out);
                self.active = false;
            }
            self.count = 0;
            self.byte = 0;
            return;
        }
        if !(self.active && !c0 && c1) {
            return;
        }
        // SCL rising edge: sample SDA.
        if self.count < 8 {
            if self.count == 0 {
                self.byte_start = tick;
            }
            self.byte = (self.byte << 1) | d1 as u32;
            self.count += 1;
            return;
        }
        let ack = !d1;
        let text = if self.address_next {
            let rw = if self.byte & 1 != 0 { "R" } else { "W" };
            format!("Addr {:02X} {rw}", self.byte >> 1)
        } else {
            format!("{:02X}", self.byte)
        };
        out.push(Event {
            start: self.byte_start,
            end: tick,
            lane: 0,
            kind: Kind::Data,
            value: Some(self.byte),
            text: format!("{text} {}", if ack { "A" } else { "N" }),
        });
        self.address_next = false;
        self.count = 0;
        self.byte = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::super::testutil::{merge, run};
    use super::*;

    #[test]
    fn write_transaction() {
        // SCL=4, SDA=5, both idle high.
        let mut e = vec![(10, 5, false), (15, 4, false)];
        let mut t = 20;
        for &(b, ack) in &[(0xA0u8, true), (0x12, true)] {
            for i in (0..8).rev() {
                e.push((t, 5, b >> i & 1 != 0));
                e.push((t + 5, 4, true));
                e.push((t + 10, 4, false));
                t += 10;
            }
            e.push((t, 5, !ack));
            e.push((t + 5, 4, true));
            e.push((t + 10, 4, false));
            t += 10;
        }
        e.push((t, 5, false));
        e.push((t + 5, 4, true));
        e.push((t + 10, 5, true));
        let recs = merge(0b0011_0000, &e);
        let mut d = I2c::new(I2cConfig::default());
        let ev = run(&mut d, &recs, t + 100);
        let texts: Vec<_> = ev.iter().map(|e| e.text.as_str()).collect();
        assert_eq!(texts, vec!["S", "Addr 50 W A", "12 A", "P"]);
    }
}
