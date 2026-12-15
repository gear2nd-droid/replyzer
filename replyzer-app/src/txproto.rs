//! Protocol transmit: UART / SPI master / I2C master messages turned into DO sequences
//! (see `replyzer_protocol::seq`). The PC computes every edge in ticks; the device plays them
//! with tick accuracy. I2C pins are open-drain on the device (1 = released, needs pull-ups).

use serde::{Deserialize, Serialize};
use replyzer_protocol::seq::{MAX_SEQ_EVENTS, MIN_SEQ_SPACING, SeqEv};
use crate::tr;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum TxKind {
    Uart,
    Spi,
    I2c,
}

impl TxKind {
    pub const ALL: [TxKind; 3] = [TxKind::Uart, TxKind::Spi, TxKind::I2c];
    pub fn name(self) -> &'static str {
        match self {
            TxKind::Uart => "UART",
            TxKind::Spi => "SPI",
            TxKind::I2c => "I2C",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ParitySel {
    None,
    Even,
    Odd,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TxSlot {
    pub name: String,
    pub kind: TxKind,
    /// Message: hex bytes ("01 a5 ff") or text with escapes (\r \n \t \\ \xNN).
    pub data: String,
    pub hex: bool,

    pub uart_pin: u8,
    pub baud: u32,
    pub data_bits: u8,
    pub parity: ParitySel,
    pub stop_bits: u8,
    pub uart_invert: bool,

    pub spi_cs: Option<u8>,
    pub spi_sck: u8,
    pub spi_mosi: u8,
    pub spi_hz: u32,
    pub cpol: bool,
    pub cpha: bool,
    pub msb_first: bool,

    pub i2c_scl: u8,
    pub i2c_sda: u8,
    pub i2c_hz: u32,
    /// 7-bit address.
    pub i2c_addr: u8,
    /// Bytes to read after the write part (repeated START). 0 = write only.
    pub i2c_read: u16,
}

impl TxSlot {
    pub fn new(i: usize) -> Self {
        Self {
            name: tr!("Message {i}", i = i),
            kind: TxKind::Uart,
            data: "Hello\\r\\n".into(),
            hex: false,
            uart_pin: 0,
            baud: 115_200,
            data_bits: 8,
            parity: ParitySel::None,
            stop_bits: 1,
            uart_invert: false,
            spi_cs: Some(1),
            spi_sck: 2,
            spi_mosi: 3,
            spi_hz: 1_000_000,
            cpol: false,
            cpha: false,
            msb_first: true,
            i2c_scl: 4,
            i2c_sda: 5,
            i2c_hz: 100_000,
            i2c_addr: 0x50,
            i2c_read: 0,
        }
    }

    /// DO pins this message drives.
    pub fn pins(&self) -> u8 {
        match self.kind {
            TxKind::Uart => 1 << self.uart_pin,
            TxKind::Spi => self.spi_cs.map_or(0, |c| 1 << c) | 1 << self.spi_sck | 1 << self.spi_mosi,
            TxKind::I2c => 1 << self.i2c_scl | 1 << self.i2c_sda,
        }
    }

    /// DO pins that must be open-drain.
    pub fn open_drain(&self) -> u8 {
        if self.kind == TxKind::I2c { self.pins() } else { 0 }
    }

    pub fn bytes(&self) -> Result<Vec<u8>, String> {
        parse_bytes(&self.data, self.hex)
    }

    /// The DO sequence at `tick_hz`.
    pub fn encode(&self, tick_hz: u32) -> Result<Vec<SeqEv>, String> {
        let data = self.bytes()?;
        let mut b = Builder::new(tick_hz as f64);
        match self.kind {
            TxKind::Uart => self.uart(&mut b, &data)?,
            TxKind::Spi => self.spi(&mut b, &data)?,
            TxKind::I2c => self.i2c(&mut b, &data)?,
        }
        b.finish()
    }

    fn uart(&self, b: &mut Builder, data: &[u8]) -> Result<(), String> {
        if self.baud == 0 || !(5..=9).contains(&self.data_bits) || !(1..=2).contains(&self.stop_bits) {
            return Err(tr!("A UART setting is out of range").into());
        }
        let p = self.uart_pin;
        let bt = 1.0 / self.baud as f64;
        let inv = self.uart_invert;
        let lv = |v: bool| v != inv;
        b.set(0.0, p, lv(true)); // idle
        let mut t = bt; // one idle bit first
        for &byte in data {
            let mut bits = vec![false];
            let mut ones = 0;
            for i in 0..self.data_bits {
                let v = byte as u32 >> i & 1 != 0;
                ones += v as u32;
                bits.push(v);
            }
            match self.parity {
                ParitySel::None => {}
                ParitySel::Even => bits.push(ones % 2 == 1),
                ParitySel::Odd => bits.push(ones % 2 == 0),
            }
            for _ in 0..self.stop_bits {
                bits.push(true);
            }
            for v in bits {
                b.set(t, p, lv(v));
                t += bt;
            }
        }
        Ok(())
    }

    fn spi(&self, b: &mut Builder, data: &[u8]) -> Result<(), String> {
        if self.spi_hz == 0 {
            return Err(tr!("The SPI clock is 0").into());
        }
        let (sck, mosi) = (self.spi_sck, self.spi_mosi);
        let half = 0.5 / self.spi_hz as f64;
        let (idle, active) = (self.cpol, !self.cpol);
        if let Some(cs) = self.spi_cs {
            b.set(0.0, cs, true);
        }
        b.set(0.0, sck, idle);
        b.set(0.0, mosi, false);
        let mut t = half;
        if let Some(cs) = self.spi_cs {
            b.set(t, cs, false);
        }
        for &byte in data {
            for k in 0..8 {
                let i = if self.msb_first { 7 - k } else { k };
                let v = byte >> i & 1 != 0;
                if self.cpha {
                    // data changes with the leading edge, sampled on the trailing edge
                    t += half;
                    b.set(t, sck, active);
                    b.set(t, mosi, v);
                    t += half;
                    b.set(t, sck, idle);
                } else {
                    // data valid before the leading edge (sampled there), changes on the trailing edge
                    b.set(t, mosi, v);
                    t += half;
                    b.set(t, sck, active);
                    t += half;
                    b.set(t, sck, idle);
                }
            }
        }
        t += half;
        if let Some(cs) = self.spi_cs {
            b.set(t, cs, true);
        }
        b.set(t, mosi, false);
        Ok(())
    }

    fn i2c(&self, b: &mut Builder, data: &[u8]) -> Result<(), String> {
        if self.i2c_hz == 0 || self.i2c_addr > 0x7F {
            return Err(tr!("An I2C setting is out of range").into());
        }
        let (scl, sda) = (self.i2c_scl, self.i2c_sda);
        let q = 0.25 / self.i2c_hz as f64;
        b.set(0.0, scl, true);
        b.set(0.0, sda, true);
        let mut t = 2.0 * q;
        let start = |b: &mut Builder, t: &mut f64| {
            // SDA falls while SCL is high (also a repeated START from SCL low)
            b.set(*t, sda, true);
            b.set(*t + q, scl, true);
            b.set(*t + 2.0 * q, sda, false);
            b.set(*t + 3.0 * q, scl, false);
            *t += 3.0 * q;
        };
        // one bit: SDA set while SCL is low, SCL high for half a period
        let bit = |b: &mut Builder, t: &mut f64, v: bool| {
            b.set(*t + q, sda, v);
            b.set(*t + 2.0 * q, scl, true);
            b.set(*t + 4.0 * q, scl, false);
            *t += 4.0 * q;
        };
        let byte = |b: &mut Builder, t: &mut f64, v: u8, ack_by_master: Option<bool>| {
            for i in (0..8).rev() {
                bit(b, t, v >> i & 1 != 0);
            }
            // ACK slot: the master releases SDA for the slave, or drives its own ACK when reading
            bit(b, t, ack_by_master.map_or(true, |ack| !ack));
        };
        let addr = self.i2c_addr << 1;
        let read = self.i2c_read as usize;
        if !data.is_empty() || read == 0 {
            start(b, &mut t);
            byte(b, &mut t, addr, None);
            for &v in data {
                byte(b, &mut t, v, None);
            }
        }
        if read > 0 {
            start(b, &mut t);
            byte(b, &mut t, addr | 1, None);
            for k in 0..read {
                // SDA released (0xFF) so that the slave can drive the data bits; ACK all but the last
                byte(b, &mut t, 0xFF, Some(k + 1 < read));
            }
        }
        // STOP: SDA rises while SCL is high
        b.set(t + q, sda, false);
        b.set(t + 2.0 * q, scl, true);
        b.set(t + 3.0 * q, sda, true);
        Ok(())
    }
}

/// Collects level changes in seconds and turns them into tick events.
struct Builder {
    tick_hz: f64,
    ev: Vec<(u32, u8, u8)>,
    /// Current level of each pin (to skip changes that change nothing).
    level: u8,
    known: u8,
}

impl Builder {
    fn new(tick_hz: f64) -> Self {
        Self { tick_hz, ev: Vec::new(), level: 0, known: 0 }
    }

    fn set(&mut self, t: f64, pin: u8, v: bool) {
        let bit = 1u8 << pin;
        if self.known & bit != 0 && (self.level & bit != 0) == v {
            return;
        }
        self.known |= bit;
        self.level = if v { self.level | bit } else { self.level & !bit };
        let tick = (t * self.tick_hz).round().max(0.0) as u32;
        self.ev.push((tick, bit, if v { bit } else { 0 }));
    }

    fn finish(mut self) -> Result<Vec<SeqEv>, String> {
        self.ev.sort_by_key(|e| e.0);
        let mut out: Vec<SeqEv> = Vec::new();
        for (tick, mask, levels) in self.ev {
            match out.last_mut() {
                Some(l) if l.offset == tick => {
                    l.levels = (l.levels & !mask) | levels;
                    l.mask |= mask;
                }
                _ => out.push(SeqEv { offset: tick, mask, levels }),
            }
        }
        if let Some(w) = out.windows(2).find(|w| w[1].offset < w[0].offset + MIN_SEQ_SPACING) {
            return Err(tr!("Edges are only {gap} ticks apart ({min} needed). Lower the speed or raise the DI sample rate", gap = w[1].offset - w[0].offset, min = MIN_SEQ_SPACING));
        }
        if out.len() > MAX_SEQ_EVENTS {
            return Err(tr!("{n} edges exceed the limit of {MAX_SEQ_EVENTS}. Shorten the message", n = out.len(), MAX_SEQ_EVENTS = MAX_SEQ_EVENTS));
        }
        Ok(out)
    }
}

/// Message text: hex bytes ("01 a5 ff") or text with escapes (\r \n \t \\ \xNN).
pub fn parse_bytes(data: &str, hex: bool) -> Result<Vec<u8>, String> {
    if hex {
        data.split(|c: char| c.is_whitespace() || c == ',')
            .filter(|s| !s.is_empty())
            .map(|s| {
                let s = s.trim_start_matches("0x").trim_start_matches("0X");
                u8::from_str_radix(s, 16).map_err(|_| tr!("Not a hex number: {s}", s = s))
            })
            .collect()
    } else {
        unescape(data)
    }
}

fn unescape(s: &str) -> Result<Vec<u8>, String> {
    let mut out = Vec::new();
    let mut it = s.chars().peekable();
    while let Some(c) = it.next() {
        if c != '\\' {
            let mut buf = [0u8; 4];
            out.extend_from_slice(c.encode_utf8(&mut buf).as_bytes());
            continue;
        }
        match it.next() {
            Some('r') => out.push(b'\r'),
            Some('n') => out.push(b'\n'),
            Some('t') => out.push(b'\t'),
            Some('0') => out.push(0),
            Some('\\') => out.push(b'\\'),
            Some('x') => {
                let h: String = it.by_ref().take(2).collect();
                out.push(u8::from_str_radix(&h, 16).map_err(|_| tr!("\\x must be followed by 2 hex digits: {h}", h = h))?);
            }
            other => return Err(tr!("Unknown escape: \\{c}", c = other.map(String::from).unwrap_or_default())),
        }
    }
    Ok(out)
}

/// DO levels over time when `ev` is played at `start` with the DO state `before`
/// (open-drain bits are shown with their logical level).
pub fn play(ev: &[SeqEv], start: u64, before: u8) -> Vec<(u64, u8)> {
    let mut lv = before;
    ev.iter()
        .map(|e| {
            lv = (lv & !e.mask) | (e.levels & e.mask);
            (start + e.offset as u64, lv)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::decode::{Config, Parity, i2c::I2cConfig, spi::SpiConfig, testutil, uart::UartConfig};

    const HZ: u32 = 10_000_000;

    fn decode(cfg: Config, ev: &[SeqEv], initial: u8) -> Vec<crate::decode::Event> {
        let mut recs = vec![(0u64, initial)];
        recs.extend(play(ev, 1000, initial));
        let end = recs.last().unwrap().0 + 100_000;
        let mut d = cfg.build(HZ);
        testutil::run(d.as_mut(), &recs, end)
    }

    #[test]
    fn uart_roundtrip() {
        for (parity, stop, p) in [(ParitySel::None, 1, Parity::None), (ParitySel::Even, 2, Parity::Even), (ParitySel::Odd, 1, Parity::Odd)] {
            let mut s = TxSlot::new(0);
            s.data = "A\\x00\\xFFz".into();
            s.parity = parity;
            s.stop_bits = stop;
            s.uart_pin = 3;
            let ev = s.encode(HZ).unwrap();
            let cfg = UartConfig { ch: 3, baud: 115_200, data_bits: 8, parity: p, stop_bits: stop, invert: false };
            let got: Vec<u32> = decode(Config::Uart(cfg), &ev, 1 << 3).iter().filter_map(|e| e.value).collect();
            assert_eq!(got, [b'A' as u32, 0, 0xFF, b'z' as u32]);
        }
    }

    #[test]
    fn spi_roundtrip_all_modes() {
        for mode in 0..4u8 {
            for msb in [true, false] {
                let mut s = TxSlot::new(0);
                s.kind = TxKind::Spi;
                s.hex = true;
                s.data = "9F 00 a5 3c".into();
                s.cpol = mode & 2 != 0;
                s.cpha = mode & 1 != 0;
                s.msb_first = msb;
                let ev = s.encode(HZ).unwrap();
                let cfg = SpiConfig {
                    cs: Some(1),
                    sck: 2,
                    mosi: Some(3),
                    miso: None,
                    cpol: s.cpol,
                    cpha: s.cpha,
                    msb_first: msb,
                    bits: 8,
                };
                let initial = 1 << 1 | if s.cpol { 1 << 2 } else { 0 };
                let got: Vec<u32> = decode(Config::Spi(cfg), &ev, initial)
                    .iter()
                    .filter(|e| e.lane == 0)
                    .filter_map(|e| e.value)
                    .collect();
                assert_eq!(got, [0x9F, 0x00, 0xA5, 0x3C], "mode {mode} msb {msb}");
            }
        }
    }

    #[test]
    fn i2c_write_then_read() {
        let mut s = TxSlot::new(0);
        s.kind = TxKind::I2c;
        s.hex = true;
        s.data = "00 12".into();
        s.i2c_read = 2;
        let ev = s.encode(HZ).unwrap();
        assert_eq!(s.open_drain(), 0b11_0000);
        let cfg = I2cConfig { scl: 4, sda: 5 };
        let texts: Vec<String> = decode(Config::I2c(cfg), &ev, 0b11_0000).into_iter().map(|e| e.text).collect();
        // no slave on the bus: released ACK slots read as NACK; the read bytes are 0xFF
        assert_eq!(texts, ["S", "Addr 50 W N", "00 N", "12 N", "Sr", "Addr 50 R N", "FF A", "FF N", "P"]);
    }

    #[test]
    fn too_fast_and_too_long_are_reported() {
        let mut s = TxSlot::new(0);
        s.kind = TxKind::Spi;
        s.spi_hz = 5_000_000; // half period 1 tick at 10 MHz
        assert!(s.encode(HZ).unwrap_err().contains("apart"));
        let mut s = TxSlot::new(0);
        s.data = "x".repeat(300); // 4 changes per byte → 1200 > 1024
        assert!(s.encode(HZ).unwrap_err().contains("limit"));
        assert!(TxSlot { hex: true, data: "zz".into(), ..TxSlot::new(0) }.bytes().is_err());
    }
}
