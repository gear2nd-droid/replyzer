//! Protocol decoders. UI-independent, fed incrementally with DI change records.

pub mod i2c;
pub mod spi;
pub mod uart;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Data,
    Control,
    Error,
}

/// One decoded item (byte, START, ACK, ...).
#[derive(Debug, Clone, PartialEq)]
pub struct Event {
    pub start: u64,
    pub end: u64,
    /// Sub-lane inside the decoder (e.g. 0 = MOSI, 1 = MISO).
    pub lane: u8,
    pub kind: Kind,
    /// Decoded value for data items.
    pub value: Option<u32>,
    pub text: String,
}

pub trait Decoder: Send {
    /// A DI record at `tick`. `prev` is the DI state just before it.
    fn feed(&mut self, tick: u64, prev: u8, levels: u8, out: &mut Vec<Event>);
    /// No more DI changes up to `tick` (resolves pending samples, e.g. a UART stop bit).
    fn advance(&mut self, _tick: u64, _out: &mut Vec<Event>) {}
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Parity {
    None,
    Even,
    Odd,
}

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Config {
    Uart(uart::UartConfig),
    Spi(spi::SpiConfig),
    I2c(i2c::I2cConfig),
}

impl Config {
    pub fn kind_name(&self) -> &'static str {
        match self {
            Config::Uart(_) => "UART",
            Config::Spi(_) => "SPI",
            Config::I2c(_) => "I2C",
        }
    }

    pub fn lane_names(&self) -> &'static [&'static str] {
        match self {
            Config::Uart(_) => &["RX"],
            Config::Spi(_) => &["MOSI", "MISO"],
            Config::I2c(_) => &["SDA"],
        }
    }

    pub fn build(&self, tick_hz: u32) -> Box<dyn Decoder> {
        match self {
            Config::Uart(c) => Box::new(uart::Uart::new(c.clone(), tick_hz)),
            Config::Spi(c) => Box::new(spi::Spi::new(c.clone())),
            Config::I2c(c) => Box::new(i2c::I2c::new(c.clone())),
        }
    }
}

#[inline]
pub(crate) fn bit(levels: u8, ch: u8) -> bool {
    (levels >> ch) & 1 != 0
}

/// Printable ASCII representation of a byte for tables.
pub fn ascii(v: u32) -> String {
    match v {
        0x20..=0x7E => char::from(v as u8).to_string(),
        0x0D => "\\r".into(),
        0x0A => "\\n".into(),
        0x09 => "\\t".into(),
        _ => ".".into(),
    }
}

#[cfg(test)]
pub(crate) mod testutil {
    /// Builds DI records from per-channel edge lists (tick, level).
    pub fn merge(initial: u8, edges: &[(u64, u8, bool)]) -> Vec<(u64, u8)> {
        let mut e = edges.to_vec();
        e.sort_by_key(|x| x.0);
        let mut out = vec![(0u64, initial)];
        let mut lv = initial;
        for (t, ch, v) in e {
            if v {
                lv |= 1 << ch;
            } else {
                lv &= !(1 << ch);
            }
            if out.last().unwrap().0 == t {
                out.last_mut().unwrap().1 = lv;
            } else {
                out.push((t, lv));
            }
        }
        out
    }

    pub fn run(dec: &mut dyn super::Decoder, recs: &[(u64, u8)], end: u64) -> Vec<super::Event> {
        let mut out = Vec::new();
        let mut prev = recs.first().map(|r| r.1).unwrap_or(0);
        for &(t, lv) in recs {
            dec.feed(t, prev, lv, &mut out);
            prev = lv;
        }
        dec.advance(end, &mut out);
        out
    }
}
