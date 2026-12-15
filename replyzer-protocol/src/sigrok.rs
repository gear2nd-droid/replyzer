//! sigrok-pico compatible serial protocol (libsigrok driver `raspberrypi-pico`, protocol "02").
//!
//! Selected on the device by the MODE1 switch. Only the wire behaviour of the sigrok-pico
//! firmware is reproduced here (no code from libsigrok or sigrok-pico is used).
//!
//! Host → device: text commands terminated by `\n`, plus the single characters `*` (reset /
//! abort) and `+` (stop streaming).
//! - `i…`        → `SRPICO,AxxyDzz,02` (xx analog channels, y bytes per analog value, zz digital)
//! - `a<n>`      → `<scale µV>x<offset µV>` for analog channel n
//! - `A<e><n>`, `D<e><n>` enable/disable a channel, `L<n>` sample limit, `R<hz>` sample rate,
//!   `t…`, `p…` trigger settings (accepted, not used) → `*`
//! - `F` start a fixed-length capture, `C` start continuous capture (until `+`)
//!
//! Device → host data: 7 bits per byte with bit 7 set, run-length bytes below 0x80.
//! - *D4* (no analog, only digital channels 0..3 enabled): `0x80 | rle3 << 4 | d[3:0]`, or a
//!   run byte `48..=127` = (b − 47) × 8 more samples of the previous value.
//! - *slice* (all other cases): per sample one byte per group of 7 enabled digital channels, then
//!   `a_size` bytes per enabled analog channel (7 bits each, LSB first). Run bytes repeat the
//!   previous slice: `48..=79` = b − 47 times, `80..=127` = (b − 78) × 32 times.
//! - End: `$` + decimal count of data bytes + `+`. Any other byte aborts the host.

pub const MAX_LINE: usize = 72;

/// Device identification answer (17 bytes).
pub fn id_string(analog: u8, a_size: u8, digital: u8) -> [u8; 17] {
    let mut s = *b"SRPICO,A000D00,02";
    s[8] = b'0' + analog / 10;
    s[9] = b'0' + analog % 10;
    s[10] = b'0' + a_size;
    s[12] = b'0' + digital / 10;
    s[13] = b'0' + digital % 10;
    s
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Cmd {
    /// `*`: abort any capture, back to idle.
    Reset,
    /// `+`: stop a running capture (send the end marker).
    Stop,
    Identify,
    /// `a<n>`
    AnalogScale(u8),
    EnableAnalog { ch: u8, on: bool },
    EnableDigital { ch: u8, on: bool },
    Limit(u64),
    Rate(u64),
    /// `t…` / `p…`: trigger configuration (acknowledged and ignored).
    TriggerCfg,
    Fixed,
    Continuous,
    Unknown,
}

/// Splits the incoming byte stream into commands.
pub struct Parser {
    line: [u8; MAX_LINE],
    len: usize,
}

impl Default for Parser {
    fn default() -> Self {
        Self::new()
    }
}

fn num(s: &[u8]) -> Option<u64> {
    if s.is_empty() {
        return None;
    }
    let mut v: u64 = 0;
    for &c in s {
        if !c.is_ascii_digit() {
            return None;
        }
        v = v.checked_mul(10)?.checked_add((c - b'0') as u64)?;
    }
    Some(v)
}

impl Parser {
    pub const fn new() -> Self {
        Self { line: [0; MAX_LINE], len: 0 }
    }

    pub fn feed(&mut self, b: u8) -> Option<Cmd> {
        match b {
            b'*' => {
                self.len = 0;
                Some(Cmd::Reset)
            }
            b'+' => {
                self.len = 0;
                Some(Cmd::Stop)
            }
            b'\n' | b'\r' => {
                if self.len == 0 {
                    return None;
                }
                let cmd = Self::parse(&self.line[..self.len]);
                self.len = 0;
                Some(cmd)
            }
            _ => {
                if self.len < MAX_LINE {
                    self.line[self.len] = b;
                    self.len += 1;
                }
                None
            }
        }
    }

    fn parse(l: &[u8]) -> Cmd {
        let arg = &l[1..];
        let en_ch = |a: &[u8]| -> Option<(bool, u8)> {
            let (&e, n) = a.split_first()?;
            let on = match e {
                b'0' => false,
                b'1' => true,
                _ => return None,
            };
            Some((on, num(n)?.try_into().ok()?))
        };
        match l[0] {
            b'i' => Cmd::Identify,
            b'a' => num(arg).and_then(|n| n.try_into().ok()).map_or(Cmd::Unknown, Cmd::AnalogScale),
            b'A' => en_ch(arg).map_or(Cmd::Unknown, |(on, ch)| Cmd::EnableAnalog { ch, on }),
            b'D' => en_ch(arg).map_or(Cmd::Unknown, |(on, ch)| Cmd::EnableDigital { ch, on }),
            b'L' => num(arg).map_or(Cmd::Unknown, Cmd::Limit),
            b'R' => num(arg).map_or(Cmd::Unknown, Cmd::Rate),
            b't' | b'p' => Cmd::TriggerCfg,
            b'F' => Cmd::Fixed,
            b'C' => Cmd::Continuous,
            _ => Cmd::Unknown,
        }
    }
}

/// Encodes samples into the data stream. Feed it with [`Encoder::sample`] and
/// [`Encoder::repeat`], close with [`Encoder::finish`].
#[derive(Debug, Clone)]
pub struct Encoder {
    d4: bool,
    d_mask: u32,
    num_d: u8,
    a_mask: u8,
    a_size: u8,
    /// Data bytes sent so far (reported at the end).
    count: u64,
    /// Samples equal to the last one, not yet sent.
    pending: u64,
    started: bool,
    last_d4: u8,
}

impl Encoder {
    /// `d_mask` / `a_mask`: enabled channels as the host set them.
    pub fn new(num_d: u8, d_mask: u32, a_mask: u8, a_size: u8) -> Self {
        let d4 = a_mask == 0 && d_mask & !0xF == 0;
        Self { d4, d_mask, num_d, a_mask, a_size, count: 0, pending: 0, started: false, last_d4: 0 }
    }

    pub fn is_d4(&self) -> bool {
        self.d4
    }

    pub fn data_bytes(&self) -> u64 {
        self.count
    }

    fn put(&mut self, b: u8, out: &mut impl FnMut(u8)) {
        self.count += 1;
        out(b);
    }

    /// Flush runs that can be sent without a new value (slice mode: all; D4: multiples of 8).
    fn flush_runs(&mut self, out: &mut impl FnMut(u8)) {
        if self.d4 {
            while self.pending >= 8 {
                let m = (self.pending / 8).min(80);
                self.put(47 + m as u8, out);
                self.pending -= 8 * m;
            }
        } else {
            while self.pending > 0 {
                let r = self.pending;
                let (b, n) = if r >= 64 {
                    let m = (r / 32).min(49);
                    (78 + m as u8, 32 * m)
                } else if r > 32 {
                    (47 + 32, 32)
                } else {
                    (47 + r as u8, r)
                };
                self.put(b, out);
                self.pending -= n;
            }
        }
    }

    /// One new sample: digital levels (bit n = channel n) and analog values (`a_size` × 7 bits).
    pub fn sample(&mut self, d: u32, a: &[u32], out: &mut impl FnMut(u8)) {
        self.flush_runs(out);
        if self.d4 {
            // the remaining run (< 8) rides on the value byte
            let rle = self.pending as u8;
            self.pending = 0;
            let v = (d & 0xF) as u8;
            self.put(0x80 | rle << 4 | v, out);
            self.last_d4 = v;
        } else {
            let mut i = 0;
            while i < self.num_d as u32 {
                if (self.d_mask >> i) & 0x7F != 0 {
                    self.put(0x80 | ((d >> i) & 0x7F) as u8, out);
                }
                i += 7;
            }
            let mut k = 0;
            for ch in 0..8 {
                if self.a_mask >> ch & 1 != 0 {
                    let v = a.get(k).copied().unwrap_or(0);
                    k += 1;
                    for j in 0..self.a_size {
                        self.put(0x80 | ((v >> (7 * j)) & 0x7F) as u8, out);
                    }
                }
            }
        }
        self.started = true;
    }

    /// `n` more samples equal to the last one.
    pub fn repeat(&mut self, n: u64) {
        if self.started {
            self.pending += n;
        }
    }

    /// Sends what is pending and the end marker `$<count>+`.
    pub fn finish(&mut self, out: &mut impl FnMut(u8)) {
        self.flush_runs(out);
        if self.d4 && self.pending > 0 {
            // remainder < 8: a value byte with rle = r - 1 adds exactly r samples
            let rle = (self.pending - 1) as u8;
            self.pending = 0;
            let v = self.last_d4;
            self.put(0x80 | rle << 4 | v, out);
        }
        out(b'$');
        let mut digits = [0u8; 20];
        let mut n = self.count;
        let mut len = 0;
        loop {
            digits[len] = b'0' + (n % 10) as u8;
            len += 1;
            n /= 10;
            if n == 0 {
                break;
            }
        }
        for i in (0..len).rev() {
            out(digits[i]);
        }
        out(b'+');
    }
}

/// Number of samples (at `rate`) that lie before `tick` (at `tick_hz`): ceil(tick × rate / tick_hz).
pub fn samples_before(tick: u64, rate: u64, tick_hz: u64) -> u64 {
    ((tick as u128 * rate as u128).div_ceil(tick_hz as u128)) as u64
}

impl Encoder {
    /// Send runs that are complete now (keeps the host's sample counter moving while the
    /// inputs do not change). In D4 mode a remainder below 8 stays pending.
    pub fn flush(&mut self, out: &mut impl FnMut(u8)) {
        self.flush_runs(out);
    }
}

/// Turns digital change records (`tick`, levels) into samples at a fixed `rate`
/// (digital-only captures). Sample k is taken at tick floor(k × tick_hz / rate).
#[derive(Debug, Clone)]
pub struct Sampler {
    rate: u64,
    tick_hz: u64,
    /// Next sample index to produce.
    next: u64,
    /// Stop after this many samples (fixed captures).
    limit: Option<u64>,
    level: u32,
    sent: Option<u32>,
}

impl Sampler {
    pub fn new(rate: u64, tick_hz: u64, limit: Option<u64>, initial: u32) -> Self {
        Self { rate, tick_hz, next: 0, limit, level: initial, sent: None }
    }

    pub fn produced(&self) -> u64 {
        self.next
    }

    pub fn done(&self) -> bool {
        self.limit.is_some_and(|l| self.next >= l)
    }

    /// Produce every sample taken before `tick` with the current level.
    pub fn advance(&mut self, tick: u64, enc: &mut Encoder, out: &mut impl FnMut(u8)) {
        let mut target = samples_before(tick, self.rate, self.tick_hz);
        if let Some(l) = self.limit {
            target = target.min(l);
        }
        if target <= self.next {
            return;
        }
        let n = target - self.next;
        if self.sent == Some(self.level) {
            enc.repeat(n);
        } else {
            enc.sample(self.level, &[], out);
            enc.repeat(n - 1);
            self.sent = Some(self.level);
        }
        self.next = target;
    }

    /// The inputs change to `level` at `tick`.
    pub fn change(&mut self, tick: u64, level: u32, enc: &mut Encoder, out: &mut impl FnMut(u8)) {
        self.advance(tick, enc, out);
        self.level = level;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Host-side decoding written from the protocol description: returns (digital, analog) per sample
    /// and the byte count / reported count.
    fn decode(enc: &Encoder, num_d: u8, a_chans: usize, a_size: u8, bytes: &[u8]) -> (Vec<(u32, Vec<u32>)>, u64, u64) {
        let mut out: Vec<(u32, Vec<u32>)> = Vec::new();
        let mut i = 0;
        let mut counted = 0u64;
        let groups: Vec<u32> = (0..num_d as u32).step_by(7).filter(|g| (enc.d_mask >> g) & 0x7F != 0).collect();
        while i < bytes.len() && bytes[i] != b'$' {
            let b = bytes[i];
            if enc.d4 {
                counted += 1;
                if (48..=127).contains(&b) {
                    let last = out.last().unwrap().clone();
                    for _ in 0..(b as usize - 47) * 8 {
                        out.push(last.clone());
                    }
                } else {
                    assert!(b >= 0x80);
                    let rle = (b & 0x70) >> 4;
                    for _ in 0..rle {
                        let last = out.last().unwrap().clone();
                        out.push(last);
                    }
                    out.push(((b & 0xF) as u32, vec![]));
                }
                i += 1;
            } else if b < 0x80 {
                counted += 1;
                let n = if b <= 79 { b as usize - 47 } else { (b as usize - 78) * 32 };
                let last = out.last().unwrap().clone();
                for _ in 0..n {
                    out.push(last.clone());
                }
                i += 1;
            } else {
                let mut d = 0u32;
                for g in &groups {
                    d |= ((bytes[i] & 0x7F) as u32) << g;
                    i += 1;
                    counted += 1;
                }
                let mut a = Vec::new();
                for _ in 0..a_chans {
                    let mut v = 0u32;
                    for j in 0..a_size {
                        v |= ((bytes[i] & 0x7F) as u32) << (7 * j);
                        i += 1;
                        counted += 1;
                    }
                    a.push(v);
                }
                out.push((d, a));
            }
        }
        assert_eq!(bytes[i], b'$');
        let end = bytes.iter().rposition(|&c| c == b'+').unwrap();
        let reported: u64 = std::str::from_utf8(&bytes[i + 1..end]).unwrap().parse().unwrap();
        (out, counted, reported)
    }

    fn lcg(s: &mut u32) -> u32 {
        *s = s.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        *s >> 8
    }

    #[test]
    fn parser_commands() {
        let mut p = Parser::new();
        let mut cmds = Vec::new();
        for &b in b"*i\nihello\na1\nA11\nD013\nL5000\nR1000000\nt203\np100\nF\n+C\nzz\n" {
            if let Some(c) = p.feed(b) {
                cmds.push(c);
            }
        }
        assert_eq!(
            cmds,
            [
                Cmd::Reset,
                Cmd::Identify,
                Cmd::Identify,
                Cmd::AnalogScale(1),
                Cmd::EnableAnalog { ch: 1, on: true },
                Cmd::EnableDigital { ch: 13, on: false },
                Cmd::Limit(5000),
                Cmd::Rate(1_000_000),
                Cmd::TriggerCfg,
                Cmd::TriggerCfg,
                Cmd::Fixed,
                Cmd::Stop,
                Cmd::Continuous,
                Cmd::Unknown,
            ]
        );
        assert_eq!(&id_string(2, 2, 8), b"SRPICO,A022D08,02");
    }

    #[test]
    fn d4_runs_roundtrip() {
        for seed in 1..20u32 {
            let mut s = seed;
            let mut enc = Encoder::new(8, 0b0111, 0, 2);
            assert!(enc.is_d4());
            let mut bytes = Vec::new();
            let mut want = Vec::new();
            for _ in 0..200 {
                let v = lcg(&mut s) & 0x7;
                let run = (lcg(&mut s) % 3000) as u64 + 1;
                enc.sample(v, &[], &mut |b| bytes.push(b));
                enc.repeat(run - 1);
                for _ in 0..run {
                    want.push((v, vec![]));
                }
            }
            enc.finish(&mut |b| bytes.push(b));
            let (got, counted, reported) = decode(&enc, 8, 0, 2, &bytes);
            assert_eq!(got.len(), want.len(), "seed {seed}");
            assert_eq!(got, want);
            assert_eq!(counted, reported);
        }
    }

    #[test]
    fn slice_mode_digital_and_analog_roundtrip() {
        for (num_d, d_mask, a_mask) in [(8u8, 0xFFu32, 0b11u8), (8, 0xFF, 0), (8, 0x1F, 0b01), (16, 0xFFFF, 0b10)] {
            let mut s = 7u32;
            let a_chans = a_mask.count_ones() as usize;
            let mut enc = Encoder::new(num_d, d_mask, a_mask, 2);
            assert!(!enc.is_d4());
            let mut bytes = Vec::new();
            let mut want = Vec::new();
            for _ in 0..300 {
                let d = lcg(&mut s) & d_mask;
                let a: Vec<u32> = (0..a_chans).map(|_| lcg(&mut s) & 0x3FFF).collect();
                let run = if lcg(&mut s) % 4 == 0 { (lcg(&mut s) % 5000) as u64 + 1 } else { 1 };
                enc.sample(d, &a, &mut |b| bytes.push(b));
                enc.repeat(run - 1);
                for _ in 0..run {
                    want.push((d, a.clone()));
                }
            }
            enc.finish(&mut |b| bytes.push(b));
            let (got, counted, reported) = decode(&enc, num_d, a_chans, 2, &bytes);
            assert_eq!(got, want, "mask {d_mask:x} {a_mask:b}");
            assert_eq!(counted, reported);
        }
    }

    #[test]
    fn sampler_matches_direct_sampling() {
        for (rate, tick_hz, d_mask) in [(1_000_000u64, 10_000_000u64, 0xFu32), (3_000_000, 50_000_000, 0xFF), (10_000_000, 10_000_000, 0x3)] {
            // random change records over 20 000 ticks
            let mut s = 11u32;
            let mut recs = vec![(0u64, 0u32)];
            let mut t = 0u64;
            while t < 20_000 {
                t += (lcg(&mut s) % 200) as u64 + 1;
                recs.push((t, lcg(&mut s) & d_mask));
            }
            let limit = samples_before(20_000, rate, tick_hz);
            let mut enc = Encoder::new(8, d_mask, 0, 2);
            let mut bytes = Vec::new();
            let mut smp = Sampler::new(rate, tick_hz, Some(limit), recs[0].1);
            for &(t, lv) in &recs[1..] {
                smp.change(t, lv, &mut enc, &mut |b| bytes.push(b));
            }
            smp.advance(u64::MAX / 1024, &mut enc, &mut |b| bytes.push(b));
            assert!(smp.done());
            enc.finish(&mut |b| bytes.push(b));
            let (got, counted, reported) = decode(&enc, 8, 0, 2, &bytes);
            assert_eq!(counted, reported);
            // expected: level at the sample tick floor(k * tick_hz / rate)
            let want: Vec<u32> = (0..limit)
                .map(|k| {
                    let tk = (k as u128 * tick_hz as u128 / rate as u128) as u64;
                    recs.iter().rev().find(|r| r.0 <= tk).unwrap().1
                })
                .collect();
            let got: Vec<u32> = got.iter().map(|g| g.0).collect();
            assert_eq!(got, want, "rate {rate}");
        }
    }

    #[test]
    fn sample_count_rounding() {
        // 10 MHz ticks, 1 MHz samples: samples at ticks 0, 10, 20, ...
        assert_eq!(samples_before(0, 1_000_000, 10_000_000), 0);
        assert_eq!(samples_before(1, 1_000_000, 10_000_000), 1);
        assert_eq!(samples_before(10, 1_000_000, 10_000_000), 1);
        assert_eq!(samples_before(11, 1_000_000, 10_000_000), 2);
        // 3 MHz from 50 MHz ticks (non-integer spacing)
        assert_eq!(samples_before(50_000_000, 3_000_000, 50_000_000), 3_000_000);
    }
}
