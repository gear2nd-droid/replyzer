//! RP2040 ⇔ FPGA analog SPI frame (FPGA protocol version 0x0200).
//!
//! 64-bit frame, SPI mode 0, MSB first, issued by a PIO every [`FRAME_SYSCLK`] cycles.
//! - MOSI: `[0xA5][flags][DAC0 16][DAC1 16][reserved 16]`
//! - MISO: `[seq 4][window_len 12][CMP1 CMP0][ADC0 tri 22][00][ADC1 tri 22]`
//!   (CMP1/CMP0 = raw comparator inputs at the snapshot, for bring-up only; see [`cmp_bits`])
//!
//! The FPGA ends an ADC window at each CS falling edge and returns a triangle-weighted
//! (sinc2) sum over the last two windows. See `fpga/.../sigma_delta_adc.v`.

/// FPGA protocol version with analog frame support.
pub const FPGA_FRAME_VERSION: u16 = 0x0200;
pub const FRAME_OPCODE: u8 = 0xA5;
/// Frame period in sysclk cycles (20 µs at 100 MHz → 50 kS/s).
pub const FRAME_SYSCLK: u32 = 2000;

/// Frames per second (sysclk 100 MHz).
pub const FRAME_HZ: u32 = 100_000_000 / FRAME_SYSCLK;

/// Frames per AD sample and per DA sample. The frames keep their 20 µs (the FPGA's window and
/// field widths are made for it), but the firmware converts the AD and computes the DA only once
/// per sample: converting every frame took about 30% of core0 (50k frames/s). The DA output
/// holds each value for this many frames (its RC filter is made for the sample rate).
pub const ANALOG_DECIM: u32 = 5;
/// AD and DA samples per second (10 kS/s).
pub const ANALOG_HZ: u32 = FRAME_HZ / ANALOG_DECIM;

/// Frame period in capture ticks for a PIO divider (`tick = 10 sysclk * div`).
#[inline]
pub const fn frame_ticks(tick_div: u16) -> u32 {
    FRAME_SYSCLK / (10 * tick_div as u32)
}

/// The two 32-bit words the PIO shifts out (first word first).
pub const fn mosi_words(dac: [u16; 2]) -> [u32; 2] {
    [((FRAME_OPCODE as u32) << 24) | dac[0] as u32, (dac[1] as u32) << 16]
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MisoFrame {
    pub seq: u8,
    /// Length of the window that just ended, in FPGA clocks.
    pub window_len: u16,
    /// Triangle sums of feedback ones over the last two windows.
    pub tri: [u32; 2],
}

pub const fn parse_miso(w0: u32, w1: u32) -> MisoFrame {
    let v = ((w0 as u64) << 32) | w1 as u64;
    MisoFrame {
        seq: (v >> 60) as u8,
        window_len: ((v >> 48) & 0xFFF) as u16,
        tri: [((v >> 24) & 0x3F_FFFF) as u32, (v & 0x3F_FFFF) as u32],
    }
}

/// Raw comparator inputs `[CMP0, CMP1]` as the FPGA saw them at the frame snapshot.
/// Bring-up diagnostics only (a comparator that is never read shows as stuck or random).
pub const fn cmp_bits(w0: u32) -> [bool; 2] {
    [w0 >> 14 & 1 != 0, w0 >> 15 & 1 != 0]
}

/// Inverse of [`parse_miso`] (for simulators and tests).
pub const fn pack_miso(f: &MisoFrame) -> [u32; 2] {
    let v = ((f.seq as u64 & 0xF) << 60)
        | ((f.window_len as u64 & 0xFFF) << 48)
        | ((f.tri[0] as u64 & 0x3F_FFFF) << 24)
        | (f.tri[1] as u64 & 0x3F_FFFF);
    [(v >> 32) as u32, v as u32]
}

/// Sums consecutive frames into one 16-bit sample per channel (0 = 0 V, 65535 = 3.3 V).
///
/// Each frame adds its weight sum W and the weighted count of zeros (W - tri); a sample is the
/// ratio of the two sums, i.e. the average over the frames weighted by their window lengths
/// (which differ by a clock or two). One division per sample, none per frame.
#[derive(Debug, Default, Clone, Copy)]
pub struct Accumulator {
    prev_len: Option<u16>,
    w: u32,
    z: [u32; 2],
    n: u32,
}

impl Accumulator {
    pub const fn new() -> Self {
        Self { prev_len: None, w: 0, z: [0; 2], n: 0 }
    }

    /// Forget the previous window and the sums (after a gap). The next frame adds nothing.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Frames summed since the last `take`.
    #[inline(always)]
    pub fn frames(&self) -> u32 {
        self.n
    }

    /// Adds a frame. False (nothing added) until two consecutive windows are known.
    /// In RAM on the device (50k frames/s).
    #[cfg_attr(all(target_arch = "arm", target_os = "none"), unsafe(link_section = ".data.ram_func"))]
    pub fn push(&mut self, f: &MisoFrame) -> bool {
        let b = f.window_len as u32;
        let Some(a) = self.prev_len.replace(f.window_len) else { return false };
        let a = a as u32;
        // 12-bit lengths: W < 2^24, five frames < 2^27
        let w = (a * (a + 1) + b * (b + 1)) / 2;
        self.w += w;
        self.z[0] += w - f.tri[0].min(w);
        self.z[1] += w - f.tri[1].min(w);
        self.n += 1;
        true
    }

    /// The sample of the frames summed so far (then starts over). `div(n, d)` is a 32-bit
    /// division (the SIO divider on the device: `/` is a call into flash there).
    #[cfg_attr(all(target_arch = "arm", target_os = "none"), unsafe(link_section = ".data.ram_func"))]
    pub fn take(&mut self, div: impl Fn(u32, u32) -> u32) -> Option<[u16; 2]> {
        let (w, z) = (self.w, self.z);
        (self.w, self.z, self.n) = (0, [0; 2], 0);
        if w == 0 {
            return None;
        }
        // shift so that the divisor fits 16 bits: z <= w, so z * 65535 fits 32 bits
        // (a resolution of 1 / 2^15 or better)
        // (no leading_zeros: the M0+ has no CLZ and it is a call into flash)
        let mut s = 0;
        while w >> s > 0xFFFF {
            s += 1;
        }
        let d = w >> s;
        let conv = |z: u32| div((z >> s) * 65535, d).min(65535) as u16;
        Some([conv(z[0]), conv(z[1])])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Cycle model of `sigma_delta_adc.v` (decimator part).
    struct Decimator {
        pos: u32,
        cnt: u32,
        r_acc: u32,
        f_acc: u32,
        r_prev: u32,
        tri: u32,
        len: u32,
    }

    impl Decimator {
        fn new() -> Self {
            Self { pos: 0, cnt: 0, r_acc: 0, f_acc: 0, r_prev: 0, tri: 0, len: 0 }
        }
        fn clock(&mut self, x: bool, frame_start: bool) {
            let x = x as u32;
            if frame_start {
                self.tri = (self.r_prev + self.f_acc) & 0x3F_FFFF;
                self.r_prev = self.r_acc;
                self.len = self.pos;
                self.pos = 1;
                self.cnt = x;
                self.r_acc = x;
                self.f_acc = x;
            } else {
                let cnt_next = self.cnt + x;
                self.r_acc = (self.r_acc + if x != 0 { self.pos + 1 } else { 0 }) & 0x3F_FFFF;
                self.f_acc = (self.f_acc + cnt_next) & 0x3F_FFFF;
                self.cnt = cnt_next & 0xFFF;
                if self.pos != 0xFFF {
                    self.pos += 1;
                }
            }
        }
    }

    /// Runs a first-order modulator at input `vin` (0..1) with jittering window lengths.
    fn run(vin: f64, lens: &[u32]) -> Vec<u16> {
        let mut dec = Decimator::new();
        let mut sums = Accumulator::new();
        let mut acc = 0.0f64;
        let mut out = Vec::new();
        for &len in lens {
            for c in 0..len {
                // feedback density is (1 - vin)
                acc += 1.0 - vin;
                let x = if acc >= 1.0 {
                    acc -= 1.0;
                    true
                } else {
                    false
                };
                dec.clock(x, c == 0);
            }
            let w = ((dec.len as u64) << 48) | ((dec.tri as u64) << 24) | dec.tri as u64;
            let f = parse_miso((w >> 32) as u32, w as u32);
            if sums.push(&f) {
                out.push(sums.take(|n, d| n / d).unwrap()[0]);
            }
        }
        out
    }

    #[test]
    fn frame_words_roundtrip() {
        assert_eq!(mosi_words([0x1234, 0xABCD]), [0xA500_1234, 0xABCD_0000]);
        let v: u64 = (0xB << 60) | (1000 << 48) | (0x2A_AAAA << 24) | 0x15_5555;
        let f = parse_miso((v >> 32) as u32, v as u32);
        assert_eq!(f, MisoFrame { seq: 0xB, window_len: 1000, tri: [0x2A_AAAA, 0x15_5555] });
        assert_eq!(pack_miso(&f), [(v >> 32) as u32, v as u32]);
        assert_eq!(frame_ticks(1), 200);
        assert_eq!(frame_ticks(100), 2);
    }

    /// Five frames per sample (the firmware's rate) give the same value.
    #[test]
    fn accumulator_over_five_frames() {
        let lens: Vec<u32> = (0..60).map(|i| [1000, 1001, 999, 1000, 1002][i % 5]).collect();
        for vin in [0.0, 0.3, 0.5, 1.0] {
            let mut dec = Decimator::new();
            let mut acc = Accumulator::new();
            let mut acc_c = 0.0f64;
            let mut out = Vec::new();
            for &len in &lens {
                for c in 0..len {
                    acc_c += 1.0 - vin;
                    let x = acc_c >= 1.0;
                    if x {
                        acc_c -= 1.0;
                    }
                    dec.clock(x, c == 0);
                }
                let w = ((dec.len as u64) << 48) | ((dec.tri as u64) << 24) | dec.tri as u64;
                acc.push(&parse_miso((w >> 32) as u32, w as u32));
                if acc.frames() == ANALOG_DECIM {
                    out.push(acc.take(|n, d| n / d).unwrap()[0]);
                }
            }
            for &s in &out[1..] {
                let err = (s as f64 - vin * 65535.0).abs();
                assert!(err < 4.0, "vin={vin} got={s} err={err}");
            }
        }
    }

    #[test]
    fn triangle_decimator_tracks_input_with_jittering_windows() {
        let lens: Vec<u32> = (0..200).map(|i| [1000, 1001, 999, 1000, 1002][i % 5]).collect();
        for vin in [0.0, 0.1, 0.25, 0.5, 0.7319, 0.9, 1.0] {
            let out = run(vin, &lens);
            // skip the first frames (window state warming up)
            for &s in &out[3..] {
                let err = (s as f64 - vin * 65535.0).abs();
                // ideal modulator + sinc2 over ~2x1000 clocks: a few LSB of 16 bit
                assert!(err < 4.0, "vin={vin} got={s} err={err}");
            }
        }
    }
}
