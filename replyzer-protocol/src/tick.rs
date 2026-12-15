//! 64-bit tick restoration.
//!
//! The PIO input program reports only the low 24 bits of its tick counter.
//! The PIO clock and the RP2040 TIMER come from the same crystal, so the firmware
//! knows the current tick (`now`) exactly and can restore any recent 24-bit value.

pub const TICK24_MASK: u64 = 0x00FF_FFFF;

/// Largest 64-bit tick `<= now` whose low 24 bits equal `t24`.
///
/// Valid as long as the record is younger than 2^24 ticks (1.68 s at 10 MHz).
pub fn restore24(t24: u32, now: u64) -> u64 {
    let t24 = t24 as u64 & TICK24_MASK;
    let base = now & !TICK24_MASK;
    let candidate = base | t24;
    if candidate <= now {
        candidate
    } else {
        candidate.wrapping_sub(1 << 24)
    }
}

/// Largest 64-bit tick `<= now` whose low 32 bits equal `t32` (valid for records younger than
/// 2^32 ticks, 85 s at 50 MHz).
pub fn restore32(t32: u32, now: u64) -> u64 {
    let back = (now as u32).wrapping_sub(t32) as u64;
    now.wrapping_sub(back)
}

/// Fast DI mode (one PIO state machine per channel, 2 sysclk per tick).
///
/// The state machine pushes its down-counter X at every edge. X starts at 0 and is decremented
/// (wrapping) at the start of every 2-cycle loop, before the pin is sampled, so tick k has
/// X = !k; the 6-cycle edge path decrements it only once, so each
/// recorded edge leaves X 2 ticks behind. Edge number `index` (0-based, counted since the
/// start; the DMA transfer count) therefore happened at tick `!raw + 2 × index` (mod 2^32).
pub const FAST_EDGE_LAG: u32 = 2;

pub fn fast_edge_tick32(raw: u32, index: u32) -> u32 {
    (!raw).wrapping_add(FAST_EDGE_LAG.wrapping_mul(index))
}

/// Restores a monotonic sequence of 24-bit ticks without an external clock
/// (each step must be shorter than 2^24 ticks).
#[derive(Debug, Clone, Copy, Default)]
pub struct Unwrapper24 {
    last: u64,
}

impl Unwrapper24 {
    pub const fn new(start: u64) -> Self {
        Self { last: start }
    }

    pub fn next(&mut self, t24: u32) -> u64 {
        let delta = (t24 as u64).wrapping_sub(self.last) & TICK24_MASK;
        self.last += delta;
        self.last
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn restore_near_now() {
        let now = (5u64 << 24) | 100;
        assert_eq!(restore24(50, now), (5 << 24) | 50);
        assert_eq!(restore24(100, now), now);
        assert_eq!(restore24(200, now), (4 << 24) | 200);
    }

    #[test]
    fn restore32_wraps() {
        let now = (3u64 << 32) | 100;
        assert_eq!(restore32(40, now), (3 << 32) | 40);
        assert_eq!(restore32(100, now), now);
        assert_eq!(restore32(0xFFFF_FF00, now), (2 << 32) | 0xFFFF_FF00);
    }

    /// Cycle model of `firmware/src/pio_fast_edge.pio`: the recorded X values, corrected with
    /// `fast_edge_tick32`, give the tick (= cycle / 2) of the loop iteration that saw the edge.
    #[test]
    fn fast_edge_correction_matches_pio_model() {
        // pin level per cycle: edges at arbitrary cycles, at least 8 cycles apart
        let edges_at = [5u64, 20, 21 + 8, 64, 65 + 10, 200, 207, 1000];
        let level_at = |c: u64| edges_at.iter().filter(|&&e| e <= c).count() % 2 == 1;
        #[derive(Clone, Copy, PartialEq)]
        enum Pc {
            Fall,
            WaitRise,
            Wr2,
            Rise,
            WaitFall,
            Wf2,
            JmpFall,
        }
        let mut x: u32 = 0;
        let mut pc = Pc::WaitRise;
        let mut delay = 0;
        let mut out: Vec<(u32, u64)> = Vec::new(); // (raw, cycle of the pin sample)
        let mut sample_cycle = 0;
        for c in 0..1200u64 {
            if delay > 0 {
                delay -= 1;
                continue;
            }
            pc = match pc {
                Pc::Fall => {
                    out.push((x, sample_cycle));
                    delay = 2;
                    Pc::WaitRise
                }
                Pc::WaitRise => {
                    x = x.wrapping_sub(1);
                    Pc::Wr2
                }
                Pc::Wr2 => {
                    sample_cycle = c;
                    if level_at(c) { Pc::Rise } else { Pc::WaitRise }
                }
                Pc::Rise => {
                    out.push((x, sample_cycle));
                    delay = 3;
                    Pc::WaitFall
                }
                Pc::WaitFall => {
                    x = x.wrapping_sub(1);
                    Pc::Wf2
                }
                Pc::Wf2 => {
                    sample_cycle = c;
                    if level_at(c) { Pc::WaitFall } else { Pc::JmpFall }
                }
                Pc::JmpFall => Pc::Fall,
            };
        }
        assert_eq!(out.len(), edges_at.len());
        for (i, &(raw, cyc)) in out.iter().enumerate() {
            // the pin is sampled on the odd cycle of each 2-cycle tick: tick = cycle / 2
            assert_eq!(fast_edge_tick32(raw, i as u32) as u64, cyc / 2, "edge {i}");
            // and the edge is seen within one tick
            assert!(cyc >= edges_at[i] && cyc < edges_at[i] + 2);
        }
    }

    #[test]
    fn unwrap_sequence() {
        let mut u = Unwrapper24::new(0);
        assert_eq!(u.next(10), 10);
        assert_eq!(u.next(0xFF_FFF0), 0xFF_FFF0);
        assert_eq!(u.next(5), (1 << 24) + 5);
    }
}
