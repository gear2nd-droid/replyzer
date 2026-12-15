//! DO sequences: timed DO changes prepared on the PC (UART / SPI / I2C transmit waveforms) and
//! stored in the device, played from a trigger step or on request.
//!
//! The device streams the events to the DO PIO with DMA, so the timing is exact to the tick.
//! Consecutive events must be at least [`MIN_SEQ_SPACING`] ticks apart (the PIO needs 2 ticks to
//! fetch the next event).

pub const MAX_SEQ_SLOTS: usize = 16;
/// Longest sequence (DMA play buffer size).
pub const MAX_SEQ_EVENTS: usize = 1024;
/// Events of all sequences together (the device keeps them in one shared pool).
pub const SEQ_POOL_EVENTS: usize = 4096;
/// Events per `SeqData` message.
pub const SEQ_CHUNK: usize = 32;
pub const MIN_SEQ_SPACING: u32 = 2;

/// One change: at `offset` ticks after the start, DO bits in `mask` become `levels`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SeqEv {
    pub offset: u32,
    pub mask: u8,
    pub levels: u8,
}

/// True if the events can be played as they are (increasing, spaced, within limits).
pub fn is_playable(ev: &[SeqEv]) -> bool {
    ev.len() <= MAX_SEQ_EVENTS
        && ev.windows(2).all(|w| w[1].offset >= w[0].offset.saturating_add(MIN_SEQ_SPACING))
}

/// Where each sequence lives in the shared pool: packed from the start, in no particular order.
/// The pool itself is the caller's (a static array on the device).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SeqTable {
    start: [u16; MAX_SEQ_SLOTS],
    len: [u16; MAX_SEQ_SLOTS],
    used: u16,
}

impl Default for SeqTable {
    fn default() -> Self {
        Self::new()
    }
}

impl SeqTable {
    pub const fn new() -> Self {
        Self { start: [0; MAX_SEQ_SLOTS], len: [0; MAX_SEQ_SLOTS], used: 0 }
    }

    /// Events of `slot` in the pool.
    #[inline(always)]
    pub fn range(&self, slot: usize) -> core::ops::Range<usize> {
        let s = self.start[slot] as usize;
        s..s + self.len[slot] as usize
    }

    #[inline(always)]
    pub fn len(&self, slot: usize) -> usize {
        self.len[slot] as usize
    }

    /// Events in use by all sequences.
    pub fn used(&self) -> usize {
        self.used as usize
    }

    /// Clears `slot` and gives it room for `len` events (contents undefined until written).
    /// The other sequences are moved down to close the gap. False (and `slot` left empty) when
    /// `len` is over [`MAX_SEQ_EVENTS`] or the pool has no room.
    pub fn resize(&mut self, slot: usize, len: usize, pool: &mut [SeqEv]) -> bool {
        if slot >= MAX_SEQ_SLOTS {
            return false;
        }
        // free the old space: everything above it moves down
        let old = self.range(slot);
        let n = old.len();
        if n > 0 {
            pool.copy_within(old.end..self.used as usize, old.start);
            for k in 0..MAX_SEQ_SLOTS {
                if self.start[k] as usize > old.start {
                    self.start[k] -= n as u16;
                }
            }
            self.used -= n as u16;
        }
        self.start[slot] = self.used;
        self.len[slot] = 0;
        if len > MAX_SEQ_EVENTS || self.used as usize + len > pool.len().min(SEQ_POOL_EVENTS) {
            return false;
        }
        self.len[slot] = len as u16;
        self.used += len as u16;
        true
    }
}

/// Output word for the DO PIO: bits 0..7 pin levels, bits 8..15 pin directions (1 = drive).
/// Open-drain bits are driven low for 0 and released (input, pulled up externally) for 1.
pub const fn do_word(levels: u8, open_drain: u8) -> u32 {
    let lv = levels & crate::DO_MASK;
    let od = open_drain & crate::DO_MASK;
    let pins = lv & !od;
    let dirs = (!od | (od & !lv)) & crate::DO_MASK;
    pins as u32 | (dirs as u32) << 8
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn open_drain_word() {
        // push-pull: driven to the level
        assert_eq!(do_word(0b101, 0), 0b101 | 0xFF << 8);
        // open-drain bit 0: low = drive 0, high = release
        assert_eq!(do_word(0b000, 0b001), 0xFF << 8);
        assert_eq!(do_word(0b001, 0b001), 0xFE << 8);
        // DO7 (bit 7) is a real channel
        assert_eq!(do_word(0x80, 0), 0x80 | 0xFF << 8);
    }

    #[test]
    fn pool_packs_and_moves() {
        let mut pool = [SeqEv::default(); SEQ_POOL_EVENTS];
        let mut t = SeqTable::new();
        let fill = |pool: &mut [SeqEv], t: &SeqTable, slot: usize| {
            for (k, e) in pool[t.range(slot)].iter_mut().enumerate() {
                *e = SeqEv { offset: k as u32 * 2, mask: slot as u8, levels: 0 };
            }
        };
        let check = |pool: &[SeqEv], t: &SeqTable, slot: usize| {
            pool[t.range(slot)].iter().enumerate().all(|(k, e)| e.offset == k as u32 * 2 && e.mask == slot as u8)
        };
        for (slot, n) in [(0, 10), (5, 20), (15, 30)] {
            assert!(t.resize(slot, n, &mut pool));
            fill(&mut pool, &t, slot);
        }
        assert_eq!(t.used(), 60);
        // slot 0 grows: 5 and 15 move down, keep their contents, 0 goes to the end
        assert!(t.resize(0, 40, &mut pool));
        fill(&mut pool, &t, 0);
        assert_eq!((t.range(5), t.range(15), t.range(0)), (0..20, 20..50, 50..90));
        assert!(check(&pool, &t, 5) && check(&pool, &t, 15) && check(&pool, &t, 0));
        // too long for one sequence, or for the pool: refused, slot left empty
        assert!(!t.resize(5, MAX_SEQ_EVENTS + 1, &mut pool));
        assert_eq!(t.len(5), 0);
        assert_eq!(t.used(), 70);
        for slot in 1..4 {
            assert!(t.resize(slot, MAX_SEQ_EVENTS, &mut pool));
        }
        // exactly full
        assert!(t.resize(4, SEQ_POOL_EVENTS - t.used(), &mut pool));
        assert_eq!(t.used(), SEQ_POOL_EVENTS);
        assert!(!t.resize(6, 1, &mut pool));
        assert!(check(&pool, &t, 15) && check(&pool, &t, 0));
        // deleting (len 0) frees the space again
        assert!(t.resize(1, 0, &mut pool));
        assert!(t.resize(6, 100, &mut pool));
        assert!(check(&pool, &t, 15) && check(&pool, &t, 0));
    }

    #[test]
    fn playable_spacing() {
        let e = |o| SeqEv { offset: o, mask: 1, levels: 0 };
        assert!(is_playable(&[e(0), e(2), e(10)]));
        assert!(!is_playable(&[e(0), e(1)]));
        assert!(!is_playable(&[e(5), e(3)]));
    }
}
