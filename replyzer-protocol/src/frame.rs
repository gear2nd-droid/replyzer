//! Frame layer: `COBS(payload ++ crc16_le(payload)) ++ 0x00`.
//!
//! CRC is CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no xorout).

use crate::Error;

/// Upper bound of the encoded size of a payload of `n` bytes.
pub const fn max_encoded_len(n: usize) -> usize {
    let raw = n + 2; // + CRC
    raw + raw / 254 + 1 + 1 // COBS overhead + leading code + delimiter
}

/// Byte-wise CRC table (512 B), built at compile time. ~8x faster than bit by bit, which matters
/// on the RP2040 where every transmitted byte goes through it.
/// A static in RAM on the device: core1 reads it for every byte sent, and from flash those reads
/// compete with core0's code in the shared XIP cache (AD frames were lost at 50 kS/s output).
#[cfg_attr(all(target_arch = "arm", target_os = "none"), unsafe(link_section = ".data.crc_table"))]
static CRC_TABLE: [u16; 256] = {
    let mut t = [0u16; 256];
    let mut i = 0;
    while i < 256 {
        let mut crc = (i as u16) << 8;
        let mut k = 0;
        while k < 8 {
            crc = if crc & 0x8000 != 0 { (crc << 1) ^ 0x1021 } else { crc << 1 };
            k += 1;
        }
        t[i] = crc;
        i += 1;
    }
    t
};

#[cfg_attr(all(target_arch = "arm", target_os = "none"), unsafe(link_section = ".data.ram_func"))]
pub fn crc16(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        crc = (crc << 8) ^ CRC_TABLE[((crc >> 8) as u8 ^ b) as usize];
    }
    crc
}

/// Encode `payload` into `out`. Returns the number of bytes written (including the `0x00`).
#[cfg_attr(all(target_arch = "arm", target_os = "none"), unsafe(link_section = ".data.ram_func"))]
pub fn encode(payload: &[u8], out: &mut [u8]) -> Result<usize, Error> {
    if out.len() < max_encoded_len(payload.len()) {
        return Err(Error::BufferFull);
    }
    let crc = crc16(payload).to_le_bytes();
    let mut code_pos = 0usize;
    let mut w = 1usize;
    let mut code = 1u8;
    for &b in payload.iter().chain(crc.iter()) {
        if b == 0 {
            out[code_pos] = code;
            code_pos = w;
            w += 1;
            code = 1;
        } else {
            out[w] = b;
            w += 1;
            code += 1;
            if code == 0xFF {
                out[code_pos] = code;
                code_pos = w;
                w += 1;
                code = 1;
            }
        }
    }
    out[code_pos] = code;
    out[w] = 0;
    Ok(w + 1)
}

/// Decode one COBS frame (without the trailing `0x00`) in place.
/// Returns the payload slice with the CRC verified and stripped.
pub fn decode_in_place(buf: &mut [u8]) -> Result<&[u8], Error> {
    let mut r = 0usize;
    let mut w = 0usize;
    while r < buf.len() {
        let code = buf[r];
        if code == 0 {
            return Err(Error::Cobs);
        }
        r += 1;
        let n = code as usize - 1;
        if r + n > buf.len() {
            return Err(Error::Cobs);
        }
        buf.copy_within(r..r + n, w);
        r += n;
        w += n;
        if code != 0xFF && r < buf.len() {
            buf[w] = 0;
            w += 1;
        }
    }
    if w < 2 {
        return Err(Error::Truncated);
    }
    let (payload, crc) = buf[..w].split_at(w - 2);
    if crc16(payload) != u16::from_le_bytes([crc[0], crc[1]]) {
        return Err(Error::Crc);
    }
    Ok(payload)
}

/// Streaming receiver: feed bytes, get decoded payloads.
///
/// `N` must be at least [`crate::MAX_FRAME`] for full-size frames.
pub struct FrameReceiver<const N: usize> {
    buf: [u8; N],
    len: usize,
    overflow: bool,
}

impl<const N: usize> Default for FrameReceiver<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> FrameReceiver<N> {
    pub const fn new() -> Self {
        Self { buf: [0; N], len: 0, overflow: false }
    }

    /// Feed bytes. `on_frame` is called for each complete frame with the decode result.
    pub fn feed(&mut self, data: &[u8], mut on_frame: impl FnMut(Result<&[u8], Error>)) {
        for &b in data {
            if b == 0 {
                if self.overflow {
                    on_frame(Err(Error::BufferFull));
                } else if self.len > 0 {
                    let len = self.len;
                    on_frame(decode_in_place(&mut self.buf[..len]));
                }
                self.len = 0;
                self.overflow = false;
            } else if self.len < N {
                self.buf[self.len] = b;
                self.len += 1;
            } else {
                self.overflow = true;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn roundtrip(payload: &[u8]) {
        let mut out = [0u8; 2048];
        let n = encode(payload, &mut out).unwrap();
        assert_eq!(out[n - 1], 0);
        assert!(out[..n - 1].iter().all(|&b| b != 0));
        let mut rx = FrameReceiver::<2048>::new();
        let mut got = 0;
        rx.feed(&out[..n], |r| {
            assert_eq!(r.unwrap(), payload);
            got += 1;
        });
        assert_eq!(got, 1);
    }

    #[test]
    fn cobs_roundtrip() {
        roundtrip(&[]);
        roundtrip(&[0]);
        roundtrip(&[0, 0, 0]);
        roundtrip(&[1, 2, 3]);
        let mut big = [0u8; 1024];
        for (i, b) in big.iter_mut().enumerate() {
            *b = (i % 7) as u8;
        }
        roundtrip(&big);
        let ones = [0x55u8; 600];
        roundtrip(&ones);
    }

    #[test]
    fn crc_known_value() {
        assert_eq!(crc16(b"123456789"), 0x29B1);
    }

    #[test]
    fn corrupted_frame_is_rejected() {
        let mut out = [0u8; 64];
        let n = encode(&[1, 2, 3, 4], &mut out).unwrap();
        out[2] ^= 0x10;
        let mut rx = FrameReceiver::<64>::new();
        rx.feed(&out[..n], |r| assert!(r.is_err()));
    }
}
