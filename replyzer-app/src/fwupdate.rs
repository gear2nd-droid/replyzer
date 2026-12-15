//! Firmware update over USB without a debug probe:
//! 1. `Reboot { bootsel: true }` → the RP2040 restarts into its ROM bootloader (drive "RPI-RP2"),
//! 2. the UF2 file is copied to that drive; the RP2040 writes it and starts the new firmware.
//!
//! The FPGA bitstream is embedded in the firmware, so this updates both.
//! An `.elf` from `cargo build` is converted to UF2 here.

use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};
use crate::tr;

const UF2_MAGIC0: u32 = 0x0A32_4655;
const UF2_MAGIC1: u32 = 0x9E5D_5157;
const UF2_MAGIC_END: u32 = 0x0AB1_6F30;
const UF2_FLAG_FAMILY: u32 = 0x0000_2000;
const RP2040_FAMILY: u32 = 0xE48B_FF56;
const FLASH_BASE: u32 = 0x1000_0000;
const FLASH_END: u32 = 0x1100_0000;
const PAGE: u32 = 256;

/// Firmware file (`.uf2` as is, `.elf` converted).
pub fn load(path: &Path) -> Result<Vec<u8>, String> {
    let data = std::fs::read(path).map_err(|e| tr!("Cannot read {path}: {e}", path = path.display(), e = e))?;
    if data.len() >= 512 && u32::from_le_bytes(data[0..4].try_into().unwrap()) == UF2_MAGIC0 {
        return Ok(data);
    }
    if data.starts_with(b"\x7fELF") {
        return uf2_from_elf(&data);
    }
    Err(tr!("The file is neither UF2 nor ELF").into())
}

/// Converts the flash-resident load segments of a 32-bit little-endian ELF to UF2 blocks.
pub fn uf2_from_elf(elf: &[u8]) -> Result<Vec<u8>, String> {
    let rd32 = |o: usize| -> Result<u32, String> {
        elf.get(o..o + 4).map(|b| u32::from_le_bytes(b.try_into().unwrap())).ok_or(tr!("The ELF file is truncated").to_string())
    };
    let rd16 = |o: usize| -> Result<u16, String> {
        elf.get(o..o + 2).map(|b| u16::from_le_bytes(b.try_into().unwrap())).ok_or(tr!("The ELF file is truncated").to_string())
    };
    if elf.get(4) != Some(&1) || elf.get(5) != Some(&1) {
        return Err(tr!("Not a 32-bit little-endian ELF").into());
    }
    let phoff = rd32(0x1C)? as usize;
    let phentsize = rd16(0x2A)? as usize;
    let phnum = rd16(0x2C)? as usize;
    // flash image, page by page
    let mut pages: std::collections::BTreeMap<u32, [u8; PAGE as usize]> = Default::default();
    for i in 0..phnum {
        let ph = phoff + i * phentsize;
        let (ptype, offset, paddr, filesz) = (rd32(ph)?, rd32(ph + 4)?, rd32(ph + 12)?, rd32(ph + 16)?);
        // PT_LOAD with bytes in the file, at a flash address (LMA)
        if ptype != 1 || filesz == 0 || !(FLASH_BASE..FLASH_END).contains(&paddr) {
            continue;
        }
        let bytes = elf
            .get(offset as usize..(offset + filesz) as usize)
            .ok_or(tr!("An ELF segment lies outside the file"))?;
        for (k, &b) in bytes.iter().enumerate() {
            let addr = paddr + k as u32;
            let page = pages.entry(addr & !(PAGE - 1)).or_insert([0; PAGE as usize]);
            page[(addr % PAGE) as usize] = b;
        }
    }
    if pages.is_empty() {
        return Err(tr!("Nothing to place in flash (is this an RP2040 ELF?)").into());
    }
    let n = pages.len() as u32;
    let mut out = Vec::with_capacity(n as usize * 512);
    for (i, (addr, data)) in pages.iter().enumerate() {
        let mut block = [0u8; 512];
        let words = [UF2_MAGIC0, UF2_MAGIC1, UF2_FLAG_FAMILY, *addr, PAGE, i as u32, n, RP2040_FAMILY];
        for (k, w) in words.iter().enumerate() {
            block[k * 4..k * 4 + 4].copy_from_slice(&w.to_le_bytes());
        }
        block[32..32 + PAGE as usize].copy_from_slice(data);
        block[508..512].copy_from_slice(&UF2_MAGIC_END.to_le_bytes());
        out.extend_from_slice(&block);
    }
    Ok(out)
}

/// Mount point of an RP2040 in BOOTSEL mode (a drive with INFO_UF2.TXT naming RPI-RP2).
pub fn find_bootloader_drive() -> Option<PathBuf> {
    let mut candidates: Vec<PathBuf> = Vec::new();
    if cfg!(windows) {
        candidates.extend((b'D'..=b'Z').map(|c| PathBuf::from(format!("{}:\\", c as char))));
    } else {
        for base in ["/media", "/run/media", "/Volumes", "/mnt"] {
            candidates.push(PathBuf::from(base).join("RPI-RP2"));
            if let Ok(users) = std::fs::read_dir(base) {
                for u in users.flatten() {
                    candidates.push(u.path().join("RPI-RP2"));
                }
            }
        }
    }
    candidates.into_iter().find(|d| {
        std::fs::read_to_string(d.join("INFO_UF2.TXT")).is_ok_and(|t| t.contains("RPI-RP2"))
    })
}

/// Waits for the bootloader drive and copies the UF2 image to it. `log` gets progress lines.
pub fn write_to_bootloader(uf2: &[u8], timeout: Duration, log: &mut dyn FnMut(String)) -> Result<(), String> {
    let t0 = Instant::now();
    let drive = loop {
        if let Some(d) = find_bootloader_drive() {
            break d;
        }
        if t0.elapsed() > timeout {
            return Err(tr!("The bootloader drive (RPI-RP2) was not found. Plug USB back in while holding BOOTSEL, then try again")
                .into());
        }
        std::thread::sleep(Duration::from_millis(250));
    };
    log(tr!("Bootloader drive: {drive}", drive = drive.display()));
    let dst = drive.join("FIRMWARE.UF2");
    // the RP2040 reboots as soon as the last block is written, which can end the write with an error
    match std::fs::write(&dst, uf2) {
        Ok(()) => {}
        Err(e) if find_bootloader_drive().is_none() => {
            log(tr!("The drive went away after the write (normal): {e}", e = e));
        }
        Err(e) => return Err(tr!("Cannot write {path}: {e}", path = dst.display(), e = e)),
    }
    log(tr!("Wrote {kib} KiB. The device restarts with the new firmware", kib = uf2.len() / 1024));
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A minimal ELF32 with one flash segment and one RAM segment.
    fn tiny_elf(flash: &[u8]) -> Vec<u8> {
        let mut e = vec![0u8; 0x200];
        e[0..4].copy_from_slice(b"\x7fELF");
        e[4] = 1;
        e[5] = 1;
        e[0x1C..0x20].copy_from_slice(&0x34u32.to_le_bytes()); // phoff
        e[0x2A..0x2C].copy_from_slice(&32u16.to_le_bytes()); // phentsize
        e[0x2C..0x2E].copy_from_slice(&2u16.to_le_bytes()); // phnum
        let ph = |e: &mut Vec<u8>, at: usize, off: u32, paddr: u32, size: u32| {
            for (k, v) in [1u32, off, paddr, paddr, size, size].iter().enumerate() {
                e[at + k * 4..at + k * 4 + 4].copy_from_slice(&v.to_le_bytes());
            }
        };
        ph(&mut e, 0x34, 0x100, 0x1000_0000 + 200, flash.len() as u32);
        ph(&mut e, 0x54, 0x100, 0x2000_0000, 16); // RAM: skipped
        e[0x100..0x100 + flash.len()].copy_from_slice(flash);
        e
    }

    /// The real firmware (if it was built): starts with boot2 at the flash base, addresses rise.
    #[test]
    fn real_firmware_elf_converts() {
        let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../firmware/target/thumbv6m-none-eabi/release/dual_core");
        let Ok(uf2) = load(&p) else { return };
        let addr = |i: usize| u32::from_le_bytes(uf2[i * 512 + 12..i * 512 + 16].try_into().unwrap());
        let n = uf2.len() / 512;
        assert!(n > 10);
        assert_eq!(addr(0), FLASH_BASE);
        assert!((1..n).all(|i| addr(i) > addr(i - 1)));
    }

    #[test]
    fn elf_to_uf2_pages() {
        let flash: Vec<u8> = (0..100u8).collect(); // 200..300: spans two 256-byte pages
        let uf2 = uf2_from_elf(&tiny_elf(&flash)).unwrap();
        assert_eq!(uf2.len(), 2 * 512);
        let w = |b: &[u8], i: usize| u32::from_le_bytes(b[i * 4..i * 4 + 4].try_into().unwrap());
        let (b0, b1) = (&uf2[..512], &uf2[512..]);
        assert_eq!((w(b0, 0), w(b0, 1), w(b0, 3), w(b0, 5), w(b0, 6), w(b0, 7)), (UF2_MAGIC0, UF2_MAGIC1, 0x1000_0000, 0, 2, RP2040_FAMILY));
        assert_eq!(w(b1, 3), 0x1000_0100);
        assert_eq!(b0[32 + 200], 0);
        assert_eq!(b0[32 + 255], 55);
        assert_eq!(b1[32], 56);
        assert_eq!(u32::from_le_bytes(b1[508..512].try_into().unwrap()), UF2_MAGIC_END);
    }
}
