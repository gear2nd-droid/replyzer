//! Capture files (`.rzcap`): everything recorded plus the settings used.
//!
//! Layout: `SHRKCAP1\n`, header length (u64 LE), JSON header (tick rate, range, waveform segments,
//! settings), then binary arrays, each prefixed with its element count (u64 LE):
//! DI `(u64 tick, u8 levels)`, AD `(u64, u16, u16)`, DO `(u64, u8)`, DA `(u64, u16, u16)`,
//! trigger fires `(u64, u8 rule)`.

use std::io::{BufReader, BufWriter, Read, Write};
use std::path::Path;
use std::sync::Arc;

use serde::{Deserialize, Serialize};
use replyzer_protocol::wave::{WAVE_POINTS, WaveCfg};

use crate::capture::{AnalogSample, Capture, WaveSeg};
use crate::fgen::SentWave;
use crate::settings::Settings;
use crate::tr;

const MAGIC: &[u8; 9] = b"SHRKCAP1\n";

#[derive(Serialize, Deserialize)]
struct WaveSegFile {
    ch: u8,
    start: u64,
    end: Option<u64>,
    table: Vec<u16>,
    phase_inc: u32,
    phase0: u32,
    cycles: u32,
    interp: bool,
}

#[derive(Serialize, Deserialize)]
struct Header {
    tick_hz: u32,
    analog_period: u32,
    begin_tick: u64,
    end_tick: u64,
    waves: Vec<WaveSegFile>,
    settings: Settings,
}

fn w64(w: &mut impl Write, v: u64) -> std::io::Result<()> {
    w.write_all(&v.to_le_bytes())
}

fn r64(r: &mut impl Read) -> std::io::Result<u64> {
    let mut b = [0u8; 8];
    r.read_exact(&mut b)?;
    Ok(u64::from_le_bytes(b))
}

fn write_levels(w: &mut impl Write, v: &[(u64, u8)]) -> std::io::Result<()> {
    w64(w, v.len() as u64)?;
    for &(t, l) in v {
        w64(w, t)?;
        w.write_all(&[l])?;
    }
    Ok(())
}

fn read_levels(r: &mut impl Read) -> std::io::Result<Vec<(u64, u8)>> {
    let n = r64(r)? as usize;
    let mut v = Vec::with_capacity(n.min(1 << 26));
    for _ in 0..n {
        let t = r64(r)?;
        let mut l = [0u8];
        r.read_exact(&mut l)?;
        v.push((t, l[0]));
    }
    Ok(v)
}

fn write_samples(w: &mut impl Write, v: &[AnalogSample]) -> std::io::Result<()> {
    w64(w, v.len() as u64)?;
    for &(t, s) in v {
        w64(w, t)?;
        w.write_all(&s[0].to_le_bytes())?;
        w.write_all(&s[1].to_le_bytes())?;
    }
    Ok(())
}

fn read_samples(r: &mut impl Read) -> std::io::Result<Vec<AnalogSample>> {
    let n = r64(r)? as usize;
    let mut v = Vec::with_capacity(n.min(1 << 26));
    for _ in 0..n {
        let t = r64(r)?;
        let mut b = [0u8; 4];
        r.read_exact(&mut b)?;
        v.push((t, [u16::from_le_bytes([b[0], b[1]]), u16::from_le_bytes([b[2], b[3]])]));
    }
    Ok(v)
}

pub fn save(path: &Path, cap: &Capture, settings: &Settings) -> Result<(), String> {
    let header = Header {
        tick_hz: cap.tick_hz,
        analog_period: cap.analog_period,
        begin_tick: cap.begin_tick,
        end_tick: cap.end_tick,
        waves: cap
            .waves
            .iter()
            .map(|w| WaveSegFile {
                ch: w.ch,
                start: w.start,
                end: w.end,
                table: w.wave.table.to_vec(),
                phase_inc: w.wave.cfg.phase_inc,
                phase0: w.wave.cfg.phase0,
                cycles: w.wave.cfg.cycles,
                interp: w.wave.cfg.interp,
            })
            .collect(),
        settings: settings.clone(),
    };
    let json = serde_json::to_vec(&header).map_err(|e| e.to_string())?;
    let f = std::fs::File::create(path).map_err(|e| tr!("Cannot create {path}: {e}", path = path.display(), e = e))?;
    let mut w = BufWriter::new(f);
    let io = |e: std::io::Error| e.to_string();
    w.write_all(MAGIC).map_err(io)?;
    w64(&mut w, json.len() as u64).map_err(io)?;
    w.write_all(&json).map_err(io)?;
    write_levels(&mut w, &cap.di).map_err(io)?;
    write_samples(&mut w, &cap.analog).map_err(io)?;
    write_levels(&mut w, &cap.do_ev).map_err(io)?;
    write_samples(&mut w, &cap.da_ev).map_err(io)?;
    let fired: Vec<(u64, u8)> = cap.fired.clone();
    write_levels(&mut w, &fired).map_err(io)?;
    w.flush().map_err(io)
}

pub fn load(path: &Path) -> Result<(Capture, Settings), String> {
    let f = std::fs::File::open(path).map_err(|e| tr!("Cannot open {path}: {e}", path = path.display(), e = e))?;
    let mut r = BufReader::new(f);
    let io = |e: std::io::Error| tr!("The file is damaged: {e}", e = e);
    let mut magic = [0u8; 9];
    r.read_exact(&mut magic).map_err(io)?;
    if &magic != MAGIC {
        return Err(tr!("Not a Replyzer capture file").into());
    }
    let n = r64(&mut r).map_err(io)? as usize;
    let mut json = vec![0u8; n];
    r.read_exact(&mut json).map_err(io)?;
    let h: Header = serde_json::from_slice(&json).map_err(|e| tr!("Cannot read the header: {e}", e = e))?;
    let mut cap = Capture::new(h.tick_hz, h.analog_period);
    cap.begin_tick = h.begin_tick;
    cap.end_tick = h.end_tick;
    cap.di = read_levels(&mut r).map_err(io)?;
    cap.analog = read_samples(&mut r).map_err(io)?;
    cap.do_ev = read_levels(&mut r).map_err(io)?;
    cap.da_ev = read_samples(&mut r).map_err(io)?;
    cap.fired = read_levels(&mut r).map_err(io)?;
    for w in h.waves {
        let mut table = [0u16; WAVE_POINTS];
        for (d, s) in table.iter_mut().zip(&w.table) {
            *d = *s;
        }
        let cfg = WaveCfg { phase_inc: w.phase_inc, phase0: w.phase0, cycles: w.cycles, interp: w.interp };
        cap.waves.push(WaveSeg { ch: w.ch, start: w.start, end: w.end, wave: SentWave { table: Arc::new(table), cfg } });
    }
    Ok((cap, h.settings))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip() {
        let mut cap = Capture::new(10_000_000, 200);
        cap.di = vec![(0, 0x01), (15, 0x03), (1 << 40, 0x00)];
        cap.analog = vec![(0, [1, 2]), (200, [65535, 0])];
        cap.do_ev = vec![(5, 0xFF)];
        cap.da_ev = vec![(0, [100, 200])];
        cap.fired = vec![(15, 2)];
        cap.end_tick = 1 << 40;
        cap.waves.push(WaveSeg {
            ch: 1,
            start: 100,
            end: None,
            wave: SentWave { table: Arc::new(std::array::from_fn(|i| i as u16)), cfg: WaveCfg { phase_inc: 9, phase0: 1, cycles: 3, interp: true } },
        });
        let settings = Settings { port: "COM9".into(), di_user_names: vec!["A".into()], ..Default::default() };
        let p = std::env::temp_dir().join(format!("replyzer_cap_test_{}.rzcap", std::process::id()));
        save(&p, &cap, &settings).unwrap();
        let (c2, s2) = load(&p).unwrap();
        let _ = std::fs::remove_file(&p);
        assert_eq!((c2.tick_hz, c2.analog_period, c2.end_tick), (cap.tick_hz, cap.analog_period, cap.end_tick));
        assert_eq!((&c2.di, &c2.analog, &c2.do_ev, &c2.da_ev, &c2.fired), (&cap.di, &cap.analog, &cap.do_ev, &cap.da_ev, &cap.fired));
        assert_eq!(c2.waves[0].wave, cap.waves[0].wave);
        assert_eq!(s2, settings);
    }
}
