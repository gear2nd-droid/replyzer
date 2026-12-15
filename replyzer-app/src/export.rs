//! VCD (DI) and CSV (decoded events) export.

use std::fmt::Write as _;
use std::io;
use std::path::Path;

use crate::capture::Capture;
use crate::decode::{Event, Kind, ascii};

pub fn vcd(cap: &Capture, names: &[String], path: &Path) -> io::Result<()> {
    // Every supported tick rate divides 1 GHz, so 1 ns resolution is exact.
    let ns_per_tick = 1_000_000_000u64 / cap.tick_hz as u64;
    let mut s = String::new();
    s += "$version Replyzer $end\n$timescale 1ns $end\n$scope module replyzer $end\n";
    for (i, n) in names.iter().enumerate() {
        let id = (b'!' + i as u8) as char;
        let name: String = n.chars().map(|c| if c.is_whitespace() { '_' } else { c }).collect();
        let _ = writeln!(s, "$var wire 1 {id} {name} $end");
    }
    s += "$upscope $end\n$enddefinitions $end\n";
    let mut prev: Option<u8> = None;
    for &(t, lv) in &cap.di {
        let _ = writeln!(s, "#{}", t * ns_per_tick);
        for i in 0..names.len() {
            let v = (lv >> i) & 1;
            if prev.is_none_or(|p| (p >> i) & 1 != v) {
                let _ = writeln!(s, "{v}{}", (b'!' + i as u8) as char);
            }
        }
        prev = Some(lv);
    }
    let _ = writeln!(s, "#{}", cap.end_tick * ns_per_tick);
    std::fs::write(path, s)
}

pub fn csv(events: &[Event], lanes: &[&str], tick_hz: u32, path: &Path) -> io::Result<()> {
    let hz = tick_hz as f64;
    let mut s = String::from("start_s,end_s,lane,kind,value_hex,ascii,text\n");
    for e in events {
        let kind = match e.kind {
            Kind::Data => "data",
            Kind::Control => "control",
            Kind::Error => "error",
        };
        let (hex, asc) = match e.value {
            Some(v) => (format!("{v:02X}"), ascii(v)),
            None => (String::new(), String::new()),
        };
        let lane = lanes.get(e.lane as usize).copied().unwrap_or("");
        let _ = writeln!(
            s,
            "{:.9},{:.9},{lane},{kind},{hex},\"{}\",\"{}\"",
            e.start as f64 / hz,
            e.end as f64 / hz,
            asc.replace('"', "\"\""),
            e.text.replace('"', "\"\"")
        );
    }
    std::fs::write(path, s)
}
