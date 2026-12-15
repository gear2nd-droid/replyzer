//! Crash report and log file of the PC programs, next to the settings
//! (`%APPDATA%\replyzer\`):
//!
//! - `crash.log`: every panic (any thread) with its message, source location and backtrace,
//!   appended. `last_crash.txt` holds the latest one until the next start reads it
//!   ([`take_last_crash`]), so the GUI can say that the previous run ended in a crash.
//! - `<name>.log`: the GUI's log lines with the time ([`log_line`]), so that what happened
//!   just before a crash is kept. Over 4 MB at start it is renamed to `<name>.old.log`.

use std::fs::{self, File, OpenOptions};
use std::io::Write;
use std::path::PathBuf;
use std::sync::Mutex;
use std::time::{SystemTime, UNIX_EPOCH};

static LOG: Mutex<Option<File>> = Mutex::new(None);

fn dir() -> Option<PathBuf> {
    crate::settings::path()?.parent().map(|d| d.to_path_buf())
}

/// "2026-11-26 19:34:59.123 UTC" (no time zone database here, so UTC).
pub fn timestamp() -> String {
    let d = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default();
    let secs = d.as_secs() as i64;
    let (days, rem) = (secs.div_euclid(86_400), secs.rem_euclid(86_400));
    // civil date from days since 1970-01-01 (H. Hinnant's algorithm)
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + (month <= 2) as i64;
    format!(
        "{year:04}-{month:02}-{day:02} {:02}:{:02}:{:02}.{:03} UTC",
        rem / 3600,
        rem / 60 % 60,
        rem % 60,
        d.subsec_millis()
    )
}

/// Installs the panic hook and opens `<name>.log`. Call first thing in `main`.
pub fn install(name: &'static str) {
    if let Some(d) = dir() {
        let _ = fs::create_dir_all(&d);
        let log = d.join(format!("{name}.log"));
        if fs::metadata(&log).is_ok_and(|m| m.len() > 4 << 20) {
            let _ = fs::rename(&log, d.join(format!("{name}.old.log")));
        }
        if let Ok(f) = OpenOptions::new().create(true).append(true).open(&log) {
            *LOG.lock().unwrap_or_else(|e| e.into_inner()) = Some(f);
        }
    }
    log_line(&format!("---- {name} {} started", env!("CARGO_PKG_VERSION")));
    let default = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        let thread = std::thread::current().name().unwrap_or("?").to_owned();
        let bt = std::backtrace::Backtrace::force_capture();
        let report = format!(
            "==== {} {name} {} crashed\nthread: {thread}\n{info}\n\nbacktrace:\n{bt}\n",
            timestamp(),
            env!("CARGO_PKG_VERSION")
        );
        if let Some(d) = dir() {
            if let Ok(mut f) = OpenOptions::new().create(true).append(true).open(d.join("crash.log")) {
                let _ = f.write_all(report.as_bytes());
            }
            // one line: "panicked at file:line:col: message"
            let one = info.to_string().split_whitespace().collect::<Vec<_>>().join(" ");
            let _ = fs::write(d.join("last_crash.txt"), format!("{} {name} thread {thread}: {one}", timestamp()));
        }
        log_line(&format!("CRASH thread {thread}: {info}"));
        default(info);
    }));
}

/// Appends one line with the time to `<name>.log` (written at once, so that it survives a crash).
pub fn log_line(s: &str) {
    if let Some(f) = LOG.lock().unwrap_or_else(|e| e.into_inner()).as_mut() {
        let _ = writeln!(f, "{} {s}", timestamp());
    }
}

/// The previous run's crash (one line), once: the file is removed. Details are in `crash.log`.
pub fn take_last_crash() -> Option<(String, PathBuf)> {
    let d = dir()?;
    let p = d.join("last_crash.txt");
    let s = fs::read_to_string(&p).ok()?;
    let _ = fs::remove_file(&p);
    Some((s.lines().next().unwrap_or_default().to_owned(), d.join("crash.log")))
}

/// Text for a crash the device reported (`DeviceInfo::crash`).
pub fn device_crash_text(c: &replyzer_protocol::msg::CrashInfo) -> String {
    use replyzer_protocol::msg::crash;
    let what = match c.kind {
        crash::PANIC => "panic",
        crash::HARD_FAULT => "hard fault",
        crash::WATCHDOG => "watchdog reset (core0 stopped)",
        crash::CORE1_STALL => "core1 (USB) stopped",
        _ => "unknown",
    };
    let mut s = format!("{what} on core{} after {:.1} s", c.core, c.uptime_ms as f64 / 1000.0);
    if c.pc != 0 || c.lr != 0 {
        s += &format!(", PC {:08X} LR {:08X}", c.pc, c.lr);
    }
    let m = String::from_utf8_lossy(c.message()).into_owned();
    if !m.is_empty() {
        s += &format!(": {m}");
    }
    s
}

#[cfg(test)]
mod tests {
    #[test]
    fn timestamp_format() {
        let t = super::timestamp();
        assert_eq!(t.len(), "2026-11-26 19:34:59.123 UTC".len(), "{t}");
        assert!(t.starts_with("20"), "{t}");
    }
}
