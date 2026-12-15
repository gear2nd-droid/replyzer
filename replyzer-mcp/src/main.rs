//! MCP (Model Context Protocol) server for Replyzer: lets an AI assistant connect,
//! capture and decode signals, and drive DO / DA / waveforms / UART-SPI-I2C messages.
//!
//! Transport: stdio, one JSON-RPC 2.0 message per line. Register e.g. with Claude Code:
//! `claude mcp add replyzer -- <path>/replyzer-mcp` (add `--demo` to use the built-in demo device).
//! While the GUI runs and is connected, the device is used through the GUI (`replyzer_app::bridge`);
//! otherwise the server opens the serial port itself.

// the tool schema is one large json! literal
#![recursion_limit = "256"]

use std::cell::Cell;
use std::io::{BufRead, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use serde_json::{Value, json};
use replyzer_app::capture::{Capture, ad_volts, da_code, fmt_freq};
use replyzer_app::decode::{self, Config, Parity, i2c::I2cConfig, spi::SpiConfig, uart::UartConfig};
use replyzer_app::fgen::{FgSettings, SentWave, Shape};
use replyzer_app::bridge::UiSync;
use replyzer_app::settings::{DecoderSetting, Pull};
use replyzer_app::link::{Incoming, Link, list_ports};
use replyzer_app::trigger_ui::{EdgeSel, EvKind, StepKind, Tri, TrigSlot, UiStep, mask_text};
use replyzer_protocol::analog::{self, ANALOG_DECIM, Accumulator, parse_miso};
use replyzer_protocol::trigger::{MAX_RULES, MAX_STEPS, MIN_ACTION_DELAY_US, RuleMask};
use replyzer_app::txproto::{ParitySel, TxKind, TxSlot};
use replyzer_protocol::msg::{CaptureConfig, DeviceInfo, HostMsg};
use replyzer_protocol::seq::{MAX_SEQ_EVENTS, SEQ_CHUNK, SEQ_POOL_EVENTS, SeqEv};
use replyzer_protocol::{BASE_TICK_HZ, DI_CHANNELS, PROTOCOL_VERSION, TICK_DIVIDERS};

const MCP_VERSION: &str = "2025-06-18";
/// Longest single capture. Long ones keep the record continuous (no gaps between calls); the
/// call blocks for that long (MCP clients may need a longer tool timeout, e.g. MCP_TOOL_TIMEOUT).
const MAX_CAPTURE_S: f64 = 300.0;
/// Sequence slot used by `send_message` (the last one; trigger messages use 0..MCP_SEQ_SLOT).
const MCP_SEQ_SLOT: u8 = (replyzer_protocol::seq::MAX_SEQ_SLOTS - 1) as u8;

struct Session {
    link: Option<Link>,
    info: Option<DeviceInfo>,
    demo_default: bool,
    /// Tick rate of the last capture configuration (messages and trigger times are in ticks).
    tick_hz: u32,
    /// Rules set with `set_trigger`; re-sent at every capture start.
    triggers: Triggers,
    /// Open-drain DO pins of the trigger messages (kept when `send_message` changes DoConfig).
    trig_open_drain: u8,
    /// Last `waveform` settings per DA channel (default for "wave" trigger actions).
    fg: [Option<FgSettings>; 2],
    /// Internal pull resistors of the DI pins.
    di_pull: [Pull; DI_CHANNELS],
    /// What each DA channel's generator was last loaded with (waveform segments of saved captures).
    fg_sent: [Option<SentWave>; 2],
}

type ToolResult = Result<String, String>;

impl Session {
    fn link(&mut self) -> Result<&mut Link, String> {
        if self.link.is_none() {
            // connect on first use
            self.connect(&json!({ "demo": self.demo_default }))?;
        }
        self.link.as_mut().ok_or_else(|| "未接続".to_string())
    }

    fn send(&mut self, m: HostMsg) -> Result<(), String> {
        self.link()?.send(m).map_err(|e| format!("送信失敗: {e}"))
    }

    /// Receives for `d`, passing every message to `f`.
    fn pump(&mut self, d: Duration, f: &mut dyn FnMut(Incoming)) -> Result<(), String> {
        let end = Instant::now() + d;
        let link = self.link()?;
        loop {
            let now = Instant::now();
            if now >= end {
                return Ok(());
            }
            if let Some(m) = link.recv_timeout((end - now).min(Duration::from_millis(50))) {
                if let Incoming::Closed(e) = &m {
                    return Err(format!("切断されました: {e}"));
                }
                f(m);
            }
        }
    }

    fn connect(&mut self, a: &Value) -> ToolResult {
        self.link = None;
        let demo = a["demo"].as_bool().unwrap_or(false);
        // While the GUI runs, always go through it (also when a port is given): the GUI then
        // shows the captures and the settings. It connects to the device itself if needed.
        let link = if demo {
            Link::open_demo(true)
        } else if let Some(l) = Link::open_bridge().map_err(|e| format!("{e}（GUI を通して使います）"))? {
            l
        } else if let Some(p) = a["port"].as_str() {
            Link::open_serial(p).map_err(|e| format!("{p} を開けません: {e}"))?
        } else {
            let port = list_ports()
                .into_iter()
                .find(|p| p.is_shrike)
                .map(|p| p.name)
                .ok_or("Shrike のポートが見つかりません")?;
            Link::open_serial(&port).map_err(|e| format!("{port} を開けません: {e}"))?
        };
        let bridged = link.is_bridged();
        self.link = Some(link);
        self.send(HostMsg::Hello)?;
        let mut info = None;
        self.pump(Duration::from_millis(800), &mut |m| {
            if let Incoming::Info(i) = m {
                info = Some(i);
            }
        })?;
        let i = info.ok_or("デバイスが応答しません（ファーム未書込 / 別のポート / sigrok 互換モード）")?;
        self.info = Some(i);
        // calibration stored in the board's flash (GUI: assembly check & calibration wizard)
        let key = replyzer_app::settings::board_key(&i.board_id);
        let cal = i.cal.map(|c| replyzer_app::capture::Calibration::from_device(&c));
        replyzer_app::capture::set_calibration(cal.unwrap_or_default());
        // DI pulls: the GUI's (it sends them when it connects); alone, from the GUI's saved settings
        let saved = replyzer_app::settings::load().map(|s| s.di_pull).unwrap_or_default();
        for (d, v) in self.di_pull.iter_mut().zip(saved) {
            *d = v;
        }
        if !bridged {
            let (up, down) = Pull::masks(&self.di_pull);
            self.send(HostMsg::DiPull { up, down })?;
        }
        let name = self.link.as_ref().map(|l| l.name.clone()).unwrap_or_default();
        Ok(format!(
            "接続: {name}{}\nprotocol {:04X}（PC {:04X}）, firmware {:04X}, FPGA {:04X}, mode {}, board {}, 校正 {}\nDI のプル: {}",
            if bridged { "（GUI の画面に取得データと設定が表示されます）" } else { "（GUI を通していません。GUI からはこの間デバイスに接続できません。終わったら disconnect してください）" },
            i.protocol,
            PROTOCOL_VERSION,
            i.firmware,
            i.fpga,
            if i.mode & replyzer_protocol::msg::mode::FAST_DI != 0 { "高速DI（DIのみ50MHz）" } else { "全機能" },
            key,
            if cal.is_some() { "あり" } else { "なし（GUI の組立チェックと校正で作れます）" },
            self.pull_text()
        ) + &match &i.crash {
            Some(c) => format!("\n注意: デバイスは前回クラッシュして再起動しました: {}", replyzer_app::crashlog::device_crash_text(c)),
            None => String::new(),
        })
    }

    /// Closes the serial port (or ends the link through the GUI; the GUI keeps the device).
    fn disconnect(&mut self) -> ToolResult {
        let Some(l) = self.link.take() else { return Ok("接続していません".into()) };
        let bridged = l.is_bridged();
        drop(l);
        self.info = None;
        // the serial reader thread lets go of the port within its read timeout
        std::thread::sleep(Duration::from_millis(100));
        Ok(if bridged {
            "GUI 経由の接続を終えました（GUI はデバイスに接続したままです）".into()
        } else {
            "シリアルポートを閉じました。GUI などから接続できます".into()
        })
    }

    fn pull_text(&self) -> String {
        self.di_pull.iter().enumerate().map(|(i, p)| format!("DI{i}={}", p.name())).collect::<Vec<_>>().join(" ")
    }

    /// Internal pull resistors of the DI pins: `ch` (omitted = all) and `pull` (up / down / none).
    fn set_di_pull(&mut self, a: &Value) -> ToolResult {
        let pull = match a["pull"].as_str().ok_or("pull（up / down / none）が必要です")? {
            "up" => Pull::Up,
            "down" => Pull::Down,
            "none" => Pull::None,
            p => return Err(format!("pull は up / down / none です（{p}）")),
        };
        match a["ch"].as_u64() {
            Some(ch) if ch < DI_CHANNELS as u64 => self.di_pull[ch as usize] = pull,
            Some(ch) => return Err(format!("ch は 0〜7 です（{ch}）")),
            None => self.di_pull = [pull; DI_CHANNELS],
        }
        let (up, down) = Pull::masks(&self.di_pull);
        self.send(HostMsg::DiPull { up, down })?;
        Ok(format!("DI のプル: {}", self.pull_text()))
    }

    /// Shows settings in the GUI's panels (when connected through the GUI).
    fn show_in_gui(&mut self, s: UiSync) {
        if let Some(l) = self.link.as_mut() {
            let _ = l.send_ui(&s);
        }
    }

    fn status(&mut self) -> ToolResult {
        self.send(HostMsg::GetStatus)?;
        let mut st = None;
        self.pump(Duration::from_millis(300), &mut |m| {
            if let Incoming::Status(s) = m {
                st = Some(s);
            }
        })?;
        let s = st.ok_or("状態の応答がありません")?;
        let mut out = format!(
            "running={} DI={:08b} 取りこぼし DI {} / AD {} overflow {:#04x} armed {} late {}",
            s.running, s.di, s.dropped_di, s.dropped_analog, s.overflow, mask_text(s.armed), s.late
        );
        // AD from the last raw frame. One frame holds only the length of the window that just
        // ended; the one before is assumed equal (they differ by a clock or so → about ±3 mV).
        let f = parse_miso(s.miso[0], s.miso[1]);
        let mut acc = Accumulator::new();
        acc.push(&f);
        acc.push(&f);
        match acc.take(|n, d| n / d) {
            Some(raw) if s.an_frames >= 2 => {
                out += &format!("\nAD0 {:.3} V / AD1 {:.3} V（最新の 1 フレーム、約 40 µs の平均）", ad_volts(0, raw[0]), ad_volts(1, raw[1]))
            }
            _ => out += "\nAD: まだフレームがありません",
        }
        Ok(out)
    }

    fn capture(&mut self, a: &Value) -> ToolResult {
        // single shot: stop when trigger rule `rule` fires, keep pre_ms before / post_ms after it.
        // `seconds` is then the longest time to wait.
        let single = match &a["single"] {
            Value::Null => None,
            s => {
                let rule = s["rule"].as_u64().unwrap_or(0) as usize;
                if rule >= self.triggers.slots.len() {
                    return Err(format!("single.rule #{rule} のトリガがありません（先に set_trigger で設定してください）"));
                }
                Some((rule as u8, s["pre_ms"].as_f64().unwrap_or(10.0).max(0.0), s["post_ms"].as_f64().unwrap_or(40.0).max(0.0)))
            }
        };
        let secs = a["seconds"].as_f64().unwrap_or(if single.is_some() { 10.0 } else { 1.0 }).clamp(0.01, MAX_CAPTURE_S);
        let fast = self.info.is_some_and(|i| i.mode & replyzer_protocol::msg::mode::FAST_DI != 0);
        let rate = a["di_rate_hz"].as_u64().unwrap_or(BASE_TICK_HZ as u64) as u32;
        let div = TICK_DIVIDERS
            .iter()
            .copied()
            .find(|&d| BASE_TICK_HZ / d as u32 <= rate)
            .unwrap_or(1);
        let tick_hz = BASE_TICK_HZ / div as u32;
        let analog = a["analog"].as_bool().unwrap_or(true) && !fast;
        // the device's AD rate is fixed (ANALOG_HZ); its CaptureStarted confirms the period
        let an_period = if analog { ANALOG_DECIM * analog::frame_ticks(div) } else { 0 };
        let max_events = a["max_events"].as_u64().unwrap_or(100) as usize;
        let decoders: Vec<Config> = a["decoders"].as_array().map(|v| v.iter().filter_map(parse_decoder).collect()).unwrap_or_default();

        self.send(HostMsg::Stop)?;
        // Through the GUI, what the device sent for the GUI's own captures since our last call is
        // still queued (its CaptureStarted, data at another tick rate...): drop it. Our capture's
        // data is what follows our CaptureStarted.
        std::thread::sleep(Duration::from_millis(30));
        if let Some(l) = &self.link {
            l.try_iter().for_each(drop);
        }
        self.tick_hz = tick_hz;
        let armed = if self.triggers.slots.is_empty() { 0 } else { self.apply_triggers()? };
        self.send(HostMsg::Start(CaptureConfig { tick_div: div, analog }))?;
        let mut cap = Capture::new(tick_hz, an_period);
        let mut wave_ev: Vec<(u64, u8, bool)> = Vec::new();
        // single shot: fire tick of the rule, and "data complete past fire + post"
        let trig_at: Cell<Option<u64>> = Cell::new(None);
        let done = Cell::new(false);
        let mut started = false;
        // another program (the GUI) restarted or stopped the capture while we recorded
        let restarted = Cell::new(0u32);
        let foreign_stop = Cell::new(false);
        let stopping = Cell::new(false);
        let mut collect = |m: Incoming| match m {
            Incoming::Started { tick_hz, analog_period } => {
                if started {
                    // someone else started a new capture: what we had belongs to the old one
                    restarted.set(restarted.get() + 1);
                }
                started = true;
                cap = Capture::new(tick_hz, analog_period);
                wave_ev.clear();
                trig_at.set(None);
            }
            _ if !started => {}
            Incoming::Stopped { tick } if !stopping.get() => {
                cap.heartbeat(tick);
                foreign_stop.set(true);
                done.set(true);
            }
            Incoming::Di(v) => v.into_iter().for_each(|(t, l)| cap.push_di(t, l)),
            Incoming::Analog(v) => v.into_iter().for_each(|s| cap.push_analog(s)),
            Incoming::DoEvent { tick, levels } => cap.do_ev.push((tick, levels)),
            Incoming::DaEvent { tick, ch } => cap.da_ev.push((tick, ch)),
            Incoming::Wave { tick, ch, on } => wave_ev.push((tick, ch, on)),
            Incoming::Fired { rule, tick } => {
                cap.fired.push((tick, rule));
                if single.is_some_and(|s| s.0 == rule) && trig_at.get().is_none() {
                    trig_at.set(Some(tick));
                }
            }
            Incoming::Heartbeat { tick } | Incoming::Stopped { tick } => {
                cap.heartbeat(tick);
                if let (Some((_, _, post)), Some(t)) = (single, trig_at.get()) {
                    if tick >= t + (post * 1e-3 * cap.tick_hz as f64) as u64 {
                        done.set(true);
                    }
                }
            }
            _ => {}
        };
        // actions during the capture (e.g. send a message and watch the answer)
        let mut during: Vec<(f64, String, Value)> = a["during"]
            .as_array()
            .map(|v| {
                v.iter()
                    .filter_map(|x| {
                        let tool = x["tool"].as_str()?.to_string();
                        (tool != "capture" && tool != "connect").then(|| {
                            (x["at_ms"].as_f64().unwrap_or(10.0), tool, x.get("arguments").cloned().unwrap_or(json!({})))
                        })
                    })
                    .collect()
            })
            .unwrap_or_default();
        during.sort_by(|a, b| a.0.total_cmp(&b.0));
        let t0 = Instant::now();
        let mut log = Vec::new();
        for (at_ms, tool, args) in during {
            if done.get() {
                break;
            }
            let wait = Duration::from_secs_f64((at_ms / 1000.0).min(secs)).saturating_sub(t0.elapsed());
            self.pump(wait, &mut collect)?;
            let r = call(self, &tool, &args);
            log.push(format!("{at_ms:.0}ms {tool}: {}", r.unwrap_or_else(|e| format!("エラー: {e}"))));
        }
        // rest of the time, in slices so that a single shot can end early
        loop {
            let rest = Duration::from_secs_f64(secs).saturating_sub(t0.elapsed());
            if rest.is_zero() || done.get() {
                break;
            }
            self.pump(rest.min(Duration::from_millis(20)), &mut collect)?;
        }
        stopping.set(true);
        self.send(HostMsg::Stop)?;
        self.pump(Duration::from_millis(150), &mut collect)?;
        drop(collect);
        // waveform segments: the settings this session loaded on that channel
        cap.do_ev.sort_by_key(|e| e.0);
        cap.da_ev.sort_by_key(|e| e.0);
        cap.fired.sort_by_key(|e| e.0);
        for (tick, ch, on) in wave_ev {
            let sent = self.fg_sent[ch as usize & 1].clone();
            cap.wave_event(tick, ch, on, sent);
        }
        let hz = cap.tick_hz as f64;
        let mut head = String::new();
        if let Some((rule, pre_ms, post_ms)) = single {
            match trig_at.get() {
                Some(t) => {
                    cap.drop_before(t.saturating_sub((pre_ms * 1e-3 * hz) as u64));
                    cap.drop_after(t + (post_ms * 1e-3 * hz) as u64);
                    head = format!(
                        "単発取得: トリガ #{rule} が {:.6}s に発火。前 {pre_ms} ms / 後 {post_ms} ms を残しました（時刻は取得開始から）\n",
                        t as f64 / hz
                    );
                }
                None => head = format!("単発取得: {secs} 秒待ちましたが、トリガ #{rule} は発火しませんでした（全区間を返します）\n"),
            }
        }
        let tick_hz_dev = cap.tick_hz;
        let end_tick = cap.end_tick;
        let (di, an, fired) = (&cap.di, &cap.analog, &cap.fired);

        let mut out = head;
        if restarted.get() > 0 {
            out += &format!(
                "警告: 取得中に別のプログラム（GUI など）が取得を {} 回開始し直しました。結果は最後の開始からのデータだけです\n",
                restarted.get()
            );
        }
        if foreign_stop.get() {
            out += "警告: 取得中に別のプログラム（GUI など）が取得を停止しました。そこまでのデータです\n";
        }
        out += &format!(
            "取得 {:.3} 秒（DI {}、AD {}）、DI の変化 {} 件、AD {} 点\n",
            end_tick.saturating_sub(cap.begin_tick) as f64 / hz,
            fmt_freq(hz),
            if cap.analog_period == 0 { "無効".into() } else { format!("{:.0} S/s", hz / cap.analog_period as f64) },
            di.len().saturating_sub(1),
            an.len()
        );
        for l in &log {
            out += &format!("取得中の操作 {l}\n");
        }
        out += "DI:\n";
        for ch in 0..DI_CHANNELS {
            out += &format!("  DI{ch}: {}\n", describe_channel(&di, ch as u8, hz, end_tick));
        }
        if !an.is_empty() {
            for ch in 0..2 {
                let v: Vec<f64> = an.iter().map(|s| ad_volts(ch, s.1[ch])).collect();
                let mean = v.iter().sum::<f64>() / v.len() as f64;
                let mn = v.iter().cloned().fold(f64::MAX, f64::min);
                let mx = v.iter().cloned().fold(f64::MIN, f64::max);
                out += &format!("  AD{ch}: 最小 {mn:.3} V / 平均 {mean:.3} V / 最大 {mx:.3} V\n");
            }
        }
        let mut decoded = Vec::new();
        for (k, cfg) in decoders.iter().enumerate() {
            let mut d = cfg.build(tick_hz_dev);
            let mut ev = Vec::new();
            let mut prev = di.first().map_or(0, |r| r.1);
            for &(t, l) in di.iter() {
                d.feed(t, prev, l, &mut ev);
                prev = l;
            }
            d.advance(end_tick, &mut ev);
            decoded.push(ev);
            let ev = decoded.last().expect("just pushed");
            out += &format!("デコーダ #{k} {}: {} 件\n", cfg.kind_name(), ev.len());
            let lanes = cfg.lane_names();
            let text: String = ev.iter().filter_map(|e| e.value).map(|v| decode::ascii(v)).collect();
            if !text.is_empty() {
                out += &format!("  文字列: {text}\n");
            }
            for e in ev.iter().take(max_events) {
                out += &format!(
                    "  {:.7}s {} {}\n",
                    e.start as f64 / hz,
                    lanes.get(e.lane as usize).copied().unwrap_or(""),
                    e.text
                );
            }
            if ev.len() > max_events {
                out += &format!("  …ほか {} 件\n", ev.len() - max_events);
            }
        }
        if armed != 0 && fired.is_empty() {
            out += &format!("トリガ（armed {}）は発火しませんでした\n", mask_text(armed));
        }
        if !fired.is_empty() {
            out += &format!("トリガ発火 {} 回: ", fired.len());
            out += &fired.iter().take(20).map(|f| format!("#{}@{:.6}s", f.1, f.0 as f64 / hz)).collect::<Vec<_>>().join(", ");
            out += "\n";
        }
        // raw data: DI change records and AD samples
        if let Some(n) = a["edges"].as_u64().map(|n| n as usize).filter(|&n| n > 0) {
            out += &format!("DI の変化（時刻 s, DI7..DI0）先頭 {} 件:\n", n.min(di.len()));
            for &(t, l) in di.iter().take(n) {
                out += &format!("  {:.7} {l:08b}\n", t as f64 / hz);
            }
            if di.len() > n {
                out += &format!("  …ほか {} 件\n", di.len() - n);
            }
        }
        if let Some(n) = a["ad_points"].as_u64().map(|n| n as usize).filter(|&n| n > 0) {
            if !an.is_empty() {
                // evenly spaced over the whole capture (every sample when there are fewer)
                let step = an.len().div_ceil(n).max(1);
                out += &format!("AD（時刻 s, AD0 V, AD1 V）{} 点ごとに 1 点:\n", step);
                for s in an.iter().step_by(step) {
                    out += &format!("  {:.6} {:.4} {:.4}\n", s.0 as f64 / hz, ad_volts(0, s.1[0]), ad_volts(1, s.1[1]));
                }
            }
        }
        for p in save_paths(&a["save"]) {
            let r = self.save_capture(&p, &cap, &decoders, &decoded);
            out += &match r {
                Ok(what) => format!("保存: {} （{what}）\n", p.display()),
                Err(e) => format!("保存できません: {} : {e}\n", p.display()),
            };
        }
        Ok(out)
    }

    /// Writes the capture by extension: .rzcap (everything, opens in the GUI), .vcd (DI), .csv (decoded).
    fn save_capture(&self, path: &Path, cap: &Capture, decoders: &[Config], decoded: &[Vec<decode::Event>]) -> Result<String, String> {
        let ext = path.extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase();
        match ext.as_str() {
            "rzcap" => {
                // settings so that the GUI shows the same decoders and waveforms
                let mut s = replyzer_app::settings::load().unwrap_or_default();
                s.decoders = decoders.iter().map(|c| DecoderSetting { cfg: c.clone(), visible: true }).collect();
                for (ch, fg) in self.fg.iter().enumerate() {
                    if let Some(fg) = fg {
                        if s.fg.len() <= ch {
                            s.fg.resize(ch + 1, FgSettings::default());
                        }
                        s.fg[ch] = fg.clone();
                    }
                }
                replyzer_app::capture_io::save(path, cap, &s)?;
                Ok("DI・AD・DO・DA・トリガ発火。GUI で開けます".into())
            }
            "vcd" => {
                let names: Vec<String> = (0..DI_CHANNELS).map(|i| format!("DI{i}")).collect();
                replyzer_app::export::vcd(cap, &names, path).map_err(|e| e.to_string())?;
                Ok("DI".into())
            }
            "csv" => {
                if decoders.is_empty() {
                    return Err("CSV はデコード結果の書き出しです。decoders を指定してください".into());
                }
                // one file per decoder, like the GUI (several decoders: name_0.csv, name_1.csv, …)
                let mut files = Vec::new();
                for (k, (cfg, ev)) in decoders.iter().zip(decoded).enumerate() {
                    let p = if decoders.len() == 1 {
                        path.to_path_buf()
                    } else {
                        let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or("decoded");
                        path.with_file_name(format!("{stem}_{k}.csv"))
                    };
                    replyzer_app::export::csv(ev, cfg.lane_names(), cap.tick_hz, &p).map_err(|e| e.to_string())?;
                    files.push(p.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default());
                }
                Ok(format!("デコード結果: {}", files.join(", ")))
            }
            _ => Err("拡張子は .rzcap / .vcd / .csv です".into()),
        }
    }

    fn set_do(&mut self, a: &Value) -> ToolResult {
        let levels = a["levels"].as_u64().ok_or("levels（0〜255、bit n = DO n）が必要です")?;
        let levels = u8::try_from(levels).map_err(|_| "levels は 0〜255 です（bit n = DO n）")?;
        self.send(HostMsg::SetDo { levels })?;
        Ok(format!("DO = {levels:08b}"))
    }

    fn set_da(&mut self, a: &Value) -> ToolResult {
        let ch = a["ch"].as_u64().unwrap_or(0).min(1) as usize;
        let v = a["volts"].as_f64().ok_or("volts が必要です")?.clamp(0.0, 3.3);
        self.send(HostMsg::SetDa { ch: ch as u8, value: da_code(ch, v) })?;
        Ok(format!("DA{ch} = {v:.3} V"))
    }

    fn waveform(&mut self, a: &Value) -> ToolResult {
        let ch = a["ch"].as_u64().unwrap_or(0).min(1) as u8;
        if !a["on"].as_bool().unwrap_or(true) {
            self.send(HostMsg::Wave { ch, on: false })?;
            return Ok(format!("DA{ch} の波形を停止"));
        }
        let s = fg_settings(a, FgSettings::default())?;
        self.fg[ch as usize] = Some(s.clone());
        let (msgs, sent) = s.messages(ch);
        self.fg_sent[ch as usize] = Some(sent);
        for m in msgs {
            self.send(m)?;
        }
        self.send(HostMsg::Wave { ch, on: true })?;
        self.show_in_gui(UiSync { fg: vec![(ch, s.clone())], ..Default::default() });
        Ok(format!("DA{ch}: {:?} {:.3} Hz, {:.3} ± {:.3} V", s.shape, s.actual_freq(), s.offset_v, s.amp_v))
    }

    fn send_message(&mut self, a: &Value) -> ToolResult {
        let s = parse_tx(a)?;
        let tick_hz = self.tick_hz;
        let n = self.upload_seq(MCP_SEQ_SLOT, &s, tick_hz, s.open_drain() | self.trig_open_drain)?;
        self.send(HostMsg::PlaySeq { slot: MCP_SEQ_SLOT })?;
        self.show_in_gui(UiSync { tx: vec![(MCP_SEQ_SLOT, s.clone())], ..Default::default() });
        Ok(format!("{} を送信: {} バイト、{:.1} µs（DO {:08b}）", s.kind.name(), s.bytes()?.len(), n * 1e6, s.pins()))
    }

    /// Encodes a message into sequence `slot`. Returns its length in seconds.
    fn upload_seq(&mut self, slot: u8, s: &TxSlot, tick_hz: u32, open_drain: u8) -> Result<f64, String> {
        let ev = s.encode(tick_hz)?;
        self.send(HostMsg::DoConfig { open_drain })?;
        self.send(HostMsg::SetSeq { slot, len: ev.len() as u16 })?;
        for (k, chunk) in ev.chunks(SEQ_CHUNK).enumerate() {
            let mut buf = [SeqEv::default(); SEQ_CHUNK];
            buf[..chunk.len()].copy_from_slice(chunk);
            self.send(HostMsg::SeqData { slot, index: (k * SEQ_CHUNK) as u16, n: chunk.len() as u8, ev: buf })?;
        }
        Ok(ev.last().map_or(0, |e| e.offset) as f64 / tick_hz as f64)
    }

    /// Replaces all trigger rules and arms them (an empty list disarms everything).
    fn set_trigger(&mut self, a: &Value) -> ToolResult {
        let list = match &a["rules"] {
            Value::Null => &Vec::new(),
            Value::Array(v) => v,
            _ => return Err("rules は配列です".into()),
        };
        if list.len() > MAX_RULES {
            return Err(format!("ルールは {MAX_RULES} 個までです"));
        }
        let mut trig = Triggers::default();
        for (i, r) in list.iter().enumerate() {
            let slot = parse_rule(r, i, &mut trig, &self.fg).map_err(|e| format!("rules[{i}]: {e}"))?;
            trig.slots.push(slot);
        }
        // check the conversion before touching the device
        for (i, s) in trig.slots.iter().enumerate() {
            s.to_rule(self.tick_hz).map_err(|e| format!("rules[{i}]: {e}"))?;
        }
        // the messages share the device's pool with send_message (which may use MAX_SEQ_EVENTS)
        let mut edges = 0;
        for m in &trig.msgs {
            edges += m.encode(self.tick_hz)?.len();
        }
        let room = SEQ_POOL_EVENTS - MAX_SEQ_EVENTS;
        if edges > room {
            return Err(format!("message の変化が合計 {edges} 個で、上限 {room} 個を超えます（電文を短くするか減らしてください）"));
        }
        self.triggers = trig;
        let mask = self.apply_triggers()?;
        // the GUI's trigger panel shows the same rules, their messages and waveforms
        let t = &self.triggers;
        let sync = UiSync {
            triggers: Some(t.slots.clone()),
            tx: t.msgs.iter().enumerate().map(|(k, m)| (k as u8, m.clone())).collect(),
            fg: t.waves.clone(),
        };
        self.show_in_gui(sync);
        if mask == 0 {
            return Ok("トリガをすべて解除しました".into());
        }
        let mut out = format!("トリガを設定: armed {}（計測中に評価されます。capture の結果に発火時刻が出ます）\n", mask_text(mask));
        for (i, s) in self.triggers.slots.iter().enumerate() {
            out += &format!("  #{i}: {}\n", s.name);
        }
        Ok(out)
    }

    /// Sends the stored triggers for the current tick rate (waveforms, messages, rules, arm).
    fn apply_triggers(&mut self) -> Result<RuleMask, String> {
        let hz = self.tick_hz;
        let waves: Vec<(u8, FgSettings)> = self.triggers.waves.clone();
        for (ch, fg) in waves {
            let (msgs, sent) = fg.messages(ch);
            self.fg_sent[ch as usize & 1] = Some(sent);
            for m in msgs {
                self.send(m)?;
            }
        }
        let od = self.triggers.msgs.iter().fold(0u8, |m, s| m | s.open_drain());
        self.trig_open_drain = od;
        let msgs = self.triggers.msgs.clone();
        if msgs.is_empty() {
            self.send(HostMsg::DoConfig { open_drain: od })?;
        }
        // the slots no rule uses are deleted: all sequences share the device's pool
        for k in msgs.len()..MCP_SEQ_SLOT as usize {
            self.send(HostMsg::SetSeq { slot: k as u8, len: 0 })?;
        }
        for (k, s) in msgs.iter().enumerate() {
            self.upload_seq(k as u8, s, hz, od)?;
        }
        let mut mask: RuleMask = 0;
        for i in 0..MAX_RULES {
            let rule = match self.triggers.slots.get(i) {
                Some(s) => Some(s.to_rule(hz)?),
                None => None,
            };
            if rule.is_some() {
                mask |= 1 << i;
            }
            self.send(HostMsg::SetRule { idx: i as u8, rule })?;
        }
        self.send(HostMsg::Arm { mask })?;
        Ok(mask)
    }
}

/// `save`: one path or a list of paths.
fn save_paths(v: &Value) -> Vec<PathBuf> {
    match v {
        Value::String(s) => vec![PathBuf::from(s)],
        Value::Array(a) => a.iter().filter_map(|x| x.as_str()).map(PathBuf::from).collect(),
        _ => Vec::new(),
    }
}

/// Trigger settings kept by the session (re-sent when the capture changes the tick rate).
#[derive(Default)]
struct Triggers {
    slots: Vec<TrigSlot>,
    /// Messages of "message" actions; index = sequence slot (0..MCP_SEQ_SLOT).
    msgs: Vec<TxSlot>,
    /// Waveform settings loaded for "wave" actions.
    waves: Vec<(u8, FgSettings)>,
}

/// Per-bit settings from a mask and a value (bits outside the mask = don't care).
fn tri_bits<const N: usize>(mask: u64, value: u64) -> [Tri; N] {
    core::array::from_fn(|i| match (mask >> i & 1, value >> i & 1) {
        (0, _) => Tri::X,
        (_, 0) => Tri::L,
        _ => Tri::H,
    })
}

/// One rule of `set_trigger` → the GUI's trigger settings (µs / volts), converted later by `to_rule`.
fn parse_rule(r: &Value, i: usize, trig: &mut Triggers, fg: &[Option<FgSettings>; 2]) -> Result<TrigSlot, String> {
    let mut s = TrigSlot::new(i);
    s.enabled = true;
    s.steps.clear();
    let u8v = |k: &str, d: u8| r[k].as_u64().map_or(d, |v| v as u8);
    let f = |k: &str, d: f64| r[k].as_f64().unwrap_or(d);
    let ev = r["event"].as_str().ok_or("event が必要です")?;
    s.kind = match ev {
        "di_edge" => EvKind::DiEdge,
        "di_pattern" => EvKind::DiPattern,
        "di_pulse" => EvKind::DiPulse,
        "ad_cross" => EvKind::AdCross,
        "ad_window" => EvKind::AdWindow,
        "uart" => EvKind::UartRx,
        "spi" => EvKind::SpiRx,
        "i2c" => EvKind::I2cRx,
        e => return Err(format!("不明な event: {e}")),
    };
    s.di_ch = u8v("ch", 0);
    s.ad_ch = u8v("ch", 0);
    s.edge = match r["edge"].as_str().unwrap_or("rising") {
        "falling" => EdgeSel::Falling,
        "both" => EdgeSel::Both,
        _ => EdgeSel::Rising,
    };
    s.pattern = tri_bits(r["mask"].as_u64().unwrap_or(0), r["value"].as_u64().unwrap_or(0));
    s.pulse_high = r["high"].as_bool().unwrap_or(true);
    s.pulse_min_us = f("min_us", 0.0);
    s.pulse_max_us = f("max_us", 1e9);
    s.ad_rising = r["rising"].as_bool().unwrap_or(true);
    s.ad_level_v = f("level_v", 1.65);
    s.ad_hyst_v = f("hyst_v", 0.05);
    s.win_enter = r["enter"].as_bool().unwrap_or(true);
    s.win_lo_v = f("lo_v", 1.0);
    s.win_hi_v = f("hi_v", 2.3);
    if matches!(s.kind, EvKind::UartRx | EvKind::SpiRx | EvKind::I2cRx) {
        let m = &mut s.msg;
        m.pattern = r["data"].as_str().ok_or("data（待つ電文）が必要です")?.to_string();
        m.hex = r["hex"].as_bool().unwrap_or(false);
        m.uart_ch = u8v("ch", 0);
        m.baud = r["baud"].as_u64().unwrap_or(115_200) as u32;
        m.uart_parity = r["parity"].as_bool().unwrap_or(false);
        m.uart_invert = r["invert"].as_bool().unwrap_or(false);
        m.spi_cs = match &r["cs"] {
            Value::Null => Some(1),
            v => v.as_i64().filter(|&c| c >= 0).map(|c| c as u8),
        };
        m.spi_sck = u8v("sck", 2);
        m.spi_mosi = u8v("mosi", 3);
        let mode = u8v("mode", 0);
        m.cpol = mode & 2 != 0;
        m.cpha = mode & 1 != 0;
        m.msb_first = r["msb_first"].as_bool().unwrap_or(true);
        m.i2c_scl = u8v("scl", 4);
        m.i2c_sda = u8v("sda", 5);
    }
    s.qual = tri_bits(r["qual_mask"].as_u64().unwrap_or(0), r["qual_value"].as_u64().unwrap_or(0));
    s.once = r["once"].as_bool().unwrap_or(false);
    s.holdoff_us = f("holdoff_us", 0.0);
    let actions = r["actions"].as_array().ok_or("actions（発火したときの出力）が必要です")?;
    if actions.is_empty() || actions.len() > MAX_STEPS {
        return Err(format!("actions は 1〜{MAX_STEPS} 個です"));
    }
    for a in actions {
        let kind = match a["type"].as_str().ok_or("actions の type が必要です")? {
            "do" => {
                let mask = a["mask"].as_u64().unwrap_or(0xFF);
                let levels = a["levels"].as_u64().ok_or("do には levels が必要です")?;
                StepKind::Do(tri_bits(mask, levels))
            }
            "da" => {
                let ch = a["ch"].as_u64().unwrap_or(0).min(1) as u8;
                StepKind::Da { ch, volts: a["volts"].as_f64().ok_or("da には volts が必要です")?.clamp(0.0, 3.3) }
            }
            "wave" => {
                let ch = a["ch"].as_u64().unwrap_or(0).min(1) as u8;
                let on = a["on"].as_bool().unwrap_or(true);
                if on {
                    // waveform: given here, else the last `waveform` call on this channel, else defaults
                    let base = fg[ch as usize].clone().unwrap_or_default();
                    let w = fg_settings(a, base)?;
                    match trig.waves.iter_mut().find(|w| w.0 == ch) {
                        Some(old) if old.1 != w => return Err(format!("DA{ch} の波形の設定が actions の間で違います")),
                        Some(_) => {}
                        None => trig.waves.push((ch, w)),
                    }
                }
                StepKind::Wave { ch, on }
            }
            "message" => {
                if trig.msgs.len() >= MCP_SEQ_SLOT as usize {
                    return Err(format!("message は全ルールで {MCP_SEQ_SLOT} 個までです"));
                }
                trig.msgs.push(parse_tx(a)?);
                StepKind::Seq { slot: trig.msgs.len() as u8 - 1 }
            }
            t => return Err(format!("不明な action type: {t}")),
        };
        s.steps.push(UiStep { delay_us: a["delay_us"].as_f64().unwrap_or(MIN_ACTION_DELAY_US as f64), kind });
    }
    s.name = describe_rule(r, actions.len());
    Ok(s)
}

fn describe_rule(r: &Value, n_actions: usize) -> String {
    let mut ev = r.clone();
    if let Some(o) = ev.as_object_mut() {
        o.remove("actions");
    }
    format!("{ev} → 出力 {n_actions} 個")
}

/// Waveform settings from tool arguments, starting from `base`.
/// `points` (volts over one period) selects the arbitrary shape; its range sets amplitude and offset.
fn fg_settings(a: &Value, base: FgSettings) -> Result<FgSettings, String> {
    let shape = match a["shape"].as_str() {
        Some("square") => Shape::Square,
        Some("triangle") => Shape::Triangle,
        Some("saw") => Shape::Saw,
        Some("sine") => Shape::Sine,
        Some("arbitrary") => Shape::Arbitrary,
        Some(s) => return Err(format!("不明な shape: {s}")),
        None if a["points"].is_array() => Shape::Arbitrary,
        None => base.shape,
    };
    let mut s = FgSettings {
        shape,
        freq_hz: a["freq_hz"].as_f64().unwrap_or(base.freq_hz),
        amp_v: a["amp_v"].as_f64().unwrap_or(base.amp_v),
        offset_v: a["offset_v"].as_f64().unwrap_or(base.offset_v),
        duty_pct: a["duty_pct"].as_f64().unwrap_or(base.duty_pct),
        phase_deg: a["phase_deg"].as_f64().unwrap_or(base.phase_deg),
        cycles: a["cycles"].as_u64().map_or(base.cycles, |v| v as u32),
        points: base.points,
    };
    if let Some(p) = a["points"].as_array() {
        let v: Vec<f64> = p.iter().map(|x| x.as_f64().ok_or("points は数（V）の配列です")).collect::<Result<_, _>>()?;
        if v.len() < 2 {
            return Err("points は 2 点以上です".into());
        }
        let (lo, hi) = v.iter().fold((f64::MAX, f64::MIN), |(a, b), &x| (a.min(x), b.max(x)));
        s.offset_v = (lo + hi) / 2.0;
        s.amp_v = (hi - lo) / 2.0;
        let half = s.amp_v.max(1e-12);
        s.points = v.iter().map(|x| (x - s.offset_v) / half).collect();
    }
    Ok(s)
}

/// Message settings (`send_message` arguments and "message" trigger actions).
fn parse_tx(a: &Value) -> Result<TxSlot, String> {
    let mut s = TxSlot::new(0);
        s.kind = match a["kind"].as_str().unwrap_or("uart") {
            "spi" => TxKind::Spi,
            "i2c" => TxKind::I2c,
            _ => TxKind::Uart,
        };
        s.data = a["data"].as_str().ok_or("data（送る電文）が必要です")?.to_string();
        s.hex = a["hex"].as_bool().unwrap_or(false);
        let pin = |k: &str, d: u8| a[k].as_u64().map_or(d, |v| v as u8);
        s.uart_pin = pin("tx", 0);
        s.baud = a["baud"].as_u64().unwrap_or(115_200) as u32;
        s.parity = match a["parity"].as_str() {
            Some("even") => ParitySel::Even,
            Some("odd") => ParitySel::Odd,
            _ => ParitySel::None,
        };
        s.data_bits = a["data_bits"].as_u64().unwrap_or(8) as u8;
        s.stop_bits = a["stop_bits"].as_u64().unwrap_or(1) as u8;
        s.uart_invert = a["invert"].as_bool().unwrap_or(false);
        s.msb_first = a["msb_first"].as_bool().unwrap_or(true);
        // cs: omitted = DO1, negative = no CS
        s.spi_cs = match &a["cs"] {
            Value::Null => Some(1),
            v => v.as_i64().filter(|&c| c >= 0).map(|c| c as u8),
        };
        s.spi_sck = pin("sck", 2);
        s.spi_mosi = pin("mosi", 3);
        s.spi_hz = a["clock_hz"].as_u64().unwrap_or(if s.kind == TxKind::I2c { 100_000 } else { 1_000_000 }) as u32;
        s.i2c_hz = s.spi_hz;
        let mode = a["mode"].as_u64().unwrap_or(0) as u8;
        s.cpol = mode & 2 != 0;
        s.cpha = mode & 1 != 0;
        s.i2c_scl = pin("scl", 4);
        s.i2c_sda = pin("sda", 5);
        s.i2c_addr = a["address"].as_u64().unwrap_or(0x50) as u8;
        s.i2c_read = a["read"].as_u64().unwrap_or(0) as u16;
        s.bytes()?;
        Ok(s)
}

/// Edge statistics of one DI channel.
fn describe_channel(di: &[(u64, u8)], ch: u8, hz: f64, end: u64) -> String {
    let bit = 1u8 << ch;
    let mut edges: Vec<(u64, bool)> = Vec::new();
    let mut prev = di.first().map(|r| r.1 & bit != 0);
    for &(t, l) in di.iter().skip(1) {
        let v = l & bit != 0;
        if Some(v) != prev {
            edges.push((t, v));
            prev = Some(v);
        }
    }
    let last = prev.unwrap_or(false);
    if edges.is_empty() {
        return format!("変化なし（{}）", if last { "High" } else { "Low" });
    }
    let rises: Vec<u64> = edges.iter().filter(|e| e.1).map(|e| e.0).collect();
    let mut s = format!("変化 {} 回", edges.len());
    if rises.len() >= 3 {
        let periods: Vec<f64> = rises.windows(2).map(|w| (w[1] - w[0]) as f64).collect();
        let avg = periods.iter().sum::<f64>() / periods.len() as f64;
        let mn = periods.iter().cloned().fold(f64::MAX, f64::min);
        let mx = periods.iter().cloned().fold(f64::MIN, f64::max);
        // high time: rising edge → next falling edge
        let highs: Vec<f64> = edges
            .windows(2)
            .filter(|w| w[0].1 && !w[1].1)
            .map(|w| (w[1].0 - w[0].0) as f64)
            .collect();
        let duty = if highs.is_empty() { 0.0 } else { highs.iter().sum::<f64>() / highs.len() as f64 / avg * 100.0 };
        let steady = (mx - mn) / avg < 0.05;
        s += &format!(
            "、周期 {}（{}）{}、デューティ {duty:.1}%",
            replyzer_app::capture::fmt_time(avg / hz),
            fmt_freq(hz / avg),
            if steady { "" } else { "（一定でない）" }
        );
    }
    s += &format!("、最初 {:.6}s / 最後 {:.6}s / 終了時 {}", edges[0].0 as f64 / hz, edges.last().unwrap().0 as f64 / hz, if last { "High" } else { "Low" });
    let _ = end;
    s
}

fn parse_decoder(v: &Value) -> Option<Config> {
    let ch = |k: &str| v[k].as_u64().map(|x| x as u8);
    Some(match v["type"].as_str()? {
        "uart" => Config::Uart(UartConfig {
            ch: ch("ch")?,
            baud: v["baud"].as_u64().unwrap_or(115_200) as u32,
            data_bits: v["data_bits"].as_u64().unwrap_or(8) as u8,
            parity: match v["parity"].as_str() {
                Some("even") => Parity::Even,
                Some("odd") => Parity::Odd,
                _ => Parity::None,
            },
            stop_bits: v["stop_bits"].as_u64().unwrap_or(1) as u8,
            invert: v["invert"].as_bool().unwrap_or(false),
        }),
        "spi" => {
            let mode = v["mode"].as_u64().unwrap_or(0) as u8;
            Config::Spi(SpiConfig {
                cs: ch("cs"),
                sck: ch("sck")?,
                mosi: ch("mosi"),
                miso: ch("miso"),
                cpol: mode & 2 != 0,
                cpha: mode & 1 != 0,
                msb_first: v["msb_first"].as_bool().unwrap_or(true),
                bits: v["bits"].as_u64().unwrap_or(8) as u8,
            })
        }
        "i2c" => Config::I2c(I2cConfig { scl: ch("scl")?, sda: ch("sda")? }),
        _ => return None,
    })
}

fn tools() -> Value {
    let pin = json!({ "type": "integer", "minimum": 0, "maximum": 7 });
    json!([
        {
            "name": "list_ports",
            "description": "List serial ports. The analyzer (Shrike Lite) is marked (USB VID:PID 1209:0001).",
            "inputSchema": { "type": "object", "properties": {} }
        },
        {
            "name": "connect",
            "description": "Connect to the analyzer (Shrike Lite) or to the built-in demo device (DO0-7 looped back to DI0-7). While the Replyzer GUI runs, always through the GUI (it connects to the device itself if needed; its view then shows the captures, trigger rules and outputs). Without the GUI: the given port, or auto-detected. Returns firmware/FPGA versions, the mode and the DI pulls.",
            "inputSchema": { "type": "object", "properties": {
                "port": { "type": "string", "description": "e.g. COM4, used only when the GUI is not running; omit to auto-detect" },
                "demo": { "type": "boolean" } } }
        },
        {
            "name": "disconnect",
            "description": "Release the device: close the serial port so that the GUI or another program can connect. Through the GUI, only this link ends (the GUI stays connected).",
            "inputSchema": { "type": "object", "properties": {} }
        },
        {
            "name": "set_di_pull",
            "description": "Internal pull resistor (about 50 kOhm) of a digital input. up: a switch or open-drain output to GND can be read; down (default at power-up): an open input reads 0; none. Applies at once, also while capturing.",
            "inputSchema": { "type": "object", "properties": {
                "ch": { "type": "integer", "minimum": 0, "maximum": 7, "description": "DI channel; omit for all" },
                "pull": { "type": "string", "enum": ["up", "down", "none"] } }, "required": ["pull"] }
        },
        {
            "name": "device_status",
            "description": "Current DI levels, AD0/AD1 voltages (latest frame, ±a few mV), overflow/drop counters, armed triggers. Usable inside capture's `during`.",
            "inputSchema": { "type": "object", "properties": {} }
        },
        {
            "name": "capture",
            "description": "Capture 8 digital inputs (DI0-7, 3.3 V) and 2 analog inputs (AD0-1, 0-3.3 V) for some seconds. Returns per-channel edge counts, period/frequency/duty, analog min/mean/max, and decoded UART/SPI/I2C messages.",
            "inputSchema": { "type": "object", "properties": {
                "seconds": { "type": "number", "description": "0.01 - 300, default 1 (with single: longest wait, default 10). For a long record use one long capture: separate calls leave gaps between them" },
                "single": { "type": "object", "description": "single shot: stop when trigger rule `rule` (set with set_trigger) fires, keep pre_ms before and post_ms after it",
                    "properties": { "rule": { "type": "integer", "minimum": 0, "maximum": MAX_RULES - 1 }, "pre_ms": { "type": "number", "description": "default 10" }, "post_ms": { "type": "number", "description": "default 40" } } },
                "di_rate_hz": { "type": "integer", "description": "DI time resolution: 10000000 (default), 5000000, 2000000, 1000000, 500000, 200000, 100000" },
                "analog": { "type": "boolean", "description": "record AD0/AD1 (10 kS/s, fixed); default true" },
                "max_events": { "type": "integer", "description": "decoded items listed per decoder (default 100)" },
                "edges": { "type": "integer", "description": "also list the first N DI change records (time, DI7..DI0)" },
                "ad_points": { "type": "integer", "description": "also list about N AD samples evenly spaced over the capture (time, AD0 V, AD1 V)" },
                "save": { "description": "file path(s) to write: .rzcap (everything, opens in the Replyzer GUI), .vcd (DI), .csv (decoded messages, one file per decoder)",
                    "anyOf": [{ "type": "string" }, { "type": "array", "items": { "type": "string" } }] },
                "during": { "type": "array", "description": "tools to run while capturing, e.g. [{\"at_ms\": 50, \"tool\": \"send_message\", \"arguments\": {...}}] to send a request and observe the reply",
                    "items": { "type": "object", "properties": { "at_ms": { "type": "number" }, "tool": { "type": "string" }, "arguments": { "type": "object" } }, "required": ["tool"] } },
                "decoders": { "type": "array", "items": { "type": "object", "properties": {
                    "type": { "type": "string", "enum": ["uart", "spi", "i2c"] },
                    "ch": pin, "baud": { "type": "integer" }, "parity": { "type": "string", "enum": ["none", "even", "odd"] },
                    "data_bits": { "type": "integer" }, "stop_bits": { "type": "integer" }, "invert": { "type": "boolean" },
                    "cs": pin, "sck": pin, "mosi": pin, "miso": pin, "mode": { "type": "integer", "minimum": 0, "maximum": 3 },
                    "msb_first": { "type": "boolean" }, "bits": { "type": "integer" },
                    "scl": pin, "sda": pin }, "required": ["type"] } } } }
        },
        {
            "name": "set_do",
            "description": "Set the 8 digital outputs DO0-7 (3.3 V push-pull). levels: bit n = DO n.",
            "inputSchema": { "type": "object", "properties": { "levels": { "type": "integer", "minimum": 0, "maximum": 255 } }, "required": ["levels"] }
        },
        {
            "name": "set_da",
            "description": "Hold analog output DA0 or DA1 at a voltage (0-3.3 V, bandwidth about 1.6 kHz).",
            "inputSchema": { "type": "object", "properties": { "ch": { "type": "integer", "minimum": 0, "maximum": 1 }, "volts": { "type": "number" } }, "required": ["volts"] }
        },
        {
            "name": "waveform",
            "description": "Function generator on DA0/DA1 (10 kS/s, keep below ~1.6 kHz). on=false stops it.",
            "inputSchema": { "type": "object", "properties": {
                "ch": { "type": "integer", "minimum": 0, "maximum": 1 }, "on": { "type": "boolean" },
                "shape": { "type": "string", "enum": ["sine", "square", "triangle", "saw", "arbitrary"] },
                "freq_hz": { "type": "number" }, "amp_v": { "type": "number" }, "offset_v": { "type": "number" },
                "duty_pct": { "type": "number" }, "phase_deg": { "type": "number", "description": "start phase 0-360" },
                "points": { "type": "array", "items": { "type": "number" }, "description": "arbitrary shape: voltages over one period (linearly interpolated); sets amp_v/offset_v from their range" },
                "cycles": { "type": "integer", "description": "0 = continuous" } } }
        },
        {
            "name": "send_message",
            "description": "Transmit a UART / SPI master / I2C master message on the digital outputs with exact timing. I2C pins are open-drain (pull-ups needed).",
            "inputSchema": { "type": "object", "properties": {
                "kind": { "type": "string", "enum": ["uart", "spi", "i2c"] },
                "data": { "type": "string", "description": "text with escapes (\\r \\n \\xNN) or hex bytes if hex=true" },
                "hex": { "type": "boolean" },
                "tx": pin, "baud": { "type": "integer" }, "parity": { "type": "string", "enum": ["none", "even", "odd"] },
                "data_bits": { "type": "integer", "minimum": 5, "maximum": 9 }, "stop_bits": { "type": "integer", "minimum": 1, "maximum": 2 },
                "invert": { "type": "boolean", "description": "UART: idle low" },
                "cs": { "type": "integer", "minimum": -1, "maximum": 7, "description": "SPI CS pin, -1 = no CS (default DO1)" },
                "sck": pin, "mosi": pin, "mode": { "type": "integer", "minimum": 0, "maximum": 3 },
                "msb_first": { "type": "boolean", "description": "SPI bit order (default true)" },
                "clock_hz": { "type": "integer" },
                "scl": pin, "sda": pin, "address": { "type": "integer", "description": "7-bit I2C address" },
                "read": { "type": "integer", "description": "I2C bytes to read after the write (repeated START)" } },
                "required": ["kind", "data"] }
        },
        {
            "name": "set_trigger",
            "description": "Store trigger rules in the analyzer (replaces all; rules: [] disarms). The device itself watches DI/AD while a capture runs and, when a rule's event happens, outputs its actions at trigger time + delay_us with tick accuracy (keep delay_us >= 300). Rules are re-armed at every capture start; capture reports when they fired. Events: di_edge (ch, edge), di_pattern (mask, value), di_pulse (ch, high, min_us, max_us; fires at the pulse end), ad_cross (ch, rising, level_v, hyst_v), ad_window (ch, enter, lo_v, hi_v), uart (ch, baud, parity, invert, data, hex), spi (cs (-1 = none), sck, mosi, mode, msb_first, data, hex), i2c (scl, sda, data incl. the address byte e.g. \"\\xA0\\x00\"). AD events are checked on the AD samples (10 kS/s, every 100 us).",
            "inputSchema": { "type": "object", "properties": {
                "rules": { "type": "array", "maxItems": MAX_RULES, "items": { "type": "object", "properties": {
                    "event": { "type": "string", "enum": ["di_edge", "di_pattern", "di_pulse", "ad_cross", "ad_window", "uart", "spi", "i2c"] },
                    "ch": pin, "edge": { "type": "string", "enum": ["rising", "falling", "both"] },
                    "mask": { "type": "integer", "description": "di_pattern: DI bits to compare" }, "value": { "type": "integer" },
                    "high": { "type": "boolean" }, "min_us": { "type": "number" }, "max_us": { "type": "number" },
                    "rising": { "type": "boolean" }, "level_v": { "type": "number" }, "hyst_v": { "type": "number" },
                    "enter": { "type": "boolean" }, "lo_v": { "type": "number" }, "hi_v": { "type": "number" },
                    "data": { "type": "string", "description": "bytes to wait for: text with escapes or hex if hex=true (1-16 bytes)" },
                    "hex": { "type": "boolean" }, "baud": { "type": "integer" }, "parity": { "type": "boolean" }, "invert": { "type": "boolean" },
                    "cs": { "type": "integer" }, "sck": pin, "mosi": pin, "mode": { "type": "integer", "minimum": 0, "maximum": 3 },
                    "msb_first": { "type": "boolean" }, "scl": pin, "sda": pin,
                    "qual_mask": { "type": "integer", "description": "AND condition: DI bits that must equal qual_value at the event" },
                    "qual_value": { "type": "integer" },
                    "once": { "type": "boolean", "description": "fire only once per capture" },
                    "holdoff_us": { "type": "number", "description": "minimum time between fires" },
                    "actions": { "type": "array", "minItems": 1, "maxItems": MAX_STEPS, "items": { "type": "object", "properties": {
                        "type": { "type": "string", "enum": ["do", "da", "wave", "message"] },
                        "delay_us": { "type": "number", "description": "time after the trigger (default 300)" },
                        "mask": { "type": "integer", "description": "do: DO bits to change (default all)" },
                        "levels": { "type": "integer", "description": "do: bit n = DO n" },
                        "ch": { "type": "integer", "minimum": 0, "maximum": 1 }, "volts": { "type": "number" },
                        "on": { "type": "boolean", "description": "wave: start (true) / stop" },
                        "shape": { "type": "string", "enum": ["sine", "square", "triangle", "saw", "arbitrary"] },
                        "freq_hz": { "type": "number" }, "amp_v": { "type": "number" }, "offset_v": { "type": "number" },
                        "duty_pct": { "type": "number" }, "phase_deg": { "type": "number" }, "cycles": { "type": "integer" },
                        "points": { "type": "array", "items": { "type": "number" } },
                        "kind": { "type": "string", "enum": ["uart", "spi", "i2c"], "description": "message: same arguments as send_message (max 15 messages in all rules, 3072 DO changes in all)" },
                        "tx": pin, "clock_hz": { "type": "integer" }, "address": { "type": "integer" }, "read": { "type": "integer" } },
                        "required": ["type"] } } },
                    "required": ["event", "actions"] } } } }
        }
    ])
}

fn call(sess: &mut Session, name: &str, a: &Value) -> ToolResult {
    match name {
        "list_ports" => Ok(list_ports()
            .iter()
            .map(|p| format!("{}{}", p.label, if p.is_shrike { "  ← Shrike" } else { "" }))
            .collect::<Vec<_>>()
            .join("\n")),
        "connect" => sess.connect(a),
        "disconnect" => sess.disconnect(),
        "set_di_pull" => sess.set_di_pull(a),
        "device_status" => sess.status(),
        "capture" => sess.capture(a),
        "set_do" => sess.set_do(a),
        "set_da" => sess.set_da(a),
        "waveform" => sess.waveform(a),
        "send_message" => sess.send_message(a),
        "set_trigger" => sess.set_trigger(a),
        other => Err(format!("不明なツール: {other}")),
    }
}

fn main() {
    replyzer_app::crashlog::install("replyzer-mcp");
    let mut sess = Session {
        link: None,
        info: None,
        demo_default: std::env::args().any(|a| a == "--demo"),
        tick_hz: BASE_TICK_HZ,
        triggers: Triggers::default(),
        trig_open_drain: 0,
        fg: [None, None],
        di_pull: [Pull::Down; DI_CHANNELS],
        fg_sent: [None, None],
    };
    let stdin = std::io::stdin();
    let mut stdout = std::io::stdout();
    for line in stdin.lock().lines() {
        let Ok(line) = line else { break };
        if line.trim().is_empty() {
            continue;
        }
        let Ok(req) = serde_json::from_str::<Value>(&line) else {
            let e = json!({ "jsonrpc": "2.0", "id": null, "error": { "code": -32700, "message": "parse error" } });
            let _ = writeln!(stdout, "{e}");
            let _ = stdout.flush();
            continue;
        };
        let id = req.get("id").cloned();
        let method = req["method"].as_str().unwrap_or("");
        let result: Result<Value, (i64, String)> = match method {
            "initialize" => Ok(json!({
                "protocolVersion": req["params"]["protocolVersion"].as_str().unwrap_or(MCP_VERSION),
                "capabilities": { "tools": {} },
                "serverInfo": { "name": "replyzer", "version": env!("CARGO_PKG_VERSION") },
                "instructions": "Replyzer (Shrike Lite analyzer hardware): 8 DI (3.3 V, up to 10 MHz), 8 DO, 2 AD / 2 DA (0-3.3 V, 10 kS/s). Use capture to observe signals and decode UART/SPI/I2C; set_do / set_da / waveform / send_message to stimulate."
            })),
            "ping" => Ok(json!({})),
            "tools/list" => Ok(json!({ "tools": tools() })),
            "tools/call" => {
                let name = req["params"]["name"].as_str().unwrap_or("");
                let args = req["params"].get("arguments").cloned().unwrap_or(json!({}));
                Ok(match call(&mut sess, name, &args) {
                    Ok(text) => json!({ "content": [{ "type": "text", "text": text }] }),
                    Err(e) => json!({ "content": [{ "type": "text", "text": e }], "isError": true }),
                })
            }
            m if m.starts_with("notifications/") => continue,
            other => Err((-32601, format!("method not found: {other}"))),
        };
        let Some(id) = id else { continue };
        let resp = match result {
            Ok(r) => json!({ "jsonrpc": "2.0", "id": id, "result": r }),
            Err((code, msg)) => json!({ "jsonrpc": "2.0", "id": id, "error": { "code": code, "message": msg } }),
        };
        let _ = writeln!(stdout, "{resp}");
        let _ = stdout.flush();
    }
}
