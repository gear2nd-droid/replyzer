//! Hardware test CLI for Replyzer (also runs against the built-in demo device).
//!
//! ```text
//! replyzer-test [--port COM5 | --demo] <command> [options]
//! ```
//! See `USAGE` or docs/bringup_test.md.

use std::process::ExitCode;
use std::time::{Duration, Instant};

use replyzer_app::capture::{raw_to_volts, volts_to_raw};
use replyzer_app::link::{Incoming, Link, list_ports};
use replyzer_protocol::analog::{FPGA_FRAME_VERSION, parse_miso};
use replyzer_protocol::msg::{CaptureConfig, DeviceInfo, HostMsg, Status};
use replyzer_protocol::{BASE_TICK_HZ, DO_CHANNELS, DO_MASK, PROTOCOL_VERSION, TICK_DIVIDERS};

#[path = "replyzer_test/analog.rs"]
mod analog;

const USAGE: &str = "\
使い方: replyzer-test [--port COMx | --demo] <コマンド> [オプション]

  ports                          シリアルポート一覧
  info                           バージョン・FPGA との SPI フレーム・DI の現在値を確認
  loopback [--random N]          DO→DI の配線を自動検出し、パターンと遅延を検査（既定 N=200）
  trigger  [--count N] [--delay US]
                                 DO→DI 1本で「DI 立ち上がり → US µs 後に DO を Low」の
                                 トリガを N 回動かし、発火 tick と出力時刻を検査（既定 50 回, 500µs）
  proto                          DO→DI の配線で UART（3本あれば SPI も）の電文を送り、
                                 DI 側をデコーダで解読して一致と開始時刻を検査
  capture  [--secs S] [--div D] [--rate HZ] [--no-toggle]
                                 S 秒計測して取りこぼし・時刻・サンプル数を検査
                                 （既定 S=5, D=1, HZ=50000。DO を 10ms ごとに反転させる）
  da <V> [--ch C]                DAC に電圧を出したままにする（既定 C=0）
  da-steps [--hold S] [--ch C] [--levels V,V,..]
                                 0 / 0.825 / 1.65 / 2.475 / 3.3V（または V の列）を S 秒ずつ出し、
                                 各段で AD0/AD1 と比較器の値を表示（既定 S=5）
  da-sine [--freq F] [--secs S] [--amp V] [--offset V] [--ch C]
                                 PC から正弦波を出す（既定 1Hz, 10s, 1.2V, 1.65V）
  cal-set <V>                    校正用: DA0/DA1 を公称 V に保持し、AD0/AD1 の読み（公称）を表示
  cal-save --v A,B --ad0 a,b --ad1 a,b --dmm0 a,b --dmm1 a,b
                                 校正用: cal-set の AD の読みとテスターの値から GUI と同じ 2 点校正を作り、
                                 ボードに保存して読み戻す
  all                            info + loopback + trigger + proto + capture --secs 3

  アナログ（DA0 → AD0、DA1 → AD1 をつないだ状態。--ch 0 / 1 / both、既定 both）
  ボードの校正値（組立チェック・校正で保存したもの）で DA の電圧と AD の電圧を換算します。
  --no-cal で校正値を使わずに測ります（校正前の値）。
  freq [--freqs F,F,..] [--amp V] [--offset V]
                                 周波数特性: 関数発生器の正弦波を AD で読み、利得・位相をモデルと比較
                                 （既定 20Hz〜20kHz の 15 点、1.65 ± 1.2V）
  step [--lo V] [--hi V] [--count N]
                                 ステップ応答: 10→90%・整定時間・行き過ぎ（既定 0.5 ↔ 2.8V、10 回）
  noise [--levels V,V,..] [--secs S]
                                 ノイズ: σ・p-p・ENOB・大きいスペクトル成分（既定 0.5/1.65/2.8V、2 秒）
  xtalk [--freqs F,F,..] [--amp V]
                                 チャンネル間の干渉: 片方に正弦波、もう片方への漏れ（既定 100/1k/5kHz）
  linearity [--from V] [--to V] [--step V]
                                 DC 直線性: DA の設定値との誤差、さらに 2 点で合わせた後の INL
                                 （既定 0.1〜3.2V、0.1V 刻み）
  resolution [--level V] [--steps K,K,..] [--reps N] [--seg S]
                                 分解能: DA を k LSB16 だけ交互に上げ下げした差を AD の平均で測る
                                 （既定 1.0V、k = 1,2,4,8,16,64,256、6 回、0.2 秒）と、
                                 AD の出力レート 50k〜100 S/s ごとの σ・ENOB
  analog                         freq + step + noise + xtalk + linearity + resolution

  --port を省略すると Shrike の VID:PID のポートを自動で選びます。
  --demo は内蔵デモ（DO0..7 を DI0..7 に配線した状態）に接続します。";

// ---- argument helpers ------------------------------------------------------------------

struct Opts(Vec<String>);

impl Opts {
    fn flag(&self, name: &str) -> bool {
        self.0.iter().any(|a| a == name)
    }
    fn get(&self, name: &str) -> Option<&str> {
        let i = self.0.iter().position(|a| a == name)?;
        self.0.get(i + 1).map(|s| s.as_str())
    }
    fn num<T: std::str::FromStr>(&self, name: &str, default: T) -> Result<T, String> {
        match self.get(name) {
            None => Ok(default),
            Some(s) => s.parse().map_err(|_| format!("{name} の値が不正です: {s}")),
        }
    }
    /// First argument that is not an option or an option value.
    fn positional(&self) -> Option<&str> {
        let mut skip = false;
        for a in &self.0 {
            if skip {
                skip = false;
                continue;
            }
            if a.starts_with("--") {
                skip = !matches!(a.as_str(), "--no-toggle");
                continue;
            }
            return Some(a);
        }
        None
    }
}

// ---- result reporting ---------------------------------------------------------------------

#[derive(Default)]
struct Report {
    fails: u32,
    warns: u32,
}

impl Report {
    fn ok(&mut self, s: impl AsRef<str>) {
        println!("  [OK]   {}", s.as_ref());
    }
    fn warn(&mut self, s: impl AsRef<str>) {
        self.warns += 1;
        println!("  [WARN] {}", s.as_ref());
    }
    fn fail(&mut self, s: impl AsRef<str>) {
        self.fails += 1;
        println!("  [FAIL] {}", s.as_ref());
    }
    fn info(&mut self, s: impl AsRef<str>) {
        println!("         {}", s.as_ref());
    }
    fn check(&mut self, ok: bool, s: impl AsRef<str>) {
        if ok { self.ok(s) } else { self.fail(s) }
    }
}

// ---- device session -----------------------------------------------------------------------

#[derive(Default)]
struct Rec {
    info: Option<DeviceInfo>,
    status: Option<Status>,
    started: Option<(u32, u32)>,
    stopped: Option<u64>,
    di: Vec<(u64, u8)>,
    analog: Vec<(u64, [u16; 2])>,
    /// DA hold values from that frame on
    da_ev: Vec<(u64, [u16; 2])>,
    /// function generator (tick, ch, on)
    wave: Vec<(u64, u8, bool)>,
    hb: Vec<(u64, Instant)>,
    do_ev: Vec<(u64, u8)>,
    fired: Vec<(u64, u8)>,
    seq_played: Vec<(u8, u64)>,
    nacks: u32,
    errors: u32,
    closed: Option<String>,
}

struct Dev {
    link: Link,
    rec: Rec,
}

impl Dev {
    fn open(port: Option<&str>, demo: bool) -> Result<Dev, String> {
        let link = if demo {
            Link::open_demo(true)
        } else {
            let name = match port {
                Some(p) => p.to_owned(),
                None => {
                    let ports = list_ports();
                    match ports.iter().find(|p| p.is_shrike) {
                        Some(p) => p.name.clone(),
                        None => {
                            let list: Vec<_> = ports.iter().map(|p| p.label.as_str()).collect();
                            return Err(format!(
                                "Shrike のポートが見つかりません。--port で指定してください。ポート: {list:?}"
                            ));
                        }
                    }
                }
            };
            Link::open_serial(&name).map_err(|e| format!("{name} を開けません: {e}"))?
        };
        println!("接続: {}", link.name);
        Ok(Dev { link, rec: Rec::default() })
    }

    fn send(&mut self, m: HostMsg) -> Result<(), String> {
        self.link.send(m).map_err(|e| format!("送信失敗: {e}"))
    }

    fn absorb(&mut self, m: Incoming) {
        let r = &mut self.rec;
        match m {
            Incoming::Info(i) => r.info = Some(i),
            Incoming::Status(s) => r.status = Some(s),
            Incoming::Started { tick_hz, analog_period } => r.started = Some((tick_hz, analog_period)),
            Incoming::Stopped { tick } => r.stopped = Some(tick),
            Incoming::CalSaved => {}
            Incoming::Di(v) => r.di.extend(v),
            Incoming::Analog(v) => r.analog.extend(v),
            Incoming::Heartbeat { tick } => r.hb.push((tick, Instant::now())),
            Incoming::DoEvent { tick, levels } => r.do_ev.push((tick, levels)),
            Incoming::DaEvent { tick, ch } => r.da_ev.push((tick, ch)),
            Incoming::Wave { tick, ch, on } => r.wave.push((tick, ch, on)),
            Incoming::SeqPlayed { slot, tick } => r.seq_played.push((slot, tick)),
            Incoming::Fired { rule, tick } => r.fired.push((tick, rule)),
            Incoming::Nack { cmd, code } => {
                r.nacks += 1;
                println!("  (NACK cmd={cmd:02X} code={code})");
            }
            Incoming::Log(s) => println!("  (FW: {s})"),
            Incoming::Error(s) => {
                r.errors += 1;
                println!("  (受信エラー: {s})");
            }
            Incoming::Closed(s) => {
                println!("  (切断: {s})");
                r.closed = Some(s);
            }
        }
    }

    /// Receive everything for `d`.
    fn pump(&mut self, d: Duration) {
        let end = Instant::now() + d;
        loop {
            let now = Instant::now();
            if now >= end {
                break;
            }
            if let Some(m) = self.link.recv_timeout(end - now) {
                self.absorb(m);
            }
        }
    }

    fn wait(&mut self, timeout: Duration, done: impl Fn(&Rec) -> bool) -> bool {
        let end = Instant::now() + timeout;
        while !done(&self.rec) {
            let now = Instant::now();
            if now >= end || self.rec.closed.is_some() {
                return false;
            }
            if let Some(m) = self.link.recv_timeout((end - now).min(Duration::from_millis(50))) {
                self.absorb(m);
            }
        }
        true
    }

    fn hello(&mut self) -> Result<DeviceInfo, String> {
        self.rec.info = None;
        self.send(HostMsg::Hello)?;
        if !self.wait(Duration::from_secs(2), |r| r.info.is_some()) {
            return Err("Hello に応答がありません（ファーム未書込 / 別のポート / USB 未接続）".into());
        }
        Ok(self.rec.info.unwrap())
    }

    fn status(&mut self) -> Result<Status, String> {
        self.rec.status = None;
        self.send(HostMsg::GetStatus)?;
        if !self.wait(Duration::from_secs(1), |r| r.status.is_some()) {
            return Err("GetStatus に応答がありません".into());
        }
        Ok(self.rec.status.unwrap())
    }

    /// Start with `cfg`, clears the record. Returns (tick_hz, analog_period).
    fn start(&mut self, cfg: CaptureConfig) -> Result<(u32, u32), String> {
        self.send(HostMsg::Stop)?;
        self.pump(Duration::from_millis(50));
        // rules left armed by an earlier test would drive DO; tests arm their own after start()
        self.send(HostMsg::Arm { mask: 0 })?;
        self.rec = Rec { info: self.rec.info, ..Rec::default() };
        self.send(HostMsg::Start(cfg))?;
        if !self.wait(Duration::from_secs(2), |r| r.started.is_some()) {
            return Err("計測が開始しません（CaptureStarted が来ない）".into());
        }
        Ok(self.rec.started.unwrap())
    }

    fn stop(&mut self) -> Result<(), String> {
        self.send(HostMsg::Stop)?;
        if !self.wait(Duration::from_secs(2), |r| r.stopped.is_some()) {
            return Err("計測が停止しません（CaptureStopped が来ない）".into());
        }
        // anything still in flight
        self.pump(Duration::from_millis(50));
        Ok(())
    }
}

fn bits(v: u8, n: usize) -> String {
    (0..n).rev().map(|i| if v >> i & 1 != 0 { '1' } else { '0' }).collect()
}

/// FPGA nominal window: 50 MHz × 20 µs.
const NOMINAL_WINDOW: u16 = 1000;

// ---- info ----------------------------------------------------------------------------------

fn cmd_info(dev: &mut Dev, rep: &mut Report) -> Result<(), String> {
    println!("\n== info: バージョンと FPGA 通信 ==");
    let i = dev.hello()?;
    rep.info(format!(
        "protocol {:04X} / firmware {:04X} / FPGA {:04X} / base tick {} Hz",
        i.protocol, i.firmware, i.fpga, i.base_tick_hz
    ));
    let fast = i.mode & replyzer_protocol::msg::mode::FAST_DI != 0;
    rep.info(format!("動作モード: {}", if fast { "高速 DI（MODE0 = ON、DI のみ 50MHz）" } else { "全機能（DI 10MHz・DO・AD・DA）" }));
    rep.check(i.protocol == PROTOCOL_VERSION, format!("プロトコル版 {:04X}（PC 側 {PROTOCOL_VERSION:04X}）", i.protocol));
    let base = if fast { 50_000_000 } else { BASE_TICK_HZ };
    rep.check(i.base_tick_hz == base, format!("基準 tick {} Hz（期待 {base}）", i.base_tick_hz));
    if fast {
        rep.info("高速 DI モードでは FPGA と SPI フレームを使わないので、FPGA の確認は省きます");
        return Ok(());
    }
    match i.fpga {
        v if v == FPGA_FRAME_VERSION => rep.ok(format!("FPGA 版 {v:04X}")),
        0x0000 | 0xFFFF => rep.fail(format!(
            "FPGA 版 {:04X}: FPGA が応答していません（ビットストリーム未書込 / SPI 配線）",
            i.fpga
        )),
        v => rep.fail(format!(
            "FPGA 版 {v:04X}: 旧ビットストリームです。{FPGA_FRAME_VERSION:04X} を合成して firmware/data/ に置いてください"
        )),
    }

    let s1 = dev.status()?;
    let t1 = Instant::now();
    dev.pump(Duration::from_millis(500));
    let s2 = dev.status()?;
    let dt = t1.elapsed().as_secs_f64();
    rep.info(format!("DI 現在値 (DI7..DI0) = {}", bits(s2.di, 8)));

    let rate = s2.an_frames.wrapping_sub(s1.an_frames) as f64 / dt;
    if rate == 0.0 {
        rep.fail("SPI フレームが止まっています（PIO1 SM1 / DMA ch1）");
    } else {
        rep.check(
            (rate - 50_000.0).abs() < 2_500.0,
            format!("SPI フレーム {rate:.0} 回/s（期待 50000、USB の遅れで ±数% ぶれます）"),
        );
    }
    let f = parse_miso(s2.miso[0], s2.miso[1]);
    rep.info(format!(
        "最新 MISO = {:08X} {:08X}  seq={} window_len={} tri=[{}, {}]",
        s2.miso[0], s2.miso[1], f.seq, f.window_len, f.tri[0], f.tri[1]
    ));
    // 比較器の入力（FPGA がピンから読んだ生の値）。ループが動いていれば入力電圧に応じて 0〜100% の間、
    // ピンが読めていなければ 0% / 100% に張り付くか、入力と関係なく揺れる。
    let mut high = [0u32; 2];
    let n = 200;
    for _ in 0..n {
        let s = dev.status()?;
        for (h, b) in high.iter_mut().zip(replyzer_protocol::analog::cmp_bits(s.miso[0])) {
            *h += b as u32;
        }
    }
    rep.info(format!(
        "比較器の入力を FPGA が読んだ値: CMP0 High {}% / CMP1 High {}%（{n} 回）",
        high[0] * 100 / n,
        high[1] * 100 / n
    ));
    match f.window_len {
        0 | 0xFFF => rep.fail("MISO が全 0 / 全 1 です: FPGA が SPI フレームに応答していません"),
        n if n.abs_diff(NOMINAL_WINDOW) <= 20 => {
            rep.ok(format!("ADC 窓長 {n} クロック（期待 {NOMINAL_WINDOW} = 50MHz × 20µs）"))
        }
        n => rep.warn(format!("ADC 窓長 {n} クロック（期待 {NOMINAL_WINDOW}）: FPGA のクロックかフレーム周期がずれています")),
    }
    if parse_miso(s1.miso[0], s1.miso[1]).seq == f.seq && s1.miso == s2.miso {
        rep.warn("MISO が 0.5 秒前と同じです（FPGA の seq が進んでいない?）");
    }
    // approximate value assuming both windows had the nominal length
    let n = f.window_len.max(1) as f64;
    let w = n * (n + 1.0);
    for ch in 0..2 {
        let v = 3.3 * (w - (f.tri[ch] as f64).min(w)) / w;
        rep.info(format!("ADC{ch} ≈ {v:.3} V（未配線なら不定。参考値）"));
    }
    Ok(())
}

/// AD0/AD1 (approximate volts from the MISO frame, as in `info`) and the share of samples in which
/// the FPGA read each comparator input as High, averaged over `n` status reads.
fn ad_snapshot(dev: &mut Dev, n: u32) -> Result<([f64; 2], [f64; 2]), String> {
    let (mut ad, mut high) = ([0.0f64; 2], [0u32; 2]);
    for _ in 0..n {
        let s = dev.status()?;
        let f = parse_miso(s.miso[0], s.miso[1]);
        let w = f.window_len.max(1) as f64;
        let w = w * (w + 1.0);
        for ch in 0..2 {
            ad[ch] += 3.3 * (w - (f.tri[ch] as f64).min(w)) / w;
        }
        for (h, b) in high.iter_mut().zip(replyzer_protocol::analog::cmp_bits(s.miso[0])) {
            *h += b as u32;
        }
    }
    let n = n as f64;
    Ok(([ad[0] / n, ad[1] / n], [high[0] as f64 * 100.0 / n, high[1] as f64 * 100.0 / n]))
}

// ---- loopback -------------------------------------------------------------------------------

/// Fast DI mode has no DO: tests that drive DO cannot run.
fn no_do(dev: &Dev, rep: &mut Report) -> bool {
    let fast = dev.rec.info.is_some_and(|i| i.mode & replyzer_protocol::msg::mode::FAST_DI != 0);
    if fast {
        rep.fail("高速 DI モード（MODE0 = ON）では DO が使えないので実行できません。MODE0 を OFF にして再起動してください");
    }
    fast
}

fn level_at(di: &[(u64, u8)], t: u64) -> u8 {
    let i = di.partition_point(|r| r.0 <= t);
    if i == 0 { di.first().map_or(0, |r| r.1) } else { di[i - 1].1 }
}

/// DO n → changed DI bits, and whether the DI is inverted, from single-bit DO events.
fn detect_mapping(di: &[(u64, u8)], ev: &[(u64, u8)], settle: u64) -> ([u8; DO_CHANNELS], [bool; DO_CHANNELS]) {
    let mut map = [0u8; DO_CHANNELS];
    let mut inverted = [false; DO_CHANNELS];
    for n in 0..DO_CHANNELS {
        if let Some(&(t, _)) = ev.iter().find(|e| e.1 == 1 << n) {
            let (b, a) = (level_at(di, t.saturating_sub(1)), level_at(di, t + settle));
            map[n] = b ^ a;
            inverted[n] = map[n] != 0 && a & map[n] == 0;
        }
    }
    (map, inverted)
}

/// Short capture that toggles each DO once and returns the detected wiring.
fn quick_map(dev: &mut Dev) -> Result<([u8; DO_CHANNELS], [bool; DO_CHANNELS]), String> {
    dev.send(HostMsg::Arm { mask: 0 })?;
    dev.send(HostMsg::SetDo { levels: 0 })?;
    let (tick_hz, _) = dev.start(CaptureConfig { tick_div: 1, analog: false })?;
    dev.pump(Duration::from_millis(20));
    for n in 0..DO_CHANNELS {
        dev.send(HostMsg::SetDo { levels: 1 << n })?;
        dev.pump(Duration::from_millis(10));
        dev.send(HostMsg::SetDo { levels: 0 })?;
        dev.pump(Duration::from_millis(10));
    }
    dev.stop()?;
    let settle = (tick_hz as u64 * 2 / 1_000_000).max(2);
    Ok(detect_mapping(&dev.rec.di, &dev.rec.do_ev, settle))
}

fn cmd_loopback(dev: &mut Dev, rep: &mut Report, opts: &Opts) -> Result<(), String> {
    println!("\n== loopback: DO → DI ==");
    if no_do(dev, rep) {
        return Ok(());
    }
    let random: usize = opts.num("--random", 200)?;
    dev.send(HostMsg::SetDo { levels: 0 })?;
    let (tick_hz, _) = dev.start(CaptureConfig { tick_div: 1, analog: false })?;
    dev.pump(Duration::from_millis(20));

    // phase 1: one DO at a time
    for n in 0..DO_CHANNELS {
        dev.send(HostMsg::SetDo { levels: 1 << n })?;
        dev.pump(Duration::from_millis(10));
        dev.send(HostMsg::SetDo { levels: 0 })?;
        dev.pump(Duration::from_millis(10));
    }
    let phase1_end = dev.rec.do_ev.len();
    // phase 2: random patterns
    let mut rng: u32 = 0x1234_5678;
    for _ in 0..random {
        rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        dev.send(HostMsg::SetDo { levels: (rng >> 24) as u8 & DO_MASK })?;
        dev.pump(Duration::from_millis(3));
    }
    dev.send(HostMsg::SetDo { levels: 0 })?;
    dev.pump(Duration::from_millis(20));
    dev.stop()?;

    let r = &dev.rec;
    let di = &r.di;
    let ev = &r.do_ev;
    rep.info(format!("DO イベント {} 件 / DI 変化 {} 件 / NACK {}", ev.len(), di.len(), r.nacks));
    if r.nacks > 0 {
        rep.warn("SetDo に NACK がありました（DO の FIFO が満杯）");
    }
    // phase 1 + random + final SetDo(0) (the one before Start is not recorded)
    let expect_ev = 2 * DO_CHANNELS + random + 1;
    rep.check(ev.len() + r.nacks as usize == expect_ev, format!("DoEvent の数 {}（期待 {expect_ev}）", ev.len()));
    if di.is_empty() {
        rep.fail("DI のレコードが1件もありません（PIO0 / DMA ch0）");
        return Ok(());
    }
    rep.check(di.windows(2).all(|w| w[0].0 < w[1].0), "DI の時刻が単調増加");

    let settle = (tick_hz as u64 * 2 / 1_000_000).max(2); // 2 µs
    let after = |t: u64| level_at(di, t + settle);

    // ---- mapping from phase 1
    let (map, inverted) = detect_mapping(di, &ev[..phase1_end], settle);
    println!("  配線（検出結果）:");
    for n in 0..DO_CHANNELS {
        let m = map[n];
        let to: Vec<String> = (0..8).filter(|j| m >> j & 1 != 0).map(|j| format!("DI{j}")).collect();
        let note = match to.len() {
            0 => "未接続".to_string(),
            1 if inverted[n] => format!("{}（反転）", to[0]),
            1 => to[0].clone(),
            _ => format!("{}（複数: ショートの疑い）", to.join("+")),
        };
        println!("    DO{n} → {note}");
    }
    let wired: Vec<usize> = (0..DO_CHANNELS).filter(|&n| map[n].count_ones() == 1).collect();
    if wired.is_empty() {
        rep.fail("DO→DI の接続が1本も見つかりません（配線 / DO の PIO1 SM0 / DI の PIO0 を確認）");
        return Ok(());
    }
    rep.ok(format!("接続を {} 本検出", wired.len()));
    let mut dup = 0u8;
    for &n in &wired {
        if dup & map[n] != 0 {
            rep.fail(format!("DO{n} と別の DO が同じ DI につながっています"));
        }
        dup |= map[n];
    }
    if (0..DO_CHANNELS).any(|n| map[n].count_ones() > 1) {
        rep.fail("1本の DO で複数の DI が変化しました");
    }
    let mapped_mask = wired.iter().fold(0u8, |m, &n| m | map[n]);
    let expect = |levels: u8| -> u8 {
        wired.iter().fold(0u8, |acc, &n| {
            let on = (levels >> n & 1 != 0) != inverted[n];
            if on { acc | map[n] } else { acc }
        })
    };

    // ---- every DO event must show up on the mapped DI bits
    let mut mism = 0;
    for &(t, lv) in ev.iter() {
        let got = after(t) & mapped_mask;
        if got != expect(lv) {
            if mism < 5 {
                rep.info(format!(
                    "不一致 tick {t}: DO={} 期待 DI={} 実際 DI={}",
                    bits(lv, 7),
                    bits(expect(lv), 8),
                    bits(got, 8)
                ));
            }
            mism += 1;
        }
    }
    rep.check(mism == 0, format!("パターン照合 {} 件中 不一致 {mism} 件", ev.len()));

    // ---- latency: DO tick → first DI record with the expected levels
    let mut lat: Vec<i64> = Vec::new();
    for (k, &(t, lv)) in ev.iter().enumerate() {
        let prev = if k == 0 { 0 } else { expect(ev[k - 1].1) };
        let want = expect(lv);
        if want == prev {
            continue;
        }
        let from = di.partition_point(|r| r.0 + settle < t);
        if let Some(r) = di[from..].iter().take_while(|r| r.0 <= t + settle).find(|r| r.1 & mapped_mask == want) {
            lat.push(r.0 as i64 - t as i64);
        }
    }
    if lat.is_empty() {
        rep.fail("遅延を測れるイベントがありません");
    } else {
        let (mn, mx) = (*lat.iter().min().unwrap(), *lat.iter().max().unwrap());
        let mean = lat.iter().sum::<i64>() as f64 / lat.len() as f64;
        let ns = 1e9 / tick_hz as f64;
        rep.check(
            mn >= -1 && mx <= 3,
            format!(
                "DO→DI 遅延 {} 件: 最小 {mn} / 最大 {mx} / 平均 {mean:.2} tick（1 tick = {ns:.0} ns、期待 0〜2）",
                lat.len()
            ),
        );
    }

    // ---- DI changes that no DO event explains
    let near_event = |t: u64| {
        let i = ev.partition_point(|e| e.0 + settle < t);
        ev.get(i).is_some_and(|e| e.0 <= t + settle)
    };
    let glitches = di.iter().skip(1).filter(|r| !near_event(r.0)).count();
    rep.check(glitches == 0, format!("DO と無関係な DI 変化 {glitches} 件"));
    let unmapped_changes = di.windows(2).filter(|w| (w[0].1 ^ w[1].1) & !mapped_mask != 0).count();
    if unmapped_changes > 0 {
        rep.warn(format!(
            "未接続の DI（{}）が {unmapped_changes} 回変化しました（浮いている / ノイズ / 別の信号）",
            bits(!mapped_mask, 8)
        ));
    }
    Ok(())
}

// ---- trigger ----------------------------------------------------------------------------

/// Uses one wired DO→DI pair: DO goes high (SetDo) → DI rising edge fires rule 0 → rule 0 drives
/// the same DO low `delay` later → DI falls. Rule 1 (pulse width = delay) must fire on every fall.
/// A second wired pair, if any, is held high to check that the rule leaves other DO bits alone.
fn cmd_trigger(dev: &mut Dev, rep: &mut Report, opts: &Opts) -> Result<(), String> {
    use replyzer_protocol::trigger::{Action, Edge, Event, Rule};
    println!("\n== trigger: DI エッジ → DO 出力 ==");
    if no_do(dev, rep) {
        return Ok(());
    }
    let count: usize = opts.num("--count", 50)?;
    let delay_us: u32 = opts.num("--delay", 500)?;

    let (map, inverted) = quick_map(dev)?;
    let pairs: Vec<(usize, u8)> = (0..DO_CHANNELS)
        .filter(|&n| map[n].count_ones() == 1 && !inverted[n])
        .map(|n| (n, map[n].trailing_zeros() as u8))
        .collect();
    let Some(&(do_a, di_a)) = pairs.first() else {
        rep.fail("DO→DI の接続（反転なし）が見つかりません。loopback を先に確認してください");
        return Ok(());
    };
    let other = pairs.get(1).copied();
    rep.info(format!(
        "使う配線: DO{do_a} → DI{di_a}{}",
        other.map_or(String::new(), |(d, i)| format!("（DO{d} → DI{i} を High に保持してマスクを確認）"))
    ));

    let (tick_hz, _) = dev.start(CaptureConfig { tick_div: 1, analog: false })?;
    let delay = delay_us as u64 * tick_hz as u64 / 1_000_000;
    let mut r0 = Rule::new(Event::DiEdge { ch: di_a, edge: Edge::Rising });
    r0.push_step(delay as u32, Action::Do { mask: 1 << do_a, levels: 0 });
    let r1 = Rule::new(Event::DiPulse { ch: di_a, high: true, min: delay as u32 - 50, max: delay as u32 + 50 });
    dev.send(HostMsg::SetRule { idx: 0, rule: Some(r0) })?;
    dev.send(HostMsg::SetRule { idx: 1, rule: Some(r1) })?;
    dev.send(HostMsg::Arm { mask: 0b11 })?;
    let hold = other.map_or(0u8, |(d, _)| 1 << d);
    dev.send(HostMsg::SetDo { levels: hold })?;
    dev.pump(Duration::from_millis(20));
    for _ in 0..count {
        dev.send(HostMsg::SetDo { levels: hold | 1 << do_a })?;
        dev.pump(Duration::from_millis(3));
    }
    dev.pump(Duration::from_millis(10));
    dev.send(HostMsg::Arm { mask: 0 })?;
    dev.send(HostMsg::SetDo { levels: 0 })?;
    dev.pump(Duration::from_millis(10));
    dev.stop()?;
    let st = dev.status()?;
    let r = &dev.rec;

    let f0: Vec<u64> = r.fired.iter().filter(|f| f.1 == 0).map(|f| f.0).collect();
    let f1: Vec<u64> = r.fired.iter().filter(|f| f.1 == 1).map(|f| f.0).collect();
    rep.check(f0.len() == count, format!("エッジのルール 発火 {} 回（期待 {count}）", f0.len()));
    rep.check(f1.len() == count, format!("パルス幅のルール 発火 {} 回（期待 {count}）", f1.len()));

    let bit = 1u8 << di_a;
    let rises: Vec<u64> = r.di.windows(2).filter(|w| w[0].1 & bit == 0 && w[1].1 & bit != 0).map(|w| w[1].0).collect();
    let falls: Vec<u64> = r.di.windows(2).filter(|w| w[0].1 & bit != 0 && w[1].1 & bit == 0).map(|w| w[1].0).collect();
    rep.check(f0 == rises, "発火の tick = DI 立ち上がりの tick");
    rep.check(f1 == falls, "パルス幅ルールの発火 tick = DI 立ち下がりの tick");

    // the rule's DO output must be scheduled exactly trigger + delay
    let exact = f0.iter().filter(|&&t| r.do_ev.iter().any(|e| e.0 == t + delay && e.1 & (1 << do_a) == 0)).count();
    rep.check(exact == f0.len(), format!("DO 出力が「発火 + {delay_us}µs」ちょうどに予約された {exact}/{}", f0.len()));
    let dev_ticks: Vec<i64> = f0
        .iter()
        .filter_map(|&t| falls.iter().find(|&&f| f > t).map(|&f| f as i64 - (t + delay) as i64))
        .collect();
    if let (Some(mn), Some(mx)) = (dev_ticks.iter().min(), dev_ticks.iter().max()) {
        rep.check(
            *mn >= 0 && *mx <= 3,
            format!("DI 立ち下がりと予定時刻の差: {mn}〜{mx} tick（期待 0〜2、1 tick = 100ns）"),
        );
    }
    rep.check(st.late == 0, format!("遅れた出力 {} 件", st.late));
    if let Some((_, di_o)) = other {
        let (from, to) = (rises.first().copied().unwrap_or(0), falls.last().copied().unwrap_or(0));
        let held = r.di.iter().filter(|d| (from..=to).contains(&d.0)).all(|d| d.1 & (1 << di_o) != 0);
        rep.check(held, format!("ルールの出力で DO の他のビット（DI{di_o}）が変わらない"));
    }
    Ok(())
}

// ---- protocol transmit ---------------------------------------------------------------------

fn upload_seq(dev: &mut Dev, slot: u8, ev: &[replyzer_protocol::seq::SeqEv]) -> Result<(), String> {
    use replyzer_protocol::seq::{SEQ_CHUNK, SeqEv};
    dev.send(HostMsg::SetSeq { slot, len: ev.len() as u16 })?;
    for (k, chunk) in ev.chunks(SEQ_CHUNK).enumerate() {
        let mut buf = [SeqEv::default(); SEQ_CHUNK];
        buf[..chunk.len()].copy_from_slice(chunk);
        dev.send(HostMsg::SeqData { slot, index: (k * SEQ_CHUNK) as u16, n: chunk.len() as u8, ev: buf })?;
    }
    Ok(())
}

/// Runs `cfg` over the captured DI records and returns the data values of `lane`.
fn decode_di(cfg: replyzer_app::decode::Config, di: &[(u64, u8)], tick_hz: u32, lane: u8) -> Vec<u32> {
    let mut d = cfg.build(tick_hz);
    let mut out = Vec::new();
    let mut prev = di.first().map_or(0, |r| r.1);
    for &(t, lv) in di {
        d.feed(t, prev, lv, &mut out);
        prev = lv;
    }
    d.advance(di.last().map_or(0, |r| r.0) + tick_hz as u64, &mut out);
    out.iter().filter(|e| e.lane == lane).filter_map(|e| e.value).collect()
}

/// Sends a UART message (and an SPI message if 3 wires exist) through DO→DI and decodes it.
fn cmd_proto(dev: &mut Dev, rep: &mut Report) -> Result<(), String> {
    use replyzer_app::decode::{Config, Parity, spi::SpiConfig, uart::UartConfig};
    use replyzer_app::txproto::{TxKind, TxSlot};
    println!("\n== proto: 電文送信（DO → DI）==");
    if no_do(dev, rep) {
        return Ok(());
    }
    let (map, inverted) = quick_map(dev)?;
    let pairs: Vec<(u8, u8)> = (0..DO_CHANNELS)
        .filter(|&n| map[n].count_ones() == 1 && !inverted[n])
        .map(|n| (n as u8, map[n].trailing_zeros() as u8))
        .collect();
    let Some(&(do_u, di_u)) = pairs.first() else {
        rep.fail("DO→DI の接続（反転なし）が見つかりません");
        return Ok(());
    };
    let (tick_hz, _) = dev.start(CaptureConfig { tick_div: 1, analog: false })?;
    dev.send(HostMsg::DoConfig { open_drain: 0 })?;
    dev.send(HostMsg::SetDo { levels: 0 })?;
    dev.pump(Duration::from_millis(20));

    // UART on the first wire
    let text = b"Shrike TX\r\n";
    let mut u = TxSlot::new(0);
    u.uart_pin = do_u;
    u.data = "Shrike TX\\r\\n".into();
    let uev = u.encode(tick_hz)?;
    upload_seq(dev, 0, &uev)?;
    // message trigger: "TX" received on the UART DI
    {
        use replyzer_protocol::trigger::{Event, MAX_PATTERN, Rule};
        let mut pattern = [0u8; MAX_PATTERN];
        pattern[..2].copy_from_slice(b"TX");
        let bit_x256 = (tick_hz as f64 * 256.0 / 115_200.0).round() as u32;
        let ev = Event::UartMatch { ch: di_u, invert: false, parity: false, bit_x256, pattern, len: 2 };
        dev.send(HostMsg::SetRule { idx: 0, rule: Some(Rule::new(ev)) })?;
        dev.send(HostMsg::Arm { mask: 1 })?;
    }
    dev.send(HostMsg::PlaySeq { slot: 0 })?;
    dev.pump(Duration::from_millis(30));

    // SPI mode 0 on three wires
    let spi = pairs.get(..3).map(|p| (p[0], p[1], p[2]));
    let spi_data = [0x9Fu8, 0x01, 0x5A, 0xC3];
    if let Some(((cs, _), (sck, _), (mosi, _))) = spi {
        let mut s = TxSlot::new(1);
        s.kind = TxKind::Spi;
        s.hex = true;
        s.data = "9F 01 5A C3".into();
        s.spi_cs = Some(cs);
        s.spi_sck = sck;
        s.spi_mosi = mosi;
        s.spi_hz = 500_000;
        let sev = s.encode(tick_hz)?;
        upload_seq(dev, 1, &sev)?;
        dev.send(HostMsg::PlaySeq { slot: 1 })?;
        dev.pump(Duration::from_millis(30));
    }
    dev.stop()?;
    let st = dev.status()?;
    let r = &dev.rec;

    rep.check(r.seq_played.len() == 1 + spi.is_some() as usize, format!("再生の通知 {} 件", r.seq_played.len()));
    rep.check(st.late == 0, format!("遅れた出力 {} 件", st.late));

    let uart = UartConfig { ch: di_u, baud: 115_200, data_bits: 8, parity: Parity::None, stop_bits: 1, invert: false };
    // the SPI test reuses the same wires: decode UART only up to the SPI start
    let spi_start = r.seq_played.iter().find(|p| p.0 == 1).map_or(u64::MAX, |p| p.1);
    let uart_di: Vec<(u64, u8)> = r.di.iter().copied().filter(|d| d.0 < spi_start).collect();
    let got = decode_di(Config::Uart(uart), &uart_di, tick_hz, 0);
    let want: Vec<u32> = text.iter().map(|&b| b as u32).collect();
    rep.check(got == want, format!("UART DO{do_u}→DI{di_u}: 受信 {:?}", String::from_utf8_lossy(&got.iter().map(|&v| v as u8).collect::<Vec<_>>())));
    // the "TX" rule fired once, at the middle of the stop bit of 'X' (character index 8)
    let f0: Vec<u64> = r.fired.iter().filter(|f| f.1 == 0).map(|f| f.0).collect();
    let bit = tick_hz as f64 / 115_200.0;
    if let (Some(&(_, start)), [t]) = (r.seq_played.iter().find(|p| p.0 == 0), f0.as_slice()) {
        // first event (offset 0) is the idle level, the 'S' start bit is one bit later
        let s0 = start as f64 + bit;
        let want = s0 + 8.0 * 10.0 * bit + 9.5 * bit;
        let d = *t as f64 - want;
        rep.check(d.abs() <= 3.0, format!("電文トリガ \"TX\": 1 回発火、ストップビット中央との差 {d:+.1} tick"));
    } else {
        rep.fail(format!("電文トリガ \"TX\": 発火 {} 回（期待 1）", f0.len()));
    }
    // the start bit must fall exactly at play tick + its offset (DO→DI delay 0..2 ticks)
    if let Some(&(_, start)) = r.seq_played.iter().find(|p| p.0 == 0) {
        let bit = 1u8 << di_u;
        let first_low = uev.iter().find(|e| e.levels & e.mask == 0).map(|e| start + e.offset as u64);
        let fall = r.di.windows(2).find(|w| w[0].0 >= start && w[0].1 & bit != 0 && w[1].1 & bit == 0).map(|w| w[1].0);
        if let (Some(want), Some(got)) = (first_low, fall) {
            let d = got as i64 - want as i64;
            rep.check((0..=2).contains(&d), format!("スタートビットの時刻: 予定との差 {d} tick（期待 0〜2）"));
        }
    }
    if let Some(((_, cs), (_, sck), (_, mosi))) = spi {
        let cfg = SpiConfig { cs: Some(cs), sck, mosi: Some(mosi), miso: None, cpol: false, cpha: false, msb_first: true, bits: 8 };
        let got = decode_di(Config::Spi(cfg), &r.di, tick_hz, 0);
        rep.check(
            got == spi_data.map(|b| b as u32),
            format!("SPI CS=DI{cs} SCK=DI{sck} MOSI=DI{mosi}: 受信 {got:02X?}"),
        );
    } else {
        rep.info("配線が3本未満なので SPI は省略");
    }
    Ok(())
}

// ---- capture -----------------------------------------------------------------------------

fn cmd_capture(dev: &mut Dev, rep: &mut Report, opts: &Opts) -> Result<(), String> {
    let secs: f64 = opts.num("--secs", 5.0)?;
    let div: u16 = opts.num("--div", 1)?;
    let analog = !opts.flag("--no-ad");
    let toggle = !opts.flag("--no-toggle");
    println!("\n== capture: {secs} 秒, tick 分周 {div}, AD {} ==", if analog { "10 kS/s" } else { "なし" });
    if !TICK_DIVIDERS.contains(&div) {
        return Err(format!("--div は {TICK_DIVIDERS:?} のどれか"));
    }
    let (tick_hz, an_period) = dev.start(CaptureConfig { tick_div: div, analog })?;
    rep.info(format!("tick {tick_hz} Hz, AD 周期 {an_period} tick"));

    let t0 = Instant::now();
    let mut next_toggle = t0;
    let mut next_status = t0 + Duration::from_secs(1);
    let mut lv = 0u8;
    let mut max_drop = (0u32, 0u32, 0u8);
    while t0.elapsed().as_secs_f64() < secs {
        let now = Instant::now();
        if toggle && now >= next_toggle {
            lv ^= DO_MASK;
            dev.send(HostMsg::SetDo { levels: lv })?;
            next_toggle += Duration::from_millis(10);
        }
        if now >= next_status {
            dev.send(HostMsg::GetStatus)?;
            next_status += Duration::from_secs(1);
        }
        dev.pump(Duration::from_millis(2));
        if let Some(s) = dev.rec.status {
            max_drop = (s.dropped_di, s.dropped_analog, s.overflow);
        }
    }
    dev.stop()?;
    let st = dev.status()?;
    let r = &dev.rec;

    // heartbeats / clock
    rep.check(r.hb.len() as f64 >= secs * 80.0, format!("ハートビート {} 回（期待 約 {:.0}）", r.hb.len(), secs * 100.0));
    rep.check(r.hb.windows(2).all(|w| w[0].0 <= w[1].0), "ハートビートの tick が単調増加");
    let max_gap = r.hb.windows(2).map(|w| w[1].1 - w[0].1).max().unwrap_or_default();
    if max_gap > Duration::from_millis(100) {
        rep.warn(format!("ハートビートの最大間隔 {max_gap:?}（PC 側の受信が止まった?）"));
    }
    if let (Some(a), Some(b)) = (r.hb.get(r.hb.len() / 10), r.hb.last()) {
        let dev_s = (b.0 - a.0) as f64 / tick_hz as f64;
        let pc_s = (b.1 - a.1).as_secs_f64();
        let ppm = (dev_s / pc_s - 1.0) * 1e6;
        rep.check(ppm.abs() < 5_000.0, format!("デバイス時刻と PC 時刻の差 {ppm:+.0} ppm（USB の遅れを含む。±5000 以内）"));
    }

    // DI
    rep.check(r.di.windows(2).all(|w| w[0].0 < w[1].0), format!("DI {} 件、時刻が単調増加", r.di.len()));
    if toggle {
        rep.info(format!("DO 反転 {} 回 → DI 変化 {} 件", r.do_ev.len(), r.di.len().saturating_sub(1)));
    }

    // analog
    if an_period > 0 {
        let end = r.stopped.unwrap_or(0);
        let expect = end as f64 / an_period as f64;
        let n = r.analog.len();
        let gaps = r.analog.windows(2).filter(|w| w[1].0 - w[0].0 != an_period as u64).count();
        rep.check(n > 0, format!("AD サンプル {n} 件（期待 約 {expect:.0}）"));
        if n > 0 {
            rep.check((n as f64 / expect - 1.0).abs() < 0.02, format!("AD サンプル数の比 {:.4}", n as f64 / expect));
        }
        rep.check(gaps == 0, format!("AD の時刻の飛び {gaps} 件"));
        for ch in 0..2 {
            let v: Vec<f64> = r.analog.iter().map(|s| raw_to_volts(s.1[ch])).collect();
            if v.is_empty() {
                continue;
            }
            let mean = v.iter().sum::<f64>() / v.len() as f64;
            let mn = v.iter().cloned().fold(f64::MAX, f64::min);
            let mx = v.iter().cloned().fold(f64::MIN, f64::max);
            rep.info(format!("ADC{ch}: 平均 {mean:.3} V, 最小 {mn:.3}, 最大 {mx:.3}（未配線なら参考値）"));
        }
    }

    // device-side counters
    let (dd, da, ov) = (st.dropped_di.max(max_drop.0), st.dropped_analog.max(max_drop.1), st.overflow | max_drop.2);
    rep.check(dd == 0 && da == 0 && ov == 0, format!("取りこぼし DI {dd} / AD {da}、overflow フラグ {ov:#04x}"));
    rep.check(r.errors == 0, format!("受信フレームの異常 {} 件", r.errors));
    rep.check(r.stopped.is_some(), "CaptureStopped を受信");
    Ok(())
}

// ---- DAC ----------------------------------------------------------------------------------

/// DA `ch` to `v` volts (through the calibration in use, see the analog commands).
fn set_da(dev: &mut Dev, ch: usize, v: f64) -> Result<u16, String> {
    let raw = replyzer_app::capture::da_code(ch, v);
    dev.send(HostMsg::SetDa { ch: ch as u8, value: raw })?;
    Ok(raw)
}

fn da_channel(opts: &Opts) -> Result<usize, String> {
    let ch: usize = opts.num("--ch", 0)?;
    if ch > 1 {
        return Err("--ch は 0 か 1".into());
    }
    Ok(ch)
}

fn cmd_da(dev: &mut Dev, opts: &Opts) -> Result<(), String> {
    let ch = da_channel(opts)?;
    let v: f64 = opts
        .positional()
        .ok_or("電圧を指定してください（例: da 1.65）")?
        .parse()
        .map_err(|_| "電圧の値が不正です")?;
    let raw = set_da(dev, ch, v)?;
    dev.pump(Duration::from_millis(100));
    println!("DA{ch} = {v:.3} V（コード {raw:#06x}）を出力中。DAC は次の設定まで保持されます。");
    Ok(())
}

fn cmd_da_steps(dev: &mut Dev, opts: &Opts) -> Result<(), String> {
    let ch = da_channel(opts)?;
    let hold: f64 = opts.num("--hold", 5.0)?;
    println!("DA{ch} を段階的に出力します。テスターかオシロで測ってください（バッファ無しの RC 出力は負荷で下がります）。");
    println!("  各段の最後に AD0/AD1 の読み（MISO の参考値、100 回平均）と、比較器の入力を FPGA が読んだ High の割合を出します。");
    let levels: Vec<f64> = match opts.get("--levels") {
        Some(s) => s.split(',').map(|v| v.trim().parse().map_err(|_| format!("--levels の値が不正です: {v}"))).collect::<Result<_, _>>()?,
        None => vec![0.0, 0.825, 1.65, 2.475, 3.3],
    };
    for v in levels {
        let raw = set_da(dev, ch, v)?;
        dev.pump(Duration::from_secs_f64(hold));
        let (ad, cmp) = ad_snapshot(dev, 100)?;
        println!(
            "  DA{ch} {v:.3} V（コード {raw:#06x}）: AD0 {:.3} V / AD1 {:.3} V、CMP0 High {:.0}% / CMP1 High {:.0}%",
            ad[0], ad[1], cmp[0], cmp[1]
        );
    }
    set_da(dev, ch, 0.0)?;
    dev.pump(Duration::from_millis(50));
    println!("終了（0 V に戻しました）");
    Ok(())
}

// ---- calibration (as the GUI's wizard: DA at two levels, a meter on the DA pins, the AD reading) ----

/// `cal-set <V>`: both DA at the nominal `V` (no calibration), held; prints the AD readings (nominal
/// volts, 1 s average) to give `cal-save` together with the meter readings of the DA pins.
fn cmd_cal_set(dev: &mut Dev, opts: &Opts) -> Result<(), String> {
    let v: f64 = opts.positional().ok_or("電圧を指定してください（例: cal-set 0.5）")?.parse().map_err(|_| "電圧の値が不正です")?;
    dev.hello()?;
    dev.start(CaptureConfig { tick_div: 1, analog: true })?;
    for ch in 0..2u8 {
        dev.send(HostMsg::SetDa { ch, value: volts_to_raw(v) })?;
    }
    // settle (RC 0.1 ms), then 1 s of AD
    dev.pump(Duration::from_millis(300));
    let from = dev.rec.analog.len();
    dev.pump(Duration::from_secs(1));
    dev.stop()?;
    let s = &dev.rec.analog[from..];
    if s.len() < 1000 {
        return Err(format!("AD のサンプルが足りません（{} 件）", s.len()));
    }
    let avg = |ch: usize| s.iter().map(|x| raw_to_volts(x.1[ch])).sum::<f64>() / s.len() as f64;
    println!("DA0 / DA1 = {v:.3} V（公称、校正なし）を出力中。AD の読み（公称、1 秒平均、{} 件）:", s.len());
    println!("  AD0 {:.5} V", avg(0));
    println!("  AD1 {:.5} V", avg(1));
    println!("テスターで J2 の DA0（TP3）と DA1（TP4）の GND との電圧を測ってください。");
    Ok(())
}

/// `cal-save --v A,B --ad0 a,b --ad1 a,b --dmm0 a,b --dmm1 a,b`: the two-point lines of the GUI's
/// wizard (DA: nominal → meter, AD: AD reading → meter), saved in the board and read back.
fn cmd_cal_save(dev: &mut Dev, rep: &mut Report, opts: &Opts) -> Result<(), String> {
    let pair = |name: &str| -> Result<(f64, f64), String> {
        let s = opts.get(name).ok_or(format!("{name} を指定してください"))?;
        let v: Vec<f64> = s.split(',').map(|x| x.trim().parse().map_err(|_| format!("{name} の値が不正です: {x}"))).collect::<Result<_, _>>()?;
        match v[..] {
            [a, b] => Ok((a, b)),
            _ => Err(format!("{name} は 2 つの値（例: 0.5,2.8）")),
        }
    };
    use replyzer_app::capture::{Calibration, two_point};
    let nominal = pair("--v")?;
    let mut c = Calibration::default();
    for ch in 0..2 {
        let (ad, dmm) = (pair(&format!("--ad{ch}"))?, pair(&format!("--dmm{ch}"))?);
        let (Some(da), Some(adl)) = (two_point(nominal, dmm), two_point(ad, dmm)) else {
            return Err(format!("ch{ch} の値がおかしいです（利得が 0.5〜2 の外）"));
        };
        c.da[ch] = da;
        c.ad[ch] = adl;
    }
    for ch in 0..2 {
        rep.info(format!(
            "ch{ch}: DA {:.5}×公称{:+.2} mV、AD {:.5}×読み{:+.2} mV",
            c.da[ch].0,
            c.da[ch].1 * 1e3,
            c.ad[ch].0,
            c.ad[ch].1 * 1e3
        ));
    }
    dev.hello()?;
    // the device writes its flash only while idle
    dev.send(HostMsg::Stop)?;
    dev.pump(Duration::from_millis(100));
    for ch in 0..2u8 {
        dev.send(HostMsg::SetDa { ch, value: 0 })?;
    }
    dev.send(HostMsg::SetCal(c.to_device()))?;
    dev.pump(Duration::from_millis(1500));
    let back = dev.hello()?.cal;
    rep.check(back == Some(c.to_device()), format!("ボードから読み戻した校正値が一致: {}", back.is_some()));
    Ok(())
}

fn cmd_da_sine(dev: &mut Dev, opts: &Opts) -> Result<(), String> {
    let ch = da_channel(opts)?;
    let freq: f64 = opts.num("--freq", 1.0)?;
    let secs: f64 = opts.num("--secs", 10.0)?;
    let amp: f64 = opts.num("--amp", 1.2)?;
    let offset: f64 = opts.num("--offset", 1.65)?;
    println!("DA{ch}: {offset} ± {amp} V, {freq} Hz を {secs} 秒（PC から 5ms ごとに更新。速い波形は出せません）");
    let t0 = Instant::now();
    while t0.elapsed().as_secs_f64() < secs {
        let t = t0.elapsed().as_secs_f64();
        set_da(dev, ch, offset + amp * (2.0 * std::f64::consts::PI * freq * t).sin())?;
        dev.pump(Duration::from_millis(5));
    }
    set_da(dev, ch, offset)?;
    dev.pump(Duration::from_millis(50));
    println!("終了（{offset} V で保持）");
    Ok(())
}

// ---- main -------------------------------------------------------------------------------------

fn run() -> Result<Report, String> {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let demo = args.iter().any(|a| a == "--demo");
    args.retain(|a| a != "--demo");
    let port = match args.iter().position(|a| a == "--port") {
        Some(i) if i + 1 < args.len() => {
            let p = args.remove(i + 1);
            args.remove(i);
            Some(p)
        }
        Some(_) => return Err("--port の後にポート名を指定してください".into()),
        None => None,
    };
    let Some(cmd) = (!args.is_empty()).then(|| args.remove(0)) else {
        println!("{USAGE}");
        return Ok(Report::default());
    };
    let opts = Opts(args);
    let mut rep = Report::default();

    if cmd == "ports" {
        for p in list_ports() {
            println!("{}{}", p.label, if p.is_shrike { "  ← Shrike" } else { "" });
        }
        return Ok(rep);
    }
    if matches!(cmd.as_str(), "help" | "-h" | "--help") {
        println!("{USAGE}");
        return Ok(rep);
    }

    let mut dev = Dev::open(port.as_deref(), demo)?;
    match cmd.as_str() {
        "info" => cmd_info(&mut dev, &mut rep)?,
        "loopback" => {
            dev.hello()?;
            cmd_loopback(&mut dev, &mut rep, &opts)?
        }
        "capture" => {
            dev.hello()?;
            cmd_capture(&mut dev, &mut rep, &opts)?
        }
        "trigger" => {
            dev.hello()?;
            cmd_trigger(&mut dev, &mut rep, &opts)?
        }
        "proto" => {
            dev.hello()?;
            cmd_proto(&mut dev, &mut rep)?
        }
        "freq" | "step" | "noise" | "xtalk" | "linearity" | "resolution" | "analog" => {
            let info = dev.hello()?;
            // the board's calibration, as the GUI uses it: DA volts → code and AD reading → volts
            // (--no-cal: the nominal conversion, i.e. the uncalibrated board)
            match (info.cal, opts.flag("--no-cal")) {
                (Some(c), false) => {
                    let c = replyzer_app::capture::Calibration::from_device(&c);
                    replyzer_app::capture::set_calibration(c);
                    rep.info(format!(
                        "ボードの校正値で測ります: AD0 {:.5}×{:+.2} mV、AD1 {:.5}×{:+.2} mV、DA0 {:.5}×{:+.2} mV、DA1 {:.5}×{:+.2} mV",
                        c.ad[0].0, c.ad[0].1 * 1e3, c.ad[1].0, c.ad[1].1 * 1e3, c.da[0].0, c.da[0].1 * 1e3, c.da[1].0, c.da[1].1 * 1e3
                    ));
                }
                (None, false) => rep.warn("ボードに校正値がありません: 校正前の値です"),
                (_, true) => rep.info("--no-cal: 校正値を使わずに測ります（校正前の値）"),
            }
            let c = cmd.as_str();
            if matches!(c, "freq" | "analog") {
                analog::cmd_freq(&mut dev, &mut rep, &opts)?;
            }
            if matches!(c, "step" | "analog") {
                analog::cmd_step(&mut dev, &mut rep, &opts)?;
            }
            if matches!(c, "noise" | "analog") {
                analog::cmd_noise(&mut dev, &mut rep, &opts)?;
            }
            if matches!(c, "xtalk" | "analog") {
                analog::cmd_xtalk(&mut dev, &mut rep, &opts)?;
            }
            if matches!(c, "linearity" | "analog") {
                analog::cmd_linearity(&mut dev, &mut rep, &opts)?;
            }
            if matches!(c, "resolution" | "analog") {
                analog::cmd_resolution(&mut dev, &mut rep, &opts)?;
            }
        }
        "da" => cmd_da(&mut dev, &opts)?,
        "da-steps" => cmd_da_steps(&mut dev, &opts)?,
        "da-sine" => cmd_da_sine(&mut dev, &opts)?,
        "cal-set" => cmd_cal_set(&mut dev, &opts)?,
        "cal-save" => cmd_cal_save(&mut dev, &mut rep, &opts)?,
        "all" => {
            cmd_info(&mut dev, &mut rep)?;
            cmd_loopback(&mut dev, &mut rep, &opts)?;
            cmd_trigger(&mut dev, &mut rep, &opts)?;
            cmd_proto(&mut dev, &mut rep)?;
            cmd_capture(&mut dev, &mut rep, &Opts(vec!["--secs".into(), "3".into()]))?;
        }
        other => return Err(format!("不明なコマンド: {other}\n\n{USAGE}")),
    }
    Ok(rep)
}

fn main() -> ExitCode {
    match run() {
        Ok(rep) if rep.fails == 0 && rep.warns == 0 => ExitCode::SUCCESS,
        Ok(rep) => {
            println!("\n結果: FAIL {} 件 / WARN {} 件", rep.fails, rep.warns);
            if rep.fails > 0 { ExitCode::FAILURE } else { ExitCode::SUCCESS }
        }
        Err(e) => {
            eprintln!("エラー: {e}");
            ExitCode::from(2)
        }
    }
}
