//! Analog tests for `replyzer-test` with DA0 → AD0 and DA1 → AD1 wired (J2 jumpers or JP1/JP2):
//! frequency response, step response, noise, crosstalk and DC linearity.
//!
//! Every test captures AD (10 kS/s) and drives the DA from the device (SetDa / the DDS function
//! generator), so the DA timing is exact. The model the results are compared with is the board as
//! designed (Design_Review.md §4b/§4c):
//! DA: a sample is latched at the CS rising edge of its first frame (0.647 frame after the CS fall)
//! and held for ANALOG_DECIM frames (ZOH, 100 µs), RC 10 kΩ / 10 nF. AD: RC 10 kΩ / 1 nF, each
//! sample the average of ANALOG_DECIM triangles (sinc²) over two 20 µs windows, centred on the
//! sample time stamp.

use std::f64::consts::PI;
use std::time::Duration;

// AD and DA go through the calibration in use (the board's, or none with --no-cal)
use replyzer_app::capture::{ad_volts, calibration, da_code};
use replyzer_app::fgen::{FgSettings, Shape};
use replyzer_protocol::BASE_TICK_HZ;
use replyzer_protocol::analog::{ANALOG_DECIM, ANALOG_HZ, FRAME_HZ};
use replyzer_protocol::msg::{CaptureConfig, HostMsg};

use super::{Dev, Opts, Report, set_da};

/// Frame period (s).
const T: f64 = 1.0 / FRAME_HZ as f64;
/// Sample period of AD and DA (s).
const S: f64 = 1.0 / ANALOG_HZ as f64;
/// Frames per sample.
const D: f64 = ANALOG_DECIM as f64;
/// The DAC value of a frame takes effect at its CS rising edge: 647 of the 1000 PIO cycles after the
/// CS falling edge (`pio_spi_frame.pio`), which is the frame's tick.
const DA_LATCH: f64 = 0.647;
const DA_TAU: f64 = 10e3 * 10e-9;
const AD_TAU: f64 = 10e3 * 1e-9;
const FULL_SCALE: f64 = 3.3;

// ---- small math helpers ------------------------------------------------------------------------

type Cx = (f64, f64);

fn cmul(a: Cx, b: Cx) -> Cx {
    (a.0 * b.0 - a.1 * b.1, a.0 * b.1 + a.1 * b.0)
}

fn sinc(x: f64) -> f64 {
    if x.abs() < 1e-12 { 1.0 } else { (PI * x).sin() / (PI * x) }
}

/// First-order low pass 1 / (1 + j 2π f τ).
fn rc(f: f64, tau: f64) -> Cx {
    let x = 2.0 * PI * f * tau;
    let d = 1.0 + x * x;
    (1.0 / d, -x / d)
}

/// Complex response from the DA sample sequence to the AD sample sequence (both time-stamped on the
/// frame grid), including the images of the DA hold that fold back into the AD sampling.
fn model(f: f64) -> Cx {
    let fs = ANALOG_HZ as f64;
    let mut s = (0.0, 0.0);
    for k in -300i32..=300 {
        let g = f + k as f64 * fs;
        // DA hold over one sample, AD sinc² per frame averaged over D frames (a Dirichlet kernel)
        let avg = if (g * T).fract().abs() < 1e-12 { 1.0 } else { (PI * g * S).sin() / (D * (PI * g * T).sin()) };
        let mag = sinc(g * S) * sinc(g * T).powi(2) * avg;
        let ph = -2.0 * PI * g * (DA_LATCH * T + 0.5 * S);
        let z = cmul(cmul((mag * ph.cos(), mag * ph.sin()), rc(g, DA_TAU)), rc(g, AD_TAU));
        s = (s.0 + z.0, s.1 + z.1);
    }
    s
}

fn wrap_pi(x: f64) -> f64 {
    (x + PI).rem_euclid(2.0 * PI) - PI
}

fn mean(v: &[f64]) -> f64 {
    v.iter().sum::<f64>() / v.len().max(1) as f64
}

fn median(v: &[f64]) -> f64 {
    let mut s = v.to_vec();
    s.sort_by(f64::total_cmp);
    match s.len() {
        0 => f64::NAN,
        n if n % 2 == 1 => s[n / 2],
        n => (s[n / 2 - 1] + s[n / 2]) / 2.0,
    }
}

fn std_dev(v: &[f64]) -> f64 {
    let m = mean(v);
    (v.iter().map(|x| (x - m).powi(2)).sum::<f64>() / v.len().max(2) as f64).sqrt()
}

struct Fit {
    amp: f64,
    /// y = amp·sin(ωt + phase) + DC
    phase: f64,
    resid_rms: f64,
}

/// Least squares fit of sin/cos/DC at a known frequency.
fn fit_sine(t: &[f64], y: &[f64], f: f64) -> Option<Fit> {
    if t.len() < 8 {
        return None;
    }
    let w = 2.0 * PI * f;
    let mut a = [[0.0f64; 4]; 3];
    for (&ti, &yi) in t.iter().zip(y) {
        let b = [(w * ti).sin(), (w * ti).cos(), 1.0];
        for r in 0..3 {
            for c in 0..3 {
                a[r][c] += b[r] * b[c];
            }
            a[r][3] += b[r] * yi;
        }
    }
    // Gaussian elimination with partial pivoting
    for c in 0..3 {
        let p = (c..3).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))?;
        a.swap(c, p);
        if a[c][c].abs() < 1e-12 {
            return None;
        }
        for r in 0..3 {
            if r != c {
                let k = a[r][c] / a[c][c];
                for cc in c..4 {
                    a[r][cc] -= k * a[c][cc];
                }
            }
        }
    }
    let (s, co, dc) = (a[0][3] / a[0][0], a[1][3] / a[1][1], a[2][3] / a[2][2]);
    let resid = t.iter().zip(y).map(|(&ti, &yi)| (yi - s * (w * ti).sin() - co * (w * ti).cos() - dc).powi(2)).sum::<f64>();
    Some(Fit { amp: s.hypot(co), phase: co.atan2(s), resid_rms: (resid / t.len() as f64).sqrt() })
}

/// In-place radix-2 FFT (length must be a power of two).
fn fft(re: &mut [f64], im: &mut [f64]) {
    let n = re.len();
    let mut j = 0;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let ang = -2.0 * PI / len as f64;
        for start in (0..n).step_by(len) {
            for k in 0..len / 2 {
                let (wr, wi) = ((ang * k as f64).cos(), (ang * k as f64).sin());
                let (a, b) = (start + k, start + k + len / 2);
                let (xr, xi) = (re[b] * wr - im[b] * wi, re[b] * wi + im[b] * wr);
                re[b] = re[a] - xr;
                im[b] = im[a] - xi;
                re[a] += xr;
                im[a] += xi;
            }
        }
        len <<= 1;
    }
}

/// Averaged (Welch, Hann, no overlap) amplitude spectrum: peak amplitude of a sine in each bin (V).
fn spectrum(y: &[f64], n: usize) -> Vec<f64> {
    let win: Vec<f64> = (0..n).map(|i| 0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()).collect();
    let wsum: f64 = win.iter().sum();
    let mut acc = vec![0.0f64; n / 2];
    let mut blocks = 0;
    for chunk in y.chunks_exact(n) {
        let m = mean(chunk);
        let mut re: Vec<f64> = chunk.iter().zip(&win).map(|(x, w)| (x - m) * w).collect();
        let mut im = vec![0.0; n];
        fft(&mut re, &mut im);
        for k in 0..n / 2 {
            acc[k] += re[k] * re[k] + im[k] * im[k];
        }
        blocks += 1;
    }
    acc.iter().map(|p| 2.0 * (p / blocks.max(1) as f64).sqrt() / wsum).collect()
}

// ---- device helpers ----------------------------------------------------------------------------

/// Fast DI mode has no AD/DA.
fn no_analog(dev: &Dev, rep: &mut Report) -> bool {
    let fast = dev.rec.info.is_some_and(|i| i.mode & replyzer_protocol::msg::mode::FAST_DI != 0);
    if fast {
        rep.fail("高速 DI モード（MODE0 = ON）では AD/DA が使えません。MODE0 を OFF にして再起動してください");
    }
    fast
}

/// Starts a capture with AD. Returns (tick_hz, sample period in ticks).
fn start_ad(dev: &mut Dev) -> Result<(u32, u64), String> {
    let want = BASE_TICK_HZ / ANALOG_HZ;
    let (tick_hz, period) = dev.start(CaptureConfig { tick_div: 1, analog: true })?;
    if period != want {
        return Err(format!("AD 周期が {period} tick になりました（期待 {want}）"));
    }
    Ok((tick_hz, period as u64))
}

/// Stops the capture and checks that no AD sample was lost.
fn stop_checked(dev: &mut Dev, rep: &mut Report, period: u64) -> Result<(), String> {
    dev.stop()?;
    let st = dev.status()?;
    let gaps = dev.rec.analog.windows(2).filter(|w| w[1].0 - w[0].0 != period).count();
    if st.dropped_analog > 0 || gaps > 0 {
        rep.warn(format!("AD の取りこぼし {} フレーム / 時刻の飛び {gaps} 件（結果が不正確な可能性）", st.dropped_analog));
    }
    Ok(())
}

/// AD `ch` samples with tick in `from..to`: (tick, volts).
fn ad_range(dev: &Dev, ch: usize, from: u64, to: u64) -> Vec<(u64, f64)> {
    let a = &dev.rec.analog;
    let i = a.partition_point(|s| s.0 < from);
    a[i..].iter().take_while(|s| s.0 < to).map(|s| (s.0, ad_volts(ch, s.1[ch]))).collect()
}

fn channels(opts: &Opts) -> Result<Vec<usize>, String> {
    match opts.get("--ch") {
        None | Some("both") => Ok(vec![0, 1]),
        Some("0") => Ok(vec![0]),
        Some("1") => Ok(vec![1]),
        Some(s) => Err(format!("--ch は 0 / 1 / both: {s}")),
    }
}

fn list(opts: &Opts, name: &str, default: &[f64]) -> Result<Vec<f64>, String> {
    match opts.get(name) {
        None => Ok(default.to_vec()),
        Some(s) => s.split(',').map(|v| v.trim().parse().map_err(|_| format!("{name} の値が不正です: {v}"))).collect(),
    }
}

fn sine(f: f64, amp: f64, offset: f64) -> FgSettings {
    FgSettings { shape: Shape::Sine, freq_hz: f, amp_v: amp, offset_v: offset, ..Default::default() }
}

/// Loads a sine into DA `ch` and starts it (the DA hold value must be set beforehand).
fn run_sine(dev: &mut Dev, ch: usize, s: &FgSettings) -> Result<(), String> {
    let (msgs, _) = s.messages(ch as u8);
    for m in msgs {
        dev.send(m)?;
    }
    dev.send(HostMsg::Wave { ch: ch as u8, on: true })
}

/// Runs sines on `chans` for `settle` + `meas` seconds and returns, per channel, the wave start tick.
fn capture_sine(
    dev: &mut Dev,
    rep: &mut Report,
    chans: &[usize],
    s: &FgSettings,
    hold: [f64; 2],
    secs: f64,
) -> Result<(u32, [Option<u64>; 2]), String> {
    let (tick_hz, period) = start_ad(dev)?;
    for ch in 0..2 {
        set_da(dev, ch, hold[ch])?;
    }
    for &ch in chans {
        run_sine(dev, ch, s)?;
    }
    dev.pump(Duration::from_secs_f64(secs + 0.03));
    for &ch in chans {
        dev.send(HostMsg::Wave { ch: ch as u8, on: false })?;
    }
    stop_checked(dev, rep, period)?;
    let mut start = [None; 2];
    for &ch in chans {
        start[ch] = dev.rec.wave.iter().find(|w| w.1 as usize == ch && w.2).map(|w| w.0);
        if start[ch].is_none() {
            rep.fail(format!("DA{ch} の波形開始（WaveEvent）が来ませんでした"));
        }
    }
    Ok((tick_hz, start))
}

/// Fits AD `ch` at `f` over `settle..settle+meas` seconds after `t0`.
fn fit_ad(dev: &Dev, ch: usize, t0: u64, tick_hz: u32, f: f64, settle: f64, meas: f64) -> Option<Fit> {
    let from = t0 + (settle * tick_hz as f64) as u64;
    let to = from + (meas * tick_hz as f64) as u64;
    let s = ad_range(dev, ch, from, to);
    let t: Vec<f64> = s.iter().map(|x| (x.0 - t0) as f64 / tick_hz as f64).collect();
    let y: Vec<f64> = s.iter().map(|x| x.1).collect();
    fit_sine(&t, &y, f)
}

// ---- freq --------------------------------------------------------------------------------------

const FREQS: [f64; 11] = [20.0, 50.0, 100.0, 200.0, 500.0, 1000.0, 1500.0, 2000.0, 3000.0, 4000.0, 4500.0];

pub fn cmd_freq(dev: &mut Dev, rep: &mut Report, opts: &Opts) -> Result<(), String> {
    println!("\n== freq: 周波数特性（DA → AD）==");
    if no_analog(dev, rep) {
        return Ok(());
    }
    let chans = channels(opts)?;
    let amp: f64 = opts.num("--amp", 1.2)?;
    let offset: f64 = opts.num("--offset", 1.65)?;
    let freqs = list(opts, "--freqs", &FREQS)?;
    rep.info(format!("DA に {offset} ± {amp} V の正弦波（関数発生器、10 kS/s）を出し、AD を 10 kS/s で取り込んで正弦波を当てはめます"));
    rep.info("モデル = DA の 0 次ホールドと RC（1.59 kHz）+ AD の RC（15.9 kHz）と sinc²、DA の折り返し像を含む");
    println!(
        "  {:>8}  {:>2}  {:>8} {:>8} {:>6}  {:>8} {:>8}  {:>8}  {:>6}",
        "周波数Hz", "ch", "利得dB", "モデルdB", "差dB", "位相°", "モデル°", "遅れµs", "SINAD"
    );
    // (f, ch, gain_db, model_db)
    let mut res: Vec<(f64, usize, f64, f64)> = Vec::new();
    for &f in &freqs {
        if f <= 0.0 || f >= ANALOG_HZ as f64 / 2.0 {
            rep.warn(format!("{f} Hz は 0 〜 {} Hz の範囲外なので省きます", ANALOG_HZ / 2));
            continue;
        }
        let s = sine(f, amp, offset);
        let fa = s.actual_freq();
        let settle = 0.02;
        let meas = (20.0 / fa).max(0.2);
        let (tick_hz, start) = capture_sine(dev, rep, &chans, &s, [offset; 2], settle + meas)?;
        let m = model(fa);
        let (m_db, m_ph) = (20.0 * m.0.hypot(m.1).log10(), m.1.atan2(m.0));
        for &ch in &chans {
            let Some(t0) = start[ch] else { continue };
            let Some(fit) = fit_ad(dev, ch, t0, tick_hz, fa, settle, meas) else {
                rep.fail(format!("{fa:.1} Hz AD{ch}: サンプルが足りません"));
                continue;
            };
            let g = 20.0 * (fit.amp / amp).log10();
            let dph = wrap_pi(fit.phase - m_ph);
            let delay_us = -dph / (2.0 * PI * fa) * 1e6;
            let sinad = 20.0 * ((fit.amp / 2f64.sqrt()) / fit.resid_rms).log10();
            println!(
                "  {fa:>8.1}  {ch:>2}  {g:>8.2} {m_db:>8.2} {:>+6.2}  {:>8.1} {:>8.1}  {delay_us:>+8.1}  {sinad:>5.1}dB",
                g - m_db,
                fit.phase.to_degrees(),
                m_ph.to_degrees()
            );
            res.push((fa, ch, g, m_db));
        }
    }
    // -3 dB points (relative to the lowest frequency) and agreement with the model
    for &ch in &chans {
        let r: Vec<&(f64, usize, f64, f64)> = res.iter().filter(|x| x.1 == ch).collect();
        let Some(first) = r.first() else { continue };
        let cross = |sel: fn(&(f64, usize, f64, f64)) -> f64| -> Option<f64> {
            let g0 = sel(first);
            r.windows(2).find(|w| sel(w[0]) - g0 > -3.0 && sel(w[1]) - g0 <= -3.0).map(|w| {
                let (a, b) = (sel(w[0]) - g0 + 3.0, sel(w[1]) - g0 + 3.0);
                let x = a / (a - b);
                (w[0].0.ln() + x * (w[1].0.ln() - w[0].0.ln())).exp()
            })
        };
        let (fm, fmod) = (cross(|x| x.2), cross(|x| x.3));
        rep.info(format!(
            "ch{ch}: 低域の利得 {:+.2} dB、−3 dB 点 {}（モデル {}）",
            first.2,
            fm.map_or("—".into(), |f| format!("{f:.0} Hz")),
            fmod.map_or("—".into(), |f| format!("{f:.0} Hz"))
        ));
        let worst = r.iter().filter(|x| x.0 <= 5000.0).map(|x| (x.2 - first.2) - (x.3 - first.3)).fold(0.0f64, |a, d| if d.abs() > a.abs() { d } else { a });
        let msg = format!("ch{ch}: 5 kHz 以下でモデルとの差（低域で合わせた後）最大 {worst:+.2} dB");
        if worst.abs() <= 0.5 { rep.ok(msg) } else { rep.warn(msg) }
    }
    set_da(dev, 0, 0.0)?;
    set_da(dev, 1, 0.0)?;
    Ok(())
}

// ---- step --------------------------------------------------------------------------------------

#[derive(Default, Clone, Copy)]
struct StepMetrics {
    t10: f64,
    t90: f64,
    settle_1pct: f64,
    settle_01pct: f64,
    overshoot_pct: f64,
}

/// `s`: (time after the DA event in s, volts) from before the step until the end of the hold.
fn step_metrics(s: &[(f64, f64)], v0: f64, v1: f64) -> Option<StepMetrics> {
    let d = v1 - v0;
    if d.abs() < 1e-3 {
        return None;
    }
    let norm: Vec<(f64, f64)> = s.iter().map(|&(t, v)| (t, (v - v0) / d)).collect();
    let cross = |lv: f64| -> Option<f64> {
        norm.windows(2).find(|w| w[0].1 < lv && w[1].1 >= lv && w[1].0 >= 0.0).map(|w| {
            let x = (lv - w[0].1) / (w[1].1 - w[0].1);
            w[0].0 + x * (w[1].0 - w[0].0)
        })
    };
    // settling: the sample after the last one outside the band
    let settle = |v: &[(f64, f64)], tol: f64| -> f64 {
        let last = v.iter().rposition(|&(t, x)| t >= 0.0 && (x - 1.0).abs() > tol);
        last.and_then(|i| v.get(i + 1)).map_or(0.0, |x| x.0)
    };
    // 0.1 %: 3-sample moving average (300 µs at 10 kS/s) so that a single noise sample does not decide it
    let smooth: Vec<(f64, f64)> = norm.windows(3).map(|w| (w[1].0, w.iter().map(|x| x.1).sum::<f64>() / 3.0)).collect();
    Some(StepMetrics {
        t10: cross(0.1)?,
        t90: cross(0.9)?,
        settle_1pct: settle(&norm, 0.01),
        settle_01pct: settle(&smooth, 0.001),
        overshoot_pct: norm.iter().filter(|x| x.0 >= 0.0).map(|x| x.1 - 1.0).fold(0.0, f64::max) * 100.0,
    })
}

/// Model step response on the AD sample grid (time 0 = tick of the DA frame).
fn model_step(hold: f64) -> Vec<(f64, f64)> {
    let (t1, t2) = (DA_TAU, AD_TAU);
    let start = DA_LATCH * T;
    // two cascaded first-order sections
    let v = |t: f64| -> f64 {
        let t = t - start;
        if t <= 0.0 { 0.0 } else { 1.0 - (t1 * (-t / t1).exp() - t2 * (-t / t2).exp()) / (t1 - t2) }
    };
    let n = (hold / S) as i64;
    (-2..n)
        .map(|k| {
            let tc = k as f64 * S;
            // D frames centred on tc, each a triangle weight over its centre ± T
            let m = 50;
            let (mut acc, mut wsum) = (0.0, 0.0);
            for j in 0..ANALOG_DECIM {
                let c = tc + (j as f64 - (D - 1.0) / 2.0) * T;
                for i in 0..=2 * m {
                    let u = (i as f64 - m as f64) / m as f64;
                    let w = 1.0 - u.abs();
                    acc += w * v(c + u * T);
                    wsum += w;
                }
            }
            (tc, acc / wsum)
        })
        .collect()
}

pub fn cmd_step(dev: &mut Dev, rep: &mut Report, opts: &Opts) -> Result<(), String> {
    println!("\n== step: ステップ応答（DA → AD）==");
    if no_analog(dev, rep) {
        return Ok(());
    }
    let chans = channels(opts)?;
    let lo: f64 = opts.num("--lo", 0.5)?;
    let hi: f64 = opts.num("--hi", 2.8)?;
    let count: usize = opts.num("--count", 10)?;
    let hold = 0.02;
    rep.info(format!("DA を {lo} V ↔ {hi} V で {count} 回切り替え、AD（10 kS/s）で応答を見ます。時刻は DA のフレームの tick から"));

    let (tick_hz, period) = start_ad(dev)?;
    for &ch in &chans {
        set_da(dev, ch, lo)?;
    }
    dev.pump(Duration::from_millis(50));
    for _ in 0..count {
        for &ch in &chans {
            set_da(dev, ch, hi)?;
        }
        dev.pump(Duration::from_secs_f64(hold));
        for &ch in &chans {
            set_da(dev, ch, lo)?;
        }
        dev.pump(Duration::from_secs_f64(hold));
    }
    dev.pump(Duration::from_millis(10));
    stop_checked(dev, rep, period)?;

    let ms = |x: f64| x * 1e3;
    let model = model_step(hold);
    let mm = step_metrics(&model, 0.0, 1.0).unwrap_or_default();
    println!("  {:<14} {:>8} {:>8} {:>9} {:>10} {:>9} {:>4}", "", "10→90%", "10%到達", "1%整定", "0.1%整定", "行き過ぎ", "回数");
    println!(
        "  {:<14} {:>6.3}ms {:>6.3}ms {:>7.3}ms {:>8.3}ms {:>8.2}%",
        "モデル",
        ms(mm.t90 - mm.t10),
        ms(mm.t10),
        ms(mm.settle_1pct),
        ms(mm.settle_01pct),
        mm.overshoot_pct
    );
    let ev = dev.rec.da_ev.clone();
    for &ch in &chans {
        let (raw_lo, raw_hi) = (da_code(ch, lo), da_code(ch, hi));
        for rising in [true, false] {
            let mut all: Vec<StepMetrics> = Vec::new();
            for w in ev.windows(2) {
                let (prev, cur) = (w[0].1[ch], w[1].1[ch]);
                let want = if rising { (raw_lo, raw_hi) } else { (raw_hi, raw_lo) };
                if (prev, cur) != want {
                    continue;
                }
                let t = w[1].0;
                let tick = |s: f64| (s * tick_hz as f64) as u64;
                let pre = ad_range(dev, ch, t.saturating_sub(tick(0.002)), t);
                let post = ad_range(dev, ch, t.saturating_sub(tick(0.0005)), t + tick(hold - 0.001));
                let tail = ad_range(dev, ch, t + tick(hold - 0.006), t + tick(hold - 0.001));
                // 2 ms and 5 ms at 10 kS/s: 20 and 50 samples
                if pre.len() < 15 || tail.len() < 40 {
                    continue;
                }
                let v0 = mean(&pre.iter().map(|x| x.1).collect::<Vec<_>>());
                let v1 = mean(&tail.iter().map(|x| x.1).collect::<Vec<_>>());
                let s: Vec<(f64, f64)> = post.iter().map(|x| ((x.0 as f64 - t as f64) / tick_hz as f64, x.1)).collect();
                if let Some(m) = step_metrics(&s, v0, v1) {
                    all.push(m);
                }
            }
            if all.is_empty() {
                rep.fail(format!("AD{ch} の{}ステップが測れません", if rising { "上り" } else { "下り" }));
                continue;
            }
            let avg = |f: fn(&StepMetrics) -> f64| all.iter().map(f).sum::<f64>() / all.len() as f64;
            println!(
                "  {:<14} {:>6.3}ms {:>6.3}ms {:>7.3}ms {:>8.3}ms {:>8.2}% {:>4}",
                format!("AD{ch} {}", if rising { "上り" } else { "下り" }),
                ms(avg(|m| m.t90 - m.t10)),
                ms(avg(|m| m.t10)),
                ms(avg(|m| m.settle_1pct)),
                ms(avg(|m| m.settle_01pct)),
                avg(|m| m.overshoot_pct),
                all.len()
            );
            let rise = avg(|m| m.t90 - m.t10);
            let model_rise = mm.t90 - mm.t10;
            let msg = format!(
                "AD{ch} {}: 10→90% {:.3} ms（モデル比 {:+.0}%）",
                if rising { "上り" } else { "下り" },
                ms(rise),
                (rise / model_rise - 1.0) * 100.0
            );
            if (rise / model_rise - 1.0).abs() <= 0.15 { rep.ok(msg) } else { rep.warn(msg) }
        }
    }
    for &ch in &chans {
        set_da(dev, ch, 0.0)?;
    }
    Ok(())
}

// ---- noise -------------------------------------------------------------------------------------

pub fn cmd_noise(dev: &mut Dev, rep: &mut Report, opts: &Opts) -> Result<(), String> {
    println!("\n== noise: ノイズ（DA を一定にして AD を読む）==");
    if no_analog(dev, rep) {
        return Ok(());
    }
    let chans = channels(opts)?;
    let levels = list(opts, "--levels", &[0.5, 1.65, 2.8])?;
    let secs: f64 = opts.num("--secs", 2.0)?;
    rep.info(format!("各電圧で {secs} 秒取り込みます（10 kS/s）。DA の雑音・リップルも含んだ値です。1 LSB12 = 0.81 mV"));
    println!(
        "  {:>6}  {:>2}  {:>8}  {:>8}  {:>8}  {:>9}  {:>5}  {}",
        "DA V", "ch", "平均 V", "σ mV", "p-p mV", "σ(10平均)", "ENOB", "大きい成分（周波数: 振幅）"
    );
    for &v in &levels {
        let (tick_hz, period) = start_ad(dev)?;
        for &ch in &chans {
            set_da(dev, ch, v)?;
        }
        dev.pump(Duration::from_secs_f64(0.05 + secs + 0.01));
        stop_checked(dev, rep, period)?;
        let t0 = dev.rec.da_ev.last().map_or(0, |e| e.0) + (0.05 * tick_hz as f64) as u64;
        for &ch in &chans {
            let y: Vec<f64> = ad_range(dev, ch, t0, u64::MAX).iter().map(|x| x.1).collect();
            if y.len() < 4096 {
                rep.fail(format!("AD{ch} のサンプルが足りません（{} 件）", y.len()));
                continue;
            }
            let sd = std_dev(&y);
            let (mn, mx) = y.iter().fold((f64::MAX, f64::MIN), |(a, b), &x| (a.min(x), b.max(x)));
            let avg10: Vec<f64> = y.chunks_exact(10).map(mean).collect();
            let enob = (FULL_SCALE / (sd * 12f64.sqrt())).log2();
            // largest spectral lines (local maxima), 4096-point blocks: 2.4 Hz bins
            let n = 4096;
            let sp = spectrum(&y, n);
            let mut peaks: Vec<(f64, f64)> = (3..sp.len() - 1)
                .filter(|&k| sp[k] > sp[k - 1] && sp[k] >= sp[k + 1])
                .map(|k| (k as f64 * ANALOG_HZ as f64 / n as f64, sp[k]))
                .collect();
            peaks.sort_by(|a, b| b.1.total_cmp(&a.1));
            let floor = {
                let mut s = sp[3..].to_vec();
                s.sort_by(f64::total_cmp);
                s[s.len() / 2]
            };
            let tones: Vec<String> = peaks
                .iter()
                .take(3)
                .filter(|p| p.1 > 4.0 * floor)
                .map(|p| format!("{:.0} Hz: {:.2} mV", p.0, p.1 * 1e3))
                .collect();
            println!(
                "  {v:>6.3}  {ch:>2}  {:>8.4}  {:>8.3}  {:>8.2}  {:>7.3}mV  {enob:>5.1}  {}",
                mean(&y),
                sd * 1e3,
                (mx - mn) * 1e3,
                std_dev(&avg10) * 1e3,
                if tones.is_empty() { "目立つ成分なし".into() } else { tones.join(", ") }
            );
            let msg = format!("AD{ch} @ {v:.2} V: σ {:.2} mV（ENOB {enob:.1} bit）", sd * 1e3);
            if sd <= 2.0e-3 { rep.ok(msg) } else { rep.warn(msg) }
        }
    }
    rep.info("σ(10平均) が σ の約 1/3（= 1/√10）なら白色雑音、それより下がらなければ低い周波数の成分（ハム・アイドルトーン）が主です");
    for &ch in &chans {
        set_da(dev, ch, 0.0)?;
    }
    Ok(())
}

// ---- resolution --------------------------------------------------------------------------------

/// One volt step of the 16-bit DA / AD code.
const LSB16: f64 = FULL_SCALE / 65535.0;

pub fn cmd_resolution(dev: &mut Dev, rep: &mut Report, opts: &Opts) -> Result<(), String> {
    println!("\n== resolution: DA と AD の分解能 ==");
    if no_analog(dev, rep) {
        return Ok(());
    }
    let chans = channels(opts)?;
    let level: f64 = opts.num("--level", 1.0)?;
    let reps: usize = opts.num("--reps", 10)?;
    let seg: f64 = opts.num("--seg", 0.2)?;
    let steps: Vec<u16> = list(opts, "--steps", &[1.0, 2.0, 4.0, 8.0, 16.0, 64.0, 256.0])?.iter().map(|&k| k as u16).collect();

    // ---- DA: alternate code c0 and c0 + k; each B is compared with the mean of the A before and after it
    // per channel: the code of `level` (calibrated)
    let c0 = [da_code(0, level), da_code(1, level)];
    rep.info(format!(
        "DA: コード {:#06x} / {:#06x}（{level} V）と +k LSB16 を {seg} 秒ずつ交互に {reps} 回出し、差を AD の平均で測ります（1 LSB16 = {:.1} µV）",
        c0[0],
        c0[1],
        LSB16 * 1e6
    ));
    let (tick_hz, period) = start_ad(dev)?;
    // (k, is_b, da_ev index after the set)
    let mut marks: Vec<(u16, bool, usize)> = Vec::new();
    let set_code = |dev: &mut Dev, k: u16| -> Result<(), String> {
        for &ch in &chans {
            dev.send(HostMsg::SetDa { ch: ch as u8, value: c0[ch].saturating_add(k) })?;
        }
        Ok(())
    };
    for &k in &steps {
        for i in 0..=reps {
            for b in [false, true] {
                if b && i == reps {
                    break;
                }
                set_code(dev, if b { k } else { 0 })?;
                dev.pump(Duration::from_secs_f64(seg));
                marks.push((k, b, dev.rec.da_ev.len()));
            }
        }
    }
    stop_checked(dev, rep, period)?;
    let seg_mean = |dev: &Dev, ch: usize, n_ev: usize| -> Option<f64> {
        let t = dev.rec.da_ev.get(n_ev.checked_sub(1)?)?.0;
        let a = t + (0.01 * tick_hz as f64) as u64;
        let b = t + ((seg - 0.02) * tick_hz as f64) as u64;
        let y: Vec<f64> = ad_range(dev, ch, a, b).iter().map(|x| x.1).collect();
        (y.len() > 50).then(|| mean(&y))
    };
    println!("  {:>6}  {:>8}  {:>2}  {:>10}  {:>9}  {:>6}", "k LSB16", "期待 µV", "ch", "中央値 µV", "±(1σ) µV", "比");
    let mut jumps_total = [0usize; 2];
    for &ch in &chans {
        let mut smallest: Option<u16> = None;
        for &k in &steps {
            let segs: Vec<(bool, f64)> =
                marks.iter().filter(|m| m.0 == k).filter_map(|m| seg_mean(dev, ch, m.2).map(|v| (m.1, v))).collect();
            if opts.flag("--verbose") {
                for m in marks.iter().filter(|m| m.0 == k) {
                    let ev = m.2.checked_sub(1).and_then(|i| dev.rec.da_ev.get(i));
                    let v = seg_mean(dev, ch, m.2);
                    println!(
                        "          {} ev#{} tick {:?} 値 {:?} 平均 {:?}",
                        if m.1 { "B" } else { "A" },
                        m.2,
                        ev.map(|e| e.0),
                        ev.map(|e| e.1),
                        v.map(|x| format!("{:.1} µV", (x - level) * 1e6))
                    );
                }
            }
            let d: Vec<f64> = segs
                .windows(3)
                .filter(|w| !w[0].0 && w[1].0 && !w[2].0)
                .map(|w| w[1].1 - (w[0].1 + w[2].1) / 2.0)
                .collect();
            if d.len() < 3 {
                rep.fail(format!("AD{ch} k={k}: 区間が足りません"));
                continue;
            }
            // median and MAD: a level jump of the AD loop in one segment must not decide the result
            let med = median(&d);
            let mad = 1.4826 * median(&d.iter().map(|x| (x - med).abs()).collect::<Vec<_>>());
            let jumps = d.iter().filter(|x| (*x - med).abs() > (5.0 * mad).max(300e-6)).count();
            jumps_total[ch] += jumps;
            let (m, se) = (med, 1.253 * mad.max(1e-6) / (d.len() as f64).sqrt());
            // the true step of k codes: the DA gain of the calibration (1 without it)
            let expect = k as f64 * LSB16 * calibration().da[ch].0;
            let ratio = m / expect;
            println!(
                "  {k:>6}  {:>8.1}  {ch:>2}  {:>+10.1}  {:>9.1}  {ratio:>6.2}",
                expect * 1e6,
                m * 1e6,
                se * 1e6
            );
            if jumps > 0 || opts.flag("--verbose") {
                let all: Vec<String> = d.iter().map(|x| format!("{:+.0}", x * 1e6)).collect();
                println!("          各回の差 [{}] µV（外れ {jumps} 回）", all.join(", "));
            }
            // resolved: clearly above the measurement noise and within ±30 % of the expected step
            if smallest.is_none() && m > 3.0 * se && (0.7..=1.3).contains(&ratio) {
                smallest = Some(k);
            }
        }
        match smallest {
            Some(k) => rep.ok(format!(
                "DA{ch}: {k} LSB16（{:.0} µV、{:.1} bit 相当）の段差を設定どおりに測れました",
                k as f64 * LSB16 * 1e6,
                16.0 - (k as f64).log2()
            )),
            None => rep.warn(format!("DA{ch}: どの段差も設定どおりに測れませんでした")),
        }
        let n_diff = steps.len() * reps;
        let msg = format!(
            "AD{ch}: 同じ DA コードなのに区間の平均が 0.3 mV 以上ずれた回 {}/{n_diff}（DA を切り替えた直後に AD の読みが段になってずれる現象）",
            jumps_total[ch]
        );
        if jumps_total[ch] == 0 { rep.ok(msg) } else { rep.warn(msg) }
    }

    // ---- AD: noise of the samples (the device averages ANALOG_DECIM frames per sample)
    rep.info(format!("AD: DA を {level} V に固定し、AD（10 kS/s）の σ を測ります"));
    println!("  {:>9}  {:>5}  {:>2}  {:>9}  {:>6}  {:>6}", "レート S/s", "平均数", "ch", "σ µV", "ENOB", "件数");
    for n in [ANALOG_DECIM] {
        let (tick_hz, an_period) = dev.start(CaptureConfig { tick_div: 1, analog: true })?;
        for &ch in &chans {
            set_da(dev, ch, level)?;
        }
        let rate = tick_hz as f64 / an_period as f64;
        let secs = (300.0 / rate).max(2.0);
        dev.pump(Duration::from_secs_f64(0.05 + secs));
        stop_checked(dev, rep, an_period as u64)?;
        let t0 = dev.rec.da_ev.last().map_or(0, |e| e.0) + (0.05 * tick_hz as f64) as u64;
        for &ch in &chans {
            let y: Vec<f64> = ad_range(dev, ch, t0, u64::MAX).iter().map(|x| x.1).collect();
            if y.len() < 20 {
                rep.fail(format!("AD{ch} {rate:.0} S/s: サンプルが足りません（{} 件）", y.len()));
                continue;
            }
            let sd = std_dev(&y);
            let enob = (FULL_SCALE / (sd.max(LSB16 / 12f64.sqrt()) * 12f64.sqrt())).log2();
            println!("  {rate:>9.0}  {n:>5}  {ch:>2}  {:>9.1}  {enob:>6.1}  {:>6}", sd * 1e6, y.len());
        }
    }
    rep.info("ENOB = log2(3.3 V / (σ·√12))。DA の雑音を含みます。出力は 16 bit なので上限は 16 bit です");
    for &ch in &chans {
        set_da(dev, ch, 0.0)?;
    }
    Ok(())
}

// ---- crosstalk ---------------------------------------------------------------------------------

pub fn cmd_xtalk(dev: &mut Dev, rep: &mut Report, opts: &Opts) -> Result<(), String> {
    println!("\n== xtalk: チャンネル間の干渉 ==");
    if no_analog(dev, rep) {
        return Ok(());
    }
    let freqs = list(opts, "--freqs", &[100.0, 1000.0, 3000.0])?;
    let amp: f64 = opts.num("--amp", 1.2)?;
    let offset: f64 = opts.num("--offset", 1.65)?;
    rep.info(format!("片方の DA に {offset} ± {amp} V の正弦波、もう片方は {offset} V で一定。両方の AD で同じ周波数の成分を測ります"));
    println!("  {:>8}  {:>10}  {:>10}  {:>10}  {:>9}  {:>9}", "周波数Hz", "加える側", "振幅 mV", "漏れ µV", "干渉 dB", "検出限界");
    for src in 0..2usize {
        let vic = 1 - src;
        for &f in &freqs {
            let s = sine(f, amp, offset);
            let fa = s.actual_freq();
            let (settle, meas) = (0.02, (50.0 / fa).max(0.5));
            let (tick_hz, start) = capture_sine(dev, rep, &[src], &s, [offset; 2], settle + meas)?;
            let Some(t0) = start[src] else { continue };
            let (Some(a), Some(b)) =
                (fit_ad(dev, src, t0, tick_hz, fa, settle, meas), fit_ad(dev, vic, t0, tick_hz, fa, settle, meas))
            else {
                rep.fail(format!("{fa:.0} Hz: サンプルが足りません"));
                continue;
            };
            let n = (meas * ANALOG_HZ as f64).max(1.0);
            // amplitude a pure-noise channel would show at this frequency (≈ 2σ·√(2/N))
            let floor = 2.0 * b.resid_rms * (2.0 / n).sqrt();
            let xt = 20.0 * (b.amp / a.amp).log10();
            let lim = 20.0 * (floor / a.amp).log10();
            println!(
                "  {fa:>8.0}  {:>10}  {:>10.1}  {:>10.1}  {xt:>9.1}  {lim:>8.1}dB",
                format!("DA{src}→AD{vic}"),
                a.amp * 1e3,
                b.amp * 1e6
            );
            let msg = format!("DA{src} {fa:.0} Hz → AD{vic}: {xt:.1} dB");
            if b.amp <= floor {
                rep.ok(format!("{msg}（検出限界 {lim:.0} dB 以下）"))
            } else if xt <= -60.0 {
                rep.ok(msg)
            } else {
                rep.warn(msg)
            }
        }
    }
    set_da(dev, 0, 0.0)?;
    set_da(dev, 1, 0.0)?;
    Ok(())
}

// ---- linearity ---------------------------------------------------------------------------------

pub fn cmd_linearity(dev: &mut Dev, rep: &mut Report, opts: &Opts) -> Result<(), String> {
    println!("\n== linearity: DC 直線性（DA → AD）==");
    if no_analog(dev, rep) {
        return Ok(());
    }
    let chans = channels(opts)?;
    let from: f64 = opts.num("--from", 0.1)?;
    let to: f64 = opts.num("--to", 3.2)?;
    let step: f64 = opts.num("--step", 0.1)?;
    let (settle, avg) = (0.03, 0.05);
    let n = ((to - from) / step).round() as usize + 1;
    let levels: Vec<f64> = (0..n).map(|i| from + i as f64 * step).collect();
    rep.info(format!("DA を {from}〜{to} V で {step} V ずつ（{n} 点）出し、各点 {:.0} ms 平均します。DA と AD を合わせた誤差です", avg * 1e3));

    let (tick_hz, period) = start_ad(dev)?;
    let mut marks: Vec<(f64, usize)> = Vec::new();
    for &v in &levels {
        for &ch in &chans {
            set_da(dev, ch, v)?;
        }
        // the frame at which this level starts is the last DaEvent so far
        dev.pump(Duration::from_secs_f64(settle + avg + 0.01));
        marks.push((v, dev.rec.da_ev.len()));
    }
    stop_checked(dev, rep, period)?;

    // per level: AD averages
    let mut meas: Vec<(f64, [f64; 2])> = Vec::new();
    for &(v, n_ev) in &marks {
        let Some(&(t, _)) = dev.rec.da_ev.get(n_ev.saturating_sub(1)) else { continue };
        let a = t + (settle * tick_hz as f64) as u64;
        let b = a + (avg * tick_hz as f64) as u64;
        let mut r = [f64::NAN; 2];
        for &ch in &chans {
            let y: Vec<f64> = ad_range(dev, ch, a, b).iter().map(|x| x.1).collect();
            if y.len() > 100 {
                r[ch] = mean(&y);
            }
        }
        meas.push((v, r));
    }
    // two-point calibration at the points nearest 0.3 V and 3.0 V, and a least-squares line
    let near = |x: f64| meas.iter().min_by(|a, b| (a.0 - x).abs().total_cmp(&(b.0 - x).abs())).copied();
    let (Some(p_lo), Some(p_hi)) = (near(0.3), near(3.0)) else {
        return Err("測定点がありません".into());
    };
    let mut cal = [(1.0, 0.0); 2];
    let mut ls = [(1.0, 0.0); 2];
    for &ch in &chans {
        let g = (p_hi.1[ch] - p_lo.1[ch]) / (p_hi.0 - p_lo.0);
        cal[ch] = (g, p_lo.1[ch] - g * p_lo.0);
        let pts: Vec<(f64, f64)> = meas.iter().filter(|m| m.1[ch].is_finite()).map(|m| (m.0, m.1[ch])).collect();
        let (mx, my) = (mean(&pts.iter().map(|p| p.0).collect::<Vec<_>>()), mean(&pts.iter().map(|p| p.1).collect::<Vec<_>>()));
        let sxy: f64 = pts.iter().map(|p| (p.0 - mx) * (p.1 - my)).sum();
        let sxx: f64 = pts.iter().map(|p| (p.0 - mx).powi(2)).sum();
        let k = sxy / sxx;
        ls[ch] = (k, my - k * mx);
    }
    print!("  {:>6}", "DA V");
    for &ch in &chans {
        print!("  {:>8} {:>8} {:>8}", format!("AD{ch} V"), "誤差mV", "INL mV");
    }
    println!();
    let mut worst = [(0.0f64, 0.0f64, 0.0f64); 2]; // raw error, INL (2-point), LS residual
    for &(v, r) in &meas {
        print!("  {v:>6.3}");
        for &ch in &chans {
            let err = r[ch] - v;
            let inl = r[ch] - (cal[ch].0 * v + cal[ch].1);
            let lsr = r[ch] - (ls[ch].0 * v + ls[ch].1);
            print!("  {:>8.4} {:>+8.2} {:>+8.2}", r[ch], err * 1e3, inl * 1e3);
            let w = &mut worst[ch];
            if err.abs() > w.0.abs() {
                w.0 = err;
            }
            if inl.abs() > w.1.abs() {
                w.1 = inl;
            }
            if lsr.abs() > w.2.abs() {
                w.2 = lsr;
            }
        }
        println!();
    }
    let calibrated = calibration() != Default::default();
    for &ch in &chans {
        let (g, o) = cal[ch];
        rep.info(format!(
            "ch{ch}: 2 点（{:.2} V / {:.2} V）の利得 {g:.5}、オフセット {:+.2} mV。{}の最大誤差 {:+.1} mV",
            p_lo.0,
            p_hi.0,
            o * 1e3,
            if calibrated { "ボードの校正後" } else { "校正前" },
            worst[ch].0 * 1e3
        ));
        let msg = format!(
            "ch{ch}: 2 点で合わせた後の INL 最大 {:+.2} mV（{:.1} LSB12）、最小二乗直線からの最大 {:+.2} mV",
            worst[ch].1 * 1e3,
            worst[ch].1.abs() / (FULL_SCALE / 4096.0),
            worst[ch].2 * 1e3
        );
        if worst[ch].1.abs() <= 5e-3 { rep.ok(msg) } else { rep.warn(msg) }
    }
    for &ch in &chans {
        set_da(dev, ch, 0.0)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn model_matches_design_numbers() {
        let db = |f: f64| {
            let m = model(f);
            20.0 * m.0.hypot(m.1).log10()
        };
        // dominated by the DA RC (1.59 kHz: -3.0 dB there, -1.45 dB at 1 kHz), plus the 100 µs
        // DA hold and the 5-frame AD average (together -0.28 dB at 1 kHz, -0.71 dB at 1.59 kHz)
        assert!(db(20.0).abs() < 0.01);
        assert!((db(1000.0) + 1.73).abs() < 0.1, "{}", db(1000.0));
        assert!((db(1591.5) + 3.73).abs() < 0.1, "{}", db(1591.5));
    }

    #[test]
    fn sine_fit_recovers_amplitude_and_phase() {
        let f = 1234.5;
        let t: Vec<f64> = (0..5000).map(|i| i as f64 * T).collect();
        let y: Vec<f64> = t.iter().map(|&t| 1.65 + 0.7 * (2.0 * PI * f * t + 0.4).sin()).collect();
        let fit = fit_sine(&t, &y, f).unwrap();
        assert!((fit.amp - 0.7).abs() < 1e-9 && (fit.phase - 0.4).abs() < 1e-9 && fit.resid_rms < 1e-9);
    }

    #[test]
    fn model_step_rise_time() {
        let s = model_step(0.02);
        let m = step_metrics(&s, 0.0, 1.0).unwrap();
        // 10-90 % of the DA RC alone is 2.2 τ = 220 µs; the 100 µs AD average makes it longer
        assert!((m.t90 - m.t10 - 257e-6).abs() < 15e-6, "{}", m.t90 - m.t10);
    }

    #[test]
    fn spectrum_finds_a_tone() {
        let y: Vec<f64> = (0..8192).map(|i| 1e-3 * (2.0 * PI * 1000.0 * i as f64 * S).sin()).collect();
        let sp = spectrum(&y, 4096);
        let k = (0..sp.len()).max_by(|&a, &b| sp[a].total_cmp(&sp[b])).unwrap();
        assert!(((k as f64 * ANALOG_HZ as f64 / 4096.0) - 1000.0).abs() < 3.0);
        assert!((sp[k] - 1e-3).abs() < 0.2e-3, "{}", sp[k]);
    }
}
