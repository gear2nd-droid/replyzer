//! Timing chart widget: DI/DO digital lanes, ADC/DAC analog lanes, decoder annotation lanes.

use eframe::egui::{
    self, Align2, Color32, FontId, Painter, PointerButton, Pos2, Rect, Sense, Shape, Stroke, pos2,
    vec2,
};

use crate::capture::{AnalogSample, Capture, fmt_freq, fmt_time};
use crate::decode::{Event, Kind};
use crate::tr;

pub const LABEL_W: f32 = 120.0;
const AXIS_H: f32 = 22.0;

pub struct ViewState {
    /// Tick at the left edge of the plot.
    pub t0: f64,
    /// Ticks per pixel.
    pub tpp: f64,
    /// Keep the newest data at the right edge.
    pub follow: bool,
    /// Cursor A (left click) / B (right click), in ticks.
    pub cursor: [Option<f64>; 2],
    pub plot_width: f32,
}

impl Default for ViewState {
    fn default() -> Self {
        Self { t0: 0.0, tpp: 100.0, follow: true, cursor: [None, None], plot_width: 1000.0 }
    }
}

impl ViewState {
    pub fn fit(&mut self, cap: &Capture) {
        let span = (cap.end_tick.saturating_sub(cap.begin_tick)).max(10) as f64;
        self.t0 = cap.begin_tick as f64;
        self.tpp = span / self.plot_width.max(1.0) as f64;
        self.follow = false;
    }

    pub fn center_on(&mut self, tick: f64) {
        self.t0 = tick - self.plot_width as f64 * 0.5 * self.tpp;
        self.follow = false;
    }

    /// Zoom so that `span_ticks` fills the width, keeping the current center.
    pub fn set_span(&mut self, span_ticks: f64) {
        let center = self.t0 + self.plot_width as f64 * 0.5 * self.tpp;
        self.tpp = span_ticks / self.plot_width.max(1.0) as f64;
        self.t0 = center - self.plot_width as f64 * 0.5 * self.tpp;
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LaneKind {
    Di(u8),
    Do(u8),
    Adc(u8),
    Dac(u8),
    Decoder { slot: usize, lane: u8 },
}

pub struct Lane {
    pub kind: LaneKind,
    pub label: String,
    pub color: Color32,
}

impl Lane {
    fn height(&self) -> f32 {
        match self.kind {
            LaneKind::Di(_) | LaneKind::Do(_) => 24.0,
            // AD and DA the same height (that of DA)
            LaneKind::Adc(_) | LaneKind::Dac(_) => 60.0,
            LaneKind::Decoder { .. } => 24.0,
        }
    }
}

struct Map {
    left: f32,
    t0: f64,
    tpp: f64,
}

impl Map {
    fn x(&self, t: f64) -> f32 {
        self.left + ((t - self.t0) / self.tpp) as f32
    }
    fn t(&self, x: f32) -> f64 {
        self.t0 + (x - self.left) as f64 * self.tpp
    }
}

pub fn show(
    ui: &mut egui::Ui,
    view: &mut ViewState,
    cap: &Capture,
    lanes: &[Lane],
    decoders: &[&[Event]],
) {
    let (resp, painter) = ui.allocate_painter(ui.available_size(), Sense::click_and_drag());
    let rect = resp.rect;
    let plot = Rect::from_min_max(pos2(rect.left() + LABEL_W, rect.top() + AXIS_H), rect.max);
    let w = plot.width().max(1.0);
    view.plot_width = w;

    // ---- input ----
    let min_tpp = 0.02;
    let max_tpp = (cap.end_tick.max(1000) as f64 * 4.0) / w as f64;
    if let Some(hp) = resp.hover_pos() {
        let (scroll, zoom) = ui.input(|i| (i.smooth_scroll_delta, i.zoom_delta()));
        let mut factor = zoom as f64;
        if scroll.y != 0.0 {
            factor *= (-scroll.y as f64 * 0.003).exp();
        }
        if factor != 1.0 {
            let anchor_x = if view.follow { plot.right() } else { hp.x.max(plot.left()) };
            let m = Map { left: plot.left(), t0: view.t0, tpp: view.tpp };
            let ta = m.t(anchor_x);
            view.tpp = (view.tpp * factor).clamp(min_tpp, max_tpp.max(min_tpp));
            view.t0 = ta - (anchor_x - plot.left()) as f64 * view.tpp;
        }
        if scroll.x != 0.0 {
            view.t0 -= scroll.x as f64 * view.tpp;
            view.follow = false;
        }
    }
    if resp.dragged_by(PointerButton::Primary) {
        view.t0 -= resp.drag_delta().x as f64 * view.tpp;
        view.follow = false;
    }
    if view.follow {
        view.t0 = cap.end_tick as f64 - w as f64 * view.tpp;
    }
    let map = Map { left: plot.left(), t0: view.t0, tpp: view.tpp };
    if let Some(p) = resp.interact_pointer_pos().filter(|p| p.x >= plot.left()) {
        if resp.clicked() {
            view.cursor[0] = Some(map.t(p.x));
        } else if resp.secondary_clicked() {
            view.cursor[1] = Some(map.t(p.x));
        }
    }

    // ---- background, axis ----
    let visuals = ui.visuals();
    let bg = visuals.extreme_bg_color;
    let fg = visuals.text_color();
    let grid = visuals.widgets.noninteractive.bg_stroke.color.gamma_multiply(0.6);
    painter.rect_filled(rect, 0.0, bg);

    let hz = cap.tick_hz as f64;
    let target = 110.0 * view.tpp / hz;
    let step_s = nice_step(target);
    let step = step_s * hz;
    let t1 = map.t(plot.right());
    let mut t = (view.t0 / step).ceil() * step;
    let axis_font = FontId::monospace(11.0);
    while t <= t1 {
        let x = map.x(t);
        painter.line_segment([pos2(x, plot.top() - 4.0), pos2(x, plot.bottom())], Stroke::new(1.0, grid));
        painter.text(pos2(x + 3.0, rect.top() + 3.0), Align2::LEFT_TOP, fmt_time(t / hz), axis_font.clone(), fg);
        t += step;
    }

    // ---- lanes ----
    let mut y = plot.top();
    for (i, lane) in lanes.iter().enumerate() {
        let h = lane.height();
        let lr = Rect::from_min_size(pos2(plot.left(), y), vec2(w, h));
        if lr.top() > rect.bottom() {
            break;
        }
        if i % 2 == 1 {
            painter.rect_filled(
                Rect::from_min_max(pos2(rect.left(), lr.top()), lr.max),
                0.0,
                fg.gamma_multiply(0.03),
            );
        }
        painter.text(
            pos2(rect.left() + 6.0, lr.center().y),
            Align2::LEFT_CENTER,
            &lane.label,
            FontId::proportional(12.0),
            lane.color,
        );
        let p = painter.with_clip_rect(lr.intersect(plot));
        let end = cap.end_tick as f64;
        match lane.kind {
            LaneKind::Di(ch) => digital(&p, lr, &map, &cap.di, ch, end, lane.color),
            LaneKind::Do(ch) => digital(&p, lr, &map, &cap.do_ev, ch, end, lane.color),
            LaneKind::Adc(ch) => {
                analog(&p, lr, &map, &cap.analog, ch as usize, false, end, lane.color);
                scale_labels(&painter, rect.left(), lr, fg);
            }
            LaneKind::Dac(ch) => {
                dac(&p, lr, &map, cap, ch, end, lane.color);
                scale_labels(&painter, rect.left(), lr, fg);
            }
            LaneKind::Decoder { slot, lane: sub } => {
                if let Some(ev) = decoders.get(slot) {
                    annotations(&p, lr, &map, ev, sub, lane.color, fg);
                }
            }
        }
        y += h;
    }

    // ---- trigger fires ----
    let tcol = Color32::from_rgb(255, 140, 40);
    let a = cap.fired.partition_point(|f| (f.0 as f64) < view.t0);
    let mut last_x = f32::MIN;
    for &(t, rule) in &cap.fired[a..] {
        let x = map.x(t as f64);
        if x > plot.right() {
            break;
        }
        if x < last_x + 3.0 {
            continue; // too dense: one marker per few pixels
        }
        last_x = x;
        painter.line_segment([pos2(x, plot.top()), pos2(x, plot.bottom())], Stroke::new(1.0, tcol.gamma_multiply(0.7)));
        painter.text(pos2(x + 2.0, plot.top() + 12.0), Align2::LEFT_TOP, format!("T{rule}"), axis_font.clone(), tcol);
    }

    // ---- cursors / hover ----
    let names = ["A", "B"];
    let colors = [Color32::from_rgb(255, 220, 60), Color32::from_rgb(80, 220, 255)];
    for k in 0..2 {
        if let Some(t) = view.cursor[k] {
            let x = map.x(t);
            if x >= plot.left() && x <= plot.right() {
                painter.line_segment([pos2(x, plot.top()), pos2(x, plot.bottom())], Stroke::new(1.0, colors[k]));
                painter.text(pos2(x + 2.0, plot.top() + 1.0), Align2::LEFT_TOP, names[k], axis_font.clone(), colors[k]);
            }
        }
    }
    if let Some(hp) = resp.hover_pos().filter(|p| p.x >= plot.left()) {
        let c = fg.gamma_multiply(0.4);
        painter.line_segment([pos2(hp.x, plot.top()), pos2(hp.x, plot.bottom())], Stroke::new(1.0, c));
        let th = map.t(hp.x);
        let mut txt = fmt_time(th / hz);
        if let Some(a) = view.cursor[0] {
            txt += &format!("  (A{:+})", fmt_time((th - a) / hz));
        }
        painter.text(pos2(hp.x + 4.0, plot.bottom() - 4.0), Align2::LEFT_BOTTOM, txt, axis_font, fg);
    }

    if cap.is_empty() {
        painter.text(
            plot.center(),
            Align2::CENTER_CENTER,
            tr!("No data — connect and press \"Start\""),
            FontId::proportional(16.0),
            fg.gamma_multiply(0.5),
        );
    }
}

/// Cursor readout text for the toolbar.
pub fn cursor_text(view: &ViewState, tick_hz: u32) -> String {
    let hz = tick_hz as f64;
    match view.cursor {
        [Some(a), Some(b)] => {
            let d = (b - a).abs() / hz;
            let f = if d > 0.0 { fmt_freq(1.0 / d) } else { "-".into() };
            format!("A {}  B {}  Δ {}  1/Δ {}", fmt_time(a / hz), fmt_time(b / hz), fmt_time(d), f)
        }
        [Some(a), None] => tr!("A {a}  (right-click for B)", a = fmt_time(a / hz)),
        [None, Some(b)] => format!("B {}", fmt_time(b / hz)),
        _ => tr!("Left-click: cursor A / right-click: cursor B").into(),
    }
}

fn nice_step(raw: f64) -> f64 {
    if raw <= 0.0 || !raw.is_finite() {
        return 1.0;
    }
    let e = 10f64.powf(raw.log10().floor());
    for m in [1.0, 2.0, 5.0, 10.0] {
        if raw <= m * e {
            return m * e;
        }
    }
    10.0 * e
}

fn scale_labels(painter: &Painter, left: f32, lr: Rect, fg: Color32) {
    let f = FontId::monospace(9.0);
    let c = fg.gamma_multiply(0.6);
    painter.text(pos2(left + LABEL_W - 4.0, lr.top() + 2.0), Align2::RIGHT_TOP, "3.3V", f.clone(), c);
    painter.text(pos2(left + LABEL_W - 4.0, lr.bottom() - 2.0), Align2::RIGHT_BOTTOM, "0V", f, c);
}

#[inline]
fn bitv(levels: u8, ch: u8) -> bool {
    (levels >> ch) & 1 != 0
}

/// Records to draw for the view `t0..t1`: `recs[a]` is the level at the left edge, `recs[a + 1..b]`
/// the changes inside. Always `a < b <= recs.len()` (`recs` not empty). The first record may sit
/// exactly at `t1` (just after a capture starts, its tick and the end are both 0): then `b = a + 1`.
fn digital_range(recs: &[(u64, u8)], t0: f64, t1: f64) -> (usize, usize) {
    let a = recs.partition_point(|r| (r.0 as f64) <= t0).saturating_sub(1);
    let b = recs.partition_point(|r| (r.0 as f64) < t1).max(a + 1);
    (a, b)
}

fn digital(p: &Painter, lr: Rect, m: &Map, recs: &[(u64, u8)], ch: u8, end: f64, color: Color32) {
    if recs.is_empty() {
        return;
    }
    let (y_hi, y_lo) = (lr.top() + 5.0, lr.bottom() - 5.0);
    let yl = |v: bool| if v { y_hi } else { y_lo };
    let t0 = m.t0;
    let t1 = m.t(lr.right()).min(end);
    if t1 <= t0 || (recs[0].0 as f64) > t1 {
        return;
    }
    let (a, b) = digital_range(recs, t0, t1);
    let w = lr.width();
    let stroke = Stroke::new(1.5, color);

    if b - a <= (w as usize) * 2 {
        let mut level = bitv(recs[a].1, ch);
        let mut pts = vec![pos2(m.x(recs[a].0 as f64).max(lr.left() - 1.0), yl(level))];
        for r in &recs[a + 1..b] {
            let v = bitv(r.1, ch);
            if v != level {
                let x = m.x(r.0 as f64);
                pts.push(pos2(x, yl(level)));
                pts.push(pos2(x, yl(v)));
                level = v;
            }
        }
        pts.push(pos2(m.x(t1), yl(level)));
        p.add(Shape::line(pts, stroke));
        return;
    }

    // Decimated: one state per pixel column (0 = low, 1 = high, 2 = busy).
    let cols = w.ceil() as usize;
    let mut prev_state: Option<u8> = None;
    let mut run_start = lr.left();
    let fill = color.gamma_multiply(0.6);
    for c in 0..cols {
        let tc0 = t0 + c as f64 * m.tpp;
        if tc0 > t1 {
            break;
        }
        let tc1 = tc0 + m.tpp;
        let i0 = recs.partition_point(|r| (r.0 as f64) <= tc0).saturating_sub(1);
        let i1 = recs.partition_point(|r| (r.0 as f64) < tc1);
        let l0 = bitv(recs[i0].1, ch);
        let n = i1.saturating_sub(i0 + 1);
        let stride = (n / 64).max(1);
        let busy = (i0 + 1..i1).step_by(stride).any(|j| bitv(recs[j].1, ch) != l0)
            || (n > 0 && bitv(recs[i1 - 1].1, ch) != l0);
        let state = if busy { 2 } else { l0 as u8 };
        let x = lr.left() + c as f32;
        if prev_state != Some(state) {
            if let Some(ps) = prev_state {
                if ps < 2 {
                    p.line_segment([pos2(run_start, yl(ps == 1)), pos2(x, yl(ps == 1))], stroke);
                    if state < 2 {
                        p.line_segment([pos2(x, y_hi), pos2(x, y_lo)], stroke);
                    }
                }
            }
            prev_state = Some(state);
            run_start = x;
        }
        if state == 2 {
            p.rect_filled(Rect::from_min_max(pos2(x, y_hi), pos2(x + 1.0, y_lo)), 0.0, fill);
        }
    }
    if let Some(ps) = prev_state.filter(|&s| s < 2) {
        p.line_segment([pos2(run_start, yl(ps == 1)), pos2(m.x(t1), yl(ps == 1))], stroke);
    }
}

#[allow(clippy::too_many_arguments)]
fn analog(
    p: &Painter,
    lr: Rect,
    m: &Map,
    s: &[AnalogSample],
    ch: usize,
    step: bool,
    end: f64,
    color: Color32,
) {
    if s.is_empty() {
        return;
    }
    // calibrated volts (DA lanes are drawn with steps)
    let yv = |raw: u16| {
        let v = if step { crate::capture::da_volts(ch, raw) } else { crate::capture::ad_volts(ch, raw) };
        lr.bottom() - 3.0 - (v / crate::capture::ADC_FULL_SCALE_V) as f32 * (lr.height() - 6.0)
    };
    // Work only on the clipped part: the DAC lane calls this once per gap between waveform
    // segments, and with thousands of segments a full-width pass per gap froze the GUI.
    let clip = p.clip_rect().intersect(lr);
    if clip.width() <= 0.0 {
        return;
    }
    let left = clip.left().floor().max(lr.left());
    let t0 = m.t(left);
    let t1 = m.t(clip.right());
    let a = s.partition_point(|r| (r.0 as f64) < t0).saturating_sub(1);
    let b = (s.partition_point(|r| (r.0 as f64) < t1) + 1).min(s.len());
    if a >= b {
        return;
    }
    let w = clip.right() - left;
    let stroke = Stroke::new(1.3, color);
    if b - a <= (w as usize) * 2 {
        let mut pts: Vec<Pos2> = Vec::with_capacity((b - a) * 2 + 1);
        for (i, r) in s[a..b].iter().enumerate() {
            let x = m.x(r.0 as f64);
            if step && i > 0 {
                pts.push(pos2(x, pts.last().unwrap().y));
            }
            pts.push(pos2(x, yv(r.1[ch])));
        }
        if step {
            let last = *pts.last().unwrap();
            pts.push(pos2(m.x(end), last.y));
        }
        p.add(Shape::line(pts, stroke));
        return;
    }
    let cols = w.ceil() as usize;
    let mut last: Option<(f32, f32)> = None;
    for c in 0..cols {
        let tc0 = t0 + c as f64 * m.tpp;
        let tc1 = tc0 + m.tpp;
        let i0 = s.partition_point(|r| (r.0 as f64) < tc0);
        let i1 = s.partition_point(|r| (r.0 as f64) < tc1);
        if i1 <= i0 {
            continue;
        }
        let stride = ((i1 - i0) / 256).max(1);
        let (mut lo, mut hi) = (u16::MAX, 0u16);
        for r in s[i0..i1].iter().step_by(stride) {
            lo = lo.min(r.1[ch]);
            hi = hi.max(r.1[ch]);
        }
        let x = left + c as f32 + 0.5;
        let (ylo, yhi) = (yv(lo), yv(hi));
        if let Some((lx, ly)) = last {
            p.line_segment([pos2(lx, ly), pos2(x, (ylo + yhi) * 0.5)], stroke);
        }
        p.line_segment([pos2(x, ylo), pos2(x, yhi.min(ylo - 1.0))], stroke);
        last = Some((x, (ylo + yhi) * 0.5));
    }
}

/// DAC lane: held values (steps) outside function generator segments, the generated waveform inside.
fn dac(p: &Painter, lr: Rect, m: &Map, cap: &Capture, ch: u8, end: f64, color: Color32) {
    let t0 = m.t0;
    let t1 = m.t(lr.right()).min(end);
    let ft = cap.frame_ticks();
    // visible segments of this channel: (start, end, seg)
    let segs: Vec<(f64, f64, &crate::capture::WaveSeg)> = cap
        .waves
        .iter()
        .filter(|s| s.ch == ch)
        .map(|s| {
            let natural = s.wave.cfg.length_frames().map_or(f64::MAX, |n| s.start as f64 + n as f64 * ft);
            let e = s.end.map_or(end, |e| e as f64).min(natural);
            (s.start as f64, e, s)
        })
        .filter(|&(a, b, _)| b > t0 && a < t1)
        .collect();

    // steps in the gaps between segments
    let ys = (lr.top() - 1.0, lr.bottom() + 1.0);
    let gap = |a: f64, b: f64| {
        // a gap narrower than a pixel is covered by the segments drawn next to it
        if b > a && (b - a) >= m.tpp {
            let clip = Rect::from_min_max(pos2(m.x(a).max(lr.left()), ys.0), pos2(m.x(b.min(t1)).min(lr.right()) + 1.0, ys.1));
            if clip.width() > 0.0 {
                analog(&p.with_clip_rect(clip.intersect(p.clip_rect())), lr, m, &cap.da_ev, ch as usize, true, end, color);
            }
        }
    };
    let mut from = t0;
    for &(a, b, _) in &segs {
        gap(from, a);
        from = from.max(b);
    }
    gap(from, t1.max(from) + m.tpp);

    // generated waveform
    let yv = |raw: u16| {
        let v = crate::capture::da_volts(ch as usize, raw);
        lr.bottom() - 3.0 - (v / crate::capture::ADC_FULL_SCALE_V) as f32 * (lr.height() - 6.0)
    };
    let stroke = Stroke::new(1.3, color);
    for &(a, b, seg) in &segs {
        let cfg = &seg.wave.cfg;
        let table = &*seg.wave.table;
        let xa = m.x(a.max(t0)).max(lr.left());
        let xb = m.x(b.min(t1)).min(lr.right());
        let mut last: Option<Pos2> = None;
        let mut x = xa.floor();
        while x < xb {
            let tc0 = m.t(x).max(a);
            let tc1 = m.t(x + 1.0).min(b);
            let k0 = ((tc0 - a) / ft).floor().max(0.0) as u64;
            let k1 = (((tc1 - a) / ft).ceil() as u64).max(k0 + 1);
            let n = (k1 - k0).min(32);
            let (mut lo, mut hi) = (u16::MAX, 0u16);
            for i in 0..n {
                let k = k0 + (k1 - k0) * i / n;
                if let Some(v) = cfg.value_at_frame(table, k) {
                    lo = lo.min(v);
                    hi = hi.max(v);
                }
            }
            if lo <= hi {
                let (ylo, yhi) = (yv(lo), yv(hi));
                let mid = pos2(x + 0.5, (ylo + yhi) * 0.5);
                if let Some(l) = last {
                    p.line_segment([l, mid], stroke);
                }
                p.line_segment([pos2(x + 0.5, ylo), pos2(x + 0.5, yhi.min(ylo - 1.0))], stroke);
                last = Some(mid);
            }
            x += 1.0;
        }
    }
}

fn annotations(p: &Painter, lr: Rect, m: &Map, ev: &[Event], sub: u8, color: Color32, fg: Color32) {
    let t0 = m.t0;
    let t1 = m.t(lr.right());
    let a = ev.partition_point(|e| (e.end as f64) < t0);
    let font = FontId::monospace(11.0);
    let (top, bot) = (lr.top() + 3.0, lr.bottom() - 3.0);
    let mut drawn = 0usize;
    let mut last_x = f32::MIN;
    for e in &ev[a..] {
        if (e.start as f64) > t1 {
            break;
        }
        if e.lane != sub {
            continue;
        }
        let x0 = m.x(e.start as f64);
        let x1 = m.x(e.end as f64).max(x0 + 1.0);
        // Too dense: draw at most one item per pixel.
        if x1 < last_x + 1.0 {
            continue;
        }
        last_x = x1;
        drawn += 1;
        let c = match e.kind {
            Kind::Data => color,
            Kind::Control => Color32::from_rgb(150, 150, 255),
            Kind::Error => Color32::from_rgb(255, 80, 80),
        };
        if e.end == e.start {
            p.line_segment([pos2(x0, top), pos2(x0, bot)], Stroke::new(2.0, c));
            if m.tpp < 50.0 || drawn < 200 {
                p.text(pos2(x0 + 3.0, lr.center().y), Align2::LEFT_CENTER, &e.text, font.clone(), c);
            }
            continue;
        }
        let r = Rect::from_min_max(pos2(x0, top), pos2(x1, bot));
        p.rect_filled(r, 3.0, c.gamma_multiply(0.35));
        p.line_segment([pos2(x0, top), pos2(x0, bot)], Stroke::new(1.0, c));
        let text_w = e.text.chars().count() as f32 * 6.7;
        if r.width() > text_w + 4.0 {
            p.text(r.center(), Align2::CENTER_CENTER, &e.text, font.clone(), fg);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::digital_range;

    #[test]
    fn digital_range_edges() {
        // capture just started: first record at 0 and the end at 0 (crashed with recs[1..0])
        assert_eq!(digital_range(&[(0, 1)], -5.0, 0.0), (0, 1));
        let recs = [(0, 0), (10, 1), (20, 0), (30, 1)];
        // view inside: level from the record before t0, changes up to t1
        assert_eq!(digital_range(&recs, 12.0, 25.0), (1, 3));
        // view before the second record
        assert_eq!(digital_range(&recs, 0.0, 5.0), (0, 1));
        // view after all records
        assert_eq!(digital_range(&recs, 40.0, 50.0), (3, 4));
        for t0 in -10..40 {
            for t1 in t0 + 1..45 {
                let (a, b) = digital_range(&recs, t0 as f64, t1 as f64);
                assert!(a < b && b <= recs.len(), "{t0} {t1} -> {a} {b}");
            }
        }
    }
}
