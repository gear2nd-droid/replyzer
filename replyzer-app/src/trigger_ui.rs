//! Trigger / action settings as the user edits them (µs and volts), converted to
//! [`replyzer_protocol::trigger::Rule`] (ticks and codes) when sent to the device.

use eframe::egui::{self, Color32, RichText};
use serde::{Deserialize, Serialize};
use replyzer_protocol::trigger::{Action, Edge, Event, MAX_PATTERN, MAX_RULES, MAX_STEPS, MIN_ACTION_DELAY_US, NO_PIN, Rule, RuleMask};
use replyzer_protocol::{DI_CHANNELS, DO_CHANNELS};

use crate::capture::{ad_raw, ad_raw_delta, da_code};
use crate::tr;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum Tri {
    /// Don't care / unchanged
    #[default]
    X,
    L,
    H,
}

impl Tri {
    fn next(self) -> Self {
        match self {
            Tri::X => Tri::L,
            Tri::L => Tri::H,
            Tri::H => Tri::X,
        }
    }
    fn label(self) -> &'static str {
        match self {
            Tri::X => "-",
            Tri::L => "0",
            Tri::H => "1",
        }
    }
}

/// (mask, value) from per-bit settings.
pub fn mask_value(bits: &[Tri]) -> (u8, u8) {
    bits.iter().enumerate().fold((0, 0), |(m, v), (i, b)| match b {
        Tri::X => (m, v),
        Tri::L => (m | 1 << i, v),
        Tri::H => (m | 1 << i, v | 1 << i),
    })
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum EvKind {
    DiEdge,
    DiPattern,
    DiPulse,
    AdCross,
    AdWindow,
    UartRx,
    SpiRx,
    I2cRx,
}

impl EvKind {
    const ALL: [EvKind; 8] = [
        EvKind::DiEdge,
        EvKind::DiPattern,
        EvKind::DiPulse,
        EvKind::AdCross,
        EvKind::AdWindow,
        EvKind::UartRx,
        EvKind::SpiRx,
        EvKind::I2cRx,
    ];
    fn name(self) -> &'static str {
        match self {
            EvKind::DiEdge => tr!("DI edge"),
            EvKind::DiPattern => tr!("DI pattern"),
            EvKind::DiPulse => tr!("DI pulse width"),
            EvKind::AdCross => tr!("AD threshold"),
            EvKind::AdWindow => tr!("AD window"),
            EvKind::UartRx => tr!("UART receive"),
            EvKind::SpiRx => tr!("SPI receive"),
            EvKind::I2cRx => tr!("I2C receive"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum EdgeSel {
    Rising,
    Falling,
    Both,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum StepKind {
    /// Per DO bit: X = unchanged
    Do([Tri; DO_CHANNELS]),
    Da { ch: u8, volts: f64 },
    /// Start / stop the function generator on DA `ch` (settings from the generator panel).
    Wave { ch: u8, on: bool },
    /// Transmit message `slot` (settings from the transmit panel).
    Seq { slot: u8 },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct UiStep {
    /// Time from the trigger in µs.
    pub delay_us: f64,
    pub kind: StepKind,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TrigSlot {
    pub enabled: bool,
    pub name: String,
    pub kind: EvKind,
    pub di_ch: u8,
    pub edge: EdgeSel,
    pub pattern: [Tri; DI_CHANNELS],
    pub pulse_high: bool,
    pub pulse_min_us: f64,
    pub pulse_max_us: f64,
    pub ad_ch: u8,
    pub ad_rising: bool,
    pub ad_level_v: f64,
    pub ad_hyst_v: f64,
    pub win_enter: bool,
    pub win_lo_v: f64,
    pub win_hi_v: f64,
    /// DI levels required at the event (AND condition).
    pub qual: [Tri; DI_CHANNELS],
    pub once: bool,
    pub holdoff_us: f64,
    pub steps: Vec<UiStep>,
    /// Message conditions (UART / SPI / I2C receive). Defaults keep older files loadable.
    #[serde(default)]
    pub msg: MsgCond,
}

/// Settings of the UART / SPI / I2C receive conditions.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct MsgCond {
    /// Bytes to match: hex or text with escapes (see `txproto::parse_bytes`).
    pub pattern: String,
    pub hex: bool,
    pub uart_ch: u8,
    pub baud: u32,
    pub uart_parity: bool,
    pub uart_invert: bool,
    pub spi_cs: Option<u8>,
    pub spi_sck: u8,
    pub spi_mosi: u8,
    pub cpol: bool,
    pub cpha: bool,
    pub msb_first: bool,
    pub i2c_scl: u8,
    pub i2c_sda: u8,
}

impl Default for MsgCond {
    fn default() -> Self {
        Self {
            pattern: "OK\\r\\n".into(),
            hex: false,
            uart_ch: 0,
            baud: 115_200,
            uart_parity: false,
            uart_invert: false,
            spi_cs: Some(1),
            spi_sck: 2,
            spi_mosi: 3,
            cpol: false,
            cpha: false,
            msb_first: true,
            i2c_scl: 4,
            i2c_sda: 5,
        }
    }
}

impl MsgCond {
    fn pattern(&self) -> Result<([u8; MAX_PATTERN], u8), String> {
        let b = crate::txproto::parse_bytes(&self.pattern, self.hex)?;
        if b.is_empty() || b.len() > MAX_PATTERN {
            return Err(tr!("The pattern must be 1–{MAX_PATTERN} bytes (now {len})", MAX_PATTERN = MAX_PATTERN, len = b.len()));
        }
        let mut p = [0u8; MAX_PATTERN];
        p[..b.len()].copy_from_slice(&b);
        Ok((p, b.len() as u8))
    }
}

impl TrigSlot {
    pub fn new(i: usize) -> Self {
        let mut hi = [Tri::X; DO_CHANNELS];
        let mut lo = [Tri::X; DO_CHANNELS];
        hi[i % DO_CHANNELS] = Tri::H;
        lo[i % DO_CHANNELS] = Tri::L;
        Self {
            enabled: false,
            name: tr!("Rule {i}", i = i),
            kind: EvKind::DiEdge,
            di_ch: i as u8,
            edge: EdgeSel::Rising,
            pattern: [Tri::X; DI_CHANNELS],
            pulse_high: true,
            pulse_min_us: 10.0,
            pulse_max_us: 1000.0,
            ad_ch: 0,
            ad_rising: true,
            ad_level_v: 1.65,
            ad_hyst_v: 0.05,
            win_enter: false,
            win_lo_v: 1.0,
            win_hi_v: 2.3,
            qual: [Tri::X; DI_CHANNELS],
            once: false,
            holdoff_us: 0.0,
            // default action: 100 µs high pulse on DO i, 500 µs after the trigger
            steps: vec![
                UiStep { delay_us: 500.0, kind: StepKind::Do(hi) },
                UiStep { delay_us: 600.0, kind: StepKind::Do(lo) },
            ],
            msg: MsgCond::default(),
        }
    }

    pub fn to_rule(&self, tick_hz: u32) -> Result<Rule, String> {
        let us = |v: f64| -> Result<u32, String> {
            let t = (v * tick_hz as f64 / 1e6).round();
            if !(0.0..=u32::MAX as f64).contains(&t) {
                return Err(tr!("Time {v} µs is out of range", v = v));
            }
            Ok(t as u32)
        };
        let event = match self.kind {
            EvKind::DiEdge => Event::DiEdge {
                ch: self.di_ch,
                edge: match self.edge {
                    EdgeSel::Rising => Edge::Rising,
                    EdgeSel::Falling => Edge::Falling,
                    EdgeSel::Both => Edge::Both,
                },
            },
            EvKind::DiPattern => {
                let (mask, value) = mask_value(&self.pattern);
                if mask == 0 {
                    return Err(tr!("The pattern is empty (set at least one 0 or 1)").into());
                }
                Event::DiPattern { mask, value }
            }
            EvKind::DiPulse => {
                if self.pulse_min_us > self.pulse_max_us {
                    return Err(tr!("The minimum pulse width is larger than the maximum").into());
                }
                Event::DiPulse { ch: self.di_ch, high: self.pulse_high, min: us(self.pulse_min_us)?, max: us(self.pulse_max_us)? }
            }
            EvKind::AdCross => Event::AdCross {
                ch: self.ad_ch,
                rising: self.ad_rising,
                level: ad_raw(self.ad_ch as usize, self.ad_level_v),
                hyst: ad_raw_delta(self.ad_ch as usize, self.ad_hyst_v),
            },
            EvKind::AdWindow => {
                if self.win_lo_v > self.win_hi_v {
                    return Err(tr!("The window's lower limit is above the upper limit").into());
                }
                Event::AdWindow {
                    ch: self.ad_ch,
                    enter: self.win_enter,
                    lo: ad_raw(self.ad_ch as usize, self.win_lo_v),
                    hi: ad_raw(self.ad_ch as usize, self.win_hi_v),
                }
            }
            EvKind::UartRx => {
                let m = &self.msg;
                let (pattern, len) = m.pattern()?;
                if m.baud == 0 {
                    return Err(tr!("The baud rate is 0").into());
                }
                let bit_x256 = (tick_hz as f64 * 256.0 / m.baud as f64).round() as u32;
                if bit_x256 < 4 * 256 {
                    return Err(tr!("The DI sample rate is too low for this baud rate (needs at least 4 ticks per bit)").into());
                }
                Event::UartMatch { ch: m.uart_ch, invert: m.uart_invert, parity: m.uart_parity, bit_x256, pattern, len }
            }
            EvKind::SpiRx => {
                let m = &self.msg;
                let (pattern, len) = m.pattern()?;
                Event::SpiMatch {
                    cs: m.spi_cs.unwrap_or(NO_PIN),
                    sck: m.spi_sck,
                    mosi: m.spi_mosi,
                    cpol: m.cpol,
                    cpha: m.cpha,
                    msb_first: m.msb_first,
                    pattern,
                    len,
                }
            }
            EvKind::I2cRx => {
                let m = &self.msg;
                let (pattern, len) = m.pattern()?;
                Event::I2cMatch { scl: m.i2c_scl, sda: m.i2c_sda, pattern, len }
            }
        };
        let mut r = Rule::new(event);
        (r.qual_mask, r.qual_value) = mask_value(&self.qual);
        r.once = self.once;
        r.holdoff = us(self.holdoff_us)?;
        if self.steps.len() > MAX_STEPS {
            return Err(tr!("Up to {MAX_STEPS} outputs", MAX_STEPS = MAX_STEPS));
        }
        for s in &self.steps {
            let action = match &s.kind {
                StepKind::Do(bits) => {
                    let (mask, levels) = mask_value(bits);
                    Action::Do { mask, levels }
                }
                StepKind::Da { ch, volts } => Action::Da { ch: *ch, value: da_code(*ch as usize, *volts) },
                StepKind::Wave { ch, on } => Action::Wave { ch: *ch, on: *on },
                StepKind::Seq { slot } => Action::Seq { slot: *slot },
            };
            r.push_step(us(s.delay_us)?, action);
        }
        if !r.is_valid() {
            return Err(tr!("A setting is out of range").into());
        }
        Ok(r)
    }

    /// Shortest step delay below the recommended minimum, if any.
    fn short_delay(&self) -> Option<f64> {
        self.steps.iter().map(|s| s.delay_us).filter(|&d| d < MIN_ACTION_DELAY_US as f64).reduce(f64::min)
    }
}

pub fn default_slots() -> Vec<TrigSlot> {
    (0..MAX_RULES).map(TrigSlot::new).collect()
}

/// Exactly MAX_RULES slots: settings saved with fewer rules get new empty ones.
pub fn fit_slots(mut v: Vec<TrigSlot>) -> Vec<TrigSlot> {
    v.truncate(MAX_RULES);
    for i in v.len()..MAX_RULES {
        v.push(TrigSlot::new(i));
    }
    v
}

/// Rule numbers of a mask, e.g. "#0 #3 #15" (empty: "-").
pub fn mask_text(mask: RuleMask) -> String {
    let v: Vec<String> = (0..MAX_RULES).filter(|i| mask >> i & 1 != 0).map(|i| format!("#{i}")).collect();
    if v.is_empty() { "-".into() } else { v.join(" ") }
}

/// What the panel asks the app to do.
#[derive(Debug, Default)]
pub struct PanelAction {
    pub apply: bool,
    pub disarm: bool,
    pub save: bool,
    pub load: bool,
}

fn tri_row(ui: &mut egui::Ui, bits: &mut [Tri], prefix: &str) {
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 2.0;
        for (i, b) in bits.iter_mut().enumerate().rev() {
            let color = match b {
                Tri::X => ui.visuals().weak_text_color(),
                Tri::L => Color32::from_rgb(120, 170, 255),
                Tri::H => Color32::from_rgb(255, 200, 80),
            };
            let txt = RichText::new(format!("{prefix}{i}\n{}", b.label())).small().color(color);
            if ui.add(egui::Button::new(txt).min_size(egui::vec2(24.0, 0.0))).on_hover_text(tr!("Click: - → 0 → 1")).clicked() {
                *b = b.next();
            }
        }
    });
}

fn combo<T: PartialEq + Copy>(ui: &mut egui::Ui, id: impl std::hash::Hash, v: &mut T, items: &[(T, String)]) {
    let cur = items.iter().find(|i| i.0 == *v).map(|i| i.1.clone()).unwrap_or_default();
    egui::ComboBox::from_id_salt(id).selected_text(cur).show_ui(ui, |ui| {
        for (val, name) in items {
            ui.selectable_value(v, *val, name);
        }
    });
}

/// `fires[i]` = fire count of rule i in the current capture; `armed` / `late` from the device status.
pub fn show(
    ui: &mut egui::Ui,
    slots: &mut [TrigSlot],
    di_names: &[String],
    fires: &[usize; MAX_RULES],
    armed: RuleMask,
    late: u32,
    connected: bool,
) -> PanelAction {
    let mut act = PanelAction::default();
    ui.label(
        RichText::new(tr!("Outputs run their delay after the tick where the condition matched (only while capturing). Delays of {MIN_ACTION_DELAY_US} µs or more are recommended; shorter ones come out late and are counted as late.", MIN_ACTION_DELAY_US = MIN_ACTION_DELAY_US))
        .small(),
    );
    ui.horizontal(|ui| {
        ui.add_enabled_ui(connected, |ui| {
            if ui.button(tr!("Write & arm")).on_hover_text(tr!("Sends the enabled rules to the device and arms them (also sent automatically when capture starts)")).clicked() {
                act.apply = true;
            }
            if ui.button(tr!("Disarm")).clicked() {
                act.disarm = true;
            }
        });
        if ui.button(tr!("Save")).clicked() {
            act.save = true;
        }
        if ui.button(tr!("Load")).clicked() {
            act.load = true;
        }
    });
    let armed_txt = if armed == 0 { tr!("None").to_string() } else { mask_text(armed) };
    ui.label(RichText::new(tr!("Armed: {armed}  /  late: {late}", armed = armed_txt, late = late)).small());

    let di_items: Vec<(u8, String)> = di_names.iter().enumerate().map(|(i, n)| (i as u8, n.clone())).collect();
    for (i, s) in slots.iter_mut().enumerate() {
        let title = tr!("#{i} {name}  {state}  fired {fires}", i = i, name = s.name, state = if s.enabled { "●" } else { "○" }, fires = fires[i]);
        egui::CollapsingHeader::new(RichText::new(title).color(if s.enabled {
            Color32::from_rgb(255, 140, 40)
        } else {
            ui.visuals().text_color()
        }))
        .id_salt(("trig", i))
        .default_open(i == 0)
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.checkbox(&mut s.enabled, tr!("Enabled"));
                ui.add(egui::TextEdit::singleline(&mut s.name).desired_width(120.0));
            });
            egui::Grid::new(("tgrid", i)).num_columns(2).show(ui, |ui| {
                ui.label(tr!("Condition"));
                let kinds: Vec<_> = EvKind::ALL.iter().map(|k| (*k, k.name().to_string())).collect();
                combo(ui, ("kind", i), &mut s.kind, &kinds);
                ui.end_row();
                match s.kind {
                    EvKind::DiEdge => {
                        ui.label(tr!("Signal"));
                        combo(ui, ("dich", i), &mut s.di_ch, &di_items);
                        ui.end_row();
                        ui.label(tr!("Edge"));
                        ui.horizontal(|ui| {
                            ui.selectable_value(&mut s.edge, EdgeSel::Rising, "↑");
                            ui.selectable_value(&mut s.edge, EdgeSel::Falling, "↓");
                            ui.selectable_value(&mut s.edge, EdgeSel::Both, "↕");
                        });
                        ui.end_row();
                    }
                    EvKind::DiPattern => {
                        ui.label(tr!("Pattern"));
                        tri_row(ui, &mut s.pattern, "");
                        ui.end_row();
                    }
                    EvKind::DiPulse => {
                        ui.label(tr!("Signal"));
                        combo(ui, ("pch", i), &mut s.di_ch, &di_items);
                        ui.end_row();
                        ui.label(tr!("Polarity"));
                        ui.horizontal(|ui| {
                            ui.selectable_value(&mut s.pulse_high, true, tr!("High pulse"));
                            ui.selectable_value(&mut s.pulse_high, false, tr!("Low pulse"));
                        });
                        ui.end_row();
                        ui.label(tr!("Width [µs]"));
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut s.pulse_min_us).range(0.0..=1e8).speed(1.0));
                            ui.label("〜");
                            ui.add(egui::DragValue::new(&mut s.pulse_max_us).range(0.0..=1e8).speed(1.0));
                        });
                        ui.end_row();
                    }
                    EvKind::AdCross | EvKind::AdWindow => {
                        ui.label("AD");
                        ui.horizontal(|ui| {
                            ui.selectable_value(&mut s.ad_ch, 0, "AD0");
                            ui.selectable_value(&mut s.ad_ch, 1, "AD1");
                        });
                        ui.end_row();
                        if s.kind == EvKind::AdCross {
                            ui.label(tr!("Direction"));
                            ui.horizontal(|ui| {
                                ui.selectable_value(&mut s.ad_rising, true, tr!("Rising"));
                                ui.selectable_value(&mut s.ad_rising, false, tr!("Falling"));
                            });
                            ui.end_row();
                            ui.label(tr!("Threshold [V]"));
                            ui.add(egui::DragValue::new(&mut s.ad_level_v).range(0.0..=3.3).speed(0.01));
                            ui.end_row();
                            ui.label(tr!("Hysteresis [V]"));
                            ui.add(egui::DragValue::new(&mut s.ad_hyst_v).range(0.0..=1.0).speed(0.005));
                            ui.end_row();
                        } else {
                            ui.label(tr!("Range [V]"));
                            ui.horizontal(|ui| {
                                ui.add(egui::DragValue::new(&mut s.win_lo_v).range(0.0..=3.3).speed(0.01));
                                ui.label("〜");
                                ui.add(egui::DragValue::new(&mut s.win_hi_v).range(0.0..=3.3).speed(0.01));
                            });
                            ui.end_row();
                            ui.label(tr!("When"));
                            ui.horizontal(|ui| {
                                ui.selectable_value(&mut s.win_enter, true, tr!("On entry"));
                                ui.selectable_value(&mut s.win_enter, false, tr!("On exit"));
                            });
                            ui.end_row();
                        }
                    }
                    EvKind::UartRx => {
                        let m = &mut s.msg;
                        ui.label("RX");
                        combo(ui, ("m_rx", i), &mut m.uart_ch, &di_items);
                        ui.end_row();
                        ui.label(tr!("Baud rate"));
                        ui.add(egui::DragValue::new(&mut m.baud).range(50..=2_000_000));
                        ui.end_row();
                        ui.label("");
                        ui.horizontal(|ui| {
                            ui.checkbox(&mut m.uart_parity, tr!("Parity bit"));
                            ui.checkbox(&mut m.uart_invert, tr!("Inverted"));
                        });
                        ui.end_row();
                    }
                    EvKind::SpiRx => {
                        let m = &mut s.msg;
                        ui.label("CS");
                        ui.horizontal(|ui| {
                            let mut use_cs = m.spi_cs.is_some();
                            ui.checkbox(&mut use_cs, "");
                            let mut cs = m.spi_cs.unwrap_or(1);
                            if use_cs {
                                combo(ui, ("m_cs", i), &mut cs, &di_items);
                            }
                            m.spi_cs = use_cs.then_some(cs);
                        });
                        ui.end_row();
                        ui.label("SCK");
                        combo(ui, ("m_sck", i), &mut m.spi_sck, &di_items);
                        ui.end_row();
                        ui.label("MOSI");
                        combo(ui, ("m_mosi", i), &mut m.spi_mosi, &di_items);
                        ui.end_row();
                        ui.label(tr!("Mode"));
                        let mut mode = (m.cpol as u8) << 1 | m.cpha as u8;
                        ui.horizontal(|ui| {
                            for k in 0..4u8 {
                                ui.selectable_value(&mut mode, k, k.to_string());
                            }
                            ui.checkbox(&mut m.msb_first, "MSB");
                        });
                        m.cpol = mode & 2 != 0;
                        m.cpha = mode & 1 != 0;
                        ui.end_row();
                    }
                    EvKind::I2cRx => {
                        let m = &mut s.msg;
                        ui.label("SCL");
                        combo(ui, ("m_scl", i), &mut m.i2c_scl, &di_items);
                        ui.end_row();
                        ui.label("SDA");
                        combo(ui, ("m_sda", i), &mut m.i2c_sda, &di_items);
                        ui.end_row();
                    }
                }
                if matches!(s.kind, EvKind::UartRx | EvKind::SpiRx | EvKind::I2cRx) {
                    ui.label(tr!("Message")).on_hover_text(
                        tr!("Matches when this byte sequence is received. For I2C, the bytes from START, including the address (e.g. A0 00). For slow buses (up to about 100 kHz)"),
                    );
                    ui.horizontal(|ui| {
                        ui.checkbox(&mut s.msg.hex, tr!("Hex"));
                        ui.add(egui::TextEdit::singleline(&mut s.msg.pattern).desired_width(120.0));
                    });
                    ui.end_row();
                }
                ui.label("AND (DI)").on_hover_text(tr!("Only matches while the DIs are in this state (- = don't care)"));
                tri_row(ui, &mut s.qual, "");
                ui.end_row();
                ui.label(tr!("Behaviour"));
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut s.once, true, tr!("Once"));
                    ui.selectable_value(&mut s.once, false, tr!("Re-arm"));
                });
                ui.end_row();
                ui.label(tr!("Hold-off [µs]")).on_hover_text(tr!("No refiring for this long after firing"));
                ui.add(egui::DragValue::new(&mut s.holdoff_us).range(0.0..=1e9).speed(10.0));
                ui.end_row();
            });

            ui.label(RichText::new(tr!("Outputs (run in order of delay from the trigger)")).strong());
            let mut remove = None;
            for (k, st) in s.steps.iter_mut().enumerate() {
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut st.delay_us).range(0.0..=4e8).speed(10.0).suffix(" µs"));
                    let kind = match st.kind {
                        StepKind::Do(_) => 0,
                        StepKind::Da { .. } => 1,
                        StepKind::Wave { .. } => 2,
                        StepKind::Seq { .. } => 3,
                    };
                    if ui.selectable_label(kind == 0, "DO").clicked() && kind != 0 {
                        st.kind = StepKind::Do([Tri::X; DO_CHANNELS]);
                    }
                    if ui.selectable_label(kind == 1, "DA").clicked() && kind != 1 {
                        st.kind = StepKind::Da { ch: 0, volts: 1.65 };
                    }
                    if ui.selectable_label(kind == 2, tr!("Waveform")).on_hover_text(tr!("Output with the function generator settings")).clicked() && kind != 2 {
                        st.kind = StepKind::Wave { ch: 0, on: true };
                    }
                    if ui.selectable_label(kind == 3, tr!("Message")).on_hover_text(tr!("Send with the message settings")).clicked() && kind != 3 {
                        st.kind = StepKind::Seq { slot: 0 };
                    }
                    if ui.small_button(tr!("Delete")).clicked() {
                        remove = Some(k);
                    }
                });
                match &mut st.kind {
                    StepKind::Do(bits) => tri_row(ui, bits, "DO"),
                    StepKind::Da { ch, volts } => {
                        ui.horizontal(|ui| {
                            ui.selectable_value(ch, 0, "DA0");
                            ui.selectable_value(ch, 1, "DA1");
                            ui.add(egui::DragValue::new(volts).range(0.0..=3.3).speed(0.01).suffix(" V"));
                        });
                    }
                    StepKind::Wave { ch, on } => {
                        ui.horizontal(|ui| {
                            ui.selectable_value(ch, 0, "DA0");
                            ui.selectable_value(ch, 1, "DA1");
                            ui.selectable_value(on, true, tr!("Start"));
                            ui.selectable_value(on, false, tr!("Stop"));
                        });
                    }
                    StepKind::Seq { slot } => {
                        ui.horizontal(|ui| {
                            for k in 0..replyzer_protocol::seq::MAX_SEQ_SLOTS as u8 {
                                ui.selectable_value(slot, k, format!("#{k}"));
                            }
                        });
                    }
                }
            }
            if let Some(k) = remove {
                s.steps.remove(k);
            }
            if s.steps.len() < MAX_STEPS && ui.small_button(tr!("+ Add output")).clicked() {
                let d = s.steps.last().map_or(500.0, |l| l.delay_us + 100.0);
                s.steps.push(UiStep { delay_us: d, kind: StepKind::Do([Tri::X; DO_CHANNELS]) });
            }
            if let Some(d) = s.short_delay() {
                ui.colored_label(Color32::from_rgb(255, 170, 60), tr!("A delay of {d} µs is short; the output may come out late", d = d));
            }
            if let Err(e) = s.to_rule(replyzer_protocol::BASE_TICK_HZ) {
                ui.colored_label(Color32::from_rgb(255, 90, 90), e);
            }
        });
    }
    act
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_slot_converts() {
        let s = TrigSlot::new(2);
        let r = s.to_rule(10_000_000).unwrap();
        assert_eq!(r.event, Event::DiEdge { ch: 2, edge: Edge::Rising });
        assert_eq!(r.steps()[0], replyzer_protocol::trigger::Step { offset: 5000, action: Action::Do { mask: 4, levels: 4 } });
        assert_eq!(r.steps()[1].action, Action::Do { mask: 4, levels: 0 });
        // at 100 kHz ticks the same µs settings become fewer ticks
        assert_eq!(s.to_rule(100_000).unwrap().steps()[0].offset, 50);
    }

    #[test]
    fn json_roundtrip() {
        let slots = default_slots();
        let txt = serde_json::to_string(&slots).unwrap();
        let back: Vec<TrigSlot> = serde_json::from_str(&txt).unwrap();
        assert_eq!(back, slots);
    }

    #[test]
    fn bad_settings_reported() {
        let mut s = TrigSlot::new(0);
        s.kind = EvKind::DiPattern;
        assert!(s.to_rule(10_000_000).is_err());
        s.pattern[3] = Tri::H;
        assert!(s.to_rule(10_000_000).is_ok());
        s.kind = EvKind::AdWindow;
        s.win_lo_v = 3.0;
        assert!(s.to_rule(10_000_000).is_err());
    }
}
