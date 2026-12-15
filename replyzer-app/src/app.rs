use std::time::{Duration, Instant};

use eframe::egui::{self, Color32, RichText};
use replyzer_protocol::msg::{CaptureConfig, DeviceInfo, HostMsg, Status};
use replyzer_protocol::{BASE_TICK_HZ, DI_CHANNELS, DO_CHANNELS, TICK_DIVIDERS};

use crate::capture::{Capture, ad_volts, da_code, fmt_freq, fmt_time, fmt_time_abs};
use crate::decode::{self, Event, Parity, ascii};
use crate::link::{Incoming, Link, PortEntry, list_ports};
use crate::fgen::{FgSettings, SentWave, Shape};
use crate::i18n::Lang;
use crate::tr;
use crate::trigger_ui::{self, TrigSlot};
use crate::txproto::{ParitySel, TxKind, TxSlot};
use replyzer_protocol::seq::{MAX_SEQ_SLOTS, SEQ_CHUNK, SeqEv};
use replyzer_protocol::trigger::{MAX_RULES, RuleMask};
use crate::waveform::{self, Lane, LaneKind, ViewState};

const DECODER_COLORS: [Color32; 4] = [
    Color32::from_rgb(230, 120, 220),
    Color32::from_rgb(120, 200, 255),
    Color32::from_rgb(255, 190, 90),
    Color32::from_rgb(150, 230, 150),
];

struct DecoderSlot {
    cfg: decode::Config,
    visible: bool,
    /// Decodes what we send on DO (a message slot), not what comes in on DI.
    tx: bool,
    dec: Box<dyn decode::Decoder>,
    events: Vec<Event>,
    /// Next DI record index to feed (TX: number of DO records fed).
    fed: usize,
    dirty: bool,
}

impl DecoderSlot {
    fn new(cfg: decode::Config) -> Self {
        let dec = cfg.build(BASE_TICK_HZ);
        Self { cfg, visible: true, tx: false, dec, events: Vec::new(), fed: 0, dirty: true }
    }

    fn new_tx(cfg: decode::Config) -> Self {
        Self { tx: true, ..Self::new(cfg) }
    }

    fn lane_names(&self) -> &'static [&'static str] {
        match (&self.cfg, self.tx) {
            (decode::Config::Uart(_), true) => &["TX"],
            (c, _) => c.lane_names(),
        }
    }

    /// Name in the table's list.
    fn title(&self, i: usize) -> String {
        if !self.tx {
            return format!("#{} {}", i + 1, self.cfg.kind_name());
        }
        // the DO pin carrying the data
        let pin = match &self.cfg {
            decode::Config::Uart(c) => c.ch,
            decode::Config::Spi(c) => c.mosi.unwrap_or(c.sck),
            decode::Config::I2c(c) => c.sda,
        };
        format!("{} TX DO{pin}", self.cfg.kind_name())
    }
}

/// "DI0", or "DI0 name" when the user named the channel.
fn ch_label(prefix: &str, ch: usize, name: &str) -> String {
    let name = name.trim();
    if name.is_empty() { format!("{prefix}{ch}") } else { format!("{prefix}{ch} {name}") }
}

/// Decoder settings for what a message slot sends on DO (pins are DO channels).
fn tx_decoder_config(s: &TxSlot) -> decode::Config {
    match s.kind {
        TxKind::Uart => decode::Config::Uart(decode::uart::UartConfig {
            ch: s.uart_pin,
            baud: s.baud,
            data_bits: s.data_bits,
            parity: match s.parity {
                ParitySel::None => Parity::None,
                ParitySel::Even => Parity::Even,
                ParitySel::Odd => Parity::Odd,
            },
            stop_bits: s.stop_bits,
            invert: s.uart_invert,
        }),
        TxKind::Spi => decode::Config::Spi(decode::spi::SpiConfig {
            cs: s.spi_cs,
            sck: s.spi_sck,
            mosi: Some(s.spi_mosi),
            miso: None,
            cpol: s.cpol,
            cpha: s.cpha,
            msb_first: s.msb_first,
            bits: 8,
        }),
        TxKind::I2c => decode::Config::I2c(decode::i2c::I2cConfig { scl: s.i2c_scl, sda: s.i2c_sda }),
    }
}

pub struct ReplyzerApp {
    link: Option<Link>,
    ports: Vec<PortEntry>,
    port: String,
    info: Option<DeviceInfo>,
    status: Status,
    last_status_req: Instant,

    cfg: CaptureConfig,
    running: bool,
    /// Start sent, CaptureStarted not received yet
    start_pending: bool,
    capture: Capture,
    view: ViewState,

    /// Names the user gave DI0-7 (empty: none). Shown after the fixed "DI0" (see `ch_label`).
    di_names: Vec<String>,
    show_di: [bool; DI_CHANNELS],
    /// Internal pull resistor per DI (sent when connecting and when changed).
    di_pull: [crate::settings::Pull; DI_CHANNELS],
    show_adc: [bool; 2],
    show_do: [bool; DO_CHANNELS],
    show_da: [bool; 2],
    /// Names of DO, AD and DA (as `di_names`).
    do_names: Vec<String>,
    ad_names: Vec<String>,
    da_names: Vec<String>,

    decoders: Vec<DecoderSlot>,
    /// Decoders of the messages sent on DO (one per distinct message setting the device holds).
    tx_decoders: Vec<DecoderSlot>,
    /// Index into `decoders` followed by `tx_decoders`.
    table_slot: usize,

    do_levels: u8,
    da_volts: [f64; 2],

    triggers: Vec<TrigSlot>,

    /// Function generator settings per DAC channel and what the device was last loaded with.
    fg: [FgSettings; 2],
    fg_sent: [Option<SentWave>; 2],

    /// Messages to transmit on DO (UART / SPI / I2C) and the sequences the device holds.
    tx: Vec<TxSlot>,
    tx_sent: [Option<Vec<SeqEv>>; MAX_SEQ_SLOTS],
    /// Time spans of the messages played in this capture (DO changes inside are merged into them).
    seq_windows: Vec<(u64, u64)>,

    /// Progress lines of a running firmware update (background thread).
    fw_rx: Option<std::sync::mpsc::Receiver<String>>,

    /// Settings as last written to disk (to save only on change).
    saved_settings: String,
    last_settings_check: Instant,
    wizard: Wizard,

    capture_mode: crate::settings::CaptureMode,
    language: Lang,
    /// Single shot: tick of the trigger. Single / timed: tick at which to stop.
    trig_at: Option<u64>,
    stop_at: Option<u64>,

    /// Lets the MCP server use the device through this app (see `bridge`).
    bridge: Option<crate::bridge::Server>,
    /// The bridge client sent Start: the next capture is its, not ours.
    bridge_start: bool,
    /// The running/last capture was started by the bridge client (no capture-mode handling).
    external: bool,
    /// Waveform tables the bridge client is loading, per DA channel.
    wave_build: [[u16; replyzer_protocol::wave::WAVE_POINTS]; 2],
    /// Embedded terminal (right panel) for an AI assistant CLI.
    term: crate::terminal::TermPanel,

    log: Vec<String>,
}

impl ReplyzerApp {
    pub fn new() -> Self {
        let ports = list_ports();
        let port = ports.first().map(|p| p.name.clone()).unwrap_or_default();
        let di_names = vec![String::new(); DI_CHANNELS];
        Self {
            link: None,
            ports,
            port,
            info: None,
            status: Status::default(),
            last_status_req: Instant::now(),
            cfg: CaptureConfig::default(),
            running: false,
            start_pending: false,
            capture: Capture::new(BASE_TICK_HZ, 200),
            view: ViewState::default(),
            di_names,
            show_di: [true; DI_CHANNELS],
            di_pull: Default::default(),
            show_adc: [true; 2],
            show_do: [true; DO_CHANNELS],
            show_da: [true; 2],
            do_names: vec![String::new(); DO_CHANNELS],
            ad_names: vec![String::new(); 2],
            da_names: vec![String::new(); 2],
            decoders: vec![
                DecoderSlot::new(decode::Config::Uart(Default::default())),
                DecoderSlot::new(decode::Config::Spi(Default::default())),
                DecoderSlot::new(decode::Config::I2c(Default::default())),
            ],
            tx_decoders: Vec::new(),
            table_slot: 0,
            do_levels: 0,
            da_volts: [0.0, 0.0],
            triggers: trigger_ui::default_slots(),
            fg: [FgSettings::default(), FgSettings::default()],
            fg_sent: [None, None],
            tx: (0..MAX_SEQ_SLOTS).map(TxSlot::new).collect(),
            tx_sent: Default::default(),
            seq_windows: Vec::new(),
            fw_rx: None,
            saved_settings: String::new(),
            last_settings_check: Instant::now(),
            wizard: Wizard::default(),
            capture_mode: Default::default(),
            language: Lang::En,
            trig_at: None,
            stop_at: None,
            bridge: None,
            bridge_start: false,
            external: false,
            wave_build: [[0; replyzer_protocol::wave::WAVE_POINTS]; 2],
            term: Default::default(),
            log: Vec::new(),
        }
    }

    /// Starts listening for the MCP server (only one GUI can).
    pub fn start_bridge(&mut self) {
        let b = crate::bridge::Server::start();
        if let Some(e) = &b.error {
            self.log(tr!("AI link (MCP) is not available: {e}. Is another Replyzer running?", e = e));
        }
        self.bridge = Some(b);
    }

    /// What the bridge client sent to the device: keep track of what the device now holds.
    fn poll_bridge(&mut self) {
        let Some(b) = &self.bridge else { return };
        if b.take_connect_request() && self.link.is_none() {
            self.log(tr!("The AI (MCP) asked to use the device: connecting"));
            self.connect_selected_port();
        }
        let Some(b) = &self.bridge else { return };
        b.sync(self.link.as_ref());
        let ui = b.ui_updates();
        for m in b.host_messages() {
            match m {
                HostMsg::Start(_) => self.bridge_start = true,
                // outputs and pulls the AI set: shown in the panels
                HostMsg::SetDo { levels } => self.do_levels = levels,
                HostMsg::SetDa { ch, value } => self.da_volts[ch as usize & 1] = crate::capture::da_volts(ch as usize, value),
                HostMsg::DiPull { up, down } => self.di_pull = crate::settings::Pull::from_masks(up, down),
                HostMsg::SetSeq { slot, len } => {
                    if let Some(s) = self.tx_sent.get_mut(slot as usize) {
                        *s = Some(vec![SeqEv::default(); len as usize]);
                    }
                }
                HostMsg::SeqData { slot, index, n, ev } => {
                    if let Some(Some(v)) = self.tx_sent.get_mut(slot as usize) {
                        for (k, e) in ev.iter().take(n as usize).enumerate() {
                            if let Some(d) = v.get_mut(index as usize + k) {
                                *d = *e;
                            }
                        }
                    }
                }
                HostMsg::SetWaveTable { ch, chunk, data } => {
                    let c = chunk as usize * replyzer_protocol::wave::WAVE_CHUNK;
                    if let Some(t) = self.wave_build.get_mut(ch as usize) {
                        if let Some(dst) = t.get_mut(c..c + data.len()) {
                            dst.copy_from_slice(&data);
                        }
                    }
                }
                HostMsg::SetWave { ch, cfg } => {
                    if let Some(t) = self.wave_build.get(ch as usize) {
                        self.fg_sent[ch as usize] = Some(SentWave { table: std::sync::Arc::new(*t), cfg });
                    }
                }
                _ => {}
            }
        }
        // settings the AI set up (trigger rules and their actions, messages, waveforms)
        for u in ui {
            if let Some(t) = u.triggers {
                let n = t.len();
                for (i, slot) in self.triggers.iter_mut().enumerate() {
                    match t.get(i) {
                        Some(s) => *slot = s.clone(),
                        None => slot.enabled = false,
                    }
                }
                self.log(tr!("Trigger rules set by the AI (MCP): {n}", n = n));
            }
            for (slot, s) in u.tx {
                if let Some(d) = self.tx.get_mut(slot as usize) {
                    *d = s;
                }
            }
            for (ch, s) in u.fg {
                if let Some(d) = self.fg.get_mut(ch as usize) {
                    *d = s;
                }
            }
        }
    }

    /// Connects to the port chosen in the toolbar (or the first Shrike found).
    fn connect_selected_port(&mut self) {
        if self.port.is_empty() {
            self.ports = list_ports();
            if let Some(p) = self.ports.iter().find(|p| p.is_shrike) {
                self.port = p.name.clone();
            }
        }
        if self.port.is_empty() {
            self.log(tr!("No port to connect to"));
            return;
        }
        match Link::open_serial(&self.port) {
            Ok(l) => self.connect(l),
            Err(e) => self.log(tr!("Could not connect {port}: {e}", port = self.port, e = e)),
        }
    }

    /// New app with the settings of the last run.
    pub fn with_saved_settings() -> Self {
        let mut app = Self::new();
        if let Some((line, path)) = crate::crashlog::take_last_crash() {
            app.log(tr!("The previous run ended in a crash: {line} (details: {path})", line = line, path = path.display()));
        }
        if let Some(s) = crate::settings::load() {
            app.apply_settings(s);
            app.saved_settings = serde_json::to_string(&app.settings()).unwrap_or_default();
        }
        app
    }

    pub fn settings(&self) -> crate::settings::Settings {
        crate::settings::Settings {
            port: self.port.clone(),
            di_user_names: self.di_names.clone(),
            show_di: self.show_di.to_vec(),
            di_pull: self.di_pull.to_vec(),
            show_adc: self.show_adc.to_vec(),
            show_do_ch: self.show_do.to_vec(),
            show_da_ch: self.show_da.to_vec(),
            do_user_names: self.do_names.clone(),
            ad_user_names: self.ad_names.clone(),
            da_user_names: self.da_names.clone(),
            tick_div: self.cfg.tick_div,
            analog: self.cfg.analog,
            decoders: self
                .decoders
                .iter()
                .map(|d| crate::settings::DecoderSetting { cfg: d.cfg.clone(), visible: d.visible })
                .collect(),
            fg: self.fg.to_vec(),
            triggers: self.triggers.clone(),
            tx: self.tx.clone(),
            capture_mode: self.capture_mode.clone(),
            language: self.language,
            terminal: self.term.settings.clone(),
        }
    }

    /// Restores settings (missing or short lists keep the defaults).
    pub fn apply_settings(&mut self, s: crate::settings::Settings) {
        if !s.port.is_empty() && self.ports.iter().any(|p| p.name == s.port) {
            self.port = s.port;
        }
        for (d, v) in self.di_names.iter_mut().zip(s.di_user_names) {
            *d = v;
        }
        for (d, v) in self.show_di.iter_mut().zip(s.show_di) {
            *d = v;
        }
        for (d, v) in self.di_pull.iter_mut().zip(s.di_pull) {
            *d = v;
        }
        self.send_di_pull();
        for (d, v) in self.show_adc.iter_mut().zip(s.show_adc) {
            *d = v;
        }
        for (d, v) in self.show_do.iter_mut().zip(s.show_do_ch) {
            *d = v;
        }
        for (d, v) in self.show_da.iter_mut().zip(s.show_da_ch) {
            *d = v;
        }
        for (names, saved) in [(&mut self.do_names, s.do_user_names), (&mut self.ad_names, s.ad_user_names), (&mut self.da_names, s.da_user_names)] {
            for (d, v) in names.iter_mut().zip(saved) {
                *d = v;
            }
        }
        if TICK_DIVIDERS.contains(&s.tick_div) {
            self.cfg.tick_div = s.tick_div;
        }
        self.cfg.analog = s.analog;
        if !s.decoders.is_empty() {
            self.decoders = s
                .decoders
                .into_iter()
                .map(|d| {
                    let mut slot = DecoderSlot::new(d.cfg);
                    slot.visible = d.visible;
                    slot
                })
                .collect();
            self.table_slot = 0;
        }
        for (d, v) in self.fg.iter_mut().zip(s.fg) {
            *d = v;
        }
        if !s.triggers.is_empty() {
            // settings saved with fewer rules get empty ones added
            self.triggers = trigger_ui::fit_slots(s.triggers);
        }
        if !s.tx.is_empty() {
            // settings saved with fewer messages get new ones added
            let mut tx = s.tx;
            tx.truncate(MAX_SEQ_SLOTS);
            for i in tx.len()..MAX_SEQ_SLOTS {
                tx.push(TxSlot::new(i));
            }
            self.tx = tx;
        }
        self.capture_mode = s.capture_mode;
        self.term.settings = s.terminal;
        self.set_language(s.language);
    }

    /// Sends the DI pull resistors to the device (when connected).
    fn send_di_pull(&mut self) {
        if self.link.is_some() {
            let (up, down) = crate::settings::Pull::masks(&self.di_pull);
            self.send(HostMsg::DiPull { up, down });
        }
    }

    pub fn set_language(&mut self, lang: Lang) {
        self.language = lang;
        crate::i18n::set_lang(lang);
    }

    /// Writes the settings when they changed (checked every few seconds, and on close).
    fn autosave(&mut self, force: bool) {
        if !force && self.last_settings_check.elapsed() < Duration::from_secs(3) {
            return;
        }
        self.last_settings_check = Instant::now();
        let s = self.settings();
        let text = serde_json::to_string(&s).unwrap_or_default();
        if text != self.saved_settings {
            match crate::settings::save(&s) {
                Ok(()) => self.saved_settings = text,
                Err(e) => self.log(tr!("Cannot save the settings: {e}", e = e)),
            }
        }
    }

    fn save_capture(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter(tr!("Replyzer capture"), &["rzcap"])
            .set_file_name("capture.rzcap")
            .save_file()
        else {
            return;
        };
        let r = crate::capture_io::save(&path, &self.capture, &self.settings());
        self.log(match r {
            Ok(()) => tr!("Saved: {path}", path = path.display()),
            Err(e) => tr!("Save failed: {e}", e = e),
        });
    }

    fn open_capture(&mut self) {
        let Some(path) = rfd::FileDialog::new().add_filter(tr!("Replyzer capture"), &["rzcap"]).pick_file() else {
            return;
        };
        match crate::capture_io::load(&path) {
            Ok((cap, s)) => {
                if self.running {
                    self.send(HostMsg::Stop);
                }
                self.running = false;
                // channel names and decoders as they were when the data was taken
                let term = self.term.settings.clone();
                self.apply_settings(s);
                self.term.settings = term;
                self.capture = cap;
                for d in self.decoders.iter_mut().chain(&mut self.tx_decoders) {
                    d.dirty = true;
                }
                self.view.fit(&self.capture);
                self.log(tr!("Opened: {path}", path = path.display()));
            }
            Err(e) => self.log(tr!("Cannot open: {e}", e = e)),
        }
    }

    /// Saves the measurement settings alone (no data). The port, language and AI terminal
    /// belong to this PC and are left out.
    fn save_settings_file(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter(tr!("Replyzer settings"), &["json"])
            .set_file_name("settings.json")
            .save_file()
        else {
            return;
        };
        let mut s = self.settings();
        s.port.clear();
        s.terminal = Default::default();
        let r = serde_json::to_string_pretty(&s)
            .map_err(|e| e.to_string())
            .and_then(|t| std::fs::write(&path, t).map_err(|e| e.to_string()));
        self.log(match r {
            Ok(()) => tr!("Settings saved: {path}", path = path.display()),
            Err(e) => tr!("Cannot save the settings: {e}", e = e),
        });
    }

    fn load_settings_file(&mut self) {
        let Some(path) = rfd::FileDialog::new().add_filter(tr!("Replyzer settings"), &["json"]).pick_file() else {
            return;
        };
        let r = std::fs::read_to_string(&path)
            .map_err(|e| e.to_string())
            .and_then(|t| serde_json::from_str::<crate::settings::Settings>(&t).map_err(|e| e.to_string()));
        match r {
            Ok(mut s) => {
                s.port = self.port.clone();
                s.language = self.language;
                s.terminal = self.term.settings.clone();
                self.apply_settings(s);
                for d in self.decoders.iter_mut().chain(&mut self.tx_decoders) {
                    d.dirty = true;
                }
                self.log(tr!("Settings loaded: {path}", path = path.display()));
            }
            Err(e) => self.log(tr!("Cannot load the settings: {e}", e = e)),
        }
    }

    /// Connect to the demo device and start capturing (`--demo`).
    pub fn start_demo(&mut self) {
        self.connect(Link::open_demo(false));
        self.start();
    }
    fn log(&mut self, s: impl Into<String>) {
        let s = s.into();
        crate::crashlog::log_line(&s);
        self.log.push(s);
        if self.log.len() > 200 {
            self.log.drain(..100);
        }
    }

    fn send(&mut self, m: HostMsg) {
        if let Some(link) = self.link.as_mut() {
            if let Err(e) = link.send(m) {
                self.log(tr!("Send failed: {e}", e = e));
            }
        }
    }

    fn connect(&mut self, link: Link) {
        self.log(tr!("Connected: {name}", name = link.name));
        self.link = Some(link);
        self.info = None;
        self.send(HostMsg::Hello);
    }

    fn start(&mut self) {
        let cfg = self.cfg;
        // rule times are in ticks, so they are (re)sent for the tick rate of this capture
        // outputs and triggers do not exist in fast DI mode
        if !self.fast_di() {
            // sequences first: trigger rules may play them
            self.send_seqs(cfg.tick_hz());
            self.apply_triggers(cfg.tick_hz());
        }
        self.send(HostMsg::Start(cfg));
        self.start_pending = true;
    }

    /// The device reports DO/DA/waveform output only while capturing: start a capture before a
    /// manual output so that it is recorded. The output command is sent after Start, so the
    /// device applies it inside the new capture.
    /// MODE0 switch on: DI only at 50 MHz.
    fn fast_di(&self) -> bool {
        self.info.is_some_and(|i| i.mode & replyzer_protocol::msg::mode::FAST_DI != 0)
    }

    fn ensure_capturing(&mut self) {
        if self.link.is_some() && !self.running && !self.start_pending {
            self.log(tr!("Starting capture automatically to record the output"));
            self.start();
        }
    }

    /// Encodes one message for `tick_hz` and uploads it to sequence `slot`.
    fn send_seq(&mut self, slot: usize, tick_hz: u32) -> bool {
        match self.tx[slot].encode(tick_hz) {
            Ok(ev) => {
                self.send(HostMsg::SetSeq { slot: slot as u8, len: ev.len() as u16 });
                for (k, chunk) in ev.chunks(SEQ_CHUNK).enumerate() {
                    let mut buf = [SeqEv::default(); SEQ_CHUNK];
                    buf[..chunk.len()].copy_from_slice(chunk);
                    self.send(HostMsg::SeqData {
                        slot: slot as u8,
                        index: (k * SEQ_CHUNK) as u16,
                        n: chunk.len() as u8,
                        ev: buf,
                    });
                }
                self.tx_sent[slot] = Some(ev);
                true
            }
            Err(e) => {
                let name = self.tx[slot].name.clone();
                self.log(tr!("Cannot send {name}: {e}", name = name, e = e));
                self.tx_sent[slot] = None;
                false
            }
        }
    }

    /// Uploads the messages that enabled trigger rules send (sequence times are ticks) and the
    /// open-drain pins (I2C). The others are deleted on the device: all sequences share its
    /// pool of `SEQ_POOL_EVENTS` changes. A manual send uploads its message itself.
    fn send_seqs(&mut self, tick_hz: u32) {
        let open_drain = self.tx.iter().fold(0u8, |m, s| m | s.open_drain());
        self.send(HostMsg::DoConfig { open_drain });
        let mut used = [false; MAX_SEQ_SLOTS];
        for t in self.triggers.iter().filter(|t| t.enabled) {
            for st in &t.steps {
                if let trigger_ui::StepKind::Seq { slot } = st.kind {
                    if let Some(u) = used.get_mut(slot as usize) {
                        *u = true;
                    }
                }
            }
        }
        // free first, then upload (so that the freed space can be used)
        for slot in 0..self.tx.len().min(MAX_SEQ_SLOTS) {
            if !used[slot] && self.tx_sent[slot].is_some() {
                self.send(HostMsg::SetSeq { slot: slot as u8, len: 0 });
                self.tx_sent[slot] = None;
            }
        }
        for slot in 0..self.tx.len().min(MAX_SEQ_SLOTS) {
            if used[slot] && !self.tx[slot].data.is_empty() {
                self.send_seq(slot, tick_hz);
            }
        }
    }

    fn tx_panel(&mut self, ui: &mut egui::Ui) {
        let usable = self.link.is_some() && !self.fast_di();
        let hz = if self.running { self.capture.tick_hz } else { self.cfg.tick_hz() };
        ui.label(
            RichText::new(
                tr!("Sends a message as a DO waveform, exact to the tick. A trigger output of type \"Message\" can send it too. I2C pins are open-drain (external pull-ups needed). Other DO outputs during a message come out with its next change (a few µs late at most); the message's own pins are not changed by them."),
            )
            .small(),
        );
        let do_items: Vec<(u8, String)> = (0..DO_CHANNELS as u8).map(|i| (i, format!("DO{i}"))).collect();
        let pin = |ui: &mut egui::Ui, id: (&str, usize), v: &mut u8| {
            egui::ComboBox::from_id_salt(id).width(60.0).selected_text(format!("DO{v}")).show_ui(ui, |ui| {
                for (i, n) in &do_items {
                    ui.selectable_value(v, *i, n);
                }
            });
        };
        let mut send = None;
        for (i, s) in self.tx.iter_mut().enumerate() {
            egui::CollapsingHeader::new(format!("#{i} {}  {}", s.name, s.kind.name()))
                .id_salt(("tx", i))
                .default_open(i == 0)
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.add(egui::TextEdit::singleline(&mut s.name).desired_width(90.0));
                        for k in TxKind::ALL {
                            ui.selectable_value(&mut s.kind, k, k.name());
                        }
                    });
                    egui::Grid::new(("txgrid", i)).num_columns(2).show(ui, |ui| match s.kind {
                        TxKind::Uart => {
                            ui.label("TX");
                            pin(ui, ("u_tx", i), &mut s.uart_pin);
                            ui.end_row();
                            ui.label(tr!("Baud rate"));
                            ui.add(egui::DragValue::new(&mut s.baud).range(50..=2_000_000));
                            ui.end_row();
                            ui.label(tr!("Data / stop"));
                            ui.horizontal(|ui| {
                                ui.add(egui::DragValue::new(&mut s.data_bits).range(5..=9));
                                ui.add(egui::DragValue::new(&mut s.stop_bits).range(1..=2));
                            });
                            ui.end_row();
                            ui.label(tr!("Parity"));
                            ui.horizontal(|ui| {
                                ui.selectable_value(&mut s.parity, ParitySel::None, tr!("None"));
                                ui.selectable_value(&mut s.parity, ParitySel::Even, tr!("Even"));
                                ui.selectable_value(&mut s.parity, ParitySel::Odd, tr!("Odd"));
                            });
                            ui.end_row();
                            ui.label("");
                            ui.checkbox(&mut s.uart_invert, tr!("Inverted"));
                            ui.end_row();
                        }
                        TxKind::Spi => {
                            ui.label("CS");
                            ui.horizontal(|ui| {
                                let mut use_cs = s.spi_cs.is_some();
                                ui.checkbox(&mut use_cs, "");
                                let mut cs = s.spi_cs.unwrap_or(1);
                                if use_cs {
                                    pin(ui, ("s_cs", i), &mut cs);
                                }
                                s.spi_cs = use_cs.then_some(cs);
                            });
                            ui.end_row();
                            ui.label("SCK / MOSI");
                            ui.horizontal(|ui| {
                                pin(ui, ("s_sck", i), &mut s.spi_sck);
                                pin(ui, ("s_mosi", i), &mut s.spi_mosi);
                            });
                            ui.end_row();
                            ui.label(tr!("Clock [Hz]"));
                            ui.add(egui::DragValue::new(&mut s.spi_hz).range(1..=5_000_000));
                            ui.end_row();
                            ui.label(tr!("Mode"));
                            let mut mode = (s.cpol as u8) << 1 | s.cpha as u8;
                            ui.horizontal(|ui| {
                                for m in 0..4u8 {
                                    ui.selectable_value(&mut mode, m, m.to_string());
                                }
                            });
                            s.cpol = mode & 2 != 0;
                            s.cpha = mode & 1 != 0;
                            ui.end_row();
                            ui.label("");
                            ui.checkbox(&mut s.msb_first, tr!("MSB first"));
                            ui.end_row();
                        }
                        TxKind::I2c => {
                            ui.label("SCL / SDA");
                            ui.horizontal(|ui| {
                                pin(ui, ("i_scl", i), &mut s.i2c_scl);
                                pin(ui, ("i_sda", i), &mut s.i2c_sda);
                            });
                            ui.end_row();
                            ui.label(tr!("Clock [Hz]"));
                            ui.add(egui::DragValue::new(&mut s.i2c_hz).range(1..=1_000_000));
                            ui.end_row();
                            ui.label(tr!("Address (7-bit)"));
                            ui.add(egui::DragValue::new(&mut s.i2c_addr).range(0..=0x7F).hexadecimal(2, false, true));
                            ui.end_row();
                            ui.label(tr!("Read count")).on_hover_text(tr!("Bytes read after the write, with a repeated start. 0 = write only"));
                            ui.add(egui::DragValue::new(&mut s.i2c_read).range(0..=64));
                            ui.end_row();
                        }
                    });
                    ui.horizontal(|ui| {
                        ui.checkbox(&mut s.hex, tr!("Hex"));
                        ui.add(
                            egui::TextEdit::singleline(&mut s.data)
                                .desired_width(170.0)
                                .hint_text(if s.hex { "01 A5 FF" } else { "Hello\r\n" }),
                        );
                    });
                    match s.encode(hz) {
                        Ok(ev) => {
                            let len = ev.last().map_or(0, |e| e.offset as u64);
                            ui.label(
                                RichText::new(tr!("{bytes} bytes, {edges} edges, {time}", bytes = s.bytes().map_or(0, |b| b.len()), edges = ev.len(), time = fmt_time(len as f64 / hz as f64)))
                                .small(),
                            );
                        }
                        Err(e) => {
                            ui.colored_label(Color32::from_rgb(255, 90, 90), e);
                        }
                    }
                    ui.add_enabled_ui(usable, |ui| {
                        if ui.button(tr!("Send")).clicked() {
                            send = Some(i);
                        }
                    });
                });
        }
        if let Some(i) = send {
            self.ensure_capturing();
            self.show_do_pins(self.tx[i].pins());
            let hz = if self.running { self.capture.tick_hz } else { self.cfg.tick_hz() };
            let open_drain = self.tx.iter().fold(0u8, |m, s| m | s.open_drain());
            self.send(HostMsg::DoConfig { open_drain });
            if self.send_seq(i, hz) {
                self.send(HostMsg::PlaySeq { slot: i as u8 });
            }
        }
    }

    /// Loads the function generator settings of DAC `ch` into the device (does not start it).
    fn send_wave(&mut self, ch: usize) {
        let (msgs, sent) = self.fg[ch].messages(ch as u8);
        for m in msgs {
            self.send(m);
        }
        self.fg_sent[ch] = Some(sent);
    }

    fn fg_panel(&mut self, ui: &mut egui::Ui) {
        let connected = self.link.is_some() && !self.fast_di();
        ui.label(RichText::new(tr!("Outputs a waveform on DA (updated at 10 kS/s). Add a \"Waveform start/stop\" trigger output to start it at that moment.")).small());
        for ch in 0..2 {
            let id = ("fg", ch);
            egui::CollapsingHeader::new(format!("DA{ch}")).id_salt(id).default_open(ch == 0).show(ui, |ui| {
                let s = &mut self.fg[ch];
                egui::Grid::new(("fggrid", ch)).num_columns(2).show(ui, |ui| {
                    ui.label(tr!("Waveform"));
                    egui::ComboBox::from_id_salt(("fgshape", ch)).selected_text(s.shape.name()).show_ui(ui, |ui| {
                        for sh in Shape::ALL {
                            ui.selectable_value(&mut s.shape, sh, sh.name());
                        }
                    });
                    ui.end_row();
                    ui.label(tr!("Frequency"));
                    ui.add(egui::DragValue::new(&mut s.freq_hz).range(0.0..=25_000.0).speed(1.0).suffix(" Hz"));
                    ui.end_row();
                    ui.label(tr!("Amplitude (peak)"));
                    ui.add(egui::DragValue::new(&mut s.amp_v).range(0.0..=1.65).speed(0.01).suffix(" V"));
                    ui.end_row();
                    ui.label(tr!("Offset"));
                    ui.add(egui::DragValue::new(&mut s.offset_v).range(0.0..=3.3).speed(0.01).suffix(" V"));
                    ui.end_row();
                    if s.shape == Shape::Square {
                        ui.label(tr!("Duty"));
                        ui.add(egui::DragValue::new(&mut s.duty_pct).range(0.0..=100.0).speed(0.5).suffix(" %"));
                        ui.end_row();
                    }
                    ui.label(tr!("Phase"));
                    ui.add(egui::DragValue::new(&mut s.phase_deg).range(0.0..=360.0).speed(1.0).suffix(" °"));
                    ui.end_row();
                    ui.label(tr!("Cycles")).on_hover_text(tr!("0 = run until stopped"));
                    ui.add(egui::DragValue::new(&mut s.cycles).range(0..=1_000_000));
                    ui.end_row();
                });
                if s.shape == Shape::Arbitrary {
                    ui.horizontal(|ui| {
                        ui.label(tr!("Arbitrary waveform, {n} points", n = s.points.len()));
                        if ui.small_button(tr!("Load CSV")).on_hover_text(tr!("Values for one period (one per line, or comma-separated). The min to max range is scaled to the amplitude")).clicked() {
                            if let Some(path) = rfd::FileDialog::new().add_filter(tr!("CSV / text"), &["csv", "txt"]).pick_file() {
                                match std::fs::read_to_string(&path).map_err(|e| e.to_string()).and_then(|t| s.load_points(&t)) {
                                    Ok(n) => self.log.push(tr!("Loaded arbitrary waveform: {n} points ({path})", n = n, path = path.display())),
                                    Err(e) => self.log.push(tr!("Could not load the arbitrary waveform: {e}", e = e)),
                                }
                            }
                        }
                    });
                }
                let f = s.actual_freq();
                let mut note = tr!("Actual frequency {f} Hz", f = format!("{:.3}", f));
                if f > 0.0 {
                    note += &tr!(", {points} points per period", points = format!("{:.1}", replyzer_protocol::analog::ANALOG_HZ as f64 / f));
                }
                ui.label(RichText::new(note).small());
                if s.clips() {
                    ui.colored_label(Color32::from_rgb(255, 170, 60), tr!("Parts outside 0–3.3 V are clipped"));
                }
                if f > 1_600.0 {
                    ui.colored_label(Color32::from_rgb(255, 170, 60), tr!("The RC filter on the DA output (fc 1.6 kHz) reduces the amplitude"));
                }
                ui.add_enabled_ui(connected, |ui| {
                    ui.horizontal(|ui| {
                        if ui.button(tr!("Start")).on_hover_text(tr!("Sends the settings and starts the output (about 1 ms later)")).clicked() {
                            self.ensure_capturing();
                            self.show_da[ch] = true;
                            self.send_wave(ch);
                            self.send(HostMsg::Wave { ch: ch as u8, on: true });
                        }
                        if ui.button(tr!("Stop")).on_hover_text(tr!("Returns to the manual DA value")).clicked() {
                            self.send(HostMsg::Wave { ch: ch as u8, on: false });
                        }
                    });
                });
            });
        }
    }

    /// Sends every slot (enabled → rule, disabled → delete) and arms the enabled ones.
    fn apply_triggers(&mut self, tick_hz: u32) {
        // rules may start waveforms: load the current generator settings first
        for ch in 0..2 {
            self.send_wave(ch);
        }
        let mut mask: RuleMask = 0;
        for i in 0..self.triggers.len().min(MAX_RULES) {
            let slot = &self.triggers[i];
            let rule = if slot.enabled {
                match slot.to_rule(tick_hz) {
                    Ok(r) => {
                        mask |= 1 << i;
                        Some(r)
                    }
                    Err(e) => {
                        let msg = tr!("Cannot send trigger #{i}: {e}", i = i, e = e);
                        self.log(msg);
                        None
                    }
                }
            } else {
                None
            };
            self.send(HostMsg::SetRule { idx: i as u8, rule });
        }
        self.send(HostMsg::Arm { mask });
        if mask != 0 {
            self.log(tr!("Triggers written: armed {mask}", mask = trigger_ui::mask_text(mask)));
        }
    }

    fn trigger_panel(&mut self, ui: &mut egui::Ui) {
        let mut fires = [0usize; MAX_RULES];
        for &(_, r) in &self.capture.fired {
            if let Some(f) = fires.get_mut(r as usize) {
                *f += 1;
            }
        }
        let usable = self.link.is_some() && !self.fast_di();
        let di_labels = self.di_labels();
        let act = trigger_ui::show(
            ui,
            &mut self.triggers,
            &di_labels,
            &fires,
            self.status.armed,
            self.status.late,
            usable,
        );
        if act.apply {
            let hz = if self.running { self.capture.tick_hz } else { self.cfg.tick_hz() };
            self.send_seqs(hz);
            self.apply_triggers(hz);
            self.send(HostMsg::GetStatus);
        }
        if act.disarm {
            self.send(HostMsg::Arm { mask: 0 });
            self.send(HostMsg::GetStatus);
        }
        if act.save {
            if let Some(path) = rfd::FileDialog::new().add_filter(tr!("Trigger settings"), &["json"]).set_file_name("trigger.json").save_file() {
                let r = serde_json::to_string_pretty(&self.triggers)
                    .map_err(|e| e.to_string())
                    .and_then(|s| std::fs::write(&path, s).map_err(|e| e.to_string()));
                self.log(match r {
                    Ok(()) => tr!("Trigger settings saved: {path}", path = path.display()),
                    Err(e) => tr!("Save failed: {e}", e = e),
                });
            }
        }
        if act.load {
            if let Some(path) = rfd::FileDialog::new().add_filter(tr!("Trigger settings"), &["json"]).pick_file() {
                let r = std::fs::read_to_string(&path)
                    .map_err(|e| e.to_string())
                    .and_then(|s| serde_json::from_str::<Vec<TrigSlot>>(&s).map_err(|e| e.to_string()));
                match r {
                    Ok(v) => {
                        self.triggers = trigger_ui::fit_slots(v);
                        self.log(tr!("Trigger settings loaded: {path}", path = path.display()));
                    }
                    Err(e) => self.log(tr!("Load failed: {e}", e = e)),
                }
            }
        }
    }

    /// Reboots the device into its USB bootloader and copies the chosen file to it.
    fn firmware_update(&mut self) {
        let start_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../firmware/target/thumbv6m-none-eabi/release");
        let Some(path) = rfd::FileDialog::new()
            .add_filter(tr!("Firmware (UF2 / ELF)"), &["uf2", "elf", ""])
            .set_directory(&start_dir)
            .pick_file()
        else {
            return;
        };
        let uf2 = match crate::fwupdate::load(&path) {
            Ok(u) => u,
            Err(e) => {
                self.log(tr!("Firmware update: {e}", e = e));
                return;
            }
        };
        self.log(tr!("Firmware update: {path} ({kib} KiB). Restarting into the bootloader", path = path.display(), kib = uf2.len() / 1024));
        if self.running {
            self.send(HostMsg::Stop);
        }
        self.send(HostMsg::Reboot { bootsel: true });
        self.link = None;
        self.running = false;
        self.start_pending = false;
        self.info = None;
        let (tx, rx) = std::sync::mpsc::channel();
        self.fw_rx = Some(rx);
        std::thread::spawn(move || {
            let mut log = |s: String| {
                let _ = tx.send(s);
            };
            match crate::fwupdate::write_to_bootloader(&uf2, Duration::from_secs(20), &mut log) {
                Ok(()) => log(tr!("Firmware update: done. Press \"Connect\" in a few seconds").into()),
                Err(e) => log(tr!("Firmware update failed: {e}", e = e)),
            }
        });
    }

    fn poll_link(&mut self) {
        if let Some(rx) = &self.fw_rx {
            let lines: Vec<String> = rx.try_iter().collect();
            for l in lines {
                self.log(l);
            }
        }
        let Some(link) = self.link.as_ref() else { return };
        let msgs: Vec<Incoming> = link.try_iter().collect();
        for m in msgs {
            match m {
                Incoming::Info(i) => {
                    self.log(tr!("Device: protocol {protocol} fw {fw} fpga {fpga}", protocol = format!("{:04X}", i.protocol), fw = format!("{:04X}", i.firmware), fpga = format!("{:04X}", i.fpga)));
                    if let Some(c) = &i.crash {
                        self.log(tr!("The device restarted after a crash: {what}", what = crate::crashlog::device_crash_text(c)));
                    }
                    let fast = i.mode & replyzer_protocol::msg::mode::FAST_DI != 0;
                    if fast {
                        self.log(tr!("Fast DI mode (MODE0 = ON): DI 8 ch at 50 MHz. DO, AD, DA, waveforms and triggers are not available"));
                    }
                    if !fast && i.fpga != replyzer_protocol::analog::FPGA_FRAME_VERSION {
                        self.log(tr!("Warning: the FPGA version is not {version}. AD/DA will not work (update the bitstream)", version = format!("{:04X}", replyzer_protocol::analog::FPGA_FRAME_VERSION)));
                    }
                    // calibration of this board
                    let key = crate::settings::board_key(&i.board_id);
                    match &i.cal {
                        Some(c) => {
                            crate::capture::set_calibration(crate::capture::Calibration::from_device(c));
                            self.log(tr!("Board {key}: using the calibration stored in the board", key = key));
                        }
                        None => {
                            crate::capture::set_calibration(Default::default());
                            if !fast {
                                self.log(tr!("Board {key}: not calibrated (run the assembly check & calibration)", key = key));
                            }
                        }
                    }
                    self.info = Some(i);
                    // the device starts with every DI pulled down
                    self.send_di_pull();
                }
                Incoming::Status(s) => self.status = s,
                Incoming::Started { tick_hz, analog_period } => {
                    self.capture = Capture::new(tick_hz, analog_period);
                    self.seq_windows.clear();
                    self.running = true;
                    self.start_pending = false;
                    for d in self.decoders.iter_mut().chain(&mut self.tx_decoders) {
                        d.dirty = true;
                    }
                    self.view.follow = true;
                    self.view.tpp = 0.010 * tick_hz as f64 / self.view.plot_width.max(1.0) as f64;
                    self.trig_at = None;
                    self.stop_at = None;
                    self.external = std::mem::take(&mut self.bridge_start);
                    if self.external {
                        self.log(tr!("Capture started by the AI (MCP): {rate}", rate = fmt_freq(tick_hz as f64)));
                        continue;
                    }
                    self.log(tr!("Capture started: {rate}", rate = fmt_freq(tick_hz as f64)));
                    use crate::settings::CaptureKind;
                    if self.capture_mode.kind == CaptureKind::Timed {
                        self.stop_at = Some((self.capture_mode.seconds * tick_hz as f64) as u64);
                    }
                    if self.capture_mode.kind == CaptureKind::Single {
                        let r = self.capture_mode.rule;
                        if !self.triggers.get(r).is_some_and(|t| t.enabled) {
                            self.log(tr!("Single trigger: trigger #{r} is not enabled (set it in Triggers / actions)", r = r));
                        } else {
                            self.log(tr!("Single trigger: waiting for #{r} to fire", r = r));
                        }
                    }
                }
                Incoming::Stopped { tick } => {
                    self.capture.heartbeat(tick);
                    self.running = false;
                    self.start_pending = false;
                    self.log(tr!("Capture stopped"));
                    self.finish_capture_mode();
                }
                Incoming::Di(v) => {
                    for (t, l) in v {
                        self.capture.push_di(t, l);
                    }
                }
                Incoming::Analog(v) => {
                    for s in v {
                        self.capture.push_analog(s);
                    }
                }
                Incoming::Heartbeat { tick, .. } => self.capture.heartbeat(tick),
                Incoming::DoEvent { tick, levels } => {
                    let ev = &mut self.capture.do_ev;
                    let pos = ev.partition_point(|e| e.0 <= tick);
                    let before = if pos == 0 { 0 } else { ev[pos - 1].1 };
                    ev.insert(pos, (tick, levels));
                    // A change during a message: the device wrote it into the message's remaining
                    // events. The events drawn from the message still have the old bits: fix them.
                    if let Some(&(_, end)) = self.seq_windows.iter().find(|w| w.0 <= tick && tick <= w.1) {
                        let changed = levels ^ before;
                        for e in ev[pos + 1..].iter_mut().take_while(|e| e.0 <= end) {
                            e.1 = (e.1 & !changed) | (levels & changed);
                        }
                    }
                }
                Incoming::DaEvent { tick, ch } => {
                    let ev = &mut self.capture.da_ev;
                    let pos = ev.partition_point(|e| e.0 <= tick);
                    ev.insert(pos, (tick, ch));
                }
                Incoming::Wave { tick, ch, on } => {
                    let sent = self.fg_sent.get(ch as usize).cloned().flatten();
                    self.capture.wave_event(tick, ch, on, sent);
                }
                Incoming::SeqPlayed { slot, tick } => {
                    // the device played what we uploaded: draw it on the DO lanes
                    if let Some(ev) = self.tx_sent.get(slot as usize).cloned().flatten() {
                        let do_ev = &mut self.capture.do_ev;
                        let i = do_ev.partition_point(|e| e.0 <= tick);
                        let before = if i == 0 { 0 } else { do_ev[i - 1].1 };
                        let mut end = tick;
                        for e in crate::txproto::play(&ev, tick, before) {
                            let pos = do_ev.partition_point(|x| x.0 <= e.0);
                            do_ev.insert(pos, e);
                            end = end.max(e.0);
                        }
                        self.seq_windows.push((tick, end));
                    }
                }
                Incoming::Fired { rule, tick } => {
                    let f = &mut self.capture.fired;
                    let pos = f.partition_point(|e| e.0 <= tick);
                    f.insert(pos, (tick, rule));
                    let m = &self.capture_mode;
                    if !self.external && m.kind == crate::settings::CaptureKind::Single && self.trig_at.is_none() && rule as usize == m.rule {
                        self.trig_at = Some(tick);
                        self.stop_at = Some(tick + (m.post_ms * 1e-3 * self.capture.tick_hz as f64) as u64);
                    }
                }
                Incoming::CalSaved => {
                    if let Some((c, summary)) = self.wizard.cal_pending.take() {
                        crate::capture::set_calibration(c);
                        if let Some(i) = &mut self.info {
                            i.cal = Some(c.to_device());
                        }
                        self.wizard.msg = summary;
                        self.wizard.page = WizPage::Done;
                        self.log(tr!("Calibration saved in the board"));
                    }
                }
                Incoming::Nack { cmd, code } if cmd == replyzer_protocol::msg::ty::SET_CAL => {
                    self.wizard.cal_pending = None;
                    self.wizard.msg = if code == replyzer_protocol::msg::nack::BUSY {
                        tr!("Could not save the calibration: the device is capturing. Press Record again").into()
                    } else {
                        tr!("Could not write the calibration to the board's flash (code {code}). Press Record again", code = code)
                    };
                }
                Incoming::Nack { cmd, code } if cmd == replyzer_protocol::msg::ty::SET_SEQ && code == replyzer_protocol::msg::nack::NO_ROOM => {
                    self.log(tr!("A message does not fit: the messages used by the triggers are {n} edges in all at most. Shorten the messages or use fewer", n = replyzer_protocol::seq::SEQ_POOL_EVENTS));
                }
                Incoming::Nack { cmd, code } => self.log(format!("NACK cmd={cmd:02X} code={code}")),
                Incoming::Log(s) => self.log(format!("FW: {s}")),
                Incoming::Error(s) => self.log(s),
                Incoming::Closed(s) => {
                    self.log(tr!("Disconnected: {s}", s = s));
                    self.link = None;
                    self.running = false;
                    self.start_pending = false;
                    return;
                }
            }
        }
        if self.last_status_req.elapsed() > Duration::from_secs(1) {
            self.last_status_req = Instant::now();
            self.send(HostMsg::GetStatus);
        }
    }

    /// Mode selector next to the start button.
    fn capture_mode_ui(&mut self, ui: &mut egui::Ui) {
        use crate::settings::CaptureKind;
        let m = &mut self.capture_mode;
        egui::ComboBox::from_id_salt("capmode")
            .width(70.0)
            .selected_text(match m.kind {
                CaptureKind::Continuous => tr!("Continuous"),
                CaptureKind::Single => tr!("Single trigger"),
                CaptureKind::Timed => tr!("Timed"),
            })
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut m.kind, CaptureKind::Continuous, tr!("Continuous"));
                ui.selectable_value(&mut m.kind, CaptureKind::Single, tr!("Single trigger"))
                    .on_hover_text(tr!("Stops when a trigger/action rule fires, keeping only the time around it"));
                ui.selectable_value(&mut m.kind, CaptureKind::Timed, tr!("Timed"));
            });
        match m.kind {
            CaptureKind::Continuous => {}
            CaptureKind::Single => {
                egui::ComboBox::from_id_salt("caprule").width(40.0).selected_text(format!("#{}", m.rule)).show_ui(ui, |ui| {
                    for r in 0..MAX_RULES {
                        ui.selectable_value(&mut m.rule, r, format!("#{r}"));
                    }
                });
                ui.label(tr!("Before"));
                ui.add(egui::DragValue::new(&mut m.pre_ms).range(0.0..=10_000.0).speed(1.0).suffix(" ms"));
                ui.label(tr!("After"));
                ui.add(egui::DragValue::new(&mut m.post_ms).range(0.0..=60_000.0).speed(1.0).suffix(" ms"));
            }
            CaptureKind::Timed => {
                ui.add(egui::DragValue::new(&mut m.seconds).range(0.001..=3600.0).speed(0.1).suffix(" s"));
            }
        }
    }

    /// After a single-shot / timed capture stopped: cut the data to the requested window.
    fn finish_capture_mode(&mut self) {
        use crate::settings::CaptureKind;
        let hz = self.capture.tick_hz as f64;
        let m = self.capture_mode.clone();
        if self.external {
            self.view.fit(&self.capture);
            return;
        }
        match m.kind {
            CaptureKind::Continuous => return,
            CaptureKind::Single => {
                let Some(t) = self.trig_at else {
                    self.log(tr!("Single trigger: stopped without firing"));
                    return;
                };
                let pre = (m.pre_ms * 1e-3 * hz) as u64;
                let post = (m.post_ms * 1e-3 * hz) as u64;
                self.capture.drop_before(t.saturating_sub(pre));
                self.capture.drop_after(t + post);
                self.view.cursor[0] = Some(t as f64);
                self.log(tr!("Single trigger: fired at {time}, kept {pre} ms before / {post} ms after", time = fmt_time(t as f64 / hz), pre = m.pre_ms, post = m.post_ms));
            }
            CaptureKind::Timed => {
                self.capture.drop_after((m.seconds * hz) as u64);
            }
        }
        for d in self.decoders.iter_mut().chain(&mut self.tx_decoders) {
            d.dirty = true;
        }
        self.view.fit(&self.capture);
    }

    fn update_decoders(&mut self) {
        let mut removed = self.capture.trim();
        if self.running {
            let hz = self.capture.tick_hz as f64;
            let m = &self.capture_mode;
            // single shot, still waiting: keep only what the pre-trigger time needs
            if !self.external && m.kind == crate::settings::CaptureKind::Single && self.trig_at.is_none() {
                let keep = (m.pre_ms * 1e-3 * hz * 1.5) as u64 + hz as u64 / 10;
                if self.capture.end_tick > 2 * keep {
                    removed += self.capture.drop_before(self.capture.end_tick - keep);
                }
            }
            if self.stop_at.is_some_and(|s| self.capture.end_tick >= s) {
                self.stop_at = None;
                self.send(HostMsg::Stop);
            }
        }
        let cap = &self.capture;
        for s in &mut self.decoders {
            if removed > 0 {
                s.fed = s.fed.saturating_sub(removed);
                s.events.retain(|e| e.end >= cap.begin_tick);
            }
            if s.dirty {
                s.dec = s.cfg.build(cap.tick_hz);
                s.events.clear();
                s.fed = 0;
                s.dirty = false;
            }
            let di = &cap.di;
            for i in s.fed..di.len() {
                let prev = if i == 0 { di[0].1 } else { di[i - 1].1 };
                s.dec.feed(di[i].0, prev, di[i].1, &mut s.events);
            }
            s.fed = di.len();
            s.dec.advance(cap.end_tick, &mut s.events);
        }

        // what we send on DO: one decoder per distinct message setting (also for captures opened
        // from a file, where the device's messages are unknown). Its lane is always shown.
        let mut want: Vec<decode::Config> = Vec::new();
        for slot in &self.tx {
            let c = tx_decoder_config(slot);
            if !want.contains(&c) {
                want.push(c);
            }
        }
        if want.len() != self.tx_decoders.len() || want.iter().zip(&self.tx_decoders).any(|(c, d)| *c != d.cfg) {
            self.tx_decoders = want.into_iter().map(DecoderSlot::new_tx).collect();
        }
        // DO records are inserted in the middle too (messages, outputs during a message):
        // decode them again from the start whenever they change
        let ev = &cap.do_ev;
        for s in &mut self.tx_decoders {
            if s.dirty || removed > 0 || s.fed != ev.len() {
                s.dec = s.cfg.build(cap.tick_hz);
                s.events.clear();
                for i in 0..ev.len() {
                    let prev = if i == 0 { ev[0].1 } else { ev[i - 1].1 };
                    s.dec.feed(ev[i].0, prev, ev[i].1, &mut s.events);
                }
                s.fed = ev.len();
                s.dirty = false;
            }
            s.dec.advance(cap.end_tick, &mut s.events);
        }
    }

    /// "DI0" or "DI0 name", per DI channel (lanes, signal choices, VCD).
    fn di_labels(&self) -> Vec<String> {
        self.di_names.iter().enumerate().map(|(i, n)| ch_label("DI", i, n)).collect()
    }

    /// Shows the lanes of the DO pins in `mask` (an output on them is being used).
    fn show_do_pins(&mut self, mask: u8) {
        for (ch, s) in self.show_do.iter_mut().enumerate() {
            *s |= mask >> ch & 1 != 0;
        }
    }

    /// The decoders in the table's list: those of DI, then those of the messages sent on DO.
    fn table_decoders(&self) -> impl Iterator<Item = &DecoderSlot> {
        self.decoders.iter().chain(&self.tx_decoders)
    }

    fn lanes(&self) -> Vec<Lane> {
        let mut v = Vec::new();
        let di_color = Color32::from_rgb(90, 220, 120);
        for ch in 0..DI_CHANNELS {
            if self.show_di[ch] {
                v.push(Lane { kind: LaneKind::Di(ch as u8), label: ch_label("DI", ch, &self.di_names[ch]), color: di_color });
            }
        }
        for ch in 0..DO_CHANNELS {
            if self.show_do[ch] {
                v.push(Lane {
                    kind: LaneKind::Do(ch as u8),
                    label: ch_label("DO", ch, &self.do_names[ch]),
                    color: Color32::from_rgb(240, 170, 60),
                });
            }
        }
        // protocol decoders: received (DI), then sent (DO). Slot numbers as in `show`'s list.
        for (i, s) in self.table_decoders().enumerate() {
            if !s.visible {
                continue;
            }
            for (k, name) in s.lane_names().iter().enumerate() {
                // DI: every lane, also of a signal not assigned yet (so that it is seen to exist).
                // DO: what we send only (MISO comes from the other side, on DI).
                let has_lane = match &s.cfg {
                    decode::Config::Spi(c) if s.tx => if k == 0 { c.mosi.is_some() } else { c.miso.is_some() },
                    _ => true,
                };
                if has_lane {
                    let label = match (&s.cfg, s.tx) {
                        (decode::Config::Uart(_), _) => format!("{} {name}", s.cfg.kind_name()),
                        (_, true) => format!("{} TX {name}", s.cfg.kind_name()),
                        (_, false) => format!("{} {name}", s.cfg.kind_name()),
                    };
                    v.push(Lane {
                        kind: LaneKind::Decoder { slot: i, lane: k as u8 },
                        label,
                        color: DECODER_COLORS[i % DECODER_COLORS.len()],
                    });
                }
            }
        }
        let adc_colors = [Color32::from_rgb(255, 150, 70), Color32::from_rgb(90, 180, 255)];
        for ch in 0..2 {
            // AD disabled for this capture: no lane
            if self.show_adc[ch] && self.capture.analog_period != 0 {
                v.push(Lane { kind: LaneKind::Adc(ch as u8), label: ch_label("AD", ch, &self.ad_names[ch]), color: adc_colors[ch] });
            }
        }
        for ch in 0..2 {
            if self.show_da[ch] {
                v.push(Lane {
                    kind: LaneKind::Dac(ch as u8),
                    label: ch_label("DA", ch, &self.da_names[ch]),
                    color: adc_colors[ch].gamma_multiply(0.7),
                });
            }
        }
        v
    }

    // ---- UI sections -----------------------------------------------------------

    fn toolbar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.label(tr!("Port"));
            let selected = self
                .ports
                .iter()
                .find(|p| p.name == self.port)
                .map(|p| p.label.clone())
                .unwrap_or_else(|| tr!("(no port)").into());
            egui::ComboBox::from_id_salt("port").width(260.0).selected_text(selected).show_ui(ui, |ui| {
                for p in &self.ports {
                    let label = if p.is_shrike { format!("★ {}", p.label) } else { p.label.clone() };
                    ui.selectable_value(&mut self.port, p.name.clone(), label);
                }
            });
            if ui.button("🔄").on_hover_text(tr!("Refresh the port list")).clicked() {
                self.ports = list_ports();
            }
            if self.link.is_none() {
                if ui.button(tr!("Connect")).clicked() && !self.port.is_empty() {
                    self.connect_selected_port();
                }
                if ui.button(tr!("Connect demo")).on_hover_text(tr!("Simulated device for trying the app without hardware")).clicked() {
                    self.connect(Link::open_demo(false));
                }
            } else {
                if ui.button(tr!("Disconnect")).clicked() {
                    if self.running {
                        self.send(HostMsg::Stop);
                    }
                    self.link = None;
                    self.running = false;
                    self.start_pending = false;
                    self.log(tr!("Disconnected"));
                }
                let name = self.link.as_ref().map(|l| l.name.clone()).unwrap_or_default();
                match &self.info {
                    Some(i) => ui.label(format!("{name}  FW {:04X} / FPGA {:04X}", i.firmware, i.fpga)),
                    None => ui.label(tr!("{name}  waiting for reply…", name = name)),
                };
                if ui.button(tr!("Assembly check & calibration…")).clicked() {
                    self.wizard.open = true;
                }
                if ui
                    .button(tr!("Update firmware…"))
                    .on_hover_text(tr!("Choose a UF2 or ELF file to write (the FPGA bitstream is updated with it). Not available in sigrok-compatible mode"))
                    .clicked()
                {
                    self.firmware_update();
                }
            }
            if self.status.overflow != 0 || self.status.dropped_di > 0 {
                ui.label(
                    RichText::new(tr!(
                        "⚠ Dropped DI {di} / AD {ad}",
                        di = self.status.dropped_di,
                        ad = self.status.dropped_analog
                    ))
                    .color(Color32::from_rgb(255, 120, 80)),
                );
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let open = &mut self.term.settings.open;
                let label = if *open { tr!("AI ▶") } else { tr!("◀ AI") };
                if ui
                    .selectable_label(*open, label)
                    .on_hover_text(tr!("Show / hide the AI terminal (Claude Code or Codex with the Replyzer tools)"))
                    .clicked()
                {
                    *open = !*open;
                }
                self.language_menu(ui);
            });
        });
        ui.horizontal_wrapped(|ui| {
            let connected = self.link.is_some();
            if self.running {
                if ui.button(RichText::new(tr!("■ Stop")).strong()).clicked() {
                    self.send(HostMsg::Stop);
                }
            } else if ui.add_enabled(connected, egui::Button::new(RichText::new(tr!("▶ Start")).strong())).clicked() {
                self.start();
            }
            ui.add_enabled_ui(!self.running, |ui| self.capture_mode_ui(ui));
            ui.separator();
            ui.add_enabled_ui(!self.running, |ui| {
                ui.label(tr!("DI sample rate"));
                egui::ComboBox::from_id_salt("tick")
                    .selected_text(fmt_freq(self.cfg.tick_hz() as f64))
                    .show_ui(ui, |ui| {
                        for d in TICK_DIVIDERS {
                            let hz = BASE_TICK_HZ / d as u32;
                            ui.selectable_value(&mut self.cfg.tick_div, d, format!("{} ({})", fmt_freq(hz as f64), fmt_time(1.0 / hz as f64)));
                        }
                    });
                ui.checkbox(&mut self.cfg.analog, "AD 10 kS/s")
                    .on_hover_text(tr!("Record AD0 / AD1 (10 kS/s). DA works also when AD is off"));
            });
            ui.separator();
            if ui.button(tr!("Open…")).on_hover_text(tr!("Open a saved capture (its settings are restored too)")).clicked() {
                self.open_capture();
            }
            if ui.add_enabled(!self.capture.is_empty(), egui::Button::new(tr!("Save…"))).on_hover_text(tr!("Save the capture and the settings")).clicked() {
                self.save_capture();
            }
            ui.add_enabled_ui(!self.running, |ui| {
                ui.menu_button(tr!("Settings"), |ui| {
                    if ui.button(tr!("Load settings…")).on_hover_text(tr!("Load capture, channel, decoder, generator, trigger and transmit settings")).clicked() {
                        ui.close();
                        self.load_settings_file();
                    }
                    if ui.button(tr!("Save settings…")).on_hover_text(tr!("Save the current settings without the data")).clicked() {
                        ui.close();
                        self.save_settings_file();
                    }
                });
            });
            ui.separator();
            if ui.button(tr!("Fit")).clicked() {
                self.view.fit(&self.capture);
            }
            for (label, span_s) in [("10µs", 10e-6), ("1ms", 1e-3), ("10ms", 10e-3), ("100ms", 0.1)] {
                if ui.small_button(label).clicked() {
                    self.view.set_span(span_s * self.capture.tick_hz as f64);
                }
            }
            ui.checkbox(&mut self.view.follow, tr!("Follow latest"));
            ui.separator();
            ui.label(waveform::cursor_text(&self.view, self.capture.tick_hz));
            ui.separator();
            ui.label(tr!(
                "{length}  DI {di} changes  AD {ad} samples ({period} period)",
                length = fmt_time(self.capture.seconds(self.capture.end_tick as f64)),
                di = self.capture.di.len(),
                ad = self.capture.analog.len(),
                period = fmt_time(self.capture.seconds(self.capture.analog_period as f64))
            ));
        });
    }

    fn language_menu(&mut self, ui: &mut egui::Ui) {
        let mut sel = self.language;
        egui::ComboBox::from_id_salt("lang").selected_text(format!("🌐 {}", sel.native_name())).show_ui(ui, |ui| {
            for l in Lang::ALL {
                ui.selectable_value(&mut sel, l, l.native_name());
            }
        });
        if sel != self.language {
            self.set_language(sel);
        }
    }

    fn side_panel(&mut self, ui: &mut egui::Ui) {
        egui::ScrollArea::vertical().show(ui, |ui| {
            egui::CollapsingHeader::new(tr!("Channels")).id_salt("Channels").default_open(true).show(ui, |ui| {
                use crate::settings::Pull;
                let pull_name = |p: Pull| match p {
                    Pull::Down => tr!("Pull-down"),
                    Pull::Up => tr!("Pull-up"),
                    Pull::None => tr!("No pull"),
                };
                let mut pull_changed = false;
                // checkbox (lane shown), the fixed channel name, then a free name
                let fixed = |ui: &mut egui::Ui, show: &mut bool, label: String| {
                    ui.checkbox(show, "");
                    ui.add_sized([28.0, 18.0], egui::Label::new(RichText::new(label).monospace()));
                };
                let hint = tr!("Name");
                for ch in 0..DI_CHANNELS {
                    ui.horizontal(|ui| {
                        fixed(ui, &mut self.show_di[ch], format!("DI{ch}"));
                        ui.add(egui::TextEdit::singleline(&mut self.di_names[ch]).desired_width(118.0).hint_text(hint));
                        egui::ComboBox::from_id_salt(("di_pull", ch))
                            .width(90.0)
                            .selected_text(pull_name(self.di_pull[ch]))
                            .show_ui(ui, |ui| {
                                for p in Pull::ALL {
                                    pull_changed |= ui.selectable_value(&mut self.di_pull[ch], p, pull_name(p)).changed();
                                }
                            })
                            .response
                            .on_hover_text(tr!("Internal pull resistor of the input (about 50 kΩ). Pull-up: a switch or open-drain output to GND can be read. Pull-down: an open input reads Low"));
                    });
                }
                if pull_changed {
                    self.send_di_pull();
                }
                // DO, AD, DA: shown or not, and the name (in the order of the lanes)
                let named = |p: &'static str| move |(i, x)| (p, i, x);
                let rows = self
                    .show_do
                    .iter_mut()
                    .zip(&mut self.do_names)
                    .enumerate()
                    .map(named("DO"))
                    .chain(self.show_adc.iter_mut().zip(&mut self.ad_names).enumerate().map(named("AD")))
                    .chain(self.show_da.iter_mut().zip(&mut self.da_names).enumerate().map(named("DA")));
                for (prefix, ch, (show, name)) in rows {
                    ui.horizontal(|ui| {
                        fixed(ui, show, format!("{prefix}{ch}"));
                        ui.add(egui::TextEdit::singleline(name).desired_width(118.0).hint_text(hint));
                    });
                }
            });

            egui::CollapsingHeader::new(tr!("Protocol decoders")).id_salt("Protocol decoders").default_open(true).show(ui, |ui| {
                self.decoder_settings(ui);
            });

            egui::CollapsingHeader::new(tr!("Manual output")).id_salt("Manual output").default_open(true).show(ui, |ui| {
                self.manual_output(ui);
            });

            egui::CollapsingHeader::new(tr!("Function generator")).id_salt("Function generator").default_open(false).show(ui, |ui| {
                self.fg_panel(ui);
            });

            egui::CollapsingHeader::new(tr!("Send messages (UART / SPI / I2C)")).id_salt("Send messages (UART / SPI / I2C)").default_open(false).show(ui, |ui| {
                self.tx_panel(ui);
            });

            egui::CollapsingHeader::new(tr!("Triggers / actions")).id_salt("Triggers / actions").default_open(false).show(ui, |ui| {
                self.trigger_panel(ui);
            });

            egui::CollapsingHeader::new(tr!("Log")).id_salt("Log").default_open(false).show(ui, |ui| {
                for l in self.log.iter().rev().take(50) {
                    ui.label(RichText::new(l).small());
                }
            });
        });
    }

    fn channel_combo(ui: &mut egui::Ui, id: impl std::hash::Hash, names: &[String], ch: &mut u8) {
        egui::ComboBox::from_id_salt(id)
            .width(130.0)
            .selected_text(names[*ch as usize].clone())
            .show_ui(ui, |ui| {
                for (i, n) in names.iter().enumerate() {
                    ui.selectable_value(ch, i as u8, n);
                }
            });
    }

    fn opt_channel_combo(ui: &mut egui::Ui, id: impl std::hash::Hash, names: &[String], ch: &mut Option<u8>) {
        egui::ComboBox::from_id_salt(id)
            .width(130.0)
            .selected_text(ch.map(|c| names[c as usize].clone()).unwrap_or_else(|| tr!("None").into()))
            .show_ui(ui, |ui| {
                ui.selectable_value(ch, None, tr!("None"));
                for (i, n) in names.iter().enumerate() {
                    ui.selectable_value(ch, Some(i as u8), n);
                }
            });
    }

    fn decoder_settings(&mut self, ui: &mut egui::Ui) {
        let names = self.di_labels();
        let mut remove = None;
        for (i, slot) in self.decoders.iter_mut().enumerate() {
            let before = slot.cfg.clone();
            let id = ui.make_persistent_id(("dec", i));
            egui::CollapsingHeader::new(RichText::new(format!("#{} {}", i + 1, slot.cfg.kind_name())).color(DECODER_COLORS[i % DECODER_COLORS.len()]))
                .id_salt(id)
                .default_open(false)
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.checkbox(&mut slot.visible, tr!("Show"));
                        if ui.small_button(tr!("Delete")).clicked() {
                            remove = Some(i);
                        }
                    });
                    egui::Grid::new(("decgrid", i)).num_columns(2).show(ui, |ui| match &mut slot.cfg {
                        decode::Config::Uart(c) => {
                            ui.label(tr!("Signal"));
                            Self::channel_combo(ui, ("u_ch", i), &names, &mut c.ch);
                            ui.end_row();
                            ui.label(tr!("Baud rate"));
                            ui.add(egui::DragValue::new(&mut c.baud).range(50..=10_000_000));
                            ui.end_row();
                            ui.label(tr!("Data bits"));
                            ui.add(egui::DragValue::new(&mut c.data_bits).range(5..=9));
                            ui.end_row();
                            ui.label(tr!("Parity"));
                            ui.horizontal(|ui| {
                                ui.selectable_value(&mut c.parity, Parity::None, tr!("None"));
                                ui.selectable_value(&mut c.parity, Parity::Even, tr!("Even"));
                                ui.selectable_value(&mut c.parity, Parity::Odd, tr!("Odd"));
                            });
                            ui.end_row();
                            ui.label(tr!("Stop bits"));
                            ui.add(egui::DragValue::new(&mut c.stop_bits).range(1..=2));
                            ui.end_row();
                            ui.label("");
                            ui.checkbox(&mut c.invert, tr!("Inverted"));
                            ui.end_row();
                        }
                        decode::Config::Spi(c) => {
                            ui.label("CS");
                            Self::opt_channel_combo(ui, ("s_cs", i), &names, &mut c.cs);
                            ui.end_row();
                            ui.label("SCK");
                            Self::channel_combo(ui, ("s_sck", i), &names, &mut c.sck);
                            ui.end_row();
                            ui.label("MOSI");
                            Self::opt_channel_combo(ui, ("s_mosi", i), &names, &mut c.mosi);
                            ui.end_row();
                            ui.label("MISO");
                            Self::opt_channel_combo(ui, ("s_miso", i), &names, &mut c.miso);
                            ui.end_row();
                            ui.label(tr!("Mode"));
                            let mut mode = (c.cpol as u8) << 1 | c.cpha as u8;
                            ui.horizontal(|ui| {
                                for m in 0..4u8 {
                                    ui.selectable_value(&mut mode, m, m.to_string());
                                }
                            });
                            c.cpol = mode & 2 != 0;
                            c.cpha = mode & 1 != 0;
                            ui.end_row();
                            ui.label(tr!("Bits"));
                            ui.add(egui::DragValue::new(&mut c.bits).range(4..=32));
                            ui.end_row();
                            ui.label("");
                            ui.checkbox(&mut c.msb_first, tr!("MSB first"));
                            ui.end_row();
                        }
                        decode::Config::I2c(c) => {
                            ui.label("SCL");
                            Self::channel_combo(ui, ("i_scl", i), &names, &mut c.scl);
                            ui.end_row();
                            ui.label("SDA");
                            Self::channel_combo(ui, ("i_sda", i), &names, &mut c.sda);
                            ui.end_row();
                        }
                    });
                });
            if slot.cfg != before {
                slot.dirty = true;
            }
        }
        if let Some(i) = remove {
            self.decoders.remove(i);
            self.table_slot = self.table_slot.min(self.decoders.len().saturating_sub(1));
        }
        ui.horizontal(|ui| {
            ui.label(tr!("Add:"));
            if ui.button("UART").clicked() {
                self.decoders.push(DecoderSlot::new(decode::Config::Uart(Default::default())));
            }
            if ui.button("SPI").clicked() {
                self.decoders.push(DecoderSlot::new(decode::Config::Spi(Default::default())));
            }
            if ui.button("I2C").clicked() {
                self.decoders.push(DecoderSlot::new(decode::Config::I2c(Default::default())));
            }
        });
    }

    fn manual_output(&mut self, ui: &mut egui::Ui) {
        let enabled = self.link.is_some() && !self.fast_di();
        ui.add_enabled_ui(enabled, |ui| {
            ui.horizontal_wrapped(|ui| {
                let mut lv = self.do_levels;
                for ch in 0..DO_CHANNELS {
                    let mut b = lv >> ch & 1 != 0;
                    if ui.checkbox(&mut b, format!("DO{ch}")).changed() {
                        lv = if b { lv | 1 << ch } else { lv & !(1 << ch) };
                    }
                }
                if lv != self.do_levels {
                    self.show_do_pins(lv ^ self.do_levels);
                    self.do_levels = lv;
                    self.ensure_capturing();
                    self.send(HostMsg::SetDo { levels: lv });
                }
            });
            for ch in 0..2 {
                let r = ui.add(egui::Slider::new(&mut self.da_volts[ch], 0.0..=3.3).suffix(" V").text(format!("DA{ch}")));
                if r.changed() {
                    // only this channel (a waveform on the other channel keeps running)
                    let value = da_code(ch, self.da_volts[ch]);
                    self.ensure_capturing();
                    self.show_da[ch] = true;
                    self.send(HostMsg::SetDa { ch: ch as u8, value });
                }
            }
            ui.label(RichText::new(tr!("DA code: {da0} / {da1}", da0 = format!("{:04X}", da_code(0, self.da_volts[0])), da1 = format!("{:04X}", da_code(1, self.da_volts[1])))).small());
        });
    }

    fn table(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.strong(tr!("Decoded data"));
            let n = self.table_decoders().count();
            if n == 0 {
                ui.label(tr!("(no decoder)"));
                return;
            }
            self.table_slot = self.table_slot.min(n - 1);
            let titles: Vec<String> = self.table_decoders().enumerate().map(|(i, s)| s.title(i)).collect();
            egui::ComboBox::from_id_salt("table_slot").selected_text(titles[self.table_slot].clone()).show_ui(ui, |ui| {
                for (i, t) in titles.iter().enumerate() {
                    ui.selectable_value(&mut self.table_slot, i, t);
                }
            });
            let Some(s) = self.table_decoders().nth(self.table_slot) else { return };
            ui.label(tr!("{n} events", n = s.events.len()));
            if ui.button(tr!("Export CSV")).clicked() {
                if let Some(path) = rfd::FileDialog::new().add_filter("CSV", &["csv"]).set_file_name("decoded.csv").save_file() {
                    let r = crate::export::csv(&s.events, s.lane_names(), self.capture.tick_hz, &path);
                    self.log(match r {
                        Ok(()) => tr!("CSV saved: {path}", path = path.display()),
                        Err(e) => tr!("CSV export failed: {e}", e = e),
                    });
                }
            }
            if ui.button(tr!("Export VCD (DI)")).clicked() {
                if let Some(path) = rfd::FileDialog::new().add_filter("VCD", &["vcd"]).set_file_name("capture.vcd").save_file() {
                    let r = crate::export::vcd(&self.capture, &self.di_labels(), &path);
                    self.log(match r {
                        Ok(()) => tr!("VCD saved: {path}", path = path.display()),
                        Err(e) => tr!("VCD export failed: {e}", e = e),
                    });
                }
            }
        });
        let Some(slot) = self.table_decoders().nth(self.table_slot) else { return };
        let hz = self.capture.tick_hz as f64;
        let lanes = slot.lane_names();
        let row_h = 18.0;
        let mut jump = None;
        egui::ScrollArea::vertical().auto_shrink([false; 2]).stick_to_bottom(self.running).show_rows(
            ui,
            row_h,
            slot.events.len(),
            |ui, range| {
                for e in &slot.events[range] {
                    ui.horizontal(|ui| {
                        let color = match e.kind {
                            decode::Kind::Data => ui.visuals().text_color(),
                            decode::Kind::Control => Color32::from_rgb(150, 150, 255),
                            decode::Kind::Error => Color32::from_rgb(255, 90, 90),
                        };
                        let t = RichText::new(format!("{:>14}", fmt_time_abs(e.start as f64 / hz, self.capture.tick_hz))).monospace();
                        if ui.add(egui::Label::new(t).sense(egui::Sense::click())).clicked() {
                            jump = Some(e.start as f64);
                        }
                        ui.add_sized([50.0, row_h], egui::Label::new(lanes.get(e.lane as usize).copied().unwrap_or("")));
                        ui.add_sized([120.0, row_h], egui::Label::new(RichText::new(&e.text).monospace().color(color)));
                        if let Some(v) = e.value {
                            ui.label(RichText::new(ascii(v)).monospace());
                        }
                    });
                }
            },
        );
        if let Some(t) = jump {
            self.view.cursor[0] = Some(t);
            self.view.center_on(t);
        }
    }

    fn analog_readout(&self, ui: &mut egui::Ui) {
        if let Some(a) = self.view.cursor[0] {
            let r = self.capture.analog_range(a, a + 1.0);
            if let Some(s) = self.capture.analog.get(r.start) {
                ui.label(tr!("At A: DI {di}  AD0 {ad0} V  AD1 {ad1} V", di = format!("{:08b}", self.capture.di_at(a as u64)), ad0 = format!("{:.3}", ad_volts(0, s.1[0])), ad1 = format!("{:.3}", ad_volts(1, s.1[1]))));
            }
        }
    }
}

impl eframe::App for ReplyzerApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.poll_bridge();
        self.poll_link();
        self.update_decoders();
        let closing = ctx.input(|i| i.viewport().close_requested());
        self.autosave(closing);
        self.wizard_window(ctx);

        egui::TopBottomPanel::top("toolbar").show(ctx, |ui| self.toolbar(ui));
        let linked = self.bridge.as_ref().is_some_and(|b| b.client_connected());
        let term_open = self.term.settings.open;
        egui::SidePanel::right("ai_terminal")
            .resizable(true)
            .default_width(self.term.settings.width)
            .width_range(320.0..=1600.0)
            .show_animated(ctx, term_open, |ui| self.term.show(ui, linked));
        // the width the user dragged to (not the one of the opening animation)
        if let Some(st) = egui::containers::panel::PanelState::load(ctx, egui::Id::new("ai_terminal")) {
            self.term.settings.width = st.rect.width().round();
        }
        if self.term.running() {
            ctx.request_repaint_after(Duration::from_millis(500));
        }
        egui::SidePanel::left("side").resizable(true).default_width(300.0).show(ctx, |ui| self.side_panel(ui));
        egui::TopBottomPanel::bottom("table").resizable(true).default_height(220.0).show(ctx, |ui| {
            self.analog_readout(ui);
            self.table(ui);
        });
        egui::CentralPanel::default().frame(egui::Frame::NONE).show(ctx, |ui| {
            let lanes = self.lanes();
            let events: Vec<&[Event]> = self.decoders.iter().chain(&self.tx_decoders).map(|d| d.events.as_slice()).collect();
            waveform::show(ui, &mut self.view, &self.capture, &lanes, &events);
        });

        if self.link.is_some() {
            ctx.request_repaint_after(Duration::from_millis(30));
        } else if self.bridge.is_some() {
            // the AI (MCP) may ask to connect while nothing else happens
            ctx.request_repaint_after(Duration::from_millis(200));
        }
    }
}

// ---- assembly check / calibration wizard ---------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Default)]
enum WizPage {
    #[default]
    Intro,
    Dio,
    Analog,
    Cal,
    Done,
}

#[derive(Debug, Clone, Copy)]
enum WizAct {
    /// Start of the DIO walk: remember the capture position
    DioMark,
    Do(u8),
    DioEval,
    Da(f64),
    /// Average AD over the last 40 ms against DA nominal volts
    AnaMeasure(f64),
    AnaEval,
}

#[derive(Default)]
struct Wizard {
    open: bool,
    page: WizPage,
    plan: std::collections::VecDeque<(Instant, WizAct)>,
    dio_from: u64,
    dio: Vec<String>,
    dio_ok: bool,
    /// (DA nominal volts, measured AD volts per channel)
    ana: Vec<(f64, [f64; 2])>,
    ana_ok: bool,
    /// Calibration: channel, point (0/1), DMM input, recorded (DA nominal, DMM, AD nominal)
    cal_ch: usize,
    cal_point: usize,
    cal_input: String,
    cal_rec: [[(f64, f64, f64); 2]; 2],
    /// Calibration sent with SetCal, waiting for CalSaved (with the message to show then).
    cal_pending: Option<(crate::capture::Calibration, String)>,
    msg: String,
}

const CAL_POINTS: [f64; 2] = [0.5, 2.8];

impl ReplyzerApp {
    /// AD averages (nominal volts) over the last `ms` of the capture.
    fn ad_avg_nominal(&self, ms: f64) -> Option<[f64; 2]> {
        let cap = &self.capture;
        let from = cap.end_tick.saturating_sub((ms * 1e-3 * cap.tick_hz as f64) as u64);
        let i = cap.analog.partition_point(|s| s.0 < from);
        let s = &cap.analog[i..];
        if s.is_empty() {
            return None;
        }
        let mut sum = [0.0; 2];
        for x in s {
            for ch in 0..2 {
                sum[ch] += crate::capture::raw_to_volts(x.1[ch]);
            }
        }
        Some(sum.map(|v| v / s.len() as f64))
    }

    fn wizard_schedule(&mut self, acts: &[(u64, WizAct)]) {
        let now = Instant::now();
        self.wizard.plan = acts.iter().map(|&(ms, a)| (now + Duration::from_millis(ms), a)).collect();
    }

    fn wizard_start_dio(&mut self) {
        self.ensure_capturing();
        self.show_do = [true; DO_CHANNELS];
        let mut acts = vec![(400, WizAct::Do(0)), (450, WizAct::DioMark)];
        for n in 0..DO_CHANNELS as u8 {
            acts.push((500 + 40 * n as u64, WizAct::Do(1 << n)));
            acts.push((520 + 40 * n as u64, WizAct::Do(0)));
        }
        acts.push((500 + 40 * DO_CHANNELS as u64 + 200, WizAct::DioEval));
        self.wizard_schedule(&acts);
        self.wizard.dio.clear();
        self.wizard.msg = tr!("Checking DIO…").into();
    }

    fn wizard_start_analog(&mut self) {
        // AD must be captured
        if !self.cfg.analog || (self.running && self.capture.analog_period == 0) {
            self.cfg.analog = true;
            if self.running {
                self.send(HostMsg::Stop);
                self.running = false;
            }
        }
        self.ensure_capturing();
        self.show_da = [true; 2];
        self.show_adc = [true; 2];
        let mut acts = Vec::new();
        for (k, v) in [0.5, 1.65, 2.8].into_iter().enumerate() {
            let t = 400 + 300 * k as u64;
            acts.push((t, WizAct::Da(v)));
            acts.push((t + 200, WizAct::AnaMeasure(v)));
        }
        acts.push((400 + 900 + 50, WizAct::AnaEval));
        self.wizard_schedule(&acts);
        self.wizard.ana.clear();
        self.wizard.msg = tr!("Checking analog…").into();
    }

    /// Runs due wizard actions.
    fn wizard_tick(&mut self) {
        while let Some(&(at, act)) = self.wizard.plan.front() {
            if Instant::now() < at {
                break;
            }
            self.wizard.plan.pop_front();
            match act {
                WizAct::DioMark => self.wizard.dio_from = self.capture.end_tick,
                WizAct::Do(lv) => {
                    self.do_levels = lv;
                    self.send(HostMsg::SetDo { levels: lv });
                }
                WizAct::DioEval => self.wizard_eval_dio(),
                WizAct::Da(v) => {
                    for ch in 0..2u8 {
                        let value = crate::capture::volts_to_raw(v);
                        self.send(HostMsg::SetDa { ch, value });
                    }
                }
                WizAct::AnaMeasure(v) => {
                    let avg = self.ad_avg_nominal(40.0).unwrap_or([f64::NAN; 2]);
                    let ad = [0, 1].map(|ch| {
                        let (g, o) = crate::capture::calibration().ad[ch];
                        g * avg[ch] + o
                    });
                    self.wizard.ana.push((v, ad));
                }
                WizAct::AnaEval => {
                    self.wizard.ana_ok = !self.wizard.ana.is_empty()
                        && self.wizard.ana.iter().all(|(v, ad)| {
                            (0..2).all(|ch| {
                                let out = crate::capture::da_volts(ch, crate::capture::volts_to_raw(*v));
                                (ad[ch] - out).abs() < 0.1
                            })
                        });
                    self.wizard.msg = if self.wizard.ana_ok {
                        tr!("Analog: OK").into()
                    } else {
                        tr!("Analog: the difference exceeds 0.1 V (check JP1/JP2, the DA/AD parts and the FPGA bitstream)").into()
                    };
                    for ch in 0..2u8 {
                        self.send(HostMsg::SetDa { ch, value: 0 });
                    }
                }
            }
        }
    }

    fn wizard_eval_dio(&mut self) {
        let cap = &self.capture;
        let settle = (cap.tick_hz as u64 * 2 / 1_000_000).max(2);
        let mut lines = Vec::new();
        let mut ok = true;
        for n in 0..DO_CHANNELS {
            let ev = cap.do_ev.iter().find(|e| e.0 >= self.wizard.dio_from && e.1 == 1 << n);
            let Some(&(t, _)) = ev else {
                lines.push(tr!("DO{n}: no output was recorded", n = n));
                ok = false;
                continue;
            };
            let changed = cap.di_at(t.saturating_sub(1)) ^ cap.di_at(t + settle);
            let line = match changed {
                c if c == 1 << n => format!("DO{n} → DI{n}: OK"),
                0 => {
                    ok = false;
                    tr!("DO{n}: DI{n} does not change (open wire / bad solder joint)", n = n)
                }
                c if c.count_ones() == 1 => {
                    ok = false;
                    tr!("DO{n}: DI{di} changed instead (wires swapped)", n = n, di = c.trailing_zeros())
                }
                c => {
                    ok = false;
                    tr!("DO{n}: several DIs changed {di} (possible short)", n = n, di = format!("{:08b}", c))
                }
            };
            lines.push(line);
        }
        self.wizard.dio = lines;
        self.wizard.dio_ok = ok;
        self.wizard.msg = if ok { tr!("DIO: all OK").into() } else { tr!("DIO: some channels failed").into() };
    }

    /// DA output for the current calibration point (nominal code, no calibration).
    fn wizard_cal_output(&mut self) {
        let v = CAL_POINTS[self.wizard.cal_point];
        let ch = self.wizard.cal_ch as u8;
        self.send(HostMsg::SetDa { ch, value: crate::capture::volts_to_raw(v) });
        self.wizard.cal_input.clear();
    }

    fn wizard_cal_record(&mut self) {
        let dmm: f64 = match self.wizard.cal_input.trim().replace(',', ".").parse() {
            Ok(v) if (0.0..=3.6).contains(&v) => v,
            _ => {
                self.wizard.msg = tr!("Enter the meter reading in volts (e.g. 0.503)").into();
                return;
            }
        };
        let Some(ad) = self.ad_avg_nominal(40.0) else {
            self.wizard.msg = tr!("No AD data (is capture running?)").into();
            return;
        };
        let (ch, p) = (self.wizard.cal_ch, self.wizard.cal_point);
        self.wizard.cal_rec[ch][p] = (CAL_POINTS[p], dmm, ad[ch]);
        if p == 0 {
            self.wizard.cal_point = 1;
        } else if ch == 0 {
            self.wizard.cal_ch = 1;
            self.wizard.cal_point = 0;
        } else {
            self.wizard_cal_finish();
            return;
        }
        self.wizard_cal_output();
    }

    fn wizard_cal_finish(&mut self) {
        let mut c = crate::capture::Calibration::default();
        for ch in 0..2 {
            let [a, b] = self.wizard.cal_rec[ch];
            let (Some(da), Some(ad)) = (
                crate::capture::two_point((a.0, b.0), (a.1, b.1)),
                crate::capture::two_point((a.2, b.2), (a.1, b.1)),
            ) else {
                self.wizard.msg = tr!("The ch{ch} readings look wrong (gain outside 0.5–2). Please redo them", ch = ch);
                self.wizard.cal_ch = 0;
                self.wizard.cal_point = 0;
                self.wizard_cal_output();
                return;
            };
            c.da[ch] = da;
            c.ad[ch] = ad;
        }
        let Some(info) = self.info else { return };
        let key = crate::settings::board_key(&info.board_id);
        for ch in 0..2u8 {
            self.send(HostMsg::SetDa { ch, value: 0 });
        }
        // The device writes its flash only while idle; the Stop is handled before the SetCal.
        if self.running {
            self.send(HostMsg::Stop);
        }
        self.send(HostMsg::SetCal(c.to_device()));
        self.wizard.msg = tr!("Writing the calibration to the board…").into();
        let summary = tr!("Calibrated and saved in the board ({key}). DA0 {da0g}x{da0o}V / DA1 {da1g}x{da1o}V / AD0 {ad0g}x{ad0o}V / AD1 {ad1g}x{ad1o}V", key = key, da0g = format!("{:.4}", c.da[0].0), da0o = format!("{:+.4}", c.da[0].1), da1g = format!("{:.4}", c.da[1].0), da1o = format!("{:+.4}", c.da[1].1), ad0g = format!("{:.4}", c.ad[0].0), ad0o = format!("{:+.4}", c.ad[0].1), ad1g = format!("{:.4}", c.ad[1].0), ad1o = format!("{:+.4}", c.ad[1].1));
        // used once the device answers CalSaved (as the device holds it: fixed point)
        self.wizard.cal_pending = Some((crate::capture::Calibration::from_device(&c.to_device()), summary.into()));
    }

    fn wizard_window(&mut self, ctx: &egui::Context) {
        if !self.wizard.open {
            return;
        }
        self.wizard_tick();
        if !self.wizard.plan.is_empty() {
            ctx.request_repaint_after(Duration::from_millis(20));
        }
        let mut open = true;
        let usable = self.link.is_some() && self.info.is_some() && !self.fast_di();
        egui::Window::new(tr!("Assembly check & calibration")).id(egui::Id::new("wizard")).open(&mut open).default_width(460.0).show(ctx, |ui| {
            ui.horizontal(|ui| {
                for (p, name) in [(WizPage::Intro, tr!("Setup")), (WizPage::Dio, "DIO"), (WizPage::Analog, tr!("Analog")), (WizPage::Cal, tr!("Calibration"))] {
                    ui.selectable_value(&mut self.wizard.page, p, name);
                }
            });
            ui.separator();
            if !usable {
                ui.colored_label(Color32::from_rgb(255, 170, 60), tr!("Connect to the device (full-function mode, not sigrok mode)"));
            }
            let busy = !self.wizard.plan.is_empty();
            match self.wizard.page {
                WizPage::Intro => {
                    ui.label(tr!("Checks the carrier board assembly, then calibrates AD/DA, step by step."));
                    ui.label(tr!("1. Connect J4 (DOUT0–7) to J3 (DIN0–7) with jumper wires, same number to same number"));
                    ui.label(tr!("2. Bridge JP1 and JP2 with solder (DA0→AD0, DA1→AD1). Open them again when done"));
                    ui.label(tr!("3. Calibration needs a multimeter (the DIO and analog checks work without one)"));
                    if ui.add_enabled(usable, egui::Button::new(tr!("Go to DIO check"))).clicked() {
                        self.wizard.page = WizPage::Dio;
                    }
                }
                WizPage::Dio => {
                    if ui.add_enabled(usable && !busy, egui::Button::new(tr!("Start DIO check"))).clicked() {
                        self.wizard_start_dio();
                    }
                    for l in &self.wizard.dio {
                        let c = if l.ends_with("OK") { Color32::from_rgb(120, 220, 120) } else { Color32::from_rgb(255, 110, 90) };
                        ui.colored_label(c, l);
                    }
                    if !self.wizard.dio.is_empty() && ui.button(tr!("Go to analog check")).clicked() {
                        self.wizard.page = WizPage::Analog;
                    }
                }
                WizPage::Analog => {
                    ui.label(tr!("Run with JP1 and JP2 bridged. Outputs 0.5 / 1.65 / 2.8 V on DA and reads it back on AD."));
                    if ui.add_enabled(usable && !busy, egui::Button::new(tr!("Start analog check"))).clicked() {
                        self.wizard_start_analog();
                    }
                    for (v, ad) in &self.wizard.ana {
                        ui.label(format!("DA {v:.3} V → AD0 {:.3} V / AD1 {:.3} V", ad[0], ad[1]));
                    }
                    if !self.wizard.ana.is_empty() && !busy && ui.button(tr!("Go to calibration")).clicked() {
                        self.wizard.page = WizPage::Cal;
                        self.wizard.cal_ch = 0;
                        self.wizard.cal_point = 0;
                        self.ensure_capturing();
                        self.wizard_cal_output();
                    }
                }
                WizPage::Cal => {
                    let (ch, p) = (self.wizard.cal_ch, self.wizard.cal_point);
                    ui.label(tr!("DA{ch} is outputting about {volts} V. Measure between the DA{ch} pin of J2 (TP{tp}) and GND with a multimeter and enter the value ({step}/4)", ch = ch, volts = format!("{:.2}", CAL_POINTS[p]), tp = 3 + ch, step = ch * 2 + p + 1));
                    ui.horizontal(|ui| {
                        ui.add(egui::TextEdit::singleline(&mut self.wizard.cal_input).desired_width(80.0).hint_text("0.503"));
                        ui.label("V");
                        if ui.add_enabled(usable, egui::Button::new(tr!("Record"))).clicked() {
                            self.wizard_cal_record();
                        }
                    });
                    if ui.button(tr!("Output again")).clicked() {
                        self.wizard_cal_output();
                    }
                }
                WizPage::Done => {
                    ui.label(tr!("Done. The calibration is stored in the board's flash and used on any PC it connects to."));
                    ui.label(tr!("Open JP1 and JP2 again."));
                }
            }
            if !self.wizard.msg.is_empty() {
                ui.separator();
                ui.label(RichText::new(&self.wizard.msg).strong());
            }
        });
        if !open {
            self.wizard.open = false;
            self.wizard.plan.clear();
        }
    }
}

#[cfg(test)]
#[path = "manual_shots.rs"]
mod manual_shots;

#[cfg(test)]
mod tests {
    use super::*;

    fn kinds(app: &ReplyzerApp) -> Vec<LaneKind> {
        app.lanes().iter().map(|l| l.kind).collect()
    }

    /// Lanes in the order DI, DO, decoders, AD, DA; each channel switched on and off by itself.
    #[test]
    fn lane_order_and_switches() {
        let mut app = ReplyzerApp::new();
        let k = kinds(&app);
        let pos = |f: &dyn Fn(&LaneKind) -> bool| k.iter().position(|x| f(x)).unwrap();
        let (di, d0, dec) = (pos(&|x| matches!(x, LaneKind::Di(_))), pos(&|x| matches!(x, LaneKind::Do(_))), pos(&|x| matches!(x, LaneKind::Decoder { .. })));
        let (ad, da) = (pos(&|x| matches!(x, LaneKind::Adc(_))), pos(&|x| matches!(x, LaneKind::Dac(_))));
        assert!(di < d0 && d0 < dec && dec < ad && ad < da, "{k:?}");
        // the lane of what the messages send on DO is there before anything was sent
        app.update_decoders();
        let tx_slot = app.decoders.len();
        assert!(kinds(&app).contains(&LaneKind::Decoder { slot: tx_slot, lane: 0 }), "no TX lane");
        // SPI on DI: MOSI and MISO, MISO also when no DI is assigned to it
        let spi = app.decoders.iter().position(|d| matches!(&d.cfg, decode::Config::Spi(c) if c.miso.is_none())).unwrap();
        for lane in [0, 1] {
            assert!(kinds(&app).contains(&LaneKind::Decoder { slot: spi, lane }), "SPI lane {lane} missing");
        }
        let k = kinds(&app);
        // DO shown by default
        assert_eq!(k.iter().filter(|x| matches!(x, LaneKind::Do(_))).count(), DO_CHANNELS);

        app.show_do[3] = false;
        app.show_adc[1] = false;
        app.show_da[0] = false;
        app.show_di[7] = false;
        let k = kinds(&app);
        for gone in [LaneKind::Do(3), LaneKind::Adc(1), LaneKind::Dac(0), LaneKind::Di(7)] {
            assert!(!k.contains(&gone), "{gone:?} still drawn");
        }
        for kept in [LaneKind::Do(2), LaneKind::Adc(0), LaneKind::Dac(1), LaneKind::Di(6)] {
            assert!(k.contains(&kept), "{kept:?} missing");
        }
    }

    /// Names and switches of DO / AD / DA survive saving and loading the settings.
    #[test]
    fn names_and_switches_saved() {
        let mut app = ReplyzerApp::new();
        app.show_do[5] = false;
        app.show_da[1] = false;
        app.do_names[0] = "UART out".into();
        app.ad_names[1] = "Battery".into();
        app.da_names[0] = "Ref".into();
        let json = serde_json::to_string(&app.settings()).unwrap();

        let mut back = ReplyzerApp::new();
        back.apply_settings(serde_json::from_str(&json).unwrap());
        assert_eq!(back.show_do, app.show_do);
        assert_eq!(back.show_da, app.show_da);
        assert_eq!((&back.do_names, &back.ad_names, &back.da_names), (&app.do_names, &app.ad_names, &app.da_names));
        // the fixed channel name always comes first; the user's name follows
        let labels: Vec<String> = back.lanes().into_iter().map(|l| l.label).collect();
        for want in ["DO0 UART out", "DA0 Ref", "DO1", "DI0", "AD0"] {
            assert!(labels.iter().any(|l| l == want), "{want} not in {labels:?}");
        }
        assert_eq!(back.di_labels()[3], "DI3");

        // a settings file from before (single DO / DA switch, names with "DI0 ..." in them): every
        // lane shown, no names
        let old: crate::settings::Settings =
            serde_json::from_str(r#"{"show_do": false, "show_da": false, "di_names": ["DI0 UART_TX"]}"#).unwrap();
        let mut o = ReplyzerApp::new();
        o.apply_settings(old);
        assert_eq!(o.show_do, [true; DO_CHANNELS]);
        assert_eq!(o.di_labels()[0], "DI0");
    }

    #[test]
    fn channel_label() {
        assert_eq!(ch_label("DI", 2, ""), "DI2");
        assert_eq!(ch_label("DI", 2, "  "), "DI2");
        assert_eq!(ch_label("AD", 1, " Battery "), "AD1 Battery");
    }
}
