//! User settings kept between runs (and stored in capture files): channel names, decoders,
//! capture options, generator, triggers and transmit messages. The AD/DA calibration is not
//! here: it is stored in the board's flash.

use std::path::PathBuf;

use serde::{Deserialize, Serialize};

use crate::decode;
use crate::fgen::FgSettings;
use crate::trigger_ui::TrigSlot;
use crate::txproto::TxSlot;
use crate::tr;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DecoderSetting {
    pub cfg: decode::Config,
    pub visible: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct Settings {
    pub port: String,
    /// Names the user gave the channels, shown after the fixed "DI0", "DO0", "AD0", "DA0"
    /// (empty: none; missing or short: none).
    pub di_user_names: Vec<String>,
    pub show_di: Vec<bool>,
    /// Internal pull resistor per DI.
    pub di_pull: Vec<Pull>,
    pub show_adc: Vec<bool>,
    /// Lanes shown per DO / DA channel (missing or short: shown).
    pub show_do_ch: Vec<bool>,
    pub show_da_ch: Vec<bool>,
    pub do_user_names: Vec<String>,
    pub ad_user_names: Vec<String>,
    pub da_user_names: Vec<String>,
    pub tick_div: u16,
    /// Record the AD channels (on when the file has no value).
    #[serde(default = "yes")]
    pub analog: bool,
    pub decoders: Vec<DecoderSetting>,
    pub fg: Vec<FgSettings>,
    pub triggers: Vec<TrigSlot>,
    pub tx: Vec<TxSlot>,
    pub capture_mode: CaptureMode,
    /// UI language.
    pub language: crate::i18n::Lang,
    /// AI assistant terminal (right panel).
    pub terminal: crate::terminal::TermSettings,
}

/// Internal pull resistor of a DI pin (RP2040, about 50–80 kΩ). The carrier board connects DIN
/// to the pin through 100 Ω only, so a pull-up lets a switch to GND be read.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum Pull {
    None,
    Up,
    /// The firmware's default at boot.
    #[default]
    Down,
}

impl Pull {
    pub const ALL: [Pull; 3] = [Pull::Down, Pull::Up, Pull::None];

    /// `HostMsg::DiPull` masks (up, down) of the channels.
    pub fn masks(pulls: &[Pull]) -> (u8, u8) {
        pulls.iter().take(8).enumerate().fold((0, 0), |(u, d), (i, p)| match p {
            Pull::Up => (u | 1 << i, d),
            Pull::Down => (u, d | 1 << i),
            Pull::None => (u, d),
        })
    }

    /// Back from the masks of a `HostMsg::DiPull`.
    pub fn from_masks(up: u8, down: u8) -> [Pull; 8] {
        core::array::from_fn(|i| match (up >> i & 1, down >> i & 1) {
            (1, _) => Pull::Up,
            (_, 1) => Pull::Down,
            _ => Pull::None,
        })
    }

    /// For the MCP server's text.
    pub fn name(self) -> &'static str {
        match self {
            Pull::None => "none",
            Pull::Up => "up",
            Pull::Down => "down",
        }
    }
}

/// How a capture ends.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CaptureMode {
    pub kind: CaptureKind,
    /// Single shot: trigger rule that ends the capture, time kept before / after it.
    pub rule: usize,
    pub pre_ms: f64,
    pub post_ms: f64,
    /// Timed: capture length.
    pub seconds: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum CaptureKind {
    #[default]
    Continuous,
    Single,
    Timed,
}

impl Default for CaptureMode {
    fn default() -> Self {
        Self { kind: CaptureKind::Continuous, rule: 0, pre_ms: 10.0, post_ms: 40.0, seconds: 1.0 }
    }
}

/// `%APPDATA%\replyzer\settings.json` (Windows) or `~/.config/replyzer/settings.json`.
pub fn path() -> Option<PathBuf> {
    let base = std::env::var_os("APPDATA")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("XDG_CONFIG_HOME").map(PathBuf::from))
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".config")))?;
    Some(base.join("replyzer").join("settings.json"))
}

pub fn load() -> Option<Settings> {
    let text = std::fs::read_to_string(path()?).ok()?;
    serde_json::from_str(&text).ok()
}

pub fn save(s: &Settings) -> Result<(), String> {
    let p = path().ok_or(tr!("No place to save the settings"))?;
    if let Some(dir) = p.parent() {
        std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    }
    let text = serde_json::to_string_pretty(s).map_err(|e| e.to_string())?;
    std::fs::write(&p, text).map_err(|e| e.to_string())
}

pub fn board_key(id: &[u8; 8]) -> String {
    id.iter().map(|b| format!("{b:02X}")).collect()
}

fn yes() -> bool {
    true
}
