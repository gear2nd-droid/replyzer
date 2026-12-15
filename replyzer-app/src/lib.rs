//! Replyzer host library: device link (USB / demo), capture model, decoders, export, GUI.
//! Binaries: `replyzer` (GUI) and `replyzer-test` (hardware test CLI).

pub mod app;
pub mod bridge;
pub mod capture;
pub mod capture_io;
pub mod crashlog;
pub mod decode;
pub mod demo;
pub mod export;
pub mod fgen;
pub mod fwupdate;
pub mod i18n;
pub mod link;
pub mod settings;
pub mod terminal;
pub mod trigger_ui;
pub mod txproto;
pub mod waveform;
