//! Embedded terminal (right panel) to run an AI assistant CLI — Claude Code or Codex — or a shell.
//!
//! The CLI is started with the Replyzer MCP server attached (`--mcp-config` / `-c mcp_servers…`).
//! The MCP server reaches the device through this GUI (see `bridge`), so the AI can capture and
//! drive outputs while the GUI shows what happens. No API keys here: the CLI logs in by itself.
//!
//! PTY: `portable-pty` (ConPTY on Windows). Screen: `vt100`.

use std::io::{Read, Write};
use std::path::PathBuf;
use std::sync::{Arc, Mutex};

use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Sense, Stroke, Vec2};
use portable_pty::{Child, CommandBuilder, MasterPty, PtySize};
use serde::{Deserialize, Serialize};

use crate::tr;

const BG: Color32 = Color32::from_rgb(22, 22, 26);
const FG: Color32 = Color32::from_rgb(220, 220, 220);
const SCROLLBACK: usize = 5000;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum Program {
    #[default]
    Claude,
    Codex,
    Shell,
}

impl Program {
    fn label(self) -> &'static str {
        match self {
            Program::Claude => "Claude Code",
            Program::Codex => "Codex",
            Program::Shell => tr!("Shell"),
        }
    }
}

/// Kept in the settings file.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TermSettings {
    pub open: bool,
    pub program: Program,
    /// Working folder of the CLI (where it saves files). Empty: the home folder.
    pub cwd: String,
    pub font_size: f32,
    pub width: f32,
}

impl Default for TermSettings {
    fn default() -> Self {
        Self { open: false, program: Program::Claude, cwd: String::new(), font_size: 13.0, width: 640.0 }
    }
}

/// Answers the terminal queries programs wait for (cursor position, device attributes, colours).
#[derive(Default)]
struct Replies {
    out: Vec<u8>,
    title: Option<String>,
}

impl vt100::Callbacks for Replies {
    fn unhandled_csi(&mut self, screen: &mut vt100::Screen, i1: Option<u8>, _i2: Option<u8>, params: &[&[u16]], c: char) {
        let p0 = params.first().and_then(|p| p.first()).copied().unwrap_or(0);
        let r = match (i1, c) {
            (None, 'n') if p0 == 6 => {
                let (row, col) = screen.cursor_position();
                format!("\x1b[{};{}R", row + 1, col + 1)
            }
            (None, 'n') if p0 == 5 => "\x1b[0n".into(),
            (None, 'c') if p0 == 0 => "\x1b[?62;22c".into(),
            (Some(b'>'), 'c') => "\x1b[>0;10;1c".into(),
            _ => return,
        };
        self.out.extend_from_slice(r.as_bytes());
    }

    fn unhandled_osc(&mut self, _: &mut vt100::Screen, params: &[&[u8]]) {
        if params.len() >= 2 && params[1] == b"?" {
            let c = match params[0] {
                b"10" => FG,
                b"11" => BG,
                _ => return,
            };
            let h = |v: u8| format!("{v:02x}{v:02x}");
            let r = format!("\x1b]{};rgb:{}/{}/{}\x1b\\", String::from_utf8_lossy(params[0]), h(c.r()), h(c.g()), h(c.b()));
            self.out.extend_from_slice(r.as_bytes());
        }
    }

    fn set_window_title(&mut self, _: &mut vt100::Screen, title: &[u8]) {
        self.title = Some(String::from_utf8_lossy(title).into_owned());
    }
}

type Parser = vt100::Parser<Replies>;

struct Session {
    parser: Arc<Mutex<Parser>>,
    writer: Arc<Mutex<Box<dyn Write + Send>>>,
    master: Box<dyn MasterPty + Send>,
    child: Box<dyn Child + Send + Sync>,
    size: (u16, u16),
    exit: Option<String>,
}

impl Drop for Session {
    fn drop(&mut self) {
        let _ = self.child.kill();
    }
}

impl Session {
    fn start(ctx: &egui::Context, cmd: CommandBuilder, size: (u16, u16)) -> Result<Session, String> {
        let pty = portable_pty::native_pty_system();
        let pair = pty
            .openpty(PtySize { rows: size.0, cols: size.1, pixel_width: 0, pixel_height: 0 })
            .map_err(|e| e.to_string())?;
        let child = pair.slave.spawn_command(cmd).map_err(|e| e.to_string())?;
        drop(pair.slave);
        let mut reader = pair.master.try_clone_reader().map_err(|e| e.to_string())?;
        let writer = Arc::new(Mutex::new(pair.master.take_writer().map_err(|e| e.to_string())?));
        let nz = |v: u16| std::num::NonZeroU16::new(v.max(1)).unwrap();
        let parser = Arc::new(Mutex::new(Parser::new_with_callbacks(nz(size.0), nz(size.1), SCROLLBACK, Replies::default())));
        let (p, w, ctx) = (parser.clone(), writer.clone(), ctx.clone());
        std::thread::Builder::new()
            .name("pty-rx".into())
            .spawn(move || {
                let mut buf = vec![0u8; 64 * 1024];
                loop {
                    let n = match reader.read(&mut buf) {
                        Ok(0) | Err(_) => break,
                        Ok(n) => n,
                    };
                    let reply = {
                        let mut p = p.lock().unwrap();
                        p.process(&buf[..n]);
                        std::mem::take(&mut p.callbacks_mut().out)
                    };
                    if !reply.is_empty() {
                        let _ = w.lock().unwrap().write_all(&reply);
                    }
                    ctx.request_repaint();
                }
                ctx.request_repaint();
            })
            .map_err(|e| e.to_string())?;
        Ok(Session { parser, writer, master: pair.master, child, size, exit: None })
    }

    fn send(&self, b: &[u8]) {
        let mut w = self.writer.lock().unwrap();
        let _ = w.write_all(b);
        let _ = w.flush();
    }

    fn resize(&mut self, size: (u16, u16)) {
        if size == self.size {
            return;
        }
        self.size = size;
        let nz = |v: u16| std::num::NonZeroU16::new(v.max(1)).unwrap();
        self.parser.lock().unwrap().set_size(nz(size.0), nz(size.1));
        let _ = self.master.resize(PtySize { rows: size.0, cols: size.1, pixel_width: 0, pixel_height: 0 });
    }
}

/// Cell position on the visible screen.
type Cell = (u16, u16);

#[derive(Default)]
pub struct TermPanel {
    pub settings: TermSettings,
    session: Option<Session>,
    error: Option<String>,
    preedit: String,
    /// Last IME commit / conversion change (see `keyboard`).
    last_ime: Option<std::time::Instant>,
    sel: Option<(Cell, Cell)>,
    scroll_acc: f32,
}

impl TermPanel {
    pub fn running(&self) -> bool {
        self.session.as_ref().is_some_and(|s| s.exit.is_none())
    }

    /// The panel contents. `ai_linked`: the MCP server is connected through the bridge.
    pub fn show(&mut self, ui: &mut egui::Ui, ai_linked: bool) {
        self.header(ui, ai_linked);
        ui.separator();
        if let Some(s) = &mut self.session {
            if s.exit.is_none() {
                if let Ok(Some(st)) = s.child.try_wait() {
                    s.exit = Some(tr!("Exited (code {code}). Press \"Start\" to run it again", code = st.exit_code()));
                }
            }
        }
        match (&self.session, &self.error) {
            (None, Some(e)) => {
                ui.colored_label(Color32::from_rgb(255, 120, 80), e);
                return;
            }
            (None, None) => {
                ui.label(tr!("Runs Claude Code or Codex installed on this PC, with the Replyzer tools (MCP) attached. The AI can then capture, decode and drive the outputs; the captures appear in this window."));
                ui.label(tr!("Choose the program and press \"Start\". Log in to the CLI the first time as usual."));
                return;
            }
            _ => {}
        }
        if let Some(e) = self.session.as_ref().and_then(|s| s.exit.clone()) {
            ui.label(e);
        }
        self.screen(ui);
    }

    fn header(&mut self, ui: &mut egui::Ui, ai_linked: bool) {
        ui.horizontal(|ui| {
            let running = self.session.as_ref().is_some_and(|s| s.exit.is_none());
            ui.add_enabled_ui(!running, |ui| {
                egui::ComboBox::from_id_salt("term_prog").width(110.0).selected_text(self.settings.program.label()).show_ui(ui, |ui| {
                    for p in [Program::Claude, Program::Codex, Program::Shell] {
                        ui.selectable_value(&mut self.settings.program, p, p.label());
                    }
                });
            });
            if running {
                if ui.button(tr!("Stop")).on_hover_text(tr!("Ends the program")).clicked() {
                    self.session = None;
                }
            } else if ui.button(tr!("Start")).clicked() {
                self.start(ui.ctx());
            }
            let cwd = self.cwd();
            if ui
                .button(tr!("Folder…"))
                .on_hover_text(tr!("Working folder (files the AI saves go here): {path}", path = cwd.display()))
                .clicked()
            {
                if let Some(p) = rfd::FileDialog::new().set_directory(&cwd).pick_folder() {
                    self.settings.cwd = p.display().to_string();
                }
            }
            ui.add(egui::DragValue::new(&mut self.settings.font_size).range(8.0..=24.0).speed(0.2).suffix(" pt"))
                .on_hover_text(tr!("Font size"));
            let (txt, col) = if ai_linked {
                (tr!("● AI connected"), Color32::from_rgb(120, 220, 120))
            } else {
                (tr!("○ AI not connected"), Color32::GRAY)
            };
            ui.label(egui::RichText::new(txt).color(col)).on_hover_text(tr!(
                "Whether the Replyzer MCP server is using the device through this window. It connects when the AI uses a Replyzer tool"
            ));
        });
        if let Some(t) = self.session.as_ref().and_then(|s| s.parser.lock().unwrap().callbacks().title.clone()) {
            ui.label(egui::RichText::new(t).weak().small());
        }
    }

    /// A folder of its own by default (Documents/Replyzer): the home folder may hold the user's
    /// own AI settings and permissions, which should not apply here.
    fn cwd(&self) -> PathBuf {
        if !self.settings.cwd.is_empty() {
            return PathBuf::from(&self.settings.cwd);
        }
        let home = std::env::var_os("USERPROFILE").or_else(|| std::env::var_os("HOME")).map(PathBuf::from);
        let Some(home) = home else { return PathBuf::from(".") };
        let dir = home.join("Documents").join("Replyzer");
        if std::fs::create_dir_all(&dir).is_ok() { dir } else { home }
    }

    fn start(&mut self, ctx: &egui::Context) {
        self.session = None;
        self.error = None;
        self.sel = None;
        let cmd = match self.command() {
            Ok(c) => c,
            Err(e) => {
                self.error = Some(e);
                return;
            }
        };
        match Session::start(ctx, cmd, (30, 80)) {
            Ok(s) => self.session = Some(s),
            Err(e) => self.error = Some(tr!("Cannot start: {e}", e = e)),
        }
    }

    /// Command line of the chosen program, with the MCP server attached.
    fn command(&self) -> Result<CommandBuilder, String> {
        let mcp = mcp_server_path();
        let mut argv: Vec<String> = Vec::new();
        match self.settings.program {
            Program::Claude => {
                argv.push("claude".into());
                if let Some(exe) = &mcp {
                    let cfg = serde_json::json!({ "mcpServers": { "replyzer": { "command": exe, "args": [] } } });
                    let path = crate::settings::path()
                        .and_then(|p| p.parent().map(|d| d.join("mcp.json")))
                        .ok_or(tr!("No place to save the settings"))?;
                    if let Some(d) = path.parent() {
                        std::fs::create_dir_all(d).map_err(|e| e.to_string())?;
                    }
                    std::fs::write(&path, cfg.to_string()).map_err(|e| e.to_string())?;
                    argv.push("--mcp-config".into());
                    argv.push(path.display().to_string());
                }
            }
            Program::Codex => {
                argv.push("codex".into());
                if let Some(exe) = &mcp {
                    argv.push("-c".into());
                    argv.push(format!("mcp_servers.replyzer.command='{}'", exe.display()));
                }
            }
            Program::Shell => {}
        }
        let mut cmd = if self.settings.program == Program::Shell {
            if cfg!(windows) { CommandBuilder::new("powershell.exe") } else { CommandBuilder::new_default_prog() }
        } else if cfg!(windows) {
            // through cmd so that claude.cmd / codex.cmd (npm installs) are found too
            let mut c = CommandBuilder::new("cmd.exe");
            c.arg("/c");
            c.args(&argv);
            c
        } else {
            let mut c = CommandBuilder::new(&argv[0]);
            c.args(&argv[1..]);
            c
        };
        cmd.cwd(self.cwd());
        // started from inside a Claude Code session (e.g. while developing): not a nested session
        for (k, _) in std::env::vars_os() {
            if k.to_str().is_some_and(|k| k.starts_with("CLAUDE")) {
                cmd.env_remove(&k);
            }
        }
        cmd.env("TERM", "xterm-256color");
        cmd.env("COLORTERM", "truecolor");
        Ok(cmd)
    }

    fn screen(&mut self, ui: &mut egui::Ui) {
        let font = FontId::monospace(self.settings.font_size);
        let (cw, rh) = ui.fonts(|f| (f.glyph_width(&font, 'M'), f.row_height(&font)));
        let rect = ui.available_rect_before_wrap();
        let resp = ui.allocate_rect(rect, Sense::click_and_drag());
        let id = resp.id;
        let pad = Vec2::new(4.0, 2.0);
        let cols = (((rect.width() - 2.0 * pad.x) / cw).floor() as u16).max(20);
        let rows = (((rect.height() - 2.0 * pad.y) / rh).floor() as u16).max(4);
        let origin = rect.min + pad;
        let cell_at = |p: Pos2| -> Cell {
            let r = ((p.y - origin.y) / rh).floor().clamp(0.0, rows as f32 - 1.0) as u16;
            let c = ((p.x - origin.x) / cw).floor().clamp(0.0, cols as f32 - 1.0) as u16;
            (r, c)
        };

        let Some(s) = &mut self.session else { return };
        s.resize((rows, cols));

        // focus, selection
        if resp.clicked() || resp.drag_started() {
            ui.memory_mut(|m| m.request_focus(id));
        }
        if resp.clicked() {
            self.sel = None;
        }
        if let Some(p) = resp.interact_pointer_pos() {
            if resp.drag_started() {
                let c = cell_at(p);
                self.sel = Some((c, c));
            } else if resp.dragged() {
                if let Some(sel) = &mut self.sel {
                    sel.1 = cell_at(p);
                }
            }
        }
        let focused = ui.memory(|m| m.has_focus(id));

        // scrollback with the mouse wheel
        if resp.hovered() {
            let dy = ui.input(|i| i.raw_scroll_delta.y);
            if dy != 0.0 {
                self.scroll_acc += dy / rh;
                let lines = self.scroll_acc.trunc();
                self.scroll_acc -= lines;
                let mut p = s.parser.lock().unwrap();
                let cur = p.screen().scrollback() as i64;
                p.screen_mut().set_scrollback((cur + lines as i64).max(0) as usize);
            }
        }

        if focused {
            ui.memory_mut(|m| {
                m.set_focus_lock_filter(id, egui::EventFilter { tab: true, horizontal_arrows: true, vertical_arrows: true, escape: true })
            });
            self.keyboard(ui);
        }

        // ---- draw
        let Some(s) = &self.session else { return };
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 0.0, BG);
        let p = s.parser.lock().unwrap();
        let screen = p.screen();
        let sel = self.sel.map(|(a, b)| if a <= b { (a, b) } else { (b, a) });
        let selected = |r: u16, c: u16| sel.is_some_and(|(a, b)| (r, c) >= a && (r, c) <= b);
        for r in 0..rows {
            let y = origin.y + r as f32 * rh;
            let mut run = String::new();
            let mut run_x = 0.0;
            let mut run_fg = FG;
            let flush = |run: &mut String, x: f32, fg: Color32| {
                let t = run.trim_end();
                if !t.is_empty() {
                    painter.text(Pos2::new(x, y), Align2::LEFT_TOP, t, font.clone(), fg);
                }
                run.clear();
            };
            for c in 0..cols {
                let Some(cell) = screen.cell(r, c) else { break };
                if cell.is_wide_continuation() {
                    continue;
                }
                let x = origin.x + c as f32 * cw;
                let w = if cell.is_wide() { 2.0 } else { 1.0 };
                let (mut fg, mut bg) = (color(cell.fgcolor(), FG, cell.bold()), color(cell.bgcolor(), BG, false));
                if cell.inverse() {
                    std::mem::swap(&mut fg, &mut bg);
                }
                if selected(r, c) {
                    bg = Color32::from_rgb(60, 90, 150);
                }
                if cell.dim() {
                    fg = fg.gamma_multiply(0.6);
                }
                if bg != BG {
                    painter.rect_filled(Rect::from_min_size(Pos2::new(x, y), Vec2::new(cw * w, rh)), 0.0, bg);
                }
                if cell.underline() {
                    painter.hline(x..=x + cw * w, y + rh - 1.0, Stroke::new(1.0, fg));
                }
                let t = cell.contents();
                let ascii = t.len() <= 1 && t.bytes().all(|b| b.is_ascii());
                if ascii && (run.is_empty() || fg == run_fg) {
                    if run.is_empty() {
                        run_x = x;
                        run_fg = fg;
                    }
                    run.push_str(if t.is_empty() { " " } else { t });
                    continue;
                }
                flush(&mut run, run_x, run_fg);
                if ascii {
                    run_x = x;
                    run_fg = fg;
                    run.push_str(if t.is_empty() { " " } else { t });
                } else {
                    // wide / non-ASCII: one glyph per cell so the columns stay aligned
                    painter.text(Pos2::new(x + cw * w / 2.0, y), Align2::CENTER_TOP, t, font.clone(), fg);
                }
            }
            flush(&mut run, run_x, run_fg);
        }
        // cursor, IME text being composed
        if screen.scrollback() == 0 && !screen.hide_cursor() {
            let (r, c) = screen.cursor_position();
            let pos = Pos2::new(origin.x + c as f32 * cw, origin.y + r as f32 * rh);
            let cur = Rect::from_min_size(pos, Vec2::new(cw, rh));
            if !self.preedit.is_empty() {
                let g = painter.layout_no_wrap(self.preedit.clone(), font.clone(), FG);
                let bg = Rect::from_min_size(pos, g.size());
                painter.rect_filled(bg, 0.0, Color32::from_rgb(50, 50, 60));
                painter.galley(pos, g, FG);
                painter.hline(bg.x_range(), bg.bottom() - 1.0, Stroke::new(1.0, FG));
            } else if focused {
                painter.rect_filled(cur, 0.0, Color32::from_rgba_unmultiplied(220, 220, 220, 140));
            } else {
                painter.rect_stroke(cur, 0.0, Stroke::new(1.0, Color32::GRAY), egui::StrokeKind::Inside);
            }
            if focused {
                ui.ctx().output_mut(|o| o.ime = Some(egui::output::IMEOutput { rect, cursor_rect: cur }));
            }
        }
        if screen.scrollback() > 0 {
            painter.text(
                rect.right_top() + Vec2::new(-6.0, 4.0),
                Align2::RIGHT_TOP,
                tr!("↑ {n} lines", n = screen.scrollback()),
                FontId::proportional(11.0),
                Color32::YELLOW,
            );
        }
    }

    fn keyboard(&mut self, ui: &mut egui::Ui) {
        let Some(s) = &self.session else { return };
        let (events, app_cursor, bracketed) = {
            let p = s.parser.lock().unwrap();
            (ui.input(|i| i.events.clone()), p.screen().application_cursor(), p.screen().bracketed_paste())
        };
        let mut out: Vec<u8> = Vec::new();
        // Keys used by the IME (Enter to commit, Backspace / arrows / Space / Esc while converting)
        // also come as key events. Do not send them to the terminal while text is being converted,
        // nor in the frame where the IME committed or changed its text (the order of the events
        // in one frame is not fixed), nor shortly after it (the key may come a frame later).
        let ime_now = events.iter().any(|e| {
            matches!(e, egui::Event::Ime(egui::ImeEvent::Commit(_)))
                || matches!(e, egui::Event::Ime(egui::ImeEvent::Preedit(t)) if !t.is_empty())
        });
        if ime_now {
            self.last_ime = Some(std::time::Instant::now());
        }
        let ime_busy = ime_now
            || !self.preedit.is_empty()
            || self.last_ime.is_some_and(|t| t.elapsed() < std::time::Duration::from_millis(40));
        for e in events {
            match e {
                egui::Event::Text(t) => out.extend_from_slice(t.as_bytes()),
                egui::Event::Ime(egui::ImeEvent::Preedit(t)) => self.preedit = t,
                egui::Event::Ime(egui::ImeEvent::Commit(t)) => {
                    self.preedit.clear();
                    out.extend_from_slice(t.as_bytes());
                }
                egui::Event::Ime(egui::ImeEvent::Disabled) => self.preedit.clear(),
                egui::Event::Paste(t) => {
                    let t = t.replace("\r\n", "\r").replace('\n', "\r");
                    if bracketed {
                        out.extend_from_slice(b"\x1b[200~");
                        out.extend_from_slice(t.as_bytes());
                        out.extend_from_slice(b"\x1b[201~");
                    } else {
                        out.extend_from_slice(t.as_bytes());
                    }
                }
                egui::Event::Copy => match self.sel.take() {
                    // Ctrl+C copies the selection when there is one, else interrupts
                    Some((a, b)) => {
                        let (a, b) = if a <= b { (a, b) } else { (b, a) };
                        let text = s.parser.lock().unwrap().screen().contents_between(a.0, a.1, b.0, b.1 + 1);
                        ui.ctx().copy_text(text);
                    }
                    None => out.push(0x03),
                },
                egui::Event::Cut => out.push(0x18),
                egui::Event::Key { key, pressed: true, modifiers, .. } => {
                    if ime_busy && ime_key(key) {
                        continue;
                    }
                    if let Some(b) = key_bytes(key, modifiers, app_cursor) {
                        out.extend_from_slice(&b);
                    }
                }
                _ => {}
            }
        }
        if !out.is_empty() {
            self.sel = None;
            s.parser.lock().unwrap().screen_mut().set_scrollback(0);
            s.send(&out);
        }
    }
}

/// `replyzer-mcp` next to this program.
fn mcp_server_path() -> Option<PathBuf> {
    let exe = std::env::current_exe().ok()?;
    let p = exe.with_file_name(if cfg!(windows) { "replyzer-mcp.exe" } else { "replyzer-mcp" });
    p.exists().then_some(p)
}

/// Keys the IME uses while converting.
fn ime_key(key: egui::Key) -> bool {
    use egui::Key as K;
    matches!(
        key,
        K::Enter | K::Backspace | K::Delete | K::Escape | K::Tab | K::Space | K::ArrowUp | K::ArrowDown | K::ArrowLeft | K::ArrowRight | K::Home | K::End
    )
}

fn key_bytes(key: egui::Key, m: egui::Modifiers, app_cursor: bool) -> Option<Vec<u8>> {
    use egui::Key as K;
    let arrow = |c: char| {
        let mods = 1 + u8::from(m.shift) + 2 * u8::from(m.alt) + 4 * u8::from(m.ctrl);
        if mods > 1 {
            format!("\x1b[1;{mods}{c}")
        } else if app_cursor {
            format!("\x1bO{c}")
        } else {
            format!("\x1b[{c}")
        }
    };
    let s: String = match key {
        K::Enter if m.shift || m.alt => "\x1b\r".into(),
        K::Enter => "\r".into(),
        K::Tab if m.shift => "\x1b[Z".into(),
        K::Tab => "\t".into(),
        K::Backspace if m.ctrl => "\x17".into(),
        K::Backspace => "\x7f".into(),
        K::Escape => "\x1b".into(),
        K::ArrowUp => arrow('A'),
        K::ArrowDown => arrow('B'),
        K::ArrowRight => arrow('C'),
        K::ArrowLeft => arrow('D'),
        K::Home => "\x1b[H".into(),
        K::End => "\x1b[F".into(),
        K::Insert => "\x1b[2~".into(),
        K::Delete => "\x1b[3~".into(),
        K::PageUp => "\x1b[5~".into(),
        K::PageDown => "\x1b[6~".into(),
        K::F1 => "\x1bOP".into(),
        K::F2 => "\x1bOQ".into(),
        K::F3 => "\x1bOR".into(),
        K::F4 => "\x1bOS".into(),
        _ if m.ctrl && !m.alt => {
            let n = key.name().as_bytes();
            return match (n.len(), key) {
                (1, _) if n[0].is_ascii_alphabetic() => Some(vec![n[0].to_ascii_uppercase() - b'@']),
                (_, K::Space) => Some(vec![0]),
                (_, K::OpenBracket) => Some(vec![0x1b]),
                (_, K::Backslash) => Some(vec![0x1c]),
                (_, K::CloseBracket) => Some(vec![0x1d]),
                _ => None,
            };
        }
        _ => return None,
    };
    Some(s.into_bytes())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wait_for(s: &Session, text: &str) -> String {
        for _ in 0..100 {
            let c = s.parser.lock().unwrap().screen().contents();
            if c.contains(text) {
                return c;
            }
            std::thread::sleep(std::time::Duration::from_millis(50));
        }
        s.parser.lock().unwrap().screen().contents()
    }

    /// A program runs in the PTY, its output reaches the screen, and a cursor position query
    /// is answered (the program would otherwise wait for it).
    #[test]
    fn runs_a_program_and_answers_queries() {
        let ctx = egui::Context::default();
        let mut cmd = if cfg!(windows) { CommandBuilder::new("cmd.exe") } else { CommandBuilder::new("sh") };
        cmd.arg(if cfg!(windows) { "/c" } else { "-c" });
        cmd.arg("echo hello-pty");
        let s = Session::start(&ctx, cmd, (10, 60)).unwrap();
        let c = wait_for(&s, "hello-pty");
        assert!(c.contains("hello-pty"), "screen: {c:?}");

        let mut p = s.parser.lock().unwrap();
        p.process(b"\x1b[3;5H\x1b[6n\x1b]11;?\x07");
        let r = String::from_utf8(std::mem::take(&mut p.callbacks_mut().out)).unwrap();
        assert!(r.starts_with("\x1b[3;5R"), "{r:?}");
        assert!(r.contains("]11;rgb:"), "{r:?}");
    }
}

/// xterm colours.
fn color(c: vt100::Color, default: Color32, bold: bool) -> Color32 {
    const BASE: [(u8, u8, u8); 16] = [
        (0, 0, 0),
        (205, 49, 49),
        (13, 188, 121),
        (229, 229, 16),
        (36, 114, 200),
        (188, 63, 188),
        (17, 168, 205),
        (229, 229, 229),
        (102, 102, 102),
        (241, 76, 76),
        (35, 209, 139),
        (245, 245, 67),
        (59, 142, 234),
        (214, 112, 214),
        (41, 184, 219),
        (255, 255, 255),
    ];
    match c {
        vt100::Color::Default => default,
        vt100::Color::Rgb(r, g, b) => Color32::from_rgb(r, g, b),
        vt100::Color::Idx(i) => {
            let i = if bold && i < 8 { i + 8 } else { i };
            match i {
                0..16 => {
                    let (r, g, b) = BASE[i as usize];
                    Color32::from_rgb(r, g, b)
                }
                16..232 => {
                    let k = i - 16;
                    let v = |x: u8| if x == 0 { 0 } else { 55 + x * 40 };
                    Color32::from_rgb(v(k / 36), v(k / 6 % 6), v(k % 6))
                }
                _ => {
                    let g = 8 + (i - 232) * 10;
                    Color32::from_rgb(g, g, g)
                }
            }
        }
    }
}
