//! Screenshots for `docs/manual.md`, drawn headless (wgpu) with the demo device. Not part of the
//! normal test run:
//!
//! ```text
//! cargo test -p replyzer-app manual_shots -- --ignored --test-threads=1
//! ```
//!
//! The images go to `docs/manual_images/`.

use super::*;
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;

const OUT: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../docs/manual_images");
const SIZE: [f32; 2] = [1400.0, 900.0];

fn harness(setup: impl FnOnce(&mut ReplyzerApp)) -> Harness<'static, ReplyzerApp> {
    let mut h = Harness::builder().with_size(SIZE).build_eframe(|cc| {
        crate::i18n::install_japanese_font(&cc.egui_ctx);
        let mut app = ReplyzerApp::new();
        // no real ports in the pictures
        app.ports.clear();
        app.port.clear();
        app.set_language(Lang::Ja);
        setup(&mut app);
        app
    });
    h.step();
    h
}

/// Runs frames in real time (the demo device produces data in real time).
fn run_for(h: &mut Harness<ReplyzerApp>, secs: f64) {
    let end = Instant::now() + Duration::from_secs_f64(secs);
    while Instant::now() < end {
        h.step();
        std::thread::sleep(Duration::from_millis(15));
    }
}

/// Demo device, a capture of `secs`, stopped; the view shows one 10 ms period of the demo signals.
fn demo_capture(h: &mut Harness<ReplyzerApp>, secs: f64, during: impl FnOnce(&mut ReplyzerApp)) {
    h.state_mut().connect(Link::open_demo(false));
    run_for(h, 0.3);
    h.state_mut().start();
    run_for(h, 0.3);
    during(h.state_mut());
    run_for(h, secs);
    h.state_mut().send(HostMsg::Stop);
    run_for(h, 0.4);
    let app = h.state_mut();
    assert!(!app.running, "capture did not stop");
    let hz = app.capture.tick_hz as f64;
    let period = (0.010 * hz) as u64;
    let start = (app.capture.end_tick / period).saturating_sub(2) * period;
    app.view.follow = false;
    app.view.tpp = 0.0105 * hz / app.view.plot_width.max(1.0) as f64;
    app.view.t0 = start as f64 - 0.0002 * hz;
    // cursors on the first UART byte and on the SPI transfer
    app.view.cursor = [Some(start as f64 + 0.5e-3 * hz), Some(start as f64 + 2.0e-3 * hz)];
    run_for(h, 0.2);
}

fn shot(h: &mut Harness<ReplyzerApp>) -> image::RgbaImage {
    h.step();
    h.render().expect("render")
}

fn save(h: &mut Harness<ReplyzerApp>, name: &str) -> image::RgbaImage {
    let img = shot(h);
    std::fs::create_dir_all(OUT).unwrap();
    img.save(format!("{OUT}/{name}.png")).unwrap();
    img
}

fn save_crop(img: &image::RgbaImage, name: &str, r: egui::Rect) {
    let ppp = img.width() as f32 / SIZE[0];
    let x = (r.min.x * ppp).max(0.0) as u32;
    let y = (r.min.y * ppp).max(0.0) as u32;
    let w = ((r.width() * ppp) as u32).min(img.width() - x);
    let hgt = ((r.height() * ppp) as u32).min(img.height() - y);
    image::imageops::crop_imm(img, x, y, w, hgt).to_image().save(format!("{OUT}/{name}.png")).unwrap();
}

fn panel_rect(h: &Harness<ReplyzerApp>, id: &str) -> egui::Rect {
    egui::containers::panel::PanelState::load(&h.ctx, egui::Id::new(id)).expect("panel").rect
}

fn click(h: &mut Harness<ReplyzerApp>, label: &str) {
    h.get_by_label(label).click();
    run_for(h, 0.4);
}

#[test]
#[ignore]
fn manual_shots_main() {
    let mut h = harness(|_| {});
    save(&mut h, "start");
    demo_capture(&mut h, 1.0, |_| {});
    let img = save(&mut h, "main");
    let top = panel_rect(&h, "toolbar");
    save_crop(&img, "toolbar", top);


    // zoomed in on the UART bytes and the SPI transfer
    let app = h.state_mut();
    let hz = app.capture.tick_hz as f64;
    let a = app.view.cursor[0].unwrap();
    app.view.t0 = a - 0.05e-3 * hz;
    app.view.tpp = 1.7e-3 * hz / app.view.plot_width.max(1.0) as f64;
    run_for(&mut h, 0.2);
    let img = shot(&mut h);
    let side = panel_rect(&h, "side");
    save_crop(&img, "zoom", egui::Rect::from_min_max(egui::pos2(side.max.x, top.max.y), egui::pos2(SIZE[0], 345.0)));
}

#[test]
#[ignore]
fn manual_shots_decoder() {
    let mut h = harness(|_| {});
    demo_capture(&mut h, 0.5, |_| {});
    click(&mut h, tr!("Channels"));
    click(&mut h, "#1 UART");
    let img = shot(&mut h);
    let side = panel_rect(&h, "side");
    save_crop(&img, "decoder", egui::Rect::from_min_size(side.min, egui::vec2(side.width(), 420.0)));
}

#[test]
#[ignore]
fn manual_shots_fgen() {
    let mut h = harness(|app| {
        app.fg[0].shape = Shape::Sine;
        app.fg[0].freq_hz = 200.0;
        app.fg[0].amp_v = 1.0;
        app.fg[0].offset_v = 1.65;
    });
    demo_capture(&mut h, 0.6, |app| {
        app.send_wave(0);
        app.send(HostMsg::Wave { ch: 0, on: true });
    });
    click(&mut h, tr!("Channels"));
    click(&mut h, tr!("Protocol decoders"));
    click(&mut h, tr!("Function generator"));
    let img = save(&mut h, "fgen_wave");
    let side = panel_rect(&h, "side");
    save_crop(&img, "fgen", egui::Rect::from_min_size(side.min, egui::vec2(side.width(), 520.0)));
}

#[test]
#[ignore]
fn manual_shots_tx() {
    let mut h = harness(|app| {
        app.tx[0].data = "Hi\\r\\n".into();
    });
    demo_capture(&mut h, 0.4, |_| {});
    click(&mut h, tr!("Channels"));
    click(&mut h, tr!("Protocol decoders"));
    click(&mut h, tr!("Manual output"));
    click(&mut h, tr!("Send messages (UART / SPI / I2C)"));
    let img = shot(&mut h);
    let side = panel_rect(&h, "side");
    save_crop(&img, "tx", egui::Rect::from_min_size(side.min, egui::vec2(side.width(), 520.0)));
}

#[test]
#[ignore]
fn manual_shots_trigger() {
    let mut h = harness(|app| app.triggers[0].enabled = true);
    demo_capture(&mut h, 0.4, |_| {});
    click(&mut h, tr!("Channels"));
    click(&mut h, tr!("Protocol decoders"));
    click(&mut h, tr!("Manual output"));
    click(&mut h, tr!("Triggers / actions"));
    let img = shot(&mut h);
    let side = panel_rect(&h, "side");
    save_crop(&img, "trigger", egui::Rect::from_min_size(side.min, egui::vec2(side.width(), side.height())));
}

#[test]
#[ignore]
fn manual_shots_wizard() {
    let mut h = harness(|_| {});
    h.state_mut().connect(Link::open_demo(false));
    run_for(&mut h, 0.5);
    h.state_mut().wizard.open = true;
    run_for(&mut h, 0.3);
    let img = shot(&mut h);
    let r = h.ctx.memory(|m| m.area_rect(egui::Id::new("wizard"))).expect("wizard window");
    save_crop(&img, "wizard", r.expand(6.0));
}

#[test]
#[ignore]
fn manual_shots_terminal() {
    let mut h = harness(|app| app.term.settings.open = true);
    demo_capture(&mut h, 0.4, |_| {});
    save(&mut h, "terminal");
}
