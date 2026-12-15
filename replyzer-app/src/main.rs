#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

use eframe::egui;
use replyzer_app::app;
use replyzer_app::i18n::install_japanese_font;

fn main() -> eframe::Result {
    replyzer_app::crashlog::install("replyzer");
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1400.0, 900.0])
            .with_title("Replyzer"),
        // see Cargo.toml: the OpenGL renderer leaked memory in the driver
        renderer: eframe::Renderer::Wgpu,
        ..Default::default()
    };
    eframe::run_native(
        "Replyzer",
        options,
        Box::new(|cc| {
            install_japanese_font(&cc.egui_ctx);
            let mut app = app::ReplyzerApp::with_saved_settings();
            app.start_bridge();
            if std::env::args().any(|a| a == "--demo") {
                app.start_demo();
            }
            Ok(Box::new(app))
        }),
    )
}
