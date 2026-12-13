#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod app;
mod demo;
mod denoise;
mod device;
mod image;
mod protocol;

fn main() -> eframe::Result {
    let demo = std::env::args().any(|a| a == "--demo");
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("Thermview")
            .with_inner_size([1040.0, 680.0])
            .with_min_inner_size([560.0, 380.0]),
        ..Default::default()
    };
    eframe::run_native("Thermview", options, Box::new(move |cc| Ok(Box::new(app::App::new(cc, demo)))))
}
