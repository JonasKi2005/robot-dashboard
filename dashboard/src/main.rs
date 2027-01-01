//! Dashboard for the six TMC5240 drivers of the robot arm.
//!
//! `cargo run` opens the window. Options:
//!   --port <path>   connect to a serial port, for example that of fake_arm.py
//!   --sim           connect to the built-in simulator

mod app;
mod model;
mod render;
mod robot_view;
mod settings;
mod tabs;
mod theme;
mod widgets;

use eframe::egui;
use usb_lib::link::Target;

fn main() -> eframe::Result {
    let target = match parse(std::env::args().skip(1)) {
        Ok(target) => target,
        Err(message) => {
            eprintln!("{message}\nusage: dashboard [--sim | --port <path>]");
            std::process::exit(2);
        }
    };
    let options = eframe::NativeOptions {
        renderer: eframe::Renderer::Glow,
        depth_buffer: 24,
        multisampling: 4,
        viewport: egui::ViewportBuilder::default()
            .with_title("Robot Arm Dashboard")
            .with_inner_size([1480.0, 940.0])
            .with_min_inner_size([1060.0, 640.0]),
        ..Default::default()
    };
    eframe::run_native(
        "robot-dashboard",
        options,
        Box::new(move |cc| Ok(Box::new(app::Dashboard::new(cc, target)?))),
    )
}

fn parse(mut args: impl Iterator<Item = String>) -> Result<Option<Target>, String> {
    match args.next().as_deref() {
        None => Ok(None),
        Some("--sim") => Ok(Some(Target::Simulator)),
        Some("--port") => {
            args.next().map(|path| Some(Target::Port(path))).ok_or("--port needs a path".into())
        }
        Some(other) => Err(format!("unknown option {other}")),
    }
}
