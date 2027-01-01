//! The window: connection bar, tabs on the left, robot on the right.

use std::collections::VecDeque;
use std::sync::Arc;
use std::time::{Duration, Instant};

use eframe::egui::{self, Color32, ComboBox, Frame, Key, Margin, RichText, ScrollArea, Ui};
use eframe::glow;
use joint_lib::arm::Arm;
use joint_lib::dynamics::{Motion, Payload};
use joint_lib::lift::LiftRunner;
use usb_lib::link::{Link, LinkEvent, Target, available_targets};
use usb_lib::protocol::{DRV_COUNT, DriverStatus, Frame as Message, event};

use crate::robot_view::{JointView, RobotView, UrdfChoice, urdf_path};
use crate::settings::{Settings, project_dir};
use crate::tabs::{JointInput, Tab};
use crate::theme::{self, *};
use crate::widgets::*;

const LOG_LINES: usize = 500;

#[derive(Clone, Copy, PartialEq)]
pub enum Level {
    Info,
    Warning,
    Error,
}

pub struct Dashboard {
    gl: Arc<glow::Context>,
    pub(crate) arm: Arm,
    pub(crate) settings: Settings,
    saved: Settings,
    pub(crate) tab: Tab,
    /// Joint highlighted in the 3D view.
    pub(crate) selected: usize,
    pub(crate) inputs: [JointInput; DRV_COUNT],
    pub(crate) lift: Option<LiftRunner>,
    pub(crate) lift_saved: bool,
    pub(crate) lift_message: String,
    /// Torque of every joint in Nm, positive where the joint counts up.
    /// `None` while the pose or the masses are unknown.
    pub(crate) torques: Option<[f64; DRV_COUNT]>,
    /// Joints over their torque limit that were already reported.
    overloaded: [bool; DRV_COUNT],
    pub(crate) view: RobotView,

    link: Option<Link>,
    /// Set once the device is really open.
    connected: bool,
    targets: Vec<Target>,
    target: Option<Target>,
    /// READY repeats every 2 s and is only logged when it changes.
    last_ready: Option<u8>,
    crc_errors: u64,

    log: VecDeque<(String, Level, String)>,
    messages_in: Meter,
    frames_drawn: Meter,
    stop_pressed: bool,
}

/// Counts events per second.
#[derive(Default)]
struct Meter(VecDeque<Instant>);

impl Meter {
    fn hit(&mut self, now: Instant) {
        self.0.push_back(now);
    }
    fn rate(&mut self, now: Instant) -> usize {
        while self.0.front().is_some_and(|t| now - *t > Duration::from_secs(1)) {
            self.0.pop_front();
        }
        self.0.len()
    }
}

impl Dashboard {
    pub fn new(cc: &eframe::CreationContext<'_>, target: Option<Target>) -> Result<Self, String> {
        theme::install(&cc.egui_ctx);
        let gl = cc.gl.clone().ok_or("the window has no OpenGL context")?;
        let (settings, problem) = Settings::load();
        let view = RobotView::new(&gl, &urdf_path(settings.urdf.as_ref()));

        let mut arm = Arm::new(settings.joints.clone());
        arm.check_limits = settings.check_limits;
        let mut app = Self {
            gl,
            arm,
            saved: settings.clone(),
            settings,
            tab: Tab::Joints,
            selected: 0,
            inputs: Default::default(),
            lift: None,
            lift_saved: true,
            lift_message: String::new(),
            torques: None,
            overloaded: [false; DRV_COUNT],
            view,
            link: None,
            connected: false,
            targets: Vec::new(),
            target: None,
            last_ready: None,
            crc_errors: 0,
            log: VecDeque::new(),
            messages_in: Meter::default(),
            frames_drawn: Meter::default(),
            stop_pressed: false,
        };
        if let Some(problem) = problem {
            app.log(Level::Warning, problem);
        }
        app.report_model();
        app.refresh_targets();
        if let Some(target) = target {
            if !app.targets.contains(&target) {
                app.targets.insert(0, target.clone());
            }
            app.target = Some(target);
            app.connect(&cc.egui_ctx);
        }
        Ok(app)
    }

    pub(crate) fn log(&mut self, level: Level, text: impl Into<String>) {
        let time = jiff::Zoned::now().strftime("%H:%M:%S").to_string();
        self.log.push_back((time, level, text.into()));
        if self.log.len() > LOG_LINES {
            self.log.pop_front();
        }
    }

    /// Logs the error of an action, if it had one.
    pub(crate) fn check(&mut self, result: Result<(), String>) {
        if let Err(e) = result {
            self.log(Level::Warning, e);
        }
    }

    // ---------------------------------------------------------- connection

    fn refresh_targets(&mut self) {
        match available_targets() {
            Ok(mut targets) => {
                // A port from the command line is not found by the search.
                let extra = self.targets.iter().filter(|t| matches!(t, Target::Port(_)));
                targets.splice(0..0, extra.cloned().collect::<Vec<_>>());
                self.targets = targets;
            }
            Err(e) => self.log(Level::Error, format!("cannot list the USB devices: {e}")),
        }
        if !self.target.as_ref().is_some_and(|t| self.targets.contains(t)) {
            let last = self.settings.device.as_deref();
            let found = self.targets.iter().find(|t| Some(t.name()) == last);
            self.target = found.or(self.targets.first()).cloned();
        }
    }

    fn connect(&mut self, ctx: &egui::Context) {
        let Some(target) = self.target.clone() else { return };
        self.settings.device = Some(target.name().to_owned());
        let ctx = ctx.clone();
        match Link::open(target, move || ctx.request_repaint()) {
            Ok(link) => self.link = Some(link),
            Err(e) => self.log(Level::Error, format!("cannot start the connection: {e}")),
        }
    }

    fn disconnect(&mut self) {
        let now = Instant::now();
        if let Some(runner) = &mut self.lift {
            runner.abort("disconnected", &mut self.arm, now);
            runner.disconnected();
        }
        self.flush();
        self.link = None; // sends the rest and closes the device
        self.finish_lift();
        self.arm.reset();
        self.connected = false;
        self.last_ready = None;
        self.crc_errors = 0;
    }

    pub(crate) fn is_connected(&self) -> bool {
        self.connected
    }

    fn flush(&mut self) {
        let commands = std::mem::take(&mut self.arm.outbox);
        if let Some(link) = &self.link {
            for command in commands {
                link.send(command);
            }
        }
    }

    pub(crate) fn stop_all(&mut self) {
        if !self.connected {
            return;
        }
        if let Some(runner) = &mut self.lift {
            runner.abort("stopped by operator", &mut self.arm, Instant::now());
        }
        self.arm.stop_all();
        self.log(Level::Warning, "STOP ALL sent");
    }

    /// Handles everything that arrived and sends what is due.
    fn pump(&mut self) {
        let now = Instant::now();
        let events: Vec<LinkEvent> = self.link.iter().flat_map(Link::poll).collect();
        for event in events {
            match event {
                LinkEvent::Opened(text) => {
                    self.connected = true;
                    self.log(Level::Info, format!("connected: {text}"));
                }
                LinkEvent::Frame(message) => self.receive(message, now),
                LinkEvent::CrcErrors(count) => self.crc_errors = count,
                LinkEvent::Failed(text) => {
                    let what = if self.connected { "connection lost" } else { "could not connect" };
                    self.log(Level::Error, format!("{what}: {text}"));
                    self.disconnect();
                    self.refresh_targets();
                    return;
                }
            }
        }
        self.arm.tick(now);
        if let Some(runner) = &mut self.lift {
            runner.tick(&mut self.arm, now);
        }
        self.finish_lift();
        self.update_torques(now);
        for text in std::mem::take(&mut self.arm.messages) {
            self.log(Level::Info, text);
        }
        self.flush();
    }

    pub(crate) fn payload(&self) -> Payload {
        let s = &self.settings;
        Payload { mass: s.payload_kg, distance: s.payload_mm / 1000.0 }
    }

    /// Calculates the torques for the pose and the motion the board reports.
    fn update_torques(&mut self, now: Instant) {
        // The load on a joint depends on every other angle.
        let known = self.arm.joints.iter().all(|j| j.live(now).is_some_and(DriverStatus::comm_ok));
        self.torques = self.view.dynamics().filter(|_| known).map(|dynamics| {
            let motion: [Motion; DRV_COUNT] = std::array::from_fn(|n| self.arm.model_motion(n));
            let torques = dynamics.torques(&motion, self.payload());
            std::array::from_fn(|n| {
                let torque = torques.get(n).copied().unwrap_or(0.0);
                if self.arm.config[n].inverted { -torque } else { torque }
            })
        });
        let Some(torques) = self.torques else {
            self.overloaded = [false; DRV_COUNT];
            return;
        };
        for (n, torque) in torques.into_iter().enumerate() {
            let limit = self.arm.config[n].max_nm;
            if torque.abs() > limit && !self.overloaded[n] {
                self.overloaded[n] = true;
                let text = format!("J{}: {:.1} Nm is above its limit of {limit:.1} Nm", n + 1, torque.abs());
                self.log(Level::Warning, text);
            } else if torque.abs() < limit * 0.95 {
                self.overloaded[n] = false;
            }
        }
    }

    fn receive(&mut self, message: Message, now: Instant) {
        self.messages_in.hit(now);
        match message {
            Message::Status(status) => {
                self.arm.on_status(status);
                if let Some(runner) = &mut self.lift {
                    runner.on_status(&status, &mut self.arm, now);
                }
            }
            Message::Telemetry(telemetry) => {
                if let Some(runner) = &mut self.lift {
                    runner.on_telemetry(&telemetry, now);
                }
            }
            Message::Event(message) => {
                self.arm.on_event(&message);
                if let Some(runner) = &mut self.lift {
                    runner.on_event(&message, &mut self.arm, now);
                }
                if message.code == event::READY {
                    if self.last_ready == Some(message.detail) {
                        return;
                    }
                    self.last_ready = Some(message.detail);
                    self.select_only_driver(message.detail);
                }
                let level = if message.is_error() { Level::Error } else { Level::Info };
                self.log(level, message.describe());
            }
        }
    }

    /// With a single board on the bench, that joint is the interesting one.
    fn select_only_driver(&mut self, configured: u8) {
        if configured.count_ones() == 1 {
            let node = configured.trailing_zeros() as usize;
            if node < DRV_COUNT {
                self.selected = node;
                let hint = "the bring-up current is only about 0.3-0.5 A, apply the drive settings";
                self.log(Level::Info, format!("J{}: {hint}", node + 1));
            }
        }
    }

    /// Saves a lift test once it has ended.
    fn finish_lift(&mut self) {
        let Some(runner) = &self.lift else { return };
        if self.lift_saved || runner.phase != joint_lib::lift::Phase::Done {
            return;
        }
        self.lift_saved = true;
        self.arm.reserved = None;
        let stamp = jiff::Zoned::now().strftime("%Y-%m-%d_%H-%M-%S").to_string();
        let text = format!("lift test {:.2} Nm: {}", runner.config.peak_nm(), runner.result);
        self.lift_message = if runner.position_valid {
            String::new()
        } else {
            "The position is no longer known. Support the weight and let the lever hang down \
             before the next test."
                .into()
        };
        let level = if runner.passed() { Level::Info } else { Level::Warning };
        match runner.save(&project_dir().join("lift_tests"), &stamp) {
            Ok(path) => {
                let file = path.file_name().unwrap_or_default().to_string_lossy().into_owned();
                self.log(level, format!("{text} ({file})"));
            }
            Err(e) => self.log(Level::Error, format!("{text} (NOT saved: {e})")),
        }
    }

    // --------------------------------------------------------------- model

    fn report_model(&mut self) {
        if let Some(e) = self.view.error() {
            let text = e.to_owned();
            self.log(Level::Warning, text);
            return;
        }
        for warning in self.view.warnings().to_vec() {
            self.log(Level::Warning, format!("URDF: {warning}"));
        }
        if self.view.dynamics().is_none() {
            self.log(Level::Warning, "this URDF has no masses, torques cannot be calculated");
        }
        let count = self.view.joint_count();
        if count != DRV_COUNT {
            let text = format!("URDF has {count} moving joints, the arm has {DRV_COUNT}");
            self.log(Level::Warning, text);
        }
    }

    fn load_model(&mut self) {
        let path = urdf_path(self.settings.urdf.as_ref());
        self.view.load(&self.gl, &path);
        self.report_model();
    }

    fn take_dropped_file(&mut self, ctx: &egui::Context) {
        let dropped = ctx.input(|i| i.raw.dropped_files.first().map(|f| f.path().to_path_buf()));
        if let Some(path) = dropped {
            if path.extension().is_some_and(|e| e.eq_ignore_ascii_case("urdf")) {
                self.log(Level::Info, format!("loading {}", path.display()));
                self.settings.urdf = Some(path);
                self.load_model();
            } else {
                self.log(Level::Warning, "only .urdf files can be dropped here");
            }
        }
    }

    // -------------------------------------------------------------- layout

    fn top_bar(&mut self, ui: &mut Ui, now: Instant) {
        ui.horizontal(|ui| {
            ui.label(RichText::new("Robot Arm").size(18.0));
            ui.add_space(10.0);

            let open = self.link.is_some();
            ui.add_enabled_ui(!open, |ui| {
                let text = self.target.as_ref().map_or("no device", |t| t.name()).to_owned();
                let combo = ComboBox::from_id_salt("device").width(270.0).truncate();
                let response = combo.selected_text(text).show_ui(ui, |ui| {
                    for target in &self.targets {
                        let selected = self.target.as_ref() == Some(target);
                        if ui.selectable_label(selected, target.name()).clicked() {
                            self.target = Some(target.clone());
                        }
                    }
                });
                if response.response.clicked() {
                    self.refresh_targets();
                }
            });
            let button = if open { egui::Button::new("Disconnect") } else { primary("Connect") };
            if ui.add_enabled(open || self.target.is_some(), button).clicked() {
                if open {
                    self.disconnect();
                    self.log(Level::Info, "disconnected");
                } else {
                    self.connect(ui.ctx());
                }
            }

            let rate = self.messages_in.rate(now);
            match (open, self.connected) {
                (false, _) => chip(ui, "disconnected", DIM),
                (true, false) => chip(ui, "connecting", WARN),
                (true, true) if rate == 0 => chip(ui, "connected, no data", WARN),
                (true, true) => chip(ui, &format!("connected, {rate} frames/s"), OK),
            };
            if self.crc_errors > 0 {
                chip(ui, &format!("{} CRC errors", self.crc_errors), WARN);
            }

            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let hint = "Soft-stops every joint. Also on Space and Escape.";
                if ui.add_enabled(self.connected, danger("STOP ALL")).on_hover_text(hint).clicked() {
                    self.stop_all();
                }
                ui.add_enabled_ui(self.connected && self.arm.reserved.is_none(), |ui| {
                    for (text, on) in [("Disable all", false), ("Enable all", true)] {
                        if ui.button(text).clicked() {
                            (0..DRV_COUNT).for_each(|n| self.arm.set_power(n, on));
                            self.log(Level::Info, if on { "enable all" } else { "disable all" });
                        }
                    }
                });
                let fps = self.frames_drawn.rate(now);
                ui.label(RichText::new(format!("{fps} fps")).font(mono(11.5)).color(DIM))
                    .on_hover_text("The window is only redrawn when something changes.");
            });
        });
    }

    fn log_panel(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.label(RichText::new("Log").color(DIM));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.spacing_mut().interact_size.y = 18.0;
                if ui.small_button("Clear").clicked() {
                    self.log.clear();
                }
                if ui.small_button("Copy").clicked() {
                    let lines: Vec<String> =
                        self.log.iter().map(|(time, _, text)| format!("{time}  {text}")).collect();
                    ui.ctx().copy_text(lines.join("\n"));
                }
            });
        });
        ScrollArea::vertical().stick_to_bottom(true).auto_shrink(false).show(ui, |ui| {
            ui.spacing_mut().item_spacing.y = 2.0;
            ui.spacing_mut().interact_size.y = 16.0;
            for (time, level, text) in &self.log {
                let color = match level {
                    Level::Info => TEXT,
                    Level::Warning => WARN,
                    Level::Error => BAD,
                };
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new(time).font(mono(11.5)).color(DIM));
                    ui.label(RichText::new(text).size(12.0).color(color));
                });
            }
        });
    }

    fn robot_panel(&mut self, ui: &mut Ui, now: Instant) {
        let joints: [JointView; DRV_COUNT] = std::array::from_fn(|n| {
            let config = &self.settings.joints[n];
            JointView {
                angle: self.arm.model_angle(n),
                limits: config.limits.map(|(a, b)| if config.inverted { (-b, -a) } else { (a, b) }),
                max_nm: config.max_nm,
            }
        });
        let live = self
            .arm
            .joints
            .iter()
            .any(|j| j.live(now).is_some_and(DriverStatus::comm_ok));
        let payload = self.payload();
        match self.view.ui(ui, &joints, self.selected, live, payload) {
            Some(UrdfChoice::Reload) => self.load_model(),
            Some(UrdfChoice::BuiltIn) => {
                self.settings.urdf = None;
                self.load_model();
            }
            None => {}
        }
    }

    fn save_settings(&mut self) {
        if self.settings != self.saved {
            if let Err(e) = self.settings.save() {
                self.log(Level::Error, format!("settings not saved: {e}"));
            }
            self.saved = self.settings.clone();
        }
    }
}

impl eframe::App for Dashboard {
    /// Takes Space and Escape away from the widgets: they always mean STOP.
    fn raw_input_hook(&mut self, _ctx: &egui::Context, raw_input: &mut egui::RawInput) {
        raw_input.events.retain(|event| match event {
            egui::Event::Key { key: Key::Space | Key::Escape, pressed, repeat, .. } => {
                self.stop_pressed |= *pressed && !*repeat;
                false
            }
            egui::Event::Text(text) => text != " ",
            _ => true,
        });
    }

    /// Also runs while the window is hidden, so a lift test goes on.
    fn logic(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        if std::mem::take(&mut self.stop_pressed) {
            self.stop_all();
        }
        self.pump();
        if self.link.is_some() {
            // Timeouts have to be noticed even if no data arrives.
            ctx.request_repaint_after(Duration::from_millis(100));
        }
    }

    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        let now = Instant::now();
        self.frames_drawn.hit(now);
        self.take_dropped_file(ui.ctx());

        let frame = |fill: Color32| Frame::new().fill(fill).inner_margin(Margin::symmetric(16, 11));
        egui::Panel::top("top").frame(frame(PANEL)).show(ui, |ui| self.top_bar(ui, now));
        let width = ui.available_width();
        egui::Panel::right("robot")
            .frame(frame(PANEL))
            .default_size(width * 0.47)
            .size_range(360.0..=(width - 600.0).max(361.0))
            .show(ui, |ui| self.robot_panel(ui, now));
        egui::Panel::bottom("log")
            .frame(frame(PANEL))
            .resizable(true)
            .default_size(112.0)
            .size_range(70.0..=400.0)
            .show(ui, |ui| self.log_panel(ui));
        egui::CentralPanel::default().frame(frame(BG)).show(ui, |ui| self.tabs(ui, now));

        self.arm.check_limits = self.settings.check_limits;
        if self.arm.config != self.settings.joints {
            self.arm.config = self.settings.joints.clone();
        }
        // Not while a number is being dragged or typed
        if !ui.ctx().egui_is_using_pointer() {
            self.save_settings();
        }
        self.flush();
    }

    fn on_exit(&mut self, gl: Option<&glow::Context>) {
        self.disconnect();
        self.save_settings();
        if let Some(gl) = gl {
            self.view.destroy(gl);
        }
    }
}

/// Short state of a driver and its colour.
pub fn describe(status: Option<&DriverStatus>, now: Instant) -> (String, Color32) {
    let Some(s) = status else { return ("no data".into(), DIM) };
    if now.saturating_duration_since(s.received) > joint_lib::arm::STALE_AFTER {
        return ("stale".into(), WARN);
    }
    if !s.comm_ok() {
        return ("no answer".into(), BAD);
    }
    let reasons = s.fault_reasons().join(", ");
    if s.fault() {
        return (if reasons.is_empty() { "fault".into() } else { reasons }, BAD);
    }
    if !reasons.is_empty() {
        return (reasons, WARN);
    }
    match (s.enabled(), s.stopping(), s.moving()) {
        (_, true, _) => ("stopping".into(), WARN),
        (_, _, true) => ("moving".into(), ACCENT),
        (false, ..) => ("off".into(), DIM),
        _ if s.position_reached() => ("at target".into(), OK),
        _ => ("idle".into(), OK),
    }
}
