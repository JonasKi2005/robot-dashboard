//! The three tabs on the left: joints, drive settings and lift test.

use std::time::Instant;

use eframe::egui::{self, Align, Checkbox, Layout, RichText, ScrollArea, Sense, Stroke, Ui, pos2, vec2};
use joint_lib::arm::{Arm, MAX_MOVE_DEG};
use joint_lib::lift::{LiftRunner, Phase};
use joint_lib::units::{amps_to_cs, cs_to_amps};
use usb_lib::protocol::{DRV_COUNT, DriverStatus};

use crate::app::{Dashboard, Level, describe};
use crate::theme::*;
use crate::widgets::*;

/// Moving torque the elbow has to show, from the torque budget of the arm.
const TARGET_NM: f64 = 8.0;

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Tab {
    Joints,
    Drive,
    Lift,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Unit {
    Degrees,
    Microsteps,
}

/// What is typed into the card of a joint.
pub struct JointInput {
    unit: Unit,
    degrees: f64,
    usteps: u32,
    goal: f64,
}

impl Default for JointInput {
    fn default() -> Self {
        Self { unit: Unit::Degrees, degrees: 10.0, usteps: 1000, goal: 0.0 }
    }
}

enum Action {
    Turn(f64),
    Jog(i64),
    Goto(f64),
    Stop,
    Power(bool),
    Zero,
}

impl Dashboard {
    pub(crate) fn tabs(&mut self, ui: &mut Ui, now: Instant) {
        ui.horizontal(|ui| {
            segmented(
                ui,
                &mut self.tab,
                &[(Tab::Joints, "Joints"), (Tab::Drive, "Drive settings"), (Tab::Lift, "Lift test")],
            );
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if self.tab == Tab::Joints {
                    ui.add(Checkbox::new(&mut self.settings.check_limits, "Check limits"))
                        .on_hover_text(
                            "Refuses moves beyond the joint limits. The board counts from \
                             where it was switched on, so set the zero position first.",
                        );
                    ui.add_space(8.0);
                    let s = &mut self.settings;
                    number(ui, &mut s.payload_mm, 0.0..=500.0, 1.0, " mm")
                        .on_hover_text("Distance of the weight from the tool flange");
                    dim(ui, "at");
                    number(ui, &mut s.payload_kg, 0.0..=10.0, 0.01, " kg")
                        .on_hover_text("Weight at the tool, for the torque calculation");
                    dim(ui, "Payload");
                }
            });
        });
        ScrollArea::vertical().auto_shrink(false).show(ui, |ui| match self.tab {
            Tab::Joints => self.joints_tab(ui, now),
            Tab::Drive => self.drive_tab(ui, now),
            Tab::Lift => self.lift_tab(ui, now),
        });
    }

    // -------------------------------------------------------------- joints

    fn joints_tab(&mut self, ui: &mut Ui, now: Instant) {
        ui.spacing_mut().item_spacing.y = 6.0;
        for node in 0..DRV_COUNT {
            let mut action = None;
            let card = card(ui, self.selected == node, |ui| {
                action = joint_card(ui, &self.arm, node, self.torques.map(|t| t[node]), &mut self.inputs[node], now);
            });
            // Any click inside the card selects the joint, buttons included.
            let clicked = ui.input(|i| {
                i.pointer.primary_pressed()
                    && i.pointer.interact_pos().is_some_and(|p| {
                        card.rect.contains(p) && ui.clip_rect().contains(p)
                    })
            });
            if clicked && !ui.ctx().any_popup_open() {
                self.selected = node;
            }
            if let Some(action) = action {
                self.act(node, action, now);
            }
        }
    }

    fn act(&mut self, node: usize, action: Action, now: Instant) {
        let result = match action {
            Action::Turn(degrees) => self.arm.turn(node, degrees, now),
            Action::Jog(steps) => self.arm.jog(node, steps, now),
            Action::Goto(degrees) => self.arm.turn_to(node, degrees, now),
            Action::Stop => {
                match &mut self.lift {
                    Some(runner) if runner.active() && runner.config.node == node => {
                        runner.abort("stopped by operator", &mut self.arm, now);
                    }
                    _ => self.arm.stop(node),
                }
                Ok(())
            }
            Action::Power(on) => {
                self.arm.set_power(node, on);
                Ok(())
            }
            Action::Zero => {
                self.arm.set_zero(node);
                Ok(())
            }
        };
        self.check(result);
    }

    // --------------------------------------------------------------- drive

    fn drive_tab(&mut self, ui: &mut Ui, now: Instant) {
        ui.horizontal(|ui| {
            let names: Vec<String> = (1..=DRV_COUNT).map(|n| format!("J{n}")).collect();
            let options: Vec<(usize, &str)> =
                names.iter().enumerate().map(|(n, name)| (n, name.as_str())).collect();
            segmented(ui, &mut self.selected, &options);
        });
        let node = self.selected;
        let config = &mut self.settings.joints[node];

        card(ui, false, |ui| {
            ui.label(RichText::new(format!("J{}  {}", node + 1, config.name)).size(15.0));
            field(ui, "Run current", |ui| {
                number(ui, &mut config.run_a, 0.05..=1.40, 0.01, " A");
                dim(ui, &scale_text(config.run_a));
            });
            field(ui, "Hold current", |ui| {
                number(ui, &mut config.hold_a, 0.05..=1.40, 0.01, " A");
                dim(ui, &scale_text(config.hold_a));
            });
            field(ui, "Speed at the output", |ui| {
                number(ui, &mut config.speed, 0.1..=2000.0, 0.5, " °/s");
                let rps = config.speed / 360.0 * config.ratio;
                dim(ui, &format!("motor {rps:.2} rev/s"));
            });
            field(ui, "Acceleration at the output", |ui| {
                number(ui, &mut config.accel, 0.1..=20_000.0, 1.0, " °/s²");
            });
            if let Err(e) = config.drive_commands() {
                ui.label(RichText::new(e).color(BAD));
            }
        });

        ui.horizontal(|ui| {
            let live = |arm: &Arm, n: usize| arm.joints[n].live(now).is_some_and(|s| s.comm_ok());
            let ready = |n: usize| live(&self.arm, n) && self.arm.reserved != Some(n);
            let button = primary("Apply to this joint");
            let mut apply = Vec::new();
            if ui.add_enabled(ready(node), button).clicked() {
                apply.push(node);
            }
            let any = (0..DRV_COUNT).any(ready);
            let hint = "Sends each joint its own settings";
            if ui.add_enabled(any, egui::Button::new("Apply all joints")).on_hover_text(hint).clicked()
            {
                apply.extend((0..DRV_COUNT).filter(|&n| ready(n)));
            }
            self.arm.config = self.settings.joints.clone();
            for n in apply {
                let result = self.arm.apply_drive(n, now);
                self.check(result);
            }
        });
        dim(ui, "The board stores nothing: apply again after every reset.");

        let config = &mut self.settings.joints[node];
        card(ui, false, |ui| {
            ui.label(RichText::new("Mechanics").size(15.0));
            field(ui, "Gear ratio", |ui| {
                number(ui, &mut config.ratio, 0.1..=1000.0, 0.1, " : 1");
            });
            field(ui, "Limits", |ui| {
                let mut limited = config.limits.is_some();
                if ui.checkbox(&mut limited, "").changed() {
                    config.limits = limited.then_some((-180.0, 180.0));
                }
                match &mut config.limits {
                    Some((low, high)) => {
                        number(ui, low, -720.0..=0.0, 1.0, "°");
                        number(ui, high, 0.0..=720.0, 1.0, "°");
                    }
                    None => {
                        dim(ui, "turns endlessly");
                    }
                }
            });
            field(ui, "Torque limit", |ui| {
                number(ui, &mut config.max_nm, 0.1..=500.0, 0.1, " Nm");
                dim(ui, "warning only, moves are not stopped");
            });
            field(ui, "3D view", |ui| {
                ui.checkbox(&mut config.inverted, "turn the other way").on_hover_text(
                    "Tick this if the model turns against the real joint. It changes the picture \
                     and the calculated torques, not the motor.",
                );
            });
        });
    }

    // ---------------------------------------------------------------- lift

    fn lift_tab(&mut self, ui: &mut Ui, now: Instant) {
        let free = self.lift.as_ref().is_none_or(|r| r.phase == Phase::Done);
        self.lift_status(ui);
        self.lift_buttons(ui, free, now);
        ui.add_enabled_ui(free, |ui| self.lift_form(ui));
    }

    fn lift_form(&mut self, ui: &mut Ui) {
        let c = &mut self.settings.lift;
        card(ui, false, |ui| {
            ui.columns(2, |columns| {
                let ui = &mut columns[0];
                ui.label(RichText::new("Setup").size(15.0));
                field(ui, "Driver address", |ui| {
                    egui::ComboBox::from_id_salt("lift-node")
                        .width(92.0)
                        .selected_text(format!("J{}", c.node + 1))
                        .show_ui(ui, |ui| {
                            for n in 0..DRV_COUNT {
                                ui.selectable_value(&mut c.node, n, format!("J{} (address {n})", n + 1));
                            }
                        });
                });
                field(ui, "Weight", |ui| number(ui, &mut c.mass_kg, 0.0..=20.0, 0.01, " kg"));
                field(ui, "Lever, axis to weight", |ui| {
                    number(ui, &mut c.lever_mm, 1.0..=1000.0, 1.0, " mm")
                });
                field(ui, "Torque of empty lever", |ui| {
                    number(ui, &mut c.lever_nm, 0.0..=20.0, 0.01, " Nm")
                });
                field(ui, "Gear ratio", |ui| number(ui, &mut c.ratio, 0.1..=1000.0, 0.1, " : 1"));
                field(ui, "Sweep from hanging down", |ui| {
                    number(ui, &mut c.sweep_deg, 1.0..=170.0, 1.0, "°")
                });
                field(ui, "Lifting counts", |ui| {
                    segmented(ui, &mut c.up_negative, &[(false, "up"), (true, "down")])
                });

                let ui = &mut columns[1];
                ui.label(RichText::new("Motion").size(15.0));
                field(ui, "Speed at the output", |ui| {
                    number(ui, &mut c.speed, 0.1..=2000.0, 0.5, " °/s")
                });
                field(ui, "Acceleration", |ui| {
                    number(ui, &mut c.accel, 0.1..=20_000.0, 1.0, " °/s²")
                });
                field(ui, "Run current", |ui| number(ui, &mut c.run_a, 0.05..=1.40, 0.01, " A"));
                field(ui, "Hold current", |ui| number(ui, &mut c.hold_a, 0.05..=1.40, 0.01, " A"));
                field(ui, "Lifts", |ui| number(ui, &mut c.lifts, 1..=100, 0.1, ""));
                field(ui, "Hold at the top", |ui| number(ui, &mut c.hold_s, 0.0..=60.0, 0.1, " s"));
                field(ui, "Stall threshold SGT", |ui| {
                    number(ui, &mut c.sgt, -64..=63, 0.2, "");
                    ui.checkbox(&mut c.stall_stop, "stop").on_hover_text(
                        "Lets the driver stop the motor on a stall. Record a run without it \
                         first: with an SGT that was never tuned it stops a motor that runs fine.",
                    );
                });
            });
        });
    }

    fn lift_status(&self, ui: &mut Ui) {
        card(ui, false, |ui| {
            let c = &self.settings.lift;
            let problems = c.problems();
            ui.horizontal(|ui| {
                let torque =
                    if problems.is_empty() { format!("{:.2} Nm", c.peak_nm()) } else { "-".into() };
                ui.label(RichText::new(torque).size(26.0));
                ui.vertical(|ui| {
                    ui.spacing_mut().item_spacing.y = 2.0;
                    if problems.is_empty() {
                        let need = (TARGET_NM - c.lever_nm) / 9.81 / c.lever_mm * 1000.0;
                        dim(ui, &format!("goal {TARGET_NM} Nm = {need:.2} kg on this lever"));
                        let (rps, time) = (c.motor_rps(), c.move_time());
                        dim(ui, &format!("motor {rps:.2} rev/s, {time:.1} s per sweep"));
                    } else {
                        ui.label(RichText::new(problems.join("\n")).color(BAD));
                    }
                });
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| match &self.lift {
                    None => {
                        chip(ui, "ready", DIM);
                    }
                    Some(r) if r.phase == Phase::Done => {
                        let (text, color) =
                            if r.passed() { ("passed", OK) } else { ("not passed", BAD) };
                        chip(ui, text, color);
                    }
                    Some(r) => {
                        let lift = (r.lifts_done + 1).min(r.config.lifts);
                        let text = format!("lift {lift}/{}: {}", r.config.lifts, r.phase.text());
                        chip(ui, &text, ACCENT);
                    }
                });
            });

            if let Some(r) = &self.lift {
                ui.horizontal(|ui| {
                    let show = |v: Option<f64>, unit: &str, digits: usize| {
                        v.map_or("-".to_owned(), |v| format!("{v:.digits$}{unit}"))
                    };
                    for (caption, value) in [
                        ("angle", format!("{:.1}°", r.angle())),
                        ("load now", format!("{:.2} Nm", r.config.load_nm(r.angle()))),
                        ("SG lowest", show(r.sg_min_lifting.map(f64::from), "", 0)),
                        ("supply max", show(r.supply_max, " V", 1)),
                        ("chip max", show(r.temp_max, " °C", 0)),
                    ] {
                        ui.vertical(|ui| {
                            ui.set_width(92.0);
                            ui.spacing_mut().item_spacing.y = 1.0;
                            dim(ui, caption);
                            ui.label(RichText::new(value).font(mono(14.0)));
                        });
                    }
                });
                trace_plot(ui, r);
                if !r.result.is_empty() && !r.passed() {
                    ui.label(RichText::new(&r.result).color(BAD));
                }
            }
            let text = if self.lift_message.is_empty() && self.lift.is_none() {
                "Clamp the joint so that the lever swings freely. Let it hang straight down, mark \
                 its position and put a cushion under the weight. Keep hands out of the sweep."
            } else {
                &self.lift_message
            };
            if !text.is_empty() {
                let color = if self.lift.is_none() { DIM } else { WARN };
                ui.label(RichText::new(text).size(12.0).color(color));
            }
        });
    }

    fn lift_buttons(&mut self, ui: &mut Ui, free: bool, now: Instant) {
        ui.horizontal(|ui| {
            if self.lift.as_ref().is_some_and(|r| r.phase == Phase::Check) {
                ui.label(RichText::new("Is the lever back on its mark?").color(ACCENT));
                let yes = ui.add(primary("Yes, on its mark")).clicked();
                let no = ui.button("No, it is off").clicked();
                if (yes || no)
                    && let Some(runner) = &mut self.lift
                {
                    runner.confirm(yes, now);
                }
                return;
            }
            let can_start = free && self.is_connected();
            if ui.add_enabled(can_start, primary("Start test")).clicked() {
                self.start_lift(now);
            }
            let node = self.settings.lift.node;
            if !free && ui.button("Stop test").clicked() {
                self.act(node, Action::Stop, now);
            }
            let way_back = self.lift.as_ref().map_or(0, |r| {
                r.steps_to_start(self.arm.joints[r.config.node].live(now))
            });
            let lower = egui::Button::new("Lower to start");
            if ui.add_enabled(way_back != 0, lower).clicked()
                && let Some(runner) = &self.lift
            {
                let result = self.arm.move_steps(runner.config.node, way_back, now);
                self.check(result);
            }
            if !self.is_connected() {
                dim(ui, "connect first");
            }
        });
    }

    fn start_lift(&mut self, now: Instant) {
        let config = self.settings.lift.clone();
        match LiftRunner::start(config, &mut self.arm, now) {
            Ok(runner) => {
                let c = &runner.config;
                let text = format!(
                    "lift test: J{}, {:.2} Nm, {} °/s, {} lift(s)",
                    c.node + 1,
                    c.peak_nm(),
                    c.speed,
                    c.lifts
                );
                self.log(Level::Info, text);
                self.lift = Some(runner);
                self.lift_saved = false;
                self.lift_message.clear();
            }
            Err(e) => self.log(Level::Warning, format!("lift test not started: {e}")),
        }
    }
}

fn scale_text(amps: f64) -> String {
    let cs = amps_to_cs(amps);
    format!("= {:.2} A RMS (CS {cs})", cs_to_amps(cs))
}

fn joint_card(
    ui: &mut Ui,
    arm: &Arm,
    node: usize,
    torque: Option<f64>,
    input: &mut JointInput,
    now: Instant,
) -> Option<Action> {
    let joint = &arm.joints[node];
    let config = &arm.config[node];
    let live = joint.live(now);
    let answering = live.is_some_and(DriverStatus::comm_ok);
    let enabled = live.is_some_and(DriverStatus::enabled);
    let free = arm.reserved != Some(node);
    let mut action = None;
    ui.spacing_mut().item_spacing.y = 6.0;

    ui.horizontal(|ui| {
        ui.label(RichText::new(format!("J{}", node + 1)).size(16.0).color(ACCENT));
        ui.label(RichText::new(&config.name).size(14.0));
        let (text, color) = describe(joint.status.as_ref(), now);
        chip(ui, &text, color);
        if !free {
            chip(ui, "lift test", WARN);
        }
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let color = if live.is_some() { TEXT } else { DIM };
            let angle = arm.angle(node).map_or("-".into(), |a| format!("{a:+.2}°"));
            ui.label(RichText::new(angle).font(mono(19.0)).color(color));
            if let Some(status) = &joint.status {
                let text = format!("{:+} µsteps", status.xactual);
                ui.label(RichText::new(text).font(mono(11.0)).color(DIM));
            }
        });
    });

    let control_height = std::mem::replace(&mut ui.spacing_mut().interact_size.y, 16.0);
    ui.horizontal(|ui| {
        let width = ui.available_width();
        let part = |ui: &mut Ui, share: f32, add: &mut dyn FnMut(&mut Ui)| {
            let size = vec2(width * share, 16.0);
            ui.allocate_ui(size, |ui| {
                ui.set_width(size.x);
                add(ui);
            });
        };
        part(ui, 0.60, &mut |ui| {
            angle_bar(ui, arm.angle(node), arm.target_angle(node), config.limits);
        });
        part(ui, 0.40 - 10.0 / width, &mut |ui| {
            torque_bar(ui, torque, config.max_nm).on_hover_text(
                "Calculated torque at the output and its limit in Nm: weight and acceleration of \
                 the links and the payload, without friction. Needs the status of all joints, and \
                 0° has to be the upright pose of the 3D model.",
            );
        });
    });
    ui.spacing_mut().interact_size.y = control_height;

    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 6.0;
        ui.add_enabled_ui(answering && enabled && free, |ui| {
            segmented(ui, &mut input.unit, &[(Unit::Degrees, "°"), (Unit::Microsteps, "µst")]);
            let minus = ui.add_sized([30.0, 27.0], egui::Button::new("−")).clicked();
            match input.unit {
                Unit::Degrees => {
                    ui.add_sized(
                        [76.0, 27.0],
                        egui::DragValue::new(&mut input.degrees)
                            .range(0.01..=MAX_MOVE_DEG)
                            .speed(0.5)
                            .max_decimals(2)
                            .suffix("°"),
                    );
                }
                Unit::Microsteps => {
                    ui.add_sized(
                        [76.0, 27.0],
                        egui::DragValue::new(&mut input.usteps).range(1..=10_000_000).speed(50),
                    );
                }
            }
            let plus = ui.add_sized([30.0, 27.0], egui::Button::new("+")).clicked();
            if minus || plus {
                let sign = if plus { 1.0 } else { -1.0 };
                action = Some(match input.unit {
                    Unit::Degrees => Action::Turn(sign * input.degrees),
                    Unit::Microsteps => Action::Jog(sign as i64 * i64::from(input.usteps)),
                });
            }
            ui.add_space(6.0);
            ui.add_sized(
                [72.0, 27.0],
                egui::DragValue::new(&mut input.goal)
                    .range(-MAX_MOVE_DEG..=MAX_MOVE_DEG)
                    .speed(0.5)
                    .max_decimals(2)
                    .suffix("°"),
            );
            if ui.button("Go to").clicked() {
                action = Some(Action::Goto(input.goal));
            }
        });
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let power = egui::Button::new(if enabled { "Disable" } else { "Enable" });
            if ui.add_enabled(answering && free, power.min_size(vec2(68.0, 0.0))).clicked() {
                action = Some(Action::Power(!enabled));
            }
            let stop = egui::Button::new(RichText::new("Stop").color(BAD));
            if ui.add_enabled(live.is_some(), stop).clicked() {
                action = Some(Action::Stop);
            }
            let still = live.is_some_and(|s| !s.moving());
            let hint = "Declares the present position to be 0°";
            if ui
                .add_enabled(still && free, egui::Button::new("Zero"))
                .on_hover_text(hint)
                .clicked()
            {
                action = Some(Action::Zero);
            }
        });
    });
    action
}

/// Angle over time of the running or last test.
fn trace_plot(ui: &mut Ui, runner: &LiftRunner) {
    let (rect, response) =
        ui.allocate_exact_size(vec2(ui.available_width(), 120.0), Sense::hover());
    let painter = ui.painter();
    painter.rect_filled(rect, 8.0, BG);
    let area = egui::Rect::from_min_max(rect.min + vec2(44.0, 12.0), rect.max - vec2(12.0, 12.0));
    let top = runner.config.sweep_deg.max(1.0);
    let end = runner.trace.last().map_or(1.0, |s| s[0]).max(5.0);
    let at = |t: f64, angle: f64| {
        pos2(
            area.left() + area.width() * (t / end) as f32,
            area.bottom() - area.height() * (angle / top).clamp(-0.08, 1.08) as f32,
        )
    };
    let font = egui::FontId::proportional(10.5);
    for angle in [0.0, 90.0, top] {
        if angle > top || angle == 90.0 && top - 90.0 < top * 0.13 && top != 90.0 {
            continue;
        }
        let y = at(0.0, angle).y;
        painter.hline(area.x_range(), y, Stroke::new(1.0, LINE));
        let label = format!("{angle:.0}°");
        painter.text(pos2(area.left() - 8.0, y), egui::Align2::RIGHT_CENTER, label, font.clone(), DIM);
    }
    let points: Vec<egui::Pos2> = runner.trace.iter().map(|s| at(s[0], s[1])).collect();
    painter.line(points, Stroke::new(2.0, ACCENT));

    if let Some(pointer) = response.hover_pos() {
        let t = f64::from((pointer.x - area.left()) / area.width()) * end;
        let index = runner.trace.partition_point(|s| s[0] < t);
        if let Some([t, angle, load]) = runner.trace.get(index) {
            painter.circle_filled(at(*t, *angle), 4.0, TEXT);
            response.on_hover_text(format!("{t:.1} s\n{angle:.1}°\n{load:.2} Nm"));
        }
    }
}
