//! The 3D panel on the right side of the window.

use std::path::{Path, PathBuf};
use std::sync::Arc;

use eframe::egui::{self, Align2, FontId, RichText, Sense, Slider, Ui, Vec2, vec2};
use eframe::glow;
use glam::{Mat4, Vec3};
use joint_lib::dynamics::{Dynamics, Payload};
use usb_lib::protocol::DRV_COUNT;

use crate::model::RobotModel;
use crate::render::{Renderer, Scene, callback};
use crate::theme::*;
use crate::widgets::*;

/// The model of the arm, exported from Fusion.
pub const BUILT_IN: &str = "urdf/robot_arm/robot_arm.urdf";

const FIELD_OF_VIEW: f32 = 0.6;
const HOME: (f32, f32) = (-0.95, 0.30);

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Pose {
    /// Shows what the arm reports.
    Live,
    /// Shows the sliders. Nothing is sent to the arm.
    Preview,
}

struct Loaded {
    model: RobotModel,
    renderer: Arc<Renderer>,
    center: Vec3,
    radius: f32,
}

pub struct RobotView {
    loaded: Result<Loaded, String>,
    pub pose: Pose,
    preview: [f64; DRV_COUNT],
    /// Angles on screen; they follow the 20 Hz status smoothly.
    shown: [f64; DRV_COUNT],
    yaw: f32,
    pitch: f32,
    zoom: f32,
    pan: Vec3,
}

/// What the panel needs to know about the joints.
pub struct JointView {
    /// Degrees around the URDF axis.
    pub angle: f64,
    pub limits: Option<(f64, f64)>,
    pub max_nm: f64,
}

impl RobotView {
    pub fn new(gl: &glow::Context, path: &Path) -> Self {
        let mut view = Self {
            loaded: Err(String::new()),
            pose: Pose::Live,
            preview: [0.0; DRV_COUNT],
            shown: [0.0; DRV_COUNT],
            yaw: HOME.0,
            pitch: HOME.1,
            zoom: 1.0,
            pan: Vec3::ZERO,
        };
        view.load(gl, path);
        view
    }

    /// Replaces the model. On an error the panel shows a placeholder.
    pub fn load(&mut self, gl: &glow::Context, path: &Path) {
        if let Ok(old) = &self.loaded {
            old.renderer.destroy(gl);
        }
        self.loaded = RobotModel::load(path).and_then(|model| {
            let (low, high) = model.bounds(&model.link_poses(&[]));
            let radius = ((high - low).length() / 2.0).max(0.01);
            let renderer = Arc::new(Renderer::new(gl, &model, (radius * 2.6).min(20.0))?);
            Ok(Loaded { model, renderer, center: (low + high) / 2.0, radius })
        });
        self.pan = Vec3::ZERO;
        self.zoom = 1.0;
    }

    pub fn error(&self) -> Option<&str> {
        self.loaded.as_ref().err().map(String::as_str)
    }

    pub fn warnings(&self) -> &[String] {
        self.loaded.as_ref().map_or(&[], |l| &l.model.warnings)
    }

    /// Torque calculation of the model, if its URDF has masses.
    pub fn dynamics(&self) -> Option<&Dynamics> {
        self.loaded.as_ref().ok()?.model.dynamics.as_ref()
    }

    pub fn joint_count(&self) -> usize {
        self.loaded.as_ref().map_or(0, |l| l.model.moving.len())
    }

    pub fn destroy(&self, gl: &glow::Context) {
        if let Ok(loaded) = &self.loaded {
            loaded.renderer.destroy(gl);
        }
    }

    /// Draws the panel. Returns a URDF the user chose.
    pub fn ui(
        &mut self,
        ui: &mut Ui,
        joints: &[JointView; DRV_COUNT],
        selected: usize,
        live: bool,
        payload: Payload,
    ) -> Option<UrdfChoice> {
        let mut choice = None;
        ui.horizontal(|ui| {
            let name = self.loaded.as_ref().map_or("Robot", |l| l.model.name.as_str());
            ui.label(RichText::new(name).size(15.0));
            if self.pose == Pose::Preview {
                chip(ui, "PREVIEW, NOT SENT", WARN);
            } else if live {
                chip(ui, "LIVE", OK);
            } else {
                chip(ui, "NO DATA", DIM);
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.menu_button("URDF", |ui| {
                    dim(ui, "Drop a .urdf file onto the window to load it");
                    if ui.button("Reload").clicked() {
                        choice = Some(UrdfChoice::Reload);
                    }
                    if ui.button("Use the built-in model").clicked() {
                        choice = Some(UrdfChoice::BuiltIn);
                    }
                });
                if segmented(ui, &mut self.pose, &[(Pose::Live, "Live"), (Pose::Preview, "Preview")])
                    && self.pose == Pose::Preview
                {
                    self.preview = std::array::from_fn(|n| joints[n].angle);
                }
            });
        });

        if self.pose == Pose::Preview {
            egui::Panel::bottom("preview")
                .show_separator_line(false)
                .frame(egui::Frame::new().inner_margin(egui::Margin::symmetric(0, 6)))
                .show(ui, |ui| self.sliders(ui, joints, payload));
        }

        let wanted = match self.pose {
            Pose::Live => std::array::from_fn(|n| joints[n].angle),
            Pose::Preview => self.preview,
        };
        self.follow(ui, wanted);

        let (rect, response) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
        ui.painter().rect_filled(rect, 12.0, BG);
        match &self.loaded {
            Err(error) => {
                placeholder(ui, rect, error);
            }
            Ok(_) => {
                self.navigate(ui, &response);
                self.scene(ui, rect, selected);
            }
        }
        choice
    }

    /// Moves the shown angles towards the wanted ones.
    fn follow(&mut self, ui: &Ui, wanted: [f64; DRV_COUNT]) {
        let dt = f64::from(ui.input(|i| i.stable_dt)).min(0.1);
        let share = 1.0 - (-dt * 18.0).exp();
        for (shown, wanted) in self.shown.iter_mut().zip(wanted) {
            let rest = wanted - *shown;
            // A jump, for example after setting the zero position
            if rest.abs() < 0.01 || rest.abs() > 60.0 {
                *shown = wanted;
            } else {
                *shown += rest * share;
                ui.ctx().request_repaint();
            }
        }
    }

    fn sliders(&mut self, ui: &mut Ui, joints: &[JointView; DRV_COUNT], payload: Payload) {
        let angles = self.preview.map(f64::to_radians);
        let torques = self.dynamics().map(|d| d.holding_torques(&angles, payload));
        ui.columns(2, |columns| {
            for n in 0..DRV_COUNT {
                let ui = &mut columns[n / 3];
                let (low, high) = joints[n].limits.unwrap_or((-180.0, 180.0));
                ui.horizontal(|ui| {
                    ui.label(RichText::new(format!("J{}", n + 1)).color(DIM));
                    ui.spacing_mut().slider_width = (ui.available_width() - 142.0).max(40.0);
                    ui.add(Slider::new(&mut self.preview[n], low..=high).suffix("°").fixed_decimals(1));
                    if let Some(&torque) = torques.as_ref().and_then(|t| t.get(n)) {
                        let (text, color) = torque_text(torque, joints[n].max_nm);
                        ui.label(RichText::new(text).font(mono(11.5)).color(color))
                            .on_hover_text("Torque needed to hold this pose");
                    }
                });
            }
        });
        if ui.button("All joints to 0°").clicked() {
            self.preview = [0.0; DRV_COUNT];
        }
    }

    fn navigate(&mut self, ui: &Ui, response: &egui::Response) {
        let drag = response.drag_delta();
        let shift = ui.input(|i| i.modifiers.shift);
        if response.dragged_by(egui::PointerButton::Primary) && !shift {
            self.yaw -= drag.x * 0.008;
            self.pitch = (self.pitch + drag.y * 0.008).clamp(-0.2, 1.55);
        } else if drag != Vec2::ZERO {
            let (_, right, up) = self.camera();
            let scale = self.distance() * FIELD_OF_VIEW / response.rect.height();
            self.pan += (up * drag.y - right * drag.x) * scale;
        }
        if response.hovered() {
            let (scroll, pinch) = ui.input(|i| (i.smooth_scroll_delta.y, i.zoom_delta()));
            self.zoom = (self.zoom * (scroll * 0.003).exp() * pinch).clamp(0.3, 8.0);
        }
        if response.double_clicked() {
            (self.yaw, self.pitch, self.zoom, self.pan) = (HOME.0, HOME.1, 1.0, Vec3::ZERO);
        }
    }

    /// Direction from the target to the eye, right and up.
    fn camera(&self) -> (Vec3, Vec3, Vec3) {
        let (sin_yaw, cos_yaw) = self.yaw.sin_cos();
        let (sin_pitch, cos_pitch) = self.pitch.sin_cos();
        let back = Vec3::new(cos_pitch * cos_yaw, cos_pitch * sin_yaw, sin_pitch);
        let right = Vec3::new(-sin_yaw, cos_yaw, 0.0);
        (back, right, back.cross(right))
    }

    fn distance(&self) -> f32 {
        let radius = self.loaded.as_ref().map_or(1.0, |l| l.radius);
        radius / (FIELD_OF_VIEW / 2.0).sin() / self.zoom
    }

    fn scene(&self, ui: &mut Ui, rect: egui::Rect, selected: usize) {
        let Ok(loaded) = &self.loaded else { return };
        if rect.width() < 2.0 || rect.height() < 2.0 {
            return;
        }
        let model = &loaded.model;
        let angles = self.shown.map(|a| a.to_radians() as f32);
        let link_poses = model.link_poses(&angles);
        let tool = model.tool_position(&link_poses) * 1000.0;

        // A narrow panel needs more distance to show the whole arm.
        let aspect = rect.width() / rect.height();
        let distance = self.distance() / (aspect / 0.7).min(1.0);
        let (back, _, up) = self.camera();
        let target = loaded.center + self.pan;
        let eye = target + back * distance;
        let projection = perspective(FIELD_OF_VIEW, aspect, distance * 0.02, distance * 8.0);
        let scene = Scene {
            view_projection: projection * look_at(eye, target, up),
            eye,
            link_poses,
            highlight: model.moving.get(selected).map(|(_, link)| *link),
            floor: (loaded.radius * 2.6).min(20.0),
        };
        ui.painter().add(egui::PaintCallback {
            rect,
            callback: callback(loaded.renderer.clone(), scene),
        });

        let painter = ui.painter();
        let small = FontId::proportional(11.0);
        painter.text(
            rect.left_bottom() + vec2(14.0, -12.0),
            Align2::LEFT_BOTTOM,
            "drag: rotate   shift+drag: move   scroll: zoom   double click: reset",
            small.clone(),
            DIM,
        );
        painter.text(
            rect.left_top() + vec2(14.0, 12.0),
            Align2::LEFT_TOP,
            format!("tool  x {:.0}   y {:.0}   z {:.0} mm", tool.x, tool.y, tool.z),
            mono(11.5),
            DIM,
        );
    }
}

pub enum UrdfChoice {
    Reload,
    BuiltIn,
}

/// The file to show for a setting.
pub fn urdf_path(own: Option<&PathBuf>) -> PathBuf {
    own.cloned().unwrap_or_else(|| crate::settings::project_dir().join(BUILT_IN))
}

fn placeholder(ui: &Ui, rect: egui::Rect, error: &str) {
    let painter = ui.painter();
    let c = rect.center() - vec2(0.0, 60.0);
    let stroke = egui::Stroke::new(3.0, CONTROL_HOVER);
    let points = [vec2(-40.0, 70.0), vec2(-40.0, 25.0), vec2(-5.0, -45.0), vec2(50.0, -25.0)].map(|d| c + d);
    painter.line_segment([c + vec2(-75.0, 70.0), c + vec2(-5.0, 70.0)], stroke);
    for pair in points.windows(2) {
        painter.line_segment([pair[0], pair[1]], stroke);
    }
    for point in &points[1..] {
        painter.circle(*point, 8.0, BG, egui::Stroke::new(3.0, ACCENT));
    }
    let galley = painter.layout(
        format!("No robot model\nDrop a .urdf file onto this window.\n\n{error}"),
        FontId::proportional(13.0),
        DIM,
        rect.width() - 60.0,
    );
    painter.galley(c + vec2(-galley.size().x / 2.0, 100.0), galley, DIM);
}

/// OpenGL perspective, depth from -1 to 1.
fn perspective(fov_y: f32, aspect: f32, near: f32, far: f32) -> Mat4 {
    let f = 1.0 / (fov_y / 2.0).tan();
    let d = near - far;
    Mat4::from_cols_array(&[
        f / aspect, 0.0, 0.0, 0.0, //
        0.0, f, 0.0, 0.0, //
        0.0, 0.0, (near + far) / d, -1.0, //
        0.0, 0.0, 2.0 * near * far / d, 0.0,
    ])
}

fn look_at(eye: Vec3, target: Vec3, up: Vec3) -> Mat4 {
    let back = (eye - target).normalize();
    let right = up.cross(back).normalize();
    let up = back.cross(right);
    Mat4::from_cols(right.extend(0.0), up.extend(0.0), back.extend(0.0), eye.extend(1.0)).inverse()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn camera_looks_at_its_target() {
        let (eye, target) = (Vec3::new(2.0, 1.0, 1.0), Vec3::new(0.0, 0.0, 0.4));
        let m = perspective(0.6, 1.5, 0.1, 10.0) * look_at(eye, target, Vec3::Z);
        let center = m.project_point3(target);
        assert!(center.x.abs() < 1e-5 && center.y.abs() < 1e-5);
        assert!(m.project_point3(target + Vec3::Z * 0.1).y > 0.0);
        assert!((-1.0..1.0).contains(&center.z));
    }
}
