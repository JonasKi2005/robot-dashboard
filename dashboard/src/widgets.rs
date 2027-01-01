//! Small building blocks shared by all tabs.

use eframe::egui::{
    self, Align2, Button, Color32, CornerRadius, DragValue, FontId, Frame, Margin, Response,
    RichText, Sense, Stroke, Ui, pos2, vec2,
};
use std::ops::RangeInclusive;

use crate::theme::*;

pub fn card<R>(ui: &mut Ui, selected: bool, add: impl FnOnce(&mut Ui) -> R) -> Response {
    Frame::new()
        .fill(CARD)
        .stroke(Stroke::new(1.0, if selected { ACCENT } else { LINE }))
        .corner_radius(CornerRadius::same(11))
        .inner_margin(Margin::symmetric(14, 8))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            add(ui)
        })
        .response
}

/// A small coloured label.
pub fn chip(ui: &mut Ui, text: &str, color: Color32) -> Response {
    let galley = ui.painter().layout_no_wrap(text.to_owned(), FontId::proportional(11.0), color);
    let (rect, response) = ui.allocate_exact_size(galley.size() + vec2(14.0, 7.0), Sense::hover());
    ui.painter().rect_filled(rect, CornerRadius::same(255), tint(color, 0.17));
    ui.painter().galley(rect.center() - galley.size() / 2.0, galley, color);
    response
}

pub fn dim(ui: &mut Ui, text: &str) -> Response {
    ui.label(RichText::new(text).color(DIM).size(12.0))
}

pub fn primary(text: &str) -> Button<'_> {
    Button::new(RichText::new(text).color(Color32::from_rgb(8, 16, 30)))
        .fill(ACCENT)
        .stroke(Stroke::NONE)
}

pub fn danger(text: &str) -> Button<'_> {
    Button::new(RichText::new(text).color(Color32::WHITE).size(14.0))
        .fill(Color32::from_rgb(0xD9, 0x3A, 0x3F))
        .stroke(Stroke::NONE)
        .min_size(vec2(104.0, 32.0))
}

/// Buttons of which exactly one is selected. True if the choice changed.
pub fn segmented<T: PartialEq + Copy>(ui: &mut Ui, value: &mut T, options: &[(T, &str)]) -> bool {
    let mut changed = false;
    Frame::new().fill(BG).corner_radius(CornerRadius::same(8)).inner_margin(2).show(ui, |ui| {
        ui.spacing_mut().item_spacing.x = 2.0;
        // A right-aligned row starts with its last button.
        let reversed = ui.layout().prefer_right_to_left();
        ui.horizontal(|ui| {
            for i in 0..options.len() {
                let (option, text) = &options[if reversed { options.len() - 1 - i } else { i }];
                let on = value == option;
                let button = Button::new(RichText::new(*text).color(if on { TEXT } else { DIM }))
                    .fill(if on { CONTROL } else { Color32::TRANSPARENT })
                    .stroke(Stroke::NONE)
                    .min_size(vec2(0.0, 23.0));
                if ui.add(button).clicked() && !on {
                    *value = *option;
                    changed = true;
                }
            }
        });
    });
    changed
}

/// A number field of fixed width.
pub fn number<N: egui::emath::Numeric>(
    ui: &mut Ui,
    value: &mut N,
    range: RangeInclusive<N>,
    speed: f64,
    suffix: &str,
) -> Response {
    let field = DragValue::new(value).range(range).speed(speed).max_decimals(if N::INTEGRAL { 0 } else { 2 }).suffix(suffix);
    ui.add_sized([92.0, 27.0], field)
}

/// One line of a form: caption on the left, field behind it.
pub fn field<R>(ui: &mut Ui, caption: &str, add: impl FnOnce(&mut Ui) -> R) -> R {
    let result = ui
        .horizontal(|ui| {
            let size = vec2(168.0, 27.0);
            ui.allocate_ui_with_layout(size, egui::Layout::left_to_right(egui::Align::Center), |ui| {
                ui.set_min_width(size.x);
                dim(ui, caption);
            });
            add(ui)
        })
        .inner;
    ui.end_row();
    result
}

/// A torque and the colour for its share of the limit.
pub fn torque_text(torque: f64, limit: f64) -> (String, Color32) {
    // No "-0.00" for a joint without load
    let torque = if torque.abs() < 0.005 { 0.0 } else { torque };
    let color = match torque.abs() / limit {
        share if share > 1.0 => BAD,
        share if share > 0.8 => WARN,
        _ => TEXT,
    };
    (format!("{torque:+.2} Nm"), color)
}

/// Torque of a joint as a number and as a share of its limit.
pub fn torque_bar(ui: &mut Ui, torque: Option<f64>, limit: f64) -> Response {
    let (rect, response) = ui.allocate_exact_size(vec2(ui.available_width(), 16.0), Sense::hover());
    let painter = ui.painter();
    let (text, color) = torque.map_or(("- Nm".into(), DIM), |t| torque_text(t, limit));
    painter.text(rect.left_center() + vec2(66.0, 0.0), Align2::RIGHT_CENTER, text, mono(11.5), color);
    let label = format!("{limit:.1}");
    painter.text(rect.right_center(), Align2::RIGHT_CENTER, label, FontId::proportional(10.5), DIM);
    let bar = egui::Rect::from_x_y_ranges(
        rect.left() + 76.0..=rect.right() - 30.0,
        rect.center().y - 2.0..=rect.center().y + 2.0,
    );
    painter.rect_filled(bar, 2.0, CONTROL);
    if let Some(torque) = torque {
        let share = (torque.abs() / limit).clamp(0.0, 1.0) as f32;
        let fill = if color == TEXT { ACCENT } else { color };
        painter.rect_filled(bar.with_max_x(bar.left() + bar.width() * share), 2.0, fill);
    }
    response
}

/// Shows where an angle lies between its limits, and where it is going.
pub fn angle_bar(ui: &mut Ui, angle: Option<f64>, target: Option<f64>, limits: Option<(f64, f64)>) {
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 16.0), Sense::hover());
    let painter = ui.painter();
    let endless = limits.is_none();
    let (low, high) = limits.unwrap_or((-180.0, 180.0));
    let text_width = 40.0;
    let (left, right) = (rect.left() + text_width, rect.right() - text_width);
    let y = rect.center().y;
    let x_of = |a: f64| {
        let a = if endless { (a + 180.0).rem_euclid(360.0) - 180.0 } else { a };
        left + (right - left) * ((a - low) / (high - low)).clamp(0.0, 1.0) as f32
    };

    let font = FontId::proportional(10.5);
    let label = |a: f64| if endless { "∞".to_owned() } else { format!("{a:.0}°") };
    painter.text(rect.left_center(), Align2::LEFT_CENTER, label(low), font.clone(), DIM);
    painter.text(rect.right_center(), Align2::RIGHT_CENTER, label(high), font, DIM);

    let bar = |a: f32, b: f32| egui::Rect::from_min_max(pos2(a.min(b), y - 2.0), pos2(a.max(b), y + 2.0));
    painter.rect_filled(bar(left, right), 2.0, CONTROL);
    let zero = x_of(0.0);
    painter.vline(zero, y - 5.0..=y + 5.0, Stroke::new(1.0, CONTROL_HOVER));

    let Some(angle) = angle else { return };
    let x = x_of(angle);
    let outside = !endless && !(low - 0.05..=high + 0.05).contains(&angle);
    let color = if outside { WARN } else { ACCENT };
    painter.rect_filled(bar(zero, x), 2.0, color);
    if let Some(target) = target {
        painter.circle_stroke(pos2(x_of(target), y), 4.5, Stroke::new(1.5, ACCENT));
    }
    painter.circle_filled(pos2(x, y), 5.5, color);
    painter.circle_filled(pos2(x, y), 2.5, CARD);
}
