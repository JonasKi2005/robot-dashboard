//! Colours, fonts and spacing of the whole window.

use eframe::egui::{
    self, Color32, CornerRadius, FontData, FontDefinitions, FontFamily, FontId, Margin, Stroke,
    TextStyle, Visuals, vec2,
};
use std::sync::Arc;

pub const BG: Color32 = Color32::from_rgb(0x0D, 0x10, 0x15);
pub const PANEL: Color32 = Color32::from_rgb(0x13, 0x17, 0x1E);
pub const CARD: Color32 = Color32::from_rgb(0x1A, 0x1F, 0x28);
pub const CONTROL: Color32 = Color32::from_rgb(0x25, 0x2C, 0x38);
pub const CONTROL_HOVER: Color32 = Color32::from_rgb(0x30, 0x39, 0x48);
pub const LINE: Color32 = Color32::from_rgb(0x28, 0x30, 0x3C);
pub const TEXT: Color32 = Color32::from_rgb(0xE8, 0xEC, 0xF2);
pub const DIM: Color32 = Color32::from_rgb(0x93, 0x9D, 0xAD);
pub const ACCENT: Color32 = Color32::from_rgb(0x5B, 0x9D, 0xFF);
pub const OK: Color32 = Color32::from_rgb(0x42, 0xD3, 0x92);
pub const WARN: Color32 = Color32::from_rgb(0xF5, 0xB9, 0x4D);
pub const BAD: Color32 = Color32::from_rgb(0xFF, 0x6B, 0x6B);

/// A transparent version of a colour, for backgrounds behind text of it.
pub fn tint(color: Color32, strength: f32) -> Color32 {
    CARD.lerp_to_gamma(color, strength)
}

pub fn mono(size: f32) -> FontId {
    FontId::new(size, FontFamily::Monospace)
}

pub fn install(ctx: &egui::Context) {
    install_fonts(ctx);
    ctx.set_theme(egui::Theme::Dark);
    ctx.all_styles_mut(|style| {
        style.text_styles = [
            (TextStyle::Small, FontId::proportional(11.0)),
            (TextStyle::Body, FontId::proportional(13.0)),
            (TextStyle::Button, FontId::proportional(13.0)),
            (TextStyle::Monospace, mono(12.0)),
            (TextStyle::Heading, FontId::proportional(17.0)),
        ]
        .into();
        style.spacing.item_spacing = vec2(8.0, 8.0);
        style.spacing.button_padding = vec2(10.0, 5.0);
        style.spacing.interact_size = vec2(32.0, 27.0);
        style.spacing.menu_margin = Margin::same(8);
        style.visuals = visuals();
    });
}

/// Uses the system fonts of macOS if they are there, else those of egui.
fn install_fonts(ctx: &egui::Context) {
    let mut fonts = FontDefinitions::default();
    for (family, name, path) in [
        (FontFamily::Proportional, "system", "/System/Library/Fonts/SFNS.ttf"),
        (FontFamily::Monospace, "system-mono", "/System/Library/Fonts/SFNSMono.ttf"),
    ] {
        if let Ok(data) = std::fs::read(path) {
            fonts.font_data.insert(name.into(), Arc::new(FontData::from_owned(data)));
            fonts.families.entry(family).or_default().insert(0, name.into());
        }
    }
    ctx.set_fonts(fonts);
}

fn visuals() -> Visuals {
    let mut v = Visuals::dark();
    let radius = CornerRadius::same(7);
    v.panel_fill = BG;
    v.window_fill = CARD;
    v.window_stroke = Stroke::new(1.0, LINE);
    v.window_corner_radius = CornerRadius::same(12);
    v.menu_corner_radius = CornerRadius::same(9);
    v.extreme_bg_color = BG;
    v.faint_bg_color = PANEL;
    v.weak_text_color = Some(DIM);
    v.hyperlink_color = ACCENT;
    v.warn_fg_color = WARN;
    v.error_fg_color = BAD;
    v.selection.bg_fill = ACCENT.gamma_multiply(0.45);
    v.selection.stroke = Stroke::new(1.0, TEXT);
    v.slider_trailing_fill = true;

    let w = &mut v.widgets;
    for (state, fill, stroke, text) in [
        (&mut w.noninteractive, CARD, LINE, TEXT),
        (&mut w.inactive, CONTROL, CONTROL, TEXT),
        (&mut w.hovered, CONTROL_HOVER, ACCENT, TEXT),
        (&mut w.active, CONTROL_HOVER, ACCENT, Color32::WHITE),
        (&mut w.open, CONTROL_HOVER, LINE, TEXT),
    ] {
        state.bg_fill = fill;
        state.weak_bg_fill = fill;
        state.bg_stroke = Stroke::new(1.0, stroke);
        state.fg_stroke = Stroke::new(1.0, text);
        state.corner_radius = radius;
        state.expansion = 0.0;
    }
    v
}
