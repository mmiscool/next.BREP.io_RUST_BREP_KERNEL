//! Checkbox, switch and slider.
use super::{paint, Interact, Show};
use crate::theme::{radius, space, Text, Theme, BORDER};
use eframe::egui::{self, Color32, Rect, Stroke, Vec2};

/// A checkbox's value: a mixed selection is `Indeterminate` (a dash).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Check {
    Off,
    On,
    Indeterminate,
}

impl From<bool> for Check {
    fn from(on: bool) -> Self {
        if on { Check::On } else { Check::Off }
    }
}

/// The 16 px box and its label. Returns the response; `clicked()` means the
/// caller should toggle (an indeterminate box becomes on).
pub fn checkbox_shown(ui: &mut egui::Ui, state: Check, label: &str, enabled: bool, show: Show) -> egui::Response {
    let enabled = enabled && ui.is_enabled();
    let theme = Theme::of(ui);
    let c = &theme.colors;
    let g = paint::galley(ui, label, theme.font(Text::Body));
    let gap = if label.is_empty() { 0.0 } else { space::SM };
    let size = Vec2::new(16.0 + gap + g.size().x, theme.control_height());
    let sense = if enabled { egui::Sense::click() } else { egui::Sense::hover() };
    let (rect, response) = ui.allocate_exact_size(size, sense);
    response.widget_info(|| egui::WidgetInfo::selected(egui::WidgetType::Checkbox, enabled, state == Check::On, label));
    if ui.is_rect_visible(rect) {
        let it = Interact::of(&response, show, enabled);
        let on = ui.ctx().animate_bool_with_time(response.id.with("on"), state != Check::Off, theme.motion_base());
        let boxr = Rect::from_center_size(egui::pos2(rect.left() + 8.0, rect.center().y), Vec2::splat(16.0));
        let rest_fill = if enabled { c.bg_input } else { crate::theme::over(c.bg_panel, c.hover) };
        let on_fill = if enabled { c.accent_fill } else { c.text_disabled };
        let mut fill = paint::lerp_color(rest_fill, on_fill, on);
        if it.hovered {
            fill = crate::theme::over(fill, if it.pressed { c.pressed } else { c.hover });
        }
        let border = paint::lerp_color(if enabled { c.border_strong } else { c.border_subtle }, on_fill, on);
        ui.painter().rect(boxr, radius::INPUT, fill, Stroke::new(BORDER, border), egui::StrokeKind::Inside);
        if it.focused {
            paint::focus_ring(ui, boxr, radius::INPUT, &theme);
        }
        let mark = Stroke::new(1.8, paint::lerp_color(Color32::TRANSPARENT, c.on_accent, on));
        match state {
            Check::On => paint::tick(ui.painter(), boxr.shrink(2.0), mark),
            Check::Indeterminate => paint::dash(ui.painter(), boxr, mark),
            Check::Off => {}
        }
        ui.painter().galley(egui::pos2(boxr.right() + gap, rect.center().y - g.size().y / 2.0), g, if enabled { c.text_primary } else { c.text_disabled });
    }
    response
}

/// A checkbox bound to a bool.
pub fn checkbox(ui: &mut egui::Ui, on: &mut bool, label: &str) -> egui::Response {
    let mut response = checkbox_shown(ui, Check::from(*on), label, true, Show::Live);
    if response.clicked() {
        *on = !*on;
        response.mark_changed();
    }
    response
}

/// A switch drawn in a fixed state (the gallery) or disabled.
pub fn switch_shown(ui: &mut egui::Ui, on: bool, label: &str, enabled: bool, show: Show) -> egui::Response {
    let enabled = enabled && ui.is_enabled();
    let theme = Theme::of(ui);
    let c = &theme.colors;
    let g = paint::galley(ui, label, theme.font(Text::Body));
    let gap = if label.is_empty() { 0.0 } else { space::MD };
    let size = Vec2::new(32.0 + gap + g.size().x, theme.control_height());
    let sense = if enabled { egui::Sense::click() } else { egui::Sense::hover() };
    let (rect, response) = ui.allocate_exact_size(size, sense);
    response.widget_info(|| egui::WidgetInfo::selected(egui::WidgetType::Checkbox, enabled, on, label));
    if ui.is_rect_visible(rect) {
        let it = Interact::of(&response, show, enabled);
        let t = ui.ctx().animate_bool_with_time(response.id.with("on"), on, theme.motion_base());
        let track = Rect::from_center_size(egui::pos2(rect.left() + 16.0, rect.center().y), Vec2::new(32.0, 18.0));
        let off_fill = if enabled { c.border_strong } else { c.border_subtle };
        let on_fill = if enabled { c.accent_fill } else { c.text_disabled };
        let mut fill = paint::lerp_color(off_fill, on_fill, t);
        if it.hovered {
            fill = crate::theme::over(fill, if it.pressed { c.pressed } else { c.hover });
        }
        ui.painter().rect_filled(track, 9.0, fill);
        if it.focused {
            paint::focus_ring(ui, track, 9.0, &theme);
        }
        let x = egui::lerp(track.left() + 9.0..=track.right() - 9.0, t);
        ui.painter().circle_filled(egui::pos2(x, track.center().y), 7.0, if enabled { Color32::WHITE } else { c.bg_panel });
        ui.painter().galley(egui::pos2(track.right() + gap, rect.center().y - g.size().y / 2.0), g, if enabled { c.text_primary } else { c.text_disabled });
    }
    response
}

/// A switch for an on/off setting that applies at once: a 32 x 18 track whose
/// knob slides.
pub fn switch(ui: &mut egui::Ui, on: &mut bool, label: &str) -> egui::Response {
    let mut response = switch_shown(ui, *on, label, true, Show::Live);
    if response.clicked() {
        *on = !*on;
        response.mark_changed();
    }
    response
}

/// A slider: a 4 px track with the accent filled part and a 14 px round
/// handle, which shows a halo on hover and the value in a tooltip while dragging.
pub fn slider(ui: &mut egui::Ui, value: &mut f32, range: std::ops::RangeInclusive<f32>, width: f32) -> egui::Response {
    slider_shown(ui, value, range, width, true, Show::Live)
}

pub fn slider_shown(ui: &mut egui::Ui, value: &mut f32, range: std::ops::RangeInclusive<f32>, width: f32, enabled: bool, show: Show) -> egui::Response {
    let enabled = enabled && ui.is_enabled();
    let theme = Theme::of(ui);
    let c = &theme.colors;
    let sense = if enabled { egui::Sense::click_and_drag() } else { egui::Sense::hover() };
    let (rect, mut response) = ui.allocate_exact_size(Vec2::new(width, theme.control_height()), sense);
    let (lo, hi) = (*range.start(), *range.end());
    let rail = Rect::from_center_size(rect.center(), Vec2::new(rect.width() - 14.0, 4.0));
    if enabled {
        if let Some(pos) = response.interact_pointer_pos() {
            let t = ((pos.x - rail.left()) / rail.width()).clamp(0.0, 1.0);
            let next = lo + (hi - lo) * t;
            if next != *value {
                *value = next;
                response.mark_changed();
            }
        }
        if response.has_focus() {
            let step = (hi - lo) / 100.0;
            let delta = ui.input(|i| f32::from(i.key_pressed(egui::Key::ArrowRight)) - f32::from(i.key_pressed(egui::Key::ArrowLeft)));
            if delta != 0.0 {
                *value = (*value + delta * step).clamp(lo, hi);
                response.mark_changed();
            }
        }
    }
    let current = *value;
    response.widget_info(|| egui::WidgetInfo::slider(enabled, f64::from(current), ""));
    if ui.is_rect_visible(rect) {
        let it = Interact::of(&response, show, enabled);
        let t = if hi > lo { ((*value - lo) / (hi - lo)).clamp(0.0, 1.0) } else { 0.0 };
        let x = egui::lerp(rail.left()..=rail.right(), t);
        ui.painter().rect_filled(rail, 2.0, if enabled { c.border_strong } else { c.border_subtle });
        let filled = Rect::from_min_max(rail.min, egui::pos2(x, rail.bottom()));
        ui.painter().rect_filled(filled, 2.0, if enabled { c.accent_ring } else { c.text_disabled });
        let halo = ui.ctx().animate_bool_with_time(response.id.with("halo"), it.hovered || response.dragged(), theme.motion_fast());
        let center = egui::pos2(x, rail.center().y);
        if halo > 0.0 {
            ui.painter().circle_filled(center, 7.0 + 5.0 * halo, paint::lerp_color(Color32::TRANSPARENT, c.accent_muted, halo));
        }
        ui.painter().circle(center, 7.0, if enabled { Color32::WHITE } else { c.bg_panel }, Stroke::new(BORDER, if enabled { c.accent_ring } else { c.border_strong }));
        if it.focused {
            ui.painter().circle_stroke(center, 9.0, Stroke::new(2.0, c.accent_ring));
        }
    }
    if response.dragged() {
        let text = super::input::format_number((f64::from(*value) * 100.0).round() / 100.0);
        response = response.on_hover_text_at_pointer(text);
    }
    response
}

/// A kit checkbox whose label wraps at the width it is given, for questions a
/// sentence long (the assembly Save's rows). [`checkbox`] lays its
/// label out on one line, which widened a fixed-width dialog past the screen.
/// A click on the box or on the text toggles it; the response covers both.
pub fn checkbox_wrapped(ui: &mut egui::Ui, on: &mut bool, label: &str) -> egui::Response {
    ui.horizontal_top(|ui| {
        let mut response = checkbox(ui, on, "");
        let enabled = ui.is_enabled();
        let text = ui.add(egui::Label::new(label).wrap().selectable(false).sense(if enabled { egui::Sense::click() } else { egui::Sense::hover() }));
        if enabled && text.clicked() {
            *on = !*on;
            response.mark_changed();
        }
        response | text
    })
    .inner
}
