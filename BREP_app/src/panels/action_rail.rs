//! action_rail — the SHARED right-side, single-column, uniform-width action
//! toolbar. It is the ONE renderer behind BOTH the modeling context bar
//! ([`super::context_bar`]) and the in-sketch context bar
//! ([`super::sketch`]), so the two look and behave identically: change the
//! layout here and both update. It draws INTO a caller-owned `ui` (the caller
//! owns the top-right `Area`/`Frame` and any stacking), measures every caption
//! up front to size the column to the WIDEST button, and stretches every button
//! to that shared width (100%).

use crate::theme::{space, Text, Theme};
use crate::ui_kit::{chrome_parts as chrome, Button};
use std::collections::HashMap;

/// One button on an action rail.
pub struct ActionItem {
    /// Stable key returned when clicked (and used for the verifier hit-rect).
    pub key: String,
    /// The caption drawn on the button.
    pub label: String,
    /// Hover tooltip.
    pub tooltip: String,
    /// Greyed-out + unclickable when false.
    pub enabled: bool,
    /// A shorter caption for the touch layout's offer strip, whose tiles are
    /// 60-84 pt wide (two lines); `None` = the label.
    pub strip_label: Option<String>,
}

impl ActionItem {
    pub fn new(key: impl Into<String>, label: impl Into<String>, tooltip: impl Into<String>) -> Self {
        Self {
            key: key.into(),
            label: label.into(),
            tooltip: tooltip.into(),
            enabled: true,
            strip_label: None,
        }
    }

    /// The caption the offer strip draws instead of the label.
    pub fn strip_label(mut self, label: impl Into<String>) -> Self {
        self.strip_label = Some(label.into());
        self
    }

    pub fn enabled(mut self, enabled: bool) -> Self {
        self.enabled = enabled;
        self
    }
}

/// Draw a titled single-column toolbar of uniform-width buttons into `ui`.
/// Returns the clicked item's key (if any). Records each button's rect into
/// `hits` (keyed by item key) for the headed verifier. The card's width is the
/// widest button; the optional `title`/`subtitle` wrap within that width.
pub fn action_rail(
    ui: &mut egui::Ui,
    title: Option<&str>,
    subtitle: Option<&str>,
    items: &[ActionItem],
    hits: &mut HashMap<String, egui::Rect>,
) -> Option<String> {
    if crate::viewport::touch::compact(ui.ctx()) {
        return mobile_chooser(ui, title, items, hits);
    }
    if items.is_empty() {
        return None;
    }

    // Width = the widest button as `ui_kit::Button` draws it: its caption in
    // the theme's body font, a leading icon slot, and the button's padding on
    // both sides. Titles are allowed to wrap within it.
    let theme = Theme::of(ui);
    let mut widest = 0.0f32;
    for item in items {
        let (_, rest) = crate::icon_text::split_caption(&item.label);
        widest = widest.max(chrome::button_width(ui, rest, leading_glyph(&item.label).is_some()));
    }
    let mut col_w = widest;
    // A rail of four short verbs ("Clear", "Hide", "Info", "Move" — an
    // assembly component) measured narrower than its own title, so "Selection
    // actions" wrapped onto two lines and the subtitle onto six. The title is
    // the floor of the column (ui-polish-2026-10-28 row 3).
    if let Some(title) = title {
        let title_w = crate::ui_kit::paint::galley(ui, title, theme.font(Text::Label)).size().x;
        col_w = col_w.max(title_w);
    }

    ui.set_width(col_w.max(1.0));
    if let Some(title) = title {
        ui.label(chrome::title(title, &theme));
    }
    if let Some(subtitle) = subtitle {
        ui.label(chrome::caption(subtitle, &theme));
    }
    ui.add_space(space::XXS);

    let full = ui.available_width();
    let mut clicked = None;
    for item in items {
        let (_, rest) = crate::icon_text::split_caption(&item.label);
        let mut button = Button::new(rest).min_width(full).enabled(item.enabled);
        if let Some(glyph) = leading_glyph(&item.label) {
            button = button.icon(glyph);
        }
        let resp = ui
            .add(button)
            .on_hover_text(&item.tooltip)
            // egui's plain hover tooltip is for ENABLED widgets only; a disabled
            // item's tooltip is the whole explanation of why it is greyed out.
            .on_disabled_hover_text(&item.tooltip);
        hits.insert(item.key.clone(), resp.rect);
        if resp.clicked() {
            clicked = Some(item.key.clone());
        }
    }
    clicked
}

/// A caption's leading catalogued glyph, as the key `ui_kit::Button::icon`
/// takes; `None` when the caption has no icon.
fn leading_glyph(label: &str) -> Option<&str> {
    let (icon, _) = crate::icon_text::split_caption(label);
    icon.map(|icon| &label[..icon.ch.len_utf8()])
}

// The mobile entry uses the SAME palette as Add feature and returns the same
// ActionItem key to the existing caller/dispatcher. Desktop rails stay inline.
const MOBILE_PALETTE: &str = "brep-mobile-actions-palette";
const MOBILE_REQUEST: &str = "brep-mobile-actions-request";
const MOBILE_CHOICE: &str = "brep-mobile-actions-choice";

pub(crate) fn open_mobile_actions(ctx: &egui::Context) {
    ctx.data_mut(|d| d.insert_temp(egui::Id::new(MOBILE_REQUEST), true));
}

pub(crate) fn close_mobile_actions(ctx: &egui::Context) {
    ctx.data_mut(|d| {
        let mut palette = d.get_temp::<crate::palette::Palette>(egui::Id::new(MOBILE_PALETTE)).unwrap_or_default();
        palette.close();
        d.remove::<String>(egui::Id::new(MOBILE_CHOICE));
        d.insert_temp(egui::Id::new(MOBILE_PALETTE), palette);
        d.insert_temp(egui::Id::new(MOBILE_REQUEST), false);
    });
}

fn mobile_chooser(ui: &mut egui::Ui, title: Option<&str>, items: &[ActionItem], hits: &mut HashMap<String, egui::Rect>) -> Option<String> {
    let ctx = ui.ctx().clone();
    // The inline strip (mobile editing A2), where the shell armed it this
    // frame: the first items as tiles, then More, which opens the list below.
    let strip = mobile_strip_frame(&ctx).and_then(|frame| strip(&ctx, frame, items));
    let (mut palette, requested) = ctx.data_mut(|d| {
        let palette = d.get_temp::<crate::palette::Palette>(egui::Id::new(MOBILE_PALETTE)).unwrap_or_default();
        let requested = d.get_temp::<bool>(egui::Id::new(MOBILE_REQUEST)).unwrap_or(false);
        d.insert_temp(egui::Id::new(MOBILE_REQUEST), false);
        (palette, requested)
    });
    let requested = requested || strip.as_ref().is_some_and(|tap| matches!(tap, StripTap::More));
    if let Some(StripTap::Item(key)) = strip {
        if items.iter().any(|item| item.enabled && item.key == key) {
            ctx.data_mut(|d| d.insert_temp(egui::Id::new(MOBILE_PALETTE), palette));
            return Some(key);
        }
    }
    let choices = || items.iter().map(|item| crate::palette::PaletteItem::new(&item.key, &item.label, vec![item.tooltip.clone()])).collect::<Vec<_>>();
    if requested { palette.open(choices(), title.unwrap_or("Selection actions"), "Search actions"); }
    let chosen = ctx.data_mut(|d| d.remove_temp::<String>(egui::Id::new(MOBILE_CHOICE)))
        .filter(|key| items.iter().any(|item| item.enabled && item.key == *key));
    if items.is_empty() { palette.close(); }
    else if palette.is_open() {
        let disabled = items.iter().filter(|item| !item.enabled).map(|item| (item.key.clone(), item.tooltip.clone())).collect();
        palette.refresh_items(choices(), disabled);
        for (key, rect) in palette.hits() {
            if let Some(key) = key.strip_prefix("item:") { hits.insert(key.to_owned(), *rect); }
        }
    }
    ctx.data_mut(|d| d.insert_temp(egui::Id::new(MOBILE_PALETTE), palette));
    chosen
}

// --- The inline strip (mobile editing A2, owner go 2026-12-06) -------------
//
// With a selection and no form open, the phone and tablet show the first
// offers in a row of tiles above the view's bottom edge, then "More", which
// opens the list above. The strip draws the items in the order the context
// bar hands them over (the engine's offers in its ranking, after the generic
// actions); it never reorders. "Clear" is left out: the selection controls
// beside the strip carry it (`panels::mobile_bar`).

const STRIP_FRAME: &str = "brep-mobile-strip-frame";
const STRIP_DRAWN: &str = "brep-mobile-strip-drawn";
const STRIP_REASON: &str = "brep-mobile-strip-reason";
/// A tile: 44 pt is the touch floor; the tile is taller to hold its label.
pub(crate) const STRIP_TILE: egui::Vec2 = egui::vec2(60.0, 58.0);
const STRIP_GAP: f32 = 4.0;
/// The widest a tile grows to when the row has room for fewer tiles.
const STRIP_TILE_MAX_W: f32 = 84.0;
const STRIP_MARGIN: f32 = 8.0;
/// How long a disabled tile's reason stays up after a tap, in seconds.
const REASON_SECONDS: f64 = 4.0;

/// Where the strip may draw this frame: the bottom bar under the 3D view
/// (`panels::dock`). The shell sets it every frame (None where the strip must
/// not show: a form is open, sketch mode, the desktop) before the context bar
/// draws.
pub(crate) fn set_mobile_strip_frame(ctx: &egui::Context, bar: Option<egui::Rect>) {
    ctx.data_mut(|d| {
        match bar {
            Some(bar) => { d.insert_temp(egui::Id::new(STRIP_FRAME), bar); }
            None => d.remove::<egui::Rect>(egui::Id::new(STRIP_FRAME)),
        }
        d.remove::<StripDrawn>(egui::Id::new(STRIP_DRAWN));
    });
}

fn mobile_strip_frame(ctx: &egui::Context) -> Option<egui::Rect> {
    ctx.data(|d| d.get_temp::<egui::Rect>(egui::Id::new(STRIP_FRAME)))
}

/// What the strip drew this frame: its tile rects (`strip:<key>`, `strip:more`, `strip:reason`)
/// and the keys it shows, in order.
#[derive(Clone, Default)]
pub(crate) struct StripDrawn {
    pub hits: HashMap<String, egui::Rect>,
    pub keys: Vec<String>,
    /// Each tile's caption, in `keys` order.
    pub labels: Vec<String>,
    pub reason: Option<String>,
}

pub(crate) fn mobile_strip_drawn(ctx: &egui::Context) -> Option<StripDrawn> {
    ctx.data(|d| d.get_temp::<StripDrawn>(egui::Id::new(STRIP_DRAWN)))
}

enum StripTap {
    Item(String),
    More,
}

/// How many item tiles fit beside More in `width` points: never fewer than
/// four (the tiles then shrink to share the row, still 44 pt or more).
pub(crate) fn strip_slots(width: f32) -> usize {
    let per = STRIP_TILE.x + STRIP_GAP;
    ((((width + STRIP_GAP) / per).floor() as usize).saturating_sub(1)).max(4)
}

/// The items the strip offers, in the integrator's order (2026-12-06): Edit
/// owning feature first (what a tap on the model most often wants), then the
/// offers (the engine's feature, constraint and PMI offers, the component
/// menu, plugins) in the order given, then the shell's own actions (Hide,
/// Info, Delete, …), which a phone spills into More. Clear is left out: the
/// selection controls carry it. Within each group nothing is reordered.
fn strip_items(items: &[ActionItem]) -> Vec<&ActionItem> {
    let shell = |item: &&ActionItem| item.key.starts_with("action:");
    let owning = items.iter().filter(|item| item.key == "action:edit-owning");
    let offers = items.iter().filter(|item| !shell(item));
    let rest = items.iter().filter(|item| shell(item) && !matches!(item.key.as_str(), "action:clear" | "action:edit-owning"));
    owning.chain(offers).chain(rest).collect()
}

fn strip(ctx: &egui::Context, bar: egui::Rect, items: &[ActionItem]) -> Option<StripTap> {
    let shown = strip_items(items);
    if shown.is_empty() {
        return None;
    }
    let left = bar.left() + STRIP_MARGIN;
    let width = (bar.width() - 2.0 * STRIP_MARGIN).max(0.0);
    let slots = strip_slots(width).min(shown.len());
    let tiles = slots + 1;
    // The tiles share the row, from the 44-pt floor up to a readable width.
    let tile_w = ((width - STRIP_GAP * (tiles - 1) as f32) / tiles as f32).clamp(crate::viewport::touch::TARGET, STRIP_TILE_MAX_W);
    let top = bar.center().y - STRIP_TILE.y / 2.0;
    let now = ctx.input(|i| i.time);
    let mut reason = ctx.data(|d| d.get_temp::<(String, f64)>(egui::Id::new(STRIP_REASON)))
        .filter(|(_, at)| now - at < REASON_SECONDS);
    let mut drawn = StripDrawn::default();
    let mut tap = None;
    egui::Area::new(egui::Id::new("brep-mobile-offer-strip"))
        .order(egui::Order::Foreground)
        .fixed_pos(egui::pos2(left, top))
        .movable(false)
        .show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = STRIP_GAP;
                for item in shown.iter().take(slots) {
                    let response = strip_tile(ui, egui::vec2(tile_w, STRIP_TILE.y), item.strip_label.as_deref().unwrap_or(&item.label), item.enabled)
                        .on_hover_text(&item.tooltip);
                    drawn.hits.insert(format!("strip:{}", item.key), response.rect);
                    drawn.keys.push(item.key.clone());
                    drawn.labels.push(item.strip_label.clone().unwrap_or_else(|| item.label.clone()));
                    if response.clicked() {
                        if item.enabled {
                            tap = Some(StripTap::Item(item.key.clone()));
                        } else {
                            // A disabled offer says why on a tap (a finger has no hover).
                            reason = Some((item.tooltip.clone(), now));
                        }
                    }
                }
                let more = strip_tile(ui, egui::vec2(tile_w, STRIP_TILE.y), "\u{22EF} More", true)
                    .on_hover_text("Every action for the selection, with search");
                drawn.hits.insert("strip:more".into(), more.rect);
                if more.clicked() {
                    tap = Some(StripTap::More);
                }
            });
        });
    if let Some((text, at)) = &reason {
        let bubble = egui::Area::new(egui::Id::new("brep-mobile-offer-strip-reason"))
            .order(egui::Order::Foreground)
            .fixed_pos(egui::pos2(left, top - STRIP_GAP))
            .pivot(egui::Align2::LEFT_BOTTOM)
            .movable(false)
            .interactable(false)
            .show(ctx, |ui| {
                egui::Frame::popup(ui.style()).show(ui, |ui| {
                    ui.set_max_width(width - 16.0);
                    ui.add(egui::Label::new(text.as_str()).wrap());
                });
            });
        drawn.hits.insert("strip:reason".into(), bubble.response.rect);
        drawn.reason = Some(text.clone());
        ctx.request_repaint_after(std::time::Duration::from_secs_f64((REASON_SECONDS - (now - at)).max(0.05)));
    }
    ctx.data_mut(|d| {
        match reason {
            Some(reason) => { d.insert_temp(egui::Id::new(STRIP_REASON), reason); }
            None => d.remove::<(String, f64)>(egui::Id::new(STRIP_REASON)),
        }
        d.insert_temp(egui::Id::new(STRIP_DRAWN), drawn);
    });
    tap
}

/// One strip tile: the caption's icon above its text (cut to the tile). A
/// disabled tile still takes the tap, so it can say why it is disabled.
pub(crate) fn strip_tile(ui: &mut egui::Ui, size: egui::Vec2, label: &str, enabled: bool) -> egui::Response {
    let theme = Theme::of(ui);
    let c = &theme.colors;
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::click());
    let (icon, caption) = crate::icon_text::split_caption(label);
    response.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Button, enabled, caption));
    if ui.is_rect_visible(rect) {
        let fill = if enabled && response.is_pointer_button_down_on() { crate::theme::over(c.bg_raised, c.pressed) } else { c.bg_raised };
        ui.painter().rect(rect, crate::theme::radius::BUTTON, fill, egui::Stroke::new(1.0, c.border_subtle), egui::StrokeKind::Inside);
        let ink = if enabled { c.text_primary } else { c.text_disabled };
        let icon_h = 18.0;
        if let Some(icon) = icon {
            egui_extras::install_image_loaders(ui.ctx());
            let mut image = crate::icon_text::image(icon, icon_h);
            if icon.mono { image = image.tint(ink); }
            if !enabled && !icon.mono { image = image.tint(egui::Color32::from_white_alpha(110)); }
            let at = egui::Rect::from_center_size(egui::pos2(rect.center().x, rect.top() + 6.0 + icon_h / 2.0), egui::vec2(icon_h * icon.aspect, icon_h));
            image.paint_at(ui, at);
        }
        let font = egui::FontId::proportional(11.0);
        // Two lines at most, wrapped at words: "Make Workplane" reads whole.
        // A caption that is still too long ends in an ellipsis on line two.
        let mut job = egui::text::LayoutJob::simple(caption.trim().to_owned(), font, ink, rect.width() - 4.0);
        job.wrap.max_rows = 2;
        job.wrap.break_anywhere = true;
        job.halign = egui::Align::Center;
        let galley = ui.fonts_mut(|f| f.layout_job(job));
        let text_top = if icon.is_some() { rect.top() + 6.0 + icon_h + 3.0 } else { rect.center().y - galley.size().y / 2.0 };
        let y = text_top;
        // A centred job lays out around x = 0.
        ui.painter().galley(egui::pos2(rect.center().x, y), galley, ink);
    }
    response
}

/// The selection-actions list ("More" on the strip, the Actions entry): open
/// or not, and its rows (`item:<key>`, `input`, `reason`).
pub(crate) fn mobile_actions_state(ctx: &egui::Context) -> (bool, HashMap<String, egui::Rect>) {
    let palette = ctx.data(|d| d.get_temp::<crate::palette::Palette>(egui::Id::new(MOBILE_PALETTE))).unwrap_or_default();
    (palette.is_open(), palette.hits().clone())
}

/// Draw at app level, like the feature palette. Keeping the modal outside the
/// entry Area lets its display popup sit above the modal in egui's layer order.
pub(crate) fn show_mobile_actions(ctx: &egui::Context) {
    let mut palette = ctx.data(|d| d.get_temp::<crate::palette::Palette>(egui::Id::new(MOBILE_PALETTE))).unwrap_or_default();
    let chosen = palette.show_with_id(ctx, egui::Id::new("brep-mobile-actions-modal"));
    ctx.data_mut(|d| {
        d.insert_temp(egui::Id::new(MOBILE_PALETTE), palette);
        if let Some(chosen) = chosen { d.insert_temp(egui::Id::new(MOBILE_CHOICE), chosen); }
    });
}

#[cfg(all(feature = "automation", target_arch = "wasm32"))]
pub(crate) fn mobile_actions_json(ctx: &egui::Context, entry: egui::Rect) -> String {
    let palette = ctx.data(|d| d.get_temp::<crate::palette::Palette>(egui::Id::new(MOBILE_PALETTE))).unwrap_or_default();
    serde_json::json!({"open": [entry.left(), entry.top(), entry.width(), entry.height()], "visible": palette.is_open(),
        "rects": serde_json::from_str::<serde_json::Value>(&crate::automation::hit_rects::hits_json(palette.hits().iter())).unwrap_or_default()}).to_string()
}

