//! mobile_bar — the phone's bottom controls over the 3D view (mobile editing,
//! owner go 2026-12-06). Touch layout only (`crate::viewport::touch::compact`);
//! the desktop never draws any of it.
//!
//! * Selection controls (item A4), the first row of the view's top-right
//!   overlay column: a toggle that SHOWS and switches what a tap
//!   on the model does — "Tap adds" (the existing `Click toggles` multi-select
//!   setting, the default) or "Tap replaces" (`Ctrl+Click`, where a plain tap
//!   replaces the selection) — and "Clear", which empties the selection. The
//!   toggle is the persisted Settings value itself, not a second mode: the
//!   Settings dropdown and this control always agree.
//!
//! * The offer strip (item A2) is drawn by `panels::action_rail`, which holds
//!   the offers; this bar publishes it beside the controls and sits above it.
//!
//! Everything here only draws and calls the engine's existing selection and
//! settings entry points; the engine decides what a tap selects.

use brep_render::engine_state::EngineState;
use brep_render::style::MultiSelectMode;
use std::collections::HashMap;

/// The toggle's caption for a mode: what a tap on the model does, in plain words.
pub(crate) fn tap_caption(mode: MultiSelectMode) -> &'static str {
    match mode {
        MultiSelectMode::ClickToggles => "Tap adds",
        MultiSelectMode::CtrlClick => "Tap replaces",
    }
}

/// The other mode: what one press of the toggle switches to.
pub(crate) fn flipped(mode: MultiSelectMode) -> MultiSelectMode {
    match mode {
        MultiSelectMode::ClickToggles => MultiSelectMode::CtrlClick,
        MultiSelectMode::CtrlClick => MultiSelectMode::ClickToggles,
    }
}

const CONTROL_H: f32 = crate::viewport::touch::TARGET;
const TOGGLE_W: f32 = 124.0;
const CLEAR_W: f32 = 84.0;
const GAP: f32 = 6.0;

#[derive(Default)]
pub struct MobileBar {
    /// This frame's control rects (`select:toggle`, `select:clear`), published
    /// as `__brepMobileBar` for scripts that drive them with a finger.
    hits: HashMap<String, egui::Rect>,
    /// Whether the controls drew this frame.
    shown: bool,
    /// The offer strip as it drew this frame (`panels::action_rail`, item A2).
    strip: Option<crate::panels::action_rail::StripDrawn>,
    /// The selection-actions list behind More: open, and its rows.
    more: (bool, HashMap<String, egui::Rect>),
}

impl MobileBar {
    pub fn new() -> Self {
        Self::default()
    }

    /// A frame the controls are not drawn (desktop, sketch, a drawer open, a
    /// focused reference pick): nothing stays published.
    pub fn clear(&mut self) {
        self.hits.clear();
        self.shown = false;
        self.strip = None;
        self.more = Default::default();
    }

    /// Draw the selection controls into `ui`: the first row of the shell's
    /// top-right overlay column, which stacks them above whatever else it
    /// holds (the Actions entry with a form open, a mode card), never over it.
    /// The ViewCube owns the bottom-right and the offer strip the bar under the
    /// view. Switching the toggle writes the multi-select setting and persists
    /// it as the Settings window does.
    pub fn selection_controls(&mut self, ui: &mut egui::Ui, state: &mut EngineState, store: &dyn crate::store::ModelStore) {
        self.hits.clear();
        self.shown = true;
        let mode = state.settings.multi_select;
        let has_selection = state.has_selection() || state.selected_constraint().is_some();
        let mut toggled = false;
        let mut cleared = false;
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = GAP;
            let adds = mode == MultiSelectMode::ClickToggles;
            let toggle = crate::ui_kit::chrome_parts::fill_button(
                ui,
                egui::vec2(TOGGLE_W, CONTROL_H),
                &format!("{} {}", if adds { "\u{2795}" } else { "\u{21C4}" }, tap_caption(mode)),
                adds,
            )
            .on_hover_text(if adds {
                "A tap on the model adds to the selection (tap again to remove). Press for: a tap replaces it."
            } else {
                "A tap on the model replaces the selection. Press for: a tap adds to it."
            });
            self.hits.insert("select:toggle".into(), toggle.rect);
            toggled = toggle.clicked();
            let clear = ui
                .add_enabled_ui(has_selection, |ui| {
                    crate::ui_kit::chrome_parts::fill_button(ui, egui::vec2(CLEAR_W, CONTROL_H), "\u{2716} Clear", false)
                })
                .inner
                .on_hover_text("Clear the selection");
            self.hits.insert("select:clear".into(), clear.rect);
            cleared = clear.clicked();
        });
        ui.add_space(GAP);
        if toggled {
            let next = flipped(mode);
            let _ = state.apply_settings_json(&serde_json::json!({ "multiSelect": next.label() }).to_string());
            let _ = store.write(crate::store::SETTINGS_KEY, &state.settings_json());
        }
        if cleared {
            state.clear_selection();
        }
    }

    /// The overlay's Actions entry drew at `rect` this frame (touch layout with
    /// no strip, e.g. a form open), published as `actions` beside the controls.
    pub fn note_actions_entry(&mut self, rect: egui::Rect) {
        self.hits.insert("actions".into(), rect);
    }

    /// After the overlay drew: what the offer strip and its More list did this
    /// frame, for the published blob.
    pub(crate) fn record_strip(&mut self, ctx: &egui::Context, strip: Option<crate::panels::action_rail::StripDrawn>) {
        self.strip = strip;
        self.more = crate::panels::action_rail::mobile_actions_state(ctx);
    }

    /// The `__brepMobileBar` blob: whether the controls drew, the tap mode,
    /// the control rects and the offer strip (`strip`: null when it did not
    /// draw, else `{keys, labels, reason, rects}` with `strip:<key>`, `strip:more`).
    pub fn state_json(&self, state: &EngineState) -> String {
        let rects = |hits: &HashMap<String, egui::Rect>| -> serde_json::Value {
            serde_json::from_str(&crate::automation::hit_rects::hits_json(hits.iter())).unwrap_or_default()
        };
        let strip = self.strip.as_ref().map(|strip| serde_json::json!({
            "keys": strip.keys,
            "labels": strip.labels,
            "reason": strip.reason,
            "rects": rects(&strip.hits),
        }));
        serde_json::json!({
            "shown": self.shown,
            "tapAdds": state.settings.multi_select == MultiSelectMode::ClickToggles,
            "caption": tap_caption(state.settings.multi_select),
            "rects": rects(&self.hits),
            "strip": strip,
            "more": { "open": self.more.0, "rects": rects(&self.more.1) },
        })
        .to_string()
    }
}

/// What a tap on the bottom bar's start-work tiles asks the shell to do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BarAction {
    /// Open the Add feature palette (the History tree's own).
    AddFeature,
    /// Add a sketch, as Tools > Sketch does.
    NewSketch,
}

/// With nothing selected the bottom bar is where a thumb starts work
/// (integrator 2026-12-06: it never sits empty): Add feature and, in a part,
/// New sketch (`sketch`), then a line saying a tap on the model selects. `editable` false (a read-only
/// document) draws them disabled; a tap then says why.
impl MobileBar {
    pub fn bar_actions(&mut self, ctx: &egui::Context, bar: egui::Rect, state: &mut EngineState, editable: bool, sketch: bool) -> Option<BarAction> {
        if state.has_selection() || state.selected_constraint().is_some() {
            return None;
        }
        let tile = egui::vec2(96.0, crate::panels::action_rail::STRIP_TILE.y);
        let sketch_glyph = brep_render::features::feature_icon("S").map(|g| format!("{g} ")).unwrap_or_default();
        let mut chosen = None;
        let mut refused = false;
        egui::Area::new(egui::Id::new("brep-mobile-bar-start"))
            .order(egui::Order::Foreground)
            .fixed_pos(egui::pos2(bar.left() + 8.0, bar.center().y - tile.y / 2.0))
            .movable(false)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = GAP;
                    let add = crate::panels::action_rail::strip_tile(ui, tile, "\u{2795} Add feature", editable)
                        .on_hover_text("Add a feature: the searchable feature list");
                    self.hits.insert("bar:add-feature".into(), add.rect);
                    let mut tiles = vec![(add, BarAction::AddFeature)];
                    // A sketch belongs to a part; an assembly's bar has Add feature only.
                    if sketch {
                        let new_sketch = crate::panels::action_rail::strip_tile(ui, tile, &format!("{sketch_glyph}New sketch"), editable)
                            .on_hover_text("Add a sketch, as Tools > Sketch does");
                        self.hits.insert("bar:new-sketch".into(), new_sketch.rect);
                        tiles.push((new_sketch, BarAction::NewSketch));
                    }
                    for (response, action) in tiles {
                        if response.clicked() {
                            if editable { chosen = Some(action); } else { refused = true; }
                        }
                    }
                    let ink = ui.visuals().weak_text_color();
                    ui.add_space(GAP);
                    ui.add(egui::Label::new(egui::RichText::new("or tap the model to select").color(ink).size(13.0)).wrap());
                });
            });
        if refused {
            state.push_notice("The document is read-only: nothing can be added".to_string());
        }
        chosen
    }
}

