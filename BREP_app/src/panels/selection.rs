//! Selection panel — the **selection filter** (which entity kinds a viewport
//! click may pick), rendered as a row or compact popup in the shell's bottom
//! STATUS BAR (not a side-panel section). Follows the panel pattern: a small
//! state struct + a `show_status_bar(&mut self, ui, state)` the bottom bar calls
//! once per frame in modeling mode; `EngineState` stays the single brain (it owns
//! the filter + the selection), borrowed in.
//!
//! * **Filter** — a leading "All" tristate CHECKBOX followed by a real CHECKBOX
//!   per kind (COMPONENT / SOLID / FACE / EDGE / VERTEX / PLANE; COMPONENT =
//!   promote a pick on assembly-component geometry to the whole component;
//!   PLANE = the construction datum/plane cards, pickable like any face). The
//!   engine honors the filter in
//!   `select_top_at` (via the planes-aware `pick_top_at` with the enabled
//!   kinds), so a plain click grabs only an
//!   allowed kind — a FACE-only filter selects a face, a SOLID-only filter the
//!   owning solid, a PLANE-only filter the construction plane under the cursor. Defaults to ALL kinds enabled (everything under the cursor is
//!   pickable, highest-priority kind wins). Reference-selection mode temporarily
//!   constrains it to the active field's allowed kinds — while that picker is
//!   active the row is LOCKED (greyed + non-interactive) so a click can't
//!   overwrite the constraint. The model state is the engine's `selection_filter`;
//!   this panel just reads/writes it.
//!
//! The quick actions on the current selection (Clear / Hide / Edit-owning-feature
//! + the feature-from-selection actions) live in the dedicated
//! [`crate::panels::context_bar`] (the engine-native successor to the old app's
//! floating selection action bar).
//!
//! The panel owns only the per-frame `hits` map (widget screen rects) the headed
//! verifier reads to drive real clicks, exactly like the toolbar/history panels.

use crate::automation::hit_keys::HitKeyDoc;
use brep_render::engine_state::{EngineState, SelectionFilter};
use brep_render::engine_state::rename_ops::RenameKind;
use crate::icon_text::IconTextUi as _;
use eframe::egui;
use std::collections::HashMap;

/// The pickable kinds, in the order the filter row draws them: the geometry
/// kinds coarsest-first, then the CONSTRUCTION kind last. SKETCH sits beside
/// SOLID because a committed sketch is drawn as a sheet solid and picks as one;
/// the two lanes split that single pick kind so a sketch can be made pickable
/// (or not) independently of real bodies. It governs WHOLE sketches — a sketch's
/// face and its drawn segments stay under Face and Edge.
/// `(key, label)`: the `key` is the engine kind name + the `hits` map key
/// suffix; the `label` is the checkbox caption. COMPONENT is the promotion
/// kind: on, a pick landing on assembly-component geometry selects the WHOLE
/// component; off, the click reaches the sub-entity kinds. PLANE is the
/// construction kind: the drawn datum/plane cards, pickable like any face (they
/// rank right after faces in the pick list, so a plane under geometry is
/// reachable through the pick-list popup).
const KINDS: [(&str, &str); 7] = [
    ("COMPONENT", "Component"),
    ("SOLID", "Solid"),
    ("SKETCH", "Sketch"),
    ("FACE", "Face"),
    ("EDGE", "Edge"),
    ("VERTEX", "Vertex"),
    ("PLANE", "Plane"),
];

/// The selection panel's own state: the per-frame map of egui widget screen
/// rects, published to JS for the headed verifier to drive real clicks. Rebuilt
/// each frame (there is no DOM — egui is drawn on the canvas).
#[derive(Default)]
pub struct SelectionPanel {
    hits: HashMap<String, egui::Rect>,
    inspection: super::selection_inspection::Cache,
    /// The compact filter button's caption as last drawn, `None` while the
    /// full row is drawn instead (published as `__brepFilterButton`).
    button: Option<String>,
    /// The in-place rename of the one selected entity, while it is open.
    rename: Option<RenameEdit>,
    /// The last rename's outcome (`{ok, old, new, error}`), for the status
    /// line and the `__brepRename` blob.
    rename_note: Option<serde_json::Value>,
}

/// An open in-place rename: what it renames and the text typed so far.
struct RenameEdit {
    kind: RenameKind,
    id: String,
    text: String,
    error: Option<String>,
    focus: bool,
}

impl SelectionPanel {
    pub fn new() -> Self {
        Self::default()
    }

    /// Draw the selection filter as a row or compact popup in the shell's
    /// bottom STATUS BAR: a leading "All" tristate checkbox + one CHECKBOX per
    /// pickable kind (all reflecting the LIVE engine `selection_filter`). Rebuilds
    /// `hits` as it draws. Called by the bottom bar in modeling mode.
    pub fn show_status_bar(&mut self, ui: &mut egui::Ui, state: &mut EngineState, document: u64) {
        let inspection = self.inspection.read(state, document);
        let mut rename_hits = Vec::new();
        // `Align::Min` for the same reason as the bar's own row: centring
        // against the unbounded height below would double the bar.
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Min), |ui| {
            // Measurements hold the right end, leaving the filter button room
            // on a narrow bar; a clipped reading shows in full on hover.
            if let Some(text) = inspection["text"].as_str().filter(|s| !s.is_empty()) {
                let width = (ui.available_width() - 100.0).max(0.0);
                ui.scope(|ui| {
                    ui.set_max_width(width);
                    ui.add(egui::Label::new(text).truncate());
                });
            }
            self.show_rename(ui, state, &mut rename_hits);
            // The filter becomes a popup when the measurements leave too
            // little room for all its checkboxes.
            ui.with_layout(egui::Layout::top_down(egui::Align::Min), |ui| {
                ui.horizontal_wrapped(|ui| self.show_filter_bar(ui, state));
            });
        });
        self.hits.extend(rename_hits);
    }

    /// The one selected feature, solid, sketch or datum's name, renamed in
    /// place: the name button (or F2, or Return on macOS with a feature
    /// selected in the tree) opens a field, Enter renames through the engine
    /// (one undo step, every reference followed), Esc or leaving the field
    /// cancels. A refusal keeps the field open with the reason.
    fn show_rename(&mut self, ui: &mut egui::Ui, state: &mut EngineState, hits: &mut Vec<(String, egui::Rect)>) {
        let candidate = if state.any_sketch_mode() || state.ref_select_active() { None } else { state.rename_candidate() };
        let Some((kind, id)) = candidate else {
            self.rename = None;
            return;
        };
        if self.rename.as_ref().is_some_and(|edit| edit.id != id || edit.kind != kind) {
            self.rename = None;
        }
        if self.rename.is_none() && rename_key_pressed(ui.ctx(), state.selected_feature().is_some()) {
            self.start_rename(kind, &id);
        }
        let Some(edit) = self.rename.as_mut() else {
            let button = crate::ui_kit::chrome_parts::bar_button(ui, "\u{270E}", &id)
                .on_hover_text(format!("Rename this {} (F2)", kind.as_str()));
            hits.push(("selection:rename".into(), button.rect));
            if button.clicked() {
                self.start_rename(kind, &id);
            }
            return;
        };
        if let Some(error) = &edit.error {
            ui.colored_label(ui.visuals().error_fg_color, error).on_hover_text(error);
        }
        let field = ui.add(egui::TextEdit::singleline(&mut edit.text).desired_width(140.0).id_salt("selection:rename:field"));
        hits.push(("selection:rename:field".into(), field.rect));
        if edit.focus {
            field.request_focus();
            edit.focus = false;
        }
        let (enter, escape) = ui.input(|i| (i.key_pressed(egui::Key::Enter), i.key_pressed(egui::Key::Escape)));
        if field.lost_focus() && enter {
            let new = edit.text.trim().to_string();
            if new == id {
                self.rename = None;
                return;
            }
            match state.rename_entity(kind, &id, &new) {
                Ok((rename, _)) => {
                    self.rename_note = Some(serde_json::json!({"ok": true, "old": rename["old"], "new": rename["new"], "error": null}));
                    self.rename = None;
                }
                Err(error) => {
                    self.rename_note = Some(serde_json::json!({"ok": false, "old": id, "new": new, "error": error}));
                    edit.error = Some(error);
                    edit.focus = true;
                }
            }
        } else if escape || field.lost_focus() {
            self.rename = None;
        }
    }

    fn start_rename(&mut self, kind: RenameKind, id: &str) {
        self.rename = Some(RenameEdit { kind, id: id.to_string(), text: id.to_string(), error: None, focus: true });
    }

    /// The `__brepRename` blob: the rename target the selection offers, whether
    /// the field is open (its text and refusal), and the last outcome.
    pub fn rename_json(&self, state: &EngineState) -> String {
        let candidate = if state.any_sketch_mode() || state.ref_select_active() { None } else { state.rename_candidate() };
        serde_json::json!({
            "target": candidate.map(|(kind, id)| serde_json::json!({"kind": kind.as_str(), "id": id})),
            "open": self.rename.is_some(),
            "text": self.rename.as_ref().map(|e| e.text.clone()),
            "error": self.rename.as_ref().and_then(|e| e.error.clone()),
            "last": self.rename_note,
        })
        .to_string()
    }

    pub fn show_filter_bar(&mut self, ui: &mut egui::Ui, state: &mut EngineState) {
        self.hits.clear();
        self.button = None;
        // A loading label can leave only a sliver of the status bar. Never
        // wrap the filter into that sliver: a popup does not consume viewport
        // height and remains usable with touch-sized controls. The whole
        // filter is then ONE button whose caption says what is pickable.
        if crate::viewport::touch::enabled(ui.ctx()) || ui.available_width() < crate::viewport::touch::NARROW_WIDTH {
            let caption = button_caption(&state.selection_filter(), state.ref_select_active());
            self.button = Some(caption.clone());
            let menu = egui::containers::menu::MenuButton::new(caption)
                .config(egui::containers::menu::MenuConfig::new()
                    .close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside))
                .ui(ui, |ui| {
                    ui.set_width(240.0_f32.min(ui.ctx().content_rect().width() - 24.0));
                    egui::ScrollArea::vertical()
                        .max_height((ui.ctx().content_rect().height() - 100.0).max(88.0))
                        .show(ui, |ui| self.show_filters(ui, state));
                });
            self.hits.insert("filters:toggle".into(), menu.0.rect);
        } else {
            ui.horizontal_wrapped(|ui| self.show_filters(ui, state));
        }
    }

    pub fn inspection_json(&mut self, state: &mut EngineState, document: u64) -> String {
        self.inspection.read(state, document).to_string()
    }

    fn show_filters(&mut self, ui: &mut egui::Ui, state: &mut EngineState) {
        // While the reference-selection picker is active the engine
        // temporarily CONSTRAINS the filter to the active field's allowed
        // kinds (see `begin_ref_select`). Letting a bottom-bar click edit it
        // then would clobber that constraint, so LOCK the row: it still shows
        // the constrained kinds (greyed) but is non-interactive until the
        // picker finishes/cancels and the filter is restored.
        let held = state.filter_override();
        let locked = state.ref_select_active() || held.is_some();
        if let (Some(kind), false) = (held, state.ref_select_active()) {
            // A HELD LETTER overrides this row for as long as it is held
            // (the viewport's held-letter override): say so, the row greyed
            // underneath, until the key is released.
            let resp = ui.label(
                egui::RichText::new(format!("\u{2328} Key held: only {} pickable", held_kind_label(kind)))
                    .strong()
                    .color(ui.visuals().warn_fg_color),
            );
            self.hits.insert("filter:override".into(), resp.rect);
            resp.on_hover_text("Release the key and this filter is back.");
        } else if locked {
            ui.icon_label(egui::RichText::new("\u{1f512} Reference selection — filter locked").weak())
                .on_hover_text(
                    "The pick filter is set by the field being referenced. \
                     Finish the pick (Done on its field, or Escape) to change it.",
                );
        } else {
            ui.label("Pickable:");
        }

        // `add_enabled_ui(false, …)` greys the widgets AND makes them
        // non-interactive, so no `.changed()`/`.clicked()` fires while locked
        // — the constrained filter cannot be overwritten. Rects are still laid
        // out and published so the verifier and layout stay consistent.
        ui.add_enabled_ui(!locked, |ui| {
            let mut filter = state.bottom_selection_filter();
            let before = filter;

            // Leading "All" TRISTATE CHECKBOX (mirrors the Scene tree's group
            // checkbox idiom): checked when EVERY kind is on, the indeterminate
            // dash when some-but-not-all are on, unchecked when none are.
            // Toggling it applies the toggle-all semantic — all-on → clear all;
            // partial or none → set all on — which is exactly the checkbox's
            // post-click value. Published under `filter:ALL` for the verifier.
            let all_on = KINDS.iter().all(|(k, _)| filter.get(k));
            let any_on = KINDS.iter().any(|(k, _)| filter.get(k));
            let mut all_checked = all_on;
            let resp = ui.add(
                egui::Checkbox::new(&mut all_checked, "All").indeterminate(any_on && !all_on),
            );
            self.hits.insert("filter:ALL".into(), resp.rect);
            if resp.changed() {
                let target = toggle_all_target(&filter);
                for (kind, _) in KINDS {
                    filter.set(kind, target);
                }
            }

            // One CHECKBOX per kind, reflecting the live filter. A `.changed()`
            // checkbox updates the working copy; it is written back once below.
            for (kind, label) in KINDS {
                let mut on = filter.get(kind);
                let resp = ui.checkbox(&mut on, label);
                self.hits.insert(format!("filter:{kind}"), resp.rect);
                if resp.changed() {
                    filter.set(kind, on);
                }
            }

            if filter != before {
                state.set_selection_filter(filter);
            }
        });

        // GROUP BY FEATURE, the sticky form of hold G (owner 2026-12-07): a
        // solid pick takes every solid of the feature that owns it, and a
        // multiple-solid reference field takes it as one live feature
        // reference. Not a kind: it stays usable while a field locks the kinds.
        ui.separator();
        let mut group = state.group_by_feature();
        let resp = ui
            .checkbox(&mut group, "Group by feature")
            .on_hover_text(
                "A solid pick takes every solid of the feature that made it (a pattern: \
                 its seed and every copy), and a solids field takes it as one live entry \
                 that follows the feature's count. Hold G for one pick.",
            );
        self.hits.insert("filter:GROUP".into(), resp.rect);
        if resp.changed() {
            state.set_group_by_feature(group);
        }
    }

    /// Drop the published widget rects. The bottom bar calls this in sketch mode
    /// (when the filter row is NOT drawn) so the verifier never sees stale
    /// last-modeling-frame rects for widgets that are no longer on screen.
    pub fn clear_hits(&mut self) {
        self.hits.clear();
        self.button = None;
    }

    /// The `__brepFilterButton` verifier global: `{shown, label}` — whether
    /// the filter is collapsed to its one button, and the button's caption.
    pub fn button_json(&self) -> String {
        serde_json::json!({ "shown": self.button.is_some(), "label": self.button }).to_string()
    }

    /// The published widget hit-rects (egui points) for the headed verifier —
    /// `filter:COMPONENT|SOLID|FACE|EDGE|VERTEX|PLANE` (the per-kind checkboxes)
    /// + `filter:ALL` (the leading "All" tristate checkbox).
    pub fn hits_json(&self) -> String {
        crate::automation::hit_rects::hits_json(&self.hits)
    }
}

/// The compact filter button's caption: what a click may pick, so the state
/// shows without opening the popup. "All" and "None" for the two ends, the
/// kind names for one or two, a count beyond that; a reference pick's
/// constraint is marked locked (the popup cannot change it).
/// F2 starts a rename; on macOS so does Return while a feature is selected in
/// the tree, as Finder does. Never while a text field has the keyboard.
fn rename_key_pressed(ctx: &egui::Context, tree_feature: bool) -> bool {
    if ctx.egui_wants_keyboard_input() {
        return false;
    }
    let mac = ctx.os() == egui::os::OperatingSystem::Mac;
    ctx.input(|i| {
        let plain = !i.modifiers.any();
        plain && (i.key_pressed(egui::Key::F2) || (mac && tree_feature && i.key_pressed(egui::Key::Enter)))
    })
}

fn button_caption(filter: &SelectionFilter, locked: bool) -> String {
    let on: Vec<&str> = KINDS.iter().filter(|(k, _)| filter.get(k)).map(|(_, label)| *label).collect();
    let what = match on.len() {
        0 => "None".to_string(),
        n if n == KINDS.len() => "All".to_string(),
        1 | 2 => on.join(", "),
        n => format!("{n} of {}", KINDS.len()),
    };
    if locked { format!("Filter (locked): {what}") } else { format!("Filter: {what}") }
}

/// The "toggle all" target value: if EVERY pickable kind is currently on, the
/// "All" checkbox turns them all OFF; otherwise (some-but-not-all on, or none on)
/// it turns them all ON. Returns the value to write to every kind.
fn toggle_all_target(filter: &SelectionFilter) -> bool {
    !KINDS.iter().all(|(k, _)| filter.get(k))
}


/// The hit keys this panel publishes (see `automation::hit_keys`).
pub static HIT_KEYS: &[HitKeyDoc] = &[
    HitKeyDoc { panel: "selection", prefix: "selection:rename", meaning: "rename the one selected feature, solid, sketch or datum in place (F2; Return on macOS with a feature selected in the tree): selection:rename opens the field, selection:rename:field is the field (Enter renames everywhere, one undo step; Esc cancels)", command: Some("entity_rename") },
    HitKeyDoc { panel: "selection", prefix: "filters:toggle", meaning: "show or hide pickable filters when the status bar is compact", command: None },
    HitKeyDoc { panel: "selection", prefix: "filter:", meaning: "toggle which entity kinds a click may pick (filter:ALL, filter:kind); filter:override is the note shown while a held letter (S/F/E/V/C/P, D for faces in PCB) overrides the row", command: None },
];

/// How the held-letter override's kind reads in the filter row.
fn held_kind_label(kind: &str) -> &'static str {
    match kind {
        "SOLID" => "solids",
        "FACE" => "faces",
        "EDGE" => "edges",
        "VERTEX" => "vertices",
        "COMPONENT" => "components",
        "PLANE" => "planes",
        _ => "?",
    }
}
