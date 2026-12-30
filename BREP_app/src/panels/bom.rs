//! The assembly BOM panel — the parts list on the shared
//! [`crate::column_tree`] widget.
//!
//! This module is the BOM-shaped half: it turns the engine's component
//! projection into the widget's generic rows, and turns the widget's generic
//! edits back into the two attribute stores. The widget itself knows none of
//! this, which is what lets a second consumer (the wire-harness connection
//! list) reuse it untouched.
//!
//! # Packed and unpacked
//!
//! Two views of the same occurrences.
//!
//! * **Unpacked** — one row per placement. `Quantity` reads 1.
//! * **Packed** — one row per DISTINCT part **whose occurrence data matches**.
//!   Two occurrences roll up only when they agree on EVERY occurrence field;
//!   one differing Reference Designator and they stay two rows. `Quantity` is
//!   the size of the group, read-only in both views because it is derived and
//!   so can never disagree with the model.
//!
//! Editing a packed row applies to every occurrence it rolls up, and that
//! fan-out is ONE undo step, not N — `EngineState::set_occurrence_attribute`
//! takes the whole group and checkpoints once. A part-level edit is inherently
//! the same shape (the value lives on the part, so every occurrence of it sees
//! the change) and is one undo step for the same reason.
//!
//! # Nested sub-assembly rows are READ-ONLY
//!
//! A rigid sub-assembly's internal components appear as child rows, so the BOM
//! reads as the tree it is — but their part and occurrence data lives in the
//! SUB-ASSEMBLY's own document, not this one. That is the rigid-nesting model
//! (the same reason `EngineState::export_bom_csv` reports a sub-assembly as one
//! row at this level), not a limit of the widget: editing them means opening
//! that document. They are drawn weak and take no edit.
//!
//! # The row ACTION MENU
//!
//! The rightmost column's `⋯` opens a menu — and so does a right-click
//! anywhere on the row; both are the widget's ONE menu, declared here as
//! [`RowAction`]s. Its entries are the SHARED component actions
//! ([`crate::panels::component_actions`], the same dispatcher the assembly
//! structure tree's row buttons route through) plus this panel's own
//! "Edit feature" — the `✎` button the menu replaced.
//!
//! A click selects components. A double click activates the selected occurrence
//! as the Work part; Edit feature remains available in the row menu.
//!
//! Availability is decided PER ROW here, because only this panel knows what
//! refuses what: a fixed component will not Move, an embedded-only part has no
//! source document to Open, and a PACKED row standing for several placements
//! refuses the per-instance actions rather than guessing which placement was
//! meant (and Delete across a group would be N undo steps, not the one this
//! panel promises). Refused entries are greyed with the reason, never hidden.
//!
//! # Wire lines
//!
//! Every harness wire is its OWN line (plan decision 6), after the component
//! rows: the connection ID in the Item column, the wire's stock part number in
//! `part.Part_Number`, Quantity 1, and in `occurrence.MF_QTY` its cut length —
//! the routed length of the current run plus the harness block's cut margin,
//! once per wire. Wire lines never go through the packed roll-up: packing keys
//! on the VISIBLE occurrence columns, so two wires of different length would
//! roll into one line the moment MF QTY is hidden, and the margin would be
//! counted once for two cuts. When the run on hand cannot speak for the model
//! (in flight, cancelled, rolled back, absent, or the wire is unrouted) the cell says so in
//! words and shows no number ([`brep_render::engine_state::WireLengthState`]).
//! A wire line is read-only here: its data lives in the Wire Harness panel,
//! and the margin is the header's **Cut margin** field.
//!
//! # The write lanes
//!
//! * occurrence field → `set_occurrence_attribute(ids, key, value)`.
//! * part field of a part with a document of its own → every copy of that
//!   part in the assembly, at any depth, takes the attribute
//!   (`nested::apply_definition`, one undo step). The part's FILE is written
//!   by the assembly's Save ([`crate::document::owned_save`]), not at edit
//!   time: an edit undone before Save leaves the file alone.
//! * part field of an embedded-only part → `set_part_attribute(part, key, value)`.

use crate::automation::hit_keys::HitKeyDoc;
use crate::column_tree::{self, CellEdit, ColumnLayout, ColumnTreeSpec, RowAction, RowNode};
use crate::panels::component_actions::{run_component_actions, ComponentAction, ComponentActionRequest};
use crate::panels::assembly_components::{self, ChainNode, ComponentRow};
use crate::panels::update_components::UpdateComponents;
use crate::panels::bom_columns::{
    self, ParsedColumns, Scope, FLAGS_KEY, ITEM_KEY, MASS_KEY, MF_QTY_KEY, PMI_KEY, QUANTITY_KEY,
    VISIBLE_KEY, VOLUME_KEY,
};
use crate::store::ModelStore;
use brep_render::engine_state::{EngineState, WireBomLine};
use eframe::egui;
use serde_json::Value;
use std::collections::{HashMap, HashSet};

pub(crate) mod nested;

/// The row menu's own entry: roll to the component's feature and open it in
/// the history tree. Not a [`ComponentAction`] — the shared set is the
/// COMPONENT vocabulary and the context bar draws a button per
/// member of it, so a document-navigation entry does not belong in there. The
/// assembly structure tree keeps this action locally for the same reason.

/// What a BOM frame hands back to the shell.
#[derive(Default)]
pub struct BomOutcome {
    /// Refresh saved source documents through the shared update transaction.
    pub update_components: bool,
    /// A feature id to roll to + expand in the history tree (the row menu's
    /// "Edit feature") — the structure panel's `focus` contract, verbatim, so
    /// the shell routes both the same way.
    pub focus: Option<String>,
    /// A document-level flow the SHELL owns (Edit Part → open the part's own
    /// document tab), handed
    /// back by the shared component-action dispatcher exactly as the selection
    /// context bar hands it back.
    pub component: Option<ComponentActionRequest>,
    /// A `part.` edit on the line that is the Work part being edited in
    /// place: it belongs to the part's own document (the shell writes it
    /// there, and the live update carries it into the assembly).
    pub work_part_attribute: Option<(String, Value)>,
    /// A spot review snapshot for the shell's Save-file chooser.
    pub save_file: Option<super::file::SaveRequest>,
}

/// One occurrence, flattened out of the engine's projection.
#[derive(Clone)]
struct Occurrence {
    /// The owning ACOMP feature id.
    id: String,
    part_name: String,
    /// This occurrence's own attribute record.
    attributes: Value,
    selected: bool,
    /// Grounded (the ⏚ badge, and what refuses Move).
    fixed: bool,
    /// The library entry no longer matches its store source (the ↻ badge).
    outdated: bool,
    /// Worst constraint status referencing this component, if any.
    status: Option<String>,
    freedom: Option<(usize, usize)>,
    /// Every member solid currently visible.
    visible: bool,
    /// Member scene names, for the visibility toggle.
    solids: Vec<String>,
    /// Read-only nested component rows, from the member name chains. FULL
    /// depth: a sub-assembly inside a sub-assembly renders as such.
    children: Vec<ChainNode>,
    /// What its eCAD part says about the bill of materials and fitting,
    /// read at BOM time ([`EngineState::occurrence_fitting`]).
    fitting: brep_ecad_core::Fitting,
}

/// The BOM panel's transient UI state. The data lives in the document; the
/// column arrangement lives in the settings text; this holds only what is true
/// for this session.
pub struct BomPanel {
    hits: HashMap<String, egui::Rect>,
    /// The widget's live column arrangement. Rebuilt from the settings text
    /// whenever that text changes, keeping session-only widths + sort.
    layout: ColumnLayout,
    /// The settings text `layout` was built from — the change detector.
    layout_source: String,
    /// The parsed configuration for `layout_source`.
    parsed: ParsedColumns,
    /// Packed (one row per distinct part + occurrence data) or unpacked (one
    /// row per placement).
    packed: bool,
    /// Rows explicitly collapsed, by row id (absent = open).
    collapsed: HashSet<String>,
    /// Nested lines explicitly opened, by row id (absent = folded): a
    /// sub-assembly inside a sub-assembly starts folded, and its box or
    /// Expand all opens it.
    opened: HashSet<String>,
    /// The Cut margin field's value while it is being dragged or typed. The
    /// margin is written once, when the edit ends — one undo step, not one
    /// per frame of a drag.
    margin_edit: Option<f64>,
    /// The PLM half: the server's BOM of the open revision, and part
    /// attribute edits waiting for the server (S6).
    plm: crate::panels::bom_plm::PlmBomView,
    configuration: crate::panels::bom_configuration::BomConfiguration,
    owner_key: Option<String>,
    plm_mode: bool,
    /// This frame's nested lines, by row id (what their clicks and edits
    /// resolve through).
    nested: HashMap<String, nested::NestedLine>,
    /// The occurrence path of the Work part being edited in place, if any.
    work_path: Option<String>,
    /// The nested lines as last built, and what they were built from.
    nested_cache: NestedCache,
    /// This frame's part records with their mass readings, by part name —
    /// computed once in `show` and read by every row, the total and the
    /// published listing (empty outside a `show`: `row_for` then computes).
    mass_records: HashMap<String, (Value, brep_render::engine_state::part_mass::MassReport)>,
}

/// The nested lines of the last build, by group, and what they read. On l500
/// (~550 nested lines) building them was ~4 ms of every frame the BOM showed,
/// expanded or folded, though between edits nothing they read moves: the
/// document (its revision), the groups and their chains, the columns, the
/// selection, the solids' visibility and which lines are open.
#[derive(Default)]
struct NestedCache {
    revision: Option<u64>,
    groups: Vec<(String, Vec<String>, String, Vec<ChainNode>)>,
    columns: Vec<bom_columns::BomColumn>,
    selected: HashSet<String>,
    solids: Vec<(String, bool)>,
    opened: HashSet<String>,
    /// Each group's nested rows, moved into the drawn rows for the frame and
    /// back out after it.
    children: Vec<Vec<RowNode>>,
    /// How many times the lines were built.
    builds: u64,
    /// The `__brepBomTree` text, and the build, top-level rows (without their
    /// children) and Work part it was written from: writing it was another
    /// ~4 ms of every frame on l500.
    tree: Option<(u64, Vec<RowNode>, Option<String>, String)>,
}

/// A row as the tree text reads it, less its children.
fn same_row(a: &RowNode, b: &RowNode) -> bool {
    a.id == b.id
        && a.cells == b.cells
        && a.editable == b.editable
        && a.selected == b.selected
        && a.actions == b.actions
        && a.locked == b.locked
}

impl NestedCache {
    fn holds(
        &self,
        revision: u64,
        groups: &[Group],
        columns: &[bom_columns::BomColumn],
        selected: &HashSet<String>,
        solids: &[(String, bool)],
        opened: &HashSet<String>,
    ) -> bool {
        self.revision == Some(revision)
            && self.groups.len() == groups.len()
            && self.groups.iter().zip(groups).all(|((key, ids, part, children), group)| {
                *key == group.key && *ids == group.ids && *part == group.part_name && *children == group.children
            })
            && self.columns == columns
            && self.selected == *selected
            && self.solids == solids
            && self.opened == *opened
    }
}

fn process_view(ui: &mut egui::Ui, state: &mut EngineState) {
    use brep_render::brep_kernel::feature_pipeline::weldment::View;
    if let Err(reason) = state.history.block_readable(brep_render::unreadable::WELDMENT) {
        ui.label(reason);
        return;
    }
    let current = state.weldment_state();
    let last = (0..state.history_len()).rfind(|&i|
        state.feature_type_at(i).is_some_and(|kind| brep_render::brep_kernel::is_weld_type(&kind)));
    let bore = (0..state.history_len()).find(|&i| state.feature_type_at(i).as_deref()==Some("WELDMENT.CUT"));
    if last.is_none() && bore.is_none() && current == Default::default() { return; }
    let mut next = current.clone();
    let label = |view| match view {
        View::Prepared => "Prepared", View::AsWelded => "As welded", View::AsMachined => "As machined",
    };
    ui.add_enabled_ui(state.history.locked().is_none(), |ui| {
        egui::ComboBox::from_label("Weldment view").selected_text(label(next.view)).show_ui(ui, |ui| {
            for view in [View::Prepared, View::AsWelded, View::AsMachined] {
                ui.selectable_value(&mut next.view, view, label(view));
            }
        });
        egui::ComboBox::from_label("First machining feature")
            .selected_text(next.machining_start.as_deref().unwrap_or(if bore.is_some() {"First bore"} else {"None"})).show_ui(ui, |ui| {
                ui.selectable_value(&mut next.machining_start, None, if bore.is_some() {"First bore"} else {"None"});
                for i in last.map_or(state.history_len(), |i| i + 1)..bore.unwrap_or(state.history_len()) {
                    if let Some(id) = state.feature_id_at(i) {
                        ui.selectable_value(&mut next.machining_start, Some(id.clone()), id);
                    }
                }
            });
        if next.view != View::AsMachined {
            ui.small("Switch to As machined to include the machining feature and all later steps.");
        }
    });
    if next != current {
        if let Err(reason) = state.set_weldment_state(next) { ui.label(reason); }
    }
}

impl Default for BomPanel {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Clone)]
struct WeldReview {
    leg:f64,
    second:f64,
    chosen:std::collections::BTreeSet<String>,
    view:String,
    face_preview: Option<FacePreview>,
    review_distance: f64,
}
impl Default for WeldReview {
    fn default() -> Self { Self { leg:2.,second:0.,chosen:Default::default(),view:String::new(), face_preview:None, review_distance:0. } }
}

#[derive(Clone)]
struct FacePreview {
    picks: brep_render::engine_state::WeldFacePicks,
    stamp: (u64, u64, u64),
    result: Result<brep_render::engine_state::WeldFaceReview, String>,
    accepted: std::collections::BTreeSet<usize>,
}

fn batch_panel(
    ui: &mut egui::Ui, state: &mut EngineState, document_id: u64, hits: &mut HashMap<String, egui::Rect>,
) {
    let selection=state.selection_value();
    let picks=|key:&str|selection[key].as_array().map_or(0,Vec::len);
    state.dialog_hover_end("weld-face-batch");
    let face_authoring = state.settings.workbench == crate::workbench::welding::WELDING.id;
    if !face_authoring && picks("edges") == 0 && picks("solids") < 2 && !has_welds(state) { return; }
    let header = ui.collapsing("Weld joints and callouts",|ui| {
        let id = ui.id().with(("weld-joints", document_id));
        let mut review=ui.ctx().data_mut(|m|m.get_temp::<WeldReview>(id)).unwrap_or_default();
        let names=|field:&str|selection[field].as_array().into_iter().flatten().filter_map(Value::as_str).map(str::to_owned).collect::<Vec<_>>();
        let edges=names("edges");
        let members=names("solids");
        let faces = names("faces");
        if face_authoring {
            weld_batch_legs(ui, &mut review);
            show_face_batch(ui, state, &mut review, faces, members.clone(), hits);
        } else {
            review.face_preview = None;
            ui.label("Pick seam edges or select two or more bodies. Bounds suggest edges. Fit checks run on Apply.");
        }
        if !edges.is_empty() || !face_authoring && members.len() > 1 {
            let legacy_members = if face_authoring { &[][..] } else { &members[..] };
            match state.joint_candidates(&edges, legacy_members) {
                Err(e)=>{ui.label(e);}
                Ok(rows)=>{
                    let mut accepted=Vec::new();
                    egui::ScrollArea::vertical().id_salt("weld-candidates").max_height(145.).show(ui,|ui| {
                        for row in rows["candidates"].as_array().into_iter().flatten() {
                            let edge=row["edge"].as_str().unwrap_or_default();
                            if let Some(owner)=row["coveredBy"].as_str() {
                                ui.label(format!("{edge}  ·  {owner}"));
                                continue;
                            }
                            let mut chosen=review.chosen.contains(edge);
                            let label=if row["ambiguous"]==true {format!("{edge}  ·  several supports")} else {edge.to_owned()};
                            if crate::ui_kit::checkbox(ui,&mut chosen,&label).on_hover_text(row["supports"].to_string()).changed() {
                                if chosen { review.chosen.insert(edge.into()); } else { review.chosen.remove(edge); }
                            }
                            if chosen { accepted.push(edge.to_owned()); }
                        }
                    });
                    if !face_authoring {
                        weld_batch_legs(ui, &mut review);
                    }
                    if !accepted.is_empty() && ui.button(format!("Apply {} fitted fillets",accepted.len())).clicked() {
                        match state.fit_selected_seams(&accepted,review.leg,Some(review.second)) {
                            Ok(_)=>review.chosen.clear(),
                            Err(e)=>state.push_notice(e),
                        }
                    }
                }
            }
        }
        let pmi=state.pmi_state();
        if !pmi.views.is_empty() {
            if pmi.find_view(&review.view).is_none() { review.view=pmi.views[0].id.clone(); }
            egui::ComboBox::from_label("PMI view").selected_text(&review.view).show_ui(ui,|ui| {
                for v in &pmi.views { ui.selectable_value(&mut review.view,v.id.clone(),format!("{}  ·  {}",v.id,v.name)); }
            });
            if let Ok(report)=state.callout_review(&review.view,&[]) {
                for (key,title) in [("missing","Missing"),("duplicate","Duplicate"),("stale","Unresolved"),("textOnly","Text only"),("disabled","Disabled")] {
                    let values=report[key].as_array().into_iter().flatten().filter_map(Value::as_str).collect::<Vec<_>>();
                    if !values.is_empty() { ui.label(format!("{title}  ·  {}",values.join(", "))); }
                }
                let add=report["missing"].as_array().into_iter().flatten().filter_map(Value::as_str).map(str::to_owned).collect::<Vec<_>>();
                if !add.is_empty() && ui.button("Add missing linked callouts").clicked() {
                    if let Err(e)=state.callout_review(&review.view,&add) { state.push_notice(e); }
                }
            }
        } else { ui.label("Capture a PMI view to review callouts."); }
        ui.ctx().data_mut(|m|m.insert_temp(id,review));
    });
    if face_authoring {
        hits.insert("bom:weld-face-batch".into(), header.header_response.rect);
    }
}

fn weld_batch_legs(ui: &mut egui::Ui, review: &mut WeldReview) {
    ui.horizontal_wrapped(|ui| {
        ui.add(egui::DragValue::new(&mut review.leg).range(0.01..=1e6).speed(0.1).prefix("Leg mm "));
        ui.add(egui::DragValue::new(&mut review.second).range(0.0..=1e6).speed(0.1).prefix("Second mm "))
            .on_hover_text("Zero uses equal legs");
    });
}

fn show_face_batch(
    ui: &mut egui::Ui, state: &mut EngineState, review: &mut WeldReview,
    faces: Vec<String>, members: Vec<String>, hits: &mut HashMap<String, egui::Rect>,
) {
    use brep_render::engine_state::WeldFacePicks;
    ui.label("Review fitted seams on picked faces or neighbouring members.");
    ui.add(egui::DragValue::new(&mut review.review_distance).range(0.0..=1e6).speed(0.2)
        .prefix("Review distance mm "))
        .on_hover_text("Zero searches within twice the larger leg");
    let picks = WeldFacePicks {
        faces, members, leg_size: review.leg, leg_size2: Some(review.second),
        review_distance_mm: (review.review_distance > 0.0).then_some(review.review_distance),
    };
    let stamp = (state.history_revision(), state.applied_generation(), brep_render::brep_kernel::parts_library_revision());
    let busy = state.run_pending() || state.expression_preview().is_some();
    if busy || review.face_preview.as_ref().is_some_and(|preview| preview.picks != picks || preview.stamp != stamp) {
        review.face_preview = None;
    }
    let can_review = !busy && (!picks.faces.is_empty() || !picks.members.is_empty());
    let start = ui.add_enabled(can_review, crate::ui_kit::Button::new("Review fitted seams"));
    hits.insert("bom:weld-face-batch:review".into(), start.rect);
    if start.clicked() {
        let result = state.review_weld_faces(&picks);
        review.face_preview = Some(FacePreview { picks: picks.clone(), stamp, result, accepted: Default::default() });
    }
    let Some(preview) = review.face_preview.as_mut() else { return };
    let solved = match &preview.result {
        Ok(solved) => solved,
        Err(reason) => { ui.label(reason); return; }
    };
    if solved.rows.is_empty() {
        ui.label("No mating seams within the review distance.");
        return;
    }
    if solved.rows.iter().any(|row| row.reason.is_none()) {
        let all = ui.add(crate::ui_kit::Button::new("Check all fitted seams"));
        hits.insert("bom:weld-face-batch:all".into(), all.rect);
        if all.clicked() {
            preview.accepted = solved.rows.iter().filter(|row| row.reason.is_none()).map(|row| row.index).collect();
        }
    }
    egui::ScrollArea::vertical().id_salt("face-weld-candidates").max_height(240.0).show(ui, |ui| {
        for row in &solved.rows {
            ui.push_id(row.index, |ui| {
                let label = format!("{} ↔ {}", row.faces[0], row.faces[1]);
                let mut checked = preview.accepted.contains(&row.index);
                let response = ui.add_enabled_ui(row.reason.is_none(), |ui| {
                    crate::ui_kit::checkbox(ui, &mut checked, &label)
                }).inner;
                let visible = response.rect.intersect(ui.clip_rect());
                if visible.is_positive() {
                    hits.insert(format!("bom:weld-face-batch:row:{}", row.index), visible);
                }
                if response.changed() {
                    if checked { preview.accepted.insert(row.index); }
                    else { preview.accepted.remove(&row.index); }
                }
                if let Some(edge) = row.edge.as_deref() {
                    if response.on_disabled_hover_text(edge).on_hover_text(edge).contains_pointer() {
                        state.hover_entity_by_name("weld-face-batch", edge);
                    }
                }
                if let Some(reason) = &row.reason {
                    ui.colored_label(ui.visuals().warn_fg_color, reason);
                }
            });
        }
    });
    let apply = ui.add_enabled(!preview.accepted.is_empty(), crate::ui_kit::Button::new("Apply checked seams"));
    hits.insert("bom:weld-face-batch:apply".into(), apply.rect);
    if apply.clicked() {
        let accepted = preview.accepted.iter().copied().collect::<Vec<_>>();
        match state.apply_weld_faces(&picks, &solved.preview_key, &accepted) {
            Ok(_) => review.face_preview = None,
            Err(reason) => state.push_notice(reason),
        }
    }
}

fn has_welds(state:&EngineState) -> bool {
    (0..state.history_len()).any(|i|state.feature_type_at(i).is_some_and(|s|brep_render::brep_kernel::is_weld_type(&s)))
}

/// The same schedule appears alongside playback and in the document BOM.
pub(super) fn weld_schedule(
    ui: &mut egui::Ui,
    state: &mut EngineState,
    mut hits: Option<&mut HashMap<String, egui::Rect>>,
) {
    if !has_welds(state) {
        return;
    }
    let mut selected = None;
    let schedule = ui.collapsing("Weld list", |ui| {
        let review = ui.id().with("spot-review");
        let stamp = (state as *const EngineState as usize, state.history_revision(),
            state.applied_generation(), brep_render::brep_kernel::parts_library_revision());
        let list = match super::procedures::schedule(state) {
            Ok(v)=>v,Err(message)=>{ui.label(message);return;}
        };
        let planned=state.history.document_block("weldProcedures").is_some();
        let show_stations = list["welds"].as_array().is_some_and(|rows| {
            rows.iter().any(|row| row.get("stationRuns").is_some())
        });
        if ui.button("Copy weld CSV").clicked() {
            ui.ctx().copy_text(list["csv"].as_str().unwrap_or_default().to_owned());
        }
        egui::ScrollArea::both().id_salt("weld-list").max_height(180.).show(ui,|ui| {
            egui::Grid::new("welds").striped(true).show(ui,|ui| {
                ui.strong("Weld");
                if show_stations { ui.strong("Solved stations mm"); }
                if planned {
                    for title in ["Order","Revision","Arc min","Setup min","Deposit kg","Extra kg","Labor","Currency"] { ui.strong(title); }
                }
                for title in ["Kind","Status","Size","Run","Seam mm","Deposited mm","Bodies","Volume mm³","Mass","Joint solids","Prepared solids"] { ui.strong(title); }
                ui.end_row();
                for row in list["welds"].as_array().into_iter().flatten() {
                    let id = row["id"].as_str().unwrap_or_default();
                    ui.vertical(|ui| {
                        if let Some(hits) = hits.as_deref_mut() {
                            let button = ui.add_enabled(!state.run_pending(),
                                egui::Button::selectable(state.weld_joint_selected(id), id));
                            hits.insert(format!("bom:weld-row:{id}"), button.rect);
                            if button.clicked() { selected = Some(id.to_owned()); }
                        } else {
                            ui.label(id);
                        }
                        if row["type"] == "WELD.SPOT" && ui.small_button("Review stack").clicked() {
                            let report = state.spot_stack(id);
                            ui.data_mut(|d|d.insert_temp(review, (stamp,report)));
                        }
                    });
                    if show_stations {
                        let stations = row["stationRuns"].as_array().into_iter().flatten().map(|run| {
                            let side = run["side"].as_str().unwrap_or_default();
                            let station = |key: &str| {
                                brep_render::formatting::compact_decimal(run[key].as_f64().unwrap_or_default(), 4)
                            };
                            format!("{side} {}–{}", station("startMm"), station("stopMm"))
                        }).collect::<Vec<_>>().join("\n");
                        ui.label(stations);
                    }
                    if planned {
                        ui.label(row["order"].to_string());
                        ui.label(row["procedure"].as_str().unwrap_or("—"));
                        for key in ["arcMin","setupMin","depositedKg","allowanceKg","laborCost"] {
                            ui.label(row["estimate"][key].as_f64().map(|v|brep_render::formatting::compact_decimal(v,6)).unwrap_or_else(||"—".into()));
                        }
                        ui.label(row["estimate"]["currency"].as_str().unwrap_or("—"));
                    }
                    for key in ["name","status","size","run"] { ui.label(row[key].as_str().unwrap_or_default()); }
                    for key in ["seamLength","depositedLength","bodies","volume","mass"] {
                        ui.label(row[key].as_f64().map(|v|brep_render::formatting::compact_decimal(v,4)).unwrap_or_else(||"—".into()));
                    }
                    for key in ["jointSolids","preparedSolids"] {
                        ui.label(row[key].as_array().into_iter().flatten().filter_map(Value::as_str).collect::<Vec<_>>().join(", "));
                    }
                    ui.end_row();
                }
            });
        });
        type Review = ((usize,u64,u64,u64),Result<Value,String>);
        if let Some((saved,report)) = ui.data(|d|d.get_temp::<Review>(review)) {
            if stamp != saved || ui.small_button("Close stack review").clicked() {
                ui.data_mut(|d|d.remove::<Review>(review));
            } else {
                match report {
                    Err(reason) => { ui.label(reason); }
                    Ok(data) => {
                        let weld = data["weld"].as_str().unwrap_or_default();
                        let spots = data["spots"].as_array().into_iter().flatten();
                        stack_table(ui, &data, &format!("{weld} · stock at welding (mm)"), spots, |ui, spot| {
                            ui.strong(spot["station"].as_str().unwrap_or_default());
                        });
                    }
                }
            }
        }
    });
    if let Some(hits) = hits { hits.insert("bom:weld-list".into(), schedule.header_response.rect); }
    if let Some(id) = selected { state.select_weld_joint(&id); }
}

pub(super) fn stack_table<'a>(
    ui: &mut egui::Ui,
    data: &Value,
    caption: &str,
    spots: impl Iterator<Item = &'a Value>,
    mut point_heading: impl FnMut(&mut egui::Ui, &'a Value),
) -> egui::Rect {
    let heading = ui.strong(caption).rect;
    ui.label("Contact shows touching stock. It does not establish nugget penetration.");
    let show_limits = |ui: &mut egui::Ui, limits: &Value| {
        if let Some(minimum) = limits["minEdgeMm"].as_f64() {
            ui.label(format!("Minimum edge distance {minimum} mm"));
        }
        if let Some(maximum) = limits["maxGapMm"].as_f64() {
            ui.label(format!("Maximum layer gap {maximum} mm"));
        }
    };
    show_limits(ui, &data["reviewLimits"]);
    let measure = |v: &Value| v.as_f64().map(|n|format!("{n:.4}")).unwrap_or_else(||"—".into());
    egui::ScrollArea::both().id_salt("stack-table").max_height(240.).show(ui,|ui| {
        for spot in spots {
            point_heading(ui, spot);
            if let Some(limits) = spot.get("effectiveReviewLimits") {
                ui.strong("Point review limits");
                show_limits(ui, limits);
            }
            for warning in spot["warnings"].as_array().into_iter().flatten() {
                ui.colored_label(ui.visuals().warn_fg_color,warning.as_str().unwrap_or_default());
            }
            if let Some(findings) = spot["limitFindings"].as_array().filter(|rows| !rows.is_empty()) {
                ui.strong("Limit findings");
                for finding in findings {
                    let body = finding["body"].as_str().unwrap_or_default();
                    let measured = &finding["measuredMm"];
                    let limit = &finding["limitMm"];
                    let label = if let Some(next) = finding["nextBody"].as_str() {
                        format!("{body} to {next} · gap {measured} mm (maximum {limit} mm)")
                    } else {
                        format!("{body} · edge distance {measured} mm (minimum {limit} mm)")
                    };
                    ui.colored_label(ui.visuals().warn_fg_color, label);
                }
            }
            if spot["layers"].as_array().is_none_or(Vec::is_empty) { continue; }
            egui::Grid::new(("stack",spot["station"].as_str())).striped(true).show(ui,|ui| {
                for key in ["Body","Material","Thickness","Edge","Gap","Interface","In stack","Entry","Exit"] {
                    ui.strong(key);
                }
                ui.end_row();
                for row in spot["layers"].as_array().into_iter().flatten() {
                    for key in ["body","material"] { ui.label(row[key].as_str().unwrap_or("—")); }
                    for key in ["thicknessMm","edgeMm","gapMm"] { ui.label(measure(&row[key])); }
                    ui.label(row["interface"].as_str().unwrap_or_default());
                    ui.label(if row["inStack"]==true { "Yes" } else { "No" });
                    for key in ["entryFace","exitFace"] { ui.label(row[key].as_str().unwrap_or("—")); }
                    ui.end_row();
                }
            });
        }
    });
    heading
}

impl BomPanel {
    pub fn new() -> Self {
        Self {
            hits: HashMap::new(),
            layout: ColumnLayout::default(),
            layout_source: String::new(),
            parsed: ParsedColumns::default(),
            // Packed is the BOM a person asks for: a parts list, not a
            // placement list.
            packed: true,
            collapsed: HashSet::new(),
            opened: HashSet::new(),
            margin_edit: None,
            plm: Default::default(),
            configuration: Default::default(),
            owner_key: None,
            plm_mode: false,
            nested: HashMap::new(),
            work_path: None,
            nested_cache: NestedCache::default(),
            mass_records: HashMap::new(),
        }
    }

    /// The occurrence path of the Work part edited in place (`None` when the
    /// assembly is the work context). Its line is marked and its `part.`
    /// edits go to the part's own document.
    pub fn set_work_part(&mut self, path: Option<String>) {
        self.work_path = path;
    }

    /// Draw the BOM. Snapshots the projection, draws the column tree, then
    /// applies at most one deferred engine mutation — the shared panel
    /// pattern, and the reason the draw can borrow `state` immutably.
    pub fn show(
        &mut self,
        ui: &mut egui::Ui,
        state: &mut EngineState,
        store: &dyn ModelStore,
        updates: &UpdateComponents,
        document: Option<&str>,
        document_id: u64,
    ) -> BomOutcome {
        self.hits.clear();
        // The PLM half (S6): answered edits land first, and the source
        // switch is offered only for a document that IS a PLM revision, in a
        // session signed in to that PLM.
        self.plm.settle(state);
        let plm_target = plm_target(store, document);
        self.owner_key = plm_target.as_ref().map(|(_,part,rev)|crate::plm::identity::document_key(part,rev));
        self.plm_mode = store.plm_client().is_some();
        if let Some(client) = store.plm_client() {
            // The library in place: serializing the whole document to read its
            // keys cost a parse of the assembly every frame (~440 KB on l500).
            let mut keys: Vec<String> = state.history.parts_library().as_object().into_iter().flat_map(|l|l.values()).filter_map(|entry|entry["sourceKey"].as_str().filter(|key|crate::plm::bom::revision_of_document(key).is_some()).map(str::to_string)).collect();
            if let Some(key)=&self.owner_key { keys.push(key.clone()); }
            keys.sort(); keys.dedup();
            self.configuration.ensure(&client,keys,store.mutation_generation());
            self.configuration.ui(ui,&client,&mut self.hits);
        }
        // What is actually VISIBLE of this pane. Every other rect below is a
        // raw LAYOUT rect, so a widget scrolled past the pane's edge is still
        // published while being unclickable — a headed verifier has to scroll
        // it into this rect first. (The constraints panel publishes
        // `acon:panel:clip` for exactly the same reason.)
        self.hits.insert("bom:panel:clip".into(), ui.clip_rect());
        let mut outcome = BomOutcome::default();

        if !self.plm.active {
            super::weld_clash::show(ui, state, &mut self.hits);
        }
        if !self.plm.active { process_view(ui,state); batch_panel(ui,state,document_id,&mut self.hits); if has_welds(state) { super::procedures::editor(ui,state,document_id); }
            if has_welds(state) || state.history.document_block("weldInspections").is_some() {
                super::weld_inspections::editor(ui,state);
            }
            if cfg!(not(target_arch = "wasm32"))
                && (state.settings.workbench == crate::workbench::welding::WELDING.id
                    || state.history.document_block(brep_render::engine_state::SPOT_POINT_SETS_KEY).is_some())
            {
                outcome.save_file = super::spot_point_sets::show(ui, state, document_id, &mut self.hits);
            }
            weld_schedule(ui,state,Some(&mut self.hits)); }
        if (state.has_member_cuts() || state.has_stock_plan()) && !self.plm.active {
            ui.collapsing("Member cut list", |ui| {
                let list = state.cut_list();
                ui.horizontal_wrapped(|ui| {
                    for (draw,label) in [(false,"Issue marks and copy CSV"),(true,"Issue marks and sheets")] {
                        if ui.button(label).clicked() {
                            match state.issue_members(draw,&[],&[]) {
                                Ok(report)=>ui.ctx().copy_text(report["csv"].as_str().unwrap_or_default().to_string()),
                                Err(e)=>state.push_notice(e),
                            }
                        }
                    }
                });
                ui.collapsing("Last issued pieces",|ui| {
                    for piece in state.issued_pieces() {
                        let separate=piece["separate"]==true;
                        ui.label(format!("{}   /   {}   × {}",piece["piece"].as_str().unwrap_or("?"),piece["blank"].as_str().unwrap_or("?"),piece["quantity"]));
                        for id in piece["members"].as_array().into_iter().flatten().filter_map(Value::as_str) {
                            ui.horizontal(|ui| {
                                ui.label(id);
                                if ui.small_button(if separate {"Allow reuse"} else {"Separate"}).clicked() {
                                    let ids=[id.to_string()];
                                    let result=if separate { state.issue_members(false,&[],&ids) }
                                        else { state.issue_members(false,&ids,&[]) };
                                    if let Err(e)=result { state.push_notice(e); }
                                }
                            });
                        }
                    }
                });
                super::stock_plan::show(ui, state, document_id, &mut self.hits);
                if ui.button("Copy CSV").clicked() {
                    ui.ctx().copy_text(list["csv"].as_str().unwrap_or_default().to_owned());
                }
                egui::ScrollArea::both().id_salt("member-cuts").max_height(180.).show(ui, |ui| {
                    egui::Grid::new("cuts").striped(true).show(ui, |ui| {
                        for title in ["Item","Profile","Material","mm","End 1°","End 2°","Clock 1°","Clock 2°","Qty","kg"] {
                            ui.strong(title);
                        }
                        ui.end_row();
                        for row in list["cuts"].as_array().into_iter().flatten() {
                            ui.label(row["item"].to_string()).on_hover_text(row["members"].to_string());
                            ui.label(row["profile"].as_str().unwrap_or_default());
                            ui.label(row["material"].as_str().unwrap_or_default());
                            for key in ["lengthMm","angle1","angle2","clock1","clock2","quantity","massKg"] {
                                ui.label(row[key].as_f64().map(|v| v.to_string()).unwrap_or_else(|| "—".into()));
                            }
                            ui.end_row();
                        }
                    });
                });
            });
        }
        self.sync_columns(state);
        let component_rows = assembly_components::snapshot(state, updates);
        let mut occurrences = occurrences_from(state, &component_rows);
        if let Some(owner)=&self.owner_key {
            for occurrence in &mut occurrences {if let Some(attributes)=self.configuration.occurrence(owner,&occurrence.id){occurrence.attributes=attributes;}}
        }
        let packing_fields = if self.plm_mode {occurrences.iter().flat_map(|o|o.attributes.as_object().into_iter().flat_map(|a|a.keys().cloned())).collect::<std::collections::BTreeSet<_>>().into_iter().collect()}else{self.packing_fields()};
        let groups = group(&occurrences, self.packed, &packing_fields);
        let wires = state.wire_bom_lines();
        let margin = state.wire_harness_state().cut_margin;
        let mut margin_commit: Option<f64> = None;

        // --- the source: this document's BOM, or the PLM's -------------------
        if plm_target.is_some() {
            ui.horizontal(|ui| {
                let document = ui.selectable_label(!self.plm.active, "Document").on_hover_text("This document's own BOM");
                self.hits.insert("bom:source:document".into(), document.rect);
                if document.clicked() {
                    self.plm.active = false;
                }
                let plm = ui
                    .selectable_label(self.plm.active, "PLM")
                    .on_hover_text("The PLM's BOM of this revision: every level, part numbers, catalog values, sourcing and costs");
                self.hits.insert("bom:source:plm".into(), plm.rect);
                if plm.clicked() {
                    self.plm.active = true;
                }
            });
        } else {
            self.plm.active = false;
        }
        if let (true, Some((client, part, revision))) = (self.plm.active, &plm_target) {
            self.plm.ui(ui, state, client, part, revision, &self.configuration, &mut self.hits);
            if crate::automation::registry::enabled() {
                self.publish_plm(true);
                self.publish_hits();
            }
            return outcome;
        }

        // --- header: the packed/unpacked switch ------------------------------
        // Wrapped: at a narrow dock (384 pt at 1280x800) the row used to run
        // past the pane and clip "Cut m…".
        ui.horizontal_wrapped(|ui| {
            let packed = ui
                .selectable_label(self.packed, "Packed")
                .on_hover_text("One row per part, rolled up where every occurrence field matches");
            self.hits.insert("bom:packed".into(), packed.rect);
            if packed.clicked() {
                self.packed = true;
            }
            let unpacked = ui
                .selectable_label(!self.packed, "Unpacked")
                .on_hover_text("One row per individual instance");
            self.hits.insert("bom:unpacked".into(), unpacked.rect);
            if unpacked.clicked() {
                self.packed = false;
            }
            let expand = ui.add(crate::ui_kit::Button::new("Expand all"))
                .on_hover_text("Expand every row with nested components");
            self.hits.insert("bom:expand-all".into(), expand.rect);
            if expand.clicked() {
                self.collapsed.clear();
                self.opened = collapsible_keys(&groups);
            }
            let collapse = ui.add(crate::ui_kit::Button::new("Collapse all"))
                .on_hover_text("Collapse every row with nested components");
            self.hits.insert("bom:collapse-all".into(), collapse.rect);
            if collapse.clicked() {
                // Every key the tree can hold: the group rows and, beneath
                // them, every nested chain node — collapse-all has to fold the
                // WHOLE tree, at every depth, with no key drift.
                self.collapsed = collapsible_keys(&groups);
                self.opened.clear();
            }
            // The cut margin every wire's MF QTY adds to its routed length.
            // Offered once there is a wire to add it to (or a margin already
            // set), and written when the drag or the typing ENDS.
            if !wires.is_empty() || margin != 0.0 {
                // Unwrapped, so the wrapping row moves the label whole.
                ui.add(egui::Label::new("Cut margin").wrap_mode(egui::TextWrapMode::Extend));
                let mut value = self.margin_edit.unwrap_or(margin);
                let field = ui
                    .add(egui::DragValue::new(&mut value).range(0.0..=f64::MAX).speed(0.5))
                    .on_hover_text("Added to EVERY wire's routed length to give its cut length (MF QTY) — once per wire");
                self.hits.insert("bom:cut-margin".into(), field.rect);
                if field.changed() {
                    self.margin_edit = Some(value);
                }
                let editing = field.dragged() || field.has_focus();
                if !editing {
                    if let Some(edited) = self.margin_edit.take() {
                        if edited != margin {
                            margin_commit = Some(edited);
                        }
                    }
                }
            }
            let wire_count = if wires.is_empty() {
                String::new()
            } else {
                format!(" / {} wire{}", wires.len(), if wires.len() == 1 { "" } else { "s" })
            };
            ui.add(
                egui::Label::new(
                    egui::RichText::new(format!(
                        "{} rows / {} occurrences{wire_count}",
                        groups.len() + wires.len(),
                        occurrences.len()
                    ))
                    .weak(),
                )
                .wrap_mode(egui::TextWrapMode::Extend),
            );
        });
        if updates.outdated_count() > 0 {
            let refresh = ui.add(crate::ui_kit::Button::new(&format!("Update components ({})", updates.outdated_count())))
                .on_hover_text("Load the latest saved source models and rebuild every affected instance. One undo step.");
            self.hits.insert("bom:update-components".into(), refresh.rect);
            outcome.update_components |= refresh.clicked();
        }
        if has_welds(state) {
            super::weld_joint_tree::show(ui, state, &mut self.hits);
        }
        if state.settings.workbench == "welding" {
            super::feet::editor(ui, state);
            if cfg!(not(target_arch = "wasm32")) {
                super::gusset_pairs::show(ui, state, document_id, &mut self.hits);
            }
            let bends = state.member_bends();
            if !bends.is_empty() {
                let mut selected_bend = None;
                let schedule = ui.collapsing("Bend schedule", |ui| {
                    for bend in bends {
                        use brep_render::brep_kernel::feature_pipeline::{MemberBendProfile, MemberBendSection};

                        let triplet = |[x,y,z]: [f64; 3]| format!("({x:.3}, {y:.3}, {z:.3})");
                        let stations = bend.stations.as_ref();
                        let name = stations.map_or_else(|| bend.id.clone(), |row| {
                            format!("{} · Bend {}", bend.id, row.bend_number)
                        });
                        let (size, roll, insertion) = match &bend.profile {
                            MemberBendProfile::Hollow { section, wall_mm } => match section {
                                MemberBendSection::Round { diameter_mm } => {
                                    (format!("Ø{diameter_mm} × {wall_mm}"), None, None)
                                }
                                MemberBendSection::Rectangular { width_mm, height_mm, roll_deg } => {
                                    (format!("{width_mm} × {height_mm} × {wall_mm}"), Some(*roll_deg), None)
                                }
                            },
                            MemberBendProfile::Company { company_section } => (
                                format!("{} · {}", company_section.code, company_section.revision),
                                Some(company_section.roll_deg),
                                Some(company_section.insertion.as_str()),
                            ),
                        };
                        let row_id = ui.make_persistent_id((&bend.id, &bend.path));
                        let header = egui::collapsing_header::CollapsingState::load_with_default_open(
                            ui.ctx(), row_id, false,
                        ).show_header(ui, |ui| {
                            let selectable = state.bend_span_selectable(&bend.id, &bend.path);
                            let selected = state.bend_span_selected(&bend.id, &bend.path);
                            let label = format!("{} · {} · R{:.2} · {:.2}°", name,
                                size, bend.radius_mm, bend.angle_deg);
                            let response = ui.add_enabled(selectable, egui::Button::selectable(selected, label).wrap());
                            if selectable {
                                let number = stations.map_or(1, |row| row.bend_number);
                                self.hits.insert(format!("bom:bend-row:{}:{number}", bend.id), response.rect);
                            }
                            if response.clicked() {
                                selected_bend = Some((bend.id.clone(), bend.path.clone()));
                            }
                        });
                        header.body(|ui| {
                            ui.label(format!("Centreline  {:.3} mm", bend.centerline_length_mm));
                            if let Some(roll) = roll {
                                ui.label(format!("Section roll  {roll}°"));
                            }
                            if let Some(insertion) = insertion {
                                ui.label(format!("Insertion datum  {insertion}"));
                            }
                            if let Some(frame) = bend.company_frame {
                                ui.label("Rotation-minimising frame (authored roll at path entry)");
                                ui.label(format!("Bend plane change  {:.2}°", frame.plane_change_deg));
                            }
                            if let Some(row) = stations {
                                ui.label(format!("Stations  {:.3}–{:.3} mm", row.start_mm, row.end_mm));
                                let label = if bend.end_trim.is_some() || bend.stock_plan.is_some() {
                                    "Authored centreline"
                                } else {
                                    "Member length"
                                };
                                ui.label(format!("{label}  {:.3} mm", row.total_length_mm));
                            }
                            if let Some(trim) = bend.end_trim {
                                ui.label(format!("Finished centreline  {:.3} mm", trim.finished_length_mm));
                                ui.label(format!("Start trim offset  {:.3} mm", trim.start_offset_mm));
                                ui.label(format!("End trim offset  {:.3} mm", trim.end_offset_mm));
                            }
                            if let Some(plan) = bend.stock_plan {
                                if bend.end_trim.is_none() {
                                    ui.label(format!("Finished centreline  {:.3} mm", plan.finished_length_mm));
                                }
                                ui.label(format!("Shop allowance  {:.3} mm", plan.allowance_mm));
                                ui.label(format!("Planned blank length  {:.3} mm", plan.planned_blank_length_mm));
                            }
                            ui.label(format!("Start  {} mm", triplet(bend.start_mm)));
                            ui.label(format!("End  {} mm", triplet(bend.end_mm)));
                            ui.label(format!("Bend axis  {}", triplet(bend.axis)));
                        });
                    }
                });
                self.hits.insert("bom:bend-schedule".into(), schedule.header_response.rect);
                if let Some((member, path)) = selected_bend {
                    state.select_bend_span(&member, &path);
                }
            }
        }
        ui.add_space(2.0);

        // --- the tree ---------------------------------------------------------
        // Mass and volume are measured off the part's geometry: ask for what
        // is missing (a threaded runner answers on a later frame and the
        // cell reads "measuring" until then).
        state.measure_parts(groups.iter().map(|group| group.part_name.as_str()));
        self.mass_records.clear();
        for group in &groups {
            if !self.mass_records.contains_key(&group.part_name) {
                let record = state.part_bom_record_cached(&group.part_name);
                self.mass_records.insert(group.part_name.clone(), record);
            }
        }
        let mut rows: Vec<RowNode> = groups
            .iter()
            .map(|group| {
                let mut row = self.row_for(state, group);
                plm_cells(&mut row, state, store, &group.part_name);
                row
            })
            .collect();
        // Nested lines, at full depth, with their own selection and cells:
        // built again only when something they read has moved.
        {
            let emphasis = &state.emphasis;
            let selected: HashSet<String> = emphasis
                .selected_solids
                .iter()
                .chain(emphasis.selected_faces.iter())
                .chain(emphasis.selected_edges.iter())
                .cloned()
                .collect();
            let solids: Vec<(String, bool)> =
                state.scene.solids().iter().map(|s| (s.name.clone(), s.visible)).collect();
            let revision = state.history.revision();
            let cache = &mut self.nested_cache;
            if !cache.holds(revision, &groups, &self.parsed.columns, &selected, &solids, &self.opened) {
                self.nested.clear();
                let root_parts: Vec<String> = occurrences.iter().map(|o| o.part_name.clone()).collect();
                let library = state.history.parts_library();
                let visible_under = nested::visibility_by_prefix(&solids);
                let top_params: HashMap<String, Value> = groups
                    .iter()
                    .flat_map(|group| group.ids.iter())
                    .filter_map(|id| Some((id.clone(), state.history.feature_params(state.history.index_of(id)?)?)))
                    .collect();
                let mut ctx = nested::NestedCtx {
                    columns: &self.parsed.columns,
                    selected: &selected,
                    solids: &solids,
                    visible_under: &visible_under,
                    opened: &self.opened,
                    library,
                    lines: &mut self.nested,
                    uses: nested::UseCounts::new(&root_parts, library),
                    top_params: &top_params,
                };
                cache.children = groups
                    .iter()
                    .map(|group| {
                        let entry = &library[&group.part_name];
                        let source = entry["sourceKey"].as_str().filter(|s| !s.is_empty());
                        nested::rows(
                            &mut ctx,
                            &group.key,
                            &group.ids,
                            std::slice::from_ref(&group.part_name),
                            source,
                            &group.children,
                            &entry["document"],
                        )
                    })
                    .collect();
                cache.revision = Some(revision);
                cache.groups = groups
                    .iter()
                    .map(|g| (g.key.clone(), g.ids.clone(), g.part_name.clone(), g.children.clone()))
                    .collect();
                cache.columns = self.parsed.columns.clone();
                cache.selected = selected;
                cache.solids = solids;
                cache.opened = self.opened.clone();
                cache.builds += 1;
            }
            for (row, children) in rows.iter_mut().zip(cache.children.iter_mut()) {
                row.children = std::mem::take(children);
            }
        }
        // A nested line's mass is its own part's, measured live — the
        // nested cache is keyed by revision, not by measurements landing.
        if self.parsed.columns.iter().any(|c| c.key() == MASS_KEY || c.key() == VOLUME_KEY) {
            let chains: Vec<String> =
                self.nested.values().filter_map(|line| line.paths.first().cloned()).collect();
            for chain in &chains {
                let _ = state.chain_mass(chain);
            }
            nested_mass_cells(&mut rows, &self.nested, state);
        }
        rows.extend(wires.iter().map(wire_row));
        let mut specs = bom_columns::column_specs(&self.parsed);
        if self.plm_mode {for spec in &mut specs {if let Some(field)=self.configuration.field(&spec.key){spec.label=if field.unit.is_empty(){field.name.clone()}else{format!("{} ({})",field.name,field.unit)};spec.kind=field.cell_kind();}}}
        let mut root_cells: HashMap<String, Value> = HashMap::new();
        root_cells.insert(
            QUANTITY_KEY.to_string(),
            Value::from(occurrences.len() as u64),
        );
        // The assembly's TOTAL: Σ quantity × part mass, shown only when every
        // part has a number (a partial sum would read as the total).
        let mut total = Some(0.0);
        for group in &groups {
            let mass = self.mass_records.get(&group.part_name).and_then(|(_, report)| report.mass_kg);
            total = total.zip(mass).map(|(sum, kg)| sum + kg * group.ids.len() as f64);
        }
        if let Some(total) = total.filter(|_| !groups.is_empty()) {
            root_cells.insert(
                MASS_KEY.to_string(),
                Value::String(brep_render::engine_state::part_mass::format_mass_kg(total)),
            );
        }
        let spec = ColumnTreeSpec {
            id: "bom",
            columns: &specs,
            root_label: Some("Assembly"),
            root_cells: Some(&root_cells),
            empty_hint: Some("(no components or harness wires — insert a component via Add new feature)"),
            hits_prefix: "",
            drag_rows: true,
        };
        let out = column_tree::column_tree(
            ui,
            &spec,
            &mut self.layout,
            &rows,
            Some(&mut self.hits),
        );

        // --- a row dragged: its occurrences ride egui's drag and drop, for
        // the Instructions pane's steps (a nested row stands for the
        // placements under the wrapper; a top-level row for its ACOMPs).
        if let Some(row) = &out.dragging {
            let drag = if let Some(line) = self.nested.get(row) {
                Some(crate::panels::instructions::PartsDrag { occurrences: line.paths.clone(), part: line.part_name.clone() })
            } else {
                groups.iter().find(|g| &g.key == row).map(|g| crate::panels::instructions::PartsDrag { occurrences: g.ids.clone(), part: g.part_name.clone() })
            };
            if let Some(drag) = drag {
                if let Some(pos) = ui.ctx().pointer_interact_pos() {
                    egui::Area::new(egui::Id::new("bom-drag-tip")).order(egui::Order::Tooltip).fixed_pos(pos + egui::vec2(12.0, 12.0)).show(ui.ctx(), |ui| {
                        egui::Frame::popup(ui.style()).show(ui, |ui| {
                            ui.label(format!("{} → a step", drag.part));
                        });
                    });
                }
                egui::DragAndDrop::set_payload(ui.ctx(), drag);
            }
        }

        // --- act on what the widget reported ---------------------------------
        if out.layout_changed {
            self.persist_layout(state, store);
        }
        if let Some(id) = &out.toggled {
            if self.nested.contains_key(id) {
                if !self.opened.remove(id) {
                    self.opened.insert(id.clone());
                }
            } else if !self.collapsed.remove(id) {
                self.collapsed.insert(id.clone());
            }
        }
        if let Some(id) = &out.clicked {
            // Ctrl/Cmd or Shift toggles the line into the selection.
            let additive = crate::select_mods::primary_in(ui.ctx()) || ui.input(|i| i.modifiers.shift);
            if let Some(line) = self.nested.get(id) {
                nested::select_paths(state, &line.paths, additive);
            } else if let Some(group) = groups.iter().find(|group| group.key == *id) {
                if additive {
                    nested::select_paths(state, &group.ids, true);
                } else {
                    state.select_components(&group.ids);
                }
            }
        }
        // Keep occurrence paths as identities; nested rows resolve in their
        // own documents when the shell starts the Work part session.
        if let Some(id) = &out.double_clicked {
            if let Some(group) = groups.iter().find(|group| {
                *id == group.key || id.starts_with(&format!("{}:", group.key))
            }) {
                if let Some(first) = group.ids.first() {
                    outcome.component = Some(ComponentActionRequest::WorkPart {
                        component_path: format!("{first}{}", &id[group.key.len()..]),
                        in_place: true,
                    });
                }
            }
        }
        // The row menu: THE shared component menu (`component_actions`), run
        // through its one dispatcher on the placements the row stands for (a
        // nested line's occurrence paths, a packed row's every placement);
        // the document-level flows come back as a request for the shell.
        let mut acted = false;
        for click in &out.actions {
            if click.action == "update-components" {
                outcome.update_components = true;
                acted = true;
                continue;
            }
            let ids: Vec<String> = match self.nested.get(&click.row_id) {
                Some(line) => line.paths.clone(),
                None => match groups.iter().find(|group| group.key == click.row_id) {
                    Some(group) => group.ids.clone(),
                    None => continue,
                },
            };
            let Some(action) = ComponentAction::from_id(&click.action) else { continue };
            acted = true;
            match run_component_actions(state, action, &ids) {
                Some(ComponentActionRequest::EditFeature { feature_id }) => outcome.focus = Some(feature_id),
                request => outcome.component = request,
            }
        }
        if let Some(edited) = margin_commit {
            if let Err(error) = state.wire_harness_set_cut_margin(edited) {
                state.push_notice(format!("BOM: {error}"));
            }
            acted = true;
        }
        // At most ONE edit lands per frame (egui gives one widget the focus),
        // and applying it re-runs the history, so take the first and let the
        // next frame carry any other. An action that just deleted the feature
        // this edit names would make the write fail loudly, so the action wins
        // the frame and the edit comes back on the next one.
        if !acted {
            if let Some(edit) = out.edits.first() {
                if let Some(line) = self.nested.get(&edit.row_id).cloned() {
                    self.apply_nested_edit(state, store, &line, edit, &mut outcome);
                } else if edit.column == VISIBLE_KEY {
                    // Scene state, not a stored attribute: write it straight
                    // through to every member solid the row stands for.
                    let visible = edit.value.as_bool().unwrap_or(true);
                    if let Some(group) = groups.iter().find(|g| g.key == edit.row_id) {
                        // One call: an active PMI view records one hide step.
                        state.set_visible_many(&group.solids, visible);
                    }
                } else if self.work_path.is_some()
                    && edit.column.starts_with("part.")
                    && groups.iter().find(|g| g.key == edit.row_id).and_then(|g| g.ids.first())
                        == self.work_path.as_ref()
                {
                    let field = edit.column["part.".len()..].to_string();
                    outcome.work_part_attribute = Some((field, edit.value.clone()));
                } else {
                    self.apply_edit(state, store, &groups, edit);
                }
            }
        }

        // The component oracle the headed verifiers read. Published from the
        // shared projection rather than from these rows, so it stays engine
        // truth: `verify_bom_menu` uses it to prove a menu action reached the
        // engine, and proving that against the BOM's own rendering would be
        // checking the panel against itself.
        assembly_components::publish_tree(&component_rows);

        if crate::automation::registry::enabled() {
            let listing: Vec<Value> = groups
                .iter()
                .map(|group| {
                    serde_json::json!({
                        "key": group.key,
                        "partName": group.part_name,
                        "ids": group.ids,
                        "quantity": group.ids.len(),
                        // The PART's mass reading (kg, mm³, g/cm³): the same
                        // one the cells, the export and the MCP readers show.
                        "mass": self.mass_records.get(&group.part_name).map(|(_, report)| report.to_json()),
                        // The PLM's part number, revision and lifecycle for a
                        // component placed from a PLM revision (null otherwise).
                        "plm": plm_entry(state, store, &group.part_name).map(|e| serde_json::json!({
                            "partNumber": e.part_number, "revision": e.revision_label, "lifecycle": e.lifecycle,
                        })),
                    })
                })
                .collect();
            crate::automation::registry::publish("__brepBom", "BOM groups {key, partName, ids, quantity, mass}", &Value::Array(listing).to_string());
            let cache = &mut self.nested_cache;
            let current = cache.tree.as_ref().is_some_and(|(builds, top, work, _)| {
                *builds == cache.builds
                    && *work == self.work_path
                    && top.len() == rows.len()
                    && top.iter().zip(&rows).all(|(a, b)| same_row(a, b))
            });
            if !current {
                let mut tree = serde_json::Map::new();
                fn walk(rows: &[RowNode], lines: &HashMap<String, nested::NestedLine>, work: Option<&str>, tree: &mut serde_json::Map<String, Value>) {
                    for row in rows {
                        let mut entry = match lines.get(&row.id) {
                            Some(line) => nested::line_state(row, line),
                            None => serde_json::json!({
                                "selected": row.selected, "editable": row.editable,
                                "cells": row.cells, "locked": row.locked,
                            }),
                        };
                        let path = lines.get(&row.id).and_then(|l| l.paths.first().cloned()).unwrap_or_else(|| row.id.clone());
                        entry["workPart"] = Value::Bool(work == Some(path.as_str()));
                        entry["actions"] = row.actions.iter().map(|a| Value::String(a.id.clone())).collect();
                        // Each entry as the menu draws it: its label, and when it
                        // is greyed out, why (the tooltip).
                        entry["menu"] = row
                            .actions
                            .iter()
                            .map(|a| (a.id.clone(), serde_json::json!({ "label": a.label, "enabled": a.enabled, "tooltip": a.tooltip })))
                            .collect::<serde_json::Map<_, _>>()
                            .into();
                        tree.insert(row.id.clone(), entry);
                        walk(&row.children, lines, work, tree);
                    }
                }
                walk(&rows, &self.nested, self.work_path.as_deref(), &mut tree);
                let top = rows.iter().map(|row| RowNode { children: Vec::new(), ..row.clone() }).collect();
                cache.tree = Some((cache.builds, top, self.work_path.clone(), Value::Object(tree).to_string()));
            }
            let text = cache.tree.as_ref().map(|(_, _, _, text)| text.as_str()).unwrap_or("{}");
            crate::automation::registry::publish("__brepBomTree", "every BOM line by row id, nested lines included: selected, editable, cell values, read-only cells with their reason, menu action ids and each entry's {label, enabled, tooltip}, workPart; nested lines also paths/partName/ownerUses", text);
            let wire_listing: Vec<Value> = wires
                .iter()
                .map(|line| {
                    serde_json::json!({
                        "key": wire_row_key(line),
                        "connectionId": line.connection_id,
                        "stockPartNumber": line.stock_part_number,
                        "length": line.length,
                        "margin": line.margin,
                        "mfQty": line.mf_qty,
                        "status": line.state.as_str(),
                    })
                })
                .collect();
            crate::automation::registry::publish("__brepBomWires", "BOM wire lines {key, connectionId, stockPartNumber, length, margin, mfQty, status}", &Value::Array(wire_listing).to_string());
            self.publish_plm(plm_target.is_some());
            self.publish_hits();
        }
        for (children, row) in self.nested_cache.children.iter_mut().zip(rows.iter_mut()) {
            *children = std::mem::take(&mut row.children);
        }

        outcome
    }

    /// Rebuild the column layout when the settings text has changed. Widths
    /// and sort are session state and survive the rebuild — a re-parse must
    /// not resize the table under the user's hands.
    fn sync_columns(&mut self, state: &EngineState) {
        let text = if self.plm_mode {self.configuration.text().unwrap_or_else(||bom_columns::effective_text(&state.settings.bom_columns))}else{bom_columns::effective_text(&state.settings.bom_columns)};
        if text == self.layout_source {
            return;
        }
        self.parsed = bom_columns::parse(&text);
        self.layout = bom_columns::layout_from(&self.parsed, &self.layout);
        self.layout_source = text;
    }

    /// Fold a layout the user changed BY DRAGGING back into the settings text,
    /// so the table and the configuration can never disagree.
    fn persist_layout(&mut self, state: &mut EngineState, store: &dyn ModelStore) {
        let columns = bom_columns::columns_from_layout(&self.parsed, &self.layout);
        if self.plm_mode {self.configuration.adopt_layout(&columns);return;}
        let text = bom_columns::serialize(
            &columns,
            &self.parsed.preserved,
            // Dragging a column across the freeze boundary moves the marker,
            // exactly as dragging one across another moves its line.
            bom_columns::frozen_from_layout(&self.layout),
        );
        let mut settings: Value =
            serde_json::from_str(&state.settings_json()).unwrap_or(Value::Null);
        let Some(object) = settings.as_object_mut() else {
            return;
        };
        object.insert("bomColumns".into(), Value::String(text.clone()));
        let json = settings.to_string();
        let _ = state.apply_settings_json(&json);
        let _ = store.write(crate::store::SETTINGS_KEY, &json);
        // Adopt it as our own source so `sync_columns` does not now rebuild
        // (and discard) the very layout the user just dragged.
        self.parsed = bom_columns::parse(&text);
        self.layout_source = text;
    }

    /// The occurrence fields a packed row is keyed by: the VISIBLE
    /// occurrence-scoped columns, in the arrangement's order.
    ///
    /// Visible, not every field: a BOM row stands for what the table SHOWS, so
    /// two placements that differ only in a column nobody is looking at are one
    /// line. Part-scoped columns are identical across every placement of a part
    /// by definition, so they cannot split a row and are not consulted; the
    /// derived quantity is not a field at all.
    fn packing_fields(&self) -> Vec<String> {
        self.parsed
            .columns
            .iter()
            .filter(|column| column.scope == Scope::Occurrence)
            .filter(|column| column.key() != QUANTITY_KEY && column.key() != MF_QTY_KEY)
            .filter(|column| !self.layout.hidden.contains(&column.key()))
            .map(|column| column.field.clone())
            .collect()
    }

    /// Build one widget row for a group: the tree cell, every configured
    /// column's value, and the read-only nested component rows beneath.
    fn row_for(&self, state: &EngineState, group: &Group) -> RowNode {
        let mut cells: HashMap<String, Value> = HashMap::new();
        let label = if self.packed {
            group.part_name.clone()
        } else {
            format!("{} ({})", group.part_name, group.key)
        };
        cells.insert(ITEM_KEY.to_string(), Value::String(label));
        cells.insert(VISIBLE_KEY.to_string(), Value::Bool(group.visible));
        cells.insert(FLAGS_KEY.to_string(), Value::Array(badges(group)));
        // Quantity is DERIVED — the size of the roll-up — and never stored.
        cells.insert(
            QUANTITY_KEY.to_string(),
            Value::from(group.ids.len() as u64),
        );
        // So is PMI: the annotation count of the PART's own document, which a
        // STEP assembly import lifts onto the part rather than onto each
        // instance. Blank at zero — a column of "0"s reads as noise, and the
        // question this answers is "which parts carry PMI".
        let pmi = state.part_pmi_count(&group.part_name);
        if pmi > 0 {
            cells.insert(PMI_KEY.to_string(), Value::from(pmi as u64));
        }

        // The part's record WITH its derived mass properties (computed from
        // the part's geometry and density — never an occurrence's).
        let (part_attributes, mass) = self
            .mass_records
            .get(&group.part_name)
            .cloned()
            .unwrap_or_else(|| state.part_bom_record_cached(&group.part_name));
        for column in &self.parsed.columns {
            let key = column.key();
            if key == QUANTITY_KEY || key == PMI_KEY || key == MF_QTY_KEY {
                continue;
            }
            if self.plm_mode {
                if let Some(field)=self.configuration.field(&key) {
                    if let Some(target)=field.edit.as_ref().filter(|target|target.resource=="part") {
                        if let Some((source_key,_))=state.part_source(&group.part_name){
                            if let Some(snapshot)=self.configuration.snapshot(&source_key){if let Some(value)=snapshot["record"].get(&target.key){cells.insert(key.clone(),value.clone());}}
                        }
                        continue;
                    }
                    if field.scope=="part" {
                        if let Some((source_key,_))=state.part_source(&group.part_name){
                            if let Some(snapshot)=self.configuration.snapshot(&source_key){
                                if snapshot["part_type"].as_str()==field.part_type.as_deref(){if let Some(value)=snapshot["attributes"].get(&field.key){cells.insert(key.clone(),value.clone());}}
                            }
                        }
                        continue;
                    }
                    if field.id=="builtin.total"{cells.insert(key.clone(),Value::from(group.ids.len() as u64));continue;}
                }
            }
            let source = match column.scope {
                Scope::Part => &part_attributes,
                Scope::Occurrence => &group.attributes,
            };
            if key == MASS_KEY || key == VOLUME_KEY {
                let text = source
                    .get(&column.field)
                    .and_then(|value| {
                        brep_render::engine_state::part_mass::format_derived(&column.field, value)
                    })
                    .or_else(|| mass.status.note().filter(|_| key == MASS_KEY));
                if let Some(text) = text {
                    cells.insert(key, Value::String(text));
                }
                continue;
            }
            if let Some(value) = source.get(&column.field) {
                cells.insert(key, value.clone());
            }
        }

        RowNode {
            id: group.key.clone(),
            cells,
            editable: true,
            selected: group.selected,
            expanded: !self.collapsed.contains(&group.key),
            actions: actions_for(state, group),
            // Nested lines are built by the caller (`nested::rows`), at FULL
            // depth: a sub-assembly inside a sub-assembly is a real thing in
            // the model and the list has to be able to show it.
            children: Vec::new(),
            locked: HashMap::new(),
        }
    }

    /// Route one cell edit on a NESTED line ([`nested`]).
    fn apply_nested_edit(
        &mut self,
        state: &mut EngineState,
        store: &dyn ModelStore,
        line: &nested::NestedLine,
        edit: &CellEdit,
        outcome: &mut BomOutcome,
    ) {
        if edit.column == VISIBLE_KEY {
            let visible = edit.value.as_bool().unwrap_or(true);
            let members: Vec<String> = state
                .scene
                .solids()
                .iter()
                .filter(|s| line.paths.iter().any(|p| s.name.starts_with(&format!("{p}:"))))
                .map(|s| s.name.clone())
                .collect();
            state.set_visible_many(&members, visible);
            return;
        }
        let Some(column) = self.parsed.columns.iter().find(|c| c.key() == edit.column).cloned() else {
            return;
        };
        if column.scope == Scope::Part && line.paths.first() == self.work_path.as_ref() {
            outcome.work_part_attribute = Some((column.field.clone(), edit.value.clone()));
            return;
        }
        if column.scope == Scope::Part && self.queue_nested_plm_edit(state, store, line, &column, edit) {
            return;
        }
        if let Err(error) = nested::apply_edit(state, line, &column, edit.value.clone()) {
            state.push_notice(format!("BOM: {error}"));
        }
    }

    /// A part attribute of a NESTED line placed from a PLM revision: the
    /// same PATCH a top-level line sends, and every copy of the definition
    /// takes the value once the server accepts it. `false` when the part is
    /// not the PLM's (the edit is the document's own).
    fn queue_nested_plm_edit(
        &mut self,
        state: &mut EngineState,
        store: &dyn ModelStore,
        line: &nested::NestedLine,
        column: &bom_columns::BomColumn,
        edit: &CellEdit,
    ) -> bool {
        let Some(key) = line.part_source.as_deref() else { return false };
        let (Some((part, rev)), Some(client)) = (crate::plm::bom::revision_of_document(key), store.plm_client()) else {
            return false;
        };
        let source = Some(key);
        if self.plm_mode {
            if let Some(field) = self.configuration.field(&column.key()).cloned() {
                if !field.editable {
                    return true;
                }
                if let Some(target) = field.edit.as_ref().filter(|target| target.resource == "part") {
                    self.plm.queue_part_record_patch(&client, &part, &line.part_name, &target.key, &field.cad_field, edit.value.clone());
                    self.plm.nest_last(&line.part_names, source);
                    return true;
                }
                if field.scope == "part" {
                    if self.configuration.snapshot(key).is_some_and(|s| s["part_type"].as_str() == field.part_type.as_deref()) {
                        self.plm.queue_revision_patch(&client, &part, &rev, &line.part_name, &field.key, edit.value.clone());
                        self.plm.nest_last(&line.part_names, source);
                    }
                    return true;
                }
            }
        }
        if PLM_PART_FIELDS.iter().any(|f| column.field.eq_ignore_ascii_case(f)) {
            state.push_notice(format!(
                "BOM: {}'s {} is the PLM's; it is not edited here",
                line.part_name,
                column.field.replace('_', " ").to_lowercase()
            ));
            return true;
        }
        self.plm.queue_patch(&client, &part, &line.part_name, &column.field, edit.value.clone());
        self.plm.nest_last(&line.part_names, source);
        true
    }

    /// Route ONE cell edit to its store. The column's scope decides which:
    /// occurrence fields fan out across the group's ACOMPs in one undo step,
    /// part fields go to every copy of the part document; its file is
    /// written by the assembly's Save.
    fn apply_edit(
        &mut self,
        state: &mut EngineState,
        store: &dyn ModelStore,
        groups: &[Group],
        edit: &CellEdit,
    ) {
        let Some(group) = groups.iter().find(|group| group.key == edit.row_id) else {
            return; // a nested sub-assembly row — read-only, nothing to write
        };
        let Some(column) = self
            .parsed
            .columns
            .iter()
            .find(|column| column.key() == edit.column)
        else {
            return;
        };
        if self.plm_mode {
            if let Some(field)=self.configuration.field(&column.key()).cloned(){
                if !field.editable {return;}
                if let Some(client)=store.plm_client(){
                    if let Some(target)=field.edit.as_ref().filter(|target|target.resource=="part") {
                        if let Some((key,_))=state.part_source(&group.part_name){if let Some((part,_))=crate::plm::bom::revision_of_document(&key){self.plm.queue_part_record_patch(&client,&part,&group.part_name,&target.key,&field.cad_field,edit.value.clone());return;}}
                    }
                    if field.scope=="part"{
                        if let Some((key,_))=state.part_source(&group.part_name){
                            if let Some((part,rev))=crate::plm::bom::revision_of_document(&key){
                                if self.configuration.snapshot(&key).is_some_and(|s|s["part_type"].as_str()==field.part_type.as_deref()){
                                    self.plm.queue_revision_patch(&client,&part,&rev,&group.part_name,&field.key,edit.value.clone());
                                }
                                return;
                            }
                        }
                    }else if field.scope=="occurrence"{
                        if let Some(owner)=&self.owner_key{
                            if group.ids.iter().all(|id|self.configuration.occurrence(owner,id).is_some()){
                                if let Some((part,rev))=crate::plm::bom::revision_of_document(owner){self.plm.queue_occurrence_patch(&client,&part,&rev,&group.ids,&field.cad_field,edit.value.clone(),true);return;}
                            }
                        }
                    }
                }
            }
        }
        match column.scope {
            Scope::Occurrence => {
                // The fan-out: EVERY occurrence the packed row rolls up, as
                // ONE undo step.
                if let Err(error) =
                    state.set_occurrence_attribute(&group.ids, &column.field, edit.value.clone())
                {
                    state.push_notice(format!("BOM: {error}"));
                }
            }
            Scope::Part => {
                // The part's `sourceKey` (empty for an embedded-only part).
                let target = state.part_source(&group.part_name).and_then(|(key, sig)| {
                    (!key.is_empty()).then_some((key, sig))
                });
                // A part that came from the PLM: its fields are the server's
                // (D11). The edit is a PATCH of that part and changes nothing
                // here until the server accepts it.
                let plm_part = target.as_ref().and_then(|(key, _)| crate::plm::bom::revision_of_document(key));
                if let (Some((part_id, _)), Some(client)) = (plm_part, store.plm_client()) {
                    if PLM_PART_FIELDS.iter().any(|f| column.field.eq_ignore_ascii_case(f)) {
                        state.push_notice(format!(
                            "BOM: {}'s {} is the PLM's; it is not edited here",
                            group.part_name,
                            column.field.replace('_', " ").to_lowercase()
                        ));
                        return;
                    }
                    self.plm.queue_patch(&client, &part_id, &group.part_name, &column.field, edit.value.clone());
                    return;
                }
                // A part with a document of its own: every copy of it in the
                // assembly (any depth) takes the attribute, and the assembly's
                // Save writes it to the part's file (`document::owned_save`) —
                // not now, so an undo before Save leaves the file alone.
                if let Some((key, _)) = target.as_ref() {
                    let result = state
                        .part_document_json(&group.part_name)
                        .and_then(|text| serde_json::from_str::<Value>(&text).ok())
                        .ok_or_else(|| format!("part '{}': malformed document", group.part_name))
                        .and_then(|mut document| {
                            nested::write_record(&mut document, brep_render::engine_state::PART_ATTRIBUTES, &column.field, edit.value.clone());
                            nested::apply_definition(state, std::slice::from_ref(&group.part_name), Some(key.as_str()), &document)
                        });
                    if let Err(error) = result {
                        state.push_notice(format!("BOM: {error}"));
                    }
                    return;
                }
                if let Err(error) =
                    state.set_part_attribute(&group.part_name, &column.field, edit.value.clone())
                {
                    state.push_notice(format!("BOM: {error}"));
                }
            }
        }
    }

    /// The `__brepPlmBom` state (S6).
    fn publish_plm(&self, available: bool) {
        crate::automation::registry::publish(
            "__brepPlmBom",
            "the BOM panel's PLM view: {available, active, flat, loading, error, number, revision, lines:[server lines], totals, unpriced, warnings, document:[the document's lines in the same terms], documentRefused, differences, pendingEdits, lastEdit}",
            &self.plm.state_json(available).to_string(),
        );
    }

    /// The published widget hit-rects for the headed verifier.
    pub fn hits_json(&self) -> String {
        crate::automation::hit_rects::hits_json(&self.hits)
    }

    /// Drop the published rects: the dock calls this for a pane it did not
    /// draw this frame (`DockState::ui`), whose widgets are not on screen.
    pub fn clear_hits(&mut self) {
        self.hits.clear();
        // This panel publishes its rects from `show`, which did not run.
        if crate::automation::registry::enabled() {
            self.publish_hits();
        }
    }

    fn publish_hits(&self) {
        crate::automation::registry::publish("__brepBomHit", "BOM widget rects (BOM:, cell:, bom:spot-point-sets, bom:spot-points-* and bom:gusset-pair*)", &self.hits_json());
    }
}

/// The row menu for one group: THE shared component menu
/// ([`component_actions::component_menu`]) for the placements the row stands
/// for — the same entries, availability and reasons the context bar and the
/// viewport's right-click menu show. A packed row standing for several
/// placements refuses the per-instance entries (Move, Delete: acting on "the
/// first" of four is a trap) and keeps Fix/Unfix live across the row, one undo
/// step (owner 2026-11-05).
///
/// Built from the facts the row already has (the shared projection's fixed
/// flags, the row's visibility): never `component_info`, which walks every
/// scene solid with a history scan each, once per row per frame.
fn actions_for(state: &EngineState, group: &Group) -> Vec<RowAction> {
    if group.ids.is_empty() {
        return Vec::new();
    }
    let components = state.assembly_components();
    let fixed = group
        .ids
        .iter()
        .map(|id| {
            components
                .iter()
                .find(|component| &component.id == id)
                .map(|component| component.fixed)
                .ok_or_else(|| format!("'{id}' is not an assembly component"))
        })
        .collect();
    // An embedded-only part (no `sourceKey`) has no document to open.
    let embedded = !state.part_source(&group.part_name).is_some_and(|(key, _)| !key.is_empty());
    crate::panels::component_actions::component_menu(&crate::panels::component_actions::MenuSubject {
        ids: group.ids.clone(),
        embedded,
        fixed,
        visible: group.visible,
    })
}

/// A wire line's row id: `wire:` and the harness connection id, so it can
/// never collide with a component group (`pack:…`) or an ACOMP id.
fn wire_row_key(line: &WireBomLine) -> String {
    format!("wire:{}", line.id)
}

/// Fill every NESTED line's `part.Mass` / `part.Volume` cell from its
/// occurrence chain's live mass (see [`EngineState::chain_mass_cached`]).
fn nested_mass_cells(
    rows: &mut [RowNode],
    lines: &HashMap<String, nested::NestedLine>,
    state: &EngineState,
) {
    for row in rows {
        if let Some(chain) = lines.get(&row.id).and_then(|line| line.paths.first()) {
            let report = state.chain_mass_cached(chain);
            row.cells.remove(MASS_KEY);
            row.cells.remove(VOLUME_KEY);
            let mass = report
                .mass_kg
                .map(brep_render::engine_state::part_mass::format_mass_kg)
                .or_else(|| report.status.note());
            if let Some(text) = mass {
                row.cells.insert(MASS_KEY.to_string(), Value::String(text));
            }
            if let Some(volume) = report.volume_mm3 {
                row.cells.insert(
                    VOLUME_KEY.to_string(),
                    Value::String(brep_render::engine_state::part_mass::format_volume_mm3(volume)),
                );
            }
        }
        nested_mass_cells(&mut row.children, lines, state);
    }
}

/// One harness wire as its own BOM line (see the module doc's "Wire lines").
/// Read-only: the wire's data is the Wire Harness panel's to edit.
fn wire_row(line: &WireBomLine) -> RowNode {
    let mut cells: HashMap<String, Value> = HashMap::new();
    cells.insert(ITEM_KEY.to_string(), Value::String(line.connection_id.clone()));
    cells.insert(QUANTITY_KEY.to_string(), Value::from(1_u64));
    if !line.stock_part_number.is_empty() {
        cells.insert("part.Part_Number".to_string(), Value::String(line.stock_part_number.clone()));
    }
    let mut flags = Vec::new();
    match line.mf_qty {
        // Three decimals: a micrometre in millimetre models, and no float
        // noise in a cell a person reads off.
        Some(qty) => {
            cells.insert(MF_QTY_KEY.to_string(), Value::from((qty * 1000.0).round() / 1000.0));
        }
        None => {
            cells.insert(MF_QTY_KEY.to_string(), Value::String(line.state.describe()));
            flags.push(serde_json::json!({
                "glyph": "\u{25CF}",
                "color": color_hex(assembly_components::OUTDATED_AMBER),
                "tooltip": format!("No cut length: {}", line.state.explain()),
            }));
        }
    }
    cells.insert(FLAGS_KEY.to_string(), Value::Array(flags));
    RowNode {
        id: wire_row_key(line),
        cells,
        editable: false,
        selected: false,
        expanded: false,
        actions: Vec::new(),
        children: Vec::new(),
        locked: HashMap::new(),
    }
}

/// Every key the tree can place in `collapsed`: each group row that has nested
/// components, and every nested chain node beneath it that has children of its
/// own. Collapse-all writes exactly this set.
fn collapsible_keys(groups: &[Group]) -> HashSet<String> {
    /// Does this node own a nested COMPONENT anywhere below it? Bodies do not
    /// count — they are not drawn, so a node holding only bodies has nothing to
    /// collapse and must not claim a key.
    fn owns_component(nodes: &[ChainNode]) -> bool {
        nodes
            .iter()
            .any(|node| node.is_component())
    }
    fn walk(parent: &str, nodes: &[ChainNode], out: &mut HashSet<String>) {
        for node in nodes
            .iter()
            .filter(|node| node.is_component())
        {
            let id = format!("{parent}:{}", node.label);
            if owns_component(&node.children) {
                out.insert(id.clone());
            }
            walk(&id, &node.children, out);
        }
    }
    let mut out = HashSet::new();
    for group in groups {
        if owns_component(&group.children) {
            out.insert(group.key.clone());
        }
        walk(&group.key, &group.children, &mut out);
    }
    out
}

/// The row's status glyphs: grounded, outdated, and the worst constraint
/// status referencing it. Colour carries the meaning for the last two, which is
/// why these are badges rather than text.
fn badges(group: &Group) -> Vec<Value> {
    let mut out = Vec::new();
    if group.fixed {
        out.push(serde_json::json!({
            "glyph": assembly_components::FIXED_GLYPH,
            "tooltip": "Grounded — unfix it before moving it",
        }));
    }
    if group.outdated {
        out.push(serde_json::json!({
            "glyph": assembly_components::OUTDATED_GLYPH,
            "color": color_hex(assembly_components::OUTDATED_AMBER),
            "tooltip": "Source changed — click to update all outdated components from their saved models",
            "action": "update-components",
        }));
    }
    if let Some((turns, slides)) = group.freedom.filter(|&free| freedom_total(Some(free)) > 0) {
        out.push(serde_json::json!({
            "glyph": assembly_components::UNDER_DEFINED_GLYPH,
            "tooltip": freedom_words(turns, slides),
        }));
    }
    // Set on the eCAD part (its inspector), and read from it: the exports
    // leave the part out of the quantity, or count it on a DNP row.
    if group.fitting.exclude_from_bom {
        out.push(serde_json::json!({
            "glyph": "\u{2298}",
            "tooltip": "Excluded from the bill of materials (set on its eCAD part); the exports leave it out",
        }));
    } else if group.fitting.do_not_populate {
        out.push(serde_json::json!({
            "glyph": "DNP",
            "tooltip": "Do not populate (set on its eCAD part); the exports count it on a DNP row",
        }));
    }
    if let Some(status) = &group.status {
        out.push(serde_json::json!({
            "glyph": "\u{25CF}",
            "color": brep_render::assembly_status::status_color_hex(status),
            "tooltip": format!("Constraint status: {status}"),
        }));
    }
    out
}

/// Turns plus slides; `None` (fixed or not analysed) is 0.
fn freedom_total(freedom: Option<(usize, usize)>) -> usize {
    freedom.map_or(0, |(turns, slides)| turns + slides)
}

/// The under-defined badge's tooltip: what the mates still leave free.
pub(crate) fn freedom_words(turns: usize, slides: usize) -> String {
    let plural = |count: usize, one: &str, many: &str| match count {
        0 => None,
        1 => Some(format!("1 {one}")),
        n => Some(format!("{n} {many}")),
    };
    let parts: Vec<String> = [plural(turns, "turn", "turns"), plural(slides, "slide", "slides")].into_iter().flatten().collect();
    format!("Under-defined: the mates leave {} free", parts.join(" and "))
}

/// `Color32` → the `#rrggbb` the widget's badge cell parses. (Constraint
/// statuses have their own [`brep_render::assembly_status::status_color_hex`];
/// this is for the badge colours the app owns.)
fn color_hex(color: egui::Color32) -> String {
    crate::color::rgb_to_hex([color.r(), color.g(), color.b()])
}


/// Is `candidate` a worse constraint status than `current`? Uses the ONE status
/// map's severity ordering, so a rolled-up row shows the worst of what it
/// stands for rather than whichever placement happened to be first.
fn worse_status(current: Option<&str>, candidate: Option<&str>) -> bool {
    let Some(candidate) = candidate else {
        return false;
    };
    match current {
        None => true,
        Some(current) => {
            brep_render::assembly_status::status_severity(candidate)
                > brep_render::assembly_status::status_severity(current)
        }
    }
}

/// One BOM row's occurrences: the whole group in the packed view, exactly one
/// in the unpacked view.
struct Group {
    /// The row id. In the packed view this is a synthetic group key; in the
    /// unpacked view it is the ACOMP id itself.
    key: String,
    part_name: String,
    /// Every ACOMP this row stands for — what a packed edit fans out across.
    ids: Vec<String>,
    /// The occurrence attributes shared by the whole group (identical by
    /// construction — that is what made them one group).
    attributes: Value,
    selected: bool,
    /// Rolled up across the group: grounded only when EVERY placement is.
    fixed: bool,
    outdated: bool,
    /// Worst status across the group's placements.
    status: Option<String>,
    /// The freest placement's `(turns, slides)` (see `ComponentRow::freedom`).
    freedom: Option<(usize, usize)>,
    /// Visible only when EVERY member solid of every placement is.
    visible: bool,
    /// Every member solid the row stands for — what the toggle writes to.
    solids: Vec<String>,
    children: Vec<ChainNode>,
    /// Alike across the group: a part not fitted, or left out of the bill
    /// of materials, never rolls up with one that is.
    fitting: brep_ecad_core::Fitting,
}

/// Flatten the engine's component projection into occurrences.
///
/// The per-component truth (fixed, outdated, constraint-status rollup,
/// visibility, the nested chain) comes from the SHARED projection in
/// [`assembly_components`] — the same rows the headed verifiers read as
/// `__brepAssemblyTree`. The BOM adds only what is its own: the attribute
/// records it edits.
fn occurrences_from(state: &mut EngineState, rows: &[ComponentRow]) -> Vec<Occurrence> {
    // ONE pass over the history for every component's attributes, not one
    // `index_of` scan per row.
    let mut attributes = state.occurrence_attributes_all();
    let fitting = state.occurrence_fitting();
    rows.iter()
        .map(|row| Occurrence {
            attributes: attributes
                .remove(&row.id)
                .unwrap_or_else(|| Value::Object(serde_json::Map::new())),
            selected: row.selected,
            fixed: row.fixed,
            outdated: row.outdated,
            status: row.rollup_status.clone(),
            freedom: row.freedom,
            visible: row.visible,
            solids: row.solids.clone(),
            children: row.children.clone(),
            fitting: fitting.get(&row.id).copied().unwrap_or_default(),
            part_name: row.part_name.clone(),
            id: row.id.clone(),
        })
        .collect()
}

/// Group occurrences into BOM rows.
///
/// PACKED rolls up by `(part name, EVERY occurrence field)` — the owner's rule:
/// occurrences that differ in ANY occurrence field stay separate rows, because
/// a rolled-up row would have to show one of two different values and an edit
/// to it would silently overwrite the other. UNPACKED is one row each.
///
/// Group order follows first appearance, which is the engine's deterministic
/// id order, so the table is stable frame to frame before any sort.
fn group(occurrences: &[Occurrence], packed: bool, fields: &[String]) -> Vec<Group> {
    if !packed {
        return occurrences
            .iter()
            .map(|occurrence| Group {
                key: occurrence.id.clone(),
                part_name: occurrence.part_name.clone(),
                ids: vec![occurrence.id.clone()],
                attributes: occurrence.attributes.clone(),
                selected: occurrence.selected,
                fixed: occurrence.fixed,
                outdated: occurrence.outdated,
                status: occurrence.status.clone(),
                freedom: occurrence.freedom,
                visible: occurrence.visible,
                solids: occurrence.solids.clone(),
                children: occurrence.children.clone(),
                fitting: occurrence.fitting,
            })
            .collect();
    }
    let mut order: Vec<String> = Vec::new();
    let mut groups: HashMap<String, Group> = HashMap::new();
    for occurrence in occurrences {
        let key = format!(
            "{}\u{1}{}\u{1}{}{}",
            occurrence.part_name,
            canonical_over(&occurrence.attributes, fields),
            u8::from(occurrence.fitting.exclude_from_bom),
            u8::from(occurrence.fitting.do_not_populate)
        );
        match groups.get_mut(&key) {
            Some(group) => {
                group.ids.push(occurrence.id.clone());
                group.selected |= occurrence.selected;
                // A rolled-up row states what is true of EVERY placement it
                // stands for: grounded only if all are, visible only if all
                // are. Anything else would let one row claim a state a
                // placement behind it does not have.
                group.fixed &= occurrence.fixed;
                group.visible &= occurrence.visible;
                group.outdated |= occurrence.outdated;
                group.solids.extend(occurrence.solids.iter().cloned());
                if freedom_total(occurrence.freedom) > freedom_total(group.freedom) {
                    group.freedom = occurrence.freedom;
                }
                if worse_status(group.status.as_deref(), occurrence.status.as_deref()) {
                    group.status = occurrence.status.clone();
                }
                for child in &occurrence.children {
                    if !group.children.iter().any(|kept| kept == child) {
                        group.children.push(child.clone());
                    }
                }
            }
            None => {
                order.push(key.clone());
                groups.insert(
                    key,
                    Group {
                        key: String::new(), // filled below, from the group order
                        part_name: occurrence.part_name.clone(),
                        ids: vec![occurrence.id.clone()],
                        attributes: occurrence.attributes.clone(),
                        selected: occurrence.selected,
                        fixed: occurrence.fixed,
                        outdated: occurrence.outdated,
                        status: occurrence.status.clone(),
                        freedom: occurrence.freedom,
                        visible: occurrence.visible,
                        solids: occurrence.solids.clone(),
                        children: occurrence.children.clone(),
                        fitting: occurrence.fitting,
                    },
                );
            }
        }
    }
    order
        .into_iter()
        .filter_map(|key| groups.remove(&key))
        .map(|mut group| {
            // The row id must be STABLE across frames (it keys collapse state
            // and every out-value) but must not be a raw attribute dump. The
            // first ACOMP of the group is both — deterministic, because the
            // projection is in id order.
            group.key = format!(
                "pack:{}",
                group.ids.first().cloned().unwrap_or_default()
            );
            group
        })
        .collect()
}

/// The packing key's value half: the named fields, in the given order, with a
/// missing field spelled explicitly. Order comes from the column arrangement
/// rather than the record, so two placements whose attributes were WRITTEN in a
/// different order still key the same. (serde_json runs with `preserve_order`
/// in this workspace, so a naive `to_string` of the record would not.)
fn canonical_over(attributes: &Value, fields: &[String]) -> String {
    fields
        .iter()
        .map(|field| {
            let value = attributes
                .get(field)
                .map(Value::to_string)
                .unwrap_or_default();
            format!("{field}={value}")
        })
        .collect::<Vec<_>>()
        .join("\u{2}")
}


/// The part fields that ARE the PLM's for a component placed from a PLM
/// revision: shown from the store index the session holds, never edited here.
pub(crate) const PLM_PART_FIELDS: [&str; 3] = ["Part_Number", "Revision", "Lifecycle_State"];

/// A component placed from a PLM revision reads its part number, revision and
/// lifecycle from the PLM (the store index the session already holds, kept
/// current by the change feed; no request per row), so the Document view
/// reads as the PLM view does. Any other component keeps its document's own.
fn plm_cells(row: &mut RowNode, state: &EngineState, store: &dyn ModelStore, part_name: &str) {
    let Some(entry) = plm_entry(state, store, part_name) else { return };
    for (field, value) in [
        ("Part_Number", entry.part_number.clone()),
        ("Revision", entry.revision_label.clone()),
        ("Lifecycle_State", entry.lifecycle.clone()),
    ] {
        row.cells.insert(format!("part.{field}"), Value::String(value));
    }
    // A revision no longer current: marked here (from the index, no request);
    // the PLM pane names the current release and, where the assembly may
    // change, offers the update (`panels::plm_import::SupersededCheck`).
    if crate::plm::superseded::is_superseded(&entry.lifecycle) {
        let badge = serde_json::json!({
            "glyph": assembly_components::OUTDATED_GLYPH,
            "color": color_hex(assembly_components::OUTDATED_AMBER),
            "tooltip": format!("PLM: rev {} is {} — see the PLM pane for the current revision", entry.revision_label, entry.lifecycle),
            "kind": "superseded",
        });
        match row.cells.get_mut(FLAGS_KEY).and_then(Value::as_array_mut) {
            Some(flags) => flags.push(badge),
            None => {
                row.cells.insert(FLAGS_KEY.to_string(), Value::Array(vec![badge]));
            }
        }
    }
}

/// The store index row of the PLM revision `part_name` was placed from.
fn plm_entry(state: &EngineState, store: &dyn ModelStore, part_name: &str) -> Option<crate::plm::client::IndexEntry> {
    let (key, _) = state.part_source(part_name)?;
    let (part, rev) = crate::plm::bom::revision_of_document(&key)?;
    store.plm_revision(&crate::plm::identity::document_key(&part, &rev))
}

/// The PLM revision the open document is, with the session's client
/// ([`ModelStore::plm_client`]) — `None` off a PLM, or for a document that
/// is no PLM revision.
fn plm_target(store: &dyn ModelStore, document: Option<&str>) -> Option<(std::rc::Rc<crate::plm::client::PlmClient>, String, String)> {
    let connected = matches!(
        store.plm_session().map(|s| s.status),
        Some(crate::plm::connection::Status::Connected { .. })
    );
    if !connected {
        return None;
    }
    let (part, revision) = crate::plm::bom::revision_of_document(document?)?;
    Some((store.plm_client()?, part, revision))
}

/// The hit keys this panel publishes (see `automation::hit_keys`).
pub static HIT_KEYS: &[HitKeyDoc] = &[
    HitKeyDoc { panel: "bom", prefix: "bom:expand-all", meaning: "expand every group", command: None },
    HitKeyDoc { panel: "bom", prefix: "bom:collapse-all", meaning: "collapse every group", command: None },
    HitKeyDoc { panel: "bom", prefix: "bom:update-components", meaning: "update all outdated components from saved sources", command: Some("component_update") },
    HitKeyDoc { panel: "bom", prefix: "badge:", meaning: "an actionable row badge (badge:<row>:update-components)", command: Some("component_update") },
    HitKeyDoc { panel: "bom", prefix: "bom:packed", meaning: "packed view", command: None },
    HitKeyDoc { panel: "bom", prefix: "bom:weld-list", meaning: "open or close the weld schedule", command: None },
    HitKeyDoc { panel: "bom", prefix: "bom:stock-plan", meaning: "open or close the stock plan and save an allocation with bom:stock-plan:save", command: Some("stock_plan_save") },
    HitKeyDoc { panel: "bom", prefix: "bom:weld-row:", meaning: "select a weld by its feature ID in the schedule", command: None },
    HitKeyDoc { panel: "bom", prefix: "bom:bend-schedule", meaning: "open or close the Bend schedule", command: None },
    HitKeyDoc { panel: "bom", prefix: "bom:bend-row:", meaning: "select a solved bend's faces by member id and directed bend number", command: None },
    HitKeyDoc { panel: "bom", prefix: "bom:weld-joints", meaning: "open or close the weld joint tree", command: None },
    HitKeyDoc { panel: "bom", prefix: "bom:weld-joint:", meaning: "select a weld by its feature ID in the joint tree", command: None },
    HitKeyDoc { panel: "bom", prefix: "bom:weld-callout:", meaning: "activate the view and select the linked PMI callout by view and annotation IDs", command: None },
    HitKeyDoc { panel: "bom", prefix: "bom:weld-drawing:", meaning: "open a linked weld callout by sheet, placement and annotation IDs", command: Some("weld_show_drawing") },
    HitKeyDoc { panel: "bom", prefix: "bom:spot-points-attachment-point", meaning: "choose the saved spot to reattach", command: None },
    HitKeyDoc { panel: "bom", prefix: "bom:spot-points-use-face", meaning: "attach the chosen saved spot to the single selected stock face", command: Some("spot_point_reattach") },
    HitKeyDoc { panel: "bom", prefix: "bom:spot-points-export-findings", meaning: "save only the points with findings from the current spot review as CSV", command: Some("doc_export") },
    HitKeyDoc { panel: "bom", prefix: "bom:spot-points-export", meaning: "save the current spot point-set review as CSV", command: Some("doc_export") },
    HitKeyDoc { panel: "bom", prefix: "bom:spot-points-findings-only", meaning: "toggle showing only spots with attachment issues, geometry warnings or limit findings", command: None },
    HitKeyDoc { panel: "bom", prefix: "bom:spot-points-filter-empty", meaning: "the findings filter has no matching spots", command: None },
    HitKeyDoc { panel: "bom", prefix: "bom:spot-points-row:", meaning: "heading of a point included in the current spot review table", command: None },
    HitKeyDoc { panel: "bom", prefix: "bom:spot-points-select-face:", meaning: "select a reviewed point's attached stock face in the viewport", command: Some("select") },
    HitKeyDoc { panel: "bom", prefix: "bom:unpacked", meaning: "unpacked view", command: None },
    HitKeyDoc { panel: "bom", prefix: "bom:weld-clash", meaning: "open the weld-specific exact clash review", command: Some("weld_clash_state") },
    HitKeyDoc { panel: "bom", prefix: "bom:weld-clash:start", meaning: "start a background weld clash check", command: Some("weld_clash_start") },
    HitKeyDoc { panel: "bom", prefix: "bom:weld-clash:cancel", meaning: "cancel a running weld clash check", command: Some("weld_clash_cancel") },
    HitKeyDoc { panel: "bom", prefix: "bom:weld-clash:row:", meaning: "select the reported bodies and show their overlap witness in the viewport", command: None },
    HitKeyDoc { panel: "bom", prefix: "bom:weld-face-batch", meaning: "face and member weld batch controls and preview rows", command: Some("weld_faces_review") },
    HitKeyDoc { panel: "bom", prefix: "bom:weld-face-batch:apply", meaning: "apply checked fitted seams together", command: Some("weld_faces_apply") },
    HitKeyDoc { panel: "bom", prefix: "bom:panel:clip", meaning: "the visible region of the pane", command: None },
    HitKeyDoc { panel: "bom", prefix: "bom:source:", meaning: "the BOM's source, document or plm (only for a PLM revision in a PLM session)", command: None },
    HitKeyDoc { panel: "bom", prefix: "bom:plm:", meaning: "the PLM view: indented, flat, refresh, lines", command: None },
    HitKeyDoc { panel: "bom", prefix: "bom:cut-margin", meaning: "the cut margin added to every harness wire's routed length (MF QTY), shown once the document has a wire; written when the edit ends", command: Some("wire_harness_set_cut_margin") },
    // The row ACTION MENU, `column_tree`'s own keys under this panel's empty
    // prefix. Documented as `BOM:` until 2026-09-13, which matched nothing —
    // `documented` compares case-sensitively and the keys are `menu:` /
    // `menuitem:`. Nothing had caught it because `hit_keys_check` had never run
    // with a row menu OPEN: the entries only exist for the frames the popup is
    // up, and the trigger cell is in the rightmost column, which the shipped
    // column set puts off the pane's edge.
    HitKeyDoc { panel: "bom", prefix: "menu:", meaning: "a row's action-menu trigger cell (menu:<row key>) \u{2014} the rightmost column, so it may need the pane scrolled horizontally; a RIGHT-CLICK anywhere on the row opens the same menu", command: None },
    HitKeyDoc { panel: "bom", prefix: "menuitem:", meaning: "one entry of the OPEN row action menu (menuitem:<row key>:<action>, e.g. toggle-fixed, move, delete, edit-feature, open-part) \u{2014} published only while the menu is up", command: Some("component_set_fixed") },
    HitKeyDoc { panel: "bom", prefix: "cell:", meaning: "a table cell (cell:row:column)", command: Some("bom_set_occurrence_attribute") },
    HitKeyDoc { panel: "bom", prefix: "row:", meaning: "a structure-tree row (row:node key) \u{2014} a click selects its components, a double click activates the Work part", command: Some("component_select") },
    HitKeyDoc { panel: "bom", prefix: "box:", meaning: "a structure-tree row's expander (box:node key)", command: None },
    HitKeyDoc { panel: "bom", prefix: "label:", meaning: "a structure-tree row's name cell (label:node key), the drag handle: dragged onto an Instructions step row, the row's occurrences join that step", command: Some("instructions_add_parts") },
    HitKeyDoc { panel: "bom", prefix: "col:", meaning: "a table column header (col:field) — click to sort", command: None },
    HitKeyDoc { panel: "bom", prefix: "grip:", meaning: "a column's resize grip (grip:field)", command: None },
    HitKeyDoc { panel: "bom", prefix: "freeze:divider", meaning: "the frozen-column divider", command: None },
];
