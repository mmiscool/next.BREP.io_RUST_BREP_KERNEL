//! Handles on SELECTION (mobile editing B4): selecting a face or an edge that a
//! feature with dimension handles made or works on shows that feature's
//! handles at once, on a phone and on a desktop alike, and dragging one edits
//! that feature's parameter like the handles a feature's form shows.
//!
//! The engine decides which feature: of the features that CREATED a selected
//! face or edge (`creating_feature`) or NAME it in a reference parameter
//! (`faces`, `edges`, `face`), up to the rolled-to step, the LATEST with
//! handles. A face pushed by a Push Face and made by a Cube shows the Push
//! Face's distance; the cube's sizes are reached by opening the Cube (its
//! history row, or "Edit owning feature"), whose form arms its own handles.
//!
//! Ownership: the selection arms the dimension gizmo only when nothing else
//! has (no feature form open, no component Move, no sketch, no reference
//! pick); while it shows them a bare tap on its ball or an arrowhead selects
//! (`dimension_taps_select`) and only a drag edits; and
//! takes back only what it armed. Any other arm (a form opening) takes the
//! gizmo over (`arm_dimension` clears the selection's claim); when that one is
//! disarmed, the selection's handles come back on the next sync.
use super::*;
use brep_kernel::reference_names;

impl EngineState {
    /// The feature whose handles the current selection shows, if any (see the
    /// module notes): the latest, up to the rolled-to step, of the features
    /// that made or reference a selected face or edge and have dimension
    /// handles. `None` with no face or edge selected.
    pub fn selection_handle_feature(&self) -> Option<String> {
        let names: Vec<&String> = self.emphasis.selected_faces.iter().chain(self.emphasis.selected_edges.iter()).collect();
        if names.is_empty() {
            return None;
        }
        let last = self.history.rollback();
        // Every feature that made or references a selected name, newest first;
        // the first of them with handles.
        let mut candidates: Vec<usize> = Vec::new();
        for name in &names {
            if let Some(index) = self.creating_feature(name).and_then(|(id, _)| self.history.index_of(&id)) {
                candidates.push(index);
            }
        }
        for index in 0..self.history.len().min(last + 1) {
            let Some(params) = self.history.feature_params(index) else { continue };
            if ["faces", "edges", "face"].iter().flat_map(|key| reference_names(params.get(*key))).any(|r| names.iter().any(|n| **n == r)) {
                candidates.push(index);
            }
        }
        candidates.sort_unstable();
        candidates.dedup();
        candidates
            .into_iter()
            .rev()
            .filter(|index| *index <= last)
            .filter_map(|index| self.history.feature_id(index))
            .find(|id| !self.feature_dimension_annotations(id).is_empty())
    }

    /// Show the selection's handles ([`Self::selection_handle_feature`]), once
    /// per frame from the host, before input. Arms the dimension gizmo for that
    /// feature when nothing else holds the gizmo; moves it when the selection
    /// moves to another feature; takes it away when the selection no longer
    /// maps to one. Never touches a gizmo it did not arm, and changes nothing
    /// mid-drag, in a sketch or while a reference field picks.
    pub fn sync_selection_handles(&mut self) {
        // The claim holds while the gizmo stays on that feature in either
        // flavour: its origin ball turns the handles into the move gizmo of
        // the same feature, which the selection still owns (and takes away
        // with the selection).
        if let Some(own) = &self.transform_gizmo.selection_armed {
            let held = !matches!(self.transform_gizmo.mode, GizmoMode::None)
                && self.transform_gizmo.feature_id.as_deref() == Some(own.as_str());
            if !held {
                self.transform_gizmo.selection_armed = None;
            }
        }
        if self.transform_gizmo.dimension_dragging || self.transform_gizmo.form_open || self.any_sketch_mode() || self.ref_select_active() {
            return;
        }
        let mut key = String::new();
        for name in self.emphasis.selected_faces.iter().chain(self.emphasis.selected_edges.iter()) {
            key.push_str(name);
            key.push('\n');
        }
        // The document's revision too: a deleted or reshaped feature (one
        // that lost its handles) is looked up again.
        key.push_str(&format!("{}|{}", self.history.rollback(), self.history.revision()));
        if self.transform_gizmo.selection_key.as_deref() != Some(key.as_str()) {
            self.transform_gizmo.selection_feature = self.selection_handle_feature();
            self.transform_gizmo.selection_key = Some(key);
        }
        let want = self.transform_gizmo.selection_feature.clone();
        match (self.transform_gizmo.selection_armed.clone(), want) {
            (Some(own), Some(want)) if own == want => {}
            (Some(_), want) => {
                self.disarm_transform();
                if let Some(want) = want {
                    self.arm_dimension(&want);
                    self.transform_gizmo.selection_armed = Some(want);
                }
            }
            (None, Some(want)) => {
                if self.gizmo_mode() == "none" && !self.component_move_armed() {
                    self.arm_dimension(&want);
                    self.transform_gizmo.selection_armed = Some(want);
                }
            }
            (None, None) => {}
        }
    }

    /// The host's feature FORM is open (or closed): while one is, the form
    /// owns the gizmo (it arms its own feature's handles, or none) and the
    /// selection shows nothing. The history panel says so on each open/close.
    pub fn set_feature_form_open(&mut self, open: bool) {
        self.transform_gizmo.form_open = open;
    }

    /// Whether a bare TAP on the shown handles selects what is under it: true
    /// while the handles are a selection's. Its arrows still edit by a drag,
    /// but the origin ball and an arrowhead do not swallow a tap (seen end-on,
    /// a push's ball and tip stand on the face's middle, and the tap that
    /// reaches for that face, or another, must select it).
    pub fn dimension_taps_select(&self) -> bool {
        self.transform_gizmo.selection_armed.is_some() && matches!(self.transform_gizmo.mode, GizmoMode::Dimension)
    }

    /// The feature whose handles the selection armed, if they are still shown.
    pub fn selection_armed_feature(&self) -> Option<&str> {
        self.transform_gizmo.selection_armed.as_deref()
    }

    /// A handle the SELECTION armed was dragged and let go: its feature's id,
    /// once. A phone's shell opens that feature's form at its one-line peek,
    /// so the edit is visible as an edit of that feature.
    pub fn take_selection_handle_edited(&mut self) -> Option<String> {
        self.transform_gizmo.selection_edited.take()
    }
}

