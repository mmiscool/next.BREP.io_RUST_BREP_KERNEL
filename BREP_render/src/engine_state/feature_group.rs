//! GROUP BY FEATURE (owner 2026-12-07): a solid pick takes every solid of the
//! feature that owns it, and a multiple-solid reference field takes it as one
//! live feature reference (`@feature:<id>`).
//!
//! **Who owns a body.** The feature whose outputs hold it, the LATEST such in
//! the timeline (a later pattern of a pattern owns the earlier one's bodies; a
//! fillet that rewrites a body under its own name owns it from then on). The
//! outputs are the run report's `feature_live_outputs`: what the feature
//! added, and for a pattern its sources first, so a pattern owns its seed.
//! A Pattern or Pattern Component owner selects what its history row selects.

use super::EngineState;

impl EngineState {
    /// The kinds a viewport pick (click, hover, pick list) admits. While Group
    /// by feature is active, outside a picking field and with no held letter,
    /// it is the SOLID under the cursor whatever the Pickable row ticks:
    /// grouping is solids only, so it must not need the row set to Solid
    /// first. COMPONENT promotion is untouched. Otherwise the row's kinds.
    pub(super) fn viewport_pick_kinds(&self) -> Vec<String> {
        if self.group_active() && !self.ref_select_active() && self.filter_override.is_none() {
            return vec!["SOLID".to_string()];
        }
        self.selection_filter.enabled_kinds()
    }

    /// The sticky Group by feature switch (the Pickable row's toggle).
    pub fn group_by_feature(&self) -> bool {
        self.group_by_feature
    }

    pub fn set_group_by_feature(&mut self, on: bool) {
        self.group_by_feature = on;
        self.dirty = true;
    }

    /// Hold G: group by feature for as long as the key is held.
    pub fn set_group_held(&mut self, on: bool) {
        if self.group_held != on {
            self.group_held = on;
            self.dirty = true;
        }
    }

    pub fn group_held(&self) -> bool {
        self.group_held
    }

    /// Whether a solid pick takes its feature's group now (toggle or G held).
    pub fn group_active(&self) -> bool {
        self.group_by_feature || self.group_held
    }

    /// The feature that owns the resident solid `solid`: the latest feature in
    /// the run whose outputs hold it.
    pub fn owning_feature_of_solid(&self, solid: &str) -> Option<String> {
        self.feature_live_outputs
            .iter()
            .rev()
            .find(|(_, names)| names.iter().any(|name| name == solid))
            .map(|(id, _)| id.clone())
    }

    /// The resident solids of `id`'s group, in order: what its history row
    /// selects for a Pattern / Pattern Component, else its current outputs.
    pub fn feature_group_solids(&self, id: &str) -> Vec<String> {
        if let Some(solids) = self.pattern_controlled_solids(id) {
            if !solids.is_empty() {
                return solids;
            }
        }
        let resident: std::collections::HashSet<&str> =
            self.scene.solids().iter().map(|solid| solid.name.as_str()).collect();
        let mut out: Vec<String> = Vec::new();
        if let Some((_, names)) = self.feature_live_outputs.iter().find(|(owner, _)| owner == id) {
            for name in names {
                if resident.contains(name.as_str()) && !out.contains(name) {
                    out.push(name.clone());
                }
            }
        }
        out
    }

    /// The solids a pick of `solid` takes: its group while grouping is on,
    /// else the solid alone.
    pub(crate) fn grouped_solids(&self, solid: &str) -> Vec<String> {
        if self.group_active() {
            if let Some(owner) = self.owning_feature_of_solid(solid) {
                let group = self.feature_group_solids(&owner);
                if group.iter().any(|name| name == solid) {
                    return group;
                }
            }
        }
        vec![solid.to_string()]
    }

    /// The name a solid pick puts into a multiple-solid reference field: the
    /// live reference to its owning feature while grouping is on, else the
    /// solid's own name.
    pub(crate) fn grouped_reference_name(&self, solid: &str) -> String {
        if self.group_active() {
            if let Some(owner) = self.owning_feature_of_solid(solid) {
                return format!("{}{owner}", brep_kernel::FEATURE_REF_PREFIX);
            }
        }
        solid.to_string()
    }

    /// A reference-field entry as the solids it lights: a live feature
    /// reference expands to its group, a name is itself.
    pub(crate) fn reference_entry_solids(&self, name: &str) -> Vec<String> {
        match brep_kernel::feature_ref_id(name) {
            Some(id) => self.feature_group_solids(id),
            None => vec![name.to_string()],
        }
    }
}

/// Whether a field's kind string `field_kind` admits the held letter's `kind`.
pub(crate) fn field_kind_matches(field_kind: &str, kind: &str) -> bool {
    let field_kind = field_kind.to_ascii_uppercase();
    match kind {
        "PLANE" => field_kind == "PLANE" || field_kind == "DATUM",
        "SOLID" => field_kind == "SOLID" || field_kind == "SKETCH",
        other => field_kind == other,
    }
}

