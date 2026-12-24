use super::*;

// Sketch dimension editing shares geometry with crate::sketch::dimensions.
// Values may be literals or expressions evaluated against the history variables;
// dragged labels store plane-space offsets. Edits resolve the sketch and refresh
// its overlay.
impl EngineState {
    /// The dimension labels for the active sketch (S5): one entry per dimensional
    /// constraint — `[{ id, text, world:[x,y,z], value, valueExpr, mode }]`. `world`
    /// is the label anchor in world space; brep-app projects it via
    /// [`world_to_screen_json`](Self::world_to_screen_json) and draws editable text
    /// there. `[]` when not in sketch mode.
    pub fn sketch_dimension_labels_json(&self) -> String {
        let world_per_pixel = self.camera.world_per_pixel();
        let labels = match self.sketch_edit.as_ref() {
            Some(edit) => edit.session.dimension_labels(world_per_pixel),
            None => return "[]".to_string(),
        };
        let out: Vec<serde_json::Value> = labels
            .into_iter()
            .map(|l| {
                serde_json::json!({
                    "id": l.id,
                    "text": l.text,
                    "world": l.world,
                    "value": l.value,
                    "valueExpr": l.value_expr,
                    "mode": l.mode,
                    "conflicting": l.conflicting,
                })
            })
            .collect();
        serde_json::to_string(&out).unwrap_or_else(|_| "[]".to_string())
    }

    /// The current `{value, valueExpr, mode}` for a dimensional constraint (S5) — the
    /// seed for the inline edit field. `{}` when the constraint is absent / not in
    /// sketch mode. `mode` is `"distance" | "radius" | "diameter" | "angle"`. For a
    /// diameter dim `value` is the DISPLAYED diameter (twice the stored radius), so
    /// the edit field round-trips what the user sees.
    pub fn sketch_dimension_value_json(&self, constraint_id: &serde_json::Value) -> String {
        use crate::sketch::doc::id_key;
        let Some(edit) = self.sketch_edit.as_ref() else {
            return "{}".to_string();
        };
        let key = id_key(constraint_id);
        let Some(c) = edit
            .session
            .doc
            .constraints
            .iter()
            .find(|c| c.raw.get("id").map(id_key) == Some(key.clone()))
        else {
            return "{}".to_string();
        };
        let is_diameter = c.ctype() == Some("⟺")
            && c.raw.get("displayStyle").and_then(serde_json::Value::as_str) == Some("diameter");
        let mode = dimension_mode(c);
        let stored = c
            .raw
            .get("value")
            .and_then(serde_json::Value::as_f64)
            .filter(|v| v.is_finite());
        let display_value = stored.map(|v| if is_diameter { v * 2.0 } else { v });
        let value_expr = c
            .raw
            .get("valueExpr")
            .and_then(serde_json::Value::as_str)
            .filter(|s| !s.is_empty())
            .map(str::to_string);
        serde_json::json!({
            "value": display_value,
            "valueExpr": value_expr,
            "mode": mode,
        })
        .to_string()
    }

    /// Edit a dimensional constraint's value (S5), a port of the previous double-click edit:
    ///
    /// * A PLAIN NUMBER (`^-?\d*\.?\d+$`, optional exponent) → set `value` and REMOVE
    ///   `valueExpr` / `valueExprMode` (a literal dimension).
    /// * Otherwise → an EXPRESSION: set `valueExpr`, evaluate it LIVE against the
    ///   history's `expressions` + `configurator` (the kernel's `eval_expression`).
    ///   On eval success set `value`; on FAILURE keep the old value and return
    ///   `false` (never corrupt the doc). A diameter dim stores half the entered/
    ///   evaluated diameter as the solver radius and tags `valueExprMode:"diameter"`.
    ///
    /// Sets `valueNeedsSetup:false` once a real value lands, re-solves (swallowing
    /// errors), refreshes the overlay + marks dirty. Returns whether the value was
    /// applied. No-op returning `false` when the constraint is absent / not in
    /// sketch mode.
    pub fn sketch_set_dimension_value(
        &mut self,
        constraint_id: &serde_json::Value,
        input: &str,
    ) -> bool {
        use crate::sketch::doc::id_key;

        // Read the LIVE expression environment before borrowing the session mutably.
        let expressions = self.history.expressions();
        let configurator = self.history.configurator();

        let key = id_key(constraint_id);
        let Some(edit) = self.sketch_edit.as_mut() else {
            return false;
        };
        // Locate the constraint + read its diameter mode.
        let is_diameter = {
            let Some(c) = edit
                .session
                .doc
                .constraints
                .iter()
                .find(|c| c.raw.get("id").map(id_key) == Some(key.clone()))
            else {
                return false;
            };
            c.ctype() == Some("⟺")
                && c.raw.get("displayStyle").and_then(serde_json::Value::as_str)
                    == Some("diameter")
        };

        let trimmed = input.trim();
        if trimmed.is_empty() {
            return false;
        }

        // Compute the DISPLAYED number the user typed/meant (a diameter for a
        // diameter dim), plus whether it came from an expression, without mutating.
        let is_plain_number = is_plain_number_literal(trimmed);
        let displayed: f64 = if is_plain_number {
            match trimmed.parse::<f64>() {
                Ok(n) if n.is_finite() => n,
                _ => return false,
            }
        } else {
            match brep_kernel::eval_expression(&expressions, &configurator, trimmed) {
                Ok(n) if n.is_finite() => n,
                // Bad expression: keep the old value, do not corrupt the doc.
                _ => return false,
            }
        };
        // The solver stores a radius for radial dims; a diameter input halves.
        let solver_value = if is_diameter { displayed * 0.5 } else { displayed };

        // A zero/negative radial dimension collapses the circle or arc. Validate
        // evaluated expressions too, before touching the constraint or undo stack.
        let constraint = edit.session.doc.constraints.iter()
            .find(|c| c.raw.get("id").map(id_key) == Some(key.clone()))
            .expect("constraint was located above");
        let controls_radius = constraint.ctype() == Some("⟺")
            && edit.session.doc.geometries.iter().any(|g| {
                matches!(g.geom_type.as_str(), "circle" | "arc")
                    && g.points.len() >= 2
                    && constraint.points().len() == 2
                    && ((constraint.points()[0] == g.points[0] && constraint.points()[1] == g.points[1])
                        || (constraint.points()[0] == g.points[1] && constraint.points()[1] == g.points[0]))
            });
        if (controls_radius || matches!(dimension_mode(constraint), "radius" | "diameter"))
            && solver_value <= 1e-5 {
            return false;
        }

        // Validation passed → the value WILL change; snapshot for undo now (S6a).
        edit.record_undo();

        // Apply to the constraint's raw map.
        {
            let Some(c) = edit
                .session
                .doc
                .constraints
                .iter_mut()
                .find(|c| c.raw.get("id").map(id_key) == Some(key.clone()))
            else {
                return false;
            };
            if is_plain_number {
                c.raw.remove("valueExpr");
                c.raw.remove("valueExprMode");
            } else {
                c.raw.insert(
                    "valueExpr".to_string(),
                    serde_json::Value::String(trimmed.to_string()),
                );
                if is_diameter {
                    c.raw.insert(
                        "valueExprMode".to_string(),
                        serde_json::Value::String("diameter".to_string()),
                    );
                } else {
                    c.raw.remove("valueExprMode");
                }
            }
            c.raw.insert(
                "value".to_string(),
                serde_json::Value::from(solver_value),
            );
            c.raw.insert(
                "valueNeedsSetup".to_string(),
                serde_json::Value::Bool(false),
            );
        }

        self.resolve_active_sketch("set-dimension-value");
        self.refresh_sketch_overlay();
        self.dirty = true;
        true
    }

    /// Drag a dimension label to CSS-pixel `(x, y)` (S5): map the pixel to plane
    /// `(u, v)` (the S2 pixel→plane math), compute the label offset `{du, dv}` =
    /// (label uv) − (the dimension's anchor uv), and store it in `session.dim_offsets`
    /// keyed by the constraint id. Refreshes the overlay (leaders + labels follow the
    /// cursor). No-op when not in sketch mode / the ray misses the plane / the
    /// constraint is not dimensional.
    pub fn sketch_dimension_drag_to(
        &mut self,
        constraint_id: &serde_json::Value,
        x: f64,
        y: f64,
    ) {
        use crate::sketch::doc::id_key;
        let Some((u, v)) = self.sketch_uv_at(x, y) else {
            return;
        };
        let key = id_key(constraint_id);
        let Some(edit) = self.sketch_edit.as_mut() else {
            return;
        };
        let anchor = {
            let Some(c) = edit
                .session
                .doc
                .constraints
                .iter()
                .find(|c| c.raw.get("id").map(id_key) == Some(key.clone()))
            else {
                return;
            };
            crate::sketch::dimensions::dimension_anchor_uv(c, &edit.session.doc)
        };
        let Some(anchor) = anchor else {
            return;
        };
        // Snapshot ONCE on the first move of this drag gesture so the whole drag is a
        // single undo step; the guard resets in `sketch_dimension_drag_end` (S6a).
        if !edit.dim_drag_snapshotted {
            edit.record_undo();
            edit.dim_drag_snapshotted = true;
        }
        edit.session.dim_offsets.insert(
            key,
            serde_json::json!({ "du": u - anchor[0], "dv": v - anchor[1] }),
        );
        self.refresh_sketch_overlay();
        self.dirty = true;
    }
}

/// Whether `s` is a plain numeric literal: an optional
/// sign, digits with an optional decimal (or a leading-dot decimal), and an optional
/// exponent. An expression (anything with a variable / operator) fails this and is
/// evaluated instead.
pub(super) fn is_plain_number_literal(s: &str) -> bool {
    let s = s.trim();
    if s.is_empty() {
        return false;
    }
    let bytes = s.as_bytes();
    let mut i = 0;
    if bytes[i] == b'+' || bytes[i] == b'-' {
        i += 1;
    }
    let mut digits_before = 0;
    while i < bytes.len() && bytes[i].is_ascii_digit() {
        i += 1;
        digits_before += 1;
    }
    let mut digits_after = 0;
    let mut had_dot = false;
    if i < bytes.len() && bytes[i] == b'.' {
        had_dot = true;
        i += 1;
        while i < bytes.len() && bytes[i].is_ascii_digit() {
            i += 1;
            digits_after += 1;
        }
    }
    // A dot must be followed by ≥1 digit (the pattern has no `\d+\.` form), and
    // the mantissa needs at least one digit overall.
    if had_dot && digits_after == 0 {
        return false;
    }
    if digits_before == 0 && digits_after == 0 {
        return false;
    }
    // Optional exponent `e[+-]?digits`.
    if i < bytes.len() && (bytes[i] == b'e' || bytes[i] == b'E') {
        i += 1;
        if i < bytes.len() && (bytes[i] == b'+' || bytes[i] == b'-') {
            i += 1;
        }
        let mut exp_digits = 0;
        while i < bytes.len() && bytes[i].is_ascii_digit() {
            i += 1;
            exp_digits += 1;
        }
        if exp_digits == 0 {
            return false;
        }
    }
    i == bytes.len()
}

/// The display mode string for a dimensional constraint (mirrors the label builder):
/// `"radius" | "diameter"` for a radial `⟺`, `"angle"` for `∠`, else `"distance"`.
fn dimension_mode(c: &crate::sketch::SketchConstraint) -> &'static str {
    match c.ctype() {
        Some("∠") => "angle",
        Some("⟺") => match c.raw.get("displayStyle").and_then(serde_json::Value::as_str) {
            Some("diameter") => "diameter",
            Some("radius") => "radius",
            _ => "distance",
        },
        _ => "distance",
    }
}

// ===========================================================================
// Sketch undo/redo (S6a) — a per-session history SEPARATE from the model-level
// undo. Each discrete mutating op snapshots the visible edit state (doc + dim
// offsets + selection) via `SketchEdit::record_undo` at its start; `sketch_undo`
// / `sketch_redo` walk those snapshots, swapping the current state onto the
// opposite stack. Continuous gestures (point drag, dimension-label drag) snapshot
// ONCE at the gesture start so one Ctrl+Z reverts the whole drag. Restores clear
// transient interaction state (pending draw chain, in-flight drag) that a doc swap
// could invalidate. Kept in ONE appended block so concurrent edits land clean.
// ===========================================================================
impl EngineState {
    /// Undo the last sketch edit (S6a) — pop the undo stack, stash the current state
    /// on redo, restore. Returns whether anything was undone. A no-op (false) when
    /// not in sketch mode or the stack is empty.
    pub fn sketch_undo(&mut self) -> bool {
        self.sketch_undo_redo(true)
    }

    /// Redo the last undone sketch edit (S6a) — the inverse of [`sketch_undo`](Self::sketch_undo).
    /// Returns whether anything was redone.
    pub fn sketch_redo(&mut self) -> bool {
        self.sketch_undo_redo(false)
    }

    /// Whether a sketch undo is available (drives the mode-bar Undo button).
    pub fn sketch_can_undo(&self) -> bool {
        self.sketch_edit
            .as_ref()
            .map_or(false, |edit| !edit.undo_stack.is_empty())
    }

    /// Whether a sketch redo is available (drives the mode-bar Redo button).
    pub fn sketch_can_redo(&self) -> bool {
        self.sketch_edit
            .as_ref()
            .map_or(false, |edit| !edit.redo_stack.is_empty())
    }

    /// End a dimension-label drag gesture (S6a): reset the first-move snapshot guard
    /// so the NEXT drag records its own single undo step. No-op when not in sketch
    /// mode. Called from the viewport when the label drag stops.
    pub fn sketch_dimension_drag_end(&mut self) {
        if let Some(edit) = self.sketch_edit.as_mut() {
            edit.dim_drag_snapshotted = false;
        }
    }

    /// Shared undo/redo core: move one snapshot between the undo and redo stacks
    /// (direction chosen by `undo`) and restore it into the live session, re-solving
    /// (errors swallowed + logged) and refreshing the overlay.
    fn sketch_undo_redo(&mut self, undo: bool) -> bool {
        let acted = {
            let Some(edit) = self.sketch_edit.as_mut() else {
                return false;
            };
            let popped = if undo {
                edit.undo_stack.pop()
            } else {
                edit.redo_stack.pop()
            };
            let Some(snapshot) = popped else {
                return false;
            };
            // Stash the CURRENT state on the opposite stack, then restore the pop.
            let current = edit.snapshot();
            if undo {
                edit.redo_stack.push(current);
            } else {
                edit.undo_stack.push(current);
            }
            edit.session.doc = snapshot.doc;
            edit.session.dim_offsets = snapshot.dim_offsets;
            edit.session.selection.items = snapshot.selection;
            edit.external_refs = snapshot.external_refs;
            edit.point_exprs = snapshot.point_exprs;
            edit.broken = snapshot.broken;
            edit.relink = None;
            edit.sync_broken_marks();
            // Drop transient interaction state a restore can invalidate (an in-flight
            // draw chain / drag / freehand stroke could reference points the snapshot no
            // longer holds).
            edit.pending.clear();
            edit.hover_uv = None;
            edit.drag = None;
            edit.handdraw_stroke.clear();
            edit.dim_drag_snapshotted = false;
            edit.session.selection.hovered = None;
            self.resolve_active_sketch("undo/redo");
            true
        };
        if acted {
            self.refresh_sketch_overlay();
            self.dirty = true;
        }
        acted
    }

    /// A debug dump of a SKETCH feature's document + solved diagnostics (S6a — the
    /// `dumpSketchDiagnostics` button). Uses the LIVE session when that feature is
    /// being edited, else reads the persisted `sketch`/`basis` off the history and
    /// solves a throwaway session. Returns `{ error }` when the feature is absent /
    /// not a sketch / unparseable.
    pub fn sketch_diagnostics_dump_json(&self, feature_id: &str) -> String {
        if let Some(edit) = self.sketch_edit.as_ref() {
            if edit.feature_id == feature_id {
                return sketch_dump_value(feature_id, &edit.session).to_string();
            }
        }
        let Some(index) = self.history.index_of(feature_id) else {
            return serde_json::json!({ "error": format!("no feature '{feature_id}'") })
                .to_string();
        };
        if self.history.feature_type(index).as_deref() != Some("S") {
            return serde_json::json!({ "error": format!("'{feature_id}' is not a sketch") })
                .to_string();
        }
        let persistent = self.history.feature_persistent_data(index);
        let plane = persistent
            .as_ref()
            .and_then(|p| p.get("basis"))
            .map(crate::sketch::PlaneFrame::from_basis_json)
            .unwrap_or_else(crate::sketch::PlaneFrame::xy);
        let doc_value = persistent
            .as_ref()
            .and_then(|p| p.get("sketch"))
            .cloned()
            .unwrap_or_else(|| {
                serde_json::json!({ "points": [], "geometries": [], "constraints": [] })
            });
        let doc: crate::sketch::SketchDoc = match serde_json::from_value(doc_value) {
            Ok(doc) => doc,
            Err(error) => {
                return serde_json::json!({ "error": format!("sketch doc parse: {error}") })
                    .to_string();
            }
        };
        match crate::sketch::SketchSession::new(doc, plane) {
            Ok(session) => sketch_dump_value(feature_id, &session).to_string(),
            Err(error) => serde_json::json!({ "error": error }).to_string(),
        }
    }
}

/// Build the `dumpSketchDiagnostics` payload for one solved session: the sketch doc,
/// its solve diagnostics, the dimension offsets, and per-kind counts.
fn sketch_dump_value(
    feature_id: &str,
    session: &crate::sketch::SketchSession,
) -> serde_json::Value {
    serde_json::json!({
        "featureId": feature_id,
        "sketch": serde_json::to_value(&session.doc).unwrap_or(serde_json::Value::Null),
        "diagnostics": serde_json::to_value(&session.diagnostics)
            .unwrap_or(serde_json::Value::Null),
        "dimOffsets": serde_json::Value::Object(session.dim_offsets.clone()),
        "pointCount": session.doc.points.len(),
        "geometryCount": session.doc.geometries.len(),
        "constraintCount": session.doc.constraints.len(),
    })
}

// ===========================================================================
// Sketch trim tool (S6b) — sampled-polyline intersection split/delete.
//
// A CLICK tool that acts IMMEDIATELY on the geometry under the cursor (no `pending`
// buffer). Routed from the tool state machine (`sketch_tool_place_uv`'s `"trim"`
// arm) and directly callable headless via `sketch_trim_at`. Delegates the geometry
// math to `crate::sketch::trim` (a port of the previous trim-geometry family): sample
// the target, collect its intersections with every other geometry, bracket the
// click, split per type (line/circle/arc/bezier) or delete when unbounded. Owns its
// own undo snapshot — recorded only once a geometry is actually under the cursor,
// and popped when the trim changes nothing (no dead undo step). Kept in ONE appended
// block so concurrent edits to the primary impl land clean.
// ===========================================================================
impl EngineState {
    /// Trim the geometry under CSS-pixel `(x, y)` (S6b): map to plane uv (the S2
    /// pixel→plane math) and trim the geometry there. Returns whether the doc
    /// changed. A no-op returning `false` when not in sketch mode, the ray misses the
    /// plane, or no geometry is under the cursor.
    pub fn sketch_trim_at(&mut self, x: f64, y: f64) -> bool {
        let Some((u, v)) = self.sketch_uv_at(x, y) else {
            return false;
        };
        self.sketch_trim_uv(u, v)
    }

    /// The plane-space trim core (`sketch_trim_at` delegates here; so does the tool
    /// state machine, which already has uv). Picks the nearest geometry within the
    /// grab radius, snapshots undo, trims it (split or delete), re-solves + refreshes.
    /// Returns whether the doc changed; a no-op pops its own undo snapshot so it never
    /// leaves a dead step.
    pub fn sketch_trim_uv(&mut self, u: f64, v: f64) -> bool {
        let radius = self.sketch_pick_radius();
        // Old-trim parity: a trim click on a POINT deletes that point (and any
        // geometry/constraints depending on it), taking priority over curve trim —
        // `pick_entity` returns a point ref when one is under the cursor. Reuse the
        // full selection-delete cleanup (dependent geometry + orphan + constraint
        // pruning) by targeting just this point.
        let point_id = match self.sketch_edit.as_ref() {
            Some(edit) => edit.session.pick_entity(u, v, radius).and_then(|entity_ref| {
                (entity_ref.get("kind").and_then(|k| k.as_str()) == Some("point"))
                    .then(|| entity_ref.get("id").cloned())
                    .flatten()
            }),
            None => return false,
        };
        if let Some(point_id) = point_id {
            if let Some(edit) = self.sketch_edit.as_mut() {
                edit.session.clear_selection();
                edit.session
                    .toggle_selection(serde_json::json!({ "kind": "point", "id": point_id }));
            }
            return self.sketch_delete_selection();
        }

        // Otherwise a trim click targets a CURVE under the cursor.
        let geo_id = match self.sketch_edit.as_ref() {
            Some(edit) => crate::sketch::trim::pick_geometry_id(&edit.session.doc, u, v, radius),
            None => return false,
        };
        let Some(geo_id) = geo_id else {
            return false;
        };
        let Some(edit) = self.sketch_edit.as_mut() else {
            return false;
        };
        if edit.session.doc.geometry(&geo_id).is_some_and(|g| g.extra.contains_key("textFrame") || g.geom_type == "text") { return false; }
        if edit.session.doc.geometry(&geo_id).is_some_and(|g| g.geom_type == "ellipseArc") {
            self.push_notice("Trim does not cut an ellipse arc yet: it is fixed geometry; delete it instead".to_string());
            return false;
        }
        if edit.session.doc.is_reference_geometry_id(&geo_id) {
            if let Some(message) = self.sketch_reference_refusal("geometry", &geo_id) {
                self.push_notice(message);
            }
            return false;
        }
        // A geometry IS under the cursor → this click may mutate the doc; snapshot for
        // undo before it does (S6a). Popped below if the trim changed nothing.
        edit.record_undo();
        let changed = crate::sketch::trim::trim_geometry(&mut edit.session.doc, &geo_id, u, v);
        if !changed {
            edit.undo_stack.pop();
            return false;
        }
        // A trim clears the selection (the trimmed entity is gone) + hover, then
        // re-solves so coordinates + mobility stay fresh (keeping the doc on failure).
        edit.session.clear_selection();
        edit.session.set_hover(None);
        self.resolve_active_sketch("trim");
        self.refresh_sketch_overlay();
        self.dirty = true;
        true
    }
}

// ===========================================================================
// Sketch fillet and chamfer tools: round or cut the corner two lines share.
// ===========================================================================

impl EngineState {
    /// A fillet (`fillet`) or chamfer click at plane coordinates `(u, v)`: the
    /// corner within the grab radius is rounded or cut with the session's
    /// [`crate::sketch::corner::CornerOptions`]. One undo step on success; a
    /// refusal changes nothing, leaves no undo step and records why in
    /// `corner_message`. Returns whether the sketch changed.
    pub fn sketch_corner_uv(&mut self, u: f64, v: f64, fillet: bool) -> bool {
        let radius = self.sketch_pick_radius();
        let corner = match self.sketch_edit.as_ref() {
            Some(edit) => crate::sketch::corner::corner_near(&edit.session.doc, u, v, radius),
            None => return false,
        };
        let Some(corner) = corner else {
            if let Some(edit) = self.sketch_edit.as_mut() {
                edit.session.corner_message = Some("no shared corner here: click the point where two lines meet".to_string());
            }
            self.dirty = true;
            return false;
        };
        self.sketch_corner_at(&corner, fillet)
    }

    /// Round the corner at point `corner` with the fillet radius in the tool's
    /// options. See [`Self::sketch_corner_uv`].
    pub fn sketch_fillet_corner(&mut self, corner: &serde_json::Value, radius: f64) -> Result<(), String> {
        if let Some(edit) = self.sketch_edit.as_mut() {
            edit.session.corner_options.radius = radius;
        }
        self.sketch_corner_at(corner, true).then_some(()).ok_or_else(|| self.sketch_corner_refusal())
    }

    /// The selected sketch points, in selection order (the sketch actions card
    /// offers Fillet whenever there is at least one).
    pub fn sketch_selected_point_ids(&self) -> Vec<serde_json::Value> {
        let Some(edit) = self.sketch_edit.as_ref() else {
            return Vec::new();
        };
        edit.session
            .selection
            .items
            .iter()
            .filter(|r| r.get("kind").and_then(|v| v.as_str()) == Some("point"))
            .filter_map(|r| r.get("id").cloned())
            .collect()
    }

    /// Round every selected corner point with the fillet radius in the tool's
    /// options (the toolbar's or the actions card's Fillet with points selected),
    /// all in ONE undo step. The first corner in selection order carries the one
    /// radius dimension; every other new arc is held equal to it
    /// ([`crate::sketch::corner::fillet_corners`]). Points that are not a corner of
    /// two lines are skipped and named in `corner_message`; when none can be
    /// filleted nothing changes, no undo step is left and the reasons are
    /// returned. Returns how many corners were rounded.
    pub fn sketch_fillet_selected_points(&mut self) -> Result<usize, String> {
        let points = self.sketch_selected_point_ids();
        let Some(edit) = self.sketch_edit.as_mut() else {
            return Err("no sketch is being edited".to_string());
        };
        if points.is_empty() {
            let message = "select one or more corner points (where two lines meet) to fillet".to_string();
            edit.session.corner_message = Some(message.clone());
            self.dirty = true;
            return Err(message);
        }
        edit.record_undo();
        let radius = edit.session.corner_options.radius;
        let (done, refused) = crate::sketch::corner::fillet_corners(&mut edit.session.doc, &points, radius);
        let rounded = done.len();
        let refusals: Vec<String> = refused
            .iter()
            .map(|(point, message)| format!("point {}: {message}", crate::sketch::doc::id_key(point)))
            .collect();
        edit.session.corner_message = (!refusals.is_empty()).then(|| refusals.join("; "));
        self.dirty = true;
        if rounded == 0 {
            edit.undo_stack.pop();
            return Err(edit.session.corner_message.clone().unwrap_or_default());
        }
        edit.session.clear_selection();
        edit.session.set_hover(None);
        self.resolve_active_sketch("fillet");
        self.refresh_sketch_overlay();
        Ok(rounded)
    }

    /// The Fillet command (the toolbar button and the actions card): with points
    /// selected, round them all at once ([`Self::sketch_fillet_selected_points`]),
    /// arming the fillet tool only when some were refused so its options card shows
    /// why; with none selected, arm the click-a-corner tool. Returns how many
    /// corners were rounded.
    pub fn sketch_fillet_command(&mut self) -> usize {
        if self.sketch_selected_point_ids().is_empty() {
            self.sketch_set_tool(Some("fillet"));
            return 0;
        }
        let rounded = self.sketch_fillet_selected_points().unwrap_or(0);
        if rounded == 0 || self.sketch_corner_message().is_some() {
            self.sketch_set_tool(Some("fillet"));
        }
        rounded
    }

    /// Cut the corner at point `corner`; `angle_degrees` sizes it by distance and
    /// angle, `None` equally both ways. See [`Self::sketch_corner_uv`].
    pub fn sketch_chamfer_corner(&mut self, corner: &serde_json::Value, distance: f64, angle_degrees: Option<f64>) -> Result<(), String> {
        if let Some(edit) = self.sketch_edit.as_mut() {
            let options = &mut edit.session.corner_options;
            options.chamfer_distance = distance;
            options.chamfer_by_angle = angle_degrees.is_some();
            if let Some(angle) = angle_degrees {
                options.chamfer_angle_degrees = angle;
            }
        }
        self.sketch_corner_at(corner, false).then_some(()).ok_or_else(|| self.sketch_corner_refusal())
    }

    /// The fillet and chamfer tools' options, while a sketch is being edited.
    pub fn sketch_corner_options(&self) -> Option<crate::sketch::corner::CornerOptions> {
        self.sketch_edit.as_ref().map(|edit| edit.session.corner_options)
    }

    /// Set the fillet and chamfer tools' options (the tool-options panel).
    pub fn set_sketch_corner_options(&mut self, options: crate::sketch::corner::CornerOptions) {
        if let Some(edit) = self.sketch_edit.as_mut() {
            edit.session.corner_options = options;
            self.dirty = true;
        }
    }

    /// Why the last fillet or chamfer click changed nothing, if it did not.
    pub fn sketch_corner_message(&self) -> Option<String> {
        self.sketch_edit.as_ref().and_then(|edit| edit.session.corner_message.clone())
    }

    fn sketch_corner_refusal(&self) -> String {
        self.sketch_edit
            .as_ref()
            .and_then(|edit| edit.session.corner_message.clone())
            .unwrap_or_else(|| "no sketch is being edited".to_string())
    }

    fn sketch_corner_at(&mut self, corner: &serde_json::Value, fillet: bool) -> bool {
        let Some(edit) = self.sketch_edit.as_mut() else {
            return false;
        };
        edit.record_undo();
        let options = edit.session.corner_options;
        let applied = if fillet {
            crate::sketch::corner::fillet_corner(&mut edit.session.doc, corner, options.radius)
        } else {
            crate::sketch::corner::chamfer_corner(&mut edit.session.doc, corner, options.chamfer_size())
        };
        match applied {
            Ok(_) => {
                edit.session.corner_message = None;
                edit.session.clear_selection();
                edit.session.set_hover(None);
                self.resolve_active_sketch(if fillet { "fillet" } else { "chamfer" });
                self.refresh_sketch_overlay();
                self.dirty = true;
                true
            }
            Err(message) => {
                edit.undo_stack.pop();
                edit.session.corner_message = Some(message);
                self.dirty = true;
                false
            }
        }
    }
}

// ===========================================================================
// Sketch pickEdges tool (S6b-2) — link an external solid edge as a reference.
//
// A CLICK tool that acts on the 3D SCENE EDGE under the cursor (NOT a plane uv):
// the pixel is ranked through the modeling picker (`pick_json`), the top EDGE
// candidate's world polyline is fetched from the scene, projected into the active
// sketch plane, classified (straight `line` / fitted `circle`/`arc` / a faithful
// `line`-chain fallback) and materialized as external-reference geometry —
// `{fixed, construction, externalReference}` points, a `⏚` ground each, and the
// construction geometry — via `crate::sketch::external_ref`. A per-session
// `ExternalRef` mapping (keyed by edge name) dedups a re-pick and round-trips
// through `persistentData.externalRefs`. Kept in ONE appended block so concurrent
// edits to the primary impl land clean.
// ===========================================================================
impl EngineState {
    /// The name of the top EDGE candidate under CSS-pixel `(x, y)` (ranked by the
    /// same modeling picker), or `None` when nothing / no edge is there.
    fn sketch_top_edge_name(&self, x: f64, y: f64) -> Option<String> {
        let candidates: serde_json::Value = serde_json::from_str(&self.pick_json(x, y)).ok()?;
        candidates
            .as_array()?
            .iter()
            .find(|c| c.get("kind").and_then(|k| k.as_str()) == Some("EDGE"))
            .and_then(|c| c.get("name").and_then(|n| n.as_str()))
            .filter(|name| !name.is_empty())
            .map(str::to_string)
    }

    /// Link (as a construction reference) the 3D solid edge under CSS-pixel `(x, y)`
    /// into the active sketch (S6b-2). Ranks the pixel through the modeling picker,
    /// takes the top EDGE candidate, and delegates to [`sketch_link_edge`](Self::sketch_link_edge). Returns
    /// whether a link was made / updated. A no-op returning `false` when not in sketch
    /// mode or no scene edge is under the cursor.
    pub fn sketch_pick_edge_at(&mut self, x: f64, y: f64) -> bool {
        if self.sketch_edit.is_none() {
            return false;
        }
        // A Work part's context edge in front is COPIED (it is not the part's
        // to link); an edge of the part's own, nearer or flush, is linked.
        if let Some(context) = self.context_edge_at(x, y) {
            let tolerance = 1e-6 * context.depth.abs().max(1.0) + 1e-4;
            let own_in_front = pick::pick_unoccluded(&self.scene, &self.context_scene, &self.camera, x, y, &self.pick_options())
                .into_iter()
                .find(|candidate| candidate.kind == pick::PickKind::Edge)
                .is_some_and(|own| own.depth <= context.depth + tolerance);
            if !own_in_front {
                return self.sketch_copy_context_edge(&context);
            }
        }
        let Some(edge_name) = self.sketch_top_edge_name(x, y) else {
            return false;
        };
        self.sketch_link_edge(&edge_name)
    }

    /// Link a scene edge by kernel NAME into the active sketch as an external
    /// reference (the headless-testable core `sketch_pick_edge_at` delegates to).
    /// Fetches the edge's world polyline from the scene, projects it into the sketch
    /// plane, classifies + materializes (or updates) the reference, records one undo
    /// snapshot (popped on a no-op), re-solves, and refreshes. Returns whether the doc
    /// changed. A no-op returning `false` when not in sketch mode or the edge is
    /// absent / degenerate.
    pub fn sketch_link_edge(&mut self, edge_name: &str) -> bool {
        // A Relink armed from References takes the picked edge as the broken
        // link's replacement instead of linking it anew.
        if let Some(old) = self.sketch_edit.as_ref().and_then(|edit| edit.relink.clone()) {
            return match self.sketch_relink_reference(&old, edge_name) {
                Ok(()) => {
                    self.sketch_set_tool(None);
                    true
                }
                Err(message) => {
                    self.push_notice(message);
                    false
                }
            };
        }
        // Fetch the world polyline (+ owning solid) from the backdrop scene first —
        // an immutable borrow that must end before mutating the sketch edit.
        let Some(world_poly) = self.scene.edge_polyline_world(edge_name) else {
            return false;
        };
        // A sketch on a curved face reads the edge into the face's chart; an
        // edge off the face's surface is refused, saying why.
        let face_uv = match self.sketch_edit.as_ref().filter(|edit| edit.face_chart) {
            None => None,
            Some(edit) => match edit.face_view.as_deref().map(|view| view.chart_polyline(&world_poly, linked_middle(edit, edge_name))) {
                Some(Ok(uv)) => Some(uv),
                Some(Err(message)) => {
                    self.push_notice_as(NoticeSeverity::Info, message);
                    return false;
                }
                None => {
                    self.push_notice_as(NoticeSeverity::Info, "The face's chart is not ready yet: finish the sketch and open it again to link edges".to_string());
                    return false;
                }
            },
        };
        let solid_name = self
            .scene
            .edge_solid_name(edge_name)
            .unwrap_or_default()
            .to_string();
        let Some(edit) = self.sketch_edit.as_mut() else {
            return false;
        };
        // A scene edge IS under the cursor → this may mutate the doc; snapshot for undo
        // before it does (S6a). Popped below when the link changes nothing.
        edit.record_undo();
        let changed = match &face_uv {
            Some(uv) => crate::sketch::external_ref::link_or_update_uv(&mut edit.session.doc, &mut edit.external_refs, edge_name, &solid_name, uv),
            None => crate::sketch::external_ref::link_or_update(
                &mut edit.session.doc,
                &mut edit.external_refs,
                edge_name,
                &solid_name,
                &world_poly,
                &edit.session.plane,
            ),
        };
        if !changed {
            edit.undo_stack.pop();
            return false;
        }
        self.resolve_active_sketch("pickEdges");
        self.refresh_sketch_overlay();
        self.dirty = true;
        true
    }

    /// Sync the active sketch's edge links with its `projectedEdges` list against
    /// the CURRENT backdrop scene (called on enter):
    ///
    /// - every loaded ref whose edge is present re-projects in place (via
    ///   [`link_or_update`](crate::sketch::external_ref::link_or_update), which
    ///   updates without duplicating) so a linked edge tracks upstream edits;
    /// - every `listed` edge with no ref that the backdrop resolves is linked
    ///   (an entry added in the feature dialog appears in the editor); one the
    ///   backdrop does not resolve is remembered in `listed_unlinked` so Finish
    ///   keeps it listed;
    /// - when `links_listed` (a unified Finish stamped the marker), a ref the
    ///   list no longer names was removed in the dialog and is RELEASED — its
    ///   geometry stays as fixed construction geometry — whether or not its edge
    ///   is present. Before the marker the entries predate the list and are kept.
    ///
    /// A ref whose edge is absent keeps its persisted coordinates: the backdrop
    /// can lag the run on a background runner, so a miss here is never enough to
    /// call a link broken; the last full run's `unresolved` word decides that. Re-solves +
    /// refreshes when anything changed. Returns whether it did. No undo
    /// snapshot (it is part of entering, not a user edit).
    pub(super) fn sketch_sync_external_refs(&mut self, listed: &[String], links_listed: bool) -> bool {
        // Gather the current world polylines without holding a borrow across the
        // mutation.
        let Some(edit) = self.sketch_edit.as_ref() else {
            return false;
        };
        let mut names: Vec<String> = listed.to_vec();
        for r in &edit.external_refs {
            if !names.contains(&r.edge_name) {
                names.push(r.edge_name.clone());
            }
        }
        let mut jobs: Vec<(String, String, Vec<[f64; 3]>)> = Vec::new();
        let mut unlinked: Vec<String> = Vec::new();
        for name in &names {
            match self.scene.edge_polyline_world(name) {
                Some(poly) => {
                    let solid = self.scene.edge_solid_name(name).unwrap_or_default().to_string();
                    jobs.push((name.clone(), solid, poly));
                }
                None => {
                    if listed.contains(name) && !edit.external_refs.iter().any(|r| &r.edge_name == name) {
                        unlinked.push(name.clone());
                    }
                }
            }
        }
        let released: Vec<crate::sketch::ExternalRef> = if links_listed {
            edit.external_refs
                .iter()
                .filter(|r| !listed.contains(&r.edge_name))
                .cloned()
                .collect()
        } else {
            Vec::new()
        };
        let Some(edit) = self.sketch_edit.as_mut() else {
            return false;
        };
        edit.listed_unlinked = unlinked;
        let mut changed = false;
        for r in &released {
            crate::sketch::external_ref::release_ref(&mut edit.session.doc, r);
            edit.external_refs.retain(|live| live.edge_name != r.edge_name);
            changed = true;
        }
        for (edge_name, solid_name, world_poly) in &jobs {
            if released.iter().any(|r| &r.edge_name == edge_name) {
                continue;
            }
            if edit.face_chart {
                // In the face's chart, on the copy the link's points are on. An
                // edge off the face's surface is left as it is: the kernel
                // reports it unresolved.
                let Some(Ok(uv)) = edit.face_view.as_deref().map(|view| view.chart_polyline(world_poly, linked_middle(edit, edge_name))) else {
                    continue;
                };
                changed |= crate::sketch::external_ref::link_or_update_uv(&mut edit.session.doc, &mut edit.external_refs, edge_name, solid_name, &uv);
                continue;
            }
            changed |= crate::sketch::external_ref::link_or_update(
                &mut edit.session.doc,
                &mut edit.external_refs,
                edge_name,
                solid_name,
                world_poly,
                &edit.session.plane,
            );
        }
        if changed {
            self.resolve_active_sketch("external-ref sync");
            self.refresh_sketch_overlay();
            self.dirty = true;
        }
        changed
    }

    /// The number of external-reference edge links in the active sketch (0 when not in
    /// sketch mode) — the `__brepSketch` verifier readout.
    pub fn sketch_external_ref_count(&self) -> usize {
        self.sketch_edit
            .as_ref()
            .map_or(0, |edit| edit.external_refs.len())
    }
}

// ===========================================================================
// Sketch handdraw tool (S6b-3) — freehand stroke → recognized primitive.
//
// A DRAG tool: `sketch_handdraw_begin` snapshots undo + starts a stroke, each
// `sketch_handdraw_move` appends a plane-`(u, v)` sample (throttled to ~2px world so
// dense pointer events don't bloat the stroke), and `sketch_handdraw_end` recognizes
// the stroke into ONE shape (line / circle / arc / bezier fallback via
// `crate::sketch::handdraw`), materializes it (endpoints snap to existing points so a
// stroke drawn onto prior geometry coincides), and re-solves. A too-short / tiny
// stroke is discarded and pops its own undo snapshot so no dead step is left. The raw
// stroke renders live through the `sketch-preview` overlay group. The pixel entry
// points map the cursor to plane uv (the S2 pixel→plane math) and delegate to the
// headless-testable uv cores. Kept in ONE appended block so concurrent edits to the
// primary impl land clean.
// ===========================================================================
impl EngineState {
    /// Begin a freehand stroke at CSS-pixel `(x, y)` (a handdraw drag start): map to
    /// plane uv and delegate. No-op when not in sketch mode or the ray misses the plane.
    pub fn sketch_handdraw_begin(&mut self, x: f64, y: f64) {
        if let Some((u, v)) = self.sketch_uv_at(x, y) {
            self.sketch_handdraw_begin_uv(u, v);
        }
    }

    /// Extend the freehand stroke toward CSS-pixel `(x, y)` (a handdraw drag move).
    pub fn sketch_handdraw_move(&mut self, x: f64, y: f64) {
        if let Some((u, v)) = self.sketch_uv_at(x, y) {
            self.sketch_handdraw_move_uv(u, v);
        }
    }

    /// Begin a freehand stroke at plane `(u, v)` (the headless-testable core): snapshot
    /// for undo (S6a), clear any prior stroke, and seed it with the start sample. The
    /// undo snapshot is popped in [`sketch_handdraw_end`](Self::sketch_handdraw_end) if the stroke produces nothing.
    /// No-op when not in sketch mode.
    pub fn sketch_handdraw_begin_uv(&mut self, u: f64, v: f64) {
        if let Some(edit) = self.sketch_edit.as_mut() {
            edit.record_undo();
            edit.handdraw_stroke.clear();
            edit.handdraw_stroke.push((u, v));
        } else {
            return;
        }
        self.refresh_sketch_overlay();
        self.dirty = true;
    }

    /// Append plane `(u, v)` to the live stroke (the headless-testable core), throttled
    /// so a sample nearer than ~2px world to the last is skipped. No-op when not in
    /// sketch mode or no stroke is live.
    pub fn sketch_handdraw_move_uv(&mut self, u: f64, v: f64) {
        let min_step = 2.0 * self.camera.world_per_pixel();
        if let Some(edit) = self.sketch_edit.as_mut() {
            let Some(&last) = edit.handdraw_stroke.last() else {
                return; // no stroke in progress
            };
            if (u - last.0).hypot(v - last.1) < min_step {
                return;
            }
            edit.handdraw_stroke.push((u, v));
        } else {
            return;
        }
        self.refresh_sketch_overlay();
        self.dirty = true;
    }

    /// End the freehand stroke (a handdraw drag stop): recognize it into one shape and
    /// materialize the geometry, re-solve, and clear the stroke + preview. A stroke that
    /// is too short (fewer than 3 samples) or too tiny (extent below the grab radius) is
    /// discarded, popping the undo snapshot recorded at begin so no dead step remains.
    /// Returns whether geometry was created. No-op returning `false` when not in sketch
    /// mode / no stroke is live.
    pub fn sketch_handdraw_end(&mut self) -> bool {
        let radius = self.sketch_pick_radius();
        let Some(edit) = self.sketch_edit.as_mut() else {
            return false;
        };
        if edit.handdraw_stroke.is_empty() {
            return false; // no live stroke (a plain click, or already ended)
        }
        let stroke = std::mem::take(&mut edit.handdraw_stroke);
        // Discard a stroke too short / tiny to be a deliberate shape, undoing the
        // snapshot the begin recorded so it never leaves a dead undo step.
        if stroke.len() < 3 || crate::sketch::handdraw::stroke_extent(&stroke) < radius {
            edit.undo_stack.pop();
            self.refresh_sketch_overlay();
            self.dirty = true;
            return false;
        }
        let shape = crate::sketch::handdraw::recognize(&stroke);
        crate::sketch::handdraw::emit_shape(&mut edit.session.doc, &shape, radius);
        self.resolve_active_sketch("handdraw");
        self.refresh_sketch_overlay();
        self.dirty = true;
        true
    }

    /// The number of samples in the live handdraw stroke (0 when none / not in sketch
    /// mode) — the `__brepSketch` verifier readout.
    pub fn sketch_handdraw_len(&self) -> usize {
        self.sketch_edit
            .as_ref()
            .map_or(0, |edit| edit.handdraw_stroke.len())
    }
}


// ---- Angle measure cycling ----------------------------------------------------
//
// An `∠` constraint reads its angle from the ORDER of its four points: the solver
// measures `direction(p0→p1) − direction(p2→p3)` in [0, 360). Reversing one line
// adds 180°, swapping the two lines negates the reading, so the four sectors
// around the lines' intersection (θ, 180−θ, θ, 180−θ) are four point orderings of
// the same record. The order is what the document persists, so a chosen measure
// survives solves and saves, and a sketch that predates the toggle reads exactly
// as it did.
impl EngineState {
    /// The id of the ONE selected `∠` constraint when the sketch selection is
    /// exactly that constraint and nothing else — the condition under which the
    /// Sketch actions card offers "Angle measure". `None` otherwise / not in sketch
    /// mode.
    pub fn sketch_selected_angle_constraint(&self) -> Option<serde_json::Value> {
        use crate::sketch::doc::id_key;
        let edit = self.sketch_edit.as_ref()?;
        if edit.session.selection.items.len() != 1 {
            return None;
        }
        let r = &edit.session.selection.items[0];
        if r.get("kind").and_then(serde_json::Value::as_str) != Some("constraint") {
            return None;
        }
        let id = r.get("id")?;
        let key = id_key(id);
        let c = edit
            .session
            .doc
            .constraints
            .iter()
            .find(|c| c.raw.get("id").map(id_key) == Some(key.clone()))?;
        (c.ctype() == Some("∠") && c.points().len() >= 4).then(|| id.clone())
    }

    /// Cycle the selected `∠` constraint to the NEXT way of measuring the angle
    /// between its two lines, without moving any geometry:
    ///
    /// * a convex reading (≤ 180°) steps to the adjacent sector counter-clockwise
    ///   around the intersection — points `[p0,p1,p2,p3]` become `[p3,p2,p0,p1]`
    ///   and the value becomes `180 − value`, so 167° flips to its 13°
    ///   supplement, then 167°, 13°, and back to the start after four steps;
    /// * a reflex reading (> 180°) first comes back to the SAME sector measured
    ///   the short way — the lines swap (`[p2,p3,p0,p1]`) and the value becomes
    ///   `360 − value` — after which the steps above apply.
    ///
    /// The value is transformed, never re-measured, so a conflicting constraint
    /// keeps the intent it had; an expression dimension keeps its expression,
    /// wrapped as `180 - (…)` / `360 - (…)`. An unset value (`valueNeedsSetup`) is
    /// seeded from the geometry first. Records an undo step, re-solves, refreshes
    /// the overlay and marks the document dirty. Returns whether a constraint
    /// changed; `false` unless exactly one `∠` constraint is selected.
    pub fn sketch_cycle_angle_measure(&mut self) -> bool {
        use crate::sketch::doc::id_key;

        let Some(id) = self.sketch_selected_angle_constraint() else {
            return false;
        };
        let key = id_key(&id);
        let Some(edit) = self.sketch_edit.as_mut() else {
            return false;
        };
        // Measure the current reading first (the seed for an unset value), with
        // the doc borrowed immutably.
        let measured = {
            let doc = &edit.session.doc;
            let Some(c) = doc
                .constraints
                .iter()
                .find(|c| c.raw.get("id").map(id_key) == Some(key.clone()))
            else {
                return false;
            };
            let pts = c.points();
            let coord = |v: &serde_json::Value| doc.point(v).map(|p| (p.x, p.y));
            let (Some(p0), Some(p1), Some(p2), Some(p3)) =
                (coord(&pts[0]), coord(&pts[1]), coord(&pts[2]), coord(&pts[3]))
            else {
                return false;
            };
            let dir = |a: (f64, f64), b: (f64, f64)| (b.1 - a.1).atan2(b.0 - a.0).to_degrees();
            (dir(p0, p1) - dir(p2, p3)).rem_euclid(360.0)
        };

        edit.record_undo();
        let doc = &mut edit.session.doc;
        let Some(c) = doc
            .constraints
            .iter_mut()
            .find(|c| c.raw.get("id").map(id_key) == Some(key.clone()))
        else {
            return false;
        };
        let pts: Vec<serde_json::Value> = c.points().to_vec();
        let value = c
            .raw
            .get("value")
            .and_then(serde_json::Value::as_f64)
            .filter(|v| v.is_finite())
            .map(|v| v.rem_euclid(360.0))
            .unwrap_or_else(|| (measured * 1e4).round() / 1e4);
        let reflex = value > 180.0;
        let (order, pivot): (Vec<serde_json::Value>, f64) = if reflex {
            (vec![pts[2].clone(), pts[3].clone(), pts[0].clone(), pts[1].clone()], 360.0)
        } else {
            (vec![pts[3].clone(), pts[2].clone(), pts[0].clone(), pts[1].clone()], 180.0)
        };
        let next = ((pivot - value).rem_euclid(360.0) * 1e4).round() / 1e4;
        c.raw.insert("points".to_string(), serde_json::Value::Array(order));
        c.raw.insert("value".to_string(), serde_json::json!(next));
        c.raw.insert("valueNeedsSetup".to_string(), serde_json::Value::Bool(false));
        if let Some(expr) = c
            .raw
            .get("valueExpr")
            .and_then(serde_json::Value::as_str)
            .filter(|s| !s.trim().is_empty())
            .map(str::to_string)
        {
            c.raw.insert(
                "valueExpr".to_string(),
                serde_json::Value::String(format!("{pivot} - ({expr})")),
            );
        }
        // The solver's per-constraint caches are slot-wise; a reordered record must
        // not carry the old slots' signature or solve value.
        c.raw.remove("previousPointValues");
        c.raw.remove("_previousSolveValue");
        c.raw.remove("status");
        c.raw.remove("error");

        self.resolve_active_sketch("angle-measure");
        self.refresh_sketch_overlay();
        self.dirty = true;
        true
    }
}

/// The middle of the points an existing link of `edge_name` holds in the
/// active sketch, in its `(u, v)`: where a re-read of the edge into a face's
/// chart should land (the copy across the seam the link was drawn on).
fn linked_middle(edit: &super::sketch_mode::SketchEdit, edge_name: &str) -> Option<(f64, f64)> {
    let link = edit.external_refs.iter().find(|r| r.edge_name == edge_name)?;
    let points: Vec<(f64, f64)> = link.point_ids.iter().filter_map(|id| edit.session.doc.points.iter().find(|p| &p.id == id)).map(|p| (p.x, p.y)).collect();
    if points.is_empty() {
        return None;
    }
    let count = points.len() as f64;
    Some(points.iter().fold((0.0, 0.0), |m, p| (m.0 + p.0 / count, m.1 + p.1 / count)))
}
