use super::*;

/// One row in a sketch entity-LIST panel (Points / Curves / Constraints) — the
/// display label plus the `(kind, id)` needed to select / hover / delete it, and
/// its current selected/construction state for row styling. Built by
/// [`EngineState::sketch_point_rows`] / `sketch_geometry_rows` /
/// `sketch_constraint_rows`; the panel renders them and routes clicks back through
/// [`EngineState::sketch_select_entity`] / `sketch_hover_entity`.
/// One row of the sketch's REFERENCES section (owner, 2026-12-09): the part
/// origin first, then one row per linked model edge. References are not listed
/// among the sketch's own points, curves or constraints.
#[derive(Debug, Clone, PartialEq)]
pub struct SketchReferenceRow {
    /// `"origin"` for the part origin, else the linked edge's name (the Unlink key).
    pub key: String,
    /// Display label: `Origin (x, y)`, or the linked edge's name (its shape is in `kind`).
    pub label: String,
    /// The link classification (`line|arc|circle|polyline`; `point` for the origin).
    pub kind: String,
    /// The reference's own entity refs (`{kind, id}`), selected together by a row click.
    pub entities: Vec<serde_json::Value>,
    /// Whether every one of its entities is in the current selection.
    pub selected: bool,
    /// Whether it can be unlinked (every linked edge; never the origin).
    pub unlinkable: bool,
    /// A BROKEN link: its source edge is gone (the geometry stays, held), so the
    /// row offers Relink and Release.
    pub broken: bool,
    /// A Relink of this link is waiting for the replacement edge to be picked.
    pub relinking: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct SketchEntityRow {
    /// Entity ref kind: `"point"` | `"geometry"` | `"constraint"`.
    pub kind: &'static str,
    /// The entity id (opaque `Value`, passed straight back to select/hover).
    pub id: serde_json::Value,
    /// Human display label (mirrors the previous list rows).
    pub label: String,
    /// Whether this entity is in the current sketch selection (row highlight).
    pub selected: bool,
    /// Construction-only entity (dashed / de-emphasized styling).
    pub construction: bool,
    /// The solver names this entity in a CONSTRAINT CONFLICT (constraint rows
    /// only) — the panel paints the row red to match its canvas annotation.
    pub conflicting: bool,
}

/// How a notice is drawn: an [`Error`](Self::Error) (a refusal, a failure —
/// what [`EngineState::push_notice`] queues), a [`Warning`](Self::Warning)
/// (it worked, and something needs a look) or [`Info`](Self::Info) (it worked:
/// "Updated 2 part(s)", "Saved 'widget'").
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum NoticeSeverity {
    #[default]
    Error,
    Warning,
    Info,
}

impl EngineState {
    /// Queue a notice of `severity`. [`Self::push_notice`] is this with
    /// [`NoticeSeverity::Error`]; bounded the same way.
    pub fn push_notice_as(&mut self, severity: NoticeSeverity, message: impl Into<String>) {
        if severity == NoticeSeverity::Error {
            return self.push_notice(message);
        }
        let message = message.into();
        #[cfg(not(target_arch = "wasm32"))]
        eprintln!("{message}");
        self.graded_notices.push((severity, message));
        if self.graded_notices.len() > 8 {
            let overflow = self.graded_notices.len() - 8;
            self.graded_notices.drain(0..overflow);
        }
    }

    /// Drain every queued notice with its severity: the errors, then the
    /// warnings and successes. The shell's toast overlay reads this.
    pub fn take_graded_notices(&mut self) -> Vec<(NoticeSeverity, String)> {
        let errors = std::mem::take(&mut self.notices).into_iter().map(|text| (NoticeSeverity::Error, text));
        errors.chain(std::mem::take(&mut self.graded_notices)).collect()
    }

    /// Queue a transient user-facing notice (shown as a toast by the shell) and,
    /// on native, also log it. Bounded so a pathological loop can't grow it.
    pub fn push_notice(&mut self, message: impl Into<String>) {
        let message = message.into();
        #[cfg(not(target_arch = "wasm32"))]
        eprintln!("{message}");
        self.notices.push(message);
        if self.notices.len() > 8 {
            let overflow = self.notices.len() - 8;
            self.notices.drain(0..overflow);
        }
    }

    /// Take back the queued notices that begin with `start`: another says the
    /// same better.
    pub fn withdraw_notices(&mut self, start: &str) {
        self.notices.retain(|text| !text.starts_with(start));
    }

    /// Drain the queued notices (the shell calls this once per frame and shows
    /// each as a toast).
    pub fn take_notices(&mut self) -> Vec<String> {
        self.take_graded_notices().into_iter().map(|(_, text)| text).collect()
    }

    /// Re-solve the ACTIVE sketch session and, on failure, queue a user notice
    /// naming `context`. Replaces the scattered swallowed `eprintln!` on the
    /// interactive re-solve paths — the solver rarely fails, but when an edit
    /// leaves the sketch unsolvable the user should see why.
    pub(super) fn resolve_active_sketch(&mut self, context: &str) {
        let error = self
            .sketch_edit
            .as_mut()
            .and_then(|edit| edit.session.resolve().err());
        if let Some(error) = error {
            self.push_notice(format!("Sketch solve failed ({context}): {error}"));
        }
    }

    /// Whether `(kind, id)` is in the current sketch selection.
    fn sketch_ref_selected(session: &crate::sketch::SketchSession, kind: &str, id: &serde_json::Value) -> bool {
        use crate::sketch::doc::id_key;
        let key = id_key(id);
        session.selection.items.iter().any(|r| {
            r.get("kind").and_then(serde_json::Value::as_str) == Some(kind)
                && r.get("id").map(id_key).as_deref() == Some(key.as_str())
        })
    }

    /// How a point reads inside another row: `Origin`, `⛓{edge}` for a linked
    /// edge's point, else `P{id}`-style bare id as before.
    fn sketch_point_label(edit: &super::sketch_mode::SketchEdit, id: &serde_json::Value) -> String {
        use crate::sketch::doc::id_key;
        if crate::sketch::external_ref::is_origin_id(id) {
            return "Origin".to_string();
        }
        if edit.session.doc.is_reference_point(id) {
            let key = id_key(id);
            if let Some(r) = edit.external_refs.iter().find(|r| r.point_ids.iter().any(|p| id_key(p) == key)) {
                return format!("\u{26D3}{}", r.edge_name);
            }
        }
        id_key(id)
    }

    /// The References list: `Origin`, then one row per linked edge.
    pub fn sketch_reference_rows(&self) -> Vec<SketchReferenceRow> {
        let Some(edit) = self.sketch_edit.as_ref() else {
            return Vec::new();
        };
        let session = &edit.session;
        let all_selected = |entities: &[serde_json::Value]| {
            !entities.is_empty()
                && entities.iter().all(|e| {
                    let kind = e.get("kind").and_then(serde_json::Value::as_str).unwrap_or("");
                    e.get("id").is_some_and(|id| Self::sketch_ref_selected(session, kind, id))
                })
        };
        let mut rows = Vec::new();
        if let Some(origin) = session.doc.points.iter().find(|p| crate::sketch::external_ref::is_origin_id(&p.id)) {
            let entities = vec![serde_json::json!({ "kind": "point", "id": origin.id })];
            rows.push(SketchReferenceRow {
                key: "origin".to_string(),
                label: format!("Origin ({:.1}, {:.1})", origin.x, origin.y),
                kind: "point".to_string(),
                selected: all_selected(&entities),
                entities,
                unlinkable: false,
                broken: false,
                relinking: false,
            });
        }
        for r in &edit.external_refs {
            // A whole curve selects by its geometry; a chain by every segment.
            let mut entities: Vec<serde_json::Value> = r
                .geom_ids
                .iter()
                .filter(|id| session.doc.geometry(id).is_some())
                .map(|id| serde_json::json!({ "kind": "geometry", "id": id }))
                .collect();
            if entities.is_empty() {
                entities = r
                    .point_ids
                    .iter()
                    .filter(|id| session.doc.point(id).is_some())
                    .map(|id| serde_json::json!({ "kind": "point", "id": id }))
                    .collect();
            }
            rows.push(SketchReferenceRow {
                key: r.edge_name.clone(),
                label: r.edge_name.clone(),
                kind: r.kind.clone(),
                selected: all_selected(&entities),
                entities,
                unlinkable: true,
                broken: edit.broken.contains(&r.edge_name),
                relinking: edit.relink.as_deref() == Some(r.edge_name.as_str()),
            });
        }
        rows
    }

    /// Select a reference row's entities (following the Multi-select setting
    /// like an entity row).
    pub fn sketch_select_reference(&mut self, key: &str, additive: bool) {
        let Some(row) = self.sketch_reference_rows().into_iter().find(|r| r.key == key) else {
            return;
        };
        let toggles = self.settings.multi_select == crate::style::MultiSelectMode::ClickToggles;
        let Some(edit) = self.sketch_edit.as_mut() else {
            return;
        };
        if !additive && !toggles {
            edit.session.clear_selection();
        }
        // A row toggles as ONE: all on when any is off, else all off.
        let turn_on = !row.selected;
        for entity in row.entities {
            let kind = entity.get("kind").and_then(serde_json::Value::as_str).unwrap_or("").to_string();
            let Some(id) = entity.get("id") else { continue };
            if Self::sketch_ref_selected(&edit.session, &kind, id) != turn_on {
                edit.session.toggle_selection(entity.clone());
            }
        }
        self.refresh_sketch_overlay();
        self.dirty = true;
    }

    /// Hover a reference row: lights its first entity on the canvas.
    pub fn sketch_hover_reference(&mut self, key: &str) {
        let Some(row) = self.sketch_reference_rows().into_iter().find(|r| r.key == key) else {
            return;
        };
        if let Some(entity) = row.entities.into_iter().next() {
            let kind = entity.get("kind").and_then(serde_json::Value::as_str).unwrap_or("").to_string();
            if let Some(id) = entity.get("id").cloned() {
                let kind: &'static str = match kind.as_str() {
                    "geometry" => "geometry",
                    _ => "point",
                };
                self.sketch_hover_entity(kind, id);
            }
        }
    }

    /// UNLINK a linked edge (the one way a reference leaves a sketch): its points,
    /// curves and hidden holds go, with every constraint that used one of its
    /// points, and the edge leaves `projectedEdges` on Finish. One undo step.
    /// `Err` names why nothing happened (no sketch, the origin, an unknown edge).
    pub fn sketch_unlink_reference(&mut self, edge_name: &str) -> Result<(), String> {
        if crate::sketch::external_ref::is_origin_id(&serde_json::Value::String(edge_name.to_string())) || edge_name == "origin" {
            return Err("the part origin is part of every sketch and cannot be unlinked".to_string());
        }
        let Some(edit) = self.sketch_edit.as_mut() else {
            return Err("no sketch is being edited".to_string());
        };
        let Some(pos) = edit.external_refs.iter().position(|r| r.edge_name == edge_name) else {
            return Err(format!("no linked edge named {edge_name} in this sketch"));
        };
        edit.record_undo();
        let r = edit.external_refs.remove(pos);
        crate::sketch::external_ref::remove_ref_entities(&mut edit.session.doc, &r);
        edit.listed_unlinked.retain(|name| name != edge_name);
        edit.broken.retain(|name| name != edge_name);
        if edit.relink.as_deref() == Some(edge_name) {
            edit.relink = None;
        }
        edit.sync_broken_marks();
        edit.session.clear_selection();
        edit.session.set_hover(None);
        self.resolve_active_sketch("unlink");
        self.refresh_sketch_overlay();
        self.dirty = true;
        Ok(())
    }

    /// RELEASE a broken link (its source edge is gone): its curve and points stay
    /// where they are as ordinary construction geometry the sketch owns, each
    /// point held by a `⏚` the user can now see and delete, and the edge leaves
    /// `projectedEdges` on Finish. One undo step. Only a broken link can be
    /// released; a live one is Unlinked.
    pub fn sketch_release_reference(&mut self, edge_name: &str) -> Result<(), String> {
        let Some(edit) = self.sketch_edit.as_mut() else {
            return Err("no sketch is being edited".to_string());
        };
        let Some(pos) = edit.external_refs.iter().position(|r| r.edge_name == edge_name) else {
            return Err(format!("no linked edge named {edge_name} in this sketch"));
        };
        if !edit.broken.contains(&edge_name.to_string()) {
            return Err(format!("{edge_name} is not broken: its edge is still in the model; Unlink removes a live link"));
        }
        edit.record_undo();
        let r = edit.external_refs.remove(pos);
        crate::sketch::external_ref::release_ref(&mut edit.session.doc, &r);
        edit.broken.retain(|name| name != edge_name);
        edit.listed_unlinked.retain(|name| name != edge_name);
        if edit.relink.as_deref() == Some(edge_name) {
            edit.relink = None;
        }
        edit.sync_broken_marks();
        edit.session.clear_selection();
        edit.session.set_hover(None);
        self.resolve_active_sketch("release");
        self.refresh_sketch_overlay();
        self.dirty = true;
        Ok(())
    }

    /// RELINK a broken link to the model edge `to`: the link keeps its points,
    /// curve and every constraint the user made on them; the points move onto the
    /// new edge (each end to the nearer end, so a line picked the other way round
    /// does not swap them) and the link is live again under the new name, which
    /// replaces the old one in `projectedEdges` on Finish. One undo step.
    ///
    /// Refused, with nothing changed, when `to` is not an edge of the model as
    /// the sketch sees it, is already linked, or has another shape than the link
    /// (a line cannot become an arc without losing what is constrained to it:
    /// Unlink it and link the new edge instead).
    pub fn sketch_relink_reference(&mut self, edge_name: &str, to: &str) -> Result<(), String> {
        use crate::sketch::external_ref::{classify_uv, project_polyline};
        let Some(edit) = self.sketch_edit.as_ref() else {
            return Err("no sketch is being edited".to_string());
        };
        let Some(pos) = edit.external_refs.iter().position(|r| r.edge_name == edge_name) else {
            return Err(format!("no linked edge named {edge_name} in this sketch"));
        };
        if !edit.broken.contains(&edge_name.to_string()) {
            return Err(format!("{edge_name} is not broken: its edge is still in the model"));
        }
        if edit.external_refs.iter().any(|r| r.edge_name == to) {
            return Err(format!("{to} is already linked in this sketch"));
        }
        let Some(world) = self.scene.edge_polyline_world(to) else {
            return Err(format!("{to} is not an edge of the model where this sketch is"));
        };
        let solid = self.scene.edge_solid_name(to).unwrap_or_default().to_string();
        let link = classify_uv(&project_polyline(&edit.session.plane, &world));
        let old = &edit.external_refs[pos];
        let mut uvs = link.point_uvs();
        if link.kind() != old.kind || uvs.len() != old.point_ids.len() {
            let shape = |kind: &str, n: usize| if kind == "polyline" { format!("a chain of {} points", n) } else { format!("a {kind}") };
            return Err(format!(
                "{to} is {} and {edge_name} was {}: a relink keeps the shape; Unlink it and link {to} instead",
                shape(link.kind(), uvs.len()),
                shape(&old.kind, old.point_ids.len())
            ));
        }
        let doc = &edit.session.doc;
        let at = |id: &serde_json::Value| doc.point(id).map(|p| (p.x, p.y));
        let stored: Vec<Option<(f64, f64)>> = old.point_ids.iter().map(at).collect();
        // A line or chain may run either way: keep each end on the nearer end.
        if matches!(link.kind(), "line" | "polyline") && stored.iter().all(Option::is_some) {
            let gap = |order: &[(f64, f64)]| -> f64 {
                order.iter().zip(&stored).map(|(a, b)| b.map_or(0.0, |b| (a.0 - b.0).hypot(a.1 - b.1))).sum()
            };
            let reversed: Vec<(f64, f64)> = uvs.iter().rev().copied().collect();
            if gap(&reversed) < gap(&uvs) {
                uvs = reversed;
            }
        }
        let Some(edit) = self.sketch_edit.as_mut() else {
            return Err("no sketch is being edited".to_string());
        };
        edit.record_undo();
        let point_ids = edit.external_refs[pos].point_ids.clone();
        for (id, (u, v)) in point_ids.iter().zip(&uvs) {
            if let Some(p) = edit.session.doc.point_mut(id) {
                p.x = *u;
                p.y = *v;
            }
        }
        edit.external_refs[pos].edge_name = to.to_string();
        edit.external_refs[pos].solid_name = solid;
        edit.broken.retain(|name| name != edge_name);
        edit.listed_unlinked.retain(|name| name != edge_name);
        edit.relink = None;
        edit.sync_broken_marks();
        self.resolve_active_sketch("relink");
        self.refresh_sketch_overlay();
        self.dirty = true;
        Ok(())
    }

    /// Arm a Relink of the broken link `edge_name` from its References row: the
    /// pick-edges tool takes the next model edge picked as its replacement
    /// ([`Self::sketch_relink_reference`]). Picking any other tool cancels it.
    pub fn sketch_arm_relink(&mut self, edge_name: &str) -> Result<(), String> {
        let Some(edit) = self.sketch_edit.as_ref() else {
            return Err("no sketch is being edited".to_string());
        };
        if !edit.broken.contains(&edge_name.to_string()) {
            return Err(format!("{edge_name} is not a broken link in this sketch"));
        }
        self.sketch_set_tool(Some("pickEdges"));
        if let Some(edit) = self.sketch_edit.as_mut() {
            edit.relink = Some(edge_name.to_string());
        }
        self.push_notice_as(NoticeSeverity::Info, format!("Pick the model edge that replaces {edge_name}"));
        Ok(())
    }

    /// The broken links of the edited sketch (empty when none, or not editing).
    pub fn sketch_broken_references(&self) -> Vec<String> {
        self.sketch_edit.as_ref().map_or_else(Vec::new, |edit| edit.broken.clone())
    }

    /// The refusal a protected reference entity gives a delete / ground /
    /// construction / trim attempt, naming its reference and Unlink.
    pub fn sketch_reference_refusal(&self, kind: &str, id: &serde_json::Value) -> Option<String> {
        use crate::sketch::doc::id_key;
        let edit = self.sketch_edit.as_ref()?;
        let doc = &edit.session.doc;
        if !doc.is_reference_entity(kind, id) {
            return None;
        }
        // The point(s) the entity stands on decide which reference it is.
        let points: Vec<serde_json::Value> = match kind {
            "point" => vec![id.clone()],
            "geometry" => doc.geometry(id).map(|g| g.points.clone()).unwrap_or_default(),
            _ => doc
                .constraints
                .iter()
                .find(|c| c.raw.get("id").map(id_key) == Some(id_key(id)))
                .map(|c| c.points().to_vec())
                .unwrap_or_default(),
        };
        let what = match kind {
            "point" => format!("P{}", id_key(id)),
            "geometry" => format!("G{}", id_key(id)),
            _ => format!("constraint {}", id_key(id)),
        };
        if points.iter().any(crate::sketch::external_ref::is_origin_id) {
            return Some(format!("{what} is the part origin reference; it cannot be deleted, moved, un-grounded or converted"));
        }
        let keys: Vec<String> = points.iter().map(id_key).collect();
        let edge = edit
            .external_refs
            .iter()
            .find(|r| r.point_ids.iter().any(|p| keys.contains(&id_key(p))))
            .map(|r| r.edge_name.clone())
            .unwrap_or_else(|| "a model edge".to_string());
        Some(format!("{what} belongs to linked reference {edge}; use Unlink in References to remove it"))
    }

    /// The Points list: `P{id} (x, y)` plus ⛓ external / ◐ construction / ⏚ ground
    /// markers, mirroring the previous Points rows.
    pub fn sketch_point_rows(&self) -> Vec<SketchEntityRow> {
        use crate::sketch::doc::id_key;
        let Some(edit) = self.sketch_edit.as_ref() else {
            return Vec::new();
        };
        let session = &edit.session;
        session
            .doc
            .points
            .iter()
            // References (the origin, linked edges' points) list in References.
            .filter(|p| !p.external_reference)
            .map(|p| {
                let grounded = session.doc.constraints.iter().any(|c| {
                    c.ctype() == Some("⏚")
                        && c.points().first().map(id_key).as_deref() == Some(id_key(&p.id).as_str())
                });
                let mut marks = String::new();
                if p.external_reference {
                    marks.push_str(" \u{26D3}"); // ⛓ chain-links (bundled font; 🔗 is not)
                }
                if p.construction {
                    marks.push_str(" ◐");
                }
                if grounded {
                    marks.push_str(" ⏚");
                }
                // A coordinate written as an expression shows its text and value.
                let coord = |axis: usize, value: f64| match edit.point_exprs.get(&p.id).and_then(|e| e.axis(axis)) {
                    Some((text, _)) => format!("{text} = {value:.1}"),
                    None => format!("{value:.1}"),
                };
                SketchEntityRow {
                    kind: "point",
                    id: p.id.clone(),
                    label: if crate::sketch::external_ref::is_origin_id(&p.id) {
                        format!("Origin ({:.1}, {:.1}){marks}", p.x, p.y)
                    } else {
                        format!("P{} ({}, {}){marks}", id_key(&p.id), coord(0, p.x), coord(1, p.y))
                    },
                    selected: Self::sketch_ref_selected(session, "point", &p.id),
                    construction: p.construction,
                    conflicting: false,
                }
            })
            .collect()
    }

    /// The Curves list: `{type}:{id} [p0,p1,…]` (◐ for construction), mirroring the
    /// previous Curves rows.
    pub fn sketch_geometry_rows(&self) -> Vec<SketchEntityRow> {
        use crate::sketch::doc::id_key;
        let Some(edit) = self.sketch_edit.as_ref() else {
            return Vec::new();
        };
        let session = &edit.session;
        session
            .doc
            .geometries
            .iter()
            .filter(|g| !session.doc.is_reference_geometry(g))
            .map(|g| {
                let pts = g
                    .points
                    .iter()
                    .map(id_key)
                    .collect::<Vec<_>>()
                    .join(",");
                let construction = g.construction();
                let mark = if construction { " ◐" } else { "" };
                // A copy of another part's edge says so ("copied from …, not linked").
                let note = g.extra.get("note").and_then(serde_json::Value::as_str).map(|n| format!(" \u{2014} {n}")).unwrap_or_default();
                SketchEntityRow {
                    kind: "geometry",
                    id: g.id.clone(),
                    label: if g.geom_type == "text" {
                        format!("Text: {}", g.extra.get("text").and_then(|v|v.as_str()).unwrap_or(""))
                    } else { format!("{}:{}{mark} [{pts}]{note}", g.geom_type, id_key(&g.id)) },
                    selected: Self::sketch_ref_selected(session, "geometry", &g.id),
                    construction,
                    conflicting: false,
                }
            })
            .collect()
    }

    /// The Constraints list: `{id} {type} {value} [points]`, mirroring the previous
    /// Constraints rows.
    pub fn sketch_constraint_rows(&self) -> Vec<SketchEntityRow> {
        use crate::sketch::doc::id_key;
        let Some(edit) = self.sketch_edit.as_ref() else {
            return Vec::new();
        };
        let session = &edit.session;
        session
            .doc
            .constraints
            .iter()
            // A reference's hold is the class's, not the user's: never listed.
            .filter(|c| !session.doc.is_reference_hold(c))
            .filter_map(|c| {
                let id = c.raw.get("id")?.clone();
                let ctype = c.ctype().unwrap_or("?");
                let value = c
                    .raw
                    .get("value")
                    .and_then(serde_json::Value::as_f64)
                    .map(|v| format!(" {v:.3}"))
                    .unwrap_or_default();
                // A reference point reads as its reference, not a bare id.
                let pts = c
                    .points()
                    .iter()
                    .map(|p| Self::sketch_point_label(edit, p))
                    .collect::<Vec<_>>()
                    .join(",");
                Some(SketchEntityRow {
                    kind: "constraint",
                    id: id.clone(),
                    label: format!("{} {ctype}{value} [{pts}]", id_key(&id)),
                    selected: Self::sketch_ref_selected(session, "constraint", &id),
                    construction: false,
                    conflicting: session.diagnostics.constraint_conflicting(&id),
                })
            })
            .collect()
    }

    /// The Issues list: the constraints the solver names as conflicting (first),
    /// then the redundant ones (consistent repeats of earlier constraints), as
    /// Constraints rows whose label notes which (`… — conflicting` /
    /// `… — redundant`). Empty when the sketch has neither.
    pub fn sketch_issue_rows(&self) -> Vec<SketchEntityRow> {
        let Some(edit) = self.sketch_edit.as_ref() else {
            return Vec::new();
        };
        let diag = &edit.session.diagnostics;
        let rows = self.sketch_constraint_rows();
        let mut out: Vec<SketchEntityRow> = Vec::new();
        for (note, pick) in [("conflicting", true), ("redundant", false)] {
            for row in &rows {
                let hit = if pick {
                    diag.constraint_conflicting(&row.id)
                } else {
                    diag.constraint_redundant(&row.id) && !diag.constraint_conflicting(&row.id)
                };
                if hit {
                    let mut r = row.clone();
                    r.label = format!("{} \u{2014} {note}", row.label);
                    out.push(r);
                }
            }
        }
        out
    }

    /// Select an entity BY ref from a list row (mirrors [`sketch_click_at`](Self::sketch_click_at)): honors the
    /// SAME "Multi-select" setting — under `ClickToggles` a plain click toggles the row
    /// (no modifier needed); under `CtrlClick` a plain click replaces the
    /// selection and an additive (Ctrl/Cmd) click toggles.
    pub fn sketch_select_entity(&mut self, kind: &str, id: serde_json::Value, additive: bool) {
        let toggles = self.settings.multi_select == crate::style::MultiSelectMode::ClickToggles;
        let entity_ref = serde_json::json!({ "kind": kind, "id": id });
        let Some(edit) = self.sketch_edit.as_mut() else {
            return;
        };
        if !additive && !toggles {
            edit.session.clear_selection();
        }
        edit.session.toggle_selection(entity_ref);
        self.refresh_sketch_overlay();
        self.dirty = true;
    }

    /// Delete exactly ONE entity BY ref — a list row's ✕ (owner bug 2026-11-04). The
    /// row ✕ used to select the row and run [`sketch_delete_selection`](Self::sketch_delete_selection),
    /// but under the `ClickToggles` multi-select setting a plain select does not
    /// replace the selection, so the ✕ deleted everything selected (or, on an
    /// already-selected row, toggled it OFF and deleted the rest). This deletes
    /// only the clicked entity (with the usual dependent cleanup) and keeps the
    /// rest of the selection where its entities survive. Returns whether
    /// something was deleted.
    pub fn sketch_delete_entity(&mut self, kind: &str, id: serde_json::Value) -> bool {
        use crate::sketch::doc::id_key;
        let target = serde_json::json!({ "kind": kind, "id": id });
        let same = |r: &serde_json::Value| {
            r.get("kind") == target.get("kind")
                && r.get("id").map(id_key) == target.get("id").map(id_key)
        };
        let Some(edit) = self.sketch_edit.as_mut() else {
            return false;
        };
        let kept: Vec<serde_json::Value> =
            edit.session.selection.items.iter().filter(|r| !same(r)).cloned().collect();
        edit.session.clear_selection();
        edit.session.toggle_selection(target);
        let deleted = self.sketch_delete_selection();
        if let Some(edit) = self.sketch_edit.as_mut() {
            let doc = &edit.session.doc;
            let alive = |r: &serde_json::Value| {
                let Some(id) = r.get("id") else { return false };
                match r.get("kind").and_then(|k| k.as_str()) {
                    Some("geometry") => doc.geometry(id).is_some(),
                    Some("point") => doc.point(id).is_some(),
                    Some("constraint") => doc
                        .constraints
                        .iter()
                        .any(|c| c.raw.get("id").map(id_key) == Some(id_key(id))),
                    _ => false,
                }
            };
            let restore: Vec<serde_json::Value> = kept.into_iter().filter(|r| alive(r)).collect();
            if !deleted {
                edit.session.clear_selection();
            }
            for r in restore {
                edit.session.toggle_selection(r);
            }
        }
        self.refresh_sketch_overlay();
        self.dirty = true;
        deleted
    }

    /// Hover an entity BY ref from a list row (list→canvas highlight). Sets the
    /// one-frame guard so the viewport — which draws after the panel and would
    /// otherwise clear the hover because the pointer is off the viewport — keeps it.
    pub fn sketch_hover_entity(&mut self, kind: &str, id: serde_json::Value) {
        if self.sketch_edit.is_none() {
            return;
        }
        // `set_sketch_hover` re-tessellates only when the hovered ref actually
        // changes, so holding the pointer on one row does not churn the overlay.
        let entity_ref = serde_json::json!({ "kind": kind, "id": id });
        self.set_sketch_hover(Some(entity_ref));
        self.sketch_list_hover_active = true;
    }

    /// Consume the "list panel set the hover this frame" guard (read + reset). The
    /// viewport calls this before its off-viewport `sketch_clear_hover` so a
    /// panel-set hover survives the frame.
    pub fn take_sketch_list_hover(&mut self) -> bool {
        std::mem::take(&mut self.sketch_list_hover_active)
    }

    /// The active sketch's solver settings (the Solver Settings panel reads this).
    /// `None` when not editing a sketch.
    pub fn sketch_solver_settings(&self) -> Option<crate::sketch::SketchSolverSettings> {
        self.sketch_edit
            .as_ref()
            .map(|edit| edit.session.solver_settings.clone())
    }

    /// Replace the active sketch's solver settings and re-solve so the change
    /// takes effect immediately. No-op when not editing a sketch.
    pub fn sketch_set_solver_settings(&mut self, settings: crate::sketch::SketchSolverSettings) {
        if let Some(edit) = self.sketch_edit.as_mut() {
            edit.session.solver_settings = settings;
        } else {
            return;
        }
        self.resolve_active_sketch("solver settings");
        self.refresh_sketch_overlay();
        self.dirty = true;
    }
}

/// One applicable-constraint palette entry: the glyph passed back to
/// [`EngineState::sketch_add_constraint`] plus a human tooltip and a dimensional
/// tag (whether it opens a value the solver seeds from the current measurement).
#[derive(Clone, Debug, PartialEq)]
pub struct SketchConstraintAction {
    /// The constraint glyph (e.g. `"━"`, `"⟂"`, `"R"`) — the argument to
    /// [`EngineState::sketch_add_constraint`].
    pub symbol: String,
    /// A human tooltip label (e.g. `"Horizontal"`, `"Radius"`).
    pub label: String,
    /// Whether this is a dimensional constraint (its value is seeded from the
    /// current measurement; S5 makes it editable).
    pub dimensional: bool,
}

impl EngineState {
    /// The ordered palette of constraints applicable to the active sketch selection
    /// (a faithful port of `#refreshContextBar`). Empty when not in sketch mode or
    /// the selection surfaces no constraint. The Fix/Unfix + construction + cleanup
    /// affordances are exposed separately (see [`sketch_selection_all_grounded`] /
    /// [`sketch_selection_all_construction`] / [`sketch_cleanup_unused_points`]).
    ///
    /// [`sketch_selection_all_grounded`]: Self::sketch_selection_all_grounded
    /// [`sketch_selection_all_construction`]: Self::sketch_selection_all_construction
    /// [`sketch_cleanup_unused_points`]: Self::sketch_cleanup_unused_points
    pub fn sketch_applicable_constraints(&self) -> Vec<SketchConstraintAction> {
        match self.sketch_edit.as_ref() {
            Some(edit) => sketch_palette_for(&edit.session),
            None => Vec::new(),
        }
    }

    /// Add the constraint named by `symbol` from the current selection (a port of
    /// `createConstraint`): build the ordered point-id list, dedup on
    /// `type + sorted-points`, append (dimensional → `value:null`), then re-solve +
    /// refresh (keeping the selection). Returns whether a constraint was added.
    pub fn sketch_add_constraint(&mut self, symbol: &str) -> bool {
        // Snapshot BEFORE the (in-place) add; discard it below when the add is a
        // dedup no-op so a dead click neither pollutes undo nor clobbers redo (S6a).
        let added = match self.sketch_edit.as_mut() {
            Some(edit) => {
                edit.record_undo();
                sketch_build_and_add_constraint(&mut edit.session, symbol)
            }
            None => return false,
        };
        if added {
            self.resolve_active_sketch("add-constraint");
            self.refresh_sketch_overlay();
            self.dirty = true;
        } else if let Some(edit) = self.sketch_edit.as_mut() {
            edit.undo_stack.pop();
        }
        added
    }

    /// Toggle the ground (`⏚`) constraint on the selected points: if ALL selected
    /// points are already grounded → remove those grounds (and clear their `fixed`
    /// flag); else add a `⏚` for each ungrounded selected point (and set `fixed`).
    /// Re-solves + refreshes. Returns whether anything changed. No-op with no point
    /// selected / not in sketch mode.
    pub fn sketch_toggle_ground(&mut self) -> bool {
        use crate::sketch::doc::id_key;
        use std::collections::HashSet;

        let Some(edit) = self.sketch_edit.as_mut() else {
            return false;
        };
        let sel_ids: Vec<serde_json::Value> = edit
            .session
            .selection.items
            .iter()
            .filter(|r| r.get("kind").and_then(|v| v.as_str()) == Some("point"))
            .filter_map(|r| r.get("id").cloned())
            .collect();
        // References (the origin, linked points) are held by their class: the
        // toggle never grounds or un-grounds one.
        let refused = sel_ids.iter().find(|id| edit.session.doc.is_reference_point(id)).cloned();
        let sel_ids: Vec<serde_json::Value> =
            sel_ids.into_iter().filter(|id| !edit.session.doc.is_reference_point(id)).collect();
        if sel_ids.is_empty() {
            if let Some(id) = refused {
                if let Some(message) = self.sketch_reference_refusal("point", &id) {
                    self.push_notice(message);
                }
            }
            return false;
        }
        // Selected points → the toggle always adds or removes grounds; snapshot (S6a).
        edit.record_undo();
        let doc = &mut edit.session.doc;
        let has_ground = |doc: &crate::sketch::SketchDoc, id: &serde_json::Value| -> bool {
            doc.constraints.iter().any(|c| {
                c.ctype() == Some("⏚")
                    && c.points().first().map(id_key) == Some(id_key(id))
            })
        };
        let all_grounded = sel_ids.iter().all(|id| has_ground(doc, id));
        if all_grounded {
            let sel_keys: HashSet<String> = sel_ids.iter().map(id_key).collect();
            doc.constraints.retain(|c| {
                if c.ctype() != Some("⏚") {
                    return true;
                }
                match c.points().first() {
                    Some(p) => !sel_keys.contains(&id_key(p)),
                    None => true,
                }
            });
        } else {
            for id in &sel_ids {
                if has_ground(doc, id) {
                    continue;
                }
                let cid = doc.next_constraint_id();
                let mut raw = serde_json::Map::new();
                raw.insert("id".to_string(), cid);
                raw.insert("type".to_string(), serde_json::Value::String("⏚".to_string()));
                raw.insert(
                    "points".to_string(),
                    serde_json::Value::Array(vec![id.clone()]),
                );
                doc.constraints.push(crate::sketch::SketchConstraint { raw });
            }
        }
        self.resolve_active_sketch("toggle-ground");
        self.refresh_sketch_overlay();
        self.dirty = true;
        true
    }

    /// Flip the `construction` flag on ALL selected points AND geometries: if every
    /// selected entity is already construction → make them regular, else make them
    /// all construction. Re-solves + refreshes. Returns whether anything was
    /// selected. No-op with nothing selected / not in sketch mode.
    pub fn sketch_toggle_construction(&mut self) -> bool {
        if self.sketch_selection_has_text_frame() { return false; }
        let Some(edit) = self.sketch_edit.as_mut() else {
            return false;
        };
        let mut pt_ids: Vec<serde_json::Value> = Vec::new();
        let mut geo_ids: Vec<serde_json::Value> = Vec::new();
        let mut refused: Option<(&'static str, serde_json::Value)> = None;
        for r in &edit.session.selection.items {
            match r.get("kind").and_then(|v| v.as_str()) {
                Some("point") => {
                    // References (the origin, linked points) stay construction.
                    if let Some(id) = r.get("id") {
                        if edit.session.doc.is_reference_point(id) {
                            refused.get_or_insert(("point", id.clone()));
                        } else {
                            pt_ids.push(id.clone());
                        }
                    }
                }
                Some("geometry") => {
                    if let Some(id) = r.get("id") {
                        if edit.session.doc.is_reference_geometry_id(id) {
                            refused.get_or_insert(("geometry", id.clone()));
                        } else {
                            geo_ids.push(id.clone());
                        }
                    }
                }
                _ => {}
            }
        }
        if pt_ids.is_empty() && geo_ids.is_empty() {
            if let Some((kind, id)) = refused {
                if let Some(message) = self.sketch_reference_refusal(kind, &id) {
                    self.push_notice(message);
                }
            }
            return false;
        }
        // Selected entities → the flip always changes something; snapshot (S6a).
        edit.record_undo();
        let doc = &mut edit.session.doc;
        let all_construction = pt_ids
            .iter()
            .all(|id| doc.point(id).map_or(false, |p| p.construction))
            && geo_ids
                .iter()
                .all(|id| doc.geometry(id).map_or(false, |g| g.construction()));
        let next = !all_construction;
        for id in &pt_ids {
            if let Some(p) = doc.point_mut(id) {
                p.construction = next;
            }
        }
        for id in &geo_ids {
            if let Some(g) = doc.geometry_mut(id) {
                g.extra
                    .insert("construction".to_string(), serde_json::Value::Bool(next));
            }
        }
        self.resolve_active_sketch("toggle-construction");
        self.refresh_sketch_overlay();
        self.dirty = true;
        true
    }

    /// Remove points referenced by NO geometry AND no constraint (the 🧹 action).
    /// Re-solves + refreshes only when something was dropped. Returns whether a
    /// point was removed. No-op when not in sketch mode.
    pub fn sketch_cleanup_unused_points(&mut self) -> bool {
        use crate::sketch::doc::id_key;
        use std::collections::HashSet;

        let Some(edit) = self.sketch_edit.as_mut() else {
            return false;
        };
        // Snapshot before the cleanup; discarded below when nothing is removed (S6a).
        edit.record_undo();
        let doc = &mut edit.session.doc;
        let mut used: HashSet<String> = HashSet::new();
        for g in &doc.geometries {
            for pid in &g.points {
                used.insert(id_key(pid));
            }
        }
        for c in &doc.constraints {
            for pid in c.points() {
                used.insert(id_key(pid));
            }
        }
        let before = doc.points.len();
        doc.points.retain(|p| used.contains(&id_key(&p.id)));
        let removed = doc.points.len() != before;
        if !removed {
            edit.undo_stack.pop();
            return false;
        }
        self.resolve_active_sketch("cleanup");
        self.refresh_sketch_overlay();
        self.dirty = true;
        true
    }

    /// The number of constraints in the active sketch (0 when not in sketch mode) —
    /// the verifier / palette readout.
    pub fn sketch_constraint_count(&self) -> usize {
        self.sketch_edit
            .as_ref()
            .map_or(0, |edit| edit.session.doc.constraints.len())
    }

    /// Whether the selected points are ALL grounded (`Some(true)`), NOT all grounded
    /// (`Some(false)`), or no point is selected (`None`) — labels the Fix vs Unfix
    /// button.
    pub fn sketch_selection_all_grounded(&self) -> Option<bool> {
        use crate::sketch::doc::id_key;
        let edit = self.sketch_edit.as_ref()?;
        let doc = &edit.session.doc;
        let sel: Vec<&serde_json::Value> = edit
            .session
            .selection.items
            .iter()
            .filter(|r| r.get("kind").and_then(|v| v.as_str()) == Some("point"))
            .filter_map(|r| r.get("id"))
            .collect();
        if sel.is_empty() {
            return None;
        }
        let all = sel.iter().all(|id| {
            doc.constraints.iter().any(|c| {
                c.ctype() == Some("⏚")
                    && c.points().first().map(id_key) == Some(id_key(id))
            })
        });
        Some(all)
    }

    /// Whether the selected points + geometries are ALL construction (`Some(true)`),
    /// NOT all construction (`Some(false)`), or nothing is selected (`None`) — labels
    /// the ◐ construction-toggle button's direction.
    pub fn sketch_selection_all_construction(&self) -> Option<bool> {
        if self.sketch_selection_has_text_frame() { return None; }
        let edit = self.sketch_edit.as_ref()?;
        let doc = &edit.session.doc;
        let mut any = false;
        let mut all = true;
        for r in &edit.session.selection.items {
            match r.get("kind").and_then(|v| v.as_str()) {
                Some("point") => {
                    any = true;
                    if let Some(id) = r.get("id") {
                        if !doc.point(id).map_or(false, |p| p.construction) {
                            all = false;
                        }
                    }
                }
                Some("geometry") => {
                    any = true;
                    if let Some(id) = r.get("id") {
                        if !doc.geometry(id).map_or(false, |g| g.construction()) {
                            all = false;
                        }
                    }
                }
                _ => {}
            }
        }
        if !any {
            return None;
        }
        Some(all)
    }
}

/// Build the applicable-constraint palette for a session's selection — the port of
/// `SketchMode3D.#refreshContextBar`'s branch logic (constraint buttons only; the
/// state toggles + cleanup + delete are returned via companion accessors).
fn sketch_palette_for(session: &crate::sketch::SketchSession) -> Vec<SketchConstraintAction> {
    use crate::sketch::doc::id_key;
    use std::collections::HashSet;

    let doc = &session.doc;
    let mut sel_points: Vec<serde_json::Value> = Vec::new();
    let mut geos: Vec<&crate::sketch::SketchGeometry> = Vec::new();
    for r in &session.selection.items {
        match r.get("kind").and_then(|v| v.as_str()) {
            Some("point") => {
                if let Some(id) = r.get("id") {
                    sel_points.push(id.clone());
                }
            }
            Some("geometry") => {
                if let Some(id) = r.get("id") {
                    if let Some(g) = doc.geometry(id) {
                        geos.push(g);
                    }
                }
            }
            _ => {}
        }
    }

    if geos.iter().any(|g| g.geom_type == "text") { return Vec::new(); }

    // point-coverage = selected point ids ∪ endpoints of selected geometries
    // (arc: only points[0..2] — center + start).
    let mut point_set: HashSet<String> = HashSet::new();
    for id in &sel_points {
        point_set.insert(id_key(id));
    }
    for g in &geos {
        let pts: &[serde_json::Value] = if g.geom_type == "arc" {
            &g.points[..g.points.len().min(2)]
        } else {
            &g.points
        };
        for pid in pts {
            point_set.insert(id_key(pid));
        }
    }
    let point_count = point_set.len();
    let selected_point_ids_len = sel_points.len();
    let is_radial =
        |g: &crate::sketch::SketchGeometry| g.geom_type == "arc" || g.geom_type == "circle";

    let mut out: Vec<SketchConstraintAction> = Vec::new();
    let mut push = |symbol: &str, label: &str, dimensional: bool| {
        out.push(SketchConstraintAction {
            symbol: symbol.to_string(),
            label: label.to_string(),
            dimensional,
        });
    };

    // 1 arc/circle → radial dims (defer the leader to S5).
    if geos.len() == 1 && is_radial(geos[0]) {
        push("R", "Radius", true);
        push("⌀", "Diameter", true);
        return out;
    }
    // 2 lines → parallel / perp / angle / equal-length / collinear / point-on-line,
    // plus tangent when either line is a spline HANDLE GUIDE. A guide IS a line, so
    // every offer above stays legitimate on one (its two ends are still two points
    // whose direction can be made parallel to another line's); tangency is the extra
    // question only a guide can be asked, and it is the reason a guide gets selected
    // at all. Both new pairs — guide + line and guide + guide — are pairs the
    // solver's `c_tangent` already reads as a spline tangent, at a drawn end and at
    // an inserted interior anchor alike.
    if geos.len() == 2 && geos.iter().all(|g| g.geom_type == "line") {
        push("∥", "Parallel", false);
        push("⟂", "Perpendicular", false);
        push("∠", "Angle", true);
        push("⇌", "Equal distance", false);
        push("⋰", "Collinear", false);
        push("⏛", "Point on line", false);
        if geos
            .iter()
            .any(|g| crate::sketch::spline::is_handle_guide(doc, g))
        {
            push("⌒", "Tangent", false);
        }
        // Curvature (G2) is the narrower question: the two guides have to be the
        // two sides of ONE joint — either side of one interior anchor, or two
        // ends the document already holds together. A guide paired with a plain
        // line is never one (a line has no curvature to match), and neither are
        // two guides at unrelated anchors.
        if crate::sketch::spline::is_curvature_joint(doc, geos[0], geos[1]) {
            push("ϰ", "Curvature (G2)", false);
        }
        return out;
    }
    // 2 arcs/circles → equal-radius / concentric / tangent.
    if geos.len() == 2 && geos.iter().all(|g| is_radial(g)) {
        push("⊜", "Equal radius", false);
        push("◎", "Concentric", false);
        push("⌒", "Tangent", false);
        return out;
    }
    // 3+ lines → equal length; 3+ arcs/circles → equal radius. The other pair
    // relations have no many-geometry reading, so equality is the only offer; the
    // build anchors every further geometry to the first selected (N−1 constraints).
    if geos.len() > 2 && sel_points.is_empty() {
        if geos.iter().all(|g| g.geom_type == "line") {
            push("⇌", "Equal distance", false);
            return out;
        }
        if geos.iter().all(|g| is_radial(g)) {
            push("⊜", "Equal radius", false);
            return out;
        }
    }
    // line + arc/circle → tangent, plus curvature when the line is a spline
    // handle guide at an END anchor: the spline's curvature there becomes the
    // circle's 1/ρ, which is how a curve is continued into an arc.
    if geos.len() == 2
        && ((geos[0].geom_type == "line" && is_radial(geos[1]))
            || (geos[1].geom_type == "line" && is_radial(geos[0])))
    {
        push("⌒", "Tangent", false);
        if geos
            .iter()
            .any(|g| crate::sketch::spline::is_end_handle_guide(doc, g))
        {
            push("ϰ", "Curvature (G2)", false);
        }
        return out;
    }
    // A spline BODY + a line, or a spline body + an arc/circle → tangency at a
    // point INTERIOR to one of the spline's spans (`∿`).
    //
    // The PICK is the whole difference from `⌒`. Selecting an anchor's handle
    // guide asks for tangency AT that anchor, where the spline's tangent has a
    // name (anchor→handle) and no touch parameter is needed — that stays `⌒`.
    // Selecting the curve ITSELF asks for tangency wherever the two geometries
    // actually touch, which is the foot-parameter lane and a different
    // constraint type. So a guide is refused here, and a body is refused there.
    if sketch_foot_tangent_pair(doc, &geos).is_some() {
        push("∿", "Tangent (span point)", false);
        return out;
    }
    // 1 line + 2 selected points → perpendicular / symmetric-about-line (no return).
    if geos.len() == 1 && geos[0].geom_type == "line" && selected_point_ids_len == 2 {
        push("⟂", "Perpendicular", false);
        push("⋈", "Symmetric about line", false);
    }

    if point_count == 1 {
        push("⏚", "Ground (fix point)", false);
    }
    if point_count == 2 {
        push("━", "Horizontal", false);
        push("│", "Vertical", false);
        push("≡", "Coincident", false);
        push("⟺", "Distance", true);
    }
    if point_count == 3 {
        push("⋯", "Midpoint", false);
        push("⏛", "Point on line", false);
        push("↥", "Line to point distance", true);
        push("∠", "Angle", true);
        // Collinear needs 3+ ACTUAL selected points (not derived from geometry).
        if selected_point_ids_len >= 3 {
            push("⋰", "Collinear", false);
        }
    }
    // 4+ free-standing points → still offer Collinear.
    if point_count > 3 && geos.is_empty() && selected_point_ids_len >= 3 {
        push("⋰", "Collinear", false);
    }

    out
}

/// The point-id list for a tangent (`⌒`) constraint
/// from two selected geometries — `[lineA, lineB, center, boundary]` for line+circle,
/// `[c1, boundary1, c2, boundary2]` for circle+circle, and `[a0, a1, b0, b1]` for two
/// lines of which at least one is a spline handle guide. `None` for any other pair.
///
/// The guide gate on the two-line case is not decoration: the solver's `c_tangent`
/// falls through to `c_tangent_line_circle` for a pair it cannot read as a spline,
/// which would take the second line's two ends for a circle's centre and rim. A pair
/// of plain lines has no tangency to state, so it is refused here rather than
/// silently stored as a nonsense circle.
fn sketch_build_tangent_points(
    doc: &crate::sketch::SketchDoc,
    geos: &[&crate::sketch::SketchGeometry],
) -> Option<Vec<serde_json::Value>> {
    if geos.len() != 2 {
        return None;
    }
    let is_radial = |g: &crate::sketch::SketchGeometry| g.geom_type == "arc" || g.geom_type == "circle";
    if geos.iter().all(|g| g.geom_type == "line") {
        let (a, b) = (geos[0], geos[1]);
        if a.points.len() < 2 || b.points.len() < 2 {
            return None;
        }
        if !crate::sketch::spline::is_handle_guide(doc, a)
            && !crate::sketch::spline::is_handle_guide(doc, b)
        {
            return None;
        }
        return Some(vec![
            a.points[0].clone(),
            a.points[1].clone(),
            b.points[0].clone(),
            b.points[1].clone(),
        ]);
    }
    let line = geos.iter().find(|g| g.geom_type == "line");
    let circ = geos.iter().find(|g| is_radial(g));
    if let (Some(line), Some(circ)) = (line, circ) {
        if line.points.len() < 2 || circ.points.len() < 2 {
            return None;
        }
        return Some(vec![
            line.points[0].clone(),
            line.points[1].clone(),
            circ.points[0].clone(),
            circ.points[1].clone(),
        ]);
    }
    if geos.iter().all(|g| is_radial(g)) {
        let (a, b) = (geos[0], geos[1]);
        if a.points.len() < 2 || b.points.len() < 2 {
            return None;
        }
        return Some(vec![
            a.points[0].clone(),
            a.points[1].clone(),
            b.points[0].clone(),
            b.points[1].clone(),
        ]);
    }
    None
}

/// The `(spline body, line-or-circle)` pair a foot-parameter tangency (`∿`) is
/// offered for, or `None` for any other selection.
///
/// ONE gate, read by both the palette offer and the point-list builder, so an
/// offered `∿` is an `∿` that builds and solves — the same contract the tangent's
/// guide gate carries. What it admits:
///
/// * exactly two geometries, one of them a spline (a `3n + 1` control polygon),
/// * the other a plain line or an arc/circle,
/// * and NOT a spline handle guide: a guide is a line whose two ends are the
///   spline's own control points, so tangency to it would be tangency of the
///   curve to its own construction artifact. Tangency at the anchor a guide
///   stands for is `⌒`'s lane, which is where that selection belongs.
fn sketch_foot_tangent_pair<'a>(
    doc: &crate::sketch::SketchDoc,
    geos: &[&'a crate::sketch::SketchGeometry],
) -> Option<(&'a crate::sketch::SketchGeometry, &'a crate::sketch::SketchGeometry)> {
    if geos.len() != 2 {
        return None;
    }
    let is_spline = |g: &crate::sketch::SketchGeometry| {
        crate::sketch::spline::is_spline_type(&g.geom_type)
    };
    let is_radial =
        |g: &crate::sketch::SketchGeometry| g.geom_type == "arc" || g.geom_type == "circle";
    let spline = *geos.iter().find(|g| is_spline(g))?;
    let target = *geos.iter().find(|g| !is_spline(g))?;
    if spline.points.len() < 4 || target.points.len() < 2 {
        return None;
    }
    let target_is_usable = if target.geom_type == "line" {
        !crate::sketch::spline::is_handle_guide(doc, target)
    } else {
        is_radial(target)
    };
    target_is_usable.then_some((spline, target))
}

/// The point-id list for a foot-parameter tangency (`∿`) —
/// `[lineA, lineB, s0, s1]` against a line, `[center, boundary, s0, s1]` against
/// an arc/circle, where `(s0, s1)` are the SPLINE's first two control ids acting
/// as a geometry handle.
///
/// The spline is named by a pair rather than by its geometry id because a
/// constraint record's only geometric field is `points` — the same reason the
/// tangent names a circle by `(centre, rim)`. Two leading controls identify one
/// spline: a document cannot hold two curves that start from the same two points
/// without them being the same curve.
fn sketch_build_foot_tangent_points(
    doc: &crate::sketch::SketchDoc,
    geos: &[&crate::sketch::SketchGeometry],
) -> Option<Vec<serde_json::Value>> {
    let (spline, target) = sketch_foot_tangent_pair(doc, geos)?;
    Some(vec![
        target.points[0].clone(),
        target.points[1].clone(),
        spline.points[0].clone(),
        spline.points[1].clone(),
    ])
}

/// The point-id list for a curvature (`ϰ`) constraint from two selected
/// geometries — the SAME two-pair shape the tangent uses, so the solver's
/// dispatch reads it the same way: `[anchorA, handleA, anchorB, handleB]` for a
/// joint, `[anchor, handle, center, boundary]` against a circle/arc.
///
/// Gated on exactly what the palette offers, for the same reason the tangent's
/// guide gate exists: an offered curvature continuity is one that solves. A
/// spline end against a circle is a join; two guides are a join only when they
/// are the two sides of one joint; anything else — two plain lines, a guide and
/// an unrelated line, two ends with nothing holding them together — has no
/// curvature continuity to state and is refused here rather than stored as a
/// constraint the solver would have to name an error on.
fn sketch_build_curvature_points(
    doc: &crate::sketch::SketchDoc,
    geos: &[&crate::sketch::SketchGeometry],
) -> Option<Vec<serde_json::Value>> {
    if geos.len() != 2 {
        return None;
    }
    let is_radial =
        |g: &crate::sketch::SketchGeometry| g.geom_type == "arc" || g.geom_type == "circle";
    if geos.iter().all(|g| g.geom_type == "line") {
        if !crate::sketch::spline::is_curvature_joint(doc, geos[0], geos[1]) {
            return None;
        }
        let (a, b) = (geos[0], geos[1]);
        return Some(vec![
            a.points[0].clone(),
            a.points[1].clone(),
            b.points[0].clone(),
            b.points[1].clone(),
        ]);
    }
    let guide = geos
        .iter()
        .find(|g| crate::sketch::spline::is_end_handle_guide(doc, g))?;
    let circ = geos.iter().find(|g| is_radial(g))?;
    if circ.points.len() < 2 {
        return None;
    }
    Some(vec![
        guide.points[0].clone(),
        guide.points[1].clone(),
        circ.points[0].clone(),
        circ.points[1].clone(),
    ])
}

/// Whether the perpendicular (`⟂`) 4-point list should SWAP its first two points to
/// orient line 1 closer to 90° against line 2 — a faithful port of the previous
/// angle-calculation block. `pts = [l1a, l1b, l2a, l2b]`.
pub(super) fn sketch_perpendicular_should_swap(
    doc: &crate::sketch::SketchDoc,
    pts: &[serde_json::Value],
) -> bool {
    let coord = |v: &serde_json::Value| doc.point(v).map(|p| (p.x, p.y));
    let (Some(p0), Some(p1), Some(p2), Some(p3)) =
        (coord(&pts[0]), coord(&pts[1]), coord(&pts[2]), coord(&pts[3]))
    else {
        return false;
    };
    // calculateAngle(a, b) = atan2(b.y-a.y, b.x-a.x) in [0, 360).
    let angle = |a: (f64, f64), b: (f64, f64)| -> f64 {
        let deg = (b.1 - a.1).atan2(b.0 - a.0) * 180.0 / std::f64::consts::PI;
        (deg + 360.0) % 360.0
    };
    // Fold into (-180, 180]: (a + 180) % 360 - 180.
    let fold = |a: f64| (a + 180.0) % 360.0 - 180.0;
    let line1_a = fold(angle(p0, p1));
    let line1_b = fold(angle(p1, p0));
    let line2 = fold(angle(p2, p3));
    let diff_a = line1_a - line2;
    let diff_b = line1_b - line2;
    (90.0 - diff_a).abs() > (90.0 - diff_b).abs()
}

/// The `type + sorted-point-ids` dedup signature (the solver runs with
/// `remove_implied_duplicates:false`, so this is the only dedup on adds).
pub(super) fn sketch_constraint_signature(ctype: &str, points: &[serde_json::Value]) -> String {
    use crate::sketch::doc::id_key;
    let mut keys: Vec<String> = points.iter().map(id_key).collect();
    keys.sort();
    format!("{ctype}|{}", keys.join(","))
}

/// The port of `ConstraintEngine.createConstraint`: from the session's selection build
/// the ordered point-id list(s) for `symbol`, dedup on `type + sorted-points`, and
/// append the constraint(s) (dimensional → `value:null` + `valueNeedsSetup:true`).
/// Returns whether at least one constraint was added. The caller re-solves.
fn sketch_build_and_add_constraint(
    session: &mut crate::sketch::SketchSession,
    symbol: &str,
) -> bool {
    /// The constraint(s) to append for a symbol: the stored solver `type`, its
    /// display style, and one or more ordered point-id lists (`⏛`-from-2-lines and
    /// the like push several).
    struct Built {
        store_type: String,
        display_style: &'static str,
        lists: Vec<Vec<serde_json::Value>>,
    }

    /// `[first.p0, first.p1, other.p0, other.p1]` for every geometry after the first:
    /// line ends for `⇌`, centre + rim for `⊜`.
    fn sketch_equal_to_first(t: &str, geos: &[&crate::sketch::SketchGeometry]) -> Built {
        let first = geos[0];
        Built {
            store_type: t.to_string(),
            display_style: "",
            lists: geos[1..]
                .iter()
                .map(|g| {
                    vec![
                        first.points[0].clone(),
                        first.points[1].clone(),
                        g.points[0].clone(),
                        g.points[1].clone(),
                    ]
                })
                .collect(),
        }
    }

    // --- Phase 1: read-only — assemble the constraint(s) from the selection. ---
    let built: Option<Built> = {
        let doc = &session.doc;
        // `selected` mirrors the previous behavior: point → push it; geometry → push all its
        // points, arc pops the last (center + start). `geo_items`/`point_items` are
        // the role-based lists the specials use; `geometry_type` is the LAST
        // geometry's type; `first_kind` drives the `⋯` reverse.
        let mut selected: Vec<serde_json::Value> = Vec::new();
        let mut geo_items: Vec<&crate::sketch::SketchGeometry> = Vec::new();
        let mut point_items: Vec<serde_json::Value> = Vec::new();
        let mut geometry_type: Option<String> = None;
        let mut first_kind: Option<String> = None;
        let mut has_geometry = false;
        for (i, r) in session.selection.items.iter().enumerate() {
            let kind = r.get("kind").and_then(|v| v.as_str());
            let Some(id) = r.get("id") else { continue };
            if i == 0 {
                first_kind = kind.map(|k| k.to_string());
            }
            match kind {
                Some("point") => {
                    if let Some(p) = doc.point(id) {
                        selected.push(p.id.clone());
                        point_items.push(p.id.clone());
                    }
                }
                Some("geometry") => {
                    if let Some(g) = doc.geometry(id) {
                        for pid in &g.points {
                            if doc.point(pid).is_some() {
                                selected.push(pid.clone());
                            }
                        }
                        if g.geom_type == "arc" {
                            selected.pop();
                        }
                        geometry_type = Some(g.geom_type.clone());
                        geo_items.push(g);
                        has_geometry = true;
                    }
                }
                _ => {}
            }
        }
        if selected.is_empty() {
            None
        } else {
            let radial = |g: &crate::sketch::SketchGeometry| {
                g.geom_type == "arc" || g.geom_type == "circle"
            };
            let simple = |t: &str, list: Vec<serde_json::Value>, ds: &'static str| Built {
                store_type: t.to_string(),
                display_style: ds,
                lists: vec![list],
            };

            // ---- Geometry-role specials (dispatched by role, not point count). ----
            match symbol {
                "◎" => {
                    if geo_items.len() == 2 && geo_items.iter().all(|g| radial(g)) {
                        Some(simple(
                            "◎",
                            vec![geo_items[0].points[0].clone(), geo_items[1].points[0].clone()],
                            "",
                        ))
                    } else {
                        None
                    }
                }
                // Equal radius over 2+ arcs/circles: one `⊜` per further geometry,
                // each tied to the first selected, so N geometries give N−1
                // constraints and deleting one frees exactly one geometry.
                "⊜" => {
                    if geo_items.len() >= 2
                        && geo_items.iter().all(|g| radial(g) && g.points.len() >= 2)
                    {
                        Some(sketch_equal_to_first("⊜", &geo_items))
                    } else {
                        None
                    }
                }
                // Equal length over 2+ lines (and nothing else selected), anchored the
                // same way. Point selections fall through to the count-based `⇌`.
                "⇌" if geo_items.len() >= 2
                    && point_items.is_empty()
                    && geo_items
                        .iter()
                        .all(|g| g.geom_type == "line" && g.points.len() >= 2) =>
                {
                    Some(sketch_equal_to_first("⇌", &geo_items))
                }
                "⌒" => sketch_build_tangent_points(doc, &geo_items).map(|pts| simple("⌒", pts, "")),
                "ϰ" => {
                    sketch_build_curvature_points(doc, &geo_items).map(|pts| simple("ϰ", pts, ""))
                }
                "∿" => sketch_build_foot_tangent_points(doc, &geo_items)
                    .map(|pts| simple("∿", pts, "")),
                "⋰" => {
                    let ids = if geo_items.len() >= 2
                        && geo_items.iter().all(|g| g.geom_type == "line")
                    {
                        let mut v = Vec::new();
                        for g in &geo_items {
                            v.push(g.points[0].clone());
                            v.push(g.points[1].clone());
                        }
                        Some(v)
                    } else if point_items.len() >= 3 {
                        Some(point_items.clone())
                    } else {
                        None
                    };
                    ids.filter(|v| v.len() >= 3).map(|v| simple("⋰", v, ""))
                }
                "⋈" => geo_items
                    .iter()
                    .find(|g| g.geom_type == "line")
                    .filter(|line| line.points.len() >= 2 && point_items.len() == 2)
                    .map(|line| {
                        simple(
                            "⋈",
                            vec![
                                line.points[0].clone(),
                                line.points[1].clone(),
                                point_items[0].clone(),
                                point_items[1].clone(),
                            ],
                            "",
                        )
                    }),
                // Radial dims: a `⟺` on [center, boundary] with a radius/diameter
                // display style (single arc/circle; `selected` is arc-popped to 2).
                "R" | "⌀" => {
                    if selected.len() == 2 {
                        let ds = if symbol == "⌀" { "diameter" } else { "radius" };
                        Some(Built {
                            store_type: "⟺".to_string(),
                            display_style: ds,
                            lists: vec![selected.clone()],
                        })
                    } else {
                        None
                    }
                }
                _ => {
                    // ---- Count-based (mirrors the previous `selected.length` blocks). ----
                    match selected.len() {
                        1 => match symbol {
                            "⏚" => Some(simple("⏚", selected.clone(), "")),
                            _ => None,
                        },
                        2 => match symbol {
                            "━" | "│" | "≡" => Some(simple(symbol, selected.clone(), "")),
                            "⟺" => {
                                let ds = if matches!(
                                    geometry_type.as_deref(),
                                    Some("arc") | Some("circle")
                                ) {
                                    "radius"
                                } else {
                                    ""
                                };
                                Some(Built {
                                    store_type: "⟺".to_string(),
                                    display_style: ds,
                                    lists: vec![selected.clone()],
                                })
                            }
                            _ => None,
                        },
                        3 => match symbol {
                            "⏛" => Some(simple("⏛", selected.clone(), "")),
                            "⋯" => {
                                let mut pts = selected.clone();
                                if has_geometry && first_kind.as_deref() == Some("point") {
                                    pts.reverse();
                                }
                                Some(simple("⋯", pts, ""))
                            }
                            "↥" => {
                                if geo_items.len() == 1 && point_items.len() == 1 {
                                    let line = geo_items[0];
                                    if line.geom_type == "line" && line.points.len() >= 2 {
                                        Some(simple(
                                            "↥",
                                            vec![
                                                line.points[0].clone(),
                                                line.points[1].clone(),
                                                point_items[0].clone(),
                                            ],
                                            "",
                                        ))
                                    } else {
                                        None
                                    }
                                } else {
                                    // 3 raw points (no geometry) → point-line-distance
                                    // over the selection as-is.
                                    Some(simple("↥", selected.clone(), ""))
                                }
                            }
                            "⇌" => Some(simple("⇌", selected.clone(), "")),
                            _ => None,
                        },
                        4 | 5 => match symbol {
                            "⏛" => {
                                // Two lines → constrain BOTH endpoints of line 2 onto
                                // line 1 (two point-on-line constraints).
                                if geo_items.len() == 2
                                    && geo_items.iter().all(|g| g.geom_type == "line")
                                    && geo_items[0].points.len() >= 2
                                    && geo_items[1].points.len() >= 2
                                {
                                    let (g0, g1) = (geo_items[0], geo_items[1]);
                                    Some(Built {
                                        store_type: "⏛".to_string(),
                                        display_style: "",
                                        lists: vec![
                                            vec![
                                                g0.points[0].clone(),
                                                g0.points[1].clone(),
                                                g1.points[0].clone(),
                                            ],
                                            vec![
                                                g0.points[0].clone(),
                                                g0.points[1].clone(),
                                                g1.points[1].clone(),
                                            ],
                                        ],
                                    })
                                } else {
                                    None
                                }
                            }
                            "⟂" => {
                                if selected.len() != 4 {
                                    None
                                } else {
                                    let mut pts = selected.clone();
                                    if sketch_perpendicular_should_swap(doc, &pts) {
                                        pts.swap(0, 1);
                                    }
                                    Some(simple("⟂", pts, ""))
                                }
                            }
                            "∥" => Some(simple("∥", selected.clone(), "")),
                            "∠" => Some(simple("∠", selected.clone(), "")),
                            "⇌" => Some(simple("⇌", selected.clone(), "")),
                            _ => None,
                        },
                        _ => None,
                    }
                }
            }
        }
    };

    let Some(built) = built else {
        return false;
    };

    // --- Phase 2: mutate — dedup + append (every constraint carries the base
    //     fields; the solver seeds a null value from the current measurement). ---
    let doc = &mut session.doc;
    let mut added_any = false;
    for pts in &built.lists {
        let sig = sketch_constraint_signature(&built.store_type, pts);
        let duplicate = doc.constraints.iter().any(|c| match c.ctype() {
            Some(t) => sketch_constraint_signature(t, c.points()) == sig,
            None => false,
        });
        if duplicate {
            continue;
        }
        let id = doc.next_constraint_id();
        let mut raw = serde_json::Map::new();
        raw.insert("id".to_string(), id);
        raw.insert(
            "type".to_string(),
            serde_json::Value::String(built.store_type.clone()),
        );
        raw.insert("points".to_string(), serde_json::Value::Array(pts.clone()));
        raw.insert("labelX".to_string(), serde_json::Value::from(0));
        raw.insert("labelY".to_string(), serde_json::Value::from(0));
        raw.insert(
            "displayStyle".to_string(),
            serde_json::Value::String(built.display_style.to_string()),
        );
        raw.insert("value".to_string(), serde_json::Value::Null);
        raw.insert("valueNeedsSetup".to_string(), serde_json::Value::Bool(true));
        doc.constraints.push(crate::sketch::SketchConstraint { raw });
        added_any = true;
    }
    added_any
}


impl EngineState {
    fn sketch_selection_has_text_frame(&self) -> bool {
        let Some(edit) = &self.sketch_edit else { return false; };
        edit.session.selection.items.iter().any(|r| {
            let id = &r["id"];
            if r["kind"] == "geometry" {
                edit.session.doc.geometry(id).is_some_and(|g| g.geom_type == "text" || g.extra.contains_key("textFrame"))
            } else {
                edit.session.doc.geometries.iter().any(|g| g.geom_type == "text" && g.points.contains(id))
            }
        })
    }

    /// The one selected point's position as the Position dialog shows it: its id
    /// and each coordinate's text, the expression it was written as or its number.
    /// `None` unless exactly one point is selected (the origin and a point linked
    /// to an edge are placed by what they reference, so they have no position to set).
    pub fn sketch_selected_point_position(&self) -> Option<(serde_json::Value, String, String)> {
        let edit = self.sketch_edit.as_ref()?;
        let session = &edit.session;
        if session.selection.items.len() != 1 { return None; }
        let r = &session.selection.items[0];
        if r["kind"] != "point" { return None; }
        let point = session.doc.point(&r["id"])?;
        if point.external_reference || crate::sketch::external_ref::is_origin_id(&point.id) { return None; }
        let expr = edit.point_exprs.get(&point.id);
        let text = |axis: usize, value: f64| {
            expr.and_then(|e| e.axis(axis)).map(|(text, _)| text.clone()).unwrap_or_else(|| format_number(value))
        };
        Some((point.id.clone(), text(0, point.x), text(1, point.y)))
    }

    /// Set a point's position from the Position dialog: each coordinate a number or
    /// an expression over the document's expressions, which the sketch keeps (it is
    /// written back on Finish, and the SKETCH feature evaluates it on every run).
    /// One undoable edit. Refused, changing nothing, when a coordinate does not
    /// evaluate or when the sketch's constraints would move the point off it.
    pub fn sketch_set_point_position(&mut self, id: &serde_json::Value, x: &str, y: &str) -> Result<(), String> {
        let expressions = self.history.expressions();
        let configurator = self.history.configurator();
        let read = |axis: &str, text: &str| -> Result<(f64, Option<String>), String> {
            let text = text.trim();
            if text.is_empty() {
                return Err(format!("{axis} is empty"));
            }
            if let Ok(number) = text.parse::<f64>() {
                if number.is_finite() {
                    return Ok((number, None));
                }
            }
            match brep_kernel::eval_expression(&expressions, &configurator, text) {
                Ok(number) if number.is_finite() => Ok((number, Some(text.to_string()))),
                Ok(number) => Err(format!("{axis} = `{text}` evaluates to {number}")),
                Err(error) => Err(format!("{axis} = `{text}`: {error}")),
            }
        };
        let (x_value, x_expr) = read("x", x)?;
        let (y_value, y_expr) = read("y", y)?;
        let edit = self.sketch_edit.as_mut().ok_or("no sketch is being edited")?;
        let point = edit.session.doc.point(id).ok_or("the point no longer exists")?;
        if point.external_reference || crate::sketch::external_ref::is_origin_id(&point.id) {
            return Err("this point is placed by what it references".into());
        }
        let unchanged_exprs = edit.point_exprs.get(id).map_or((None, None), |e| (e.x.clone(), e.y.clone()));
        if point.x == x_value && point.y == y_value
            && unchanged_exprs == (x_expr.clone().map(|t| (t, x_value)), y_expr.clone().map(|t| (t, y_value))) {
            return Ok(());
        }
        edit.record_undo();
        let point = edit.session.doc.point_mut(id).expect("located above");
        point.x = x_value;
        point.y = y_value;
        edit.point_exprs.set(id, 0, x_expr.map(|t| (t, x_value)));
        edit.point_exprs.set(id, 1, y_expr.map(|t| (t, y_value)));
        self.resolve_active_sketch("point-position");
        // The constraints may pull a free point elsewhere: then the position did
        // not take, so take the edit back and say why.
        let moved = self.sketch_edit.as_ref().and_then(|edit| edit.session.doc.point(id)).map_or(true, |p| {
            (p.x - x_value).abs() > 1e-9 * x_value.abs().max(1.0) || (p.y - y_value).abs() > 1e-9 * y_value.abs().max(1.0)
        });
        if moved {
            self.sketch_undo();
            if let Some(edit) = self.sketch_edit.as_mut() {
                edit.redo_stack.clear();
            }
            return Err(format!(
                "the sketch's constraints move P{} away from ({x_value}, {y_value}): fix the point, or remove what holds it",
                crate::sketch::doc::id_key(id)
            ));
        }
        self.refresh_sketch_overlay();
        self.dirty = true;
        Ok(())
    }

    /// The edited sketch's expression coordinates: `{id, x, y}` per point written
    /// by expression, each axis its expression text or null (`__brepSketch`).
    pub fn sketch_point_expressions(&self) -> Vec<serde_json::Value> {
        let Some(edit) = self.sketch_edit.as_ref() else { return Vec::new() };
        edit.session
            .doc
            .points
            .iter()
            .filter_map(|p| {
                let e = edit.point_exprs.get(&p.id)?;
                Some(serde_json::json!({
                    "id": p.id,
                    "x": e.x.as_ref().map(|(text, _)| text.clone()),
                    "y": e.y.as_ref().map(|(text, _)| text.clone()),
                }))
            })
            .collect()
    }

    pub fn sketch_selected_text(&self) -> Option<(serde_json::Value, String, String)> {
        let session = &self.sketch_edit.as_ref()?.session;
        if session.selection.items.len() != 1 { return None; }
        let r = &session.selection.items[0];
        if r["kind"] != "geometry" { return None; }
        let g = session.doc.geometry(&r["id"])?;
        if g.geom_type != "text" { return None; }
        Some((g.id.clone(), g.extra["text"].as_str()?.into(), g.extra["font"].as_str()?.into()))
    }

    pub fn sketch_edit_text(&mut self, id: &serde_json::Value, text: &str, font: &str) -> Result<(), String> {
        let (contours, characters) = crate::sketch::text::glyph_outlines(text,font)?;
        let edit = self.sketch_edit.as_mut().ok_or("No active sketch")?;
        let g = edit.session.doc.geometry(id).filter(|g| g.geom_type == "text").ok_or("Text object no longer exists")?;
        if g.extra["text"] == text && g.extra["font"] == font { return Ok(()); }
        edit.record_undo();
        let g = edit.session.doc.geometry_mut(id).unwrap();
        g.extra.insert("text".into(), serde_json::json!(text));
        g.extra.insert("font".into(), serde_json::json!(font));
        g.extra.insert("textContours".into(), contours);
        g.extra.insert("textContourChars".into(), characters);
        self.refresh_sketch_overlay();
        self.dirty = true;
        Ok(())
    }
}

/// A coordinate as the Position dialog shows a plain number: up to six
/// decimals, trailing zeros dropped (`5`, `-3.75`, `0.333333`).
fn format_number(value: f64) -> String {
    let text = format!("{value:.6}");
    let text = text.trim_end_matches('0').trim_end_matches('.');
    if text == "-0" { "0".to_string() } else { text.to_string() }
}
