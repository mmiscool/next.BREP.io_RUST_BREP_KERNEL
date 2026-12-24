//! Typed sketch JSON shared with the 2D constraint solver.
//!
//! Documents contain points, geometries, constraints, and optional diagnostics.
//! Flattened serde fields preserve unmodeled geometry and constraint data across
//! load/save, including solver bookkeeping.

use std::collections::HashMap;

use serde::{Deserialize, Serialize};
use serde_json::{Map, Value};

/// Index points using the solver's identity keys; later duplicate ids take precedence.
pub(super) fn point_index(doc: &SketchDoc) -> HashMap<String, &SketchPoint> {
    let mut by_id: HashMap<String, &SketchPoint> = HashMap::with_capacity(doc.points.len());
    for p in &doc.points {
        by_id.insert(id_key(&p.id), p);
    }
    by_id
}

/// A sketch point: a solved 2D coordinate in the plane's `(u, v)` frame, plus the
/// two role flags the solver tracks. Emitted by the solver as exactly these five
/// fields (`solvers/sketch_solver.rs` solve output).
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct SketchPoint {
    /// Stable point id (a number in practice, but the solver keys by `Value`, so
    /// strings are legal too — kept as a `Value` for a lossless round-trip).
    pub id: Value,
    pub x: f64,
    pub y: f64,
    /// Construction point: constrains but never models a profile edge; drawn in
    /// the construction color.
    #[serde(default)]
    pub construction: bool,
    /// A point adopted from an external reference (a picked edge endpoint).
    #[serde(default, rename = "externalReference")]
    pub external_reference: bool,
}

/// A sketch geometry: `line = [p0,p1]`, `circle = [center,radiusPoint]`,
/// `arc = [center,start,end]` (CCW start→end), `ellipse = [center,majEnd,minEnd]`,
/// `ellipseArc = [center,majEnd,minEnd,start,end]` (the ellipse's arc CCW
/// start→end; fixed geometry, drawn, selected and deleted but not trimmed),
/// `bezier = [p0,p1,p2,p3,…]` (every 3 ids a new cubic span). Point semantics are
/// the ground truth from the sketch feature's edge builder.
///
/// `points` are point ids (matched against [`SketchPoint::id`] via [`id_key`]).
/// The `construction` flag (dashed, non-modeling) and any other authored fields
/// ride along in `extra`, so the geometry round-trips losslessly.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct SketchGeometry {
    pub id: Value,
    #[serde(rename = "type")]
    pub geom_type: String,
    #[serde(default)]
    pub points: Vec<Value>,
    /// Every field this slice does not model explicitly (`construction`, authoring
    /// metadata, …) — preserved verbatim so a load/save is lossless.
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

impl SketchGeometry {
    /// Whether this geometry is construction-only (dashed, excluded from profiles).
    pub fn construction(&self) -> bool {
        self.extra
            .get("construction")
            .and_then(Value::as_bool)
            .unwrap_or(false)
    }
}

/// A sketch constraint. The solver mutates constraints with a large amount of
/// bookkeeping (`status`, `error`, `previousPointValues`, `_previousSolveValue`,
/// the `_distance*` slide state, …) that must persist between solves EXACTLY, so
/// the whole object is kept as a transparent map rather than a lossy typed struct.
/// Typed accessors ([`ctype`](Self::ctype), [`points`](Self::points)) read the
/// fields this slice needs.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(transparent)]
pub struct SketchConstraint {
    pub raw: Map<String, Value>,
}

impl SketchConstraint {
    /// The constraint glyph/type (`"⏚"` ground, `"━"` horizontal, `"⟺"` distance, …).
    pub fn ctype(&self) -> Option<&str> {
        self.raw.get("type").and_then(Value::as_str)
    }

    /// The point ids this constraint references (empty if absent).
    pub fn points(&self) -> &[Value] {
        self.raw
            .get("points")
            .and_then(Value::as_array)
            .map(Vec::as_slice)
            .unwrap_or(&[])
    }

    /// Whether this is a solver-internal helper constraint (excluded from the DOF
    /// diagnostics and from the "constrained points" fallback coloring).
    pub fn temporary(&self) -> bool {
        self.raw
            .get("temporary")
            .and_then(Value::as_bool)
            .unwrap_or(false)
    }
}

/// The editable sketch document — a typed mirror of the solver's
/// `{points, geometries, constraints}`. Unknown top-level keys (e.g. the solved
/// output's `diagnostics`) are ignored on load; [`crate::sketch::solve`] pulls
/// diagnostics out into [`SketchDiagnostics`] separately.
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct SketchDoc {
    #[serde(default)]
    pub points: Vec<SketchPoint>,
    #[serde(default)]
    pub geometries: Vec<SketchGeometry>,
    #[serde(default)]
    pub constraints: Vec<SketchConstraint>,
}

impl SketchDoc {
    /// Look up a point by id (matched via [`id_key`], mirroring the solver's
    /// `point_key` identity).
    pub fn point(&self, id: &Value) -> Option<&SketchPoint> {
        let key = id_key(id);
        self.points.iter().find(|p| id_key(&p.id) == key)
    }

    /// Whether a `⏚` ground constraint holds point `id`. A point has no `fixed`
    /// flag of its own: a saved `fixed: true` is ignored on read and never written.
    pub fn is_grounded(&self, id: &Value) -> bool {
        let key = id_key(id);
        self.constraints
            .iter()
            .any(|c| c.ctype() == Some("⏚") && c.points().first().map(id_key) == Some(key.clone()))
    }

    /// Whether point `id` belongs to a REFERENCE: the part origin or a point a
    /// linked model edge materialized. References are their own protected class
    /// (owner, 2026-12-09): never deleted, dragged, un-grounded or converted
    /// piece by piece; only Unlink removes a linked edge.
    pub fn is_reference_point(&self, id: &Value) -> bool {
        self.point(id).is_some_and(|p| p.external_reference)
    }

    /// Whether geometry `g` is a reference curve: construction geometry every
    /// point of which is a reference point (what a link materializes).
    pub fn is_reference_geometry(&self, g: &SketchGeometry) -> bool {
        g.construction() && !g.points.is_empty() && g.points.iter().all(|p| self.is_reference_point(p))
    }

    /// [`is_reference_geometry`](Self::is_reference_geometry) by id.
    pub fn is_reference_geometry_id(&self, id: &Value) -> bool {
        self.geometry(id).is_some_and(|g| self.is_reference_geometry(g))
    }

    /// Whether constraint `c` is the hidden HOLD of a reference: a `⏚` on a
    /// reference point. It stays in the saved document (so the solver input,
    /// older builds and an unedited Finish are unchanged) but no list, glyph,
    /// pick or delete ever reaches it.
    pub fn is_reference_hold(&self, c: &SketchConstraint) -> bool {
        c.ctype() == Some("⏚") && c.points().first().is_some_and(|p| self.is_reference_point(p))
    }

    /// [`is_reference_hold`](Self::is_reference_hold) by constraint id.
    pub fn is_reference_hold_id(&self, id: &Value) -> bool {
        let key = id_key(id);
        self.constraints
            .iter()
            .any(|c| c.raw.get("id").map(id_key).as_deref() == Some(key.as_str()) && self.is_reference_hold(c))
    }

    /// Whether `(kind, id)` names a protected reference entity (point, curve or hold).
    pub fn is_reference_entity(&self, kind: &str, id: &Value) -> bool {
        match kind {
            "point" => self.is_reference_point(id),
            "geometry" => self.is_reference_geometry_id(id),
            "constraint" => self.is_reference_hold_id(id),
            _ => false,
        }
    }

    /// Give every reference point exactly one `⏚` hold: add one where missing,
    /// drop extra ones (a user-added ground on a linked point holds nothing the
    /// class does not). Returns whether the doc changed.
    pub fn normalize_reference_holds(&mut self) -> bool {
        use std::collections::HashSet;
        let refs: HashSet<String> = self.points.iter().filter(|p| p.external_reference).map(|p| id_key(&p.id)).collect();
        if refs.is_empty() {
            return false;
        }
        let mut seen: HashSet<String> = HashSet::new();
        let before = self.constraints.len();
        self.constraints.retain(|c| {
            if c.ctype() != Some("⏚") {
                return true;
            }
            match c.points().first().map(id_key) {
                Some(k) if refs.contains(&k) => seen.insert(k),
                _ => true,
            }
        });
        let mut changed = self.constraints.len() != before;
        let missing: Vec<Value> = self
            .points
            .iter()
            .filter(|p| p.external_reference && !seen.contains(&id_key(&p.id)))
            .map(|p| p.id.clone())
            .collect();
        for id in missing {
            let cid = self.next_constraint_id();
            let mut raw = serde_json::Map::new();
            raw.insert("id".to_string(), cid);
            raw.insert("type".to_string(), Value::String("⏚".to_string()));
            raw.insert("points".to_string(), Value::Array(vec![id]));
            self.constraints.push(SketchConstraint { raw });
            changed = true;
        }
        changed
    }

    /// Mutable lookup of a point by id (used by the interactive point drag to write
    /// a solved coordinate).
    pub fn point_mut(&mut self, id: &Value) -> Option<&mut SketchPoint> {
        let key = id_key(id);
        self.points.iter_mut().find(|p| id_key(&p.id) == key)
    }

    /// The set of non-temporary constrained point ids (as [`id_key`] strings) —
    /// the fallback used to color under-constrained points when the solver did not
    /// supply per-point mobility (it always does, so this is a safety net).
    pub fn constrained_point_keys(&self) -> std::collections::HashSet<String> {
        let mut set = std::collections::HashSet::new();
        for c in &self.constraints {
            if c.temporary() {
                continue;
            }
            for pid in c.points() {
                set.insert(id_key(pid));
            }
        }
        set
    }
}

/// The solver's read-only constraint diagnostics: degrees of freedom, over/under
/// status, and per-point / per-geometry mobility (movable vs locked) derived from
/// the constraint-Jacobian null space. Keys in the mobility maps are [`id_key`]
/// strings.
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct SketchDiagnostics {
    #[serde(default)]
    pub dof: i64,
    #[serde(default)]
    pub rank: i64,
    #[serde(default)]
    pub unknowns: i64,
    #[serde(default)]
    pub equations: i64,
    #[serde(default)]
    pub redundant: i64,
    #[serde(default)]
    pub status: String,
    #[serde(default)]
    pub conflicting: bool,
    /// The constraints the solver named as mutually unsatisfiable, as [`id_key`]
    /// strings. When the constraint rows are linearly dependent this is the group
    /// a left null-space certificate implicates, NOT merely whichever constraint
    /// relaxation happened to leave violated last; a contradiction whose rows stay
    /// independent admits no such certificate, and the group is then every
    /// constraint the solve came to rest still violating. Empty exactly when
    /// [`conflicting`](Self::conflicting) is clear — the solver drops the flag
    /// rather than raise it with nothing to point at.
    #[serde(default, rename = "conflictingConstraints")]
    pub conflicting_constraints: Vec<String>,
    /// `id_key -> "movable" | "locked"` per point (`BTreeMap` for a deterministic,
    /// solver-matching key order).
    #[serde(default, rename = "pointMobility")]
    pub point_mobility: std::collections::BTreeMap<String, String>,
    #[serde(default, rename = "geometryMobility")]
    pub geometry_mobility: std::collections::BTreeMap<String, String>,
    /// `id_key -> PointFreedom` for each point that can still move: how many ways
    /// and along which directions (unit plane vectors).
    #[serde(default, rename = "pointFreedom")]
    pub point_freedom: std::collections::BTreeMap<String, PointFreedom>,
    /// `id_key -> remaining freedoms` of each geometry's points taken together.
    #[serde(default, rename = "geometryFreedom")]
    pub geometry_freedom: std::collections::BTreeMap<String, i64>,
    /// The constraints whose rows repeat what earlier constraints already state
    /// (consistent, so not conflicting): the ones an over-constrained sketch can
    /// drop. [`id_key`] strings, never also in `conflicting_constraints`.
    #[serde(default, rename = "redundantConstraints")]
    pub redundant_constraints: Vec<String>,
}

/// How a point can still move: `dof` free directions (1 or 2), each a unit
/// `(u, v)` plane vector.
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct PointFreedom {
    #[serde(default)]
    pub dof: i64,
    #[serde(default)]
    pub directions: Vec<[f64; 2]>,
}

impl SketchDiagnostics {
    /// Whether `id` names a redundant constraint (see
    /// [`redundant_constraints`](Self::redundant_constraints)).
    pub fn constraint_redundant(&self, id: &Value) -> bool {
        let key = id_key(id);
        self.redundant_constraints.iter().any(|c| *c == key)
    }

    /// Whether `id` names a constraint in the conflicting group (matched via
    /// [`id_key`], so a numeric `4` and a string `"4"` agree with the solver).
    pub fn constraint_conflicting(&self, id: &Value) -> bool {
        if self.conflicting_constraints.is_empty() {
            return false;
        }
        let key = id_key(id);
        self.conflicting_constraints.iter().any(|c| *c == key)
    }
}

impl SketchDiagnostics {
    /// `Some(true)` movable, `Some(false)` locked, `None` if the solver gave no
    /// mobility for this point id.
    pub fn point_movable(&self, id: &Value) -> Option<bool> {
        self.point_mobility
            .get(&id_key(id))
            .map(|v| v == "movable")
    }

    /// `Some(true)` movable, `Some(false)` locked, `None` if unknown.
    pub fn geometry_movable(&self, id: &Value) -> Option<bool> {
        self.geometry_mobility
            .get(&id_key(id))
            .map(|v| v == "movable")
    }
}

/// Shared solver key for sketch entity and mobility-map lookups.
pub use brep_kernel::sketch_id_key as id_key;

// ---------------------------------------------------------------------------
// S3a: id minting + snap-or-add (the draw tools' point/geometry factory).
//
// Points and geometries have SEPARATE id spaces; a fresh id is `max(numeric ids)
// + 1`, or a count-based id when nothing parses as a number, and is guaranteed
// not to collide (under [`id_key`]) with any existing id in the collection.
// [`SketchDoc::snap_or_add_point`] reuses an existing point within a grab radius
// so shared vertices coincide (chained lines, closed loops, arc endpoints).
// ---------------------------------------------------------------------------

impl SketchDoc {
    /// Mint the next unused POINT id (`max numeric id + 1`, else a count-based id),
    /// non-colliding within `self.points`.
    pub fn next_point_id(&self) -> Value {
        let ids: Vec<&Value> = self.points.iter().map(|p| &p.id).collect();
        mint_next_id(&ids)
    }

    /// Mint the next unused GEOMETRY id (`max numeric id + 1`, else a count-based
    /// id), non-colliding within `self.geometries`.
    pub fn next_geometry_id(&self) -> Value {
        let ids: Vec<&Value> = self.geometries.iter().map(|g| &g.id).collect();
        mint_next_id(&ids)
    }

    /// Return the id of the existing point within `radius` of `(u, v)` (the nearest
    /// one, so drawn vertices coincide), else mint a new free point at `(u, v)` and
    /// return its id. The `radius` is the same ~8px→world grab tolerance S2 uses.
    pub fn snap_or_add_point(&mut self, u: f64, v: f64, radius: f64) -> Value {
        let mut best: Option<(f64, Value)> = None;
        for p in &self.points {
            let d = ((p.x - u).powi(2) + (p.y - v).powi(2)).sqrt();
            if d <= radius && best.as_ref().map_or(true, |(bd, _)| d < *bd) {
                best = Some((d, p.id.clone()));
            }
        }
        if let Some((_, id)) = best {
            return id;
        }
        let id = self.next_point_id();
        self.points.push(SketchPoint {
            id: id.clone(),
            x: u,
            y: v,
            construction: false,
            external_reference: false,
        });
        id
    }
}

// ---------------------------------------------------------------------------
// S4: constraint id minting + geometry lookup (the constraint palette's factory).
//
// Constraints have their OWN id space (like points/geometries): a fresh id is
// `max(numeric constraint ids) + 1`. Geometry lookup mirrors [`SketchDoc::point`]
// so the palette can resolve a selected geometry ref back to its `SketchGeometry`
// (its point roles + type) to assemble a constraint's ordered point list.
// ---------------------------------------------------------------------------

impl SketchDoc {
    /// Mint the next unused CONSTRAINT id (`max numeric id + 1`, else a count-based
    /// id), non-colliding within `self.constraints`. Constraints carry their id in
    /// the raw map's `"id"` field.
    pub fn next_constraint_id(&self) -> Value {
        let ids: Vec<&Value> = self
            .constraints
            .iter()
            .filter_map(|c| c.raw.get("id"))
            .collect();
        mint_next_id(&ids)
    }

    /// Look up a geometry by id (matched via [`id_key`], mirroring [`Self::point`]).
    pub fn geometry(&self, id: &Value) -> Option<&SketchGeometry> {
        let key = id_key(id);
        self.geometries.iter().find(|g| id_key(&g.id) == key)
    }

    /// Mutable lookup of a geometry by id (used by the construction toggle to flip a
    /// selected geometry's `construction` flag in its `extra` bag).
    pub fn geometry_mut(&mut self, id: &Value) -> Option<&mut SketchGeometry> {
        let key = id_key(id);
        self.geometries.iter_mut().find(|g| id_key(&g.id) == key)
    }
}

/// Mint the next id for a collection: the kernel's [`brep_kernel::mint_sketch_id`]
/// (`max(numeric ids) + 1`, else the element count, bumped past any collision
/// under [`id_key`]). The reserved part-origin point (and its ground) never
/// takes a slot in the numbering, so the first user point / constraint is
/// still 0.
fn mint_next_id(ids: &[&Value]) -> Value {
    brep_kernel::mint_sketch_id(ids.iter().copied(), brep_kernel::is_sketch_origin_point_id)
}

