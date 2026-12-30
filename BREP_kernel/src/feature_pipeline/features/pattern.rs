//! Linear and circular patterns of named solids.
//!
//! Count-and-span mode divides the displacement or angle by `count - 1`.
//! Other modes apply the requested displacement or angle per instance. Edge
//! references supply axes from their endpoints; sketch axes resolve through
//! the scene. Missing references are reported for repair.
//!
//! Copies are named `${featureID}_${i+1}` and their faces gain `::${featureID}_${i+1}`.
//! NONE keeps separate copies and the source. UNION combines each source with
//! its copies into `${sourceName}::UNION` and removes the source.
//!
//! `suppressed` lists instance numbers (2 = the first copy) that make no
//! geometry. A number is the instance's place in the pattern, so it keeps
//! meaning the same placement when the count changes; a number past the count
//! is dormant and applies again when the count grows back. Instance 1 is the
//! source itself and cannot be suppressed here (a note says so).

use crate::feature_pipeline::features::common;
use crate::feature_pipeline::{FeatureContext, FeatureResult};
use crate::{transform_brep, AffineTransform, BooleanOperation, BooleanOptions, BrepSolid, Vec3};

pub fn execute(ctx: &FeatureContext) -> FeatureResult {
    match build(ctx) {
        Ok(result) => result,
        Err(error) => ctx.fail(error),
    }
}

fn build(ctx: &FeatureContext) -> Result<FeatureResult, String> {
    let mut result = FeatureResult::empty(ctx.id.clone(), ctx.feature_type.clone());

    // `solids` is a reference_selection of solid NAMES (contract rule 1).
    let names = common::reference_name_array(ctx.param("solids"));
    if names.is_empty() {
        // No selection — a pass-through no-op (`noSourceResult`).
        return Ok(result);
    }

    let mut resolved = common::resolve_solid_names(ctx.scene, &names, &mut result.unresolved);
    // A source listed twice would only stack identical copies under one name.
    let mut seen = std::collections::BTreeSet::new();
    resolved.retain(|(name, _)| seen.insert(name.clone()));
    if resolved.is_empty() {
        // Keep the names for reference repair, but do not report a selected
        // source that no longer exists as a successful empty pattern.
        let mut refused = ctx.fail(crate::KernelRefusal::input(
            crate::KernelStage::Collect,
            "unresolved_reference",
            format!(
                "pattern: none of the selected solids exists on this model ({}); repair the source selection and rerun",
                result.unresolved.iter().map(|name| format!("`{name}`")).collect::<Vec<_>>().join(", "),
            ),
        ));
        refused.unresolved = result.unresolved;
        return Ok(refused);
    }

    // `mode === 'LINEAR' ? linear : circular` — any non-LINEAR falls to circular.
    let mode_is_linear = ctx
        .string("mode")
        .map(|mode| mode.to_uppercase())
        .unwrap_or_else(|| "LINEAR".to_string())
        == "LINEAR";
    let count = read_part_count(ctx);
    let union_mode = ctx
        .string("booleanMode")
        .map(|mode| mode.to_uppercase())
        .unwrap_or_else(|| "NONE".to_string())
        == "UNION";

    // Per-instance placement matrices, shared across all sources (they depend on
    // the pattern params + shared reference, not on the source geometry). May push
    // an `unresolved` ref (→ no-op) or a deferred-FACE hard error.
    let matrices = match compute_matrices(ctx, mode_is_linear, count, &mut result)? {
        Some(matrices) => matrices,
        None => {
            result.note_did_nothing(&picks(ctx, &names, mode_is_linear, count));
            return Ok(result);
        }
    };

    // Count 0: NO bodies. The pattern takes its seeds out (consumed, as a
    // UNION consumes them) and adds nothing, with no error, so a count driven
    // to 0 by an expression empties the pattern without a Suppress anywhere.
    if count == 0 {
        result.note_partial_resolution(&picks(ctx, &names, mode_is_linear, count));
        result.removed = resolved.into_iter().map(|(name, _)| name).collect();
        return Ok(result);
    }

    let feature_id = feature_id(ctx);
    // A name template names a NONE pattern's bodies, the source included; a
    // UNION makes one body and keeps its `{source}::UNION` name.
    let naming = if union_mode { None } else { read_naming(ctx)? };
    let suppressed = suppressed_instances(ctx);
    if suppressed.contains(&1) {
        result.notes.push(format!(
            "{feature_id}: instance 1 is the source and cannot be suppressed; suppress or hide the source instead"
        ));
    }

    // Build EVERYTHING as owned `BrepSolid`s first; register handles only once the
    // whole feature has succeeded, so an error mid-build leaks nothing.
    let mut owned_added: Vec<(String, BrepSolid)> = Vec::new();
    // What each new name is, for a collision error that names both sides.
    let mut named: Vec<(String, String)> = Vec::new();
    // (copy, its source, the tag its face names carry), stamped once the whole
    // feature has succeeded: the display shows a copy in its source's colour.
    let mut copies: Vec<(String, String, String)> = Vec::new();
    for (source_index, (source_name, handle)) in resolved.iter().enumerate() {
        let instance_number = |index: usize| naming.as_ref().map(|n| n.number(source_index, count, index));
        if let Some(naming) = naming.as_ref() {
            // The source takes the template's first number: it is taken out
            // below and comes back unmoved under its new name, its faces and
            // edges keeping their names so what references them still resolves.
            let name = naming.name(naming.number(source_index, count, 1));
            let solid = crate::with_registered_solid_str(*handle, |solid| Ok(solid.clone()))?;
            named.push((name.clone(), format!("instance 1 (the source `{source_name}`)")));
            copies.push((name.clone(), source_name.clone(), name.clone()));
            owned_added.push((name, solid));
        }
        // Each clone: transform the source, then retag its faces (`cloneInstance`).
        let mut clones: Vec<(String, BrepSolid)> = Vec::with_capacity(matrices.len());
        for (offset, matrix) in matrices.iter().enumerate() {
            // matrices[0] is i=1 → placement index i+1 = 2, matrices[1] → 3, …
            let index = offset + 2;
            if suppressed.contains(&(index as i64)) {
                continue;
            }
            // The first source's copies keep `{id}_{index}`; each further source's
            // carry its name after the index (`{id}_{index}_{source}`), or every
            // source's copies would share one name and only the last survive in
            // the scene. The index still follows `{id}_`, so instance suppression
            // reads the same number for every source.
            let name = match (naming.as_ref(), instance_number(index)) {
                (Some(naming), Some(n)) => naming.name(n),
                _ if source_index == 0 => format!("{feature_id}_{index}"),
                _ => format!("{feature_id}_{index}_{source_name}"),
            };
            if naming.is_some() {
                named.push((name.clone(), format!("instance {index} of `{source_name}`")));
            }
            let transform = AffineTransform::new(*matrix)?;
            let mut solid =
                crate::with_registered_solid_str(*handle, |solid| transform_brep(solid, transform, false))?;
            // Namespace the clone's names `::${cloneName}` so faces AND edges are
            // unique across instances + the source (edges were previously kept 1:1,
            // colliding — the same bug as mirror).
            common::namespace_copy_names(&mut solid, &name);
            copies.push((name.clone(), source_name.clone(), name.clone()));
            clones.push((name, solid));
        }

        if union_mode {
            // Fold a union over `[src, ...clones]`: base = untagged source clone.
            let base = crate::with_registered_solid_str(*handle, |solid| Ok(solid.clone()))?;
            let clone_solids: Vec<BrepSolid> = clones.into_iter().map(|(_, solid)| solid).collect();
            let union = union_all(base, clone_solids)?;
            let union_name = format!("{source_name}::UNION");
            copies.push((union_name.clone(), source_name.clone(), union_name.clone()));
            owned_added.push((union_name, union));
        } else {
            owned_added.extend(clones);
        }
    }

    if naming.is_some() {
        check_template_names(ctx, &named, &resolved)?;
    }
    for (copy, source, tag) in &copies {
        crate::feature_pipeline::scene_metadata::stamp_copy_source(copy, source, tag);
    }

    // A NONE pattern leaves its sources in the scene beside their copies: they
    // count among its outputs for a live feature reference (`@feature:<id>`).
    // Renamed by a template, they come back among `added` instead.
    if !union_mode && naming.is_none() {
        result.output_sources = resolved.iter().map(|(name, _)| name.clone()).collect();
    }

    // All geometry built — now register handles and collect names.
    for (name, solid) in owned_added {
        result.added.push(common::register_added(solid, &name));
    }

    // One instance is the source alone: nothing was made.
    if result.added.is_empty() {
        result.note_made_nothing(&picks(ctx, &names, mode_is_linear, count));
    } else {
        result.note_partial_resolution(&picks(ctx, &names, mode_is_linear, count));
    }

    // UNION consumes each source (`removed: solids`); NONE keeps them (`[]`),
    // unless a name template renamed them (taken out, back under the new name).
    if union_mode || naming.is_some() {
        result.removed = resolved.into_iter().map(|(name, _)| name).collect();
    }
    Ok(result)
}

/// A NONE pattern's name template: `nameTemplate` with `{n}` replaced by the
/// instance's number, zero-padded to the digit count of `namePadTo`.
#[derive(Debug, Clone)]
struct Naming {
    template: String,
    start: i64,
    width: usize,
}

impl Naming {
    /// The number of placement `index` (1 = the source) of source `source_index`:
    /// each source takes a run of `count` numbers after the one before it.
    fn number(&self, source_index: usize, count: i64, index: usize) -> i64 {
        self.start + source_index as i64 * count + index as i64 - 1
    }

    fn name(&self, n: i64) -> String {
        let digits = format!("{:0width$}", n.unsigned_abs(), width = self.width);
        let number = if n < 0 { format!("-{digits}") } else { digits };
        self.template.replace("{n}", &number)
    }
}

/// `nameTemplate` (empty: the `{id}_{index}` names), `nameStart` (default 1)
/// and `namePadTo` (default 0: no padding). Both numbers may be expressions.
fn read_naming(ctx: &FeatureContext) -> Result<Option<Naming>, String> {
    let template = ctx.string("nameTemplate").map(|t| t.trim().to_string()).unwrap_or_default();
    if template.is_empty() {
        return Ok(None);
    }
    if !template.contains("{n}") {
        return Err(format!(
            "pattern: the name template `{template}` has no {{n}}, so every instance would get the same name; write it as e.g. `Pin {{n}}`"
        ));
    }
    let start = number_param_or(ctx, "nameStart", 1.0)?.trunc() as i64;
    let pad_to = number_param_or(ctx, "namePadTo", 0.0)?.trunc().abs();
    let width = if pad_to >= 1.0 { format!("{}", pad_to as i64).len() } else { 0 };
    Ok(Some(Naming { template, start, width }))
}

/// A templated name taken twice in this pattern, or already the name of a solid
/// in the scene (other than a source this pattern renames), is the feature's
/// error, naming both.
fn check_template_names(
    ctx: &FeatureContext,
    named: &[(String, String)],
    sources: &[(String, u32)],
) -> Result<(), String> {
    let mut first: std::collections::HashMap<&str, &str> = std::collections::HashMap::new();
    for (name, what) in named {
        if let Some(earlier) = first.insert(name.as_str(), what.as_str()) {
            return Err(format!(
                "pattern: {earlier} and {what} would both be named `{name}`; change nameStart or the name template"
            ));
        }
        let renamed_source = sources.iter().any(|(source, _)| source == name);
        if !renamed_source && ctx.scene.solids.contains_key(name) {
            return Err(format!(
                "pattern: {what} would be named `{name}`, which is already the name of the solid `{name}`; change nameStart or the name template, or rename that solid"
            ));
        }
    }
    Ok(())
}

/// `#featureID()`: `inputParams.featureID || PatternFeature.shortName`. The pipeline
/// carries the id in `ctx.id`; fall back to the short name `PATTERN` when empty so
/// clone names are `PATTERN_2`, never `_2`.
fn feature_id(ctx: &FeatureContext) -> String {
    if ctx.id.is_empty() {
        "PATTERN".to_string()
    } else {
        ctx.id.clone()
    }
}

/// The per-instance placement matrices for `i = 1 ..= count-1`. `Ok(None)` when a
/// named reference did not resolve (`result.unresolved` populated → the caller repairs).
pub(crate) fn compute_matrices(
    ctx: &FeatureContext,
    mode_is_linear: bool,
    count: i64,
    result: &mut FeatureResult,
) -> Result<Option<Vec<[f64; 16]>>, String> {
    if count <= 1 {
        // No clones (the loop `for i=1; i<=count-1` never runs).
        return Ok(Some(Vec::new()));
    }

    if mode_is_linear {
        let delta = match resolve_linear_delta(ctx, count, result)? {
            Some(delta) => delta,
            None => return Ok(None),
        };
        let mut matrices = Vec::with_capacity((count - 1) as usize);
        for i in 1..count {
            matrices.push(translation_matrix(delta.scale(i as f64)));
        }
        Ok(Some(matrices))
    } else {
        let (axis, center) = match resolve_circular_axis(ctx, result)? {
            Some(axis_center) => axis_center,
            None => return Ok(None),
        };
        let span = normalize_option(&option_str(ctx, "countMode", "count and pitch")) == "COUNT_AND_SPAN";
        let divisor = if span { (count - 1).max(1) } else { 1 } as f64;
        // count > 1 here, so `step = degToRad(totalAngleDeg)/divisor`.
        let step = total_angle_deg(ctx)?.to_radians() / divisor;
        let mut matrices = Vec::with_capacity((count - 1) as usize);
        for i in 1..count {
            matrices.push(rotation_about_axis(axis, step * (i as f64), center));
        }
        Ok(Some(matrices))
    }
}

/// `resolveLinearDelta`. `Ok(None)` when a named `directionRef` did not resolve.
fn resolve_linear_delta(
    ctx: &FeatureContext,
    count: i64,
    result: &mut FeatureResult,
) -> Result<Option<Vec3>, String> {
    let linear_mode = normalize_option(&option_str(ctx, "linearInputMode", "vector distance"));
    let span = normalize_option(&option_str(ctx, "countMode", "count and pitch")) == "COUNT_AND_SPAN";
    let span_divisor = if span { (count - 1).max(1) } else { 1 } as f64;

    if linear_mode != "VECTOR_DISTANCE" {
        // "transform" input mode → the gizmo `offset.position` (default [10,0,0]).
        let position = read_offset_position(ctx)?;
        return Ok(Some(position.scale(1.0 / span_divisor)));
    }

    // "vector distance" → direction (× distance). An EDGE reference is a resident
    // solid edge OR a sketch line axis (both are EDGE objects).
    let direction = match reference_name(ctx, true) {
        None => Vec3::new(1.0, 0.0, 0.0),
        Some(name) => {
            if let Some(edge_ref) = ctx.scene.resolve_edge(&name) {
                crate::with_registered_solid_str(edge_ref.handle, |solid| {
                    edge_axis(solid, edge_ref.edge_id)
                })?
                .1
            } else if let Some(axis) = ctx.scene.resolve_axis(&name) {
                axis.direction
            } else if let Some(plane_ref) = common::resolve_plane_reference(ctx, &name) {
                // A datum / construction PLANE or a planar FACE → the pattern runs
                // along its normal. Both go through the shared plane resolver, so a
                // datum plane and a face behave identically (the frame table used
                // to be missed here, no-oping a datum-plane direction; a face used
                // to error). The analytic midpoint normal is exact — no
                // tessellation winding involved.
                plane_ref.point_normal()?.1
            } else {
                result.unresolved.push(name);
                return Ok(None);
            }
        }
    };
    let distance = number_param_or(ctx, "linearDistance", 10.0)?;
    Ok(Some(direction.scale(distance / span_divisor)))
}

/// The picked direction of a linear pattern, or the axis of a circular one,
/// where the pattern uses it.
fn reference_name(ctx: &FeatureContext, linear: bool) -> Option<String> {
    let used = !linear || normalize_option(&option_str(ctx, "linearInputMode", "vector distance")) == "VECTOR_DISTANCE";
    used.then(|| common::single_reference_name(ctx.param(if linear { "directionRef" } else { "axisRef" }))).flatten()
}

/// Every pick a pattern of `bodies` asked for: a single instance needs no
/// direction and no axis ([`compute_matrices`]).
pub(super) fn picks(ctx: &FeatureContext, bodies: &[String], linear: bool, count: i64) -> Vec<String> {
    bodies.iter().cloned().chain(reference_name(ctx, linear).filter(|_| count > 1)).collect()
}

fn circle_axis_enabled() -> bool {
    crate::switch!("BREP_PATTERN_CIRCLE_AXIS", true)
}

/// `computeAxisFromEdge` + center: `Ok(None)` when a named `axisRef` did not
/// resolve. With no `axisRef`, the axis defaults `(0,1,0)` through the origin.
fn resolve_circular_axis(
    ctx: &FeatureContext,
    result: &mut FeatureResult,
) -> Result<Option<(Vec3, Vec3)>, String> {
    let center_offset = number_param_or(ctx, "centerOffset", 0.0)?;
    match reference_name(ctx, false) {
        None => {
            let axis = Vec3::new(0.0, 1.0, 0.0);
            let center = Vec3::new(0.0, 0.0, 0.0).add(axis.scale(center_offset));
            Ok(Some((axis, center)))
        }
        Some(name) => {
            // A resident solid edge, or a sketch line axis (`{sketchId}:G{gid}`);
            // both are EDGE objects for `computeAxisFromEdge`.
            let resolved = if let Some(edge_ref) = ctx.scene.resolve_edge(&name) {
                Some(crate::with_registered_solid_str(edge_ref.handle, |solid| {
                    if circle_axis_enabled() {
                        return super::pattern_edge_axis::resolve(solid, edge_ref.edge_id, &name, &ctx.id, &mut result.notes);
                    }
                    edge_axis(solid, edge_ref.edge_id)
                })?)
            } else {
                ctx.scene
                    .resolve_axis(&name)
                    .map(|axis| (axis.point, axis.direction))
            };
            match resolved {
                Some((point, dir)) => {
                    let center = point.add(dir.scale(center_offset));
                    Ok(Some((dir, center)))
                }
                None => {
                    result.unresolved.push(name);
                    Ok(None)
                }
            }
        }
    }
}

/// An edge's `(start_point, unit_direction)` from its kernel start/end vertices.
/// A zero-length (closed) edge degenerates to `(0,1,0)`, matching the `lengthSq`
/// guard on the polyline chord.
fn edge_axis(solid: &BrepSolid, edge_id: u64) -> Result<(Vec3, Vec3), String> {
    let edge = solid
        .edges
        .iter()
        .find(|edge| edge.id == edge_id)
        .ok_or_else(|| format!("Pattern reference edge id {edge_id} not found"))?;
    let point_of = |vertex_id: u64| {
        solid
            .vertices
            .iter()
            .find(|vertex| vertex.id == vertex_id)
            .map(|vertex| vertex.point)
    };
    let start = point_of(edge.start_vertex_id)
        .ok_or_else(|| format!("edge {edge_id} start vertex missing"))?;
    let end =
        point_of(edge.end_vertex_id).ok_or_else(|| format!("edge {edge_id} end vertex missing"))?;
    let delta = end.sub(start);
    let dir = if delta.length_squared() < 1e-12 {
        Vec3::new(0.0, 1.0, 0.0)
    } else {
        delta.normalized()?
    };
    Ok((start, dir))
}

/// Row-major pure translation `[ I | d ]`.
fn translation_matrix(d: Vec3) -> [f64; 16] {
    [
        1.0, 0.0, 0.0, d.x, //
        0.0, 1.0, 0.0, d.y, //
        0.0, 0.0, 1.0, d.z, //
        0.0, 0.0, 0.0, 1.0,
    ]
}

/// Row-major `T(center) · R(axis, θ) · T(-center) = [ R | center − R·center ]`,
/// with `R` the right-handed Rodrigues rotation about the UNIT `axis` (an
/// axis-angle quaternion → rotation matrix).
fn rotation_about_axis(axis: Vec3, theta: f64, center: Vec3) -> [f64; 16] {
    let (ux, uy, uz) = (axis.x, axis.y, axis.z);
    let (c, s) = (theta.cos(), theta.sin());
    let t = 1.0 - c;
    let r = [
        [t * ux * ux + c, t * ux * uy - s * uz, t * ux * uz + s * uy],
        [t * ux * uy + s * uz, t * uy * uy + c, t * uy * uz - s * ux],
        [t * ux * uz - s * uy, t * uy * uz + s * ux, t * uz * uz + c],
    ];
    let rc = [
        r[0][0] * center.x + r[0][1] * center.y + r[0][2] * center.z,
        r[1][0] * center.x + r[1][1] * center.y + r[1][2] * center.z,
        r[2][0] * center.x + r[2][1] * center.y + r[2][2] * center.z,
    ];
    [
        r[0][0], r[0][1], r[0][2], center.x - rc[0], //
        r[1][0], r[1][1], r[1][2], center.y - rc[1], //
        r[2][0], r[2][1], r[2][2], center.z - rc[2], //
        0.0, 0.0, 0.0, 1.0,
    ]
}

/// Fold a union over `[base, ...clones]`: seed = `base`, then `result =
/// Union(result, clone)` with default (merge-coplanar) options. Frees both
/// transient handles BEFORE propagating a fold error — no leaked intermediates.
fn union_all(base: BrepSolid, clones: Vec<BrepSolid>) -> Result<BrepSolid, String> {
    let options = BooleanOptions::default();
    let mut current = base;
    for clone in clones {
        let running = crate::register_solid_value(current);
        let tool = crate::register_solid_value(clone);
        let folded = crate::with_two_registered_solids(running, tool, |accumulated, next| {
            crate::boolean_operation(accumulated, next, BooleanOperation::Union, &options)
        });
        crate::free_registered_solid(running);
        crate::free_registered_solid(tool);
        current = folded.map_err(|error| format!("Pattern union failed: {error}"))?;
    }
    Ok(current)
}

// ---------------------------------------------------------------------------
// Param readers
// ---------------------------------------------------------------------------

/// `count = Math.max(1, (inputParams.count | 0))` — truncate toward zero, clamp to
/// ≥ 1 (a missing/non-numeric count → `0 | 0` → 1).
/// The part Pattern's count: N bodies IN TOTAL, the seed included, so 1 is
/// the seed alone and 0 is no bodies at all (the seed is taken out too). Only
/// a count that EVALUATES may reach 0: a missing, unevaluable or non-finite
/// count stays 1 as before, so a typo cannot delete the seed. Negative counts
/// read as 0.
fn read_part_count(ctx: &FeatureContext) -> i64 {
    let raw = match ctx.param("count") {
        Some(serde_json::Value::Number(number)) => number.as_f64(),
        Some(serde_json::Value::String(source)) => ctx.env.eval(source).ok(),
        _ => None,
    };
    match raw.filter(|value| value.is_finite()) {
        Some(value) => (value.trunc() as i64).max(0),
        None => 1,
    }
}

pub(crate) fn read_count(ctx: &FeatureContext) -> i64 {
    let raw = match ctx.param("count") {
        Some(serde_json::Value::Number(number)) => number.as_f64().unwrap_or(0.0),
        Some(serde_json::Value::String(source)) => ctx.env.eval(source).unwrap_or(0.0),
        _ => 0.0,
    };
    let truncated = if raw.is_finite() { raw.trunc() as i64 } else { 0 };
    truncated.max(1)
}

/// The `suppressed` instance numbers: a list of numbers, or a string of them
/// separated by commas or spaces (`"3, 5"`). Anything else is ignored.
pub fn suppressed_instances(ctx: &FeatureContext) -> std::collections::BTreeSet<i64> {
    parse_suppressed(ctx.param("suppressed"))
}

pub fn parse_suppressed(value: Option<&serde_json::Value>) -> std::collections::BTreeSet<i64> {
    let mut out = std::collections::BTreeSet::new();
    match value {
        Some(serde_json::Value::Array(items)) => {
            for item in items {
                if let Some(n) = item.as_i64().or_else(|| item.as_str().and_then(|s| s.trim().parse().ok())) {
                    out.insert(n);
                }
            }
        }
        Some(serde_json::Value::String(text)) => {
            for part in text.split(|c: char| c == ',' || c.is_whitespace()) {
                if let Ok(n) = part.trim().parse::<i64>() {
                    out.insert(n);
                }
            }
        }
        Some(serde_json::Value::Number(n)) => {
            if let Some(n) = n.as_i64() {
                out.insert(n);
            }
        }
        _ => {}
    }
    out
}

/// `Number(totalAngleDeg) || 360` — 0 / non-finite → 360.
fn total_angle_deg(ctx: &FeatureContext) -> Result<f64, String> {
    let value = number_param_or(ctx, "totalAngleDeg", 360.0)?;
    Ok(if value == 0.0 || !value.is_finite() {
        360.0
    } else {
        value
    })
}

/// `toFiniteNumber(param, default)`: literal number, expression string, or
/// missing/null/non-finite → `default`.
fn number_param_or(ctx: &FeatureContext, key: &str, default: f64) -> Result<f64, String> {
    Ok(match ctx.param(key) {
        Some(serde_json::Value::Number(number)) => {
            number.as_f64().filter(|value| value.is_finite()).unwrap_or(default)
        }
        Some(serde_json::Value::String(source)) => match ctx.env.eval(source) {
            Ok(value) if value.is_finite() => value,
            _ => default,
        },
        _ => default,
    })
}

/// An option-string param read verbatim (never expression-evaluated), or `default`.
fn option_str(ctx: &FeatureContext, key: &str, default: &str) -> String {
    ctx.string(key).unwrap_or_else(|| default.to_string())
}

/// `normalizeOptionKey`: trim, collapse runs of whitespace/`-` to a single `_`,
/// uppercase. e.g. `"vector distance"` → `"VECTOR_DISTANCE"`.
fn normalize_option(value: &str) -> String {
    let mut out = String::with_capacity(value.len());
    let mut prev_sep = false;
    for ch in value.trim().chars() {
        if ch.is_whitespace() || ch == '-' {
            if !prev_sep {
                out.push('_');
                prev_sep = true;
            }
        } else {
            out.push(ch);
            prev_sep = false;
        }
    }
    out.to_uppercase()
}

/// `toVec3(offset.position || [10,0,0], 10, 0, 0)` — the gizmo translation, with
/// per-component defaults `[10,0,0]`.
fn read_offset_position(ctx: &FeatureContext) -> Result<Vec3, String> {
    let default = [10.0, 0.0, 0.0];
    let position = ctx
        .param("offset")
        .and_then(|offset| offset.get("position"));
    let Some(position) = position else {
        return Ok(Vec3::new(default[0], default[1], default[2]));
    };
    let component = |slot: Option<&serde_json::Value>, fallback: f64| -> Result<f64, String> {
        match slot {
            None | Some(serde_json::Value::Null) => Ok(fallback),
            Some(serde_json::Value::Number(number)) => number
                .as_f64()
                .ok_or_else(|| "offset.position has a non-finite component".to_string()),
            Some(serde_json::Value::String(source)) => ctx
                .env
                .eval(source)
                .map_err(|error| format!("offset.position: {error}")),
            Some(other) => Err(format!("offset.position component must be numeric, found {other}")),
        }
    };
    if let Some(array) = position.as_array() {
        return Ok(Vec3::new(
            component(array.first(), default[0])?,
            component(array.get(1), default[1])?,
            component(array.get(2), default[2])?,
        ));
    }
    if position.is_object() {
        return Ok(Vec3::new(
            component(position.get("x"), default[0])?,
            component(position.get("y"), default[1])?,
            component(position.get("z"), default[2])?,
        ));
    }
    Err("offset.position must be a vec3 array or object".to_string())
}

/// Context-bar applicability ([`crate::feature_pipeline::context_offer`]):
/// selected solids drive `solids`, an edge/face `directionRef`.
pub fn context_applicable(probe: &crate::feature_pipeline::SelectionProbe) -> bool {
    probe.solids > 0 || probe.edges > 0 || probe.faces > 0
}

/// The dialog field-visibility hook ([`crate::feature_hidden_params`]): the
/// params a Pattern dialog hides for its current values. Read the way
/// [`execute`] reads them, so a hidden field is one the run ignores: any `mode`
/// other than LINEAR (case-insensitive, LINEAR when absent) is circular.
pub fn hidden_params(values: &serde_json::Value) -> Vec<&'static str> {
    let mode = values.get("mode").and_then(serde_json::Value::as_str).map(str::to_uppercase);
    mode_hidden_params(mode.as_deref().unwrap_or("LINEAR") == "LINEAR", values)
}

/// The fields LINEAR or circular mode ignores, shared with Pattern Component.
/// LINEAR drops the circular inputs and, of its own, keeps the gizmo `offset`
/// (position only: its rotation and scale rows are dropped) in `transform`
/// input mode, or the direction and distance in `vector distance` mode
/// (any other value reads as `transform`, as [`resolve_linear_delta`] does).
/// Circular drops every linear input.
pub(crate) fn mode_hidden_params(linear: bool, values: &serde_json::Value) -> Vec<&'static str> {
    if !linear {
        return vec!["linearInputMode", "offset", "directionRef", "linearDistance"];
    }
    let mut hidden = vec!["axisRef", "centerOffset", "totalAngleDeg"];
    let input = values.get("linearInputMode").and_then(serde_json::Value::as_str).unwrap_or("vector distance");
    if normalize_option(input) == "VECTOR_DISTANCE" {
        hidden.push("offset");
    } else {
        hidden.extend(["directionRef", "linearDistance", "offset.rotationEuler", "offset.scale"]);
    }
    hidden
}

pub fn schema() -> serde_json::Value {
    serde_json::json!({
    "type": "PATTERN",
    "shortName": "PATTERN",
    "longName": "Pattern",
    "ribbonPath": "Home/Pattern/Pattern",
    "commandSize": "Compact",
    "displayBuilder": false,
    "inputParamsSchema": {
        "id": {
            "type": "string",
            "default_value": null,
            "hint": "unique identifier for the pattern feature"
        },
        "solids": {
            "type": "reference_selection",
            "selectionFilter": [
                "SOLID"
            ],
            "multiple": true,
            "default_value": [],
            "hint": "Select solids to pattern"
        },
        "mode": {
            "type": "options",
            "options": [
                "LINEAR",
                "CIRCULAR"
            ],
            "default_value": "LINEAR",
            "hint": "LINEAR steps the copies along a line; CIRCULAR turns them about an axis. The dialog shows only the chosen mode's inputs"
        },
        "linearInputMode": {
            "type": "options",
            "options": [
                "transform",
                "vector distance"
            ],
            "default_value": "vector distance",
            "optionLabels": {
                "transform": "Offset vector",
                "vector distance": "Direction + distance"
            },
            "label": "Linear step",
            "hint": "LINEAR: how one copy's step to the next is given. `transform` (Offset vector): type the step as X, Y, Z in Step offset. `vector distance` (Direction + distance): pick a Direction and give the Distance along it"
        },
        "count": {
            "type": "number",
            "default_value": 3,
            "step": 1,
            "hint": "Bodies in total, the seed included: 1 is the seed alone, 0 is none (the seed is taken out too)"
        },
        "countMode": {
            "type": "options",
            "options": [
                "count and pitch",
                "count and span"
            ],
            "default_value": "count and pitch",
            "label": "Count mode",
            "hint": "Use the distance/angle as the per-step pitch, or divide it across the full span"
        },
        "offset": {
            "type": "transform",
            "default_value": {
                "position": [
                    10,
                    0,
                    0
                ],
                "rotationEuler": [
                    0,
                    0,
                    0
                ],
                "scale": [
                    1,
                    1,
                    1
                ]
            },
            "label": "Step offset",
            "hint": "LINEAR, Offset vector step: the move from one copy to the next, as X, Y, Z (only the position is used)"
        },
        "directionRef": {
            "type": "reference_selection",
            "selectionFilter": [
                "EDGE",
                "FACE",
                "PLANE"
            ],
            "multiple": false,
            "default_value": null,
            "label": "Direction",
            "hint": format!(
                "LINEAR, Direction + distance step: what the copies step along. {} Empty: world +X",
                common::DIRECTION_FROM_REFERENCE
            )
        },
        "linearDistance": {
            "type": "number",
            "default_value": 10,
            "label": "Distance",
            "hint": "LINEAR, Direction + distance step: the distance between neighbouring copies along Direction (the whole run with count and span)"
        },
        "axisRef": {
            "type": "reference_selection",
            "selectionFilter": [
                "EDGE"
            ],
            "multiple": false,
            "default_value": null,
            "label": "Axis",
            "hint": if circle_axis_enabled() {
                "Choose a straight edge or sketch line, or turn about the normal through the centre of a circle or arc. Leave empty for world +Y through the origin."
            } else {
                "CIRCULAR: the edge or sketch line the copies turn about; the axis runs from its start to its end through its start point. Empty: world +Y through the origin"
            }
        },
        "centerOffset": {
            "type": "number",
            "default_value": 0,
            "hint": "CIRCULAR: how far along the axis from the axis start point the pattern centre sits"
        },
        "totalAngleDeg": {
            "type": "number",
            "default_value": 360,
            "hint": "CIRCULAR: the angle between neighbouring copies, or the whole span with count and span"
        },
        "booleanMode": {
            "type": "options",
            "options": [
                "NONE",
                "UNION"
            ],
            "default_value": "NONE",
            "hint": "Optionally union instances together"
        },
        "suppressed": {
            "type": "string",
            "default_value": "",
            "label": "Suppressed instances",
            "hint": "Instance numbers that make no geometry, e.g. 3, 5 (1 is the source)"
        },
        "nameTemplate": {
            "type": "string",
            "default_value": "",
            "label": "Name template",
            "group": "Instance names",
            "appliesWhen": { "field": "booleanMode", "is": ["NONE"] },
            "hint": "Names every body of the pattern, the source too: {n} is the instance's number, e.g. `Pin {n}`. Empty keeps the `<id>_2`, `<id>_3` names. A name already taken is an error"
        },
        "nameStart": {
            "type": "number",
            "default_value": 1,
            "step": 1,
            "label": "First number",
            "group": "Instance names",
            "appliesWhen": { "field": "booleanMode", "is": ["NONE"] },
            "hint": "The source's {n}; each next instance adds 1 (a second source continues after the first's count). May be an expression, e.g. `pins_y + 1`"
        },
        "namePadTo": {
            "type": "number",
            "default_value": 0,
            "step": 1,
            "label": "Pad to digits of",
            "group": "Instance names",
            "appliesWhen": { "field": "booleanMode", "is": ["NONE"] },
            "hint": "{n} gets leading zeros up to the digit count of this value, e.g. `2 * (pins_x + pins_y)`: 64 gives Pin 01, 100 gives Pin 001. 0: no padding"
        }
    }
})
}

