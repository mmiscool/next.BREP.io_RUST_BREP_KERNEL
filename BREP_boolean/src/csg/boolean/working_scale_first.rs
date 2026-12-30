//! Use the existing power-of-two frame for the first exact attempt on
//! large operands. The fixed 1e-7 pcurve refinement floor then scales with
//! the model, as do the section and weld tolerances. This also keeps the
//! section split and the subsequent fit in the same frame.
//!
//! An active diagonal above 1024 on each binary operand needs a reduction by at least 64 to reach (16, 32].
//! Keep the normal order closer to unit size. Tiny models already run in
//! their working frame first. Neither threshold depends on world position.

use super::{
    solid_signed_volume, without_perturbation, BooleanOperation, BrepSolid, KernelRefusal,
    WorkingScale,
};

// A trimmed face may still carry the entire surface of a remote cutter.
// Certify a large span using points on the operand itself. A full torus
// has a single vertex, but its two seam midpoints span the ring and tube.
// A missed extremum merely keeps the normal model-first order.
fn large_boundary(solid: &BrepSolid) -> bool {
    let mut bounds = crate::Aabb::from_points(solid.vertices.iter().map(|v| v.point));
    if crate::rescale::large_guard_factor(bounds).is_some_and(|f| f <= BINARY_LIMIT) {
        return true;
    }
    // Only the active edges can add samples. A face's untrimmed control
    // net can reach far beyond all of them after a halfspace clip.
    let edges = solid.edges.iter().filter(|e| !e.degenerate);
    let mut hull = bounds;
    for edge in edges.clone() {
        let Ok(box3) = crate::Aabb::from_curve_controls(&edge.curve) else {
            return false;
        };
        hull.include(box3);
    }
    if !crate::rescale::large_guard_factor(hull).is_some_and(|f| f <= BINARY_LIMIT) {
        return false;
    }
    for edge in edges {
        let Ok(mid) = edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * 0.5) else {
            return false;
        };
        bounds.include_point(mid);
    }
    crate::rescale::large_guard_factor(bounds).is_some_and(|f| f <= BINARY_LIMIT)
}

const BINARY_LIMIT: f64 = 1.0 / 64.0;

// The model-scale solver has a closed form for two balls. Reordering
// that solve costs three extra volume integrations for the shortcut.
fn single_sphere(solid: &BrepSolid) -> bool {
    let [shell] = solid.shells.as_slice() else {
        return false;
    };
    let [face] = shell.faces.as_slice() else {
        return false;
    };
    matches!(
        face.surface.analytic(),
        Some(crate::AnalyticSurface::Sphere { .. })
    )
}

pub(super) fn try_exact(
    scaled: &WorkingScale,
    first: &BrepSolid,
    second: &BrepSolid,
    operation: BooleanOperation,
    solve: impl FnOnce() -> Result<BrepSolid, KernelRefusal>,
) -> Option<BrepSolid> {
    if scaled.factor > BINARY_LIMIT || (single_sphere(first) && single_sphere(second)) {
        return None;
    }
    if !large_boundary(first) || !large_boundary(second) {
        if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
            eprintln!(
                "boolean working scale kept native: {:?} factor={}",
                operation, scaled.factor
            );
        }
        return None;
    }
    let answer = checked_attempt(scaled, BINARY_LIMIT, solve)?;
    let a = solid_signed_volume(first).ok()?;
    let b = solid_signed_volume(second).ok()?;
    let v = solid_signed_volume(&answer).ok()?;
    if !plausible_volume(operation, a, b, v) {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!(
            "boolean working scale first: {:?} factor={}",
            operation, scaled.factor
        );
    }
    Some(answer)
}

fn checked_attempt(
    scaled: &WorkingScale,
    limit: f64,
    solve: impl FnOnce() -> Result<BrepSolid, KernelRefusal>,
) -> Option<BrepSolid> {
    if scaled.factor > limit {
        return None;
    }
    let answer = without_perturbation(solve).ok()?;
    // Check after mapping back. A thin intersection may disappear under
    // downscaling, so never short-circuit on an empty or marginal body.
    if answer.shells.is_empty() || !answer.validate().is_empty() {
        return None;
    }
    Some(answer)
}

// Focus on the costly general revolution pairs. A blanket size gate
// also retries ordinary assemblies, where model scale usually succeeds.
fn simple_revolution(body: &BrepSolid) -> bool {
    use crate::AnalyticSurface::*;
    let [shell] = body.shells.as_slice() else {
        return false;
    };
    if body.genus != 0 {
        return false;
    }
    let mut general = false;
    for face in &shell.faces {
        if face.loops.len() != 1 {
            return false;
        }
        match face.surface.analytic() {
            Some(Revolution { .. }) => general = true,
            Some(Plane { .. } | RuledRevolution { .. }) => {}
            _ => return false,
        }
    }
    general
}

/// In a union of several revolutions the same absolute fit floor is paid for
/// every overlapping pair. Try the existing smaller frame when the reduction
/// is at least eightfold (diagonal > 128). Require one exact arrangement.
/// A pairwise retry must still start at model scale.
pub(super) fn try_union(
    scaled: &WorkingScale,
    operands: &[BrepSolid],
    operation: BooleanOperation,
) -> Option<BrepSolid> {
    if !matches!(operation, BooleanOperation::Union) || operands.len() < 3 {
        return None;
    }
    // A closed rim distinguishes the full turns from chains of partial
    // sectors. The latter can meet cap to cap with no volume overlap,
    // so the strict volume guard would discard the whole arrangement.
    let closed_rim = operands.iter().any(|body| {
        body.edges
            .iter()
            .any(|e| !e.degenerate && e.start_vertex_id == e.end_vertex_id)
    });
    if !closed_rim || !operands.iter().all(simple_revolution) {
        return None;
    }
    let answer = checked_attempt(scaled, 1.0 / 8.0, || {
        if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
            eprintln!("nary union working scale attempt factor={}", scaled.factor);
        }
        let _units = crate::imprint::loopback::scaled(scaled.factor);
        let solid =
            crate::imprint::bent_rim::attempted(|| super::boolean_operation_nary_arranged(&scaled.solids, operation, &scaled.options))?;
        scaled.back(&solid)
    })?;
    let (mut sum, mut largest, mut smallest) = (0.0, 0.0_f64, f64::INFINITY);
    for body in operands {
        let v = solid_signed_volume(body).ok()?;
        if !v.is_finite() || v <= 0.0 {
            return None;
        }
        sum += v;
        largest = largest.max(v);
        smallest = smallest.min(v);
    }
    if !strict_volume(
        largest,
        sum,
        smallest,
        sum,
        solid_signed_volume(&answer).ok()?,
    ) {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("nary union working scale first factor={}", scaled.factor);
    }
    Some(answer)
}

fn plausible_volume(operation: BooleanOperation, a: f64, b: f64, v: f64) -> bool {
    let sum = a + b;
    if !sum.is_finite() || !v.is_finite() {
        return false;
    }
    let (lo, hi) = match operation {
        BooleanOperation::Union => (a.max(b), sum),
        BooleanOperation::Subtract => ((a - b).max(0.0), a),
        BooleanOperation::Intersect => (0.0, a.min(b)),
    };
    strict_volume(lo, hi, a.min(b), sum, v)
}

fn strict_volume(lo: f64, hi: f64, smallest: f64, sum: f64, v: f64) -> bool {
    // Near an endpoint, a collapsed sliver can look like a valid empty,
    // unchanged, contained or disjoint result. Defer to model scale there.
    let margin = crate::VOLUME_DRIFT_REL * sum;
    smallest > margin && v > lo + margin && v < hi - margin
}

