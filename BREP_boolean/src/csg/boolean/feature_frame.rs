//! A second choice of working frame before solving a binary Boolean.
//! A distinct vertex or edge can lie within the absolute coincidence
//! floor even after the ordinary small-model guard. Move the operands
//! together, leaving the working tolerances and the caller's data alone.

use super::{
    boolean_operation_with_diagnostics, without_perturbation, BooleanOperation, BooleanOptions,
    BrepSolid, KernelOutcome, WorkingScale,
};
use brep_geometry::spatial::{Aabb, Bvh};

/// Minimum resolved separation within the coincidence band. Vertices
/// include the ends of curved edges. Only use a straight edge's *actual*
/// span for interior contacts, never the chord of a curved edge.
fn separation(a: &BrepSolid, b: &BrepSolid, floor: f64, band: f64) -> Option<f64> {
    let points: Vec<_> = a
        .vertices
        .iter()
        .chain(&b.vertices)
        .map(|v| Aabb {
            minimum: v.point,
            maximum: v.point,
        })
        .collect();
    let tree = Bvh::build(&points);
    let mut nearby = Vec::new();
    let mut closest = f64::INFINITY;
    let mut consider = |d: f64| {
        if d > floor && d <= band {
            closest = closest.min(d);
        }
    };
    for (i, &point) in points.iter().enumerate() {
        nearby.clear();
        tree.overlapping_after(point, band, i, &mut nearby);
        for &j in &nearby {
            consider(point.minimum.sub(points[j].minimum).length());
        }
    }
    for edge in a.edges.iter().chain(&b.edges) {
        if edge.degenerate || edge.curve.degree != 1 || edge.curve.control_points.len() != 2 {
            continue;
        }
        let start = edge.curve.evaluate(edge.t0).ok()?;
        let end = edge.curve.evaluate(edge.t1).ok()?;
        nearby.clear();
        tree.overlapping(Aabb::from_points([start, end]), band, &mut nearby);
        for &i in &nearby {
            consider(points[i].minimum.distance_to_segment(start, end, 0.0));
        }
    }
    closest.is_finite().then_some(closest)
}

pub(super) fn try_exact(
    a: &BrepSolid,
    b: &BrepSolid,
    operation: BooleanOperation,
    options: &BooleanOptions,
) -> Option<KernelOutcome<BrepSolid>> {
    if options.tolerances.is_some()
        || options.keep_cells
        || options.imprint.tolerance != options.tolerance
    {
        return None;
    }
    // A diagonal over 64 would engage the large-model guard and undo
    // this choice. Choose the largest power of two below that boundary.
    let mut size = crate::rescale::bounds_of([a, b])?.diagonal();
    if !(size >= crate::rescale::FIRING_DIAGONAL && size < 32.0) {
        return None;
    }
    let mut factor = 1.;
    while size < 32.0 {
        size *= 2.;
        factor *= 2.;
    }
    // The local weld can reach a quarter of a narrow feature. Even
    // that quarter must clear the coincidence floor before we solve.
    // No gap in the search band can do so at small magnifications.
    let usable = crate::feature_scale::FRACTION * factor;
    if usable <= 1. {
        return None;
    }
    let tolerance = options.imprint.tolerance;
    let band = (10. * tolerance).max(crate::tolerance::COINCIDENCE_DISTANCE_FLOOR);
    let gap = separation(a, b, tolerance, band)?;
    if gap * usable <= band {
        return None;
    }
    let trace = crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES");
    if trace {
        eprintln!("boolean feature frame try {operation:?} gap={gap:e} factor={factor}");
    }
    let frame = WorkingScale::at_factor(&[a, b], options, factor).ok()?;
    let mut built = without_perturbation(|| {
        let _units = crate::imprint::loopback::scaled(factor);
        boolean_operation_with_diagnostics(
            &frame.solids[0],
            &frame.solids[1],
            operation,
            &frame.options,
        )
    })
    .ok()?;
    let body = frame.back(&built.value).ok()?;
    if body.shells.is_empty() || !body.validate().is_empty() {
        return None;
    }
    if trace {
        eprintln!("boolean feature frame accepted {operation:?}");
    }
    built.value = body;
    built.diagnostics.count_n("working_scale.fired", 1);
    built
        .diagnostics
        .measure_max("working_scale.factor", factor);
    Some(built)
}

