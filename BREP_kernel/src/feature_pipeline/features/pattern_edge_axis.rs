//! An axis pick describes a line or the normal through a circular rim.
//! Use the trimmed interval, including when the edge shares its carrier.
use crate::{topology::EdgeRecord, BrepSolid, Vec3};

pub(super) fn resolve(
    solid: &BrepSolid,
    id: u64,
    name: &str,
    feature: &str,
    notes: &mut Vec<String>,
) -> Result<(Vec3, Vec3), String> {
    let edge = solid
        .edges
        .iter()
        .find(|e| e.id == id)
        .ok_or_else(|| format!("Pattern reference edge {name} (id {id}) not found"))?;
    let refuse = || {
        format!("Pattern axis edge {name} (id {id}) has no unambiguous axis. Pick a straight edge, circle or circular arc.")
    };
    if edge.degenerate {
        return Err(refuse());
    }
    let curve = &edge.curve;
    let first = curve.evaluate(edge.t0).map_err(|_| refuse())?;
    let last = curve.evaluate(edge.t1).map_err(|_| refuse())?;
    let length = last.sub(first).length();
    // Preserve the vertex-based line exactly, including its direction. A
    // short but resolvable line must not hit the legacy +Y branch.
    if edge.start_vertex_id != edge.end_vertex_id
        && length.is_finite()
        && curve
            .straight_segment(32. * f64::EPSILON * length)
            .is_some()
    {
        let vertex = |id| {
            solid
                .vertices
                .iter()
                .find(|v| v.id == id)
                .map(|v| v.point)
                .ok_or_else(refuse)
        };
        let a = vertex(edge.start_vertex_id)?;
        let delta = vertex(edge.end_vertex_id)?.sub(a);
        if !delta.length_squared().is_finite() {
            return Err(refuse());
        }
        return Ok((a, delta.normalized().map_err(|_| refuse())?));
    }
    let axis = circle_axis(edge).ok_or_else(refuse)?;
    notes.push(format!("Pattern {feature} copies moved because circular edge {name} now defines an axis through its centre, perpendicular to its plane."));
    Ok(axis)
}

fn circle_axis(edge: &EdgeRecord) -> Option<(Vec3, Vec3)> {
    let curve = &edge.curve;
    let (start, end) = (edge.t0, edge.t1);
    if !(end > start) {
        return None;
    }
    let at = |f| curve.evaluate(start + (end - start) * f).ok();
    let a = at(0.)?;
    let b = at(1. / 3.)?;
    let c = at(2. / 3.)?;
    let extent = b
        .sub(a)
        .length()
        .max(c.sub(a).length())
        .max(c.sub(b).length());
    // Origin distance enters only as an allowance for evaluating rational
    // poles at large coordinates. Decline if it obscures the curvature.
    let rounding = 16. * f64::EPSILON * a.length();
    let tolerance = 1e-9 * extent + rounding;
    if !(b.sub(a).cross(c.sub(a)).length() > 32. * tolerance * extent) {
        return None;
    }
    // The shared circumcentre fit checks both radii and plane distance at
    // 65 stations. Also sample each active span to catch local deviations
    // between stations on imported splines.
    let circle = crate::recognize_circle(curve, start, end, tolerance)?;
    for knots in curve.knots.windows(2) {
        let lo = knots[0].max(start);
        let hi = knots[1].min(end);
        if hi <= lo {
            continue;
        }
        for f in [0., 0.25, 0.5, 0.75] {
            let d = curve.evaluate(lo + (hi - lo) * f).ok()?.sub(circle.centre);
            if !((d.length() - circle.radius).abs() <= tolerance
                && d.dot(circle.axis).abs() <= tolerance)
            {
                return None;
            }
        }
    }
    Some((circle.centre, circle.axis))
}
