//! Limit the patch sampling demand to knot spans that can reach a moved edge.
//! The old pcurve can end before the new corner, so it cannot bound this search.

use super::{EdgeRecord, NurbsSurface};
use crate::{Aabb, Vec3, Vec4};

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_INCIDENCE_LOCAL_SPAN", true)
}

// A positive-weight surface on a span lies in the hull of its degree + 1
// active control rows, including every column. Keep the full interval between
// the first and last possible contacts, plus one nonempty span on either side.
fn range(knots: &[f64], degree: usize, rows: &[Aabb], edge: Aabb) -> Option<[f64; 2]> {
    if degree == 0 || degree >= rows.len() || knots.len() != rows.len() + degree + 1 {
        return None;
    }
    let mut spans = rows.windows(degree + 1).enumerate().filter_map(|(i, active)| {
        let k = i + degree;
        if knots[k] >= knots[k + 1] {
            return None;
        }
        let mut hull = Aabb::empty();
        for row in active {
            hull.include(*row);
        }
        hull.intersects_exact(edge).then_some(k)
    });
    let first = spans.next()?;
    let last = spans.next_back().unwrap_or(first);
    let low = knots[..first].iter().rev().find(|&&k| k < knots[first]).copied().unwrap_or(knots[first]);
    let high = knots[last + 2..].iter().find(|&&k| k > knots[last + 1]).copied().unwrap_or(knots[last + 1]);
    Some([low, high])
}

pub(super) fn window(surface: &NurbsSurface, edge: &EdgeRecord, margin: f64) -> Option<[[f64; 2]; 2]> {
    fn point(pole: Vec4) -> Option<Vec3> {
        let p = pole.point().ok()?;
        (pole.w > 0. && pole.w.is_finite() && p.x.is_finite() && p.y.is_finite() && p.z.is_finite()).then_some(p)
    }
    let [low, high] = edge.curve.domain().ok()?;
    if ![edge.t0, edge.t1].iter().all(|t| (low..=high).contains(t)) || !margin.is_finite() {
        return None;
    }
    let mut bounds = Aabb::empty();
    for pole in &edge.curve.control_points {
        bounds.include_point(point(*pole)?);
    }
    let mut rows = vec![Aabb::empty(); surface.control_points.len()];
    let mut columns = vec![Aabb::empty(); surface.control_points.first()?.len()];
    for (row, poles) in rows.iter_mut().zip(&surface.control_points) {
        if poles.len() != columns.len() {
            return None;
        }
        for (column, pole) in columns.iter_mut().zip(poles) {
            let p = point(*pole)?;
            row.include_point(p);
            column.include_point(p);
        }
    }
    // Include both the caller's distance band and a full span at the
    // sampling limit. Pad the box for roundoff at large placements too.
    let magnitude = bounds.minimum.length().max(bounds.maximum.length());
    let padded = bounds.expanded(margin.max(64. * f64::EPSILON * magnitude));
    Some([
        range(&surface.knots_u, surface.degree_u, &rows, padded)?,
        range(&surface.knots_v, surface.degree_v, &columns, padded)?,
    ])
}
