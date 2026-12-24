//! A straight trim in parameter space can already trace the right rail but
//! traverse it at the wrong speed. If the other use has that very rail in
//! the same parameter, borrow its speed while staying on the original iso.

use super::{BrepSolid, CoedgeIndex};
use crate::{NurbsCurve, NurbsSurface, Vec4};

pub(super) fn transfer(
    solid: &BrepSolid,
    at: CoedgeIndex,
    uses: &[CoedgeIndex],
    model: f64,
) -> Option<NurbsCurve> {
    let &[first, second] = uses else { return None };
    let other = if at == first {
        second
    } else if at == second {
        first
    } else {
        return None;
    };
    if at.0 != other.0 || at.1 == other.1 {
        return None;
    }
    let read = |(s, f, l, c): CoedgeIndex| {
        let face = &solid.shells[s].faces[f];
        (&face.surface, &face.loops[l].coedges[c])
    };
    let (surface, own) = read(at);
    let (adjacent, donor) = read(other);
    if own.forward == donor.forward || own.edge_id != donor.edge_id {
        return None;
    }
    let p = &own.pcurve;
    if p.degree != 1
        || p.control_points.len() != 2
        || !unit_clamped(p)
        || !unit_clamped(&donor.pcurve)
    {
        return None;
    }
    let (a, b) = (p.control_points[0], p.control_points[1]);
    let free_u = match (a.x == b.x, a.y == b.y) {
        (false, true) => true,
        (true, false) => false,
        _ => return None,
    };
    let reversed = donor.pcurve.reversed().ok()?;
    if reversed.domain().ok()? != donor.pcurve.domain().ok()? || !unit_clamped(&reversed) {
        return None;
    }
    let mut fits = [true, false].into_iter().filter_map(|donor_u| {
        correspondence(surface, p, free_u, adjacent, &reversed, donor_u, model)
    });
    let fit = fits.next()?;
    fits.next().is_none().then_some(fit)
}

fn coordinates(p: Vec4, free_u: bool) -> (f64, f64) {
    if free_u {
        (p.x, p.y)
    } else {
        (p.y, p.x)
    }
}

// Boehm insertion counts nearby knots as identical. Only refine vectors
// whose distinct knots are unambiguous under that same convention.
fn distinct_spans(c: &NurbsCurve) -> bool {
    c.knots
        .windows(2)
        .all(|w| w[0] == w[1] || w[1] - w[0] > crate::KNOT_IDENTITY_TOL)
}

fn unit_clamped(c: &NurbsCurve) -> bool {
    let Ok([a, b]) = c.domain() else { return false };
    a < b
        && c.degree > 0
        && distinct_spans(c)
        && c.knots
            .windows(c.degree + 1)
            .all(|w| w[0] == a || w[0] == b || w[0] != w[c.degree])
        && c.knots.iter().take(c.degree + 1).all(|&t| t == a)
        && c.knots.iter().rev().take(c.degree + 1).all(|&t| t == b)
        && c.control_points.iter().all(|p| p.w == 1. && p.z == 0.)
}

fn correspondence(
    surface: &NurbsSurface,
    old: &NurbsCurve,
    free_u: bool,
    adjacent: &NurbsSurface,
    donor: &NurbsCurve,
    donor_u: bool,
    model: f64,
) -> Option<NurbsCurve> {
    let (start, level) = coordinates(old.control_points[0], free_u);
    let (end, _) = coordinates(old.control_points[1], free_u);
    let points = &donor.control_points;
    let (first, height) = coordinates(*points.first()?, donor_u);
    let (last, _) = coordinates(*points.last()?, donor_u);
    if start != first || end != last {
        return None;
    }
    // Strictly ordered unit-weight controls make the new free coordinate
    // monotone between exactly the same endpoints, with no change of image.
    let mut previous = start;
    let mut drift = 0.0_f64;
    let mut net = Vec::with_capacity(points.len());
    for (i, &p) in points.iter().enumerate() {
        let (t, v) = coordinates(p, donor_u);
        let advances = if end > start {
            t > previous
        } else {
            t < previous
        };
        if !v.is_finite() || (i != 0 && !advances) {
            return None;
        }
        previous = t;
        drift = drift.max((v - height).abs());
        let (x, y) = if free_u { (t, level) } else { (level, t) };
        net.push(Vec4 { x, y, z: 0., w: 1. });
    }
    let rail = iso(surface, free_u, level)?;
    let reference = iso(adjacent, donor_u, height)?;
    let [lo, hi] = rail.domain().ok()?;
    if start.min(end) < lo || start.max(end) > hi {
        return None;
    }

    // The donor may carry rounding noise in its fixed coordinate. For a
    // linear transverse chart, the derivative is bounded over every span
    // by the largest ruling control difference per parameter unit.
    let (degree, knots) = if donor_u {
        (adjacent.degree_v, &adjacent.knots_v)
    } else {
        (adjacent.degree_u, &adjacent.knots_u)
    };
    if degree != 1 || knots.len() != 4 || !(knots[2] > knots[1]) {
        return None;
    }
    if adjacent.control_points.iter().flatten().any(|p| p.w != 1.)
        || points.iter().any(|&p| {
            let v = coordinates(p, donor_u).1;
            v < knots[1] || v > knots[2]
        })
    {
        return None;
    }
    let low = iso(adjacent, donor_u, knots[1])?;
    let high = iso(adjacent, donor_u, knots[2])?;
    let mut length = 0.0_f64;
    for (p, q) in low.control_points.iter().zip(&high.control_points) {
        length = length.max(p.point().ok()?.sub(q.point().ok()?).length());
    }
    let drift = drift / (knots[2] - knots[1]) * length;
    same_rail(rail, reference, drift, model)?;
    NurbsCurve::new(donor.degree, donor.knots.clone(), net).ok()
}

fn iso(s: &NurbsSurface, free_u: bool, at: f64) -> Option<NurbsCurve> {
    let [lo, hi] = if free_u { s.domain_v() } else { s.domain_u() }.ok()?;
    if !(lo <= at && at <= hi) {
        return None;
    }
    if free_u {
        s.iso_curve_v(at)
    } else {
        s.iso_curve_u(at)
    }
    .ok()
}

fn refine(mut c: NurbsCurve, knots: &[f64]) -> Option<NurbsCurve> {
    let [lo, hi] = c.domain().ok()?;
    let mut i = 0;
    while i < knots.len() {
        let k = knots[i];
        let count = knots[i..].partition_point(|&t| t == k);
        if count == 0 {
            return None;
        }
        if lo < k && k < hi {
            let have = c.knots.partition_point(|&t| t <= k) - c.knots.partition_point(|&t| t < k);
            if have < count {
                c = c.insert_knot(k, count - have).ok()?;
            }
        }
        i += count;
    }
    Some(c)
}

// On a common polynomial basis the control differences bound the entire
// curve difference. Allow only arithmetic roundoff, capped by the model bar.
fn same_rail(a: NurbsCurve, b: NurbsCurve, drift: f64, model: f64) -> Option<()> {
    if a.degree != b.degree
        || a.domain().ok()? != b.domain().ok()?
        || !distinct_spans(&a)
        || !distinct_spans(&b)
        || a.control_points
            .iter()
            .chain(b.control_points.iter())
            .any(|p| p.w != 1.)
    {
        return None;
    }
    // Coincident knots must agree exactly after insertion. A near-coincident
    // pair which insertion canonicalizes to one knot fails that check.
    let a = refine(a, &b.knots)?;
    let b = refine(b, &a.knots)?;
    if a.knots != b.knots {
        return None;
    }
    let mut magnitude = 0.0_f64;
    let mut gap = 0.0_f64;
    for (p, q) in a.control_points.iter().zip(&b.control_points) {
        if p.w != 1. || q.w != 1. {
            return None;
        }
        let (p, q) = (p.point().ok()?, q.point().ok()?);
        magnitude = magnitude.max(p.length()).max(q.length());
        gap = gap.max(p.sub(q).length());
    }
    (magnitude.is_finite()
        && model.is_finite()
        && gap + drift <= model.min(64. * f64::EPSILON * magnitude))
    .then_some(())
}

