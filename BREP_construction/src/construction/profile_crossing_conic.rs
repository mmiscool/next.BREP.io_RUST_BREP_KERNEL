//! A loop of segments and conic arcs shown clear without sampling it.
//!
//! A clamped piece of degree one or two with positive weights lies in the
//! hull of its two or three control points and turns one way inside it, so
//! it does not meet itself. The loop is clear when the hulls of pieces that
//! are not neighbours stand apart, and neighbours lie on opposite sides of a
//! line through their joint, each leaving it at a slope. A hit here is never
//! a refusal: whatever is not shown clear goes to the scan.
use super::dist;
use crate::{NurbsCurve, Vec3};

type Flat = [f64; 2];

/// The switch (default off).
pub(super) fn enabled() -> bool {
    crate::switch!("BREP_PROFILE_CROSSING_CONIC", true)
}

/// The least slope at which neighbours leave the line between them. It keeps
/// them apart by far more than the scan's overlap band once they are out of
/// the joint's own disc.
const SLOPE: f64 = 0.1;

/// Whether `curves` is shown to be a loop that neither crosses nor retraces
/// itself. `flat` is an isometry of the loop's plane.
pub(super) fn loop_clear(curves: &[NurbsCurve], flat: &dyn Fn(Vec3) -> Flat, perimeter: f64) -> bool {
    if !(1e-60..1e60).contains(&perimeter) {
        return false;
    }
    let guard = 1e-7 * perimeter;
    let Some(pieces) = pieces(curves, flat, perimeter) else { return false };
    let count = pieces.len();
    // Two pieces share both joints, which no one line parts.
    if !(3..=256).contains(&count) {
        return false;
    }
    for i in 0..count {
        let next = (i + 1) % count;
        if dist(pieces[i][pieces[i].len() - 1], pieces[next][0]) > 1e-10 * perimeter
            || !turns_gently(&pieces[i], guard)
            || !part_at_joint(&pieces[i], &pieces[next])
        {
            return false;
        }
        for j in i + 2..count {
            if (j + 1) % count != i && !apart(&pieces[i], &pieces[j], guard) {
                return false;
            }
        }
    }
    true
}

/// The control points of every polynomial piece, or `None` where a curve is
/// not made of clamped segments and conics.
fn pieces(curves: &[NurbsCurve], flat: &dyn Fn(Vec3) -> Flat, perimeter: f64) -> Option<Vec<Vec<Flat>>> {
    let mut pieces = Vec::new();
    for curve in curves {
        let degree = curve.degree;
        let controls = &curve.control_points;
        if !(1..=2).contains(&degree) || controls.len() < degree + 1 || (controls.len() - 1) % degree != 0 {
            return None;
        }
        let spans = (controls.len() - 1) / degree;
        // Each knot held `degree` times, the ends once more.
        let knots = &curve.knots;
        if knots.len() != controls.len() + degree + 1 || knots[0] != knots[1] || knots[knots.len() - 1] != knots[knots.len() - 2] {
            return None;
        }
        let held = |span: usize| &knots[1 + span * degree..1 + (span + 1) * degree];
        if (0..=spans).any(|s| held(s).iter().any(|k| *k != held(s)[0]) || (s > 0 && held(s)[0] <= held(s - 1)[0])) {
            return None;
        }
        let mut points = Vec::with_capacity(controls.len());
        for control in controls {
            if !(control.w > 0.0 && control.w.is_finite()) {
                return None;
            }
            let p = control.point().ok()?;
            // Coordinates that leave the scan's own bands resolved.
            if [p.x, p.y, p.z].iter().any(|v| !(v.abs() * (128.0 * f64::EPSILON) < 1e-10 * perimeter)) {
                return None;
            }
            points.push(flat(p));
        }
        pieces.extend((0..spans).map(|s| points[s * degree..=(s + 1) * degree].to_vec()));
    }
    Some(pieces)
}

fn delta(a: Flat, b: Flat) -> Flat {
    [b[0] - a[0], b[1] - a[1]]
}

fn dot(a: Flat, b: Flat) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

/// Long enough to tell its ends apart, and no hairpin: a control triangle
/// that folds back on itself holds an arc whose two arms nearly meet.
fn turns_gently(piece: &[Flat], guard: f64) -> bool {
    let sides = piece.windows(2).map(|w| dist(w[0], w[1])).collect::<Vec<_>>();
    if sides.iter().any(|&side| !(side > 16.0 * guard)) || !(dist(piece[0], piece[piece.len() - 1]) > 16.0 * guard) {
        return false;
    }
    piece.len() == 2 || dot(delta(piece[0], piece[1]), delta(piece[1], piece[2])) > -0.95 * sides[0] * sides[1]
}

/// A line through the joint with all of `before` on one side and all of
/// `after` on the other, each at a slope of at least [`SLOPE`].
fn part_at_joint(before: &[Flat], after: &[Flat]) -> bool {
    let joint = after[0];
    let unit = |p: Flat| {
        let (d, length) = (delta(joint, p), dist(joint, p));
        [d[0] / length, d[1] / length]
    };
    let back = before[..before.len() - 1].iter().map(|&p| unit(p)).collect::<Vec<_>>();
    let ahead = after[1..].iter().map(|&p| unit(p)).collect::<Vec<_>>();
    // The line's normal: halfway between any way ahead and any way back.
    ahead.iter().any(|a| {
        back.iter().any(|b| {
            let normal = delta(*b, *a);
            let length = normal[0].hypot(normal[1]);
            length > SLOPE
                && ahead.iter().all(|&p| dot(normal, p) >= SLOPE * length)
                && back.iter().all(|&p| dot(normal, p) <= -SLOPE * length)
        })
    })
}

/// Two hulls with a line between them, `guard` clear on each axis tried: the
/// sides' normals decide it for convex polygons, the sides themselves settle
/// two that lie in one line.
fn apart(a: &[Flat], b: &[Flat], guard: f64) -> bool {
    let parted = |side: Flat, normal: Flat| {
        let length = side[0].hypot(side[1]);
        [side, normal].into_iter().any(|axis| {
            let reach = |points: &[Flat]| {
                points.iter().map(|&p| dot(axis, p)).fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), x| (l.min(x), h.max(x)))
            };
            let ((al, ah), (bl, bh)) = (reach(a), reach(b));
            al > bh + guard * length || bl > ah + guard * length
        })
    };
    [a, b].into_iter().any(|hull| {
        (0..hull.len()).any(|k| {
            let side = delta(hull[k], hull[(k + 1) % hull.len()]);
            parted(side, [-side[1], side[0]])
        })
    })
}

