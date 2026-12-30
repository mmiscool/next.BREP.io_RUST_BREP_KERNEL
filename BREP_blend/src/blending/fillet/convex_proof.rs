//! Convex along the whole edge, by construction and not at samples.
//!
//! [`scan_dihedral`] reads an edge's sense at stations, and between two of
//! them it says nothing. Where a build may only go ahead on an edge that is
//! convex throughout, the sense is read once and carried along the edge by a
//! proof that the angle between the two faces is ONE all along it. Two pairs
//! have such a proof here:
//!
//! * two affine planes along a straight line;
//! * an affine plane and a round cylinder whose axis is the plane's normal,
//!   along arcs of a circle about that axis.
//!
//! "Affine", "straight" and "round" are identities of the control points, to
//! round-off ([`slack`]); a surface that was only recognised as a cylinder, a
//! cone, a slanting bore or a spline has no proof, and the caller declines.
use super::analyze::{edge_and_faces, scan_dihedral};
use crate::{BrepSolid, NurbsCurve, NurbsSurface, Vec3, Vec4};

/// Relative round-off an identity between numbers near 1 may carry.
const ROUND_OFF: f64 = 1e-12;

/// How far control points may stand from an identity on a feature of size
/// `local`, their coordinates up to `far`: round-off of the feature's own size
/// and the last bits of the coordinates. `None` where those last bits are no
/// longer small against the feature: nothing is shown there.
fn slack(local: f64, far: f64) -> Option<f64> {
    let slack = ROUND_OFF * local + 16.0 * f64::EPSILON * far;
    within(slack, 1e-9 * local).then_some(slack)
}

/// Is `residual` a number, and no larger than `bound`? One that overflowed or
/// came out as no number at all shows nothing, and is not within any bound.
fn within(residual: f64, bound: f64) -> bool {
    residual.is_finite() && bound.is_finite() && residual.abs() <= bound
}

/// The points of a row of controls and their weights as multiples of the
/// first: a common factor of all four coordinates changes no point of the
/// shape, and must not change what is found here. `None` unless every number
/// is finite and every weight positive.
fn poles(controls: &[Vec4]) -> Option<(Vec<Vec3>, Vec<f64>)> {
    let first = controls.first()?.w;
    let mut read = (Vec::with_capacity(controls.len()), Vec::with_capacity(controls.len()));
    for control in controls {
        let (point, weight) = (control.point().ok()?, control.w / first);
        if !(control.w > 0.0 && weight > 0.0 && weight.is_finite() && point.length().is_finite()) {
            return None;
        }
        read.0.push(point);
        read.1.push(weight);
    }
    Some(read)
}

pub(super) fn convex_throughout(solid: &BrepSolid, edge_id: u64) -> bool {
    let Ok((edge, faces)) = edge_and_faces(solid, edge_id) else { return false };
    let [a, b] = faces.as_slice() else { return false };
    one_angle(&edge.curve, &a.surface, &b.surface)
        && scan_dihedral(solid, edge_id).is_ok_and(|profile| profile.samples > 0 && profile.any_convex && !profile.any_concave)
}

/// Do `a` and `b` meet at one angle along the whole of `curve`?
fn one_angle(curve: &NurbsCurve, a: &NurbsSurface, b: &NurbsSurface) -> bool {
    match (plane_normal(a), plane_normal(b)) {
        (Some(_), Some(_)) => straight(curve),
        (Some(normal), None) => round_about(curve, normal, b),
        (None, Some(normal)) => round_about(curve, normal, a),
        (None, None) => false,
    }
}

/// One span of degree 1 between two points of one weight.
fn straight(curve: &NurbsCurve) -> bool {
    curve.degree == 1 && curve.control_points.len() == 2 && poles(&curve.control_points).is_some_and(|(_, weights)| weights[1] == 1.0)
}

/// The unit normal of a surface that is an affine map of its parameters.
fn plane_normal(surface: &NurbsSurface) -> Option<Vec3> {
    let net = &surface.control_points;
    if surface.degree_u != 1 || surface.degree_v != 1 || net.len() != 2 || net.iter().any(|row| row.len() != 2) {
        return None;
    }
    let (points, weights) = poles(&net.concat())?;
    if weights.iter().any(|w| *w != 1.0) {
        return None;
    }
    let [p00, p01, p10, p11] = [0, 1, 2, 3].map(|k| points[k]);
    let twist = p11.sub(p10).sub(p01.sub(p00));
    let far = [p00, p01, p10, p11].iter().fold(0.0_f64, |m, p| m.max(p.length()));
    // The patch is as small as its height over its longer side.
    let (u, v) = (p10.sub(p00), p01.sub(p00));
    let area = u.cross(v);
    let local = area.length() / u.length().max(v.length());
    if !(local > 0.0) || !within(twist.length(), slack(local, far)?) {
        return None;
    }
    area.normalized().ok()
}

/// Is `wall` a round cylinder about an axis along `axis`, and `curve` arcs of
/// a circle about that same axis and of the wall's radius?
fn round_about(curve: &NurbsCurve, axis: Vec3, wall: &NurbsSurface) -> bool {
    let net = &wall.control_points;
    // The net's two rows round the axis, whichever way it is parametrised.
    let rows: Vec<Vec<Vec4>> = if wall.degree_u == 2 && wall.degree_v == 1 && net.iter().all(|row| row.len() == 2) {
        (0..2).map(|j| net.iter().map(|row| row[j]).collect()).collect()
    } else if wall.degree_u == 1 && wall.degree_v == 2 && net.len() == 2 {
        net.clone()
    } else {
        return false;
    };
    let knots = if wall.degree_u == 2 { &wall.knots_u } else { &wall.knots_v };
    let (Some(low), Some(high), Some(rim)) = (Ring::read(&rows[0], knots, axis), Ring::read(&rows[1], knots, axis), Ring::read(&curve.control_points, &curve.knots, axis)) else {
        return false;
    };
    // The second row is the first one moved along the axis, point by point and
    // with one weight pattern: rows that only lie on the same circle, turned
    // against each other, rule a pinched wall and not a cylinder.
    let same_weights = low.weights.len() == high.weights.len() && low.weights.iter().zip(&high.weights).all(|(p, q)| within(p - q, ROUND_OFF * p));
    let Some(slack) = slack(low.radius, low.far.max(high.far)) else { return false };
    let along = axis.scale(high.center.sub(low.center).dot(axis));
    let moved = low.points.len() == high.points.len() && low.points.iter().zip(&high.points).all(|(p, q)| within(q.sub(*p).sub(along).length(), 8.0 * slack));
    curve.degree == 2 && same_weights && moved && along.length() > 1e-6 * low.radius && low.coaxial(&rim, axis)
}

/// Control points that are a circle's arcs, exactly.
struct Ring {
    center: Vec3,
    radius: f64,
    points: Vec<Vec3>,
    /// As multiples of the first.
    weights: Vec<f64>,
    /// The largest distance of a control point from the origin.
    far: f64,
}

impl Ring {
    /// Rational quadratic spans joined at double knots, each the arc of one
    /// circle in one plane normal to `axis`, all turning the same way.
    fn read(controls: &[Vec4], knots: &[f64], axis: Vec3) -> Option<Self> {
        if controls.len() < 3 || controls.len() % 2 == 0 || knots.len() != controls.len() + 3 {
            return None;
        }
        // Bezier spans: a triple knot at both ends, a double one at each joint.
        let n = knots.len();
        let clamped = knots[0] == knots[1] && knots[1] == knots[2] && knots[n - 1] == knots[n - 2] && knots[n - 2] == knots[n - 3];
        let joints: Vec<f64> = knots[2..n - 2].to_vec();
        let inner = &joints[1..joints.len() - 1];
        let paired = inner.len() % 2 == 0 && inner.chunks(2).all(|pair| pair[0] == pair[1]);
        let mut ends = vec![joints[0]];
        ends.extend(inner.iter().step_by(2));
        ends.push(joints[joints.len() - 1]);
        if !clamped || !paired || knots.iter().any(|knot| !knot.is_finite()) || ends.windows(2).any(|pair| !(pair[1] > pair[0])) {
            return None;
        }
        let (points, weights) = poles(controls)?;
        // The first span's circle: its centre lies on the line through the
        // apex and the middle of the chord.
        let (a, apex, b) = (points[0], points[1], points[2]);
        let middle = a.add(b).scale(0.5);
        let (half, rise) = (b.sub(a).scale(0.5), apex.sub(middle));
        if !(rise.length() > 0.0) {
            return None;
        }
        let center = middle.sub(rise.scale(half.dot(half) / rise.dot(rise)));
        let radius = a.sub(center).length();
        let far = points.iter().fold(0.0_f64, |m, p| m.max(p.length()));
        // The centre comes out of the first span, and no better than its arc
        // is long: a sliver of a circle shows nothing.
        if !(half.length() > 1e-2 * radius) {
            return None;
        }
        let tol = 1e2 * slack(radius, far)?;
        let mut turns = Vec::new();
        for span in 0..(controls.len() - 1) / 2 {
            let [a, m, b] = [0, 1, 2].map(|k| points[2 * span + k].sub(center));
            let on_circle = |p: &Vec3| within(p.length() - radius, tol);
            if ![a, m, b].iter().all(|p| within(p.dot(axis), tol)) || !on_circle(&a) || !on_circle(&b) {
                return None;
            }
            // For the arc between a and b, of angle t: the apex is
            // (a + b) / (1 + cos t) and the middle weight cos(t / 2).
            let cos = a.dot(b) / (radius * radius);
            if !(1.0 + cos > 1e-3) || !within(m.sub(a.add(b).scale(1.0 / (1.0 + cos))).length(), 4.0 * tol / (1.0 + cos)) {
                return None;
            }
            let [wa, wm, wb] = [0, 1, 2].map(|k| weights[2 * span + k]);
            if !within(wm * wm / (wa * wb) - 0.5 * (1.0 + cos), 4.0 * tol / radius) {
                return None;
            }
            turns.push(a.cross(b).dot(axis) > 0.0);
        }
        turns.iter().all(|turn| *turn == turns[0]).then_some(Self { center, radius, points, weights, far })
    }

    fn coaxial(&self, other: &Self, axis: Vec3) -> bool {
        let Some(slack) = slack(self.radius.min(other.radius), self.far.max(other.far)) else { return false };
        let tol = 1e2 * slack;
        let apart = other.center.sub(self.center);
        within(apart.sub(axis.scale(apart.dot(axis))).length(), tol) && within(self.radius - other.radius, tol)
    }
}

