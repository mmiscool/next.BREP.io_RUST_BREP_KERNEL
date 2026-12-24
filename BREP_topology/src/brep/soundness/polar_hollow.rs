//! A whole turned skin between two poles, alone or inside a spheroid.
//! Positive weights and strictly increasing axial controls give a strictly
//! increasing axial coordinate (variation diminution applied to each
//! horizontal level). Positive interior radii leave only the two poles
//! and the seam identified. Also check the signed radial Jacobian on
//! every span of the fitted net. A second skin is admitted only when its
//! entire meridian hull is strictly inside the outer half ellipse.
//!
//! A skin on its own does not need the axial order
//! (`BREP_SOUNDNESS_SKIN_BY_TURN`, default off). The checks that remain are on
//! nets, not samples, and prove it by its turn about the midpoint of the poles:
//! - the stored net is the whole net of one full turn of its meridian, so the
//!   angular winding is one, and the skin meets itself only where the
//!   meridian does;
//! - every control strictly between the poles has a positive radius and every
//!   weight is positive, so on every span, the end spans included, only the
//!   poles are on the axis;
//! - every control of a pole's row is one point, the pole, to the slack. The
//!   skin read is the stored net with those rows put exactly there, within the
//!   slack of the stored one as its carrier is of the turn: the stored skin is
//!   certified to the slack, below r;
//! - `outward` bounds the determinant of that net on every whole span. On an
//!   end span the pole's own coefficients are zero, not merely small: they are
//!   det(P, Pu, Pv) at the pole, where the row's P are multiples of one vector
//!   and so is Pu. The others are positive, so the determinant is positive
//!   everywhere short of the pole. It cannot be where the meridian passes
//!   through the midpoint, so none does.
//! The angle about the midpoint, measured from the axis, then rises all the way
//! from one pole to the other, and the poles are points: the meridian is a graph
//! over that angle and does not meet itself. A fitted end that dips past its pole by the fit's
//! noise is such a graph; its axial controls are not in order.
use super::*;

struct Profile {
    origin: Vec3,
    axis: Vec3,
    length: f64,
    rz: Vec<[f64; 2]>,
}

fn profile(surface: &NurbsSurface, scale: f64, band: f64) -> Option<Profile> {
    let rows = &surface.control_points;
    let net = rows.first()?;
    let n = net.len();
    if (surface.degree_u, surface.degree_v) != (2, 2)
        || rows.len() != 9
        || rows.iter().any(|row| row.len() != n)
        || !(5..=1025).contains(&n)
        || surface.knots_v.len() != n + 3
    {
        return None;
    }
    surface.domain_u().ok()?;
    let [lo, hi] = surface.domain_v().ok()?;
    let knots = &surface.knots_v;
    if !(knots.windows(2).all(|k| k[0].is_finite() && k[0] <= k[1])
        && hi.is_finite()
        && lo < hi
        && knots[..3] == [lo; 3]
        && knots[n..] == [hi; 3]
        && knots[3] > lo
        && knots[n - 1] < hi
        && knots[2..=n].windows(3).all(|w| w[2] > w[0]))
    {
        return None;
    }
    let origin = net[0].point().ok()?;
    let chord = net[n - 1].point().ok()?.sub(origin);
    let length = chord.length();
    let axis = chord.normalized().ok()?;
    let radial = |p: Vec3| p.sub(axis.scale(p.dot(axis)));
    let direction = radial(net[n / 2].point().ok()?.sub(origin))
        .normalized()
        .ok()?;
    let mut rz = Vec::with_capacity(n);
    let mut size = length;
    for (i, c) in net.iter().enumerate() {
        let p = c.point().ok()?.sub(origin);
        let (r, z) = (p.dot(direction), p.dot(axis));
        if !(c.w >= 0.1
            && c.w <= 10.0
            && p.sub(axis.scale(z)).sub(direction.scale(r)).length() <= DELTA * scale
            && (i == 0 || i == n - 1 || r > 1e-5 * length))
        {
            return None;
        }
        size = size.max(r);
        rz.push([r, z]);
    }
    if !(length > 0.1 * size && size.is_finite() && scale <= FAR * size && band >= HIDDEN * size) {
        return None;
    }
    // Check the actual rational tensor net against the standard four
    // quarter turns. A recognition tag alone cannot prove a whole turn.
    let curve = NurbsCurve::new(2, knots.clone(), net.clone()).ok()?;
    let turn = crate::make_revolution(origin, axis, &curve, std::f64::consts::TAU).ok()?;
    if surface.knots_u != turn.knots_u
        || turn.control_points.len() != 9
        || !turn
            .control_points
            .iter()
            .flatten()
            .zip(rows.iter().flatten())
            .all(|(a, b)| {
                matches!((a.point(),b.point()), (Ok(p),Ok(q)) if p.sub(q).length() <= DELTA*scale
                && b.w > 0.0 && (a.w-b.w).abs() <= DELTA*b.w)
            })
    {
        return None;
    }
    outward(surface, origin.add(chord.scale(0.5)), size)?;
    Some(Profile {
        origin,
        axis,
        length,
        rz,
    })
}

/// Check the fitted net itself. Radial projection from the midpoint of
/// the poles has signed Jacobian proportional to det(P, Pu, Pv) for
/// homogeneous xyz P relative to that centre (the weight cancels).
/// Each quarter goes once around its quadrant, with the two pole rows
/// and the single shared seam identified by the boundary check. A
/// positive Jacobian throughout makes that degree-one map locally
/// orientation preserving, hence one-to-one away from those boundaries.
fn outward(s: &NurbsSurface, centre: Vec3, scale: f64) -> Option<()> {
    let knots = &s.knots_v;
    let n = s.control_points[0].len();
    for k in 2..n {
        let (lo, hi) = (knots[k], knots[k + 1]);
        if lo == hi {
            continue;
        }
        // Insert either end of this quadratic knot span to multiplicity
        // two. The middle control stays put. The other two are blends.
        let left = (lo - knots[k - 1]) / (hi - knots[k - 1]);
        let right = (hi - lo) / (knots[k + 2] - lo);
        for first in [0, 2, 4, 6] {
            let mut patch = [[Vec3::default(); 3]; 3];
            for (i, row) in patch.iter_mut().enumerate() {
                let xyz = |j: usize| {
                    let c = s.control_points[first + i][j];
                    Vec3::new(c.x, c.y, c.z)
                        .sub(centre.scale(c.w))
                        .scale(1.0 / scale)
                };
                let (a, b, c) = (xyz(k - 2), xyz(k - 1), xyz(k));
                *row = [
                    a.scale(1. - left).add(b.scale(left)),
                    b,
                    b.scale(1. - right).add(c.scale(right)),
                ];
            }
            if !positive_patch(&patch, k == 2, k + 1 == n) {
                return None;
            }
        }
    }
    Some(())
}

/// A biquadratic patch gives a degree (5,5) determinant. Multiply
/// Bernstein polynomials by convolving their binomial-weighted
/// coefficients. Division by the final positive binomials and the
/// factor 2 on both derivatives do not affect the sign. Only at an
/// identified pole is the angular derivative allowed to vanish.
fn positive_patch(p: &[[Vec3; 3]; 3], low: bool, high: bool) -> bool {
    let b = [1., 2., 1.];
    let mut coefficients = [[0.; 6]; 6];
    for i in 0..2 {
        for j in 0..3 {
            let du = p[i + 1][j].sub(p[i][j]).scale(b[j]);
            for k in 0..3 {
                for l in 0..2 {
                    let dv = p[k][l + 1].sub(p[k][l]).scale(b[k]);
                    let normal = du.cross(dv);
                    for x in 0..3 {
                        for y in 0..3 {
                            coefficients[i + k + x][j + l + y] += normal.dot(p[x][y]) * b[x] * b[y];
                        }
                    }
                }
            }
        }
    }
    coefficients.iter().all(|row| {
        row[usize::from(low)..6 - usize::from(high)]
            .iter()
            .all(|&v| v > 1e-10)
    })
}

/// The net with each pole's row put on its pole; `None` where a control of the
/// row is off it by more than the slack.
fn collapsed(surface: &NurbsSurface, scale: f64) -> Option<NurbsSurface> {
    let mut net = surface.clone();
    let last = net.control_points.first()?.len() - 1;
    for at in [0, last] {
        let pole = surface.control_points[0][at].point().ok()?;
        for row in &mut net.control_points {
            let c = &mut row[at];
            if !(c.point().ok()?.sub(pole).length() <= DELTA * scale) {
                return None;
            }
            (c.x, c.y, c.z) = (pole.x * c.w, pole.y * c.w, pole.z * c.w);
        }
    }
    Some(net)
}

/// Whether the skin turns one way about the midpoint of its poles all the way
/// between them (the module's second argument; `profile` has checked the rest).
fn turns(surface: &NurbsSurface, skin: &Profile, scale: f64) -> Option<()> {
    let size = skin.rz.iter().fold(skin.length, |size, at| size.max(at[0]));
    outward(&collapsed(surface, scale)?, skin.origin.add(skin.axis.scale(skin.length * 0.5)), size)
}

fn skin(solid: &BrepSolid, face: &FaceRecord, scale: f64, band: f64) -> Option<Profile> {
    let (poles, sides) = whole_domain_sides(face).ok()?;
    if sides != [true, true]
        || degenerate_sides(solid, &poles).ok()? != [true, true]
        || face.loops[0].coedges.len() != 4
        || face.loops[0]
            .coedges
            .iter()
            .any(|c| c.pcurve.control_points.len() != 2)
        || poles[0].len() != 1
        || poles[1].len() != 1
        || poles[0] == poles[1]
    {
        return None;
    }
    let seam: Vec<_> = face.loops[0]
        .coedges
        .iter()
        .filter(|c| !poles.iter().any(|p| p.contains(&c.edge_id)))
        .collect();
    if !matches!(seam.as_slice(),[a,b] if a.edge_id==b.edge_id && a.forward!=b.forward
        && solid.edges.iter().any(|e| e.id == a.edge_id && !e.degenerate))
    {
        return None;
    }
    profile(&face.surface, scale, band)
}

fn inside(inner: &Profile, outer: &Profile, face: &FaceRecord, scale: f64) -> bool {
    // The outer meridian must be exactly two rational quarter ellipses.
    let s = &face.surface;
    let [a, b, c, d, e] = outer.rz.as_slice() else {
        return false;
    };
    let [r, h] = [c[0], outer.length * 0.5];
    let slack = DELTA * scale;
    let w = s.control_points[0][0].w;
    let weight = w * std::f64::consts::FRAC_1_SQRT_2;
    if !(s.knots_v[3] == s.knots_v[4]
        && r > 0.1 * h
        && [a, b, c, d, e]
            .iter()
            .zip([[0., 0.], [r, 0.], [r, h], [r, 2. * h], [0., 2. * h]])
            .all(|(p, q)| distance(**p, q) <= slack)
        && s.control_points[0]
            .iter()
            .zip([w, weight, w, weight, w])
            .all(|(p, q)| (p.w - q).abs() <= DELTA * w)
        && inner.axis.cross(outer.axis).length() <= DELTA)
    {
        return false;
    }
    let shift = inner.origin.sub(outer.origin);
    let along = shift.dot(outer.axis);
    shift.sub(outer.axis.scale(along)).length() <= slack
        && inner.rz.iter().all(|[rho, z]| {
            (rho / r).hypot((along + z * inner.axis.dot(outer.axis) - h) / h) < 1.0 - 1e-5
        })
}

pub(super) fn certifies(solid: &BrepSolid, scale: f64, band: f64) -> Option<()> {
    if !matches!(solid.shells.len(), 1 | 2) || solid.shells.iter().any(|s| s.faces.len() != 1) {
        return None;
    }
    let mut faces = solid.shells.iter().map(|s| &s.faces[0]);
    let mut face = faces.next()?;
    let mut outer = faces.next();
    if outer.is_some_and(|other| other.surface.knots_v.len() > face.surface.knots_v.len()) {
        std::mem::swap(&mut face, outer.as_mut()?);
    }
    if outer.is_some_and(|shell| !shell.same_sense || face.same_sense) {
        return None;
    }
    let inner = skin(solid, face, scale, band)?;
    let axial = |skin: &Profile| skin.rz.windows(2).all(|p| p[1][1] - p[0][1] > 1e-10 * skin.length);
    let by_turn = || {
        outer.is_none()
            && crate::switch!("BREP_SOUNDNESS_SKIN_BY_TURN", true)
            && turns(&face.surface, &inner, scale).is_some()
    };
    if inner.rz.len() <= 5 || !(axial(&inner) || by_turn()) {
        return None;
    }
    if let Some(face) = outer {
        let shell = skin(solid, face, scale, band)?;
        if !inside(&inner, &shell, face, scale) {
            return None;
        }
    }
    Some(())
}

