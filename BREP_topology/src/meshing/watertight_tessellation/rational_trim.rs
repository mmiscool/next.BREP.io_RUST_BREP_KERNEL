//! Span-wise quotient derivative bounds for periodic rational spline trims.

use super::{FaceRecord, scan_mesh::{self, SplineBound}};
use crate::{NurbsSurface, Vec3, Vec4, env_read::Mode};
use std::ops::Range;

pub(super) fn mode() -> Mode {
    crate::mode_switch!("BREP_TESS_CERTIFIED_PERIODIC_RATIONAL_TRIM", true)
}

pub(super) fn eligible(face: &FaceRecord) -> bool {
    let surface = &face.surface;
    if surface.analytic().is_some() || !matches!(surface.closed_directions(), Ok((true, false) | (false, true))) {
        return false;
    }
    let Some(first) = surface.control_points.first().and_then(|row| row.first()) else {
        return false;
    };
    surface.control_points.iter().flatten().any(|point| point.w != first.w)
}

pub(super) fn recognize(surface: &NurbsSurface) -> Option<SplineBound> {
    let net = &surface.control_points;
    let (p, q) = (surface.degree_u, surface.degree_v);
    let (rows, columns) = (net.len(), net.first()?.len());
    let (ku, kv) = (&surface.knots_u, &surface.knots_v);
    if p == 0 || q == 0 || rows <= p || columns <= q
        || net.iter().any(|row| row.len() != columns)
        || net.iter().flatten().any(|point| !point.w.is_finite() || point.w <= 0.0 || !xyz(*point).length().is_finite())
        || !smooth_domain(ku, p, rows) || !smooth_domain(kv, q, columns)
    {
        return None;
    }
    let closed = surface.closed_directions().ok()?;
    let periodic_axis = match closed {
        (true, false) if net[0].iter().zip(&net[rows - 1]).all(|(&a, &b)| identical(a, b)) => 0,
        (false, true) if net.iter().all(|row| identical(row[0], row[columns - 1])) => 1,
        _ => return None,
    };

    let du = u_derivatives(net, p, ku);
    let dv = v_derivatives(net, q, kv);
    let duu = u_derivatives(&du, p - 1, &ku[1..ku.len() - 1]);
    let duv = v_derivatives(&du, q, kv);
    let dvv = v_derivatives(&dv, q - 1, &kv[1..kv.len() - 1]);

    let seam_indices: Vec<_> = match periodic_axis {
        0 => (0..columns).map(|j| (net[0][j], du[0][j], du[rows - 2][j])).collect(),
        _ => (0..rows).map(|i| (net[i][0], dv[i][0], dv[i][columns - 2])).collect(),
    };
    let seam_origin = seam_indices.first()?.0.point().ok()?;
    let seam_hull = hull(seam_indices.iter().map(|&(point, _, _)| point), seam_origin)?;
    // The position and weight functions agree across the seam. The jump in
    // S_i is (jump(X_i) - S * jump(w_i)) / w in a translated frame.
    let mut jump = Magnitude::default();
    for (_, next, previous) in seam_indices {
        jump.include(next.add(previous.scale(-1.0)), seam_origin);
    }
    let seam_jump = jump.quotient(seam_hull);

    let mut table = Vec::with_capacity((rows - p) * (columns - q));
    for k in p..rows {
        for l in q..columns {
            let origin = net[k - p][l - q].point().ok()?;
            let active = |u: Range<usize>, v: Range<usize>| u.flat_map(move |i| v.clone().map(move |j| net[i][j]));
            let hull = hull(active(k - p..k + 1, l - q..l + 1), origin)?;
            let u = partial(&du, k - p..k, l - q..l + 1, origin);
            let v = partial(&dv, k - p..k + 1, l - q..l, origin);
            let uu = partial(&duu, k - p..k - 1, l - q..l + 1, origin);
            let uv = partial(&duv, k - p..k, l - q..l, origin);
            let vv = partial(&dvv, k - p..k + 1, l - q..l - 1, origin);
            let su = u.quotient(hull);
            let sv = v.quotient(hull);
            // Twice differentiating w * S = X gives
            // w * S_ij = X_ij - S * w_ij - S_i * w_j - S_j * w_i.
            let bounds = [
                uu.quotient(hull) + 2.0 * su * u.weight / hull.1,
                uv.quotient(hull) + (su * v.weight + sv * u.weight) / hull.1,
                vv.quotient(hull) + 2.0 * sv * v.weight / hull.1,
            ];
            if !bounds.iter().all(|bound| bound.is_finite()) {
                return None;
            }
            table.push(bounds);
        }
    }
    seam_jump.is_finite().then(|| SplineBound::periodic_rational(surface, table, periodic_axis, seam_jump))
}

fn smooth_domain(knots: &[f64], degree: usize, count: usize) -> bool {
    if knots.len() != count + degree + 1 || knots.iter().any(|k| !k.is_finite())
        || knots.windows(2).any(|pair| pair[0] > pair[1])
        || knots[degree] >= knots[count]
    {
        return false;
    }
    let (lo, hi) = (knots[degree], knots[count]);
    // The quotient is C1 on each period. Endpoint clamping is needed for
    // the exact control-row identity check and the one-sided seam jump.
    knots[..degree].iter().all(|&k| k == lo)
        && knots[count + 1..].iter().all(|&k| k == hi)
        && !knots.windows(degree).any(|run| {
            let k = run[0];
            lo < k && k < hi && k == run[degree - 1]
        })
}

fn u_derivatives(net: &[Vec<Vec4>], degree: usize, knots: &[f64]) -> Vec<Vec<Vec4>> {
    net.windows(2).enumerate().map(|(i, rows)| {
        rows[0].iter().zip(&rows[1]).map(|(&a, &b)| {
            derivative(a, b, degree, knots[i + degree + 1] - knots[i + 1])
        }).collect()
    }).collect()
}

fn v_derivatives(net: &[Vec<Vec4>], degree: usize, knots: &[f64]) -> Vec<Vec<Vec4>> {
    net.iter().map(|row| row.windows(2).enumerate().map(|(j, pair)| {
        derivative(pair[0], pair[1], degree, knots[j + degree + 1] - knots[j + 1])
    }).collect()).collect()
}

fn derivative(a: Vec4, b: Vec4, degree: usize, span: f64) -> Vec4 {
    b.add(a.scale(-1.0)).scale(if span > 0.0 { degree as f64 / span } else { 0.0 })
}

fn xyz(p: Vec4) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

fn identical(a: Vec4, b: Vec4) -> bool {
    a.x == b.x && a.y == b.y && a.z == b.z && a.w == b.w
}

// Positive weights make S a convex combination of the Cartesian controls.
// Return its enclosing radius about our origin and a lower weight bound.
fn hull(points: impl Iterator<Item = Vec4>, origin: Vec3) -> Option<(f64, f64)> {
    let mut radius = 0.0f64;
    let mut minimum = f64::INFINITY;
    for point in points {
        let cartesian = point.point().ok()?;
        let pad = 256.0 * f64::EPSILON * (1.0 + origin.length() + cartesian.length());
        radius = radius.max(cartesian.sub(origin).length() + pad);
        minimum = minimum.min(point.w);
    }
    let minimum = minimum * (1.0 - 256.0 * f64::EPSILON);
    (minimum.is_finite() && minimum > 0.0 && radius.is_finite()).then_some((radius, minimum))
}

#[derive(Default)]
struct Magnitude {
    position: f64,
    weight: f64,
}

impl Magnitude {
    fn include(&mut self, control: Vec4, origin: Vec3) {
        let translated = xyz(control).sub(origin.scale(control.w));
        let pad = 256.0 * f64::EPSILON * (1.0 + xyz(control).length() + origin.length() * control.w.abs());
        self.position = self.position.max(translated.length() + pad);
        self.weight = self.weight.max(control.w.abs() * (1.0 + 256.0 * f64::EPSILON));
    }

    fn quotient(&self, (radius, minimum): (f64, f64)) -> f64 {
        (self.position + radius * self.weight) / minimum
    }
}

fn partial(net: &[Vec<Vec4>], rows: Range<usize>, columns: Range<usize>, origin: Vec3) -> Magnitude {
    let mut bound = Magnitude::default();
    for i in rows {
        for j in columns.clone() {
            bound.include(net[i][j], origin);
        }
    }
    bound
}

/// The spiral annulus has a cut drawn twice in its parameter cover. Its
/// endpoints are real trim stations. Its interior belongs to this face,
/// so both copies can take one common list of new surface positions.
pub(super) fn refine_cut(
    bound: &SplineBound,
    face: &FaceRecord,
    cuts: [[usize; 2]; 2],
    vertices: &mut Vec<super::FaceVertex>,
    triangles: &mut Vec<[usize; 3]>,
    boundary: &mut rustc_hash::FxHashSet<(usize, usize)>,
    chord: f64,
) -> bool {
    CutRefinement {
        bound, face, vertices, triangles, boundary, chord, residuals: Vec::new(),
    }.refine(cuts, 10)
}

struct CutRefinement<'a> {
    bound: &'a SplineBound,
    face: &'a FaceRecord,
    vertices: &'a mut Vec<super::FaceVertex>,
    triangles: &'a mut Vec<[usize; 3]>,
    boundary: &'a mut rustc_hash::FxHashSet<(usize, usize)>,
    chord: f64,
    residuals: Vec<Option<f64>>,
}

impl CutRefinement<'_> {
    fn refine(&mut self, cuts: [[usize; 2]; 2], depth: usize) -> bool {
        let [[a, b], [c, d]] = cuts;
        if self.vertices[a].position.sub(self.vertices[c].position).length() != 0.0
            || self.vertices[b].position.sub(self.vertices[d].position).length() != 0.0
        {
            return false;
        }
        if cuts.iter().all(|&[a, b]| {
            scan_mesh::spline_triangle_bound(
                self.bound, self.face, self.vertices, [a, b, b], &mut self.residuals, Some(self.chord),
            ).is_some_and(|bound| bound <= self.chord)
        }) {
            return true;
        }
        if depth == 0 {
            return false;
        }
        let uv = cuts.map(|[a, b]| {
            let (a, b) = (self.vertices[a].uv, self.vertices[b].uv);
            [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5]
        });
        let Ok(position) = self.face.surface.evaluate_extended(uv[0][0], uv[0][1]) else {
            return false;
        };
        let Some(m) = self.split(cuts[0], super::FaceVertex { uv: uv[0], position }) else {
            return false;
        };
        let Some(n) = self.split(cuts[1], super::FaceVertex { uv: uv[1], position }) else {
            return false;
        };
        self.refine([[a, m], [c, n]], depth - 1) && self.refine([[m, b], [n, d]], depth - 1)
    }

    fn split(&mut self, [a, b]: [usize; 2], point: super::FaceVertex) -> Option<usize> {
        let key = |i: usize, j: usize| (i.min(j), i.max(j));
        let old = key(a, b);
        if !self.boundary.contains(&old) {
            return None;
        }
        let mut uses = self.triangles.iter().enumerate().filter_map(|(index, triangle)| {
            (0..3).find(|&i| key(triangle[i], triangle[(i + 1) % 3]) == old).map(|i| (index, i))
        });
        let (triangle, first) = uses.next()?;
        if uses.next().is_some() {
            return None;
        }
        let [a, b, c] = std::array::from_fn(|i| self.triangles[triangle][(first + i) % 3]);
        let middle = self.vertices.len();
        self.vertices.push(point);
        self.triangles[triangle] = [a, middle, c];
        self.triangles.push([middle, b, c]);
        self.boundary.remove(&old);
        self.boundary.insert(key(a, middle));
        self.boundary.insert(key(middle, b));
        Some(middle)
    }
}

