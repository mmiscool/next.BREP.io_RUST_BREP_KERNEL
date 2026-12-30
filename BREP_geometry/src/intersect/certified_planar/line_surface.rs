//! Complete transverse line crossings of clamped positive-weight spline patches.
//! An undecided cell makes the entire result unavailable.
use super::{I, half};
use crate::curve::bezier_decompose_with_ratio;
use crate::{CurveSurfaceIntersection, NurbsCurve, NurbsSurface, Vec3};

type Pole = [I; 4];
type Domain = [[I; 2]; 2];
type Enclosure = [I; 2];

const MAX_PATCH_POLES: usize = 131_072;
const MAX_SPLITS: usize = 8192;
const MAX_DEPTH: u8 = 28;
/// Can the inexpensive cached control hulls exclude this segment without
/// preparing Bézier patches? `None` leaves the sampled path in use.
pub fn span_hulls_meet(line: &NurbsCurve, surface: &NurbsSurface, tolerance: f64) -> Option<bool> {
    let [a, b] = line.control_points.as_slice() else {
        return None;
    };
    if line.degree != 1 || a.w != 1.0 || b.w != 1.0 {
        return None;
    }
    let (start, end) = (a.point().ok()?, b.point().ok()?);
    Some(
        surface
            .span_boxes()?
            .may_meet_segment(start, end, tolerance * 10.0),
    )
}

fn enclose(values: impl Iterator<Item = I>) -> I {
    values.fold(
        I::range(f64::INFINITY, f64::NEG_INFINITY),
        |bounds, value| I::range(bounds.lo.min(value.lo), bounds.hi.max(value.hi)),
    )
}

fn bounds_of<const N: usize>(poles: &[[I; N]]) -> [I; N] {
    let mut bounds = [I::range(f64::INFINITY, f64::NEG_INFINITY); N];
    for pole in poles {
        for (bound, value) in bounds.iter_mut().zip(pole) {
            bound.lo = bound.lo.min(value.lo);
            bound.hi = bound.hi.max(value.hi);
        }
    }
    bounds
}

fn components(vector: Vec3) -> [f64; 3] {
    [vector.x, vector.y, vector.z]
}

fn contains(domain: Domain, root: Enclosure) -> bool {
    (0..2).all(|i| domain[i][0].hi < root[i].lo && root[i].hi < domain[i][1].lo)
}

fn overlaps<const N: usize>(a: [I; N], b: [I; N]) -> bool {
    a.into_iter().zip(b).all(|(a, b)| a.lo <= b.hi && b.lo <= a.hi)
}

pub(super) fn span_domains(knots: &[f64], degree: usize) -> Option<Vec<[f64; 2]>> {
    let hi = knots.len().checked_sub(degree + 1)?;
    let spans = knots.get(degree..=hi)?;
    if spans.first()? >= spans.get(1)? || spans.last()? <= spans.get(spans.len() - 2)? {
        return None;
    }
    Some(
        spans
            .windows(2)
            .filter_map(|pair| (pair[0] < pair[1]).then_some([pair[0], pair[1]]))
            .collect(),
    )
}

pub(super) fn bezier(knots: &[f64], poles: &[Pole], degree: usize) -> Option<Vec<Vec<Pole>>> {
    let zero = I::point(0.0);
    bezier_decompose_with_ratio(
        knots,
        poles,
        degree,
        [zero; 4],
        zero,
        |knot, lo, hi| {
            let ratio = (I::point(knot) - I::point(lo)).divide(I::point(hi) - I::point(lo))?;
            let ratio = I::range(ratio.lo.max(0.0), ratio.hi.min(1.0));
            ratio.finite().then_some(ratio)
        },
        |a, b, ratio| {
            let rest = I::point(1.0) - ratio;
            std::array::from_fn(|i| ratio * a[i] + rest * b[i])
        },
    )
}

struct Patch {
    domain: Domain,
    poles: Box<[Pole]>,
    bounds: [I; 3],
}

/// Outward-rounded homogeneous Bézier extraction. The classifier holds this
/// while it borrows the immutable carrier. The patch budget bounds preparation
/// even for extreme nets.
pub struct PreparedLineSurface<'a> {
    surface: &'a NurbsSurface,
    patches: Vec<Patch>,
    rows: usize,
    cols: usize,
}

impl<'a> PreparedLineSurface<'a> {
    pub fn new(surface: &'a NurbsSurface) -> Option<Self> {
        let (pu, pv) = (surface.degree_u, surface.degree_v);
        if !(1..=8).contains(&pu) || !(1..=8).contains(&pv) {
            return None;
        }
        let u_spans = span_domains(&surface.knots_u, pu)?;
        let v_spans = span_domains(&surface.knots_v, pv)?;
        let (rows, cols) = (pu + 1, pv + 1);
        let count = u_spans.len().checked_mul(v_spans.len())?;
        if count.checked_mul(rows * cols)? > MAX_PATCH_POLES {
            return None;
        }
        let mut along_v = Vec::with_capacity(surface.control_points.len());
        for row in &surface.control_points {
            let controls: Vec<_> = row
                .iter()
                .map(|pole| {
                    let values = [pole.x, pole.y, pole.z, pole.w];
                    (pole.w > 0.0 && values.iter().all(|c| c.is_finite() && c.abs() < 1e100))
                        .then_some(values.map(I::point))
                })
                .collect::<Option<_>>()?;
            let pieces = bezier(&surface.knots_v, &controls, pv)?;
            if pieces.len() != v_spans.len() {
                return None;
            }
            along_v.push(pieces);
        }
        let mut patches = Vec::with_capacity(count);
        let mut column = Vec::with_capacity(along_v.len());
        for (v_index, &v) in v_spans.iter().enumerate() {
            let mut along_u = Vec::with_capacity(cols);
            for j in 0..cols {
                column.clear();
                column.extend(along_v.iter().map(|p| p[v_index][j]));
                let pieces = bezier(&surface.knots_u, &column, pu)?;
                if pieces.len() != u_spans.len() {
                    return None;
                }
                along_u.push(pieces);
            }
            for (u_index, &u) in u_spans.iter().enumerate() {
                let poles: Box<_> = (0..rows)
                    .flat_map(|i| along_u.iter().map(move |column| column[u_index][i]))
                    .collect();
                let mut bounds = [I::range(f64::INFINITY, f64::NEG_INFINITY); 3];
                for pole in &poles {
                    for axis in 0..3 {
                        let coordinate = pole[axis].divide(pole[3])?;
                        bounds[axis].lo = bounds[axis].lo.min(coordinate.lo);
                        bounds[axis].hi = bounds[axis].hi.max(coordinate.hi);
                    }
                }
                patches.push(Patch {
                    domain: [u.map(I::point), v.map(I::point)],
                    poles,
                    bounds,
                });
            }
        }
        Some(Self {
            surface,
            patches,
            rows,
            cols,
        })
    }

    /// Prove that one exact Bézier-span midpoint on the written curve is
    /// farther than `radius` from this bounded surface. Each midpoint is
    /// evaluated in outward-rounded homogeneous coordinates. An undecided
    /// patch is never evidence of clearance.
    pub fn clears_curve_sample_box(&self, curve: &NurbsCurve, radius: f64) -> bool {
        const MAX_STATIONS: usize = 16;
        const MAX_CURVE_POLES: usize = 1024;
        if !(radius.is_finite() && radius > 0.0 && (1..=8).contains(&curve.degree))
            || curve.control_points.len() > MAX_CURVE_POLES
            || span_domains(&curve.knots, curve.degree).is_none()
        {
            return false;
        }
        let Some(controls) = curve.control_points.iter().map(|pole| {
            let values = [pole.x, pole.y, pole.z, pole.w];
            (pole.w > 0.0 && values.iter().all(|c| c.is_finite() && c.abs() < 1e100))
                .then_some(values.map(I::point))
        }).collect::<Option<Vec<_>>>() else { return false };
        let Some(spans) = bezier(&curve.knots, &controls, curve.degree) else { return false };
        let count = spans.len().min(MAX_STATIONS);
        let mut splits = MAX_SPLITS;
        (0..count).any(|i| {
            let mut poles = spans[i * spans.len() / count].clone();
            for next in (1..poles.len()).rev() {
                for j in 0..next {
                    poles[j] = half_point(poles[j], poles[j + 1]);
                }
            }
            let p = poles[0];
            let [Some(x), Some(y), Some(z)] = std::array::from_fn(|axis| p[axis].divide(p[3])) else {
                return false;
            };
            let target = [x, y, z].map(|c| c + I::range(-radius, radius));
            self.clears_box(target, &mut splits)
        })
    }

    fn clears_box(&self, target: [I; 3], splits: &mut usize) -> bool {
        let mut pending = Vec::new();
        let mut work = Vec::new();
        for patch in &self.patches {
            if !overlaps(patch.bounds, target) {
                continue;
            }
            pending.push((patch.poles.to_vec(), 0));
            while let Some((poles, depth)) = pending.pop() {
                // Compare in homogeneous coordinates so a weight interval
                // stays paired with the numerator it came from.
                let excluded = target.iter().enumerate().any(|(axis, band)| {
                    poles.iter().all(|pole| (pole[axis] - I::point(band.lo) * pole[3]).hi < 0.0)
                        || poles.iter().all(|pole| (pole[axis] - I::point(band.hi) * pole[3]).lo > 0.0)
                });
                if excluded {
                    continue;
                }
                if depth == MAX_DEPTH || *splits == 0 {
                    return false;
                }
                *splits -= 1;
                let axis = usize::from(depth % 2);
                let (left, right, _) = split_patch(&poles, self.rows, self.cols, axis, None, &mut work);
                pending.push((left, depth + 1));
                pending.push((right, depth + 1));
            }
        }
        true
    }

    /// A hull's intersection with the ray can cover several adjacent seed
    /// gaps. Search all of them together, once per patch, and prune again
    /// after subdivision. This also avoids duplicate ownership at a seed.
    /// The result is available only when every possible crossing is resolved.
    pub fn intersections(
        &self,
        line: &NurbsCurve,
        tolerance: f64,
    ) -> Option<Vec<CurveSurfaceIntersection>> {
        if !(tolerance > 0.0 && tolerance.is_finite()) {
            return None;
        }
        let ray = Ray::new(line)?;
        let mut hits = Vec::new();
        let mut isolated: Vec<(Enclosure, Domain)> = Vec::new();
        let mut pending = Vec::new();
        let mut scratch = Vec::new();
        let mut splits = MAX_SPLITS;
        for patch in &self.patches {
            if ray.clear_box(patch.bounds) {
                continue;
            }
            let poles: Vec<_> = patch.poles.iter().map(|p| ray.project(*p)).collect();
            let whole = patch.domain.map(|[lo, hi]| I::range(lo.lo, hi.hi));
            pending.push((poles, patch.domain, whole, 0));
            while let Some((poles, domain, owned, depth)) = pending.pop() {
                if !overlaps(domain.map(|[lo, hi]| I::range(lo.lo, hi.hi)), owned) {
                    continue;
                }
                let bounds: [I; 4] = bounds_of(&poles);
                if bounds[..2].iter().all(|b| b.contains_zero())
                    && bounds[2..].iter().all(|b| b.hi >= 0.0)
                {
                    let mut jacobian = None;
                    let root = match monotone_quadratic_ruling(&poles, self.rows, self.cols) {
                        Root::Undecided => {
                            let jac = derivatives(&poles, self.rows, self.cols);
                            jacobian = Some(jac);
                            contract(&poles, self.cols, jac)
                        }
                        decision => decision,
                    };
                    match root {
                        Root::Empty => continue,
                        Root::One(uv) => {
                            let mut axial = [bounds[2], bounds[3]];
                            if axial.iter().any(|b| b.lo <= 0.0) {
                                let at_root = evaluate_axial(&poles, self.cols, uv);
                                for (bound, value) in axial.iter_mut().zip(at_root) {
                                    *bound =
                                        I::range(bound.lo.max(value.lo), bound.hi.min(value.hi));
                                }
                            }
                            if axial.iter().any(|b| b.hi < 0.0) {
                                continue;
                            }
                            if axial.iter().all(|b| b.lo > 0.0) {
                                let root = std::array::from_fn(|i| {
                                    domain[i][0] + uv[i] * (domain[i][1] - domain[i][0])
                                });
                                if overlaps(root, owned) {
                                    if let Some(&(other, box_)) =
                                        isolated.iter().find(|(other, _)| overlaps(root, *other))
                                    {
                                        // One strict uniqueness box containing the other
                                        // enclosure proves these are copies of one root.
                                        if !contains(box_, root) && !contains(domain, other) {
                                            return None;
                                        }
                                    } else {
                                        hits.push(ray.refine(self.surface, root, tolerance)?);
                                        isolated.push((root, domain));
                                    }
                                }
                                continue;
                            }
                        }
                        _ => {}
                    }
                    if depth == MAX_DEPTH || splits == 0 {
                        return None;
                    }
                    splits -= 1;
                    let jac = jacobian.unwrap_or_else(|| derivatives(&poles, self.rows, self.cols));
                    let variation = |axis: usize| {
                        jac.iter()
                            .map(|row| row[axis].hi - row[axis].lo)
                            .fold(0.0, f64::max)
                    };
                    let axis = usize::from(variation(1) > variation(0));
                    let margin =
                        [bounds[0], bounds[1]].map(|bound| 256.0 * f64::EPSILON * magnitude(bound));
                    let (left, right, overlap) =
                        split_patch(&poles, self.rows, self.cols, axis, Some(margin), &mut scratch);
                    let [lo, hi] = domain[axis];
                    let mid = half(lo) + half(hi);
                    let (low_cut, high_cut) = if overlap {
                        let near = I::point(0.4375);
                        let far = I::point(0.5625);
                        (far * lo + near * hi, near * lo + far * hi)
                    } else {
                        (mid, mid)
                    };
                    if !(low_cut.lo > lo.hi && high_cut.hi < hi.lo) {
                        return None;
                    }
                    // The original midpoint partitions ownership. The support
                    // overlap lets either child prove a root near that midpoint.
                    let mut lower = domain;
                    lower[axis][1] = high_cut;
                    let mut upper = domain;
                    upper[axis][0] = low_cut;
                    let mut left_owned = owned;
                    left_owned[axis].hi = owned[axis].hi.min(mid.hi);
                    let mut right_owned = owned;
                    right_owned[axis].lo = owned[axis].lo.max(mid.lo);
                    if left_owned[axis].lo <= left_owned[axis].hi {
                        pending.push((left, lower, left_owned, depth + 1));
                    }
                    if right_owned[axis].lo <= right_owned[axis].hi {
                        pending.push((right, upper, right_owned, depth + 1));
                    }
                }
            }
        }
        hits.sort_by(|a, b| a.t.total_cmp(&b.t));
        if hits
            .windows(2)
            .any(|pair| pair[0].point.sub(pair[1].point).length() <= 10.0 * tolerance)
        {
            return None;
        }
        Some(hits)
    }
}

struct Ray {
    start: Vec3,
    delta: Vec3,
    unit: Vec3,
    direction: [I; 3],
    reciprocal: [Option<I>; 3],
    domain: [f64; 2],
    axial: usize,
    across: [usize; 2],
}

impl Ray {
    fn new(line: &NurbsCurve) -> Option<Self> {
        let [a, b] = line.control_points.as_slice() else {
            return None;
        };
        if line.degree != 1 || a.w != 1.0 || b.w != 1.0 {
            return None;
        }
        let (start, end) = (a.point().ok()?, b.point().ok()?);
        if components(start)
            .into_iter()
            .chain(components(end))
            .any(|v| !v.is_finite() || v.abs() >= 1e100)
        {
            return None;
        }
        let delta = end.sub(start);
        let unit = delta.normalized().ok()?;
        let parts = components(delta);
        let axial = (0..3).max_by(|&i, &j| parts[i].abs().total_cmp(&parts[j].abs()))?;
        let [lo, hi] = line.domain().ok()?;
        let direction =
            std::array::from_fn(|i| I::point(components(end)[i]) - I::point(components(start)[i]));
        if direction[axial].contains_zero() {
            return None;
        }
        let reciprocal = direction.map(|axis| I::point(1.0).divide(axis));
        Some(Self {
            start,
            delta,
            unit,
            direction,
            reciprocal,
            domain: [lo, hi],
            axial,
            across: [(axial + 1) % 3, (axial + 2) % 3],
        })
    }

    fn project_across(&self, pos: [I; 3], axis: usize) -> I {
        pos[axis] * self.direction[self.axial] - pos[self.axial] * self.direction[axis]
    }

    fn clear_box(&self, bounds: [I; 3]) -> bool {
        let origin = components(self.start);
        let mut span = I::range(0.0, 1.0);
        for axis in 0..3 {
            if let Some(reciprocal) = self.reciprocal[axis] {
                let axial = (bounds[axis] - I::point(origin[axis])) * reciprocal;
                span.lo = span.lo.max(axial.lo);
                span.hi = span.hi.min(axial.hi);
                if span.lo > span.hi {
                    return true;
                }
            } else if self.direction[axis].lo == 0.0
                && self.direction[axis].hi == 0.0
                && (origin[axis] < bounds[axis].lo || origin[axis] > bounds[axis].hi)
            {
                return true;
            }
        }
        false
    }

    fn project(&self, pole: Pole) -> Pole {
        let origin = components(self.start);
        let pos = std::array::from_fn(|i| pole[i] - pole[3] * I::point(origin[i]));
        let axial = self.direction[self.axial];
        let (start, end) = if axial.lo > 0.0 {
            (pos[self.axial], pole[3] * axial - pos[self.axial])
        } else {
            (-pos[self.axial], pos[self.axial] - pole[3] * axial)
        };
        [
            self.project_across(pos, self.across[0]),
            self.project_across(pos, self.across[1]),
            start,
            end,
        ]
    }

    fn refine(
        &self,
        surface: &NurbsSurface,
        root: Enclosure,
        tolerance: f64,
    ) -> Option<CurveSurfaceIntersection> {
        let (mut u, mut v) = (root[0].mid(), root[1].mid());
        let delta = components(self.delta);
        let across = |x: Vec3| {
            let data = components(x);
            self.across
                .map(|axis| data[axis] * delta[self.axial] - data[self.axial] * delta[axis])
        };
        for _ in 0..20 {
            let (point, du, dv) = surface.deriv1(u, v).ok()?;
            let relative = point.sub(self.start);
            let s = relative.dot(self.unit) / self.delta.length();
            let ray_point = self.start.add(self.delta.scale(s));
            let gap = point.sub(ray_point).length();
            if gap <= tolerance * 0.1 {
                let normal = du.cross(dv).normalized().ok()?;
                let t = self.domain[0] + s * (self.domain[1] - self.domain[0]);
                return ((0.0..=1.0).contains(&s)).then_some(CurveSurfaceIntersection {
                    t,
                    u,
                    v,
                    point: point.add(ray_point).scale(0.5),
                    gap,
                    tangential: self.unit.dot(normal).abs() <= 1e-3,
                });
            }
            let [a, c] = across(du);
            let [b, d] = across(dv);
            let [x, y] = across(relative);
            let det = a * d - b * c;
            if det == 0.0 || !det.is_finite() {
                return None;
            }
            // A coordinate may already be enclosed by a single exact word.
            // Keep rounding residue in its evaluated derivative from moving
            // that coordinate out of the certified root enclosure.
            let next_u = (u - (d * x - b * y) / det).clamp(root[0].lo, root[0].hi);
            let next_v = (v - (a * y - c * x) / det).clamp(root[1].lo, root[1].hi);
            if next_u == u && next_v == v {
                return None;
            }
            (u, v) = (next_u, next_v);
        }
        None
    }
}

fn magnitude(x: I) -> f64 {
    x.lo.abs().max(x.hi.abs())
}

fn derivatives(poles: &[Pole], rows: usize, cols: usize) -> [[I; 2]; 2] {
    std::array::from_fn(|i| {
        [
            I::point((rows - 1) as f64)
                * enclose((0..(rows - 1) * cols).map(|j| poles[j + cols][i] - poles[j][i])),
            I::point((cols - 1) as f64)
                * enclose(
                    poles
                        .chunks_exact(cols)
                        .flat_map(|row| row.windows(2))
                        .map(|pair| pair[1][i] - pair[0][i]),
                ),
        ]
    })
}

fn half_point(a: Pole, b: Pole) -> Pole {
    std::array::from_fn(|i| half(a[i]) + half(b[i]))
}

fn midpoint(data: &mut [[I; 2]]) -> [I; 2] {
    for n in (1..data.len()).rev() {
        for i in 0..n {
            data[i] = std::array::from_fn(|j| half(data[i][j]) + half(data[i + 1][j]));
        }
    }
    data[0]
}

fn evaluate_axial(poles: &[Pole], cols: usize, uv: [I; 2]) -> [I; 2] {
    let evaluate = |data: &mut [[I; 2]], ratio: I| {
        let complement = I::point(1.0) - ratio;
        for n in (1..data.len()).rev() {
            for i in 0..n {
                data[i] = std::array::from_fn(|j| complement * data[i][j] + ratio * data[i + 1][j]);
            }
        }
        data[0]
    };
    let mut rows = [[I::point(0.0); 2]; 9];
    let mut work = rows;
    for (i, row) in poles.chunks_exact(cols).enumerate() {
        for (entry, pole) in work.iter_mut().zip(row) {
            *entry = [pole[2], pole[3]];
        }
        rows[i] = evaluate(&mut work[..cols], uv[1]);
    }
    evaluate(&mut rows[..poles.len() / cols], uv[0])
}

enum Root {
    Empty,
    One([I; 2]),
    Undecided,
}

/// The projected homogeneous residuals are linear along the ruling.
/// Eliminating that parameter leaves a univariate degree-four Bernstein
/// determinant. A derivative of one sign makes the endpoint signs decisive.
/// Any candidate still needs a certified ruling parameter inside the patch.
fn monotone_quadratic_ruling(poles: &[Pole], rows: usize, cols: usize) -> Root {
    let (lower, upper, swap) = match (rows, cols) {
        (3, 2) => (
            [poles[0], poles[2], poles[4]],
            [poles[1], poles[3], poles[5]],
            false,
        ),
        (2, 3) => (
            [poles[0], poles[1], poles[2]],
            [poles[3], poles[4], poles[5]],
            true,
        ),
        _ => return Root::Undecided,
    };
    let cross = |i: usize, j: usize| lower[i][0] * upper[j][1] - lower[i][1] * upper[j][0];
    let Some(middle) =
        (cross(0, 2) + I::point(4.0) * cross(1, 1) + cross(2, 0)).divide(I::point(6.0))
    else {
        return Root::Undecided;
    };
    let determinant = [
        cross(0, 0),
        half(cross(0, 1)) + half(cross(1, 0)),
        middle,
        half(cross(1, 2)) + half(cross(2, 1)),
        cross(2, 2),
    ];
    if determinant.iter().any(|value| !value.finite()) {
        return Root::Undecided;
    }
    let range = enclose(determinant.into_iter());
    if !range.contains_zero() {
        return Root::Empty;
    }
    let differences: [I; 4] = std::array::from_fn(|i| determinant[i + 1] - determinant[i]);
    let derivative = I::point(4.0) * enclose(differences.into_iter());
    if !derivative.finite() || derivative.contains_zero() {
        return Root::Undecided;
    }
    let [start, _, _, _, end] = determinant;
    if start.contains_zero() || end.contains_zero() {
        return Root::Undecided;
    }
    if (start.lo > 0.0) == (end.lo > 0.0) {
        return Root::Empty;
    }

    // Newton supplies a point at which to evaluate the residual. The
    // mean-value enclosure using the full derivative interval proves the
    // location independently of whether those numerical steps converged.
    let mut guess = (start.mid() / (start.mid() - end.mid())).clamp(0.0, 1.0);
    let coefficients = determinant.map(I::mid);
    let slope = differences.map(|value| 4.0 * value.mid());
    for _ in 0..2 {
        let value = bernstein_point(coefficients, guess);
        let rate = bernstein_point(slope, guess);
        if rate != 0.0 {
            guess = (guess - value / rate).clamp(0.0, 1.0);
        }
    }
    let parameter = I::point(guess);
    let Some(correction) = bernstein_interval(determinant, parameter).divide(derivative) else {
        return Root::Undecided;
    };
    let u = parameter - correction;
    let u = I::range(u.lo.max(0.0), u.hi.min(1.0));
    if !u.finite() {
        return Root::Undecided;
    }
    let at_root = |edge: [Pole; 3], component: usize| {
        let values = edge.map(|p| p[component]);
        let slope =
            I::point(2.0) * enclose([values[1] - values[0], values[2] - values[1]].into_iter());
        bernstein_interval(values, parameter) + slope * (u - parameter)
    };
    for component in 0..2 {
        let a = at_root(lower, component);
        let b = at_root(upper, component);
        if let Some(v) = (-a).divide(b - a) {
            if v.hi < 0.0 || v.lo > 1.0 {
                return Root::Empty;
            }
            if v.lo > 0.0 && v.hi < 1.0 {
                return Root::One(if swap { [v, u] } else { [u, v] });
            }
        }
    }
    Root::Undecided
}

fn bernstein_point<const N: usize>(mut poles: [f64; N], t: f64) -> f64 {
    for n in (1..N).rev() {
        for i in 0..n {
            poles[i] = (1.0 - t) * poles[i] + t * poles[i + 1];
        }
    }
    poles[0]
}

fn bernstein_interval<const N: usize>(mut poles: [I; N], t: I) -> I {
    let rest = I::point(1.0) - t;
    for n in (1..N).rev() {
        for i in 0..n {
            poles[i] = rest * poles[i] + t * poles[i + 1];
        }
    }
    poles[0]
}

fn contract(poles: &[Pole], cols: usize, jac: [[I; 2]; 2]) -> Root {
    let [[a, b], [c, d]] = jac.map(|row| row.map(I::mid));
    let determinant = a * d - b * c;
    if determinant == 0.0 || !determinant.is_finite() {
        return Root::Undecided;
    }
    let inverse = [[d, -b], [-c, a]].map(|row| row.map(|x| I::point(x / determinant)));
    if inverse.iter().flatten().any(|v| !v.finite())
        || (inverse[0][0] * inverse[1][1] - inverse[0][1] * inverse[1][0]).contains_zero()
    {
        return Root::Undecided;
    }
    let mut rows = [[I::point(0.0); 2]; 9];
    let mut work = rows;
    for (i, row) in poles.chunks_exact(cols).enumerate() {
        for (entry, pole) in work.iter_mut().zip(row) {
            *entry = [pole[0], pole[1]];
        }
        rows[i] = midpoint(&mut work[..cols]);
    }
    let value = midpoint(&mut rows[..poles.len() / cols]);
    let unit = I::range(-0.5, 0.5);
    let defect: [[I; 2]; 2] = std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            I::point(if i == j { 1.0 } else { 0.0 })
                - inverse[i][0] * jac[0][j]
                - inverse[i][1] * jac[1][j]
        })
    });
    let image: [I; 2] = std::array::from_fn(|i| {
        I::point(0.5) - inverse[i][0] * value[0] - inverse[i][1] * value[1]
            + defect[i][0] * unit
            + defect[i][1] * unit
    });
    if image.iter().any(|x| !x.finite()) {
        Root::Undecided
    } else if image.iter().any(|x| x.lo > 1.0 || x.hi < 0.0) {
        Root::Empty
    } else if image.iter().all(|x| x.lo > 0.0 && x.hi < 1.0)
        && (0..2).all(|i| {
            (I::point(magnitude(defect[i][0])) + I::point(magnitude(defect[i][1]))).hi < 1.0
        })
    {
        Root::One(image)
    } else {
        Root::Undecided
    }
}

fn split_patch(
    poles: &[Pole],
    rows: usize,
    cols: usize,
    axis: usize,
    margin: Option<[f64; 2]>,
    work: &mut Vec<Pole>,
) -> (Vec<Pole>, Vec<Pole>, bool) {
    let (lines, length, stride, offset) = if axis == 0 {
        (cols, rows, cols, 1)
    } else {
        (rows, cols, 1, cols)
    };
    let mut left = poles.to_vec();
    let mut right = poles.to_vec();
    let mut split_at = |fraction: f64, keep_left: bool, keep_right: bool| {
        work.clear();
        work.extend_from_slice(poles);
        let t = I::point(fraction);
        let rest = I::point(1.0 - fraction);
        let mut boundary = [I::range(f64::INFINITY, f64::NEG_INFINITY); 4];
        for i in 0..lines {
            let start = i * offset;
            for n in (1..length).rev() {
                for j in 0..n {
                    let index = start + j * stride;
                    let a = work[index];
                    let b = work[index + stride];
                    work[index] = if fraction == 0.5 {
                        half_point(a, b)
                    } else {
                        std::array::from_fn(|k| rest * a[k] + t * b[k])
                    };
                }
                if keep_left {
                    left[start + (length - n) * stride] = work[start];
                }
                if keep_right {
                    right[start + (n - 1) * stride] = work[start + (n - 1) * stride];
                }
            }
            for (bound, value) in boundary.iter_mut().zip(work[start]) {
                bound.lo = bound.lo.min(value.lo);
                bound.hi = bound.hi.max(value.hi);
            }
        }
        boundary
    };
    let boundary = split_at(0.5, true, true);
    // Strict inclusion can fail when a root lies on an artificial cut or
    // too close for further subdivision to separate it. Overlap the children
    // into that space; the guard only decides when extra support is worthwhile.
    let overlap = margin.is_some_and(|margin| {
        boundary[..2]
            .iter()
            .zip(margin)
            .all(|(b, pad)| b.lo <= pad && b.hi >= -pad)
            && boundary[2..].iter().all(|b| b.hi >= 0.0)
    });
    if overlap {
        split_at(0.5625, true, false);
        split_at(0.4375, false, true);
    }
    (left, right, overlap)
}

