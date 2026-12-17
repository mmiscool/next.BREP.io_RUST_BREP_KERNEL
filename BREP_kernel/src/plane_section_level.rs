//! Read an oblique cut of a circular level sweep directly in its axial coordinate.
//! The wall charts certify that each level is one disc, even when their
//! B-spline rotation has a small scale error. Integrating the disc chords
//! measures the represented solid without constructing both pieces of a split.

use crate::{BrepSolid, FaceRecord, NurbsCurve, NurbsSurface, Vec3, Vec4};
use brep_geometry::analytic_surface::{recognize_circle, RecognizedCircle};
use brep_geometry::curve::bezier_decompose_raw;

struct Wall<'a> {
    surface: &'a NurbsSurface,
    start: f64,
    end: f64,
    section_edges: [u64; 2],
}

impl<'a> Wall<'a> {
    fn read(face: &'a FaceRecord, origin: Vec3, axis: Vec3, band: f64) -> Option<Self> {
        let surface = &face.surface;
        if surface.degree_u != 2 || !matches!(surface.degree_v, 5 | 9) {
            return None;
        }
        let occupied = face.loops.first()?;
        if face.loops.len() != 1 || occupied.coedges.len() != 4 {
            return None;
        }
        let (u, v) = (bounds(&surface.knots_u)?, bounds(&surface.knots_v)?);
        let (sides, section_edges) = occupied.coedges.iter().try_fold((0u8, [0, 0]), |(sides, mut section_edges), coedge| {
            let piece = &coedge.pcurve;
            let [lo, hi] = piece.domain().ok()?;
            let a = piece.evaluate(lo).ok()?;
            let b = piece.evaluate(hi).ok()?;
            let parameter_band = 1e-10 * (u[1] - u[0]).max(v[1] - v[0]);
            let is_span = |p: f64, q: f64, ends: [f64; 2]| {
                (p.min(q) - ends[0]).abs() <= parameter_band && (p.max(q) - ends[1]).abs() <= parameter_band
            };
            let side = if is_span(a.x, b.x, u) {
                v.iter().position(|&level| piece.control_points.iter().all(|control| {
                    control.point().is_ok_and(|p| (p.y - level).abs() <= parameter_band)
                }))?
            } else if is_span(a.y, b.y, v) {
                2 + u.iter().position(|&level| piece.control_points.iter().all(|control| {
                    control.point().is_ok_and(|p| (p.x - level).abs() <= parameter_band)
                }))?
            } else {
                return None;
            };
            if side < 2 {
                section_edges[side] = coedge.edge_id;
            }
            Some((sides | (1 << side), section_edges))
        })?;
        if sides != 15 {
            return None;
        }
        let first_row = surface.control_points.first()?;
        let start = first_row.first()?.point().ok()?.sub(origin).dot(axis);
        let end = first_row.last()?.point().ok()?.sub(origin).dot(axis);
        if (end - start).abs() <= band {
            return None;
        }
        for row in &surface.control_points {
            for (control, reference) in row.iter().zip(first_row) {
                let point = control.point().ok()?;
                let other = reference.point().ok()?;
                if control.w != row[0].w || point.sub(other).dot(axis).abs() > band {
                    return None;
                }
            }
        }
        Some(Self { surface, start, end, section_edges })
    }

    fn ordered_edge(&self, upper: bool) -> u64 {
        self.section_edges[usize::from((self.end > self.start) == upper)]
    }

    fn column(&self, column: usize) -> impl Iterator<Item = Vec4> + '_ {
        self.surface.control_points.iter().map(move |row| row[column])
    }

    fn profile(&self) -> Option<NurbsCurve> {
        NurbsCurve::new(2, self.surface.knots_u.clone(), self.column(0).collect()).ok()
    }
}

fn bounds(knots: &[f64]) -> Option<[f64; 2]> {
    Some([*knots.first()?, *knots.last()?])
}

fn blend(a: Vec4, b: Vec4, t: f64) -> Vec4 {
    a.scale(t).add(b.scale(1.0 - t))
}

fn decomposed(knots: &[f64], points: &[Vec4], degree: usize) -> Option<Vec<Vec<Vec4>>> {
    bezier_decompose_raw(knots, points, degree, points[0].scale(0.0), blend)
}

/// Verify the homogeneous circle equation coefficient by coefficient, and
/// read the covered angle of the consecutive quadratic spans.
pub(super) fn circle_angle(curve: &NurbsCurve, circle: &RecognizedCircle, axis: Vec3, band: f64) -> Option<f64> {
    let spans = decomposed(&curve.knots, &curve.control_points, 2)?;
    let mut total: f64 = 0.0;
    for span in spans {
        let term = |i: usize, j: usize| {
            let vector = |p: Vec4| Vec3::new(p.x, p.y, p.z).sub(circle.centre.scale(p.w));
            vector(span[i]).dot(vector(span[j])) - (circle.radius * span[i].w) * (circle.radius * span[j].w)
        };
        let radial = [term(0, 0), term(0, 1), (term(0, 2) + 2.0 * term(1, 1)) / 3.0, term(1, 2), term(2, 2)];
        let weight = span.iter().map(|p| p.w).fold(0.0, f64::max);
        if radial.iter().any(|error| error.abs() > 4.0 * band * circle.radius * weight * weight) {
            return None;
        }
        let a = span[0].point().ok()?.sub(circle.centre);
        let b = span[2].point().ok()?.sub(circle.centre);
        let tangent = span[1].point().ok()?.sub(span[0].point().ok()?);
        let angle = axis.dot(a.cross(b)).atan2(a.dot(b));
        if angle.abs() >= std::f64::consts::PI - 1e-8 || angle.abs() < 1e-8
            || axis.dot(a.cross(tangent)).signum() != angle.signum()
            || total != 0.0 && total.signum() != angle.signum()
        {
            return None;
        }
        total += angle;
    }
    Some(total)
}

/// The two wall profiles must close exactly once. All their carry control
/// columns must share the same transverse similarity and the same height.
/// Their weights are constant along the carry, so the interpolated profiles
/// are circular too. Return radial, plane-distance and height controls.
fn row_controls(walls: &[Wall<'_>], origin: Vec3, unit: Vec3, axis: Vec3, transverse: f64, band: f64) -> Option<Vec<Vec4>> {
    let first = walls.first()?;
    let profile = first.profile()?;
    let [lo, hi] = profile.domain().ok()?;
    let circle = recognize_circle(&profile, lo, hi, band)?;
    if circle.axis.cross(axis).length() > 1e-9 || circle.radius <= 32.0 * band {
        return None;
    }
    let mut angle: f64 = 0.0;
    let mut last_end: Option<Vec3> = None;
    let first_point = profile.evaluate(lo).ok()?;
    for wall in walls {
        if wall.surface.degree_v != first.surface.degree_v || wall.surface.knots_v != first.surface.knots_v {
            return None;
        }
        let curve = wall.profile()?;
        let [lo, hi] = curve.domain().ok()?;
        let start = curve.evaluate(lo).ok()?;
        if last_end.is_some_and(|end| end.sub(start).length() > band) {
            return None;
        }
        let turn = circle_angle(&curve, &circle, axis, band)?;
        if angle != 0.0 && angle.signum() != turn.signum() {
            return None;
        }
        angle += turn;
        last_end = Some(curve.evaluate(hi).ok()?);
    }
    if last_end?.sub(first_point).length() > band || (angle.abs() - std::f64::consts::TAU).abs() > 1e-8 {
        return None;
    }
    let reference_pair = [first.surface.control_points[0][0].point().ok()?, first.surface.control_points[1][0].point().ok()?];
    let baseline = reference_pair[1].sub(reference_pair[0]);
    let direction = baseline.normalized().ok()?;
    let across = axis.cross(direction);
    let length = baseline.length();
    let similarities = |column: usize| -> Option<Vec4> {
        let start = first.surface.control_points[0][column].point().ok()?;
        let delta = first.surface.control_points[1][column].point().ok()?.sub(start);
        let a = delta.dot(direction) / length;
        let b = delta.dot(across) / length;
        let carry = |offset: Vec3| offset.scale(a).add(axis.cross(offset).scale(b));
        let centre = start.add(carry(circle.centre.sub(reference_pair[0])));
        for wall in walls {
            for (q, reference) in wall.column(column).zip(wall.column(0)) {
                let expected = centre.add(carry(reference.point().ok()?.sub(circle.centre)));
                if q.point().ok()?.sub(expected).length() > band {
                    return None;
                }
            }
        }
        Some(Vec4 { x: a * circle.radius, y: b * circle.radius,
            z: centre.sub(origin).dot(unit) / transverse, w: centre.sub(origin).dot(axis) })
    };
    (0..first.surface.control_points[0].len()).map(similarities).collect()
}

/// Range of the squared radius minus the squared line distance over the span,
/// using the three scalar control hulls. A nonpositive upper bound rules out
/// a chord even when all the quadrature points would miss a tiny interval.
fn chord_range(span: &[Vec4]) -> (f64, f64) {
    let square_range = |value: fn(Vec4) -> f64| {
        let (lo, hi) = span.iter().map(|&p| value(p)).fold((f64::INFINITY, f64::NEG_INFINITY),
            |(lo, hi), x| (lo.min(x), hi.max(x)));
        let nearest = if lo <= 0.0 && hi >= 0.0 { 0.0 } else { lo.abs().min(hi.abs()) };
        (nearest * nearest, lo.abs().max(hi.abs()).powi(2))
    };
    let (al, ah) = square_range(|p| p.x);
    let (bl, bh) = square_range(|p| p.y);
    let (dl, dh) = square_range(|p| p.z);
    (al + bl - dh, ah + bh - dl)
}

fn split(span: &[Vec4]) -> (Vec<Vec4>, Vec<Vec4>) {
    let mut work = span.to_vec();
    let mut left = vec![work[0]];
    let mut right = vec![work[work.len() - 1]];
    for count in (1..work.len()).rev() {
        for i in 0..count {
            work[i] = blend(work[i], work[i + 1], 0.5);
        }
        left.push(work[0]);
        right.push(work[count - 1]);
    }
    right.reverse();
    (left, right)
}

pub(super) fn interval(span: &[Vec4], transverse: f64, tolerance: f64, depth: usize) -> Option<(f64, f64)> {
    let (low, high) = chord_range(span);
    if high <= 0.0 {
        return Some((0.0, 0.0));
    }
    // The axial coordinate is affine on this Bezier span and its children.
    let width = (span.last()?.w - span[0].w).abs() / transverse;
    let limit = 2.0 * high.sqrt() * width;
    if limit <= tolerance * 0.125 {
        return Some((0.0, limit));
    }
    if depth == 40 {
        return None;
    }
    let (left, right) = split(span);
    if low > 0.0 {
        let quadrature = |data: &[Vec4]| {
            let mut sum = 0.0;
            for (node, weight) in [(0.06943184420297371, 0.17392742256872693), (0.33000947820757187, 0.32607257743127307),
                (0.6699905217924281, 0.32607257743127307), (0.9305681557970262, 0.17392742256872693)]
            {
                let mut work = [data[0]; 10];
                work[..data.len()].copy_from_slice(data);
                for count in (1..data.len()).rev() {
                    for i in 0..count {
                        work[i] = blend(work[i + 1], work[i], node);
                    }
                }
                let p = work[0];
                sum += weight * (p.x * p.x + p.y * p.y - p.z * p.z).max(0.0).sqrt();
            }
            sum
        };
        let fine = width * (quadrature(&left) + quadrature(&right));
        let error = (fine - 2.0 * width * quadrature(span)).abs();
        if error <= tolerance * 0.125 {
            return Some((fine, error));
        }
    }
    let (a, ae) = interval(&left, transverse, tolerance, depth + 1)?;
    let (b, be) = interval(&right, transverse, tolerance, depth + 1)?;
    Some((a + b, ae + be))
}

pub(super) fn circular_level_area(solid: &BrepSolid, origin: Vec3, unit: Vec3) -> Option<f64> {
    let [shell] = solid.shells.as_slice() else { return None };
    if !shell.faces.iter().any(|face| matches!(face.surface.degree_v, 5 | 9)) {
        return None;
    }
    let (caps, sides): (Vec<_>, Vec<_>) = shell.faces.iter().partition(|face| face.surface.is_affine().unwrap_or(false));
    let [bottom, top] = caps.as_slice() else { return None };
    let [u0, u1] = bottom.surface.domain_u().ok()?;
    let [v0, v1] = bottom.surface.domain_v().ok()?;
    let axis = bottom.surface.normal(0.5 * (u0 + u1), 0.5 * (v0 + v1)).ok()?;
    let transverse = axis.cross(unit).length();
    if transverse < 1e-5 || bottom.loops.len() != 1 || top.loops.len() != 1 {
        return None;
    }
    let reference = solid.vertices.first()?.point;
    let extent = solid.vertices.iter().map(|vertex| vertex.point.sub(reference).length()).fold(0.0, f64::max);
    let coordinate_scale = solid.vertices.iter().map(|vertex| vertex.point.length()).fold(origin.length(), f64::max);
    let band = 2048.0 * f64::EPSILON * coordinate_scale;
    if band > 1e-8 * extent {
        return None;
    }
    let axial = |face: &FaceRecord| {
        let level = face.surface.control_points[0][0].point().ok()?.sub(origin).dot(axis);
        face.surface.control_points.iter().flatten().all(|p| {
            p.point().is_ok_and(|point| (point.sub(origin).dot(axis) - level).abs() <= band)
        }).then_some(level)
    };
    let ends = [axial(bottom)?, axial(top)?];
    let (lower_cap, upper_cap) = if ends[0] < ends[1] { (*bottom, *top) } else { (*top, *bottom) };
    let edges = |face: &FaceRecord| {
        let mut ids = face.loops[0].coedges.iter().map(|coedge| coedge.edge_id).collect::<Vec<_>>();
        ids.sort_unstable();
        ids
    };
    let mut lower_rim = edges(lower_cap);
    let upper_rim = edges(upper_cap);
    let mut walls = sides.into_iter().map(|face| Wall::read(face, origin, axis, band)).collect::<Option<Vec<_>>>()?;
    walls.sort_by(|a, b| a.start.min(a.end).total_cmp(&b.start.min(b.end)));
    let mut start = ends[0].min(ends[1]);
    let mut spans = Vec::new();
    for row in walls.chunks(2) {
        let [first, second] = row else { return None };
        if (first.start - second.start).abs() > band || (first.end - second.end).abs() > band
            || (start - first.start.min(first.end)).abs() > band
        {
            return None;
        }
        let mut rim = [first.ordered_edge(false), second.ordered_edge(false)];
        rim.sort_unstable();
        if lower_rim != rim {
            return None;
        }
        lower_rim = vec![first.ordered_edge(true), second.ordered_edge(true)];
        lower_rim.sort_unstable();
        let columns = row_controls(row, origin, unit, axis, transverse, band)?;
        let degree = first.surface.degree_v;
        for span in decomposed(&first.surface.knots_v, &columns, degree)? {
            let a = span[0].w;
            let b = span[degree].w;
            if (b - a).abs() <= band || span.iter().enumerate().any(|(i, p)| {
                (p.w - (a + (b - a) * i as f64 / degree as f64)).abs() > band
            }) {
                return None;
            }
            spans.push(span);
        }
        start = first.start.max(first.end);
    }
    if spans.is_empty() || lower_rim != upper_rim || (start - ends[0].max(ends[1])).abs() > band {
        return None;
    }
    let tolerance = 1e-9 * extent * extent;
    let per_span = tolerance / spans.len() as f64;
    let (area, error) = spans.iter().try_fold((0.0, 0.0), |(a, e), span| {
        let (part, error) = interval(span, transverse, per_span, 0)?;
        Some((a + part, e + error))
    })?;
    (error <= tolerance && error <= 1e-7 * area && area.is_finite()).then_some(area)
}
