//! A read-only chord proof for an open polynomial face with one C0 line.

use super::scan_mesh::{SplineBound, spline_triangle_bound};
use super::skew_cone_trim::TrimPiece;
use super::{FaceRecord, FaceVertex, Vec3};
use crate::NurbsSurface;
use std::collections::HashMap;

pub(super) struct FaceUvs {
    pub(super) first_vertex: usize,
    pub(super) values: Vec<[f64; 2]>,
}

pub(super) type CapturedUvs = HashMap<u32, FaceUvs>;

#[derive(Clone, Copy)]
struct KnotLine {
    axis: usize,
    index: usize,
    value: f64,
}

impl KnotLine {
    fn find(face: &FaceRecord) -> Option<Self> {
        let surface = &face.surface;
        let weight = surface.control_points.first()?.first()?.w;
        if face.loops.len() != 1
            || face.loops[0].coedges.len() != 4
            || !(weight.is_finite() && weight > 0.0)
            || surface
                .control_points
                .iter()
                .flatten()
                .any(|p| p.w != weight)
        {
            return None;
        }
        let mut line = None;
        for (axis, knots, degree) in [
            (0, &surface.knots_u, surface.degree_u),
            (1, &surface.knots_v, surface.degree_v),
        ] {
            let end = knots.len().checked_sub(degree + 1)?;
            let mut index = degree + 1;
            while index < end {
                let value = knots[index];
                let count = knots[index..].partition_point(|&k| k == value);
                if value > knots[degree] && value < knots[end] && count >= degree.max(1) {
                    if count != degree || line.is_some() {
                        return None;
                    }
                    line = Some(Self { axis, index, value });
                }
                index += count.max(1);
            }
        }
        let line = line?;
        (surface.closed_directions().ok()? == (false, false)).then_some(line)
    }

    fn split(self, surface: &NurbsSurface) -> Option<[NurbsSurface; 2]> {
        let (knots, degree) = if self.axis == 0 {
            (&surface.knots_u, surface.degree_u)
        } else {
            (&surface.knots_v, surface.degree_v)
        };
        // The knot already has multiplicity p. Splitting needs the shared
        // control row and one additional endpoint knot on each side.
        let mut left_knots = knots[..self.index + degree].to_vec();
        left_knots.push(self.value);
        let mut right_knots = vec![self.value; degree + 1];
        right_knots.extend_from_slice(&knots[self.index + degree..]);
        let [left, right] = [left_knots, right_knots];
        let at = self.index;
        let [left_net, right_net] = if self.axis == 0 {
            [
                surface.control_points[..at].to_vec(),
                surface.control_points[at - 1..].to_vec(),
            ]
        } else {
            [
                surface
                    .control_points
                    .iter()
                    .map(|row| row[..at].to_vec())
                    .collect(),
                surface
                    .control_points
                    .iter()
                    .map(|row| row[at - 1..].to_vec())
                    .collect(),
            ]
        };
        let make = |line_knots, net| {
            let (ku, kv) = if self.axis == 0 {
                (line_knots, surface.knots_v.clone())
            } else {
                (surface.knots_u.clone(), line_knots)
            };
            NurbsSurface::new(surface.degree_u, surface.degree_v, ku, kv, net).ok()
        };
        Some([make(left, left_net)?, make(right, right_net)?])
    }

    fn clips(self, corners: [FaceVertex; 3]) -> bool {
        corners.iter().any(|p| p.uv[self.axis] < self.value)
            && corners.iter().any(|p| p.uv[self.axis] > self.value)
    }

    fn polygon(self, corners: [FaceVertex; 3], keep_high: bool) -> Vec<FaceVertex> {
        let inside = |vertex: FaceVertex| {
            let value = vertex.uv[self.axis];
            if keep_high {
                value >= self.value
            } else {
                value <= self.value
            }
        };
        let mut result = Vec::with_capacity(4);
        for (a, b) in [
            (corners[2], corners[0]),
            (corners[0], corners[1]),
            (corners[1], corners[2]),
        ] {
            if inside(a) != inside(b)
                && a.uv[self.axis] != self.value
                && b.uv[self.axis] != self.value
            {
                let t = (self.value - a.uv[self.axis]) / (b.uv[self.axis] - a.uv[self.axis]);
                let uv = std::array::from_fn(|axis| {
                    if axis == self.axis {
                        self.value
                    } else {
                        (1.0 - t) * a.uv[axis] + t * b.uv[axis]
                    }
                });
                let position = a.position.scale(1.0 - t).add(b.position.scale(t));
                result.push(FaceVertex { uv, position });
            }
            if inside(b) {
                result.push(b);
            }
        }
        result
    }
}

pub(super) fn wants_uv(face: &FaceRecord) -> bool {
    KnotLine::find(face).is_some()
}

pub(super) struct SplineProof<'a> {
    face: &'a FaceRecord,
    uv: &'a FaceUvs,
    line: KnotLine,
    left: SplineBound,
    right: SplineBound,
    trim: Vec<TrimPiece>,
    pad: f64,
}

impl<'a> SplineProof<'a> {
    pub(super) fn new(face: &'a FaceRecord, uv: &'a FaceUvs) -> Option<Self> {
        let line = KnotLine::find(face)?;
        let [left, right] = line.split(&face.surface)?;
        let (left, right) = (SplineBound::new(&left)?, SplineBound::new(&right)?);
        let trim = trim_pieces(face)?;
        let scale = face
            .surface
            .control_points
            .iter()
            .flatten()
            .map(|p| p.point().ok().map(|p| p.length()))
            .collect::<Option<Vec<_>>>()?
            .into_iter()
            .fold(1.0_f64, f64::max);
        let pad = 512.0 * f64::EPSILON * scale;
        Some(Self {
            face,
            uv,
            line,
            left,
            right,
            trim,
            pad,
        })
    }

    pub(super) fn triangle(
        &self,
        indices: [u32; 3],
        positions: [Vec3; 3],
        chord: f64,
    ) -> (Option<f64>, bool) {
        let uv = indices.map(|index| {
            self.uv
                .values
                .get((index as usize).checked_sub(self.uv.first_vertex)?)
                .copied()
        });
        let [Some(a), Some(b), Some(c)] = uv else {
            return (None, false);
        };
        let uv = [a, b, c];
        let corners = std::array::from_fn(|i| FaceVertex {
            uv: uv[i],
            position: positions[i],
        });
        let crossed = self.line.clips(corners);
        if !enclosed(&self.trim, uv) {
            return (None, crossed);
        }
        (self.upper(corners, chord), crossed)
    }

    fn upper(&self, corners: [FaceVertex; 3], chord: f64) -> Option<f64> {
        let mut residuals = Vec::with_capacity(4);
        if !self.line.clips(corners) {
            let spline = if corners
                .iter()
                .any(|p| p.uv[self.line.axis] > self.line.value)
            {
                &self.right
            } else {
                &self.left
            };
            return spline_triangle_bound(
                spline,
                self.face,
                &corners,
                [0, 1, 2],
                &mut residuals,
                Some(chord),
            );
        }
        let mut largest = 0.0_f64;
        for (keep_high, spline) in [(false, &self.left), (true, &self.right)] {
            let polygon = self.line.polygon(corners, keep_high);
            if polygon.len() < 3 {
                return None;
            }
            residuals.clear();
            for i in 1..polygon.len().saturating_sub(1) {
                let bound = spline_triangle_bound(
                    spline,
                    self.face,
                    &polygon,
                    [0, i, i + 1],
                    &mut residuals,
                    Some(chord),
                )?;
                largest = largest.max(bound);
            }
        }
        let scale = corners
            .iter()
            .map(|p| p.position.length())
            .fold(1.0_f64, f64::max);
        Some(largest + self.pad + 512.0 * f64::EPSILON * scale)
    }
}

fn trim_pieces(face: &FaceRecord) -> Option<Vec<TrimPiece>> {
    let [rim] = face.loops.as_slice() else {
        return None;
    };
    let edges: &[_; 4] = rim.coedges.as_slice().try_into().ok()?;
    let [u0, u1] = face.surface.domain_u().ok()?;
    let [v0, v1] = face.surface.domain_v().ok()?;
    let scale = u0.abs().max(u1.abs()).max(v0.abs()).max(v1.abs()).max(1.0);
    let pad = 1e-10 * scale;
    let mut pieces = Vec::new();
    let mut ends = [[Vec3::default(); 2]; 4];
    for (i, edge) in edges.iter().enumerate() {
        let curve = &edge.pcurve;
        let [a, b] = curve.domain().ok()?;
        if curve.knots.iter().take(curve.degree + 1).any(|&k| k != a)
            || curve
                .knots
                .iter()
                .rev()
                .take(curve.degree + 1)
                .any(|&k| k != b)
        {
            return None;
        }
        let uv = |p: Vec3| Vec3::new(p.x, p.y, 0.0);
        ends[i] = [
            uv(curve.control_points.first()?.point().ok()?),
            uv(curve.control_points.last()?.point().ok()?),
        ];
    }
    for (i, edge) in edges.iter().enumerate() {
        let next = ends[(i + 1) % 4][0];
        let gap = next.sub(ends[i][1]);
        if gap.x.abs() > 1e-7 * (u1 - u0) || gap.y.abs() > 1e-7 * (v1 - v0) {
            return None;
        }
        TrimPiece::append_curve(&edge.pcurve, pad, 7, &mut pieces)?;
        pieces.push(TrimPiece::new(&[ends[i][1], next], pad)?);
    }
    Some(pieces)
}

/// Exclude every authored arc hull from this connected UV triangle, then
/// test one point for winding. The chords and original arcs are homotopic
/// inside their hulls without crossing the triangle.
fn enclosed(trim: &[TrimPiece], uv: [[f64; 2]; 3]) -> bool {
    let points = uv.map(|[u, v]| Vec3::new(u, v, 0.0));
    if points
        .iter()
        .any(|point| !(point.x.is_finite() && point.y.is_finite()))
    {
        return false;
    }
    let centroid = points[0]
        .scale(1.0 / 3.0)
        .add(points[1].scale(1.0 / 3.0))
        .add(points[2].scale(1.0 / 3.0));
    let mut inside = false;
    for piece in trim {
        if !piece.separates(points) {
            return false;
        }
        inside ^= piece.crosses_ray(centroid);
    }
    inside
}

