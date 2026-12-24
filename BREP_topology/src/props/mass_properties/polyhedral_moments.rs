//! Signed polygon and tetrahedron moments for a proved closed planar solid.

use super::{BrepSolid, MassProperties, MomentSums, NurbsCurve, NurbsSurface, Vec3};
use crate::topology::CoedgeRecord;
use rustc_hash::FxHashMap;

fn finite(p: Vec3) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

fn nearby_difference(a: Vec3, b: Vec3, band: f64) -> Option<Vec3> {
    let d = a.sub(b);
    let abs = Vec3::new(d.x.abs(), d.y.abs(), d.z.abs());
    (finite(abs) && abs.x.max(abs.y).max(abs.z) <= band).then_some(abs)
}

fn close(a: Vec3, b: Vec3, band: f64) -> bool {
    nearby_difference(a, b, band).is_some()
}

fn linear_domain(curve: &NurbsCurve) -> Option<[f64; 2]> {
    let [a, b, c, d] = curve.knots.as_slice() else {
        return None;
    };
    (curve.degree == 1
        && curve.control_points.len() == 2
        && curve
            .control_points
            .iter()
            .all(|p| p.w > 0.0 && p.w.is_finite())
        && a.is_finite()
        && d.is_finite()
        && a == b
        && c == d
        && a < d)
        .then_some([*a, *d])
}

struct Plane {
    anchor: Vec3,
    u: Vec3,
    v: Vec3,
    lower: [f64; 2],
    upper: [f64; 2],
}

impl Plane {
    fn from_patch(surface: &NurbsSurface, band: f64) -> Option<Self> {
        let [row0, row1] = surface.control_points.as_slice() else {
            return None;
        };
        let ([p00, p01], [p10, p11]) = (row0.as_slice(), row1.as_slice()) else {
            return None;
        };
        if surface.degree_u != 1
            || surface.degree_v != 1
            || !p00.w.is_finite()
            || p00.w <= 0.0
            || [p01.w, p10.w, p11.w].iter().any(|&weight| weight != p00.w)
        {
            return None;
        }
        let ([u0, u_mid, u_end, u1], [v0, v_mid, v_end, v1]) =
            (surface.knots_u.as_slice(), surface.knots_v.as_slice())
        else {
            return None;
        };
        if u0 != u_mid || u1 != u_end || v0 != v_mid || v1 != v_end {
            return None;
        }
        let (du, dv) = (u1 - u0, v1 - v0);
        if !du.is_finite() || !dv.is_finite() || du <= 0.0 || dv <= 0.0 {
            return None;
        }
        let (p00, p01, p10, p11) = (
            p00.point().ok()?,
            p01.point().ok()?,
            p10.point().ok()?,
            p11.point().ok()?,
        );
        let u = p10.sub(p00);
        let v = p01.sub(p00);
        let normal = u.cross(v).length();
        if !normal.is_finite() || normal == 0.0 || !close(p11, p00.add(u).add(v), band) {
            return None;
        }
        Some(Self {
            anchor: p00,
            u: u.scale(1.0 / du),
            v: v.scale(1.0 / dv),
            lower: [*u0, *v0],
            upper: [*u1, *v1],
        })
    }

    fn eval(&self, uv: Vec3, band: f64) -> Option<Vec3> {
        if !(self.lower[0]..=self.upper[0]).contains(&uv.x)
            || !(self.lower[1]..=self.upper[1]).contains(&uv.y)
        {
            // A split can place an endpoint an ulp beyond its planar chart.
            // Check the excess in world space before using the affine map.
            let u = uv.x.clamp(self.lower[0], self.upper[0]);
            let v = uv.y.clamp(self.lower[1], self.upper[1]);
            let excess = self.u.scale(uv.x - u).add(self.v.scale(uv.y - v));
            if !close(excess, Vec3::default(), band) {
                return None;
            }
        }
        let p = self
            .anchor
            .add(self.u.scale(uv.x - self.lower[0]))
            .add(self.v.scale(uv.y - self.lower[1]));
        finite(p).then_some(p)
    }

    fn trim_displacement(&self, coedge: &CoedgeRecord, a: Vec3, b: Vec3, band: f64) -> Option<f64> {
        linear_domain(&coedge.pcurve)?;
        let p = self.eval(coedge.pcurve.control_points[0].point().ok()?, band)?;
        let q = self.eval(coedge.pcurve.control_points[1].point().ok()?, band)?;
        let p = nearby_difference(p, a, band)?;
        let q = nearby_difference(q, b, band)?;
        Some((p.x + p.y + p.z).max(q.x + q.y + q.z))
    }
}

struct LineEdge {
    vertices: [u64; 2],
    uses: [bool; 2],
    shell: Option<usize>,
}

#[derive(Default)]
struct Sum {
    value: f64,
    correction: f64,
}

impl Sum {
    fn add(&mut self, term: f64) {
        let next = self.value + term;
        self.correction += if self.value.abs() >= term.abs() {
            (self.value - next) + term
        } else {
            (term - next) + self.value
        };
        self.value = next;
    }

    fn get(&self) -> f64 {
        self.value + self.correction
    }
}

#[derive(Default)]
struct Integrals {
    area: Sum,
    volume: Sum,
    trim_volume_scale: Sum,
    first: [Sum; 3],
    second: [Sum; 3],
    mixed: [Sum; 3],
}

impl Integrals {
    fn add_tetrahedron(&mut self, a: Vec3, b: Vec3, c: Vec3) {
        let volume = a.dot(b.cross(c)) / 6.0;
        self.volume.add(volume);
        let a = [a.x, a.y, a.z];
        let b = [b.x, b.y, b.z];
        let c = [c.x, c.y, c.z];
        let s = std::array::from_fn::<_, 3, _>(|i| a[i] + b[i] + c[i]);
        for i in 0..3 {
            self.first[i].add(volume * s[i] * 0.25);
            self.second[i]
                .add(volume * (s[i] * s[i] + a[i] * a[i] + b[i] * b[i] + c[i] * c[i]) / 20.0);
        }
        for (slot, (i, j)) in [(0, 1), (0, 2), (1, 2)].into_iter().enumerate() {
            self.mixed[slot]
                .add(volume * (s[i] * s[j] + a[i] * a[j] + b[i] * b[j] + c[i] * c[j]) / 20.0);
        }
    }
}

/// Integral over the oriented signed fan of each planar loop. A fan of
/// signed triangles also represents a concave polygon or a hole. With one
/// common origin, each triangle makes a signed tetrahedron; summing cancels
/// the artificial interior faces and preserves negatively oriented voids.
pub(super) fn read(solid: &BrepSolid) -> Option<(MassProperties, MomentSums, Vec3)> {
    if solid.kind != crate::BodyKind::Solid || !solid.cells.is_empty() || solid.shells.is_empty() {
        return None;
    }
    let mut lower = solid.vertices.first()?.point;
    let mut upper = lower;
    let mut vertices = FxHashMap::default();
    for vertex in &solid.vertices {
        let p = vertex.point;
        if !finite(p) || vertices.insert(vertex.id, p).is_some() {
            return None;
        }
        lower = Vec3::new(lower.x.min(p.x), lower.y.min(p.y), lower.z.min(p.z));
        upper = Vec3::new(upper.x.max(p.x), upper.y.max(p.y), upper.z.max(p.z));
    }
    let span = upper.sub(lower);
    let origin = lower.add(span.scale(0.5));
    let extent = span.x.max(span.y).max(span.z);
    let scale = [upper.x, upper.y, upper.z, lower.x, lower.y, lower.z, extent]
        .into_iter()
        .map(f64::abs)
        .fold(0.0, f64::max);
    let band = 128.0 * f64::EPSILON * scale;
    if !finite(origin) || !extent.is_finite() || extent <= 0.0 || band >= extent * 1e-7 {
        return None;
    }
    let mut edges = FxHashMap::default();
    for edge in &solid.edges {
        let [first, last] = linear_domain(&edge.curve)?;
        let ids = [edge.start_vertex_id, edge.end_vertex_id];
        if edge.degenerate || ids[0] == ids[1] {
            return None;
        }
        let ends = [edge.t0, edge.t1];
        for (t, expected) in ends.into_iter().zip(ids) {
            if !(first..=last).contains(&t) {
                return None;
            }
            let point = if t == first {
                edge.curve.control_points[0].point().ok()?
            } else if t == last {
                edge.curve.control_points[1].point().ok()?
            } else {
                edge.curve.evaluate(t).ok()?
            };
            if !close(point, *vertices.get(&expected)?, band) {
                return None;
            }
        }
        if edges
            .insert(
                edge.id,
                LineEdge {
                    vertices: ids,
                    uses: [false; 2],
                    shell: None,
                },
            )
            .is_some()
        {
            return None;
        }
    }
    let mut sums = Integrals::default();
    for (index, shell) in solid.shells.iter().enumerate() {
        if shell.faces.is_empty() {
            return None;
        }
        for face in &shell.faces {
            let plane = Plane::from_patch(&face.surface, band)?;
            let mut vector_area = Vec3::default();
            let mut trim_displacement: f64 = 0.0;
            if face.loops.is_empty() {
                return None;
            }
            for boundary in &face.loops {
                if boundary.coedges.len() < 3 {
                    return None;
                }
                let mut start = None;
                let mut previous = None;
                let mut anchor = Vec3::default();
                for coedge in &boundary.coedges {
                    let edge = edges.get_mut(&coedge.edge_id)?;
                    let direction = usize::from(!coedge.forward);
                    if edge.uses[direction] || edge.shell.is_some_and(|s| s != index) {
                        return None;
                    }
                    edge.uses[direction] = true;
                    edge.shell = Some(index);
                    let a = edge.vertices[direction];
                    let b = edge.vertices[1 - direction];
                    let p = *vertices.get(&a)?;
                    let q = *vertices.get(&b)?;
                    trim_displacement =
                        trim_displacement.max(plane.trim_displacement(coedge, p, q, band)?);
                    if let Some(expected) = previous {
                        if a != expected {
                            return None;
                        }
                    } else {
                        start = Some(a);
                        anchor = p;
                    }
                    previous = Some(b);
                    if Some(a) != start && Some(b) != start {
                        vector_area = vector_area.add(p.sub(anchor).cross(q.sub(anchor)));
                        sums.add_tetrahedron(anchor.sub(origin), p.sub(origin), q.sub(origin));
                    }
                }
                if start != previous {
                    return None;
                }
            }
            let area = 0.5 * vector_area.length();
            if !area.is_finite() || area == 0.0 {
                return None;
            }
            sums.area.add(area);
            sums.trim_volume_scale.add(area * trim_displacement);
        }
    }
    if edges.values().any(|edge| edge.uses != [true; 2]) {
        return None;
    }
    let area = sums.area.get();
    let volume = sums.volume.get();
    // The topology and the planar pcurves can agree to roundoff in position
    // while disagreeing materially relative to a thin solid's volume. Use
    // area times boundary displacement as the volume sensitivity scale. The
    // 1e-12 relative budget leaves those readings to trimmed integration.
    let trim_volume_scale = sums.trim_volume_scale.get();
    let (moments, seconds, products) = (
        sums.first.map(|s| s.get()),
        sums.second.map(|s| s.get()),
        sums.mixed.map(|s| s.get()),
    );
    if !area.is_finite()
        || !volume.is_finite()
        || volume <= 1e-30
        || !trim_volume_scale.is_finite()
        || trim_volume_scale > volume * 1e-12
        || moments
            .iter()
            .chain(&seconds)
            .chain(&products)
            .any(|n| !n.is_finite())
    {
        return None;
    }
    Some((
        MassProperties {
            surface_area: area,
            volume,
        },
        MomentSums {
            moments,
            seconds,
            products,
        },
        origin,
    ))
}

