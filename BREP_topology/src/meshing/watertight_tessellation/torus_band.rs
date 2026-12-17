//! Interior rows for a level, seam-cut ring-torus band. The trim assembler
//! chooses the band and supplies both shared rim chains. The metric proposes
//! stations; an independent bound checks the whole of every output triangle.

use super::*;
use crate::{
    circle_angle_to_parameter, make_arc, make_revolution, AnalyticSurface, RevolutionFrame,
};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, TAU};

pub(super) fn mode() -> crate::env_read::Mode {
    crate::mode_switch!("BREP_TESS_ANISOTROPIC_TORUS_BAND", true)
}

pub(super) struct Band {
    frame: RevolutionFrame,
    major: f64,
    minor: f64,
    carrier_slack: f64,
}

impl Band {
    pub(super) fn recognize(face: &FaceRecord) -> Option<Self> {
        let AnalyticSurface::Torus {
            frame,
            major_radius: major,
            minor_radius: minor,
        } = face.surface.analytic()?
        else {
            return None;
        };
        let (major, minor) = (*major, *minor);
        // Reconstruct the canonical net on the same knots. In a local
        // homogeneous frame P = X/w, so the bound on |P-Q| is
        // (max|X-Y| + max|w-v| max|Q|)/min(w); the basis is nonnegative and
        // sums to one, and Q stays in the reference Cartesian control hull.
        let tube = make_arc(
            frame.origin.add(frame.x_axis.scale(major)),
            frame.x_axis,
            frame.axis,
            minor,
            0.0,
            TAU,
        )
        .ok()?;
        let reference = make_revolution(frame.origin, frame.axis, &tube, TAU).ok()?;
        let surface = &face.surface;
        if surface.knots_u.as_slice() != reference.knots_u.as_slice()
            || surface.knots_v.as_slice() != reference.knots_v.as_slice()
        {
            return None;
        }
        let mut net_delta: f64 = 0.0;
        let mut weight_delta: f64 = 0.0;
        let mut min_weight = f64::INFINITY;
        let mut hull: f64 = 0.0;
        for (p, q) in surface
            .control_points
            .iter()
            .flatten()
            .zip(reference.control_points.iter().flatten())
        {
            let dw = p.w - q.w;
            let delta = Vec3::new(p.x - q.x, p.y - q.y, p.z - q.z).sub(frame.origin.scale(dw));
            net_delta = net_delta.max(delta.length());
            weight_delta = weight_delta.max(dw.abs());
            min_weight = min_weight.min(p.w);
            hull = hull.max(q.point().ok()?.sub(frame.origin).length());
        }
        let roundoff = 256.0 * f64::EPSILON * (1.0 + major + minor + frame.origin.length());
        let carrier_slack = (net_delta + weight_delta * hull) / min_weight + roundoff;
        (min_weight > 0.0 && carrier_slack.is_finite()).then(|| Self {
            frame: frame.clone(),
            major,
            minor,
            carrier_slack,
        })
    }

    fn coordinates(&self, point: Vec3) -> Coordinates {
        let delta = point.sub(self.frame.origin);
        let z = delta.dot(self.frame.axis);
        let radial = delta.sub(self.frame.axis.scale(z));
        let rho = radial.length();
        let tube = Vec3::new(rho - self.major, 0.0, z);
        let radius = tube.length();
        Coordinates {
            radial,
            radial_unit: radial.scale(rho.recip()),
            rho,
            tube,
            tube_unit: tube.scale(radius.recip()),
            radius,
        }
    }

    fn certify(&self, corners: [Coordinates; 3]) -> f64 {
        let first = corners[0];
        let mut min_rho = first.rho;
        let mut min_radius = first.radius;
        let mut radial_support = first.rho;
        let mut tube_support = first.radius;
        let mut tube_x: f64 = 0.0;
        let mut residual: f64 = 0.0;
        for corner in corners {
            min_rho = min_rho.min(corner.rho);
            min_radius = min_radius.min(corner.radius);
            radial_support = radial_support.min(corner.radial.dot(first.radial_unit));
            tube_support = tube_support.min(corner.tube.dot(first.tube_unit));
            tube_x = tube_x.max(corner.tube.x.abs());
            residual = residual.max((corner.radius - self.minor).abs());
        }
        if !(radial_support > 0.0 && tube_support > 0.0) {
            return f64::INFINITY;
        }
        // For vectors v_i and weights l_i summing to one, the squared
        // difference of the mean lengths and the length of the mean is
        // sum_ij l_i l_j |v_i||v_j| |unit(v_i)-unit(v_j)|², over i<j.
        // Divide by the sum of those lengths, bounded below by the smallest
        // radius and a support plane, to bound the radial interpolation error.
        let pairs = [(0, 1), (1, 2), (2, 0)];
        let radial = pairs.map(|(i, j)| {
            let a = corners[i];
            let b = corners[j];
            let direction = a.radial_unit.sub(b.radial_unit);
            a.rho * b.rho * direction.dot(direction) / (min_rho + radial_support)
        });
        let max_radial = pair_max(radial);
        // The radial error shifts the interpolated tube coordinates only in x.
        // The derivative of the tube length along that segment is |x|/|tube|.
        let azimuth_factor = if tube_support > max_radial {
            ((tube_x + max_radial) / (tube_support - max_radial)).min(1.0)
        } else {
            1.0
        };
        let contributions = std::array::from_fn(|k| {
            let (i, j) = pairs[k];
            let a = corners[i];
            let b = corners[j];
            let direction = a.tube_unit.sub(b.tube_unit);
            a.radius * b.radius * direction.dot(direction) / (min_radius + tube_support)
                + azimuth_factor * radial[k]
        });
        residual + pair_max(contributions) + self.carrier_slack
    }

    pub(super) fn triangle_bound(&self, corners: [Vec3; 3]) -> f64 {
        self.certify(corners.map(|point| self.coordinates(point)))
    }

    pub(super) fn distance_lower(&self, point: Vec3) -> f64 {
        ((self.coordinates(point).radius - self.minor).abs() - self.carrier_slack).max(0.0)
    }

    pub(super) fn chord_bound(&self, corners: [Vec3; 3], chord: f64) -> f64 {
        let bound = self.triangle_bound(corners);
        if bound <= chord {
            return bound;
        }
        self.prove_subtriangles(corners, chord, 3).unwrap_or(bound)
    }

    // Prove smaller pieces of the same flat triangle before changing its
    // vertices or its diagonal. A loose bound should not force refinement.
    fn prove_subtriangles(&self, corners: [Vec3; 3], chord: f64, depth: usize) -> Option<f64> {
        let bound = self.triangle_bound(corners);
        if bound <= chord {
            return Some(bound);
        }
        if depth == 0 {
            return None;
        }
        let [a, b, c] = corners;
        let ab = a.add(b).scale(0.5);
        let bc = b.add(c).scale(0.5);
        let ca = c.add(a).scale(0.5);
        let centre = a.add(b).add(c).scale(1.0 / 3.0);
        if [ab, bc, ca, centre].iter().any(|&p| {
            (self.coordinates(p).radius - self.minor).abs() + self.carrier_slack > chord
        }) {
            return None;
        }
        let mut maximum = 0.0f64;
        for piece in [[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]] {
            maximum = maximum.max(self.prove_subtriangles(piece, chord, depth - 1)?);
        }
        Some(maximum)
    }

    pub(super) fn centroid_stats(&self, mesh: &Mesh, first_index: usize) -> (usize, f64, f64) {
        let mut count = 0;
        let mut maximum: f64 = 0.0;
        let mut sum = 0.0;
        for triangle in mesh.indices[first_index..].as_chunks::<3>().0 {
            let [a, b, c] = triangle.map(|i| mesh_point(mesh, i));
            let point = a.add(b).add(c).scale(1.0 / 3.0);
            let distance = (self.coordinates(point).radius - self.minor).abs();
            count += 1;
            maximum = maximum.max(distance);
            sum += distance;
        }
        (count, maximum, sum / (count.max(1) as f64))
    }

    fn station(&self, u: f64, angle: f64) -> FaceVertex {
        let theta = angle_of(u.rem_euclid(1.0));
        let phi = angle.rem_euclid(TAU);
        let (sin_u, cos_u) = theta.sin_cos();
        let (sin_v, cos_v) = phi.sin_cos();
        let direction = self
            .frame
            .x_axis
            .scale(cos_u)
            .add(self.frame.y_axis.scale(sin_u));
        let position = self
            .frame
            .origin
            .add(direction.scale(self.major + self.minor * cos_v))
            .add(self.frame.axis.scale(self.minor * sin_v));
        FaceVertex {
            uv: [u, parameter_of(angle)],
            position,
        }
    }
}

pub(super) fn mesh_point(mesh: &Mesh, index: u32) -> Vec3 {
    let i = 3 * index as usize;
    Vec3::new(
        mesh.positions[i],
        mesh.positions[i + 1],
        mesh.positions[i + 2],
    )
}

#[derive(Clone, Copy)]
struct Coordinates {
    radial: Vec3,
    radial_unit: Vec3,
    rho: f64,
    tube: Vec3,
    tube_unit: Vec3,
    radius: f64,
}

/// Maximize a*l0*l1 + b*l1*l2 + c*l2*l0 on the barycentric simplex.
/// In an obtuse metric the maximum is on an edge. Otherwise the interior
/// stationary point gives abc/(2ab+2bc+2ca-a²-b²-c²).
fn pair_max(weights: [f64; 3]) -> f64 {
    let [a, b, c] = weights;
    let largest = a.max(b).max(c);
    let smallest = a.min(b).min(c);
    if largest == 0.0 {
        return 0.0;
    }
    if largest >= a + b + c - largest {
        return largest / 4.0;
    }
    let [a, b, c] = weights.map(|w| w / largest);
    let det = 2.0 * (a * b + b * c + c * a) - (a * a + b * b + c * c);
    if det <= 1e-6 {
        // Bounding the other two weights by the largest gives this stable
        // upper bound, including when the stationary point is ill-conditioned.
        return largest / (4.0 - smallest / largest);
    }
    largest * (a * b * c / det).max(0.25)
}

fn angle_of(parameter: f64) -> f64 {
    let span = (parameter * 4.0).floor();
    let local = parameter * 4.0 - span;
    span * FRAC_PI_2 + 2.0 * (local * FRAC_1_SQRT_2).atan2(1.0 - local + local * FRAC_1_SQRT_2)
}

fn parameter_of(angle: f64) -> f64 {
    (angle / TAU).floor() + circle_angle_to_parameter(4, TAU, angle.rem_euclid(TAU))
}

fn rims(polygon: &[FaceVertex]) -> Option<[Vec<FaceVertex>; 2]> {
    let (lo, hi) = polygon
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
            (lo.min(v.uv[1]), hi.max(v.uv[1]))
        });
    let epsilon = 1e-9;
    if !(hi - lo > 8.0 * epsilon && hi - lo <= 0.5) {
        return None;
    }
    let mut rows = [Vec::new(), Vec::new()];
    let side = |vertex: &FaceVertex| {
        let [u, v] = vertex.uv;
        [
            (v - lo).abs() <= epsilon,
            (u - 1.0).abs() <= epsilon,
            (v - hi).abs() <= epsilon,
            u.abs() <= epsilon,
        ]
    };
    // Every polygon segment lies on one of the four rectangle sides and
    // advances in that side's orientation. Synthetic seam columns are
    // interior to the closed face; only the two authored rims are carried.
    for (a, b) in polygon.iter().zip(polygon.iter().cycle().skip(1)) {
        let s = side(a);
        let t = side(b);
        let advances = [
            b.uv[0] > a.uv[0],
            b.uv[1] > a.uv[1],
            b.uv[0] < a.uv[0],
            b.uv[1] < a.uv[1],
        ];
        if !(0..4).any(|k| s[k] && t[k] && advances[k]) {
            return None;
        }
        if s[0] {
            rows[0].push(*a);
        }
        if s[2] {
            rows[1].push(*a);
        }
    }
    for row in &mut rows {
        row.sort_unstable_by(|a, b| a.uv[0].total_cmp(&b.uv[0]));
        let (first, last) = (row.first()?, row.last()?);
        if !(first.uv[0].abs() <= epsilon
            && (last.uv[0] - 1.0).abs() <= epsilon
            && first.position.sub(last.position).length() == 0.0
            && row.windows(2).all(|p| p[0].uv[0] < p[1].uv[0]))
        {
            return None;
        }
    }
    Some(rows)
}

pub(super) struct Trial {
    pub(super) vertices: Vec<FaceVertex>,
    pub(super) triangles: Vec<[usize; 3]>,
    pub(super) bound: f64,
}

pub(super) fn build(
    polygon: &[FaceVertex],
    band: &Band,
    chord: f64,
) -> Result<Trial, &'static str> {
    let [lower, upper] = rims(polygon).ok_or("rim polygon is not a level rectangle")?;
    let lo = angle_of(
        lower
            .iter()
            .map(|v| v.uv[1])
            .fold(f64::NEG_INFINITY, f64::max),
    );
    let hi = angle_of(upper.iter().map(|v| v.uv[1]).fold(f64::INFINITY, f64::min));
    if !(hi > lo && band.carrier_slack < 0.01 * chord) {
        return Err("insufficient chord or trim separation");
    }
    for density in [1.0, 0.75, 0.5] {
        if let Some(trial) = build_rows([&lower, &upper], [lo, hi], band, chord, density) {
            return Ok(trial);
        }
    }
    Err("triangle certificate or row budget")
}

fn build_rows(
    rims: [&[FaceVertex]; 2],
    angles: [f64; 2],
    band: &Band,
    chord: f64,
    density: f64,
) -> Option<Trial> {
    let [lo, hi] = angles;
    let minor_step = density * (2.0 * chord / band.minor).sqrt();
    let rows = ((hi - lo) / minor_step).ceil().max(4.0) as usize;
    if rows > MAX_FACE_TRIANGLES / 8 {
        return None;
    }
    let mut vertices = rims[0].to_vec();
    let mut triangles = Vec::new();
    let mut previous = 0..vertices.len();
    for row in 1..=rows {
        let start = vertices.len();
        if row == rows {
            vertices.extend_from_slice(rims[1]);
        } else {
            let angle = lo + (hi - lo) * row as f64 / rows as f64;
            if row == 1 || row + 1 == rows {
                // A near-chord protected rim is the base of its triangles.
                // Put the next row's stations above the angular midpoints.
                let rim = rims[usize::from(row != 1)];
                vertices.push(band.station(0.0, angle));
                for pair in rim.windows(2) {
                    let u = parameter_of(0.5 * (angle_of(pair[0].uv[0]) + angle_of(pair[1].uv[0])));
                    vertices.push(band.station(u, angle));
                }
                vertices.push(band.station(1.0, angle));
            } else {
                // Normal sag along an azimuth is proportional to rho*|cos(phi)|.
                // Keep some density near cos(phi)=0, where the first nonzero
                // normal displacement from an azimuthal chord is fourth order.
                let cosine = angle.cos().abs().max((chord / band.minor).sqrt());
                let azimuth_step =
                    density * (4.0 * chord / ((band.major + band.minor) * cosine)).sqrt();
                let divisions = (TAU / azimuth_step.min(0.2)).ceil() as usize;
                if divisions > MAX_FACE_TRIANGLES / rows {
                    return None;
                }
                vertices.push(band.station(0.0, angle));
                for k in 1..divisions {
                    vertices
                        .push(band.station(parameter_of(TAU * k as f64 / divisions as f64), angle));
                }
                vertices.push(band.station(1.0, angle));
            }
        }
        let next = start..vertices.len();
        if triangles.len() + previous.len() + next.len() > MAX_FACE_TRIANGLES {
            return None;
        }
        let (mut a, mut b) = (previous.start, next.start);
        while a + 1 < previous.end || b + 1 < next.end {
            let step_a = b + 1 == next.end
                || (a + 1 < previous.end
                    && (vertices[a + 1].uv[0] - vertices[b].uv[0]).abs()
                        <= (vertices[a].uv[0] - vertices[b + 1].uv[0]).abs());
            if step_a {
                triangles.push([a, a + 1, b]);
                a += 1;
            } else {
                triangles.push([a, b + 1, b]);
                b += 1;
            }
        }
        previous = next;
    }
    let coordinates: Vec<_> = vertices
        .iter()
        .map(|v| band.coordinates(v.position))
        .collect();
    let normals: Vec<_> = coordinates
        .iter()
        .map(|c| {
            c.radial_unit
                .scale(c.tube_unit.x)
                .add(band.frame.axis.scale(c.tube_unit.z))
        })
        .collect();
    let angular_bar = angular_tol().cos();
    let mut bound: f64 = 0.0;
    for &[a, b, c] in &triangles {
        let [na, nb, nc] = [normals[a], normals[b], normals[c]];
        if na.dot(nb).min(nb.dot(nc)).min(nc.dot(na)) < angular_bar {
            return None;
        }
        let triangle = [a, b, c];
        let sag = band.certify(triangle.map(|i| coordinates[i]));
        if !(sag <= chord) {
            if crate::env_read!("BREP_DEBUG_TESS_DISPATCH").is_some() {
                eprintln!(
                    "anisotropic torus density={density} bound={sag:.9e} chord={chord:.9e} triangle={:?}",
                    triangle.map(|i| vertices[i].uv),
                );
            }
            return None;
        }
        bound = bound.max(sag);
    }
    Some(Trial {
        vertices,
        triangles,
        bound,
    })
}

