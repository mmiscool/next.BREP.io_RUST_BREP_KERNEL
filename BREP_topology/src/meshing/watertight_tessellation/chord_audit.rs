//! Opt-in audit of a complete mesh against the solid that produced it.
//! This is a one-sided, positional chord check. The normal mesh path never calls it.

use super::scan_mesh::{FaceBound, triangle_bound_apex};
use super::spline_chord_audit::{CapturedUvs, SplineProof};
use super::{sphere_certificate, torus_band};
use crate::{
    AnalyticSurface, BrepSolid, FaceRecord, Mesh, NurbsSurface, SphereAtlas, Vec3, make_line,
    make_revolution,
};
use serde::Serialize;
use std::f64::consts::TAU;

#[derive(Debug, Serialize)]
pub struct MeshChordAudit {
    pub solid_id: u64,
    pub chord: f64,
    pub proved: usize,
    pub unresolved: usize,
    pub misses: usize,
    pub faces: Vec<FaceChordAudit>,
}

#[derive(Debug, Serialize)]
pub struct FaceChordAudit {
    pub face_id: u64,
    pub face_index: usize,
    pub carrier: &'static str,
    pub proved: usize,
    pub unresolved: usize,
    pub misses: usize,
    pub max_proved_bound: Option<f64>,
    pub worst_miss: Option<ChordMiss>,
    pub spline_knot_crossings: usize,
}

#[derive(Debug, Serialize)]
pub struct ChordMiss {
    pub triangle_index: usize,
    pub point: [f64; 3],
    pub lower_bound: f64,
}

/// Check the final f64 positions without changing the mesh. Face indices must
/// follow the complete watertight mesh convention (shell order, then face
/// order). Unsupported surfaces and unproved trimmed witnesses are unresolved.
pub fn audit_mesh_chord(
    solid: &BrepSolid,
    mesh: &Mesh,
    chord: f64,
) -> Result<MeshChordAudit, String> {
    audit_with_uv(solid, mesh, chord, None)
}

/// Native UV records from one explicit-quality export tessellation.
pub struct ExportChordCapture(CapturedUvs);

impl ExportChordCapture {
    /// Consume the capture to audit the same solid and mesh that produced it.
    pub fn audit(
        self,
        solid: &BrepSolid,
        mesh: &Mesh,
        chord: f64,
    ) -> Result<MeshChordAudit, String> {
        audit_with_uv(solid, mesh, chord, Some(&self.0))
    }
}

/// Prepare the export mesh and retain eligible native UVs for a later audit.
/// The caller can enforce its aggregate triangle budget before the audit.
pub fn tessellate_brep_for_audited_export(
    solid: &BrepSolid,
    chord: f64,
    angle: f64,
) -> Result<(Mesh, ExportChordCapture), String> {
    let mut captured = CapturedUvs::new();
    let mesh = super::orient::tessellate_brep_for_export_with_uv(
        solid,
        chord,
        angle,
        Some(&mut captured),
    )?;
    Ok((mesh, ExportChordCapture(captured)))
}

/// Build an ordinary watertight mesh and audit its final f64 facets. The
/// audited call keeps native UVs for eligible polynomial spline fragments.
pub fn tessellate_brep_watertight_audited(
    solid: &BrepSolid,
    chord: f64,
) -> Result<(Mesh, MeshChordAudit), String> {
    let mut captured = CapturedUvs::new();
    let mesh = super::orient::tessellate_with_samples_and_uv(
        solid,
        chord,
        None,
        None,
        Some(&mut captured),
    )?;
    let audit = audit_with_uv(solid, &mesh, chord, Some(&captured))?;
    Ok((mesh, audit))
}

enum AuditedFace<'a> {
    Analytic(FaceProof<'a>),
    Spline(SplineProof<'a>),
}

fn audit_with_uv(
    solid: &BrepSolid,
    mesh: &Mesh,
    chord: f64,
    captured: Option<&CapturedUvs>,
) -> Result<MeshChordAudit, String> {
    if !(chord.is_finite() && chord > 0.0) {
        return Err("chord audit requires a positive finite chord".into());
    }
    let (positions, position_tail) = mesh.positions.as_chunks::<3>();
    let (triangles, index_tail) = mesh.indices.as_chunks::<3>();
    if !position_tail.is_empty() || !index_tail.is_empty() || triangles.len() != mesh.face_ids.len()
    {
        return Err("chord audit requires packed positions and one face index per triangle".into());
    }
    let mut proofs = Vec::new();
    let mut faces = Vec::new();
    for (face_index, face) in solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .enumerate()
    {
        let analytic = face.surface.analytic();
        let uv = captured.and_then(|map| map.get(&(face_index as u32)));
        let proof = uv
            .and_then(|uv| SplineProof::new(face, uv))
            .map(AuditedFace::Spline)
            .or_else(|| {
                analytic
                    .and_then(|analytic| FaceProof::new(face, analytic))
                    .map(AuditedFace::Analytic)
            });
        proofs.push(proof);
        faces.push(FaceChordAudit {
            face_id: face.id,
            face_index,
            carrier: if uv.is_some() {
                "Polynomial spline with a C0 knot"
            } else {
                analytic.map_or("Unrecognized surface", AnalyticSurface::kind_label)
            },
            proved: 0,
            unresolved: 0,
            misses: 0,
            max_proved_bound: None,
            worst_miss: None,
            spline_knot_crossings: 0,
        });
    }

    for (triangle_index, (indices, &face_index)) in triangles.iter().zip(&mesh.face_ids).enumerate()
    {
        let Some(stats) = faces.get_mut(face_index as usize) else {
            return Err(format!(
                "chord audit triangle {triangle_index} has an invalid face index"
            ));
        };
        let corners = indices.map(|index| positions.get(index as usize));
        let [Some(a), Some(b), Some(c)] = corners else {
            return Err(format!(
                "chord audit triangle {triangle_index} has an invalid vertex index"
            ));
        };
        let corners = [a, b, c].map(|&[x, y, z]| Vec3::new(x, y, z));
        let reading = match &proofs[face_index as usize] {
            Some(AuditedFace::Analytic(proof)) => proof.triangle(corners, chord),
            Some(AuditedFace::Spline(proof)) => {
                let (bound, crossed) = proof.triangle(*indices, corners, chord);
                stats.spline_knot_crossings += usize::from(crossed);
                bound
                    .filter(|bound| *bound <= chord)
                    .map(TriangleReading::Proved)
            }
            None => None,
        };
        match reading {
            Some(TriangleReading::Proved(bound)) => {
                stats.proved += 1;
                stats.max_proved_bound =
                    Some(stats.max_proved_bound.map_or(bound, |old| old.max(bound)));
            }
            Some(TriangleReading::Miss(point, lower_bound)) => {
                stats.misses += 1;
                if stats
                    .worst_miss
                    .as_ref()
                    .is_none_or(|old| lower_bound > old.lower_bound)
                {
                    stats.worst_miss = Some(ChordMiss {
                        triangle_index,
                        point: [point.x, point.y, point.z],
                        lower_bound,
                    });
                }
            }
            None => stats.unresolved += 1,
        }
    }

    Ok(MeshChordAudit {
        solid_id: solid.id,
        chord,
        proved: faces.iter().map(|face| face.proved).sum(),
        unresolved: faces.iter().map(|face| face.unresolved).sum(),
        misses: faces.iter().map(|face| face.misses).sum(),
        faces,
    })
}

enum TriangleReading {
    Proved(f64),
    Miss(Vec3, f64),
}

struct FaceProof<'a> {
    surface: &'a NurbsSurface,
    analytic: &'a AnalyticSurface,
    carrier: Carrier,
    rectangle: Option<[f64; 4]>,
    complete: bool,
    evaluation_pad: f64,
}

enum Carrier {
    Plane {
        origin: Vec3,
        normal: Vec3,
        slack: f64,
    },
    Sphere(sphere_certificate::Certificate),
    Ruled {
        bound: FaceBound,
        slack: f64,
    },
    Torus(torus_band::Band),
}

impl<'a> FaceProof<'a> {
    fn new(face: &'a FaceRecord, analytic: &'a AnalyticSurface) -> Option<Self> {
        let surface = &face.surface;
        let mut scale = 1.0_f64;
        for control in surface.control_points.iter().flatten() {
            if !(control.w > 0.0 && control.w.is_finite()) {
                return None;
            }
            let length = control.point().ok()?.length();
            if !length.is_finite() {
                return None;
            }
            scale = scale.max(length);
        }
        let carrier = match analytic {
            AnalyticSurface::Plane {
                origin,
                u_dir,
                v_dir,
                ..
            } => {
                let normal = u_dir.cross(*v_dir).normalized().ok()?;
                let mut slack = 0.0_f64;
                for control in surface.control_points.iter().flatten() {
                    let p = control.point().ok()?;
                    let height = p.sub(*origin).dot(normal).abs();
                    slack = slack.max(height + rounding(p.length().max(origin.length())));
                }
                Carrier::Plane {
                    origin: *origin,
                    normal,
                    slack,
                }
            }
            AnalyticSurface::Sphere { .. } => {
                Carrier::Sphere(sphere_certificate::Certificate::recognize(
                    surface,
                    SphereAtlas::of_surface(surface)?,
                )?)
            }
            AnalyticSurface::RuledRevolution {
                frame,
                rho0,
                rho1,
                height,
            } if *rho0 >= 0.0 && *rho1 >= 0.0 && *height > 0.0 => {
                let begin = frame.origin.add(frame.x_axis.scale(*rho0));
                let end = frame
                    .origin
                    .add(frame.axis.scale(*height))
                    .add(frame.x_axis.scale(*rho1));
                let reference =
                    make_revolution(frame.origin, frame.axis, &make_line(begin, end).ok()?, TAU)
                        .ok()?;
                Carrier::Ruled {
                    bound: FaceBound::Ruled {
                        origin: frame.origin,
                        axis: frame.axis,
                        rho0: *rho0,
                        rho1: *rho1,
                        height: *height,
                    },
                    slack: reference_slack(surface, &reference, frame.origin)?,
                }
            }
            AnalyticSurface::Torus {
                major_radius,
                minor_radius,
                ..
            } if *major_radius > *minor_radius && *minor_radius > 0.0 => {
                Carrier::Torus(torus_band::Band::recognize(face)?)
            }
            _ => return None,
        };
        let [u0, u1] = surface.domain_u().ok()?;
        let [v0, v1] = surface.domain_v().ok()?;
        let domain = [u0, u1, v0, v1];
        let rectangle = trim_rectangle(face, domain);
        Some(Self {
            surface,
            analytic,
            carrier,
            rectangle,
            complete: rectangle == Some(domain),
            evaluation_pad: rounding(scale),
        })
    }

    fn triangle(&self, corners: [Vec3; 3], chord: f64) -> Option<TriangleReading> {
        if corners.iter().any(|point| !point.length().is_finite()) {
            return None;
        }
        if self.complete {
            let bound = self.carrier.complete_bound(corners, chord);
            if bound <= chord {
                return Some(TriangleReading::Proved(bound));
            }
        }
        let [a, b, c] = corners;
        let centre = centroid(corners);
        let points = [
            a,
            b,
            c,
            midpoint(a, b),
            midpoint(b, c),
            midpoint(c, a),
            centre,
        ];
        for point in points {
            let lower = self.carrier.distance_lower(point) - rounding(point.length());
            if lower.is_finite() && lower > chord {
                return Some(TriangleReading::Miss(point, lower));
            }
        }

        let rectangle = self.rectangle?;
        // The affine reference footprint is convex. Equal weights on a
        // clamped bilinear net let us bound its difference from that affine
        // reference by the discrepancy at p11, using the other three corners
        // as the exact reference. A convex combination of three chosen
        // reference witnesses stays in the certified trim rectangle.
        if matches!(self.carrier, Carrier::Plane { .. }) {
            if let Some(bound) = self.plane_bound(corners, rectangle) {
                if bound <= chord {
                    return Some(TriangleReading::Proved(bound));
                }
            }
        }
        self.prove_pieces(corners, rectangle, chord, 8)
            .map(TriangleReading::Proved)
    }

    fn plane_bound(&self, corners: [Vec3; 3], rectangle: [f64; 4]) -> Option<f64> {
        let AnalyticSurface::Plane {
            origin,
            u_dir,
            v_dir,
            u_domain,
            v_domain,
        } = self.analytic
        else {
            return None;
        };
        let [first, second] = self.surface.control_points.as_slice() else {
            return None;
        };
        let [p00, p01] = first.as_slice() else {
            return None;
        };
        let [p10, p11] = second.as_slice() else {
            return None;
        };
        if p00.w != p01.w || p00.w != p10.w || p00.w != p11.w {
            return None;
        }
        let affine = |u, v| {
            origin
                .add(u_dir.scale(u - u_domain[0]))
                .add(v_dir.scale(v - v_domain[0]))
        };
        let mut slack: f64 = 0.0;
        for (control, u, v) in [
            (p00, u_domain[0], v_domain[0]),
            (p01, u_domain[0], v_domain[1]),
            (p10, u_domain[1], v_domain[0]),
            (p11, u_domain[1], v_domain[1]),
        ] {
            let p = control.point().ok()?;
            slack = slack.max(p.sub(affine(u, v)).length() + rounding(p.length()));
        }
        let mut largest = 0.0_f64;
        for point in corners {
            let [u, v] = self.witness_uv(point, rectangle)?;
            largest = largest.max(point.sub(affine(u, v)).length() + rounding(point.length()));
        }
        Some(largest + slack)
    }

    fn witness_uv(&self, point: Vec3, [u0, u1, v0, v1]: [f64; 4]) -> Option<[f64; 2]> {
        let candidate = self.analytic.project(self.surface, point)?;
        (candidate.u.is_finite() && candidate.v.is_finite())
            .then(|| [candidate.u.clamp(u0, u1), candidate.v.clamp(v0, v1)])
    }

    fn prove_pieces(
        &self,
        corners: [Vec3; 3],
        rectangle: [f64; 4],
        chord: f64,
        depth: u8,
    ) -> Option<f64> {
        let centre = centroid(corners);
        let [u, v] = self.witness_uv(centre, rectangle)?;
        let witness = self.surface.evaluate(u, v).ok()?;
        // Every point of this flat piece is a convex combination of its
        // corners, so its distance to this one actual trim point is at most
        // the largest corner distance. Projection only proposes the witness.
        let magnitude = corners
            .iter()
            .map(|p| p.length())
            .fold(witness.length(), f64::max);
        let pad = self.evaluation_pad + rounding(magnitude);
        let bound = corners
            .iter()
            .map(|p| p.sub(witness).length())
            .fold(0.0_f64, f64::max)
            + pad;
        if bound <= chord {
            return Some(bound);
        }
        if depth == 0 || centre.sub(witness).length() + pad > chord {
            return None;
        }
        let [a, b, c] = corners;
        let (i, _) = [b.sub(a).length(), c.sub(b).length(), a.sub(c).length()]
            .into_iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(&b.1))?;
        let [a, b, c] = [corners[i], corners[(i + 1) % 3], corners[(i + 2) % 3]];
        let mid = midpoint(a, b);
        let first = self.prove_pieces([a, mid, c], rectangle, chord, depth - 1)?;
        let second = self.prove_pieces([mid, b, c], rectangle, chord, depth - 1)?;
        let bound = first.max(second) + rounding(magnitude);
        (bound <= chord).then_some(bound)
    }
}

impl Carrier {
    fn complete_bound(&self, corners: [Vec3; 3], chord: f64) -> f64 {
        match self {
            Self::Sphere(certificate) => certificate.triangle(corners),
            Self::Torus(band) => band.chord_bound(corners, chord),
            Self::Ruled { bound, slack } => {
                let FaceBound::Ruled {
                    origin,
                    axis,
                    rho0,
                    rho1,
                    height,
                } = *bound
                else {
                    return f64::INFINITY;
                };
                let overhang = corners
                    .iter()
                    .map(|p| {
                        let z = p.sub(origin).dot(axis);
                        (z - z.clamp(0.0, height)).abs()
                    })
                    .fold(0.0_f64, f64::max);
                // The scan bounds the radial gap to the extended ruling.
                // Clamp its axial foot to the finite meridian segment.
                let slope = (rho1 - rho0) / height;
                triangle_bound_apex(bound, corners).map_or(f64::INFINITY, |gap| {
                    gap + overhang * 1.0_f64.hypot(slope) + slack
                })
            }
            Self::Plane { .. } => f64::INFINITY,
        }
    }

    fn distance_lower(&self, point: Vec3) -> f64 {
        match self {
            Self::Plane {
                origin,
                normal,
                slack,
            } => point.sub(*origin).dot(*normal).abs() - slack,
            Self::Sphere(certificate) => certificate.distance_lower(point),
            Self::Torus(band) => band.distance_lower(point),
            Self::Ruled { bound, slack } => {
                let FaceBound::Ruled {
                    origin,
                    axis,
                    rho0,
                    rho1,
                    height,
                } = *bound
                else {
                    return 0.0;
                };
                let d = point.sub(origin);
                let z = d.dot(axis);
                let rho = d.sub(axis.scale(z)).length();
                let dr = rho1 - rho0;
                // The nearest point on the complete frustum is the nearest
                // point on this 2D meridian segment, at the query's azimuth.
                let t = (((rho - rho0) * dr + z * height) / (dr * dr + height * height))
                    .clamp(0.0, 1.0);
                (rho - (rho0 + t * dr)).hypot(z - t * height) - slack
            }
        }
    }
}

fn rounding(scale: f64) -> f64 {
    256.0 * f64::EPSILON * scale.max(1.0)
}

fn midpoint(a: Vec3, b: Vec3) -> Vec3 {
    a.scale(0.5).add(b.scale(0.5))
}

fn centroid([a, b, c]: [Vec3; 3]) -> Vec3 {
    a.scale(1.0 / 3.0)
        .add(b.scale(1.0 / 3.0))
        .add(c.scale(1.0 / 3.0))
}

/// Compare the same nonnegative basis in a local homogeneous frame.
fn reference_slack(surface: &NurbsSurface, reference: &NurbsSurface, origin: Vec3) -> Option<f64> {
    if surface.degree_u != reference.degree_u
        || surface.degree_v != reference.degree_v
        || surface.knots_u != reference.knots_u
        || surface.knots_v != reference.knots_v
        || surface.control_points.len() != reference.control_points.len()
    {
        return None;
    }
    let (mut net_delta, mut weight_delta, mut hull) = (0.0_f64, 0.0_f64, 0.0_f64);
    let mut minimum = f64::INFINITY;
    for (row, reference_row) in surface.control_points.iter().zip(&reference.control_points) {
        if row.len() != reference_row.len() {
            return None;
        }
        for (p, q) in row.iter().zip(reference_row) {
            let weight = p.w - q.w;
            let delta = Vec3::new(p.x - q.x, p.y - q.y, p.z - q.z).sub(origin.scale(weight));
            let length = delta.length();
            if !length.is_finite() || !(p.w > 0.0 && p.w.is_finite()) {
                return None;
            }
            minimum = minimum.min(p.w);
            net_delta = net_delta.max(length);
            weight_delta = weight_delta.max(weight.abs());
            hull = hull.max(q.point().ok()?.sub(origin).length());
        }
    }
    let slack = (net_delta + weight_delta * hull) / minimum + rounding(origin.length() + hull);
    slack.is_finite().then_some(slack)
}

/// A single exact, positively wound iso-rectangle. A clamped positive-weight
/// pcurve whose controls lie on a side and include its ends stays on that
/// side. Other trims may still supply lower bounds via their complete carrier.
fn trim_rectangle(face: &FaceRecord, domain: [f64; 4]) -> Option<[f64; 4]> {
    let [rim] = face.loops.as_slice() else {
        return None;
    };
    let edges: &[_; 4] = rim.coedges.as_slice().try_into().ok()?;
    let mut segments = [[[0.0; 2]; 2]; 4];
    let mut horizontal = [false; 4];
    for (i, edge) in edges.into_iter().enumerate() {
        let curve = &edge.pcurve;
        let [start, end] = curve.domain().ok()?;
        if curve
            .knots
            .iter()
            .take(curve.degree + 1)
            .any(|&knot| knot != start)
            || curve
                .knots
                .iter()
                .rev()
                .take(curve.degree + 1)
                .any(|&knot| knot != end)
        {
            return None;
        }
        let endpoint = |control: &crate::Vec4| {
            let p = control.point().ok()?;
            // A rounded division can turn two different rational endpoints
            // into the same UV. Verify the Cartesian value in homogeneous form.
            (p.x.mul_add(control.w, -control.x) == 0.0 && p.y.mul_add(control.w, -control.y) == 0.0)
                .then_some(p)
        };
        let a = endpoint(curve.control_points.first()?)?;
        let b = endpoint(curve.control_points.last()?)?;
        let (constant, varying) = if a.y == b.y && a.x != b.x {
            horizontal[i] = true;
            (1, 0)
        } else if a.x == b.x && a.y != b.y {
            (0, 1)
        } else {
            return None;
        };
        let a = [a.x, a.y];
        let b = [b.x, b.y];
        let (lo, hi) = (a[varying].min(b[varying]), a[varying].max(b[varying]));
        for control in &curve.control_points {
            if !(control.w > 0.0 && control.w.is_finite()) {
                return None;
            }
            let p = [control.x, control.y];
            if !p[varying].is_finite()
                || a[constant].mul_add(control.w, -p[constant]) != 0.0
                || lo.mul_add(control.w, -p[varying]) > 0.0
                || hi.mul_add(control.w, -p[varying]) < 0.0
            {
                return None;
            }
        }
        segments[i] = [a, b];
    }
    for i in 0..4 {
        let next = (i + 1) % 4;
        if segments[i][1] != segments[next][0] || horizontal[i] == horizontal[next] {
            return None;
        }
    }
    let [a, b] = segments[0];
    let c = segments[1][1];
    let winding = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]);
    let rect = [
        a[0].min(c[0]),
        a[0].max(c[0]),
        a[1].min(c[1]),
        a[1].max(c[1]),
    ];
    (winding > 0.0
        && rect[0] >= domain[0]
        && rect[1] <= domain[1]
        && rect[2] >= domain[2]
        && rect[3] <= domain[3])
        .then_some(rect)
}

