//! Analytic carrier recognition and closed-form geometry for the exact
//! rational-NURBS surfaces the kernel builds by revolution.
//!
//! Every analytic surface in this kernel *is* an exact rational NURBS patch
//! (built by `make_plane` / `make_revolution`), so recognition never changes
//! geometry — it only unlocks closed-form fast paths (projection now, exact
//! intersection curves next) that bypass grid seeding and Newton marching.
//! Recognition is by exact reconstruction: candidate parameters are extracted
//! from the control net, the surface is rebuilt with the same constructor,
//! and every knot/control/weight must match to a scale-relative tolerance.
//! A surface that fails reconstruction is simply not analytic — there are no
//! partial matches and no approximation.

pub use crate::{make_arc, make_revolution, NurbsCurve, NurbsSurface, SurfaceProjection, Vec3};

const RECOGNITION_TOLERANCE: f64 = 1e-9;

#[derive(Clone, Debug)]
pub struct RevolutionFrame {
    /// A point on the revolution axis.
    pub origin: Vec3,
    /// Unit axis direction; positive rotation follows the right-hand rule.
    pub axis: Vec3,
    /// Unit radial direction of the u = 0 meridian.
    pub x_axis: Vec3,
    /// axis × x_axis, so azimuth θ = atan2(d·y_axis, d·x_axis).
    pub y_axis: Vec3,
}

impl RevolutionFrame {
    /// Azimuth of `point` about the axis in [0, 2π), plus its radial
    /// distance and signed axial coordinate relative to `origin`.
    /// Returns `None` for the azimuth when the point lies on the axis.
    fn cylindrical(&self, point: Vec3) -> (Option<f64>, f64, f64) {
        let d = point.sub(self.origin);
        let axial = d.dot(self.axis);
        let radial_vector = d.sub(self.axis.scale(axial));
        let radius = radial_vector.length();
        if radius <= 1e-14 * (1.0 + axial.abs()) {
            return (None, radius, axial);
        }
        let mut theta = radial_vector
            .dot(self.y_axis)
            .atan2(radial_vector.dot(self.x_axis));
        if theta < 0.0 {
            theta += std::f64::consts::TAU;
        }
        (Some(theta), radius, axial)
    }
}

#[derive(Clone, Debug)]
pub enum AnalyticSurface {
    /// Affine patch: S(u,v) = origin + u·u_dir + v·v_dir over the knot domain.
    Plane {
        origin: Vec3,
        u_dir: Vec3,
        v_dir: Vec3,
        u_domain: [f64; 2],
        v_domain: [f64; 2],
    },
    /// Full revolution of a straight generatrix: cylinders (rho0 == rho1)
    /// and cones/frusta, with v linear along the generatrix over [0, 1].
    RuledRevolution {
        frame: RevolutionFrame,
        rho0: f64,
        rho1: f64,
        height: f64,
    },
    /// Full revolution of a -π/2..π/2 polar meridian arc (two 90° spans).
    Sphere { frame: RevolutionFrame, radius: f64 },
    /// Full revolution of a full tube circle (four 90° spans in v).
    Torus {
        frame: RevolutionFrame,
        major_radius: f64,
        minor_radius: f64,
    },
    /// GENERAL revolution (full or partial sweep) of an arbitrary
    /// generatrix — every other `make_revolution` product the classic
    /// quadric variants above do not cover.  The closest surface point to
    /// a query lies in the query's meridian half-plane, so projection
    /// reduces exactly to a 1D projection onto the generatrix (rotated
    /// rigidly about the axis); out-of-sweep queries compare the two
    /// boundary meridians instead (Golovanov §4.13: prefer analytic
    /// constructions — this was the unrecognized carrier that sent
    /// tangent glue pairs into the marcher).
    Revolution {
        frame: RevolutionFrame,
        spans: usize,
        sweep: f64,
        generatrix: NurbsCurve,
    },
}

impl AnalyticSurface {
    /// A short, human-readable classification of this analytic carrier for the
    /// Properties Info panel: `"Plane"`, `"Cylinder"`, `"Cone"`, `"Sphere"`,
    /// `"Torus"`, or `"Surface of revolution"`. A `RuledRevolution` is a
    /// cylinder when its two generatrix radii match (relative tolerance, same
    /// style as recognition) and a cone otherwise — a zero end-radius apex is
    /// still a cone, no special case needed. A partial-sweep revolve of a
    /// straight profile recognizes as the general `Revolution` (not
    /// `RuledRevolution`), so it reads "Surface of revolution" rather than
    /// "Cylinder"/"Cone".
    pub fn kind_label(&self) -> &'static str {
        match self {
            AnalyticSurface::Plane { .. } => "Plane",
            AnalyticSurface::RuledRevolution { rho0, rho1, .. } => {
                let scale = rho0.abs().max(rho1.abs()).max(1.0);
                if (rho0 - rho1).abs() <= RECOGNITION_TOLERANCE * scale {
                    "Cylinder"
                } else {
                    "Cone"
                }
            }
            AnalyticSurface::Sphere { .. } => "Sphere",
            AnalyticSurface::Torus { .. } => "Torus",
            AnalyticSurface::Revolution { .. } => "Surface of revolution",
        }
    }
}

/// Parameter of the standard tangent-intersection rational quadratic arc
/// construction (`make_arc` / `make_revolution`): a sweep split uniformly
/// into `spans` segments, each with middle weight cos(segment/2).  Maps an
/// angle in [0, sweep] to the curve parameter in [0, 1] exactly.
pub fn circle_angle_to_parameter(spans: usize, sweep: f64, angle: f64) -> f64 {
    let segment = sweep / spans as f64;
    let clamped = angle.clamp(0.0, sweep);
    let mut span = (clamped / segment).floor() as usize;
    if span >= spans {
        span = spans - 1;
    }
    let local = clamped - span as f64 * segment;
    // Derived from tan(θ/2) = t·sin(α/2) / (1 − t + t·cos(α/2)) for the
    // symmetric rational quadratic arc of sweep α: exact, monotone, and
    // singularity-free for α ≤ π/2.
    let half = (0.5 * local).tan();
    let s = (0.5 * segment).sin();
    let c = (0.5 * segment).cos();
    let t = half / (s + half * (1.0 - c));
    (span as f64 + t.clamp(0.0, 1.0)) / spans as f64
}

#[path = "analytic_surface/recognition.rs"]
mod recognition;
#[path = "analytic_surface/intersect.rs"]
mod intersect;
#[path = "analytic_surface/sphere_cylinder_tangent.rs"]
mod sphere_cylinder_tangent;
#[path = "analytic_surface/revolution.rs"]
mod revolution;

pub use intersect::{intersect_analytic_pair, plane_ruled_section_arc};
pub use intersect::{intersect_analytic_pair_with, ruled_gate, ruled_gate_census, RuledGate};
pub use recognition::recognize;
#[path = "analytic_surface/extrusion.rs"]
mod extrusion;
pub use extrusion::{extrusion_structure, plane_extrusion_section, parallel_extrusion_sections, certified_parallel_extrusion_sections, ExtrusionStructure};
pub(crate) use extrusion::ReducedProfile;
pub use revolution::{revolution_structure, RevolutionStructure};
pub use revolution::circumcenter;
pub use recognition::generatrix_is_meridional_half_ray;

/// `BREP_REVOLUTION_HELD_GENERATRIX` (default on; `=0` reads the generatrix
/// afresh every call): a general revolution's closed form projects onto the
/// generatrix held on its surface ([`NurbsSurface::held_revolution_generatrix`])
/// with its seed samples, for the same answer, bit for bit, as projecting onto
/// the bare curve, which hashes the curve's content into the seed cache on
/// every call. The meridional test the closed form needs is held with it.
fn held_generatrix_enabled() -> bool {
    crate::switch!("BREP_REVOLUTION_HELD_GENERATRIX", true)
}

/// `BREP_REVOLUTION_FOOT_POLISH` (default OFF): every projection onto a
/// general revolution takes its foot on to the stationary point
/// ([`polished_generatrix_foot`]). Off because readers across the kernel are
/// settled on the projector's early stop: with it on everywhere, six tests of
/// a full `--lib` run moved (an offset left two shells where one was pinned, a
/// STEP fixture scanned six self-crossing loops for four, three import digests
/// and a cone union's volume moved). A boolean reads exact feet for its own
/// pipeline through [`ExactRevolutionFoot`].
fn revolution_foot_polish() -> bool {
    EXACT_REVOLUTION_FOOT.with(|depth| depth.get() > 0) || crate::switch!("BREP_REVOLUTION_FOOT_POLISH", false)
}

thread_local! {
    static EXACT_REVOLUTION_FOOT: std::cell::Cell<u32> = const { std::cell::Cell::new(0) };
}

/// While one is open on this thread, every projection onto a general
/// revolution takes its foot on to the stationary point, as under
/// `BREP_REVOLUTION_FOOT_POLISH`. A boolean's imprint opens one while it
/// imprints a section circle and while it settles the junctions
/// (`BREP_BOOLEAN_EXACT_REVOLUTION_FOOT`): the section's pcurve, the piece
/// ends and the junctions all take feet on the face, and fixing the pcurve
/// alone left the round of radius 1 about a rim of radius 8, cut by the
/// coaxial cylinder of radius 8.6, with its section circle settled 2.2e-8 off
/// the cylinder (volume 2.5e-8 off).
pub struct ExactRevolutionFoot(());

impl ExactRevolutionFoot {
    pub fn open(enabled: bool) -> Option<Self> {
        enabled.then(|| {
            EXACT_REVOLUTION_FOOT.with(|depth| depth.set(depth.get() + 1));
            Self(())
        })
    }
}

impl Drop for ExactRevolutionFoot {
    fn drop(&mut self) {
        EXACT_REVOLUTION_FOOT.with(|depth| depth.set(depth.get().saturating_sub(1)));
    }
}

/// The foot `v` of `query` on a revolution's generatrix, taken on to the
/// stationary point. The curve projector stops as soon as an iterate is
/// within the model tolerance of the query (1e-7), which is where it should
/// stop for a point OFF the curve but leaves a point ON it up to that far
/// along: a point of the torus round of radius 1 about a rim of radius 8,
/// exactly on the face at v = 2 − √2, read v 3.4e-8 short and 5.5e-8 away, and
/// a boolean wrote the pcurve of the ridge circle through it at that v, so
/// the face was trimmed 4.4e-8 inside its own exact edge (area 6.2e-8 low).
/// A few Newton steps from the projector's answer, each kept only while it
/// stays in the domain and comes no farther from the query.
fn polished_generatrix_foot(generatrix: &NurbsCurve, query: Vec3, v: f64, distance: f64) -> f64 {
    let Ok([start, end]) = generatrix.domain() else { return v };
    let (mut v, mut distance) = (v, distance);
    for _ in 0..4 {
        let Ok(derivatives) = generatrix.derivatives(v, 2) else { break };
        let offset = derivatives[0].sub(query);
        let numerator = offset.dot(derivatives[1]);
        let denominator = derivatives[1].dot(derivatives[1]) + offset.dot(derivatives[2]);
        if !(denominator > 0.0) {
            break;
        }
        let next = v - numerator / denominator;
        if !(next >= start && next <= end) || next == v {
            break;
        }
        let Ok(point) = generatrix.evaluate(next) else { break };
        let next_distance = point.sub(query).length();
        if !(next_distance <= distance) {
            break;
        }
        (v, distance) = (next, next_distance);
    }
    v
}

impl AnalyticSurface {
    /// Closed-form point projection in the surface's own parameterization.
    /// Returns the exact nearest parameter; the caller evaluates the NURBS at
    /// that parameter so results stay bit-consistent with the carrier.
    pub fn project(&self, surface: &NurbsSurface, point: Vec3) -> Option<SurfaceProjection> {
        let (u, v) = match self {
            AnalyticSurface::Plane {
                origin,
                u_dir,
                v_dir,
                u_domain,
                v_domain,
            } => {
                // Least-squares foot on the (possibly non-orthogonal) affine
                // patch, clamped to the trimmed domain.
                let d = point.sub(*origin);
                let a = u_dir.dot(*u_dir);
                let b = u_dir.dot(*v_dir);
                let c = v_dir.dot(*v_dir);
                let determinant = a * c - b * b;
                if determinant.abs() <= 1e-16 * (a * c).max(1.0) {
                    return None;
                }
                let fu = u_dir.dot(d);
                let fv = v_dir.dot(d);
                let u =
                    ((fu * c - fv * b) / determinant + u_domain[0]).clamp(u_domain[0], u_domain[1]);
                let v =
                    ((fv * a - fu * b) / determinant + v_domain[0]).clamp(v_domain[0], v_domain[1]);
                (u, v)
            }
            AnalyticSurface::RuledRevolution {
                frame,
                rho0,
                rho1,
                height,
            } => {
                let (theta, rho, z) = frame.cylindrical(point);
                let u = theta
                    .map(|angle| circle_angle_to_parameter(4, std::f64::consts::TAU, angle))
                    .unwrap_or(0.0);
                // 2D meridian problem: project (rho, z) onto the generatrix
                // segment (rho0, 0) -> (rho1, height).
                let delta_rho = rho1 - rho0;
                let length_squared = delta_rho * delta_rho + height * height;
                let t = (((rho - rho0) * delta_rho + z * height) / length_squared).clamp(0.0, 1.0);
                (u, t)
            }
            AnalyticSurface::Sphere { frame, radius: _ } => {
                let (theta, rho, z) = frame.cylindrical(point);
                let u = theta
                    .map(|angle| circle_angle_to_parameter(4, std::f64::consts::TAU, angle))
                    .unwrap_or(0.0);
                // Polar angle from the south pole: β ∈ [0, π] over two spans.
                let beta = rho.atan2(-z);
                let v = circle_angle_to_parameter(2, std::f64::consts::PI, beta);
                (u, v)
            }
            AnalyticSurface::Torus {
                frame,
                major_radius,
                minor_radius: _,
            } => {
                let (theta, rho, z) = frame.cylindrical(point);
                let u = theta
                    .map(|angle| circle_angle_to_parameter(4, std::f64::consts::TAU, angle))
                    .unwrap_or(0.0);
                let mut psi = z.atan2(rho - major_radius);
                if psi < 0.0 {
                    psi += std::f64::consts::TAU;
                }
                let v = circle_angle_to_parameter(4, std::f64::consts::TAU, psi);
                (u, v)
            }
            AnalyticSurface::Revolution {
                frame,
                spans,
                sweep,
                generatrix,
            } => {
                // The surface's own revolution projects through its held generatrix:
                // the same seed samples, read without hashing the curve on every call.
                let held = if held_generatrix_enabled() { surface.held_revolution_generatrix(self) } else { None };
                let held = match held {
                    Some(held) => Some(held?),
                    None if !generatrix_is_meridional_half_ray(generatrix, frame) => return None,
                    None => None,
                };
                let (theta, rho, z) = frame.cylindrical(point);
                let full = *sweep >= std::f64::consts::TAU - 1e-9;
                // Rotating the query rigidly about the axis to a meridian
                // preserves its distance to that meridian's generatrix copy,
                // so each candidate reduces to a 1D curve projection.
                let point_at_angle = |angle: f64| {
                    let radial = frame
                        .x_axis
                        .scale(angle.cos())
                        .add(frame.y_axis.scale(angle.sin()));
                    frame.origin.add(radial.scale(rho)).add(frame.axis.scale(z))
                };
                let mut candidates: Vec<(f64, Vec3)> = Vec::with_capacity(2);
                match theta {
                    None => candidates.push((0.0, point)),
                    Some(angle) if full || angle <= *sweep => {
                        // Rotate the query to the generatrix meridian (angle 0).
                        candidates.push((
                            circle_angle_to_parameter(*spans, *sweep, angle),
                            point_at_angle(0.0),
                        ));
                    }
                    Some(angle) => {
                        // Outside the sweep: the minimizer sits on one of the
                        // two boundary meridians; compare both.  The start
                        // meridian IS the generatrix, so the original point
                        // projects onto it directly; the end meridian maps to
                        // the generatrix by a rigid rotation of the query.
                        candidates.push((0.0, point));
                        candidates.push((1.0, point_at_angle(angle - *sweep)));
                    }
                }
                let mut best: Option<(f64, f64, f64, Vec3)> = None;
                for (u, query) in candidates {
                    let projection = match held {
                        Some(held) => held.project(query),
                        None => crate::project_point_to_curve(generatrix, query),
                    };
                    let Ok(projection) = projection else {
                        return None;
                    };
                    if best
                        .map(|(_, _, distance, _)| projection.distance < distance)
                        .unwrap_or(true)
                    {
                        best = Some((u, projection.u, projection.distance, query));
                    }
                }
                let (u, v, distance, query) = best?;
                let v = if revolution_foot_polish() { polished_generatrix_foot(generatrix, query, v, distance) } else { v };
                (u, v)
            }
        };
        let projected = surface.evaluate(u, v).ok()?;
        Some(SurfaceProjection {
            u,
            v,
            point: projected,
            distance: projected.sub(point).length(),
        })
    }

    /// True when the closed-form projection is the exact global minimizer
    /// (everywhere except on-axis queries, where any meridian ties).
    pub fn frame(&self) -> Option<&RevolutionFrame> {
        match self {
            AnalyticSurface::Plane { .. } => None,
            AnalyticSurface::RuledRevolution { frame, .. }
            | AnalyticSurface::Sphere { frame, .. }
            | AnalyticSurface::Torus { frame, .. }
            | AnalyticSurface::Revolution { frame, .. } => Some(frame),
        }
    }
}

pub use recognition::curve_scale;

/// Circumcenter in a plane, with a scale-relative degeneracy guard.
pub fn circumcenter_2d(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> Option<[f64; 2]> {
    let scale = (b[0] - a[0]).abs().max((b[1] - a[1]).abs())
        .max((c[0] - a[0]).abs()).max((c[1] - a[1]).abs());
    let d = 2.0 * (a[0] * (b[1] - c[1]) + b[0] * (c[1] - a[1]) + c[0] * (a[1] - b[1]));
    if !d.is_finite() || d.abs() <= 1e-12 * scale * scale { return None; }
    let aa = a[0] * a[0] + a[1] * a[1];
    let bb = b[0] * b[0] + b[1] * b[1];
    let cc = c[0] * c[0] + c[1] * c[1];
    Some([
        (aa * (b[1] - c[1]) + bb * (c[1] - a[1]) + cc * (a[1] - b[1])) / d,
        (aa * (c[0] - b[0]) + bb * (a[0] - c[0]) + cc * (b[0] - a[0])) / d,
    ])
}

#[derive(Clone, Copy, Debug)]
pub struct RecognizedCircle {
    pub centre: Vec3,
    pub axis: Vec3,
    pub radius: f64,
    /// Largest sampled radial or planar residual in model units.
    pub worst: f64,
}

/// Sampled circle recognition; this does not certify exact NURBS equivalence.
pub fn recognize_circle(curve: &NurbsCurve, t0: f64, t1: f64, tolerance: f64) -> Option<RecognizedCircle> {
    if !(tolerance >= 0.0) || !t0.is_finite() || !t1.is_finite() || t0 == t1 {
        return None;
    }
    let a = curve.evaluate(t0).ok()?;
    let b = curve.evaluate(t0 + (t1 - t0) / 3.0).ok()?;
    let c = curve.evaluate(t0 + 2.0 * (t1 - t0) / 3.0).ok()?;
    let centre = circumcenter(a, b, c)?;
    let normal = b.sub(a).cross(c.sub(a));
    let axis = normal.scale(1.0 / normal.length());
    let radius = a.sub(centre).length();
    if !(radius > 0.0) || !radius.is_finite() { return None; }
    let mut worst = 0.0_f64;
    for i in 0..=64 {
        let d = curve.evaluate(t0 + (t1 - t0) * i as f64 / 64.0).ok()?.sub(centre);
        let error = (d.length() - radius).abs().max(d.dot(axis).abs());
        if !error.is_finite() || error > tolerance { return None; }
        worst = worst.max(error);
    }
    Some(RecognizedCircle { centre, axis, radius, worst })
}

