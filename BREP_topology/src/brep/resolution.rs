//! The kernel's resolution length for an operation, measured on its bounded source geometry
//! (the kernel tolerance rule, section "The scale").
//!
//! `r = max(1e-7 * D, 64 * eps * M)`, where `D` is the diagonal of the box over every input
//! together and `M` the largest coordinate magnitude in it. The box is read from BOUNDED
//! geometry only: vertices, each edge curve over its own `t0..t1`, and each face's surface over
//! the uv box of its loops' pcurves. Never from control nets, carriers or a working frame: a
//! carrier's (or an extended carrier's) extent can exceed the body by orders of magnitude, and a
//! band derived from it welds across the part. An imported body may raise `r` to the file's
//! stated precision with [`Resolution::with_stated_precision`].
//!
//! Nothing calls this on the default path; it is read behind each caller's own switch. Callers
//! entering a scaled working frame convert once with [`Resolution::in_working`]; `WorkingScale`
//! does not carry `r`, so that no later caller scales it a second time.
use crate::{BrepSolid, Vec3};

/// The relative coefficient of the model tolerance (geometry `DEFAULT_MODEL`).
const RELATIVE: f64 = 1e-7;
/// Ulps of the coordinate magnitude: the arithmetic floor for scaled or far-translated models.
const ULPS: f64 = 64.0;
/// Stations per edge over `t0..t1`.
const EDGE_STATIONS: usize = 17;
/// Grid per face over its loops' uv box.
const FACE_GRID: usize = 5;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Resolution {
    /// The resolution length, in the inputs' own units.
    pub r: f64,
    /// The bounded diagonal over every input.
    pub diagonal: f64,
    /// The largest coordinate magnitude sampled.
    pub magnitude: f64,
}

impl Resolution {
    /// The resolution of an operation over `bodies` together; `None` when no finite sample exists.
    pub fn of(bodies: &[&BrepSolid]) -> Option<Self> {
        let mut bounds = Bounds::default();
        for body in bodies {
            sample_body(body, &mut bounds);
        }
        bounds.resolution()
    }

    /// The resolution over bounded samples an operation reads before any body exists (a profile
    /// curve over its own `t0..t1`, say). The caller must pass points on the bounded geometry,
    /// never control nets or carriers. Non-finite points are skipped; `None` when none is finite.
    pub fn of_points(points: impl IntoIterator<Item = Vec3>) -> Option<Self> {
        let mut bounds = Bounds::default();
        for point in points {
            bounds.include(point);
        }
        bounds.resolution()
    }

    /// `r` raised to an imported file's stated precision, in the same units (the loosest
    /// `UNCERTAINTY_MEASURE_WITH_UNIT`). A non-finite or non-positive precision changes nothing.
    pub fn with_stated_precision(self, precision: f64) -> Self {
        if precision.is_finite() && precision > 0.0 {
            Self { r: self.r.max(precision), ..self }
        } else {
            self
        }
    }

    /// `r` in a working frame scaled by `factor` from the inputs' units. Apply once, where the
    /// operation enters that frame.
    pub fn in_working(self, factor: f64) -> f64 {
        self.r * factor.abs()
    }
}

#[derive(Default)]
struct Bounds {
    low: Option<Vec3>,
    high: Option<Vec3>,
    magnitude: f64,
}

impl Bounds {
    fn include(&mut self, point: Vec3) {
        if !(point.x.is_finite() && point.y.is_finite() && point.z.is_finite()) {
            return;
        }
        self.magnitude = self.magnitude.max(point.x.abs()).max(point.y.abs()).max(point.z.abs());
        self.low = Some(match self.low {
            Some(low) => Vec3::new(low.x.min(point.x), low.y.min(point.y), low.z.min(point.z)),
            None => point,
        });
        self.high = Some(match self.high {
            Some(high) => Vec3::new(high.x.max(point.x), high.y.max(point.y), high.z.max(point.z)),
            None => point,
        });
    }

    fn resolution(&self) -> Option<Resolution> {
        let diagonal = self.high?.sub(self.low?).length();
        let magnitude = self.magnitude;
        Some(Resolution { r: (RELATIVE * diagonal).max(ULPS * f64::EPSILON * magnitude), diagonal, magnitude })
    }
}

fn sample_body(body: &BrepSolid, bounds: &mut Bounds) {
    for vertex in &body.vertices {
        bounds.include(vertex.point);
    }
    for edge in &body.edges {
        if !(edge.t0.is_finite() && edge.t1.is_finite()) {
            continue;
        }
        for station in 0..EDGE_STATIONS {
            let t = edge.t0 + (edge.t1 - edge.t0) * station as f64 / (EDGE_STATIONS - 1) as f64;
            if let Ok(point) = edge.curve.evaluate(t) {
                bounds.include(point);
            }
        }
    }
    for face in body.shells.iter().flat_map(|shell| &shell.faces) {
        let (Ok([u0, u1]), Ok([v0, v1])) = (face.surface.domain_u(), face.surface.domain_v()) else {
            continue;
        };
        // The uv box of the loops' pcurves, read from their control points (which bound the
        // pcurve for positive weights) and clamped to the surface's domain.
        let mut box_uv: Option<[f64; 4]> = None;
        for control in face.loops.iter().flat_map(|l| &l.coedges).flat_map(|c| &c.pcurve.control_points) {
            if control.w == 0.0 {
                continue;
            }
            let (u, v) = (control.x / control.w, control.y / control.w);
            if !(u.is_finite() && v.is_finite()) {
                continue;
            }
            box_uv = Some(match box_uv {
                Some([a, b, c, d]) => [a.min(u), b.max(u), c.min(v), d.max(v)],
                None => [u, u, v, v],
            });
        }
        // A face with no pcurve (a seamless closed face) is bounded by its whole domain.
        let [ua, ub, va, vb] = box_uv.unwrap_or([u0, u1, v0, v1]);
        let (ua, ub) = (ua.clamp(u0, u1), ub.clamp(u0, u1));
        let (va, vb) = (va.clamp(v0, v1), vb.clamp(v0, v1));
        for i in 0..FACE_GRID {
            for j in 0..FACE_GRID {
                let u = ua + (ub - ua) * i as f64 / (FACE_GRID - 1) as f64;
                let v = va + (vb - va) * j as f64 / (FACE_GRID - 1) as f64;
                if let Ok(point) = face.surface.evaluate(u, v) {
                    bounds.include(point);
                }
            }
        }
    }
}

