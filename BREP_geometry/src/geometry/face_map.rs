//! Face maps: the exact unrolled chart of a developable face.
//!
//! A [`FaceMap`] is the flat 2D chart a sketch on a curved face is drawn
//! in. It is an ISOMETRY: a length or an angle measured in the chart is the
//! same length or angle on the face. Three carriers have one:
//!
//! * `Cylinder`: chart x = R·Δθ around the axis, y = distance along it.
//! * `Cone`: the developed sector. Slant distance `s` from the apex and
//!   `φ = θ·sin α` are polar coordinates in the chart about the apex image.
//! * `Extrusion`: chart x = arc length along the profile's section across
//!   the direction, y = distance along the direction.
//!
//! Every other carrier (sphere, torus, a general revolution, freeform) has
//! no isometric chart, and [`FaceMap::new`] refuses it with a message that
//! says so. No length is ever silently wrong.
//!
//! The chart is fixed by a [`FaceMapAnchor`] stored with the sketch: a
//! point near the face (the chart origin is its foot on the face) and an
//! `up` direction that fixes the sign of chart y. The chart's orientation
//! follows the planar sketch convention: chart x × chart y = the face's
//! outward normal, so the viewer is on the outward side.
//!
//! Pure geometry: no feature, topology or app dependency, so the later
//! drawings-on-faces work can use the same map.

use crate::analytic_surface::extrusion_structure;
use crate::{
    interpolate_curve, make_arc, make_line, revolution_structure,
    AnalyticSurface, NurbsCurve, NurbsSurface, Vec3,
};

/// The developable carrier kinds a [`FaceMap`] unrolls.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum FaceMapKind {
    Cylinder,
    Cone,
    Extrusion,
}

impl FaceMapKind {
    pub fn as_str(self) -> &'static str {
        match self {
            FaceMapKind::Cylinder => "cylinder",
            FaceMapKind::Cone => "cone",
            FaceMapKind::Extrusion => "extrusion",
        }
    }
}

/// What fixes a chart on its face, stored with the sketch so the chart
/// does not move when the face's boundary or its recognised frame changes.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct FaceMapAnchor {
    /// A point at or near the face; the chart origin is its foot on it.
    pub origin: Vec3,
    /// Chart +y is the axis / ruling direction with a positive dot on this.
    pub up: Vec3,
}

impl FaceMapAnchor {
    /// The creation-time `up` for a ruling `axis`: the sign with a positive
    /// dot on world +Y, then +Z, then +X (the first that is not
    /// perpendicular), so a fresh chart never depends on how the carrier
    /// happened to be built.
    pub fn default_up(axis: Vec3) -> Vec3 {
        for world in [Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0)] {
            let dot = axis.dot(world);
            if dot.abs() > 1e-9 {
                return if dot > 0.0 { axis } else { axis.scale(-1.0) };
            }
        }
        axis
    }
}

/// The period of a closed chart: the chart repeats under this motion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ChartPeriod {
    /// The chart repeats every this length along chart x (cylinder, closed extrusion).
    Translate(f64),
    /// The chart repeats under a rotation by `angle` about `center` (cone:
    /// the developed sector about the apex image).
    Rotate { center: [f64; 2], angle: f64 },
}

/// The chart origin on the face, the chart axes there and the outward
/// normal: where the unrolled sheet touches the face.
#[derive(Clone, Copy, Debug)]
pub struct ChartFrame {
    pub origin: Vec3,
    pub x_axis: Vec3,
    pub y_axis: Vec3,
    pub normal: Vec3,
}

/// A 3D curve on the face, mapped from a chart curve, and its certified
/// deviation from the exact map (the curve lies on the face within it).
#[derive(Clone, Debug)]
pub struct CurveOnFace {
    pub curve: NurbsCurve,
    pub deviation: f64,
    /// True when the curve is the exact image (a ruling line or a circle
    /// arc), not a fit.
    pub exact: bool,
}

#[derive(Clone, Debug)]
enum Carrier {
    /// `P = base + axis·(sy·y) + R·(cos θ·e0 + sin θ·e1)`, `θ = chi·x/R`.
    Cylinder { base: Vec3, axis: Vec3, e0: Vec3, e1: Vec3, radius: f64, chi: f64, sy: f64, outward: f64 },
    /// `P = apex + s·(cos α·axis + sin α·(cos θ·e0 + sin θ·e1))` with
    /// `s·cos ψ = sy·y + s0`, `s·sin ψ = chi·x`, `θ = ψ / sin α`.
    Cone {
        apex: Vec3,
        axis: Vec3,
        e0: Vec3,
        e1: Vec3,
        sin_a: f64,
        cos_a: f64,
        s0: f64,
        chi: f64,
        sy: f64,
        outward: f64,
    },
    /// `P = c(t) + d·(h0 + sy·y − c(t)·d)` with `σ(t) = σ(t0) + chi·x`.
    Extrusion { profile: NurbsCurve, direction: Vec3, table: ArcTable, sigma0: f64, h0: f64, chi: f64, sy: f64, closed: bool },
}

/// The exact unrolled chart of one developable face. See the module docs.
#[derive(Clone, Debug)]
pub struct FaceMap {
    carrier: Carrier,
    /// The chart's length scale (radius, slant, profile length): tolerances
    /// that must not depend on units are taken relative to it.
    scale: f64,
}

/// Recognition tolerance, relative to the face's size.
const RELATIVE_FIT: f64 = 1e-8;

impl FaceMap {
    /// The face map of a face on `surface` (`same_sense` as the face record
    /// stores it), anchored by `anchor`. Refuses a plane (the caller keeps
    /// the planar path) and every non-developable carrier.
    pub fn new(surface: &NurbsSurface, same_sense: bool, anchor: &FaceMapAnchor) -> Result<Self, String> {
        if let Some(AnalyticSurface::Plane { .. }) = surface.analytic() {
            return Err("face map: the face is planar; sketch on it as a plane".into());
        }
        let foot = crate::project_point_to_surface(surface, anchor.origin)
            .map_err(|error| format!("face map: the anchor does not project onto the face: {error}"))?;
        let mut normal = surface.normal(foot.u, foot.v)?;
        if !same_sense {
            normal = normal.scale(-1.0);
        }
        if let Some((origin, axis)) = revolution_axis(surface) {
            return Self::revolution(surface, origin, axis, foot.point, normal, anchor.up);
        }
        if let Some(structure) = extrusion_structure(surface) {
            return Self::extrusion(&structure.profile, structure.direction, foot.point, normal, anchor.up);
        }
        Err(format!(
            "face map: a {} face cannot be unrolled without stretching; sketch on a plane, a cylinder, a cone or an extruded face",
            carrier_label(surface)
        ))
    }

    fn revolution(
        surface: &NurbsSurface,
        origin: Vec3,
        axis: Vec3,
        foot: Vec3,
        normal: Vec3,
        up: Vec3,
    ) -> Result<Self, String> {
        // The meridian as (axial, radial) samples over the whole patch: a
        // cylinder or a cone has them on one straight line.
        let [u0, u1] = surface.domain_u()?;
        let [v0, v1] = surface.domain_v()?;
        let mut samples = Vec::with_capacity(81);
        for i in 0..=8 {
            for j in 0..=8 {
                let point = surface.evaluate(u0 + (u1 - u0) * i as f64 / 8.0, v0 + (v1 - v0) * j as f64 / 8.0)?;
                let d = point.sub(origin);
                let h = d.dot(axis);
                samples.push((h, d.sub(axis.scale(h)).length()));
            }
        }
        let (h_min, h_max) = samples.iter().fold((f64::MAX, f64::MIN), |(a, b), s| (a.min(s.0), b.max(s.0)));
        let (r_min, r_max) = samples.iter().fold((f64::MAX, f64::MIN), |(a, b), s| (a.min(s.1), b.max(s.1)));
        let size = (h_max - h_min).max(r_max).max(1e-12);
        let tolerance = RELATIVE_FIT * size;
        if h_max - h_min <= tolerance {
            return Err("face map: the face is planar; sketch on it as a plane".into());
        }
        // Least squares r = a + b·h.
        let n = samples.len() as f64;
        let (sh, sr) = samples.iter().fold((0.0, 0.0), |(a, b), s| (a + s.0, b + s.1));
        let (mh, mr) = (sh / n, sr / n);
        let (shh, shr) = samples.iter().fold((0.0, 0.0), |(a, b), s| (a + (s.0 - mh) * (s.0 - mh), b + (s.0 - mh) * (s.1 - mr)));
        let b = shr / shh;
        let a = mr - b * mh;
        let worst = samples.iter().map(|s| (s.1 - (a + b * s.0)).abs()).fold(0.0, f64::max);
        if worst > tolerance {
            return Err(format!(
                "face map: a {} face cannot be unrolled without stretching; sketch on a plane, a cylinder, a cone or an extruded face",
                carrier_label(surface)
            ));
        }
        // e0: the anchor's radial direction.
        let d = foot.sub(origin);
        let h_foot = d.dot(axis);
        let radial = d.sub(axis.scale(h_foot));
        if radial.length() <= tolerance {
            return Err("face map: the anchor lies on the axis".into());
        }
        let e0 = radial.normalized()?;
        if (r_max - r_min) <= tolerance || b.abs() * (h_max - h_min) <= tolerance {
            let radius = a + b * mh;
            let e1 = axis.cross(e0);
            let outward = if normal.dot(e0) >= 0.0 { 1.0 } else { -1.0 };
            let sy = if up.dot(axis) >= 0.0 { 1.0 } else { -1.0 };
            return Ok(FaceMap {
                carrier: Carrier::Cylinder {
                    base: origin.add(axis.scale(h_foot)),
                    axis,
                    e0,
                    e1,
                    radius,
                    chi: sy * outward,
                    sy,
                    outward,
                },
                scale: radius.max(h_max - h_min),
            });
        }
        // Cone: the radius grows along `cone_axis`; the apex is where r = 0.
        let cone_axis = if b > 0.0 { axis } else { axis.scale(-1.0) };
        let apex = origin.add(axis.scale(-a / b));
        let slope = b.abs();
        let cos_a = 1.0 / (1.0 + slope * slope).sqrt();
        let sin_a = slope * cos_a;
        let e1 = cone_axis.cross(e0);
        let g = cone_axis.scale(cos_a).add(e0.scale(sin_a));
        let n_geo = e0.scale(cos_a).sub(cone_axis.scale(sin_a));
        let outward = if normal.dot(n_geo) >= 0.0 { 1.0 } else { -1.0 };
        let sy = if up.dot(cone_axis) >= 0.0 { 1.0 } else { -1.0 };
        let s0 = foot.sub(apex).dot(g);
        if s0 <= tolerance {
            return Err("face map: the anchor lies at the cone's apex".into());
        }
        Ok(FaceMap {
            carrier: Carrier::Cone { apex, axis: cone_axis, e0, e1, sin_a, cos_a, s0, chi: sy * outward, sy, outward },
            scale: s0.max(h_max - h_min),
        })
    }

    fn extrusion(profile: &NurbsCurve, direction: Vec3, foot: Vec3, normal: Vec3, up: Vec3) -> Result<Self, String> {
        let d = direction.normalized()?;
        let table = ArcTable::new(profile, d)?;
        let length = table.length();
        if !(length > 0.0) {
            return Err("face map: the extruded profile has no length across its direction".into());
        }
        let t0 = table.closest(profile, d, foot)?;
        let (_, derivative) = profile.deriv1(t0)?;
        let tangent = derivative.sub(d.scale(derivative.dot(d))).normalized()?;
        let sy = if up.dot(d) >= 0.0 { 1.0 } else { -1.0 };
        // chart x × chart y = n: (chi·T) × (sy·d) = n.
        let chi = if tangent.cross(d.scale(sy)).dot(normal) >= 0.0 { 1.0 } else { -1.0 };
        let [a, b] = profile.domain()?;
        let start = perpendicular(profile.evaluate(a)?, d);
        let end = perpendicular(profile.evaluate(b)?, d);
        let closed = start.sub(end).length() <= 1e-9 * length.max(1.0);
        Ok(FaceMap {
            carrier: Carrier::Extrusion {
                profile: profile.clone(),
                direction: d,
                sigma0: table.sigma(profile, d, t0)?,
                table,
                h0: foot.dot(d),
                chi,
                sy,
                closed,
            },
            scale: length,
        })
    }

    pub fn kind(&self) -> FaceMapKind {
        match self.carrier {
            Carrier::Cylinder { .. } => FaceMapKind::Cylinder,
            Carrier::Cone { .. } => FaceMapKind::Cone,
            Carrier::Extrusion { .. } => FaceMapKind::Extrusion,
        }
    }

    /// The chart's length scale (radius, slant or profile length).
    pub fn scale(&self) -> f64 {
        self.scale
    }

    /// The anchor that reproduces this chart: store it with the sketch.
    pub fn anchor(&self) -> Result<FaceMapAnchor, String> {
        let up = match &self.carrier {
            Carrier::Cylinder { axis, sy, .. } | Carrier::Cone { axis, sy, .. } => axis.scale(*sy),
            Carrier::Extrusion { direction, sy, .. } => direction.scale(*sy),
        };
        Ok(FaceMapAnchor { origin: self.to_face(0.0, 0.0)?, up })
    }

    /// The point on the face at chart `(x, y)`.
    pub fn to_face(&self, x: f64, y: f64) -> Result<Vec3, String> {
        match &self.carrier {
            Carrier::Cylinder { base, axis, e0, e1, radius, chi, sy, .. } => {
                let theta = chi * x / radius;
                Ok(base
                    .add(axis.scale(sy * y))
                    .add(e0.scale(radius * theta.cos()))
                    .add(e1.scale(radius * theta.sin())))
            }
            Carrier::Cone { apex, axis, e0, e1, sin_a, cos_a, s0, chi, sy, .. } => {
                let (a, b) = (sy * y + s0, chi * x);
                let s = a.hypot(b);
                if s <= 1e-9 * self.scale {
                    return Err("face map: the point is at the cone's apex, where the chart is singular".into());
                }
                let theta = b.atan2(a) / sin_a;
                let radial = e0.scale(theta.cos()).add(e1.scale(theta.sin()));
                Ok(apex.add(axis.scale(s * cos_a)).add(radial.scale(s * sin_a)))
            }
            Carrier::Extrusion { profile, direction, table, sigma0, h0, chi, sy, closed } => {
                let t = table.parameter_at(profile, *direction, sigma0 + chi * x, *closed)?;
                let c = profile.evaluate(t)?;
                Ok(c.add(direction.scale(h0 + sy * y - c.dot(*direction))))
            }
        }
    }

    /// The outward unit normal of the face at chart `(x, y)`.
    pub fn normal(&self, x: f64, y: f64) -> Result<Vec3, String> {
        match &self.carrier {
            Carrier::Cylinder { e0, e1, radius, chi, outward, .. } => {
                let theta = chi * x / radius;
                Ok(e0.scale(theta.cos()).add(e1.scale(theta.sin())).scale(*outward))
            }
            Carrier::Cone { axis, e0, e1, sin_a, cos_a, s0, chi, sy, outward, .. } => {
                let theta = (chi * x).atan2(sy * y + s0) / sin_a;
                let radial = e0.scale(theta.cos()).add(e1.scale(theta.sin()));
                Ok(radial.scale(*cos_a).sub(axis.scale(*sin_a)).scale(*outward))
            }
            Carrier::Extrusion { profile, direction, table, sigma0, chi, sy, closed, .. } => {
                let t = table.parameter_at(profile, *direction, sigma0 + chi * x, *closed)?;
                let (_, derivative) = profile.deriv1(t)?;
                let tangent = perpendicular(derivative, *direction).normalized()?;
                Ok(tangent.scale(*chi).cross(direction.scale(*sy)))
            }
        }
    }

    /// The chart point of a point `p` on (or near) the face: its foot on
    /// the carrier, in the chart period that contains the origin
    /// (`x ∈ (−P/2, P/2]` for a translating period, `φ ∈ (−π, π]` about
    /// the apex image for a cone).
    pub fn to_chart(&self, p: Vec3) -> Result<[f64; 2], String> {
        match &self.carrier {
            Carrier::Cylinder { base, axis, e0, e1, radius, chi, sy, .. } => {
                let d = p.sub(*base);
                let theta = d.dot(*e1).atan2(d.dot(*e0));
                Ok([chi * theta * radius, sy * d.dot(*axis)])
            }
            Carrier::Cone { apex, axis, e0, e1, sin_a, cos_a, s0, chi, sy, .. } => {
                let d = p.sub(*apex);
                let theta = d.dot(*e1).atan2(d.dot(*e0));
                let h = d.dot(*axis);
                let r = d.sub(axis.scale(h)).length();
                // The foot on the generatrix line in the meridian half-plane.
                let s = h * cos_a + r * sin_a;
                let psi = theta * sin_a;
                Ok([chi * s * psi.sin(), sy * (s * psi.cos() - s0)])
            }
            Carrier::Extrusion { profile, direction, table, sigma0, h0, chi, sy, closed } => {
                let t = table.closest(profile, *direction, p)?;
                let mut x = chi * (table.sigma(profile, *direction, t)? - sigma0);
                if *closed {
                    let period = table.length();
                    x -= period * (x / period).round();
                }
                Ok([x, sy * (p.dot(*direction) - h0)])
            }
        }
    }

    /// The chart's period, when the carrier closes around: a cylinder and a
    /// cone always do (whether or not the face is a full turn), an
    /// extrusion when its profile is closed.
    pub fn period(&self) -> Option<ChartPeriod> {
        match &self.carrier {
            Carrier::Cylinder { radius, .. } => Some(ChartPeriod::Translate(std::f64::consts::TAU * radius)),
            Carrier::Cone { sin_a, s0, sy, .. } => Some(ChartPeriod::Rotate {
                center: [0.0, -sy * s0],
                angle: std::f64::consts::TAU * sin_a,
            }),
            Carrier::Extrusion { table, closed, .. } => closed.then(|| ChartPeriod::Translate(table.length())),
        }
    }

    /// Where the unrolled sheet touches the face: the chart origin, the
    /// chart's unit axes there and the outward normal.
    pub fn tangent_frame(&self) -> Result<ChartFrame, String> {
        let origin = self.to_face(0.0, 0.0)?;
        let normal = self.normal(0.0, 0.0)?;
        let h = 1e-6 * self.scale;
        let x_axis = self.to_face(h, 0.0)?.sub(self.to_face(-h, 0.0)?).normalized()?;
        let y_axis = normal.cross(x_axis).normalized()?;
        Ok(ChartFrame { origin, x_axis, y_axis, normal })
    }

    /// Refuse a closed chart loop (given as samples) that is wider than one
    /// period: it would overlap itself on the face.
    pub fn check_closed_loop(&self, samples: &[[f64; 2]]) -> Result<(), String> {
        let Some(period) = self.period() else { return Ok(()) };
        match period {
            ChartPeriod::Translate(length) => {
                let (lo, hi) = samples.iter().fold((f64::MAX, f64::MIN), |(a, b), p| (a.min(p[0]), b.max(p[0])));
                if hi - lo > length * (1.0 - 1e-9) {
                    return Err(format!(
                        "face map: the closed loop is {:.6} wide across the face, more than one turn ({length:.6}); it would overlap itself",
                        hi - lo
                    ));
                }
            }
            ChartPeriod::Rotate { center, angle } => {
                let mut previous: Option<f64> = None;
                let (mut lo, mut hi, mut unwrapped) = (0.0f64, 0.0f64, 0.0f64);
                for p in samples {
                    let (dx, dy) = (p[0] - center[0], p[1] - center[1]);
                    if dx.hypot(dy) <= 1e-9 * self.scale {
                        return Err("face map: the closed loop passes through the cone's apex".into());
                    }
                    let a = dx.atan2(dy);
                    if let Some(prev) = previous {
                        let mut step = a - prev;
                        step -= std::f64::consts::TAU * (step / std::f64::consts::TAU).round();
                        unwrapped += step;
                    }
                    previous = Some(a);
                    lo = lo.min(unwrapped);
                    hi = hi.max(unwrapped);
                }
                if unwrapped.abs() > std::f64::consts::PI {
                    return Err("face map: the closed loop goes around the cone's apex".into());
                }
                if hi - lo > angle * (1.0 - 1e-9) {
                    return Err(format!(
                        "face map: the closed loop spans {:.6} rad about the apex, more than one turn of the cone ({angle:.6} rad); it would overlap itself",
                        hi - lo
                    ));
                }
            }
        }
        Ok(())
    }

    /// The 3D image of the chart line `a → b`: exact (a line or a circle
    /// arc) where the map allows, else a certified fit.
    pub fn map_line(&self, a: [f64; 2], b: [f64; 2], tolerance: f64) -> Result<CurveOnFace, String> {
        let along = (b[0] - a[0], b[1] - a[1]);
        let length = along.0.hypot(along.1);
        if length <= 0.0 {
            return Err("face map: zero-length line".into());
        }
        let exact = match &self.carrier {
            // A ruling (constant chart x) is a straight line on every kind
            // except the cone, whose rulings pass through the apex image.
            Carrier::Cylinder { .. } | Carrier::Extrusion { .. } if along.0.abs() <= 1e-12 * length => {
                Some(make_line(self.to_face(a[0], a[1])?, self.to_face(b[0], b[1])?)?)
            }
            Carrier::Cylinder { base, axis, e0, e1, radius, chi, sy, .. } if along.1.abs() <= 1e-12 * length => {
                let center = base.add(axis.scale(sy * a[1]));
                let (t0, t1) = (chi * a[0] / radius, chi * b[0] / radius);
                if (t1 - t0).abs() < std::f64::consts::TAU {
                    Some(if t1 >= t0 {
                        make_arc(center, *e0, *e1, *radius, t0, t1)?
                    } else {
                        make_arc(center, *e0, *e1, *radius, t1, t0)?.reversed()?
                    })
                } else {
                    None
                }
            }
            _ => None,
        };
        if let Some(curve) = exact {
            let deviation = self.deviation(&curve, &|t| [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t])?;
            if deviation <= tolerance {
                return Ok(CurveOnFace { curve, deviation, exact: true });
            }
        }
        self.map_curve(&|t| [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t], tolerance)
    }

    /// The 3D image of a chart curve `chart(t)`, `t ∈ [0, 1]`: a cubic
    /// B-spline refined until it is within `tolerance` of the exact map at
    /// every check point (the samples and three points inside each
    /// interval), else a refusal. The result is parameterised over [0, 1]
    /// like the chart curve.
    pub fn map_curve(&self, chart: &dyn Fn(f64) -> [f64; 2], tolerance: f64) -> Result<CurveOnFace, String> {
        const MAX_SAMPLES: usize = 4097;
        let mut parameters: Vec<f64> = (0..=16).map(|i| i as f64 / 16.0).collect();
        let mut worst = f64::MAX;
        loop {
            let points = parameters
                .iter()
                .map(|&t| {
                    let [x, y] = chart(t);
                    self.to_face(x, y)
                })
                .collect::<Result<Vec<_>, _>>()?;
            let curve = interpolate_curve(&points, 3, &parameters)?;
            let mut errors = Vec::with_capacity(parameters.len() - 1);
            for pair in parameters.windows(2) {
                let mut error = 0.0f64;
                for k in 1..4 {
                    let t = pair[0] + (pair[1] - pair[0]) * k as f64 / 4.0;
                    let [x, y] = chart(t);
                    error = error.max(curve.evaluate(t)?.sub(self.to_face(x, y)?).length());
                }
                errors.push(error);
            }
            worst = errors.iter().copied().fold(0.0, f64::max);
            if worst <= tolerance {
                return Ok(CurveOnFace { curve, deviation: worst, exact: false });
            }
            let mut refined = Vec::with_capacity(parameters.len() * 2);
            for (index, pair) in parameters.windows(2).enumerate() {
                refined.push(pair[0]);
                if errors[index] > tolerance {
                    refined.push(0.5 * (pair[0] + pair[1]));
                }
            }
            refined.push(1.0);
            if refined.len() > MAX_SAMPLES {
                break;
            }
            parameters = refined;
        }
        Err(format!(
            "face map: the curve on the face could not be fitted within {tolerance:.3e} (worst {worst:.3e}); refusing"
        ))
    }

    /// The largest distance between `curve` (over its domain, mapped
    /// linearly onto [0, 1]) and the exact image of `chart`, at 64 points.
    fn deviation(&self, curve: &NurbsCurve, chart: &dyn Fn(f64) -> [f64; 2]) -> Result<f64, String> {
        let [c0, c1] = curve.domain()?;
        let mut worst = 0.0f64;
        for k in 0..=64 {
            let t = k as f64 / 64.0;
            let [x, y] = chart(t);
            let exact = self.to_face(x, y)?;
            // The exact images are not parameterised like the chart: measure
            // the distance to the curve near the proportional parameter.
            let guess = c0 + (c1 - c0) * t;
            let distance = closest_distance(curve, exact, guess, c0, c1)?;
            worst = worst.max(distance);
        }
        Ok(worst)
    }
}

/// The distance from `point` to `curve`, by Newton from `guess`.
fn closest_distance(curve: &NurbsCurve, point: Vec3, guess: f64, c0: f64, c1: f64) -> Result<f64, String> {
    let mut t = guess;
    for _ in 0..32 {
        let derivatives = curve.derivatives(t, 2)?;
        let offset = derivatives[0].sub(point);
        let f = offset.dot(derivatives[1]);
        let df = derivatives[1].dot(derivatives[1]) + offset.dot(derivatives[2]);
        if df.abs() <= 1e-300 {
            break;
        }
        let next = (t - f / df).clamp(c0, c1);
        if (next - t).abs() <= 1e-15 * (c1 - c0).max(1.0) {
            t = next;
            break;
        }
        t = next;
    }
    Ok(curve.evaluate(t)?.sub(point).length())
}

fn perpendicular(v: Vec3, d: Vec3) -> Vec3 {
    v.sub(d.scale(v.dot(d)))
}

/// The axis of a revolution carrier (full or partial), if `surface` is one.
fn revolution_axis(surface: &NurbsSurface) -> Option<(Vec3, Vec3)> {
    match surface.analytic() {
        Some(AnalyticSurface::RuledRevolution { frame, .. })
        | Some(AnalyticSurface::Sphere { frame, .. })
        | Some(AnalyticSurface::Torus { frame, .. })
        | Some(AnalyticSurface::Revolution { frame, .. }) => Some((frame.origin, frame.axis)),
        _ => revolution_structure(surface).map(|s| (s.frame.origin, s.frame.axis)),
    }
}

fn carrier_label(surface: &NurbsSurface) -> &'static str {
    match surface.analytic() {
        Some(analytic) => analytic.kind_label(),
        None if revolution_structure(surface).is_some() => "surface of revolution",
        None => "freeform",
    }
}

/// Cumulative arc length of a profile's section across `d`, for exact
/// inversion: 8-point Gauss–Legendre on 16 sub-intervals per knot span.
#[derive(Clone, Debug)]
struct ArcTable {
    breaks: Vec<f64>,
    cumulative: Vec<f64>,
}

const GAUSS_8: [(f64, f64); 8] = [
    (-0.960_289_856_497_536_2, 0.101_228_536_290_376_26),
    (-0.796_666_477_413_626_7, 0.222_381_034_453_374_47),
    (-0.525_532_409_916_329_0, 0.313_706_645_877_887_3),
    (-0.183_434_642_495_649_8, 0.362_683_783_378_362_0),
    (0.183_434_642_495_649_8, 0.362_683_783_378_362_0),
    (0.525_532_409_916_329_0, 0.313_706_645_877_887_3),
    (0.796_666_477_413_626_7, 0.222_381_034_453_374_47),
    (0.960_289_856_497_536_2, 0.101_228_536_290_376_26),
];

impl ArcTable {
    fn new(profile: &NurbsCurve, d: Vec3) -> Result<Self, String> {
        let [a, b] = profile.domain()?;
        let mut knots: Vec<f64> = profile.knots.iter().copied().filter(|k| *k > a && *k < b).collect();
        knots.dedup();
        let mut spans = vec![a];
        spans.extend(knots);
        spans.push(b);
        let mut breaks = vec![a];
        for pair in spans.windows(2) {
            for k in 1..=16 {
                breaks.push(pair[0] + (pair[1] - pair[0]) * k as f64 / 16.0);
            }
        }
        let mut cumulative = vec![0.0];
        for pair in breaks.windows(2) {
            let last = *cumulative.last().unwrap();
            cumulative.push(last + integrate(profile, d, pair[0], pair[1])?);
        }
        Ok(ArcTable { breaks, cumulative })
    }

    fn length(&self) -> f64 {
        *self.cumulative.last().unwrap()
    }

    fn sigma(&self, profile: &NurbsCurve, d: Vec3, t: f64) -> Result<f64, String> {
        let index = match self.breaks.binary_search_by(|b| b.partial_cmp(&t).unwrap()) {
            Ok(i) => return Ok(self.cumulative[i]),
            Err(0) => 0,
            Err(i) => (i - 1).min(self.breaks.len() - 2),
        };
        Ok(self.cumulative[index] + integrate(profile, d, self.breaks[index], t)?)
    }

    /// The profile parameter at arc length `sigma` (wrapped when closed).
    fn parameter_at(&self, profile: &NurbsCurve, d: Vec3, sigma: f64, closed: bool) -> Result<f64, String> {
        let length = self.length();
        let mut target = sigma;
        if closed {
            target = target.rem_euclid(length);
        } else if target < -1e-9 * length || target > length * (1.0 + 1e-9) {
            return Err(format!(
                "face map: the point is {:.6} along the extruded profile, outside its 0..{length:.6}",
                target
            ));
        }
        target = target.clamp(0.0, length);
        let i = match self.cumulative.binary_search_by(|c| c.partial_cmp(&target).unwrap()) {
            Ok(i) => return Ok(self.breaks[i]),
            Err(i) => (i.max(1) - 1).min(self.breaks.len() - 2),
        };
        let (mut lo, mut hi) = (self.breaks[i], self.breaks[i + 1]);
        let mut t = lo + (hi - lo) * (target - self.cumulative[i]) / (self.cumulative[i + 1] - self.cumulative[i]).max(1e-300);
        for _ in 0..60 {
            let value = self.cumulative[i] + integrate(profile, d, self.breaks[i], t)? - target;
            if value.abs() <= 1e-14 * length.max(1.0) {
                break;
            }
            if value > 0.0 {
                hi = t;
            } else {
                lo = t;
            }
            let speed = perpendicular(profile.deriv1(t)?.1, d).length();
            let mut next = t - value / speed.max(1e-300);
            if !(next > lo && next < hi) {
                next = 0.5 * (lo + hi);
            }
            t = next;
        }
        Ok(t)
    }

    /// The profile parameter whose section point is closest to `p`'s.
    fn closest(&self, profile: &NurbsCurve, d: Vec3, p: Vec3) -> Result<f64, String> {
        let target = perpendicular(p, d);
        let mut best = (f64::MAX, self.breaks[0]);
        for &t in &self.breaks {
            let distance = perpendicular(profile.evaluate(t)?, d).sub(target).length();
            if distance < best.0 {
                best = (distance, t);
            }
        }
        let [a, b] = profile.domain()?;
        let mut t = best.1;
        for _ in 0..40 {
            let derivatives = profile.derivatives(t, 2)?;
            let (c, c1, c2) = (
                perpendicular(derivatives[0], d),
                perpendicular(derivatives[1], d),
                perpendicular(derivatives[2], d),
            );
            let offset = c.sub(target);
            let f = offset.dot(c1);
            let df = c1.dot(c1) + offset.dot(c2);
            if df.abs() <= 1e-300 {
                break;
            }
            let next = (t - f / df).clamp(a, b);
            if (next - t).abs() <= 1e-15 * (b - a) {
                t = next;
                break;
            }
            t = next;
        }
        Ok(t)
    }
}

fn integrate(profile: &NurbsCurve, d: Vec3, a: f64, b: f64) -> Result<f64, String> {
    if b <= a {
        return Ok(0.0);
    }
    let (mid, half) = (0.5 * (a + b), 0.5 * (b - a));
    let mut sum = 0.0;
    for (x, w) in GAUSS_8 {
        sum += w * perpendicular(profile.deriv1(mid + half * x)?.1, d).length();
    }
    Ok(sum * half)
}

