//! The two-edge miter (§6.9.6): two stripes meeting at a vertex whose third
//! edge stays sharp.
//!
//! # Why this is not a surface-surface intersection call
//!
//! The seam between the two blends starts at P, the corner ball's tangency
//! point with the SHARED face — and there the two blend surfaces are tangent
//! to each other (both carry the shared face's normal).  A normal-based SSI
//! refuses P as a seed and is ill-conditioned next to it, which is the
//! blend-blend tangency drift the boolean miter has to weld over.  And two
//! equal-radius canals whose spines cross intersect in TWO branches through
//! P; only the one running toward the sharp edge is the seam.
//!
//! So the seam is marched as a level set on the FIRST stripe's own domain.
//! A constant-radius blend is the radius-r canal of its centre path, so a
//! point of stripe 1 lies on stripe 2 exactly when its distance to stripe 2's
//! centre row is r.  Step the station parameter from P toward the vertex and
//! solve the section coordinate alone: P is exact by construction, the
//! pcurve on stripe 1 is the sample list itself, the branch is chosen by the
//! direction of the march, and the gradient is fine everywhere off P.
//!
//! The seam leaves the strips through one of the two OTHER rails.  When it
//! leaves both at once the exit lies on the sharp edge and the corner is
//! symmetric.  Otherwise the stripe it left first is done, and the other one
//! is closed by a CONNECTOR — its own section by the first stripe's other
//! mate face, from the exit point down to the sharp edge — which is a
//! transversal level set (distance to that face) and marches the same way.

use crate::{KernelRefusal, KernelStage, OrRefuse, RefusalClass};
use crate::topology::{EdgeRecord, FaceRecord};
use crate::Vec3;

pub use super::stations::*;

/// One stripe's part in a miter.
pub(super) struct MiterStripe<'a> {
    /// The stripe's edge (a shallow miter asks for its rows to reach further).
    pub(super) edge_id: u64,
    pub(super) rows: &'a FittedRows,
    /// True when the shared face is this stripe's FIRST mate (the cr row,
    /// z = 0 on the blend surface).
    pub(super) shared_first: bool,
    /// True when the miter vertex is at the `u_domain[0]` end of the rows.
    pub(super) at_start: bool,
    /// Row parameter of the corner ball's tangency point on the shared rail.
    pub(super) u_ball: f64,
    /// The carrier of this stripe's OTHER mate: the face the sibling's
    /// connector runs on when this stripe is the one the seam leaves first.
    pub(super) other_face: &'a FaceRecord,
    /// The seam is the level set `dist(p, spine) = radius` of the SIBLING,
    /// so an unequal miter reads each canal at its own radius; at an equal
    /// miter both are the corner's one radius.
    pub(super) radius: f64,
    /// The stripe's radius varies along it (a tapered law): its wall is no
    /// constant-radius canal about its centre row, so a sibling reads it by
    /// [`wall_level`], not by the canal distance.
    pub(super) tapered: bool,
}

/// Row parameters this close are one station ([`MiterStripe::u_limit`]).
const VERTEX_STATION_TIE: f64 = 1e-9;

impl MiterStripe<'_> {
    /// Section coordinate from `f` (0 on the shared rail, 1 on the other).
    fn z(&self, fraction: f64) -> f64 {
        if self.shared_first {
            fraction
        } else {
            1.0 - fraction
        }
    }

    fn fraction_of_z(&self, z: f64) -> f64 {
        if self.shared_first {
            z
        } else {
            1.0 - z
        }
    }

    /// The row parameter at the vertex's end of the marched rows.
    fn u_end(&self) -> f64 {
        if self.at_start {
            self.rows.u_domain[0]
        } else {
            self.rows.u_domain[1]
        }
    }

    /// The row parameter of this stripe's own end vertex — where the seam is
    /// headed from the ball's station.
    fn u_vertex(&self) -> f64 {
        match self.rows.vertex_stations {
            Some(stations) => stations[usize::from(!self.at_start)],
            None => self.u_end(),
        }
    }

    /// The end of the marched rows on the side the seam travels toward.
    ///
    /// A CONVEX corner seats its ball inside the material, so P sits on the
    /// shared rail INSIDE the edge's own span and the seam runs outward, past
    /// the vertex, to the overshot end — `u_end`.  A CONCAVE one seats it in
    /// the air PAST the vertex (the two rails of a boss's base cross one
    /// radius beyond the corner), so P is out in the overshoot and the seam
    /// runs the other way, back into the span.  Both are "toward the vertex";
    /// only the row end that lies beyond it differs.
    ///
    /// A ball AT the vertex station (a radius equal to the round the corner
    /// already carries: the rounded-outline report at r 1.0, where both read 0.885720)
    /// heads for the vertex's own row end; the bare comparison flipped on
    /// the last bit there and sent the seam back along the whole stripe.
    fn u_limit(&self) -> f64 {
        if (self.u_vertex() - self.u_ball).abs() <= VERTEX_STATION_TIE {
            return self.u_end();
        }
        if self.u_vertex() >= self.u_ball {
            self.rows.u_domain[1]
        } else {
            self.rows.u_domain[0]
        }
    }

    fn point(&self, u: f64, fraction: f64) -> Result<Vec3, KernelRefusal> {
        self.rows.surface.evaluate_extended(u, self.z(fraction)).or_refuse(KernelStage::Refine, "evaluate_extended")
    }

    fn center(&self) -> Result<&crate::NurbsCurve, KernelRefusal> {
        self.rows
            .center
            .as_ref()
            .ok_or_else(|| "miter: stripe rows carry no centre path".to_string()).or_refuse(KernelStage::Refine, "ok_or_else")
    }
}

/// A marched curve with its images on the two surfaces it lies on.
pub struct MarchedCurve {
    pub points: Vec<Vec3>,
    /// (u, z) on the first surface, per sample.
    pub uv_first: Vec<[f64; 2]>,
    /// (u, z) on the second surface, per sample.
    pub uv_second: Vec<[f64; 2]>,
}

/// A marched curve's fit: the 3D curve and its images on the two surfaces,
/// in the order the [`MarchedCurve`] stores them, on one parameterisation.
pub(super) type MarchedFit = (crate::NurbsCurve, crate::NurbsCurve, crate::NurbsCurve);

/// How the seam closes the corner.
pub(super) enum MiterClosure {
    /// The seam leaves both strips at one point, on the sharp edge.
    Symmetric {
        /// From P to the exit; images on stripe 0 then stripe 1.
        seam: MarchedCurve,
        /// The seam's fit, measured against its carriers ([`fit_marched`]).
        seam_fit: MarchedFit,
        /// Row parameter on each stripe where its OTHER rail stops.
        exit: [f64; 2],
        /// Where the exit lands on the sharp edge.
        sharp_parameter: f64,
    },
    /// The seam leaves stripe `leader` first.  The other stripe is closed by
    /// a connector: its section by the leader's other mate face, from the
    /// seam's exit to the sharp edge.
    Asymmetric {
        seam: MarchedCurve,
        seam_fit: MarchedFit,
        leader: usize,
        /// Row parameter on the leader where its other rail stops.
        exit_leader: f64,
        /// The connector's fit, images on the FOLLOWER's blend then on the
        /// leader's other mate face.
        connector_fit: MarchedFit,
        /// Row parameter on the follower where its other rail stops.
        exit_follower: f64,
        sharp_parameter: f64,
    },
}

/// Whether a symmetric seam between two exact cylinder walls is written as
/// the plane conic it is ([`exact_plane_seam`]) instead of fitted: inside the
/// mitre corner style ([`super::network::with_mitre_sharp_corners`]), or with
/// `BREP_MITER_EXACT_PLANE_SEAM` `1`/`on` (default off: every other miter
/// keeps the fitted seam it has always had, byte for byte).
fn exact_plane_seam_on() -> bool {
    super::network::mitre_sharp_corners_on() || switch!(live "BREP_MITER_EXACT_PLANE_SEAM", false)
}

/// The seam of two equal-radius cylinder walls whose axes cross, exactly.
///
/// Two straight stripes between planes are exact extrusions of one rational
/// quadratic section along their edges (`FittedRows::exact_extrusion`):
/// `S(u, z) = c(z) + u d`. At equal radii with crossing axes they meet in the
/// plane through the crossing that bisects the axes, and the seam is the
/// section carried along `d` onto that plane: `u(z) = −n·(c(z) − X) / n·d`,
/// an affine reading of the section. So the seam is the section's affine
/// image, a rational quadratic with the section's own weights (an ellipse
/// arc), and its image on the wall is `(u(z), z)`, a rational cubic over the
/// same weights. By the mirror symmetry in that plane the two walls read the
/// seam at the same section fraction, so one parameter, the fraction from
/// the shared rail (0, the ball's tangency point P) to the other rails (1,
/// on the sharp edge), serves the curve and both images.
///
/// `None` (the fitted seam stands) unless every reading of that description
/// holds: the result is evaluated on both walls and against the marched ends.
fn exact_plane_seam(first: &MiterStripe<'_>, second: &MiterStripe<'_>, seam: &MarchedCurve, chamfer: bool, scale: f64) -> Option<MarchedFit> {
    use crate::Vec4;
    if chamfer || !exact_plane_seam_on() {
        return None;
    }
    let stripes = [first, second];
    if stripes.iter().any(|stripe| stripe.tapered || !stripe.rows.exact_extrusion)
        || (first.radius - second.radius).abs() > 1e-12 * (1.0 + first.radius)
    {
        return None;
    }
    let bar = 1e-11 * (1.0 + scale);
    // Each wall: its section's control points in fraction order (Cartesian,
    // with weights) and the travel `d` of one unit of the row parameter.
    let mut sections: Vec<([Vec3; 3], [f64; 3], Vec3)> = Vec::with_capacity(2);
    for stripe in stripes {
        let surface = &stripe.rows.surface;
        if surface.degree_u != 1 || surface.degree_v != 2 || surface.control_points.len() != 2 || surface.control_points.iter().any(|row| row.len() != 3) {
            return None;
        }
        if surface.knots_u != [0.0, 0.0, 1.0, 1.0] || surface.knots_v != [0.0, 0.0, 0.0, 1.0, 1.0, 1.0] {
            return None;
        }
        let cartesian = |pole: &Vec4| Vec3::new(pole.x / pole.w, pole.y / pole.w, pole.z / pole.w);
        let (start, end) = (&surface.control_points[0], &surface.control_points[1]);
        let travel = cartesian(&end[0]).sub(cartesian(&start[0]));
        for column in 0..3 {
            if (start[column].w - end[column].w).abs() > 1e-14
                || cartesian(&end[column]).sub(cartesian(&start[column])).sub(travel).length() > bar
            {
                return None;
            }
        }
        let order = if stripe.shared_first { [0, 1, 2] } else { [2, 1, 0] };
        sections.push((order.map(|column| cartesian(&start[column])), order.map(|column| start[column].w), travel));
    }
    // The axes' crossing X and the bisecting plane through it that holds the
    // marched seam.
    let axis = |stripe: &MiterStripe<'_>| -> Option<(Vec3, Vec3)> {
        let center = stripe.rows.center.as_ref()?;
        let [t0, t1] = center.domain().ok()?;
        let (a, b) = (center.evaluate(t0).ok()?, center.evaluate(t1).ok()?);
        Some((a, b.sub(a).normalized().ok()?))
    };
    let ((a1, d1), (a2, d2)) = (axis(first)?, axis(second)?);
    let across = d1.cross(d2);
    if across.length() < 1e-6 {
        return None;
    }
    // Closest points of the two lines.
    let gap = a2.sub(a1);
    let denominator = across.dot(across);
    let on_first = a1.add(d1.scale(gap.cross(d2).dot(across) / denominator));
    let on_second = a2.add(d2.scale(gap.cross(d1).dot(across) / denominator));
    if on_first.sub(on_second).length() > bar {
        return None;
    }
    let crossing = on_first.add(on_second).scale(0.5);
    let middle = seam.points[seam.points.len() / 2];
    let normal = [d1.add(d2), d1.sub(d2)]
        .into_iter()
        .filter_map(|normal| normal.normalized().ok())
        .min_by(|a, b| a.dot(middle.sub(crossing)).abs().total_cmp(&b.dot(middle.sub(crossing)).abs()))?;
    if seam.points.iter().any(|point| normal.dot(point.sub(crossing)).abs() > 1e-8 * (1.0 + scale)) {
        return None;
    }
    // Quadratic Bernstein coefficients raised to cubic ones.
    let raise = |a: [f64; 3]| [a[0], (a[0] + 2.0 * a[1]) / 3.0, (2.0 * a[1] + a[2]) / 3.0, a[2]];
    let mut images = Vec::with_capacity(2);
    let mut curve = None;
    for (stripe, (points, weights, travel)) in stripes.iter().zip(&sections) {
        let slope = normal.dot(*travel);
        if slope.abs() < 1e-9 * travel.length() {
            return None;
        }
        // The row parameter that carries each section pole onto the plane.
        let rows: [f64; 3] = std::array::from_fn(|j| -normal.dot(points[j].sub(crossing)) / slope);
        if curve.is_none() {
            let poles = (0..3)
                .map(|j| {
                    let pole = points[j].add(travel.scale(rows[j]));
                    Vec4 { x: pole.x * weights[j], y: pole.y * weights[j], z: pole.z * weights[j], w: weights[j] }
                })
                .collect();
            curve = Some(crate::NurbsCurve::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], poles).ok()?);
        }
        let weight = raise(*weights);
        let row = raise(std::array::from_fn(|j| weights[j] * rows[j]));
        // t·W(t) in the cubic basis: t·B²ⱼ = (j + 1)/3 · B³ⱼ₊₁.
        let fraction = [0.0, weights[0] / 3.0, 2.0 * weights[1] / 3.0, weights[2]];
        let poles = (0..4)
            .map(|k| Vec4 {
                x: row[k],
                y: if stripe.shared_first { fraction[k] } else { weight[k] - fraction[k] },
                z: 0.0,
                w: weight[k],
            })
            .collect();
        images.push(crate::NurbsCurve::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], poles).ok()?);
    }
    let curve = curve?;
    // Read back: the curve on both walls through its images, and its ends at
    // the marched seam's.
    for step in 0..=8 {
        let t = step as f64 / 8.0;
        let point = curve.evaluate(t).ok()?;
        for (stripe, image) in stripes.iter().zip(&images) {
            let uv = image.evaluate(t).ok()?;
            if stripe.rows.surface.evaluate_extended(uv.x, uv.y).ok()?.sub(point).length() > bar {
                return None;
            }
        }
    }
    let ends = [(0.0, seam.points.first()?), (1.0, seam.points.last()?)];
    if ends.iter().any(|(t, marched)| curve.evaluate(*t).map_or(true, |point| point.sub(**marched).length() > 1e-8 * (1.0 + scale))) {
        return None;
    }
    let second_image = images.pop()?;
    let first_image = images.pop()?;
    Some((curve, first_image, second_image))
}

/// The refusal slug of a seam that folds in the leader's sections at the
/// follower's far rail ([`solve_miter`]); the network re-marches it on the
/// other stripe.
pub(super) const MITER_SEAM_FOLD: &str = "miter_seam_fold";

pub(super) fn is_miter_seam_fold(refusal: &KernelRefusal) -> bool {
    matches!(&refusal.class, crate::RefusalClass::UnsupportedGeometry { what } if what == MITER_SEAM_FOLD)
}

/// The distance from `point` to the spine `center`, as
/// `project_point_to_curve` answers it: the nearest point of the curve over
/// its domain. A STRAIGHT spine (degree 1, two control points of equal
/// weight: an exact extrusion's centre line) is a segment, and its
/// distance is the segment's own closed form; any other spine is projected.
pub(super) fn canal_distance(center: &crate::NurbsCurve, point: Vec3) -> Result<f64, KernelRefusal> {
    if center.degree == 1 && center.control_points.len() == 2 {
        let [a, b] = [center.control_points[0], center.control_points[1]];
        if a.w > 0.0 && a.w == b.w {
            let (from, to) = (a.point().or_refuse(KernelStage::Refine, "point")?, b.point().or_refuse(KernelStage::Refine, "point")?);
            let along = to.sub(from);
            let length_squared = along.length_squared();
            if length_squared > 0.0 {
                crate::blend::record_count("count.miter.line_canal", 1);
                let fraction = (point.sub(from).dot(along) / length_squared).clamp(0.0, 1.0);
                return Ok(point.sub(from.add(along.scale(fraction))).length());
            }
        }
    }
    let projected = crate::project_point_to_curve(center, point).or_refuse(KernelStage::Refine, "project_point_to_curve")?.distance;
    if !global_canal_on() {
        return Ok(projected);
    }
    Ok(projected.min(nearest_over_basins(center, point)?))
}

/// Lane R 2026-10-28 (`BREP_MITER_GLOBAL_CANAL=1`, default off): the canal
/// distance as the least distance over EVERY basin of the centre row, not
/// the one basin the curve projector's coarse sweep seeds.
///
/// (The two basins there were the creased-rim split's closed-curve pieces
/// wrapping round the crease; with open pieces lCount_12 builds with this
/// switch off. It stays as the projector-independent reading.) Here the row
/// is sampled at 16 points per knot span, every local minimum of the sampled
/// distance is refined by Newton on (C − p)·C′ = 0 inside its bracket, and
/// the least is taken; `canal_distance` keeps the projector's answer when it
/// is already the least.
pub(super) fn global_canal_on() -> bool {
    switch!("BREP_MITER_GLOBAL_CANAL", false)
}


/// The least distance from `point` to `curve` over every local minimum of its
/// distance sampled at 16 points per knot span, each refined by Newton inside
/// its bracket (see [`global_canal_on`]).
fn nearest_over_basins(curve: &crate::NurbsCurve, point: Vec3) -> Result<f64, KernelRefusal> {
    const PER_SPAN: usize = 16;
    let [start, end] = curve.domain().or_refuse(KernelStage::Refine, "domain")?;
    let mut breaks: Vec<f64> = vec![start];
    for knot in &curve.knots {
        if *knot > start && *knot < end && breaks.last().is_some_and(|last| knot > last) {
            breaks.push(*knot);
        }
    }
    breaks.push(end);
    let mut samples: Vec<(f64, f64)> = Vec::with_capacity(breaks.len() * PER_SPAN);
    for pair in breaks.windows(2) {
        for index in 0..PER_SPAN {
            let u = pair[0] + (pair[1] - pair[0]) * index as f64 / PER_SPAN as f64;
            let distance = curve.evaluate(u).or_refuse(KernelStage::Refine, "evaluate")?.sub(point).length();
            samples.push((u, distance));
        }
    }
    let distance = curve.evaluate(end).or_refuse(KernelStage::Refine, "evaluate")?.sub(point).length();
    samples.push((end, distance));
    let mut best = samples.iter().map(|(_, d)| *d).fold(f64::INFINITY, f64::min);
    for index in 0..samples.len() {
        let here = samples[index].1;
        let left = if index > 0 { samples[index - 1].1 } else { f64::INFINITY };
        let right = if index + 1 < samples.len() { samples[index + 1].1 } else { f64::INFINITY };
        if !(here <= left && here <= right) {
            continue;
        }
        let low = samples[index.saturating_sub(1)].0;
        let high = samples[(index + 1).min(samples.len() - 1)].0;
        let (u, _) = crate::projection::curve_foot_newton(curve, point, samples[index].0, [low, high],
            crate::projection::CurveFootPolicy {
                domain: crate::projection::FootDomain::Clamp,
                iterations: 30,
                slope_guard: 0.0,
                step_limit: f64::INFINITY,
                parameter_tolerance: 1e-15,
                mode: crate::projection::FootMode::Stationary { positive_slope: true, relative_step: true },
            }).or_refuse(KernelStage::Refine, "curve_foot_newton")?;
        let distance = curve.evaluate(u).or_refuse(KernelStage::Refine, "evaluate")?.sub(point).length();
        best = best.min(distance);
    }
    Ok(best)
}

/// How far `point` stands off `surface` the way the marches here solve "on":
/// along the surface normal at the point's projection.
///
/// The projection clamps to the patch, and a march places points on a patch's
/// continuation — a wall through `evaluate_extended`, a face's plane past its
/// own parameter box — where the clamped foot is away from the point ALONG the
/// patch and not across it.  `march_connector`'s level is this same reading,
/// signed.  Measured on the 2026-09-08 rib-base fixture: a connector whose
/// every sample its march had put on both carriers read 0.303 off them by
/// projection distance, and 1.1e-12 at its samples (9.8e-7 between them) by
/// this.
pub(super) fn off_surface(surface: &crate::NurbsSurface, point: Vec3) -> Result<f64, KernelRefusal> {
    let foot = crate::project_point_to_surface(surface, point).or_refuse(KernelStage::Refine, "project_point_to_surface")?;
    let normal = raw_normal(surface, foot.u, foot.v)?;
    Ok(point.sub(foot.point).dot(normal).abs())
}

/// Signed distance from `point` to a TAPERED `stripe`'s wall, positive on
/// the side away from its centre row (the canal level's sense).
///
/// A tapered fillet's wall is no constant-radius canal about its centre row,
/// and the row leans against its own sections by the law's slope, so the
/// canal level read at any one radius is off the wall (by about r r'^2 at the
/// nearest point of the row). The fitted wall itself is read: the distance to
/// its foot, signed by the side of the wall the point is on as seen from the
/// section's centre at the foot station. Like [`bevel_level`] it reaches only
/// as far as the rows, whose overshoot covers a miter's seam.
fn wall_level(stripe: &MiterStripe<'_>, point: Vec3) -> Result<f64, KernelRefusal> {
    let projection = crate::project_point_to_surface(&stripe.rows.surface, point).or_refuse(KernelStage::Refine, "project_point_to_surface")?;
    let foot = stripe.rows.surface.evaluate(projection.u, projection.v).or_refuse(KernelStage::Refine, "evaluate")?;
    let center = stripe.center()?.evaluate(projection.u).or_refuse(KernelStage::Refine, "evaluate")?;
    let off = point.sub(foot);
    Ok(if off.dot(foot.sub(center)) >= 0.0 { off.length() } else { -off.length() })
}

/// Signed distance from `point` to `stripe`'s ruled BEVEL, positive on the
/// side AWAY from the rolling ball's centre.
///
/// This is the chamfer's level, and it is a different surface — not a
/// different section of the same one.  A fillet's wall IS the sibling's
/// radius-`r` canal, so `dist(p, spine) − r` vanishes exactly on it; a
/// chamfer's wall is the CHORD ruling inside that canal, and the canal level
/// would converge on a seam that is nowhere near the bevel, without failing.
/// The sense is carried over unchanged: the ball's centre sits at `−r` on the
/// canal level, and on the negative side of its own chord here, so both
/// levels are positive on the material the sibling has not taken and negative
/// on what it has.  `station`'s two end tests read the same way for either.
///
/// The projection CLAMPS to the bevel's own uv box.  On planar supports —
/// where the bevel is a plane — that costs nothing: `(p − q)·n` is the
/// distance to the whole plane wherever `q` landed on it.  Off a planar
/// support the clamp bounds the level's reach, which the marched rows'
/// overshoot already covers.
fn bevel_level(stripe: &MiterStripe<'_>, point: Vec3, scale: f64) -> Result<f64, KernelRefusal> {
    let projection = crate::project_point_to_surface(&stripe.rows.surface, point).or_refuse(KernelStage::Refine, "project_point_to_surface")?;
    let normal = raw_normal(&stripe.rows.surface, projection.u, projection.v)?;
    let center = stripe.center()?.evaluate(projection.u).or_refuse(KernelStage::Refine, "evaluate")?;
    // The ball stands off its own chord by `r·cos(half the dihedral)`, which
    // only collapses on a knife edge.  Take the sign from that stand-off
    // rather than from the blend's own normal orientation, and refuse where
    // there is no stand-off to read it from.
    let seated = center.sub(projection.point).dot(normal);
    if seated.abs() <= 1e-9 * (1.0 + scale) {
        return Err(
            KernelRefusal::unsupported(KernelStage::Refine, "miter_chord_seat", "miter: the chamfer's rolling ball sits on its own chord — the supports meet too \
             sharply to sign the seam's level"),
        );
    }
    Ok(point.sub(projection.point).dot(normal) * -seated.signum())
}

/// Bisection to a relative bar on an interval with a sign change.
fn bisect(
    mut low: f64,
    mut high: f64,
    mut f_low: f64,
    f: &mut dyn FnMut(f64) -> Result<f64, KernelRefusal>,
    bar: f64,
) -> Result<f64, KernelRefusal> {
    for _ in 0..80 {
        let mid = (low + high) * 0.5;
        if (high - low).abs() <= bar {
            return Ok(mid);
        }
        let f_mid = f(mid)?;
        if (f_mid > 0.0) == (f_low > 0.0) {
            low = mid;
            f_low = f_mid;
        } else {
            high = mid;
        }
    }
    Ok((low + high) * 0.5)
}

/// `BREP_BLEND_SHALLOW_MITER` (default on since 2026-11-28; `=0` off): a miter whose two stripes leave
/// the corner nearly end to end, refused because its seam march lost the
/// shared rail, is re-marched across the strips.
fn shallow_miter_on() -> bool {
    switch!(live "BREP_BLEND_SHALLOW_MITER", true)
}

thread_local! {
    static SHALLOW_REACH_ACTIVE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// Whether the network is being rebuilt with a shallow miter's reach.
pub(super) fn shallow_reach_active() -> bool {
    SHALLOW_REACH_ACTIVE.with(|cell| cell.get())
}

/// Run `action` as the network's shallow-reach retry.
pub(super) fn with_shallow_reach<T>(action: impl FnOnce() -> T) -> T {
    let previous = SHALLOW_REACH_ACTIVE.with(|cell| cell.replace(true));
    let result = action();
    SHALLOW_REACH_ACTIVE.with(|cell| cell.set(previous));
    result
}

/// The overshoot a shallow miter's connector asks of its follower's rows
/// when it runs past them.
const SHALLOW_MITER_REACH: f64 = 0.28;

/// The largest turn between the two stripes' ball centre paths (radians) that
/// takes the shallow seam.
const SHALLOW_MITER_TURN: f64 = 10.0 * std::f64::consts::PI / 180.0;

/// Seam steps between the ball station and the vertex's end of the rows, to
/// find where the seam leaves the strips.
const SEAM_STEPS: usize = 48;
/// Samples over the seam's own length once its exit is known.
const SEAM_SAMPLES: usize = 64;

/// Rungs of the resample ladder a marched curve climbs until its fit is on its
/// carriers ([`fit_marched`]), doubling the seam's samples and the connector's
/// steps on each.  The top rung's refusal is the one that stands.
const MARCH_RUNGS: usize = 4;

/// Where the seam's `step`-th of `samples` resamples sits between P (0) and the
/// exit (1): crowded toward the exit as `1 − (1 − s)²`.
///
/// The seam runs across its strip toward the rail it exits through, so its
/// speed in the row parameter climbs steeply at the exit and the last even span
/// carries the fit's error.  Measured 2026-09-15 on the notched cap,
/// `revolve_test` and the oblique bore mouth: the exit span is 7 to 9 times the
/// median chord and reads 1.8e-5, 7.1e-5 and 1.4e-5 off the carriers, against
/// 9.6e-7, 3.8e-6 and 6.8e-7 on the span before it; doubling the even samples
/// takes only 3.5 to 3.9 off per doubling, where a cubic on smooth data takes
/// 16.  Crowded toward the exit, 64 samples read 1.5e-8, 7.7e-8 and 1.1e-8.
///
/// Even samples on rung zero, crowded above it, sent 104 of the lib suite's
/// 142 seams and all 12 of the case corpus's up a rung, paying a whole
/// resample to throw away; crowded from rung zero, none of the lib suite's
/// 142, the integration suite's 82 or the corpus's 12 climbs.
fn seam_spacing(step: usize, samples: usize) -> f64 {
    let s = step as f64 / samples as f64;
    1.0 - (1.0 - s) * (1.0 - s)
}

/// Climb the resample ladder: march rung by rung and keep the first whose fit
/// stands on its carriers.  Only [`MARCHED_FIT_OFF_CARRIERS`] climbs; any other
/// failure, and the top rung's refusal, is returned as it came.
fn fit_on_ladder(
    march: &dyn Fn(usize) -> Result<MarchedCurve, KernelRefusal>,
    what: &str,
    off_carriers: &dyn Fn(Vec3) -> Result<f64, KernelRefusal>,
    tolerance: f64,
) -> Result<(MarchedCurve, MarchedFit), KernelRefusal> {
    let mut rung = 0;
    loop {
        let curve = march(rung)?;
        match fit_marched(&curve, what, off_carriers, tolerance) {
            Ok(fit) => return Ok((curve, fit)),
            Err(error) if is_marched_fit_off_carriers(&error) && rung + 1 < MARCH_RUNGS => {
                rung += 1;
            }
            Err(error) => return Err(error),
        }
    }
}

/// March the seam and decide how the corner closes.
///
/// `scale` is the model scale for the tolerance bars; `sharp` the vertex's
/// unselected third edge.  `fit_tolerance` is what the seam's and the
/// connector's fits are held to against their carriers (the kernel's
/// `intersection_fit`): each climbs [`fit_on_ladder`] and refuses by name at
/// its top.
pub(super) fn solve_miter(
    stripes: [&MiterStripe<'_>; 2],
    radius: f64,
    chamfer: bool,
    sharp: &EdgeRecord,
    scale: f64,
    fit_tolerance: f64,
    consumed_band: f64,
    // The exit-on-the-sharp-edge bar that makes the closure symmetric, when
    // the caller knows the two rails meet the sharp edge apart (a creased
    // seam); `None` is the default 1e-6 relative bar.
    symmetric_bar_override: Option<f64>,
) -> Result<MiterClosure, KernelRefusal> {
    let solve_ordered = |curved_crossings: bool, shallow_retry: bool| {
        solve_miter_ordered(
            stripes,
            radius,
            chamfer,
            sharp,
            scale,
            fit_tolerance,
            consumed_band,
            symmetric_bar_override,
            curved_crossings,
            shallow_retry,
        )
    };
    let solve = |curved_crossings: bool| solve_ordered(curved_crossings, false);
    // Two stripes that leave the corner nearly end to end (a rim rolled across
    // a shallow crease of its side) meet in a seam across the strips; marched
    // in the row parameter from the shared rail, the march can take the other
    // branch of the tube intersection through the corner ball's contact (the
    // long one where the stripes overlap) and lose the shared rail there, or
    // run on to an exit its connector cannot close. A refused corner whose
    // stripes leave it end to end is re-marched across the strips
    // (`BREP_BLEND_SHALLOW_MITER`); a re-march that also fails, or a corner
    // that is not end to end, keeps the first refusal.
    let first_try = match solve(false) {
        // Any refusal of the row-parameter march: on the wrong branch it may
        // also run on to a seam whose connector cannot reach the sharp edge.
        Err(refusal) if shallow_miter_on() => {
            match solve_ordered(false, true) {
                Ok(closure) => {
                    super::record_count("count.miter.shallow", 1);
                    Ok(closure)
                }
                Err(second) => {
                    if brep_geometry::env_read::var("BREP_DEBUG_NETWORK").is_ok() {
                        eprintln!("shallow miter re-march refused: {}", second.message);
                    }
                    Err(refusal)
                }
            }
        }
        other => other,
    };
    match first_try {
        // A reported model (2026-11-07): a curved canal pair whose
        // sections cross the sibling canal TWICE. The far rail meets the
        // sibling on the other branch while the seam continued from the
        // shared rail is still well inside the strip (fraction 0.76 at the
        // reported corner); the curved march took that far-rail crossing as
        // the seam's exit, the exit point jumped across to the other branch
        // and the fit bowed 1.9e-4 over the last span on every rung. Only a
        // seam refused for leaving its carriers is re-marched with the
        // two-crossing ordering; a re-march that also fails keeps the first
        // refusal, so every corner that builds today is untouched.
        Err(refusal) if is_marched_fit_off_carriers(&refusal) && miter_curved_crossings_on() => {
            match solve(true) {
                Ok(closure) => {
                    if brep_geometry::env_read::var("BREP_DEBUG_NETWORK").is_ok() {
                        eprintln!("miter: {refusal}; re-marched with the two-crossing ordering and built");
                    }
                    super::record_count("count.miter.curved_crossings", 1);
                    Ok(closure)
                }
                // The re-march followed the seam to the sibling's far rail
                // and found it FOLDS there in this stripe's sections (two
                // concave pads over a sharp edge on a curved shared face: the
                // far-rail crossing the first march took for the exit is the
                // other branch, a hair before the fold). That is the corner's
                // true reading, and the caller marches such a seam on the
                // other stripe, so it is the refusal reported (reported
                // 2026-11-16: the first refusal kept the corner from that
                // swap and the chain did not build).
                Err(second) if is_miter_seam_fold(&second) => {
                    if brep_geometry::env_read::var("BREP_DEBUG_NETWORK").is_ok() {
                        eprintln!("miter: {refusal}; the two-crossing re-march reads a fold: {second}");
                    }
                    Err(second)
                }
                Err(second) => {
                    if brep_geometry::env_read::var("BREP_DEBUG_NETWORK").is_ok() {
                        eprintln!("miter: the two-crossing re-march refused too: {second}");
                    }
                    Err(refusal)
                }
            }
        }
        other => other,
    }
}

/// `BREP_BLEND_MITER_CURVED_CROSSINGS=0`/`off` keeps a curved canal pair's
/// seam on the first far-rail crossing even when its fit leaves its carriers
/// (the refusal before 2026-11-07); on (the default) such a seam is
/// re-marched with the two-crossing ordering straight canals always use.
const MITER_CURVED_CROSSINGS_DEFAULT: bool = true;

fn miter_curved_crossings_on() -> bool {
    switch!(live "BREP_BLEND_MITER_CURVED_CROSSINGS", MITER_CURVED_CROSSINGS_DEFAULT)
}


/// [`solve_miter`] with the section-crossing ordering chosen: `curved_crossings`
/// applies the two-crossing ordering of two straight canals to any canal pair.
#[allow(clippy::too_many_arguments)]
fn solve_miter_ordered(
    stripes: [&MiterStripe<'_>; 2],
    radius: f64,
    chamfer: bool,
    sharp: &EdgeRecord,
    scale: f64,
    fit_tolerance: f64,
    consumed_band: f64,
    symmetric_bar_override: Option<f64>,
    curved_crossings: bool,
    shallow_retry: bool,
) -> Result<MiterClosure, KernelRefusal> {
    let [first, second] = stripes;
    // The bar the EXIT is bisected to, and the exit is an endpoint of the
    // fitted seam, so its error does not stay local — it tilts the whole curve
    // away from every sample between it and P.  Both levels are smooth with an
    // O(1) gradient in the row parameter, so the root is there to be had at the
    // parameter's own resolution, and it is worth having: at the old
    // `1e-11·(1 + scale)` the tilt left a seam that is exactly straight sitting
    // 4.5e-11 off its own chord, which is enough for `fit_marched` to miss that
    // it is a line.  A row parameter is a PARAMETER; the bar does not scale
    // with the model.
    let bar = 1e-14;
    let center_second = second.center()?;
    // Two straight canals can have two section crossings on an oblique
    // miter. Curved spines can turn their section branch around; retain their
    // existing exit march rather than applying the straight-canal ordering.
    let straight_bar = MARCH_STRAIGHT * (1.0 + scale);
    let two_straight_canals = !chamfer
        && first.center()?.straight_segment(straight_bar).is_some()
        && center_second.straight_segment(straight_bar).is_some();
    // The two-crossing ordering: always for two straight canals, and for a
    // curved pair when `solve_miter` re-marches a seam that left its carriers.
    let two_crossings = two_straight_canals || (curved_crossings && !chamfer);
    // Distance-to-the-sibling's-spine level: zero where a point of stripe 0
    // lies on stripe 1.  A CHAMFER's wall is the chord ruling INSIDE that
    // canal, not the canal, so the level asks the same question of the right
    // surface (§6.11) — see `bevel_level`.
    let sibling_level = |point: Vec3| -> Result<f64, KernelRefusal> {
        if chamfer {
            return bevel_level(second, point, scale);
        }
        if second.tapered {
            return wall_level(second, point);
        }
        Ok(canal_distance(center_second, point)? - second.radius)
    };
    let level = |u: f64, fraction: f64| -> Result<f64, KernelRefusal> {
        sibling_level(first.point(u, fraction)?)
    };
    // Where a point lands on the second stripe, as (u, fraction from the
    // shared rail, how far the projection had to clamp to get there).  A seam
    // point is ON stripe 1's canal by construction, so a non-zero distance is
    // the strip's own boundary: the point has run PAST a rail and the
    // projection clamped it back onto one.
    let on_second = |point: Vec3| -> Result<([f64; 2], f64, f64), KernelRefusal> {
        let projection = crate::project_point_to_surface(&second.rows.surface, point).or_refuse(KernelStage::Refine, "project_point_to_surface")?;
        Ok((
            [projection.u, projection.v],
            second.fraction_of_z(projection.v),
            projection.distance,
        ))
    };
    // The seam's samples on the second stripe are its pcurve there, ONE branch
    // of that surface from the ball's own station outward: each continues from
    // the previous sample's foot. `on_second` stays the nearest-point question,
    // because the exit measure below is a level, not a sample.
    let sample_second = |point: Vec3, seed: [f64; 2]| -> Result<[f64; 2], KernelRefusal> {
        let projection =
            crate::projection::project_point_to_surface_from_seed(&second.rows.surface, point, seed).or_refuse(KernelStage::Refine, "project_point_to_surface_from_seed")?;
        Ok([projection.u, projection.v])
    };
    // Signed measure of stripe 1's far rail: negative while the seam is still
    // on the strip, zero on the rail, positive once it has run off.  The
    // fraction alone cannot say — it CLAMPS at 1 — so past the rail the
    // measure is the distance the projection clamped by.
    let past_second = |point: Vec3| -> Result<f64, KernelRefusal> {
        let (_, fraction, distance) = on_second(point)?;
        Ok(if fraction < 1.0 { fraction - 1.0 } else { distance })
    };

    let u_start = first.u_ball;
    let u_end = first.u_limit();
    let span = u_end - u_start;
    if !(span.abs() > 1e-9) {
        return Err(KernelRefusal::internal(KernelStage::Refine, "miter_vertex_station", "miter: the ball station sits at the vertex end of the rows"));
    }
    let du = span / SEAM_STEPS as f64;

    let mut points = vec![first.point(u_start, 0.0)?];
    let mut uv_first = vec![[u_start, first.z(0.0)]];
    let mut uv_second = vec![[second.u_ball, second.z(0.0)]];

    // One station of the seam: its first crossing from the shared rail, or
    // `None` when no interior crossing remains in this section.
    let station = |u: f64| -> Result<Option<(f64, Vec3)>, KernelRefusal> {
        // The corner ball's contact is the seam's known starting point,
        // where both walls are tangent and the shared-rail level is zero.
        // A shallow corner can leave a strip in the very first march step;
        // exit bisection then evaluates this endpoint before any interior
        // sample exists. Do not classify that tangency as rail re-entry.
        if u == u_start {
            return Ok(Some((0.0, first.point(u_start, 0.0)?)));
        }
        let at_far = level(u, 1.0)?;
        if at_far >= 0.0 && !two_crossings {
            return Ok(None);
        }
        let at_near = level(u, 0.0)?;
        if at_near <= 0.0 {
            return Err(KernelRefusal::unsupported(KernelStage::Refine, "miter_rail_reentry", "miter: the shared rail re-enters the sibling blend"));
        }
        let mut far = 1.0;
        if at_far >= 0.0 {
            // An oblique miter can cross the sibling canal twice within
            // this section. The far rail then leaves the canal while the
            // seam continued from the shared rail is still inside the strip.
            // Bracket that first crossing instead of jumping to the other
            // branch's far-rail exit.
            let mut best = (0usize, at_near);
            for step in 1..=16 {
                let value = level(u, step as f64 / 16.0)?;
                if value < best.1 {
                    best = (step, value);
                }
            }
            let mut low = best.0.saturating_sub(1) as f64 / 16.0;
            let mut high = (best.0 + 1).min(16) as f64 / 16.0;
            for _ in 0..48 {
                let a = low + (high - low) / 3.0;
                let b = high - (high - low) / 3.0;
                if level(u, a)? < level(u, b)? {
                    high = b;
                } else {
                    low = a;
                }
            }
            far = 0.5 * (low + high);
            if level(u, far)? >= 0.0 {
                return Ok(None);
            }
        }
        let fraction = bisect(0.0, far, at_near, &mut |f| level(u, f), 1e-13)?;
        Ok(Some((fraction, first.point(u, fraction)?)))
    };
    // The seam's own point at `u`, or — once stripe 0 has been left — the far
    // rail point the seam ran out through, so both exit measures stay defined
    // (and continuous) across each other's crossing.
    let seam_point = |u: f64| -> Result<Vec3, KernelRefusal> {
        Ok(match station(u)? {
            Some((_, point)) => point,
            None => first.point(u, 1.0)?,
        })
    };

    // The shallow re-march (`BREP_BLEND_SHALLOW_MITER`): the seam across the
    // strips, marched in the section fraction, each station the row parameter
    // where stripe 0's section point meets the sibling's canal, searched out
    // from the previous one (the first from the corner ball's own station).
    let shallow = shallow_retry && !chamfer && !second.tapered && {
        let d0 = first.center()?.derivatives(first.u_ball, 1).or_refuse(KernelStage::Refine, "derivatives")?[1].normalized().or_refuse(KernelStage::Refine, "normalized")?;
        let d1 = center_second.derivatives(second.u_ball, 1).or_refuse(KernelStage::Refine, "derivatives")?[1].normalized().or_refuse(KernelStage::Refine, "normalized")?;
        d0.dot(d1).abs() > SHALLOW_MITER_TURN.cos()
    };
    if shallow_retry && !shallow {
        return Err(KernelRefusal::unsupported(KernelStage::Refine, "shallow_miter_turn", "miter: the stripes do not leave the corner end to end"));
    }
    let (leaves_first, u_exit, exit_point, exit_uv_first, resample) = if shallow {
        let [d0, d1] = first.rows.u_domain;
        let h = span.abs() / 2048.0;
        let level = &level;
        let sample_second = &sample_second;
        let past_second = &past_second;
        let root_u = move |fraction: f64, guess: f64| -> Result<Option<f64>, KernelRefusal> {
            let g = level(guess, fraction)?;
            if g == 0.0 {
                return Ok(Some(guess));
            }
            // The NEAREST sign change, searched out both ways at once, so that
            // consecutive stations stay on one branch of the seam.
            let mut sides = [(guess, g, true), (guess, g, true)];
            for k in 1..=4096 {
                for (side, direction) in [(0usize, 1.0), (1usize, -1.0)] {
                    let (previous, g_previous, open) = sides[side];
                    if !open {
                        continue;
                    }
                    let u = guess + direction * h * k as f64;
                    if u < d0 || u > d1 {
                        sides[side].2 = false;
                        continue;
                    }
                    let value = level(u, fraction)?;
                    if (value > 0.0) != (g_previous > 0.0) {
                        return Ok(Some(bisect(previous, u, g_previous, &mut |x| level(x, fraction), 1e-14)?));
                    }
                    sides[side] = (u, value, true);
                }
                if !sides[0].2 && !sides[1].2 {
                    break;
                }
            }
            Ok(None)
        };
        let lost = || KernelRefusal::unsupported(KernelStage::Refine, "shallow_miter_seam", "miter: the shallow seam leaves the sibling's canal");
        let mut previous = (0.0, u_start);
        let mut exit: Option<(usize, f64, f64)> = None;
        for step in 1..=SEAM_STEPS {
            let fraction = step as f64 / SEAM_STEPS as f64;
            let u = root_u(fraction, previous.1)?.ok_or_else(lost)?;
            let point = first.point(u, fraction)?;
            if past_second(point)? >= 0.0 {
                let mut guess = previous.1;
                let mut predicate = |f: f64| -> Result<f64, KernelRefusal> {
                    let u = root_u(f, guess)?.ok_or_else(lost)?;
                    guess = u;
                    past_second(first.point(u, f)?)
                };
                let f_low = predicate(previous.0)?;
                let f_exit = bisect(previous.0, fraction, f_low, &mut predicate, 1e-13)?;
                let u = root_u(f_exit, previous.1)?.ok_or_else(lost)?;
                exit = Some((1, f_exit, u));
                break;
            }
            previous = (fraction, u);
        }
        let (leaves, f_exit, u_exit) = exit.unwrap_or((0, 1.0, previous.1));
        let exit_point = first.point(u_exit, f_exit)?;
        if brep_geometry::env_read::var("BREP_DEBUG_NETWORK").is_ok() {
            let to_sharp = crate::project_point_to_curve(&sharp.curve, exit_point).map_or(f64::NAN, |foot| foot.distance);
            eprintln!("shallow miter: seam across the strips from u {u_start:.9} to {u_exit:.9}, leaves stripe {leaves} at fraction {f_exit:.6}; exit {exit_point:?} {to_sharp:.3e} off the sharp edge");
        }
        let resample = move |rung: usize| -> Result<MarchedCurve, KernelRefusal> {
            let samples = SEAM_SAMPLES << rung;
            let mut points = vec![first.point(u_start, 0.0)?];
            let mut uv_first = vec![[u_start, first.z(0.0)]];
            let mut uv_second = vec![[second.u_ball, second.z(0.0)]];
            let mut guess = u_start;
            for step in 1..samples {
                let fraction = f_exit * seam_spacing(step, samples);
                let u = root_u(fraction, guess)?.ok_or_else(lost)?;
                guess = u;
                let point = first.point(u, fraction)?;
                let uv2 = sample_second(point, *uv_second.last().expect("a seeded sample"))?;
                points.push(point);
                uv_first.push([u, first.z(fraction)]);
                uv_second.push(uv2);
            }
            points.push(exit_point);
            uv_first.push([u_exit, first.z(f_exit)]);
            let mut exit_uv = sample_second(exit_point, *uv_second.last().expect("a seeded sample"))?;
            if leaves == 1 {
                exit_uv[1] = second.z(1.0);
            }
            uv_second.push(exit_uv);
            Ok(MarchedCurve { points, uv_first, uv_second })
        };
        (leaves, u_exit, exit_point, [u_exit, first.z(f_exit)], Box::new(resample) as Box<dyn Fn(usize) -> Result<MarchedCurve, KernelRefusal> + '_>)
    } else {
        // BREP_PROFILE split of one miter: the coarse seam march to the exit,
        // the seam's resample-and-fit ladder, the connector.
        let march_timing = crate::blend::BlendTimer::start("timing.miter.seam_march_ms");
        let mut previous_u = u_start;
        let mut exit: Option<(usize, f64)> = None; // (stripe that exits, u on stripe 0)
        for step in 1..=SEAM_STEPS + 8 {
            let u = u_start + du * step as f64;
            // Past the marched rows: refuse rather than extrapolate.
            if (u - u_end) * span.signum() > du.abs() * 8.0 {
                break;
            }
            let station_here = station(u)?;
            let left_first = station_here.is_none();
            let left_second = past_second(seam_point(u)?)? >= 0.0;
            if brep_geometry::env_read::var("BREP_DEBUG_MITER_MARCH").is_ok() {
                eprintln!("miter march: step {step} u {u:.6} station {:?} left_first {left_first} left_second {left_second}", station_here.map(|(f, _)| f));
            }
            if let (false, false, Some((fraction, point))) = (left_first, left_second, station_here) {
                let uv2 = sample_second(point, uv_second[uv_second.len() - 1])?;
                points.push(point);
                uv_first.push([u, first.z(fraction)]);
                uv_second.push(uv2);
                previous_u = u;
                continue;
            }
            // One or both strips were left inside THIS step — on an asymmetric
            // corner the two rails reach the sharp edge a fraction of a step
            // apart, so whichever was left first is the one the corner closes on.
            // Bisecting only the one the step happened to notice picks the wrong
            // leader and hands the connector a section it has already run past.
            let mut candidates: Vec<(usize, f64)> = Vec::new();
            if left_first {
                let mut predicate =
                    |candidate: f64| -> Result<f64, KernelRefusal> { level(candidate, 1.0) };
                let f_low = predicate(previous_u)?;
                // With two section crossings the other branch may have left
                // this rail earlier. Its level is already positive here and
                // cannot bracket the exit of the seam we are following.
                if !two_crossings {
                    candidates.push((0, bisect(previous_u, u, f_low, &mut predicate, bar)?));
                } else if f_low <= 0.0 {
                    let candidate = bisect(previous_u, u, f_low, &mut predicate, bar)?;
                    // A whole coarse step may contain the far-rail crossing
                    // of the second branch followed by the active seam's exit
                    // on its sibling. Keep this candidate only if the continued
                    // seam actually reaches the far rail at that station.
                    let reaches_rail = match station(candidate)? {
                        Some((_, point)) => {
                            point.sub(first.point(candidate, 1.0)?).length() <= fit_tolerance
                        }
                        None => true,
                    };
                    if reaches_rail {
                        candidates.push((0, candidate));
                    }
                }
            }
            if left_second {
                let mut predicate =
                    |candidate: f64| -> Result<f64, KernelRefusal> { past_second(seam_point(candidate)?) };
                let f_low = predicate(previous_u)?;
                candidates.push((1, bisect(previous_u, u, f_low, &mut predicate, bar)?));
            }
            exit = candidates
                .into_iter()
                .min_by(|a, b| (a.1 - u_start).abs().total_cmp(&(b.1 - u_start).abs()));
            break;
        }
        march_timing.stop();
        let Some((leaves_first, u_exit)) = exit else {
            return Err(
                KernelRefusal::unsupported(KernelStage::Refine, "miter_radius_too_large", "miter: the seam does not leave either blend within the marched rows — the \
                 radius is too large for this corner"),
            );
        };
        // The exit point on stripe 0. Its foot on stripe 1 is continued through
        // the resamples below: at a first-step exit the coarse march's last foot
        // is still the starting tangency, where a direct Newton projection to
        // the exit can stall on the shared rail instead of reaching the far rail.
        if brep_geometry::env_read::var("BREP_DEBUG_NETWORK").is_ok() {
            let near = level(u_exit, 0.0).map_or(f64::NAN, |value| value);
            let far = level(u_exit, 1.0).map_or(f64::NAN, |value| value);
            let past = first.point(u_exit, 1.0).and_then(|point| past_second(point)).map_or(f64::NAN, |value| value);
            let found = station(u_exit).map(|found| found.map(|(fraction, point)| (fraction, past_second(point).map_or(f64::NAN, |value| value))));
            eprintln!(
                "miter exit: leaves {leaves_first} at u {u_exit:.17} (start {u_start:.6}, end {u_end:.6}); levels near {near:.3e} far {far:.3e}; \
                 far rail past stripe 1 {past:.3e}; station {found:?}; fit tolerance {fit_tolerance:.3e}; two straight canals {two_straight_canals}; two crossings {two_crossings}"
            );
        }
        // The exit through stripe 1's far rail stands only where the seam
        // CROSSES that rail: past a crossing the seam goes on in the leader's
        // sections (it has only left the follower). Where it does not, the
        // seam folded back in the leader's sections at the rail — the leader's
        // section is tangent to it there, so whether a station is found at the
        // exit at all is a rounding decision — and it is marched on the other
        // stripe (the caller swaps on `miter_seam_fold`).
        // A seam that reaches the leader's far rail at the same station (its far
        // level within the fit bar there: a symmetric chamfer's corner) leaves
        // both stripes at once — the common exit below, not a fold.
        if leaves_first == 1
            && level(u_exit, 1.0)?.abs() > fit_tolerance
            && matches!(station(u_exit + du / 16.0), Ok(None))
        {
            return Err(KernelRefusal::unsupported(
                KernelStage::Refine,
                MITER_SEAM_FOLD,
                format!("miter: the seam folds in the leader's sections where it meets the follower's far rail (u {u_exit:.12})"),
            ));
        }
        let (exit_point, exit_uv_first) = if leaves_first == 0 {
            let point = first.point(u_exit, 1.0)?;
            (point, [u_exit, first.z(1.0)])
        } else {
            let (fraction, point) = match station(u_exit)? {
                Some(sample) => sample,
                // Both rails can be reached at the same station. Bisection's
                // rounded endpoint may then be on stripe 0's far rail rather
                // than strictly inside it. Keep that common exit only if it
                // still lies on the sibling canal within the seam's fit bar.
                None if level(u_exit, 1.0)?.abs() <= fit_tolerance =>
                    (1.0, first.point(u_exit, 1.0)?),
                None => return Err(KernelRefusal::internal(KernelStage::Refine, "miter_exit_seam", "miter: the exit station lost the seam")),
            };
            (point, [u_exit, first.z(fraction)])
        };
        // The exit is known: resample the seam densely between P and the exit so
        // the fitted edge rides both blends between samples too.  The coarse
        // march above stepped the whole row span and put only a dozen samples on
        // a seam that leaves within a fifth of it; a cubic through those bows
        // ~1e-4 off the cylinders at r = 1.  Sixty-four samples over the seam's
        // own length, crowded toward the exit (`seam_spacing`), bring that to the
        // fit's noise.
        let station = &station;
        let sample_second = &sample_second;
        let resample = move |rung: usize| -> Result<MarchedCurve, KernelRefusal> {
            let samples = SEAM_SAMPLES << rung;
            let mut points = vec![first.point(u_start, 0.0)?];
            let mut uv_first = vec![[u_start, first.z(0.0)]];
            let mut uv_second = vec![[second.u_ball, second.z(0.0)]];
            for step in 1..samples {
                let u = u_start + (u_exit - u_start) * seam_spacing(step, samples);
                let Some((fraction, point)) = station(u)? else {
                    return Err(KernelRefusal::internal(KernelStage::Refine, "miter_seam_resample", "miter: the seam vanished while being resampled"));
                };
                let uv2 = sample_second(point, *uv_second.last().expect("a seeded sample"))?;
                points.push(point);
                uv_first.push([u, first.z(fraction)]);
                uv_second.push(uv2);
            }
            points.push(exit_point);
            uv_first.push(exit_uv_first);
            let mut exit_uv = sample_second(exit_point, *uv_second.last().expect("a seeded sample"))?;
            if leaves_first == 1 {
                exit_uv[1] = second.z(1.0);
            }
            uv_second.push(exit_uv);
            Ok(MarchedCurve {
                points,
                uv_first,
                uv_second,
            })
        };
        (leaves_first, u_exit, exit_point, exit_uv_first, Box::new(resample) as Box<dyn Fn(usize) -> Result<MarchedCurve, KernelRefusal> + '_>)
    };
    // The seam is evaluated on stripe 0's wall and bisected onto stripe 1's
    // level, so those are what its fit is read against.
    let seam_off_carriers = |point: Vec3| -> Result<f64, KernelRefusal> {
        Ok(off_surface(&first.rows.surface, point)?.max(sibling_level(point)?.abs()))
    };
    let seam_timing = crate::blend::BlendTimer::start("timing.miter.seam_fit_ms");
    let (seam, seam_fit) = fit_on_ladder(&resample, "seam", &seam_off_carriers, fit_tolerance)?;
    seam_timing.stop();
    let _connector_timing = crate::blend::BlendTimer::start("timing.miter.connector_ms");
    let exit_uv_second = *seam.uv_second.last().expect("a resampled seam");
    let exit_u_second = exit_uv_second[0];

    check_sharp_extent(sharp, exit_point, consumed_band, radius)?;
    let on_sharp = crate::project_point_to_curve(&sharp.curve, exit_point).or_refuse(KernelStage::Refine, "project_point_to_curve")?;
    let symmetric_bar = symmetric_bar_override.unwrap_or(1e-6 * (1.0 + radius));
    if on_sharp.distance <= symmetric_bar {
        let seam_fit = match exact_plane_seam(first, second, &seam, chamfer, scale) {
            Some(exact) => exact,
            None => seam_fit,
        };
        return Ok(MiterClosure::Symmetric {
            seam,
            seam_fit,
            exit: [u_exit, exit_u_second],
            sharp_parameter: on_sharp.u,
        });
    }

    // Asymmetric: the follower is closed by its section on the leader's
    // other mate face, from the exit point to the sharp edge.
    let (leader, follower) = if leaves_first == 0 {
        (first, second)
    } else {
        (second, first)
    };
    let (follower_uv_at_exit, follower_fraction_at_exit) = if leaves_first == 0 {
        (exit_uv_second, second.fraction_of_z(exit_uv_second[1]))
    } else {
        (exit_uv_first, first.fraction_of_z(exit_uv_first[1]))
    };
    let march = |rung: usize| {
        march_connector(
            follower,
            leader.other_face,
            follower_uv_at_exit[0],
            follower_fraction_at_exit,
            exit_point,
            scale,
            CONNECTOR_STEPS << rung,
            shallow,
        )
    };
    // Evaluated on the follower's wall, bisected onto the leader's other face.
    let connector_off_carriers = |point: Vec3| -> Result<f64, KernelRefusal> {
        Ok(off_surface(&follower.rows.surface, point)?
            .max(off_surface(&leader.other_face.surface, point)?))
    };
    if shallow && !shallow_reach_active() {
        // The connector of a shallow corner runs down a grazing crossing and
        // can outrun the follower's marched rows (their extension is only
        // extrapolated): the network is asked to march them further.
        let [d0, d1] = follower.rows.u_domain;
        let probe = march(0)?;
        if probe.uv_first.iter().any(|uv| uv[0] < d0 || uv[0] > d1) {
            super::network::request_shallow_reach(follower.edge_id, SHALLOW_MITER_REACH);
            return Err(KernelRefusal::unsupported(KernelStage::Refine, "shallow_miter_short_rows", "miter: the shallow corner's connector runs past its follower's marched rows"));
        }
    }
    let (connector, connector_fit) =
        fit_on_ladder(&march, "connector", &connector_off_carriers, fit_tolerance)?;
    let connector_end = *connector
        .points
        .last()
        .ok_or(KernelRefusal::internal(KernelStage::Refine, "miter_connector_samples", "miter: the connector has no samples"))?;
    check_sharp_extent(sharp, connector_end, consumed_band, radius)?;
    let on_sharp = crate::project_point_to_curve(&sharp.curve, connector_end).or_refuse(KernelStage::Refine, "project_point_to_curve")?;
    if on_sharp.distance > 1e-5 * (1.0 + radius) {
        return Err(KernelRefusal::internal(KernelStage::Refine, "miter_connector_end", format!(
            "miter: the connector ends {:.3e} off the sharp edge",
            on_sharp.distance
        )));
    }
    let exit_follower = connector.uv_first.last().map(|uv| uv[0]).unwrap_or(0.0);
    Ok(MiterClosure::Asymmetric {
        seam,
        seam_fit,
        leader: leaves_first,
        // The seam is marched on stripe 0's domain, so `u_exit` is stripe 0's
        // row parameter.  The caller trims the LEADER's rail at this station,
        // and when the leader is stripe 1 that is the exit's parameter on
        // stripe 1's own rows.
        exit_leader: if leaves_first == 0 { u_exit } else { exit_u_second },
        connector_fit,
        exit_follower,
        sharp_parameter: on_sharp.u,
    })
}

/// A corner closing on the continuation of its straight sharp edge has run
/// out of its support faces. Projecting onto the finite curve clamps to its
/// endpoint and used to report this as a generic connector failure, allowing
/// the cutter to replace the miter with flat caps (October 1, r = 1.3 report).
/// Keep the coincidence band used by the network's full-width surgery: a
/// closure at the far vertex is supported; one past it needs new carriers.
///
/// The refusal names the radius that WOULD close on the far vertex. The
/// corner's faces meet at the vertex the sharp edge leaves from, so the whole
/// miter construction there is homogeneous in the blend size about that
/// vertex: the closure's distance from it along a straight sharp edge is
/// proportional to `radius`, and the edge's own length over that distance is
/// the factor the size has to shrink by. Exact for planar carriers (the
/// 2026-10-01 document: 1.3 · 1.129776 / 1.468708 = 1.0, the radius its r = 1
/// sibling builds as the full-width miter); on curved carriers it is the
/// first-order estimate, which is why the message says "about". The same
/// document came back on 2026-10-06 as "fillet not wrapping correctly" with
/// the capped body a build older than this refusal had shipped; a user who
/// reads "reduce the radius" with no figure has only trial and error.
fn check_sharp_extent(
    sharp: &EdgeRecord,
    point: Vec3,
    band: f64,
    radius: f64,
) -> Result<(), KernelRefusal> {
    if sharp.curve.straight_segment(band).is_none() {
        return Ok(());
    }
    // Use the edge's trims, not the underlying curve's potentially larger
    // domain. Measure the overrun in model units, independent of parameters.
    let start = sharp.curve.evaluate(sharp.t0).or_refuse(KernelStage::Refine, "evaluate")?;
    let end = sharp.curve.evaluate(sharp.t1).or_refuse(KernelStage::Refine, "evaluate")?;
    let chord = end.sub(start);
    let length = chord.length();
    if length <= band {
        return Ok(());
    }
    let direction = chord.scale(1.0 / length);
    let offset = point.sub(start);
    let along = offset.dot(direction);
    if offset.sub(direction.scale(along)).length() > band {
        return Ok(()); // Off the line is still a solver/fit failure.
    }
    let overrun = (-along).max(along - length);
    if overrun > band {
        // The closure's distance from the corner vertex is the edge plus the
        // overrun whichever end it ran past; the size that lands it ON the far
        // vertex is the requested size scaled by the edge's share of that.
        let supported = radius * length / (length + overrun);
        return Err(KernelRefusal::unsupported(
            KernelStage::Refine,
            MITER_SUPPORT_OVERRUN_WHAT,
            format!(
                "miter: the corner closure runs {overrun:.6} past sharp edge {} \
                 ({length:.6} long) — the blend has exhausted its support faces and \
                 needs to roll onto neighbouring faces, which this corner construction \
                 does not support; reduce the radius: about {supported:.3} closes on \
                 that edge's far vertex, and anything smaller is the ordinary corner",
                sharp.id
            ),
        ));
    }
    Ok(())
}

const MITER_SUPPORT_OVERRUN_WHAT: &str = "miter_support_overrun";

/// Neither cutter composition nor dropping edges can close this corner with
/// the requested carriers and radius. Preserve the named geometry limit.
pub fn is_miter_support_overrun(refusal: &KernelRefusal) -> bool {
    matches!(&refusal.class, RefusalClass::UnsupportedGeometry { what } if what == MITER_SUPPORT_OVERRUN_WHAT)
}

/// Connector steps from the seam's exit to the sharp edge, on the ladder's
/// first rung; each later rung doubles them.
const CONNECTOR_STEPS: usize = 24;

/// The follower's section by `face`, from `(u0, fraction0)` (the seam's exit,
/// already on the face) to the follower's other rail.  Parameterised by the
/// section fraction, solving the station parameter at each — the section by
/// a face through the vertex is close to one station of the follower, so the
/// station parameter is the unknown, not the fraction.
fn march_connector(
    follower: &MiterStripe<'_>,
    face: &FaceRecord,
    u0: f64,
    fraction0: f64,
    start: Vec3,
    scale: f64,
    steps: usize,
    // The shallow re-march's connector grazes the face (the crease's few
    // degrees): its level is read from the previous sample's foot, so a
    // projection jumping basins cannot fake a crossing.
    seeded: bool,
) -> Result<MarchedCurve, KernelRefusal> {
    // `bisect` below converges an interval of the follower's ROW PARAMETER `u`,
    // and `station_parameters` normalises that parameter to [0, 1] (chord length
    // over the mean support polyline). So `u` is dimensionless and does not grow
    // with the model, while `scale` is `march_model_scale` — a LENGTH. Comparing
    // one against the other is dimensionally inconsistent, and it was inconsistent
    // in the expensive direction: the position the crossing lands on is off by
    // roughly `bar * |dP/du|`, and `|dP/du|` is itself about the row's arc length,
    // so multiplying by the scale made the positional error grow as the SQUARE of
    // model size — about 1e-9 on a 10 mm model and 1e-5 on a metre.
    //
    // Dividing is what turns a length tolerance into the equivalent parameter
    // tolerance, which makes the positional error scale-invariant at ~1e-11
    // instead. The floor keeps a very large model from spending all 80 bisection
    // steps chasing a bar below what f64 can resolve on a [0, 1] interval.
    //
    // The three sibling bars are NOT this defect and are deliberately untouched:
    // `stations.rs` (both) and `corner/ball.rs` compare a RESIDUAL whose every
    // component is a length — point-to-point mismatches, and a displacement
    // dotted with a NORMALISED section tangent — so scaling those by model size
    // is a relative tolerance and correct.
    let bar = (1e-11 / (1.0 + scale)).max(1e-15);
    let seed_cell = std::cell::Cell::new(None::<[f64; 2]>);
    let signed_distance = |point: Vec3| -> Result<f64, KernelRefusal> {
        let projection = match seed_cell.get().filter(|_| seeded) {
            Some(seed) => crate::projection::project_point_to_surface_from_seed(&face.surface, point, seed).or_refuse(KernelStage::Refine, "project_point_to_surface_from_seed")?,
            None => crate::project_point_to_surface(&face.surface, point).or_refuse(KernelStage::Refine, "project_point_to_surface")?,
        };
        let normal = raw_normal(&face.surface, projection.u, projection.v)?;
        Ok(point.sub(projection.point).dot(normal))
    };
    // Bracket the station parameter around the exit, on the side of the
    // marched rows that reaches the vertex.
    let u_end = follower.u_limit();
    let mut points = vec![start];
    let mut uv_follower = vec![[u0, follower.z(fraction0)]];
    let first_projection = crate::project_point_to_surface(&face.surface, start).or_refuse(KernelStage::Refine, "project_point_to_surface")?;
    let mut uv_face = vec![[first_projection.u, first_projection.v]];
    let mut previous_u = u0;
    for step in 1..=steps {
        seed_cell.set(uv_face.last().copied());
        let fraction = fraction0 + (1.0 - fraction0) * step as f64 / steps as f64;
        // Signed distance to the face along the station parameter at this
        // fraction; bracket from the previous station toward the row end and
        // back, whichever side changes sign.
        let mut g = |u: f64| -> Result<f64, KernelRefusal> {
            signed_distance(follower.point(u, fraction)?)
        };
        let g_prev = g(previous_u)?;
        let reach = (u_end - previous_u).abs().max(1e-9);
        let mut found = None;
        // A face that holds one whole section of the follower (a plane
        // through the axis its sections turn about: a pad round a cylinder
        // closed by the plane wall of the pad it meets) puts every connector
        // sample at the SAME station. The level there is rounding noise of
        // either sign, so there is no crossing to bracket near it, and
        // widening one way first used to run eight doublings out over the
        // extrapolated rows and bisect a sign change far off the model
        // (reported 2026-11-16: a connector 30 units long on a
        // 10 unit part). The previous station is kept while it is on the
        // face, and a bracket is the NEAREST sign change, either way.
        let on_face = g_prev.abs() <= 1e-12 * (1.0 + scale);
        if !on_face {
            let toward = (u_end - previous_u).signum();
            let mut width = reach * 0.05;
            'widen: for _ in 0..8 {
                for direction in [toward, -toward] {
                    let candidate = previous_u + direction * width;
                    let g_candidate = g(candidate)?;
                    if (g_candidate > 0.0) != (g_prev > 0.0) {
                        let (low, high, f_low) = if candidate > previous_u {
                            (previous_u, candidate, g_prev)
                        } else {
                            (candidate, previous_u, g_candidate)
                        };
                        found = Some(bisect(low, high, f_low, &mut g, bar)?);
                        break 'widen;
                    }
                }
                width *= 2.0;
            }
        }
        let u = match found {
            Some(u) => u,
            None if on_face || g_prev.abs() <= 1e-9 * (1.0 + scale) => previous_u,
            None => {
                return Err(KernelRefusal::internal(KernelStage::Refine, "miter_connector_face", "miter: the connector left the face without crossing it"))
            }
        };
        let point = follower.point(u, fraction)?;
        if seeded && brep_geometry::env_read::var("BREP_DEBUG_MITER_MARCH").is_ok() {
            let global = off_surface(&face.surface, point).unwrap_or(f64::NAN);
            eprintln!("connector step {step}: fraction {fraction:.6} u {u:.9} found {} level {:.3e} global off {global:.3e} point {point:?}", found.is_some(), g(u).unwrap_or(f64::NAN));
        }
        // The connector's pcurve on the face is ONE branch: each sample
        // continues from the previous sample's foot.
        let seed = *uv_face.last().ok_or(KernelRefusal::internal(KernelStage::Refine, "miter_connector_samples", "miter: the connector has no face sample"))?;
        let projection =
            crate::projection::project_point_to_surface_from_seed(&face.surface, point, seed).or_refuse(KernelStage::Refine, "project_point_to_surface_from_seed")?;
        points.push(point);
        uv_follower.push([u, follower.z(fraction)]);
        uv_face.push([projection.u, projection.v]);
        previous_u = u;
    }
    Ok(MarchedCurve {
        points,
        uv_first: uv_follower,
        uv_second: uv_face,
    })
}

/// The band a marched curve's samples must sit inside the straight line
/// between its ends — at their own chord-length parameters — to BE that line.
///
/// It is the march's own arithmetic, not a shape allowance: each sample is
/// placed by a bisection that stops at `1e-13` of the section's width, so a
/// sample of a genuinely straight seam sits that far off the line and no
/// further, while a seam with any curvature to it bows orders of magnitude
/// more.  `BREP_DEBUG_NETWORK` prints the measured deviation of every marched
/// curve so the band can be read against the real numbers.
///
/// # What this band now decides, and what it was derived against
///
/// Its derivation above is BISECTION NOISE — "the march's own arithmetic". That
/// was the whole story while `march_connector`'s own bar was
/// `1e-11 * (1.0 + scale)`, which scaled a NORMALISED row parameter by model
/// size and left every connector sitting orders over this band on noise alone:
/// the groove rim's read 3.592e-9 against a 1.791e-11 bar, 200x over, and no
/// connector could come near collapsing. Inverting that bar (see the comment at
/// the head of `march_connector`) drops the same connector to 3.514e-12, 5.1x
/// UNDER. So this band's job changed with it: it used to separate "straight"
/// from "noisy samples", and it now separates "straight" from "genuinely curved
/// by a few times 1e-11" — a finer judgement than the number was chosen for.
///
/// Surveyed over `cargo test --test all` under `BREP_DEBUG_NETWORK` at the
/// commit that inverted that bar: 72 marched curves, 20 distinct shapes.
///
/// ```text
/// no collapse (some deviation over its bar)   59   closest 8.05e+08x OVER
/// collapses (worst deviation < bar/3)         13   closest 0.1962 of its bar
/// all three under, worst within 3x of bar      0
/// ```
///
/// About nine orders of empty parameter space between the two populations, so
/// nothing in that suite is a judgement call. That is evidence the band
/// separates cleanly in practice; it is not the reason the band is safe.
///
/// # Why a near-miss does not matter, and what actually constrains this
///
/// It is tempting to read "a curve that only just fits under the band" as the
/// dangerous case. It is not. `line_deviation` maxes over the SAMPLES at their
/// own chord-length parameters, so all-three-under says the sampled polyline
/// lies within `bar` of the chord — and replacing it with that chord therefore
/// moves nothing by more than `bar` itself, `1e-11·(1 + extent)`, about 1.1e-10
/// on a 10 mm model against the 1e-7 the kernel treats as linear. A curve at
/// 0.9 of the band and one at 0.001 of it are both discarded at a magnitude
/// nothing downstream can see, so "genuinely curved or merely noisy" has no
/// consequence here.
///
/// Which tolerance, though, decides whether that margin is constant — and the
/// 1e-7 above is the kernel's STRICTEST, not the one that adjudicates this
/// property. Against `model` alone the margin does shrink with size: 909x on a
/// 10 mm part, 10x at a metre, and exactly 1x at a ten-metre extent. But what
/// actually tests an edge's curve against its pcurve — the thing this collapse
/// changes — is `KernelTolerances::pcurve_acceptance`, which is
/// `max(pcurve_consistency, 0.025 · model diagonal)` and so scales WITH the
/// model. Both sides then grow together and the margin is AT LEAST about 2.5e9
/// at every size: 1.1e-10 against 0.25 on a 10 mm part, 1.0e-7 against 250 at
/// ten metres. There is no crossover against the comparand that matters.
///
/// At least, not exactly, and the gap is in the reader's favour: this band
/// scales with the CURVE's own chord (`extent` is `last - first` of its
/// samples) while the limit scales with the MODEL's diagonal. Those are equal
/// only for a curve spanning the whole model, which is the worst case and the
/// one these figures assume. A miter seam or connector is a blend-sized feature
/// on a part-sized model, so its extent is orders below the diagonal and the
/// real margin is larger still.
///
/// Quote the figures and the comparand, never an order count: the count hides
/// the model size, and a bare crossover hides which tolerance it crossed. Both
/// read as facts about the collapse when they are facts about a comparison. The band's JOB changed when `march_connector`'s bar was
/// inverted; its SAFETY never depended on that.
///
/// What the safety does depend on is the PAIR (band, sample count), because the
/// bound above holds only at the samples. Re-derive this if the band is ever
/// LOOSENED, or if `SEAM_SAMPLES` (64) or `CONNECTOR_STEPS` (24) is ever cut far
/// enough that a smooth curve could bow between samples by more than the band.
/// Neither is a free parameter once the other is fixed.
const MARCH_STRAIGHT: f64 = 1e-11;

/// How far `points` sit from the straight line between their ends, measured at
/// their own `parameters` — so this answers both questions the collapse below
/// needs: whether the samples are COLLINEAR, and whether the chord-length
/// parameterisation is already the line's own affine one.
fn line_deviation(points: &[Vec3], parameters: &[f64]) -> f64 {
    let (Some(first), Some(last)) = (points.first(), points.last()) else {
        return f64::INFINITY;
    };
    let travel = last.sub(*first);
    points
        .iter()
        .zip(parameters)
        .fold(0.0f64, |worst, (point, parameter)| {
            worst.max(point.sub(first.add(travel.scale(*parameter))).length())
        })
}

/// The refusal [`fit_marched`] answers with when the curve it fitted leaves the
/// surfaces it was marched on.
pub const MARCHED_FIT_OFF_CARRIERS: &str = "miter: a marched curve's fit leaves its carriers";

/// The slug of that refusal (`NonConvergence`).
pub const MARCHED_FIT_OFF_CARRIERS_WHAT: &str = "marched_fit_off_carriers";

/// Is this the refusal of a marched fit that leaves its carriers ([`MARCHED_FIT_OFF_CARRIERS`])?
/// Read off the class and its slug, which the mint site and this check share.
pub fn is_marched_fit_off_carriers(refusal: &KernelRefusal) -> bool {
    matches!(&refusal.class, RefusalClass::NonConvergence { what } if what == MARCHED_FIT_OFF_CARRIERS_WHAT)
}

/// Fit a marched curve and its two images with ONE chord-length
/// parameterisation, so the pcurves reproduce the 3D curve parameter for
/// parameter.  Returns (curve, first image, second image).
///
/// # The fit is measured, between its samples, against its carriers
///
/// An interpolant passes through its samples, so the samples cannot say
/// whether the curve between them is the marched curve.  `off_carriers` is the
/// march's own witness — how far a point lies from the two surfaces the curve
/// was solved on — and the returned 3D curve is read by it at 0.25, 0.5 and
/// 0.75 of every span between samples, the fit record's between-station
/// sampling.  Against the carriers, not the sample polyline: a seam's chord
/// sags off its own curve by more than any fit tolerance (2.8e-3 over the last
/// span of a 64-sample seam at r = 0.5), and a fit that is right between its
/// samples leaves the polyline by exactly that.  A curve further off its
/// carriers than `tolerance` is refused by name with the number
/// ([`MARCHED_FIT_OFF_CARRIERS`]); `what` names the curve.
///
/// Measured on the 2026-09-15 notched-cap report: an asymmetric
/// miter's connector had no section left to cross and marched one chord of
/// 1.444e-5 and then 23 of 1.19e-12, so 24 of its 25 chord-length parameters
/// sat within 1.9e-6 of 1.  The interpolant passed through every sample to
/// 4e-15, stood 38 units off them at the first span's middle with poles 102
/// units out, and nothing noticed until the network's acceptance read the
/// edge 44 units off its pcurve.
///
/// A STRAIGHT marched curve is returned as the line it is rather than fitted.
/// A chamfer miter on planar supports has an exactly straight seam — the two
/// bevel planes meet in a line — and interpolating the 64 resamples of it
/// spends 65 control points saying so, less accurately than the two a line
/// needs.  The collapse is all-or-nothing across the 3D curve and both images
/// because they share one parameterisation: a line's is affine in the
/// chord-length parameter, which is exactly what `line_deviation` measures.
pub fn fit_marched(
    curve: &MarchedCurve,
    what: &str,
    off_carriers: &dyn Fn(Vec3) -> Result<f64, KernelRefusal>,
    tolerance: f64,
) -> Result<(crate::NurbsCurve, crate::NurbsCurve, crate::NurbsCurve), KernelRefusal> {
    use crate::Vec4;
    let count = curve.points.len();
    if count < 2 {
        return Err(KernelRefusal::internal(KernelStage::Refine, "marched_samples", "miter: a marched curve needs at least two samples"));
    }
    let mut parameters = Vec::with_capacity(count);
    let mut accumulated = 0.0;
    parameters.push(0.0);
    for pair in curve.points.windows(2) {
        accumulated += pair[1].sub(pair[0]).length();
        parameters.push(accumulated);
    }
    let total = accumulated.max(1e-12);
    for parameter in &mut parameters {
        *parameter /= total;
    }
    let degree = FIT_DEGREE.min(count - 1);
    let flatten = |samples: &[[f64; 2]]| {
        samples
            .iter()
            .map(|uv| Vec3::new(uv[0], uv[1], 0.0))
            .collect::<Vec<_>>()
    };
    let as_points = |samples: &[Vec3]| {
        samples
            .iter()
            .map(|point| Vec4::from_point(*point, 1.0))
            .collect::<Vec<_>>()
    };
    let first_image = flatten(&curve.uv_first);
    let second_image = flatten(&curve.uv_second);
    let extent = |points: &[Vec3]| {
        let (Some(first), Some(last)) = (points.first(), points.last()) else {
            return 0.0;
        };
        last.sub(*first).length()
    };
    let straight: Vec<(f64, f64)> = [&curve.points[..], &first_image[..], &second_image[..]]
        .into_iter()
        .map(|points| {
            (
                line_deviation(points, &parameters),
                MARCH_STRAIGHT * (1.0 + extent(points)),
            )
        })
        .collect();
    if brep_geometry::env_read::var("BREP_DEBUG_NETWORK").is_ok() {
        eprintln!(
            "marched curve: {count} samples, off its own chord 3d {:.3e} / first {:.3e} / \
             second {:.3e} (bars {:.3e} / {:.3e} / {:.3e})",
            straight[0].0, straight[1].0, straight[2].0,
            straight[0].1, straight[1].1, straight[2].1,
        );
    }
    let fitted = if straight.iter().all(|(deviation, bar)| deviation <= bar) {
        let line = |points: &[Vec3]| -> Result<crate::NurbsCurve, KernelRefusal> {
            crate::make_line(points[0], points[count - 1]).or_refuse(KernelStage::Refine, "make_line")
        };
        (
            line(&curve.points)?,
            line(&first_image)?,
            line(&second_image)?,
        )
    } else {
        (
            crate::fit::interpolate_homogeneous(&as_points(&curve.points), degree, &parameters).or_refuse(KernelStage::Refine, "interpolate_homogeneous")?,
            crate::fit::interpolate_homogeneous(&as_points(&first_image), degree, &parameters).or_refuse(KernelStage::Refine, "interpolate_homogeneous")?,
            crate::fit::interpolate_homogeneous(&as_points(&second_image), degree, &parameters).or_refuse(KernelStage::Refine, "interpolate_homogeneous")?,
        )
    };
    // A NaN reading is the worst there is, and stays so.
    let worse = |worst: f64, off: f64| !worst.is_nan() && (off.is_nan() || off > worst);
    let mut worst = 0.0f64;
    let mut worst_span = 0;
    for (span, pair) in parameters.windows(2).enumerate() {
        for fraction in [0.25, 0.5, 0.75] {
            let off = off_carriers(fitted.0.evaluate(pair[0] + (pair[1] - pair[0]) * fraction).or_refuse(KernelStage::Refine, "evaluate")?)?;
            if worse(worst, off) {
                (worst, worst_span) = (off, span);
            }
        }
    }
    // The samples' own reading is for the refusal and the debug line only.
    let debug = brep_geometry::env_read::var("BREP_DEBUG_NETWORK").is_ok();
    let mut at_samples = f64::NAN;
    if debug || !(worst <= tolerance) {
        at_samples = 0.0;
        for point in &curve.points {
            let off = off_carriers(*point)?;
            if worse(at_samples, off) {
                at_samples = off;
            }
        }
    }
    if debug {
        eprintln!(
            "marched {what} [{}]: {count} samples, fit off its carriers {worst:.3e} between them \
             (span {worst_span}), {at_samples:.3e} at them, tolerance {tolerance:.3e}",
            std::thread::current().name().unwrap_or("main"),
        );
    }
    if !(worst <= tolerance) {
        return Err(KernelRefusal::non_convergence(KernelStage::Refine, MARCHED_FIT_OFF_CARRIERS_WHAT, format!(
            "{MARCHED_FIT_OFF_CARRIERS}: the {what}'s fit stands {worst:.3e} off them between its \
             {count} samples (span {worst_span}; the samples themselves {at_samples:.3e}), over the \
             fit tolerance {tolerance:.3e}"
        )));
    }
    Ok(fitted)
}
