//! A projection near the end of a tightly twisting wall can land inside
//! the wall even though the entire edge is its clamped end row. A projected
//! foot is then a poor estimate of the file's own off-surface distance.
//! Compare the actual 3D curves before trusting that estimate.

use super::{
    trim_floor_reading, EdgeRecord, NurbsCurve, NurbsSurface, Vec3, IMPORT_IDENTITY_TOLERANCE,
};
use crate::env_read::Mode;

pub(super) struct Chart<'a> {
    surface: &'a NurbsSurface,
    mode: Mode,
    u: [f64; 2],
    v: [f64; 2],
    band: f64,
}

pub(super) struct Cap<'a> {
    chart: &'a Chart<'a>,
    edge: &'a EdgeRecord,
    forward: bool,
    line: Option<NurbsCurve>,
}

fn clamped(knots: &[f64], degree: usize, [lo, hi]: [f64; 2]) -> bool {
    lo < hi
        && knots[..=degree].iter().all(|&k| k == lo)
        && knots.iter().rev().take(degree + 1).all(|&k| k == hi)
}

impl<'a> Chart<'a> {
    pub(super) fn new(surface: &'a NurbsSurface, closed_u: bool, closed_v: bool) -> Option<Self> {
        let mode = crate::step_import::clamped_boundary_mode();
        if mode == Mode::Off || closed_u || closed_v || surface.analytic().is_some() {
            return None;
        }
        let u = surface.domain_u().ok()?;
        let v = surface.domain_v().ok()?;
        if !clamped(&surface.knots_u, surface.degree_u, u)
            || !clamped(&surface.knots_v, surface.degree_v, v)
        {
            return None;
        }
        let band = crate::KernelTolerances::for_scale(
            super::surface_scale(surface).ok()?,
            IMPORT_IDENTITY_TOLERANCE,
        )
        .pcurve_consistency;
        Some(Self {
            surface,
            mode,
            u,
            v,
            band,
        })
    }

    /// A single proven side need not describe the trim on an otherwise
    /// cut face. Skip projection only for a walk of all four different
    /// corners in order. Else keep a good fit, repairing only a missed cap.
    pub(super) fn rectangle<'b>(
        &self,
        edges: impl Iterator<Item = (&'b EdgeRecord, bool)>,
    ) -> bool {
        let mut starts = Vec::with_capacity(4);
        let mut previous = None;
        for (edge, forward) in edges {
            let Some(line) = self.cap(edge, forward).and_then(|cap| cap.line) else {
                return false;
            };
            let (Ok(a), Ok(b)) = (line.evaluate(0.), line.evaluate(1.)) else {
                return false;
            };
            let start = (a.x, a.y);
            if previous.is_some_and(|end| end != start) || starts.contains(&start) {
                return false;
            }
            starts.push(start);
            previous = Some((b.x, b.y));
        }
        starts.len() == 4 && previous == starts.first().copied()
    }

    /// Full side only. Corners identify possible sides, never the intervening
    /// locus. A second match (e.g. a collapsed side) precludes replacement.
    pub(super) fn cap<'b>(&'b self, edge: &'b EdgeRecord, forward: bool) -> Option<Cap<'b>> {
        self.cap_with(edge, forward, same_boundary)
    }

    fn cap_with<'b>(
        &'b self,
        edge: &'b EdgeRecord,
        forward: bool,
        proves: impl Fn(&NurbsCurve, &EdgeRecord, bool) -> bool,
    ) -> Option<Cap<'b>> {
        if edge.degenerate || edge.start_vertex_id == edge.end_vertex_id {
            return None;
        }
        let p = edge.curve.evaluate(edge.t0).ok()?;
        let q = edge.curve.evaluate(edge.t1).ok()?;
        let mut candidate = None;
        let mut matches = 0;
        for along_u in [true, false] {
            let (along, across) = if along_u {
                (self.u, self.v)
            } else {
                (self.v, self.u)
            };
            for fixed in across {
                let at = |t| {
                    if along_u {
                        Vec3::new(t, fixed, 0.)
                    } else {
                        Vec3::new(fixed, t, 0.)
                    }
                };
                let a = at(along[0]);
                let b = at(along[1]);
                let start = self.surface.evaluate(a.x, a.y).ok()?;
                let end = self.surface.evaluate(b.x, b.y).ok()?;
                for (reverse, first, last) in [(false, start, end), (true, end, start)] {
                    if !(p.sub(first).length() <= self.band && q.sub(last).length() <= self.band) {
                        continue;
                    }
                    matches += 1;
                    let row = if along_u {
                        self.surface.iso_curve_v(fixed)
                    } else {
                        self.surface.iso_curve_u(fixed)
                    };
                    if row.is_ok_and(|row| proves(&row, edge, reverse)) {
                        candidate = if forward != reverse {
                            crate::make_line(a, b)
                        } else {
                            crate::make_line(b, a)
                        }
                        .ok();
                    }
                }
            }
        }
        if matches == 0 {
            return None;
        }
        if matches != 1 {
            candidate = None;
        }
        Some(Cap {
            chart: self,
            edge,
            forward,
            line: candidate,
        })
    }
}

/// A clamped end of a ruled wall can be its whole intersection with a
/// planar neighbour. Re-interpolating that edge at just 33 stations can
/// cut across short spans, even if every station lies on both faces.
pub(super) fn shared_row(
    face: &super::PendingFace,
    faces: &[super::PendingFace],
    edge: &EdgeRecord,
) -> Option<NurbsCurve> {
    let wall = &face.surface;
    if edge.degenerate || edge.start_vertex_id == edge.end_vertex_id {
        return None;
    }
    let across_v = match (wall.degree_u, wall.degree_v) {
        (2.., 1) if wall.control_points.first()?.len() == 2 => true,
        (1, 2..) if wall.control_points.len() == 2 => false,
        _ => return None,
    };
    let (closed_u, closed_v) = wall.closed_directions().ok()?;
    let chart = Chart::new(wall, closed_u, closed_v)?;
    let mut others = faces.iter().filter(|other| {
        !std::ptr::eq(*other, face)
            && other.bounds.iter().any(|(l, _)| l.iter().any(|&(id, _)| id == edge.id))
    });
    let plane = &others.next()?.surface;
    if others.next().is_some() {
        return None;
    }
    let ends = if across_v { chart.v } else { chart.u };
    let [first, second] = ends.map(|t| {
        if across_v { wall.iso_curve_v(t) } else { wall.iso_curve_u(t) }
    });
    let row = plane_section(plane, first.ok()?, second.ok()?, edge)?;
    if chart.mode == Mode::Check {
        eprintln!("step.clamped_boundary SHARED face=#{} edge={}", face.face_ref, edge.id);
        return None;
    }
    Some(row)
}

fn plane_section(
    plane: &NurbsSurface,
    mut row: NurbsCurve,
    mut opposite: NurbsCurve,
    edge: &EdgeRecord,
) -> Option<NurbsCurve> {
    if !plane.is_affine().ok()? {
        return None;
    }
    let p = &plane.control_points;
    let o = p[0][0].point().ok()?;
    let a = p[1][0].point().ok()?.sub(o);
    let b = p[0][1].point().ok()?.sub(o);
    let n = a.cross(b).normalized().ok()?;
    let tol = IMPORT_IDENTITY_TOLERANCE
        .min(128. * f64::EPSILON * (1. + o.length() + a.length() + b.length()));
    if !(p[1][1].point().ok()?.sub(o).dot(n).abs() <= tol) {
        return None;
    }
    let start = edge.curve.evaluate(edge.t0).ok()?;
    let end = edge.curve.evaluate(edge.t1).ok()?;
    // Positive weights put the candidate in the convex hull of controls
    // on the bounded plane. The opposite row has to be strictly to one
    // side of it. Every interior ruling then leaves the plane.
    let signed = |q: &crate::Vec4| q.point().ok().map(|x| x.sub(o).dot(n));
    if signed(row.control_points.first()?)?.abs() > tol {
        std::mem::swap(&mut row, &mut opposite);
    }
    let sign = signed(opposite.control_points.first()?)?.signum();
    for q in &opposite.control_points {
        if !(q.w > 0. && sign * signed(q)? > IMPORT_IDENTITY_TOLERANCE) {
            return None;
        }
    }
    let [u0, u1] = plane.domain_u().ok()?;
    let [v0, v1] = plane.domain_v().ok()?;
    for q in &row.control_points {
        let foot = crate::project_point_to_surface(plane, q.point().ok()?).ok()?;
        if !(q.w > 0.
            && signed(q)?.abs() <= tol
            && foot.distance <= tol
            && (u0..=u1).contains(&foot.u)
            && (v0..=v1).contains(&foot.v))
        {
            return None;
        }
    }
    let [lo, hi] = row.domain().ok()?;
    let p = row.evaluate(lo).ok()?;
    let q = row.evaluate(hi).ok()?;
    let same = |x: Vec3, y: Vec3| x.sub(y).length() <= IMPORT_IDENTITY_TOLERANCE;
    match (same(p, start) && same(q, end), same(p, end) && same(q, start)) {
        (true, false) => Some(row),
        (false, true) => row.reversed().ok(),
        _ => None,
    }
}

/// With the same basis and positive weights, moving corresponding Cartesian
/// controls by at most d moves every point by at most d. Weight ratios within
/// e of one perturb a convex combination by at most 2e/(1-e) times the
/// control radius about the first control. Require roundoff-scale agreement
/// as well as the importer's absolute identity bound.
fn same_boundary(row: &NurbsCurve, edge: &EdgeRecord, reverse: bool) -> bool {
    let curve = &edge.curve;
    if curve.degree != row.degree
        || curve.knots.len() != row.knots.len()
        || curve.domain().ok() != Some([edge.t0, edge.t1])
        || row.domain().ok() != Some([edge.t0, edge.t1])
        || curve.control_points.len() != row.control_points.len()
    {
        return false;
    }
    for (i, &k) in curve.knots.iter().enumerate() {
        let expected = if reverse {
            edge.t0 + edge.t1 - row.knots[row.knots.len() - 1 - i]
        } else {
            row.knots[i]
        };
        if k != expected {
            return false;
        }
    }
    let Ok(origin) = row.control_points[0].point() else {
        return false;
    };
    let (mut d, mut e, mut radius) = (0.0_f64, 0.0_f64, 0.0_f64);
    for (i, a) in curve.control_points.iter().enumerate() {
        let b = row.control_points[if reverse {
            row.control_points.len() - 1 - i
        } else {
            i
        }];
        if !(a.w > 0. && b.w > 0.) {
            return false;
        }
        let (Ok(p), Ok(q)) = (a.point(), b.point()) else {
            return false;
        };
        let diff = p.sub(q).length();
        let ratio = (a.w / b.w - 1.).abs();
        let r = q.sub(origin).length();
        if !diff.is_finite() || !ratio.is_finite() || !r.is_finite() {
            return false;
        }
        d = d.max(diff);
        e = e.max(ratio);
        radius = radius.max(r);
    }
    let roundoff = 128. * f64::EPSILON * (1. + origin.length() + radius);
    e <= 128. * f64::EPSILON
        && d + 2. * e * radius / (1. - e) <= roundoff.min(IMPORT_IDENTITY_TOLERANCE)
}

/// A fitted UV path can wander off the side even when the edge follows it.
/// Two full polynomial Béziers use the same Bernstein basis at equal fractions
/// after degree elevation, regardless of the units of their parameter domains.
/// Their difference then lies in the convex hull of the control differences.
fn measured_side(row: &NurbsCurve, edge: &EdgeRecord, reverse: bool, band: f64) -> bool {
    let curve = &edge.curve;
    if curve.domain().ok() != Some([edge.t0, edge.t1]) {
        return false;
    }
    for c in [curve, row] {
        let Ok(domain) = c.domain() else { return false };
        if c.control_points.len() != c.degree + 1
            || !clamped(&c.knots, c.degree, domain)
            || !c.control_points.iter().all(|p| p.w == 1.)
        {
            return false;
        }
    }
    // Compare equal or adjacent degrees so only one elevation is needed.
    if curve.degree.abs_diff(row.degree) > 1 {
        return false;
    }
    let degree = curve.degree.max(row.degree);
    let elevate = |c| brep_geometry::coons::compat::elevate_degree(c, degree);
    let (Ok(a), Ok(b)) = (elevate(curve), elevate(row)) else {
        return false;
    };
    a.control_points.iter().enumerate().all(|(i, p)| {
        let q = b.control_points[if reverse { degree - i } else { i }];
        let (Ok(p), Ok(q)) = (p.point(), q.point()) else {
            return false;
        };
        let roundoff = 128. * f64::EPSILON * (1. + p.length() + q.length());
        p.sub(q).length() + roundoff <= band
    })
}

impl Cap<'_> {
    pub(super) fn band(&self) -> f64 {
        self.chart.band
    }

    pub(super) fn replacement(&self, rectangle: bool) -> Option<NurbsCurve> {
        if rectangle && self.chart.mode == Mode::On {
            self.line.clone()
        } else {
            None
        }
    }

    pub(super) fn check(
        &self,
        face: usize,
        rectangle: bool,
        trim: &mut NurbsCurve,
    ) -> Result<(), String> {
        let read = |pcurve: &NurbsCurve| {
            trim_floor_reading(
                self.chart.surface,
                pcurve,
                &self.edge.curve,
                self.edge.t0,
                self.edge.t1,
                self.forward,
                false,
            )
            .map_or(f64::NAN, |read| read.residual)
        };
        let residual = read(trim);
        let missed = !(residual <= self.chart.band);
        let repair = if rectangle || missed {
            self.line.as_ref()
        } else {
            None
        };
        if self.chart.mode == Mode::Check {
            let proposed = repair.map_or(residual, read);
            let decision = if !(proposed <= self.chart.band) {
                "REFUSE"
            } else if repair.is_some() {
                "MATCH"
            } else {
                "KEEP"
            };
            eprintln!("step.clamped_boundary {decision} face=#{face} edge={} old={residual:e} proposed={proposed:e} rectangle={rectangle} proved={}",self.edge.id,self.line.is_some());
        } else if missed {
            if !rectangle {
                if let Some(line) = repair.filter(|p| read(p) <= self.chart.band) {
                    *trim = line.clone();
                    return Ok(());
                }
                // Only the failed fit is in question. Do not use this weaker
                // bound to skip projection or certify an entire rectangle.
                if crate::switch!("BREP_STEP_CLAMPED_MEASURE", true) && residual.is_finite() {
                    let line = self
                        .chart
                        .cap_with(self.edge, self.forward, |row, edge, reverse| {
                            measured_side(row, edge, reverse, self.chart.band)
                        })
                        .and_then(|cap| cap.line);
                    if let Some(line) = line.filter(|p| read(p) <= self.chart.band) {
                        if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                            eprintln!("STEP_CLAMPED_MEASURE face=#{face} edge={}", self.edge.id);
                        }
                        *trim = line;
                        return Ok(());
                    }
                }
            }
            return Err(format!("clamped_boundary face #{face} edge {} trim misses its 3D curve by {residual:e} mm (limit {:e} mm)",self.edge.id,self.chart.band));
        }
        Ok(())
    }
}

