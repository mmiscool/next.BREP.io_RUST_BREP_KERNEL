//! A round rolled down the crease where two earlier rounds of one radius `R`
//! meet, their axes crossing at `P`.
//!
//! Two cylinders of radius `R` whose axes cross at `P` meet on two planar
//! ellipses centred on `P`, in the planes that bisect the axes. A ball of
//! radius `r < R` rolling inside both has its centre `R − r` from each axis,
//! on the cylinders of radius `R − r` about the same axes: the images of the
//! first two under the homothety about `P` of ratio `k = (R − r)/R`. So the
//! ball's centre at the crease point `q` is `P + k·(q − P)`, its path the
//! crease scaled by `k`, with the same tangent as the crease at `q`. Its
//! contact with the cylinder about `a` is `q − (1 − k)·((q − P)·a)·a`.
//!
//! The march sections an edge by the edge's own normal planes. Along this
//! crease those planes do not follow the ball: the centre's angle round the
//! ellipse runs as `(2k − 1)/k` times the crease's near its tangent end, so
//! it stalls at `r = R/2`, runs backwards past it, and for a ball barely
//! smaller than the rounds no centre lies in most of the planes at all. The
//! stations there (`r ≥ R/2`) are the closed form above instead, in the plane
//! through the centre normal to the crease at `q`; a smaller ball keeps the
//! edge's planes and the station Newton.
//!
//! `BREP_BLEND_HOMOTHETIC_CREASE` (default on; `=0` restores the edge's own
//! normal planes and the station Newton there).

use super::stations::{tangency_residual, BlendMate};
use crate::topology::EdgeRecord;
use crate::{AnalyticSurface, NurbsSurface, Vec3};

pub(crate) fn homothetic_crease_on() -> bool {
    crate::switch!("BREP_BLEND_HOMOTHETIC_CREASE", true)
}

/// The crease of two equal cylinders whose axes cross, and the ratio of the
/// homothety that carries it onto the path of the ball's centre.
pub(in crate::blend) struct HomotheticCrease {
    pin: Vec3,
    axes: [Vec3; 2],
    /// Unit in-plane directions of the crease ellipse and its semi-axes.
    e: Vec3,
    w: Vec3,
    semi: [f64; 2],
    ratio: f64,
}

/// The axis point, unit axis and radius of a cylindrical carrier.
pub(crate) fn cylinder_of(surface: &NurbsSurface) -> Option<(Vec3, Vec3, f64)> {
    match surface.analytic()? {
        AnalyticSurface::RuledRevolution { frame, rho0, rho1, .. } => {
            ((rho0 - rho1).abs() <= 1e-12 * rho0.abs().max(1.0)).then_some((frame.origin, frame.axis.normalized().ok()?, *rho0))
        }
        AnalyticSurface::Revolution { frame, generatrix, .. } => {
            if generatrix.degree != 1 {
                return None;
            }
            let axis = frame.axis.normalized().ok()?;
            let [t0, t1] = generatrix.domain().ok()?;
            let radial = |point: Vec3| {
                let off = point.sub(frame.origin);
                off.sub(axis.scale(off.dot(axis))).length()
            };
            let (a, b) = (generatrix.evaluate(t0).ok()?, generatrix.evaluate(t1).ok()?);
            let along = b.sub(a);
            if along.length() < 1e-12 || along.cross(axis).length() > 1e-12 * along.length() {
                return None;
            }
            let rho = radial(a);
            (0..=4)
                .all(|k| generatrix.evaluate(t0 + (t1 - t0) * k as f64 / 4.0).is_ok_and(|p| (radial(p) - rho).abs() <= 1e-12 * rho.max(1.0)))
                .then_some((frame.origin, axis, rho))
        }
        _ => None,
    }
}

impl HomotheticCrease {
    /// The crease, when `edge` is the seam of two cylinders of one radius
    /// whose axes cross, the ball is of a constant radius below theirs, and
    /// it rolls inside both (its signed offsets carry it toward the axes).
    pub(in crate::blend) fn of(
        edge: &EdgeRecord,
        first: &BlendMate,
        second: &BlendMate,
        radius_at: &dyn Fn(f64) -> f64,
        scale: f64,
    ) -> Option<Self> {
        if !homothetic_crease_on() || edge.degenerate {
            return None;
        }
        let found = Self::certified(edge, first, second, radius_at, scale);
        // `BREP_DEBUG_HOMOTHETIC_CREASE=1` reports each edge asked and why it was declined.
        if brep_geometry::env_read::var_os("BREP_DEBUG_HOMOTHETIC_CREASE").is_some() {
            match &found {
                Ok(crease) => eprintln!("homothetic crease: edge {} taken, ratio {:.6e}", edge.id, crease.ratio),
                Err(why) => eprintln!("homothetic crease: edge {} declined: {why}", edge.id),
            }
        }
        found.ok()
    }

    fn certified(
        edge: &EdgeRecord,
        first: &BlendMate,
        second: &BlendMate,
        radius_at: &dyn Fn(f64) -> f64,
        scale: f64,
    ) -> Result<Self, &'static str> {
        let (o1, a1, r1) = cylinder_of(&first.face.surface).ok_or("first mate not a cylinder")?;
        let (o2, a2, r2) = cylinder_of(&second.face.surface).ok_or("second mate not a cylinder")?;
        let big = r1.abs();
        if !(big > 0.0) || (r2.abs() - big).abs() > 1e-12 * big.max(1.0) {
            return Err("cylinders of different radii");
        }
        let span = edge.t1 - edge.t0;
        let radii = [0.0, 0.5, 1.0].map(|f| radius_at(edge.t0 + span * f).abs());
        let small = radii[0];
        if !(small > 0.0) || radii.iter().any(|r| (r - small).abs() > 1e-14 * small.max(1.0)) || !(small < big) {
            return Err("ball not of one radius below the cylinders'");
        }
        // Where the axes cross.
        let n = a1.cross(a2);
        let nn = n.dot(n);
        if nn < 1e-12 {
            return Err("axes parallel");
        }
        let d = o2.sub(o1);
        let (s, t) = (d.cross(a2).dot(n) / nn, d.cross(a1).dot(n) / nn);
        let (p1, p2) = (o1.add(a1.scale(s)), o2.add(a2.scale(t)));
        if p1.sub(p2).length() > 1e-9 * (1.0 + scale) {
            return Err("axes do not cross");
        }
        let pin = p1.add(p2).scale(0.5);
        let w = n.normalized().map_err(|_| "axes parallel")?;
        // The edge is certified to the model's fit, not to the bit: the stations are the exact
        // crease's, whatever the edge's own fit.
        let tol = 1e-7 * (1.0 + scale);
        // The edge lies in one of the two bisecting planes.
        let samples: Vec<Vec3> = [0.0, 0.25, 0.5, 0.75, 1.0].iter().map(|f| edge.curve.evaluate(edge.t0 + span * f)).collect::<Result<_, _>>().map_err(|_| "edge does not evaluate")?;
        let planes = [a1.sub(a2), a1.add(a2)];
        let normal = planes
            .into_iter()
            .filter_map(|p| p.normalized().ok())
            .find(|p| samples.iter().all(|q| q.sub(pin).dot(*p).abs() <= tol))
            .ok_or("edge not in a plane bisecting the axes")?;
        let e = w.cross(normal).normalized().map_err(|_| "degenerate plane")?;
        let cos = e.dot(a1);
        let sin = (1.0 - cos * cos).max(0.0).sqrt();
        if sin < 1e-6 {
            return Err("degenerate ellipse");
        }
        let crease = Self { pin, axes: [a1, a2], e, w, semi: [big / sin, big], ratio: (big - small) / big };
        // Past a ratio of one half the edge's normal planes advance with the ball and the
        // station Newton there finds it; the closed form is taken only where they stall.
        if crease.ratio > 0.5 * (1.0 + 1e-9) {
            return Err("normal planes advance (ball under half the rounds' radius)");
        }
        // The edge is that ellipse.
        if !samples.iter().all(|q| crease.foot(*q).0.sub(*q).length() <= tol) {
            return Err("edge not on the crease ellipse");
        }
        // The ball rolls inside both: its centres stand toward the axes.
        let inward = |mate: &BlendMate, at: Vec3, axis: Vec3| -> Option<bool> {
            let off = at.sub(pin);
            let radial = off.sub(axis.scale(off.dot(axis)));
            let uv = super::stations::edge_uv_on_face(mate.coedge, edge, edge.t0 + 0.5 * span).ok()?;
            let normal = super::stations::raw_normal(&mate.face.surface, uv[0], uv[1]).ok()?;
            Some(normal.scale(mate.rho).dot(radial) < 0.0)
        };
        let middle = samples[2];
        match (inward(first, middle, a1), inward(second, middle, a2)) {
            (Some(true), Some(true)) => Ok(crease),
            (None, _) | (_, None) => Err("side not read"),
            _ => Err("ball not inside both cylinders"),
        }
    }

    /// The crease point whose ball is centred at `centre`: the homothety
    /// undone. `None` where the ratio is too small to undo.
    pub(in crate::blend) fn crease_point_of(&self, centre: Vec3) -> Option<Vec3> {
        (self.ratio > 1e-9).then(|| self.pin.add(centre.sub(self.pin).scale(1.0 / self.ratio)))
    }

    /// The crease point at the angle of `q` round the ellipse, and the unit
    /// tangent there.
    fn foot(&self, q: Vec3) -> (Vec3, Vec3) {
        let off = q.sub(self.pin);
        let theta = (off.dot(self.w) / self.semi[1]).atan2(off.dot(self.e) / self.semi[0]);
        let (sin, cos) = theta.sin_cos();
        let point = self.pin.add(self.e.scale(self.semi[0] * cos)).add(self.w.scale(self.semi[1] * sin));
        let along = self.e.scale(-self.semi[0] * sin).add(self.w.scale(self.semi[1] * cos));
        let tangent = along.normalized().unwrap_or(along);
        (point, tangent)
    }

    /// The station whose section the march places at `(point, tangent)`:
    /// the ball at the crease point at that angle, its section plane through
    /// its centre, and its two contacts' parameters (sought from `seed`).
    /// `None` when a contact does not invert onto its carrier or the solved
    /// tangency does not close, so the caller keeps its own station.
    pub(in crate::blend) fn station(
        &self,
        surfaces: [&NurbsSurface; 2],
        rho: [f64; 2],
        seed: [f64; 4],
        section: (Vec3, Vec3),
        scale: f64,
    ) -> Option<([f64; 4], Vec3, (Vec3, Vec3))> {
        let (q, along) = self.foot(section.0);
        let tangent = if along.dot(section.1) < 0.0 { along.scale(-1.0) } else { along };
        let centre = self.pin.add(q.sub(self.pin).scale(self.ratio));
        let mut uv = [0.0; 4];
        for side in 0..2 {
            let axis = self.axes[side];
            let contact = q.sub(axis.scale((1.0 - self.ratio) * q.sub(self.pin).dot(axis)));
            let foot = crate::projection::project_point_to_surface_from_seed(surfaces[side], contact, [seed[2 * side], seed[2 * side + 1]]).ok()?;
            if foot.distance > 1e-12 * (1.0 + scale) {
                return None;
            }
            uv[2 * side] = foot.u;
            uv[2 * side + 1] = foot.v;
        }
        let (residual, _, _, solved) = tangency_residual(surfaces[0], surfaces[1], rho, uv, centre, tangent).ok()?;
        let bar = 1e-9 * (1.0 + scale);
        if residual.iter().any(|r| !(r.abs() <= bar)) || solved.sub(centre).length() > bar {
            return None;
        }
        Some((uv, solved, (centre, tangent)))
    }
}
