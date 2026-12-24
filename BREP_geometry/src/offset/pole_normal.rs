//! The normal of a surface at a smooth pole, read from its control net.
//!
//! Where a whole boundary row is one point, `S_u × S_v` vanishes, and a normal
//! probed a little way in is tilted by the surface's curvature. If the surface
//! has ONE tangent plane there (a spheroid's tip, not a cone's apex) the plane
//! is known exactly: a rational end's derivatives point from the pole to the
//! controls of the next row.
use super::*;
use crate::Vec4;

/// `BREP_OFFSET_POLE_NORMAL`: the face-stable normal at such a pole is its
/// tangent plane's (off by default).
pub fn pole_normal_on() -> bool {
    crate::switch!("BREP_OFFSET_POLE_NORMAL", false)
}

/// A boundary row that is one point with one tangent plane.
pub struct SmoothPole {
    pub point: Vec3,
    /// The plane's unit normal, of either sign.
    pub normal: Vec3,
    /// The most any direction to the next row leaves the plane, as a sine.
    pub tilt: f64,
    /// What rounding of the controls alone can make of it: their coordinates'
    /// ulps over the shortest of those directions.
    pub rounding: f64,
}

/// Reads the first (`last` false) or last row (`rows`) or column of `surface`'s
/// net as a smooth pole.
///
/// The pole is ONE point to rounding, not a short edge: within a few ulps of
/// its own coordinates (so a short edge on a long face is not one) AND within
/// 1e-9 of the surface's own size (so neither is a short edge far from the
/// origin, where an ulp is long). A true pole's copies of one axis point pass
/// both; one too far out to pass is declined.
///
/// A revolved meridian meeting its axis square has all its directions in one
/// plane, to rounding; a cone's apex has them on a cone, out of any plane by
/// the sine of its tilt (1.7e-5 for a cone of height tan(0.001 deg)).
/// Directions too near parallel to read a plane from (a patch a fraction of a
/// degree wide) decline.
pub fn smooth_pole(surface: &NurbsSurface, rows: bool, last: bool) -> Option<SmoothPole> {
    let net = &surface.control_points;
    let (height, width) = (net.len(), net.first()?.len());
    if height < 2 || width < 2 {
        return None;
    }
    let point = |w: &Vec4| Vec3::new(w.x / w.w, w.y / w.w, w.z / w.w);
    let line = |from_end: usize| -> Vec<Vec3> {
        if rows {
            net[if last { height - 1 - from_end } else { from_end }].iter().map(point).collect()
        } else {
            net.iter().map(|row| point(&row[if last { width - 1 - from_end } else { from_end }])).collect()
        }
    };
    let ends = line(0);
    let pole = ends[0];
    let gap = ends.iter().map(|q| q.sub(pole).length()).fold(0.0f64, f64::max);
    let magnitude = ends.iter().map(|q| q.x.abs().max(q.y.abs()).max(q.z.abs())).fold(0.0f64, f64::max);
    if !(gap <= 64.0 * f64::EPSILON * (1.0 + magnitude)) {
        return None;
    }
    let (mut low, mut high) = (Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY), Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY));
    for q in net.iter().flatten().map(point) {
        low = Vec3::new(low.x.min(q.x), low.y.min(q.y), low.z.min(q.z));
        high = Vec3::new(high.x.max(q.x), high.y.max(q.y), high.z.max(q.z));
    }
    if !(gap <= 1e-9 * high.sub(low).length()) {
        return None;
    }
    let steps: Vec<Vec3> = line(1).iter().map(|q| q.sub(pole)).filter(|step| step.length() > 0.0).collect();
    let shortest = steps.iter().map(|step| step.length()).fold(f64::INFINITY, f64::min);
    let rounding = 16.0 * f64::EPSILON * (1.0 + magnitude) / shortest;
    let directions: Vec<Vec3> = steps.iter().filter_map(|step| step.normalized().ok()).collect();
    if directions.len() < 3 {
        return None;
    }
    let mut normal: Option<Vec3> = None;
    let mut widest = 0.0f64;
    for a in &directions {
        for b in &directions {
            let c = a.cross(*b);
            if c.length() > widest {
                widest = c.length();
                normal = c.normalized().ok();
            }
        }
    }
    let normal = normal.filter(|_| widest > 1e-3)?;
    let tilt = directions.iter().map(|d| d.dot(normal).abs()).fold(0.0f64, f64::max);
    (tilt <= 1e-9).then_some(SmoothPole { point: pole, normal, tilt, rounding })
}

/// The unit normal, signed as `S_u × S_v`, at a parameter that lies on a smooth
/// pole; `None` anywhere else and wherever anything is in doubt.
pub(super) fn normal_on_pole(surface: &NurbsSurface, u: f64, v: f64) -> Option<Vec3> {
    let ([u0, u1], [v0, v1]) = domains(surface).ok()?;
    for (rows, last, value, end, other) in [(true, false, u, u0, u1), (true, true, u, u1, u0), (false, false, v, v0, v1), (false, true, v, v1, v0)] {
        if value != end {
            continue;
        }
        // The bar on the tilt is rounding, which grows with the distance from
        // the origin (never past the 1e-9 the pole itself is read to).
        let Some(pole) = smooth_pole(surface, rows, last).filter(|pole| pole.tilt <= pole.rounding.max(1e-12)) else { continue };
        let here = surface.evaluate(u, v).ok()?;
        if here.sub(pole.point).length() > 1e-12 * (1.0 + pole.point.length()) {
            continue; // the net's end row is not the surface's end
        }
        let inward = end + (other - end) * 1e-3;
        let beside = if rows { surface.normal(inward, v) } else { surface.normal(u, inward) }.ok()?;
        let along = beside.dot(pole.normal);
        if along.abs() < 0.5 {
            continue;
        }
        return Some(if along > 0.0 { pole.normal } else { pole.normal.scale(-1.0) });
    }
    None
}

