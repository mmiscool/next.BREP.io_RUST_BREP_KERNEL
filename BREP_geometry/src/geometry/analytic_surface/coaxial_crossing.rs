//! `BREP_COAXIAL_TANGENT_CROSSING` (default off): two surfaces of revolution about one axis whose
//! meridians touch and change sides there cross along a circle.
//!
//! `intersect_coaxial_revolutions` reads the hits of one meridian on the other surface. It leaves
//! a tangential hit out (a ball touching a cylinder along its equator has no section), and gives
//! up on more than eight hits (coincident meridians). Meridians that agree to second order at a
//! point and cross there, a gap of `t^3`, stay within tolerance over a stretch about it: their
//! hits are tangential or a spray, and the circle was lost.
//!
//! Each hit is widened to the stretch in which the gap stays within `r`. Where the gap clears `r`
//! before either meridian ends and changes sign exactly once in between, the surfaces cross along
//! one circle of the stretch. It is within `r` of both. A stretch without a change of sign is a
//! contact, left out as before. Either way the gap has to widen from that one place as the gap of
//! curves that meet at a point does ([`parts`]): meridians that run together over a band and then
//! part have a common face there, not a circle, and a sign inside the band is only roughness.
//! On any other stretch the lane keeps its former answer.
use super::*;
use crate::{project_point_to_surface, CurveSurfaceIntersection};

const STEPS: usize = 128;

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_COAXIAL_TANGENT_CROSSING", false)
}

/// The nearest point of `surface` to `point`, as `(u, v)`, its position and the unit normal there.
/// The projection may stop some 1e-8 to the side, which is far more than the gap near a contact:
/// one step in the tangent plane squares it.
pub(super) fn foot(surface: &NurbsSurface, point: Vec3) -> Option<(Vec3, Vec3)> {
    let found = project_point_to_surface(surface, point).ok()?;
    let d = surface.derivatives_extended_small(found.u, found.v, 1).ok()?;
    let (away, du, dv) = (point.sub(found.point), d[1][0], d[0][1]);
    let (uu, uv, vv) = (du.dot(du), du.dot(dv), dv.dot(dv));
    let area = uu * vv - uv * uv;
    if area <= 1e-24 * uu * vv {
        return None;
    }
    let (a, b) = (away.dot(du), away.dot(dv));
    let ([u0, u1], [v0, v1]) = (surface.domain_u().ok()?, surface.domain_v().ok()?);
    let u = (found.u + (a * vv - b * uv) / area).clamp(u0, u1);
    let v = (found.v + (b * uu - a * uv) / area).clamp(v0, v1);
    Some((surface.evaluate(u, v).ok()?, surface.normal(u, v).ok()?))
}

/// The signed distance of `meridian(t)` from `other` along its normal; `None` where the nearest
/// point is on the surface's border and the distance has no side.
fn gap(meridian: &NurbsCurve, other: &NurbsSurface, t: f64, r: f64) -> Option<f64> {
    let point = meridian.evaluate(t).ok()?;
    let (nearest, normal) = foot(other, point)?;
    let away = point.sub(nearest);
    let side = away.dot(normal);
    (away.sub(normal.scale(side)).length() <= (0.1 * side.abs()).max(1e-3 * r)).then_some(side)
}

fn noise(point: Vec3) -> f64 {
    64.0 * f64::EPSILON * point.length().max(1.0)
}

enum Stretch {
    Crosses(Vec3),
    Touches,
}

/// The parameter from `t` towards `end` at which the gap has just cleared `r`: the steps grow and
/// can land far past it, and [`parts`] measures the way there against the gap at its end.
fn clear(meridian: &NurbsCurve, other: &NurbsSurface, t: f64, end: f64, r: f64) -> Option<f64> {
    let mut step = (end - t) * 1e-9;
    let mut within = 0.0;
    while step.abs() < (end - t).abs() {
        if gap(meridian, other, t + step, r)?.abs() > r {
            for _ in 0..40 {
                let middle = 0.5 * (within + step);
                if gap(meridian, other, t + middle, r)?.abs() > r { step = middle } else { within = middle }
            }
            return Some(t + step);
        }
        within = step;
        step *= 1.5;
    }
    None
}

/// Whether `|gap|`, less `floor`, widens from `at` to both ends as that of curves meeting there
/// alone. A power of the distance never falls, stays under the straight line to its value at the
/// end (half as much again is allowed), and, up to the third, is below `r / 1000` on a tenth of the
/// way at most (an eighth is allowed). Curves that run together over a band fail one of the three.
fn parts(samples: &[(f64, f64)], at: f64, floor: f64, slack: f64, r: f64) -> bool {
    let rise = |side: f64| side.abs() - floor;
    let flat = samples.iter().filter(|(_, side)| rise(*side) <= slack.max(1e-3 * r)).count();
    let widens = |mut way: &mut dyn Iterator<Item = &(f64, f64)>, end: (f64, f64)| {
        let slope = 1.5 * rise(end.1) / (end.0 - at).abs();
        let mut before = 0.0;
        Iterator::all(&mut way, |&(t, side)| {
            let now = rise(side);
            now + slack >= std::mem::replace(&mut before, now) && now <= slope * (t - at).abs() + slack
        })
    };
    let (Some(first), Some(last)) = (samples.first(), samples.last()) else { return false };
    flat <= STEPS / 8
        && widens(&mut samples.iter().rev().filter(|(t, _)| *t < at), *first)
        && widens(&mut samples.iter().filter(|(t, _)| *t > at), *last)
}

fn read(meridian: &NurbsCurve, other: &NurbsSurface, [from, to]: [f64; 2], r: f64) -> Option<Stretch> {
    // The last parameter with a side, and that side.
    let mut last: Option<(f64, f64)> = None;
    let mut change = None;
    let mut samples = Vec::with_capacity(STEPS + 1);
    let mut slack = 0.0f64;
    for index in 0..=STEPS {
        let t = from + (to - from) * index as f64 / STEPS as f64;
        let side = gap(meridian, other, t, r)?;
        let rounding = noise(meridian.evaluate(t).ok()?);
        samples.push((t, side));
        slack = slack.max(2.0 * rounding);
        if side.abs() <= rounding {
            continue;
        }
        if let Some((before, _)) = last.filter(|(_, old)| old.signum() != side.signum()) {
            if change.replace((before, t)).is_some() {
                return None;
            }
        }
        last = Some((t, side));
    }
    let Some((mut low, mut high)) = change else {
        let &(at, floor) = samples.iter().min_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))?;
        return parts(&samples, at, floor.abs(), slack, r).then_some(Stretch::Touches);
    };
    let rising = gap(meridian, other, high, r)? > 0.0;
    for _ in 0..60 {
        let middle = 0.5 * (low + high);
        if (gap(meridian, other, middle, r)? > 0.0) == rising { high = middle } else { low = middle }
    }
    let point = 0.5 * (low + high);
    (gap(meridian, other, point, r)?.abs() <= r && parts(&samples, point, 0.0, slack, r)).then_some(())?;
    Some(Stretch::Crosses(meridian.evaluate(point).ok()?))
}

/// The points of `meridian` whose circles are the section with `other`, when a hit is tangential
/// or there are more than `cap`; `None` keeps the lane's own reading of `hits`.
pub(super) fn points(
    meridian: &NurbsCurve,
    other: &NurbsSurface,
    hits: &[CurveSurfaceIntersection],
    cap: usize,
    r: f64,
) -> Option<Vec<Vec3>> {
    if !enabled() || (hits.len() <= cap && hits.iter().all(|hit| !hit.tangential)) {
        return None;
    }
    let [start, end] = meridian.domain().ok()?;
    let mut hits: Vec<_> = hits.iter().collect();
    hits.sort_by(|a, b| a.t.total_cmp(&b.t));
    let mut points = Vec::new();
    let mut crossed = false;
    let mut done = f64::NEG_INFINITY;
    for (index, hit) in hits.iter().enumerate() {
        if hit.t <= done {
            continue;
        }
        let stretch = [clear(meridian, other, hit.t, start, r)?, clear(meridian, other, hit.t, end, r)?];
        if stretch[0] < done {
            return None;
        }
        done = stretch[1];
        let own = hits[index..].iter().take_while(|hit| hit.t <= done).collect::<Vec<_>>();
        match read(meridian, other, stretch, r)? {
            // A plain crossing keeps the hit it was read from.
            Stretch::Crosses(_) if own.len() == 1 && !hit.tangential => points.push(hit.point),
            Stretch::Crosses(point) => {
                crossed = true;
                points.push(point);
            }
            Stretch::Touches if own.iter().all(|hit| hit.tangential) => {}
            Stretch::Touches => return None,
        }
    }
    if crossed && crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("coaxial tangent crossing: {} hits, {} circles", hits.len(), points.len());
    }
    crossed.then_some(points)
}

