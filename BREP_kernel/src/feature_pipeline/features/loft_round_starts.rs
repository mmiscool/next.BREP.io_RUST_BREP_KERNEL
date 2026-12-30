//! Where a round section of a Loft starts.
//!
//! A Loft runs from the start of one section to the start of the next. A corner
//! is a start the user can see. The start of one closed round edge is none: it
//! is where the edge's builder happened to begin, and hollowing a cylinder can
//! move it by a quarter turn. Two equal pipe ends would then be joined by a
//! waisted body of two thirds of the volume, or by none at half a turn.
//!
//! So a circle that follows a circle starts where the one before it does,
//! carried over by the least turn that brings the one plane onto the other.
//! The first section stays as it is, and with it the names of the walls and
//! the place of each half there. At a later section the two halves of the rim
//! begin elsewhere than before: a pick on one half of the LAST cap's edge finds
//! an edge of its name, but not the same stretch of the circle.
use crate::{recognize_circle, NurbsCurve, Vec3, Vec4};

/// The circle two halves make: centre, normal by the way it is walked, and the
/// direction of its start.
struct Round {
    centre: Vec3,
    normal: Vec3,
    start: Vec3,
}

/// `None` unless `halves` are the two halves of one circle.
fn round(halves: &[NurbsCurve]) -> Option<Round> {
    let [first, second] = halves else { return None };
    let [t0, t1] = first.domain().ok()?;
    let circle = recognize_circle(first, t0, t1, f64::INFINITY)?;
    let (centre, normal, radius) = (circle.centre, circle.axis, circle.radius);
    // Of the round's own size, and the rounding of where it stands.
    let allowed = 1e-9 * radius + 32.0 * f64::EPSILON * (centre.length() + radius);
    let from = first.evaluate(t0).ok()?;
    let ends = [from, first.evaluate(t1).ok()?, second.evaluate(second.domain().ok()?[0]).ok()?, second.evaluate(second.domain().ok()?[1]).ok()?];
    let one = on_circle(first, centre, normal, radius, allowed)
        && on_circle(second, centre, normal, radius, allowed)
        // half a turn each: the ends lie across the centre, and meet
        && ends[0].add(ends[1]).scale(0.5).sub(centre).length() <= allowed
        && ends[1].sub(ends[2]).length() <= allowed
        && ends[3].sub(ends[0]).length() <= allowed;
    let start = from.sub(centre);
    one.then(|| Round { centre, normal, start: start.scale(1.0 / start.length()) })
}

/// Whether the whole of `curve` lies within `allowed` of the circle, by a bound
/// and not by samples. On a span the squared distance from the centre less the
/// squared radius is one polynomial over the squared weight, no greater than
/// its greatest Bernstein coefficient over the least weight squared; the height
/// over the plane is no greater than the poles'.
fn on_circle(curve: &NurbsCurve, centre: Vec3, normal: Vec3, radius: f64, allowed: f64) -> bool {
    let binomial = |n: usize, k: usize| (0..k).fold(1.0, |value, i| value * (n - i) as f64 / (i + 1) as f64);
    let span_lies = |span: &NurbsCurve| {
        let degree = span.degree;
        let poles: Vec<(Vec3, f64)> = span.control_points.iter().map(|p| (Vec3::new(p.x, p.y, p.z).sub(centre.scale(p.w)), p.w)).collect();
        let least = poles.iter().fold(f64::INFINITY, |least, (_, w)| least.min(*w));
        if poles.len() != degree + 1 || !(least > 0.0) || poles.iter().any(|(p, w)| p.dot(normal).abs() > allowed * w) {
            return false;
        }
        (0..=2 * degree).all(|k| {
            let sum: f64 = (k.saturating_sub(degree)..=k.min(degree))
                .map(|i| {
                    let ((p, v), (q, w)) = (poles[i], poles[k - i]);
                    binomial(degree, i) * binomial(degree, k - i) * (p.dot(q) - radius * radius * v * w)
                })
                .sum();
            // |d - r| is at most |d2 - r2| / r
            (sum / binomial(2 * degree, k)).abs() <= allowed * radius * least * least
        })
    };
    let Ok([_, end]) = curve.domain() else { return false };
    let mut rest = curve.clone();
    loop {
        let next = rest.knots.iter().copied().find(|knot| *knot > rest.knots[0]).unwrap_or(end);
        if next >= end {
            return span_lies(&rest);
        }
        let Ok((span, after)) = rest.split(next) else { return false };
        if !span_lies(&span) {
            return false;
        }
        rest = after;
    }
}

/// `section` started where `before` starts, walked as it was. `None` where one
/// of the two is no circle in two halves, where their planes stand at a right
/// angle, and where it starts there already.
pub(super) fn turned(before: &[NurbsCurve], section: &[NurbsCurve]) -> Option<Vec<NurbsCurve>> {
    let (before, now) = (round(before)?, round(section)?);
    // Sections walked opposite ways are brought to one by the builder, by this sign.
    // Across a right angle the sign is rounding, there and here: left as given.
    if before.normal.dot(now.normal).abs() <= 1e-9 {
        return None;
    }
    let onto = if before.normal.dot(now.normal) < 0.0 { now.normal.scale(-1.0) } else { now.normal };
    let axis = before.normal.cross(onto);
    let once = axis.cross(before.start);
    let carried = before.start.add(once).add(axis.cross(once).scale(1.0 / (1.0 + before.normal.dot(onto))));
    let start = carried.sub(now.normal.scale(carried.dot(now.normal))).normalized().ok()?;
    if start.sub(now.start).length() <= 1e-9 {
        return None;
    }
    // Its own curves, turned about its own centre: degree, knots and weights stay,
    // which a Loft through three sections asks to be alike in all of them.
    let (from, onto) = ((now.start, now.normal.cross(now.start)), (start, now.normal.cross(start)));
    let turn = |p: &Vec4| {
        let arm = Vec3::new(p.x / p.w, p.y / p.w, p.z / p.w).sub(now.centre);
        let at = onto.0.scale(arm.dot(from.0)).add(onto.1.scale(arm.dot(from.1))).add(now.normal.scale(arm.dot(now.normal)));
        Vec4::from_point(now.centre.add(at), p.w)
    };
    section.iter().map(|curve| NurbsCurve::new(curve.degree, curve.knots.clone(), curve.control_points.iter().map(turn).collect()).ok()).collect()
}

