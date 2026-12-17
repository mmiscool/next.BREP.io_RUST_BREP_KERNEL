//! A curvature-continuous (order 2) blend of a circle where a ball meets a face of revolution
//! about an axis through the ball's centre (`BREP_FILLET_G2_TURNED`, default on): the edges
//! [`super::sphere_rim`] rounds, such as the foot of a post's wall standing on a ball. The blend is
//! turned about the axis, so one section serves: in the plane through the axis it leaves the other
//! face's straight meridian where a ball of the tangent offset touches it, tangent and with no
//! curvature, and meets the ball where that ball touches it, tangent and bending as the ball's
//! great circle does (radius `R`). Turned about the axis, it then has both curvatures of each
//! face at its contacts: the turned circle through a contact is the same on the blend and on the
//! face. The section is a polynomial quintic: its first three control points on the meridian, its
//! last two on the ball's tangent at its contact and the fourth off that tangent toward the ball's
//! centre by what the ball's curvature asks. One scale sets both legs; it is chosen so that the
//! section bends with radius `center` at its middle, as [`super::edges::fillet_edge_g2`]'s
//! planar section does. Anything else (no such scale, a section leaving the region between the
//! faces and the chord of its contacts) returns `None`, and the edge answers as before.

pub(super) fn g2_turned_on() -> bool {
    crate::switch!("BREP_FILLET_G2_TURNED", true)
}

type P = [f64; 2];

fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1]]
}

fn add(a: P, b: P) -> P {
    [a[0] + b[0], a[1] + b[1]]
}

fn scale(a: P, k: f64) -> P {
    [a[0] * k, a[1] * k]
}

fn dot(a: P, b: P) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

fn cross(a: P, b: P) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

fn length(a: P) -> f64 {
    a[0].hypot(a[1])
}

/// The point at `t` of the Bézier curve on `poles`.
fn bezier(poles: &[P], t: f64) -> P {
    let mut work: Vec<P> = poles.to_vec();
    for k in 1..work.len() {
        for i in 0..work.len() - k {
            work[i] = add(scale(work[i], 1.0 - t), scale(work[i + 1], t));
        }
    }
    work[0]
}

/// The hodograph's poles.
fn derivative(poles: &[P]) -> Vec<P> {
    let n = (poles.len() - 1) as f64;
    poles.windows(2).map(|w| scale(sub(w[1], w[0]), n)).collect()
}

/// The section's six control points, in a plane through the axis, every point measured from the
/// ball's centre: `corner` the edge, `foot` the contact on the other face's straight meridian,
/// `touch` the contact on the ball (radius `big`), `ball` the rolling ball's centre (the side of
/// each face and the bend the middle takes), `center` the radius at the middle.
pub(super) fn section(corner: P, foot: P, touch: P, ball: P, big: f64, center: f64) -> Option<[P; 6]> {
    if !(center > 0.0) || !center.is_finite() || !(big > 0.0) {
        return None;
    }
    let scale_of = big.max(length(sub(foot, corner))).max(1.0);
    // The apex: the meridian meets the ball's tangent at the contact, p·touch = R².
    let along = sub(foot, corner);
    let u = scale(along, 1.0 / length(along));
    let across = dot(u, touch);
    if !(across.abs() > 1e-12) {
        return None;
    }
    let apex = add(corner, scale(u, (big * big - dot(corner, touch)) / across));
    let (leg0, leg1) = (sub(apex, foot), sub(apex, touch));
    let (l0, l1) = (length(leg0), length(leg1));
    if !(l0 > 1e-9 * scale_of) || !(l1 > 1e-9 * scale_of) {
        return None;
    }
    let (d0, d1) = (scale(leg0, 1.0 / l0), scale(leg1, 1.0 / l1));
    // The ball's great circle bends toward its centre.
    let inward = scale(touch, -1.0 / length(touch));
    let poles = |a: f64| -> [P; 6] {
        // A quintic's curvature at its end is (4/5)·h/|leg|², h the next pole's distance off the
        // tangent.
        let h = 1.25 * (a * l1) * (a * l1) / big;
        [
            foot,
            add(foot, scale(d0, a * l0)),
            add(foot, scale(d0, 2.0 * a * l0)),
            add(add(touch, scale(d1, 2.0 * a * l1)), scale(inward, h)),
            add(touch, scale(d1, a * l1)),
            touch,
        ]
    };
    // The middle's curvature, positive where the section bends toward the ball's centre.
    let bend = |a: f64| -> f64 {
        let q = poles(a);
        let d1q = derivative(&q);
        let d2q = derivative(&d1q);
        let (v, w) = (bezier(&d1q, 0.5), bezier(&d2q, 0.5));
        let speed = length(v);
        let kappa = cross(v, w) / (speed * speed * speed);
        let toward = cross(v, sub(ball, bezier(&q, 0.5)));
        kappa * toward.signum()
    };
    let want = 1.0 / center;
    let miss = |a: f64| bend(a) - want;
    // The first change of sign over the legs' range (at most half of each leg, so the poles stay
    // in order short of the apex), then halving.
    let steps = 48;
    let (lo_a, hi_a) = (0.02, 0.5);
    let at = |i: usize| lo_a + (hi_a - lo_a) * i as f64 / steps as f64;
    let mut bracket = None;
    for i in 0..steps {
        let (a, b) = (at(i), at(i + 1));
        let (fa, fb) = (miss(a), miss(b));
        if !(fa.is_finite() && fb.is_finite()) {
            return None;
        }
        if fa == 0.0 || fa * fb < 0.0 {
            bracket = Some((a, b, fa));
            break;
        }
    }
    let (mut a, mut b, mut fa) = bracket?;
    for _ in 0..80 {
        let m = 0.5 * (a + b);
        let fm = miss(m);
        if fm == 0.0 {
            a = m;
            b = m;
            break;
        }
        if fa * fm < 0.0 {
            b = m;
        } else {
            a = m;
            fa = fm;
        }
    }
    let q = poles(0.5 * (a + b));
    // The section stays between the faces and the chord of its contacts: on the ball's side of
    // the meridian, on the ball's side of the ball's face, and on the corner's side of the chord.
    let tol = 1e-12 * scale_of;
    let side_of_meridian = |p: P| cross(u, sub(p, corner)) * cross(u, sub(ball, corner)).signum();
    let outside = (length(ball) - big).signum();
    let chord = sub(touch, foot);
    let corner_side = cross(chord, sub(corner, foot)).signum();
    for i in 0..=256 {
        let p = bezier(&q, i as f64 / 256.0);
        if side_of_meridian(p) < -tol || (length(p) - big) * outside < -tol || cross(chord, sub(p, foot)) * corner_side < -tol {
            return None;
        }
    }
    Some(q)
}
