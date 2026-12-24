//! A planar profile loop that crosses or runs back over itself encloses no region a solid can be
//! built on: it is refused before it is extruded or turned. Only a FOUND crossing refuses: a loop
//! this cannot show crossed builds as it always has, and a loop that only touches itself (two of
//! its pieces tangent at a point) is a loop, not a crossing.
//!
//! The loop is read as a dense polyline in its plane, each vertex knowing its curve and parameter.
//! Two kinds of evidence are sought, each confirmed on the curves themselves:
//! - a CROSSING: two polyline segments sharing no vertex cross properly; Newton on the two curves
//!   from there lands on a common point (within 1e-10 of the profile's size) where their
//!   tangents stand apart, away from every joint of the loop;
//! - an OVERLAP: two samples, apart along the loop, each lie on a part of the loop far from
//!   themselves (the foot found by Newton from the nearest such sample), within 1e-9 of the
//!   profile's size: a stretch the loop runs twice. One such sample is a touch; two neighbours
//!   are a stretch.
//!
//! On by default (`BREP_PROFILE_CROSSING_REFUSAL`, `=0` turns it off): every extruded and turned
//! single loop reaches it.

use crate::{NurbsCurve, Vec3};

#[path = "profile_crossing_fast.rs"]
mod fast;
#[path = "profile_crossing_conic.rs"]
mod conic;

pub(crate) fn fast_enabled() -> bool {
    fast::mode() != crate::env_read::Mode::Off
}

/// Samples per curve: 64, fewer on a loop of many curves (the search is quadratic in them).
fn samples_per_curve(curves: usize) -> usize {
    (2048 / curves.max(1)).clamp(8, 64)
}

/// The switch (default on): on, an extrusion or revolution of one loop that crosses or retraces itself is
/// refused as invalid input.
pub fn profile_crossing_refusal_on() -> bool {
    crate::switch!("BREP_PROFILE_CROSSING_REFUSAL", true)
}

/// The check as an extrusion or revolution (`op`) runs it: the refusal message where the switch is on
/// and the loop is shown crossed. With `BREP_PROFILE_CROSSING_CENSUS` naming a file, every loop that
/// reaches here is read whether the switch is on or not, and one line is appended per loop
/// (`op`, `crossed` or `clear`, the curve count, the point): the promotion's count of profiles
/// that build today and would be refused.
pub fn crossing_refusal(op: &str, curves: &[NurbsCurve]) -> Option<String> {
    let census = crate::env_read::var("BREP_PROFILE_CROSSING_CENSUS").ok().filter(|path| !path.is_empty());
    let on = profile_crossing_refusal_on();
    if !on && census.is_none() {
        return None;
    }
    let found = loop_crosses_itself(curves);
    if let Some(path) = census {
        use std::io::Write;
        let line = match &found {
            Some((at, how)) => format!("{op}\tcrossed\t{}\t{how}\t{:.9} {:.9} {:.9}\n", curves.len(), at.x, at.y, at.z),
            None => format!("{op}\tclear\t{}\n", curves.len()),
        };
        if let Ok(mut file) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
            let _ = file.write_all(line.as_bytes());
        }
    }
    let (at, how) = found.filter(|_| on)?;
    Some(format!("{op}: the profile {how} at ({:.6}, {:.6}, {:.6}), so it bounds no region", at.x, at.y, at.z))
}

struct Sample {
    curve: usize,
    t: f64,
    p: [f64; 2],
    /// Arc length from the loop's start, along the polyline.
    s: f64,
}

/// Where the loop is shown to cross or retrace itself, and which; `None` when it is not shown so
/// (a simple loop, one that only touches itself, or one this cannot read).
pub fn loop_crosses_itself(curves: &[NurbsCurve]) -> Option<(Vec3, &'static str)> {
    use crate::env_read::Mode;
    let mode = fast::mode();
    if mode == Mode::Off {
        return scan::<false>(curves);
    }
    let candidate = scan::<true>(curves);
    if mode == Mode::On && candidate.is_none() {
        return None;
    }
    let original = scan::<false>(curves);
    if mode == Mode::Check {
        let status = if fast::signature(candidate) == fast::signature(original) { "agree" } else { "DISAGREE" };
        eprintln!("profile_crossing.fast {status} curves={} clear={}", curves.len(), candidate.is_none());
    }
    original
}

fn scan<const FAST: bool>(curves: &[NurbsCurve]) -> Option<(Vec3, &'static str)> {
    if curves.is_empty() {
        return None;
    }
    // The loop's samples in 3-D, then its plane (Newell) and the 2-D points.
    let per = samples_per_curve(curves.len());
    let mut raw: Vec<(usize, f64, Vec3)> = Vec::with_capacity(per * curves.len());
    for (index, curve) in curves.iter().enumerate() {
        let [t0, t1] = curve.domain().ok()?;
        for k in 0..per {
            let t = t0 + (t1 - t0) * k as f64 / per as f64;
            raw.push((index, t, curve.evaluate(t).ok()?));
        }
    }
    let mut normal = Vec3::new(0.0, 0.0, 0.0);
    for i in 0..raw.len() {
        let (p, q) = (raw[i].2, raw[(i + 1) % raw.len()].2);
        normal = normal.add(Vec3::new((p.y - q.y) * (p.z + q.z), (p.z - q.z) * (p.x + q.x), (p.x - q.x) * (p.y + q.y)));
    }
    // A loop whose lobes turn opposite ways (a figure eight) cancels Newell's normal, exactly when
    // it is symmetric: then the plane comes from the points' spread, the farthest point from the
    // first and the point standing farthest off that chord.
    let size = raw.iter().map(|r| r.2.sub(raw[0].2).length()).fold(0.0, f64::max);
    let n = if normal.length() > 1e-9 * size * size {
        normal.normalized().ok()?
    } else {
        let far = raw.iter().map(|r| r.2).max_by(|a, b| a.sub(raw[0].2).length().total_cmp(&b.sub(raw[0].2).length()))?;
        let chord = far.sub(raw[0].2);
        let off = raw.iter().map(|r| chord.cross(r.2.sub(raw[0].2))).max_by(|a, b| a.length().total_cmp(&b.length()))?;
        off.normalized().ok()?
    };
    let e1 = n.perpendicular().ok()?;
    let e2 = n.cross(e1);
    let origin = raw[0].2;
    let flat = |p: Vec3| {
        let d = p.sub(origin);
        [d.dot(e1), d.dot(e2)]
    };
    let mut samples = Vec::with_capacity(raw.len());
    let mut s = 0.0;
    let mut previous: Option<[f64; 2]> = None;
    for &(curve, t, p) in &raw {
        let q = flat(p);
        if let Some(prev) = previous {
            s += dist(prev, q);
        }
        samples.push(Sample { curve, t, p: q, s });
        previous = Some(q);
    }
    let total = s + dist(samples[samples.len() - 1].p, samples[0].p);
    // The profile's size: its length.
    let scale = total;
    if !(total.is_finite() && total > 0.0) {
        return None;
    }
    let along = |a: f64, b: f64| {
        let d = (a - b).abs() % total;
        d.min(total - d)
    };
    let point = |curve: usize, t: f64| curves[curve].evaluate(t).ok().map(flat);
    let tangent = |curve: usize, t: f64| curves[curve].derivatives(t, 1).ok().map(|d| [d[1].dot(e1), d[1].dot(e2)]);
    let domain = |curve: usize| curves[curve].domain().ok();
    let joints: Vec<[f64; 2]> = (0..curves.len()).filter_map(|c| point(c, domain(c)?[0])).collect();
    let count = samples.len();

    if FAST && fast::polygon_clear(curves, &joints, total) {
        return None;
    }
    if FAST && conic::enabled() && conic::loop_clear(curves, &flat, total) {
        return None;
    }

    // CROSSINGS: proper crossings of segments that share no vertex, confirmed by Newton.
    for i in 0..count {
        let (a0, a1) = (&samples[i], &samples[(i + 1) % count]);
        for j in i + 2..count {
            if (j + 1) % count == i {
                continue;
            }
            let (b0, b1) = (&samples[j], &samples[(j + 1) % count]);
            let Some((u, v)) = segment_crossing(a0.p, a1.p, b0.p, b1.p) else { continue };
            // The segment's own parameters, interpolated, start Newton; a segment that wraps a
            // curve's end into the next is read on its first curve.
            let seed = |x: &Sample, y: &Sample, w: f64| -> (usize, f64) {
                if x.curve == y.curve { (x.curve, x.t + (y.t - x.t) * w) } else { (x.curve, x.t) }
            };
            let (ca, ta) = seed(a0, a1, u);
            let (cb, tb) = seed(b0, b1, v);
            let Some((ta, tb, at)) = newton_meet(&point, &tangent, &domain, ca, ta, cb, tb) else { continue };
            let gap = 1e-10 * scale;
            if dist(at, point(cb, tb)?) > gap {
                continue;
            }
            if joints.iter().any(|&j| dist(j, at) <= 1e-7 * scale) {
                continue;
            }
            let (da, db) = (tangent(ca, ta)?, tangent(cb, tb)?);
            let cross = (da[0] * db[1] - da[1] * db[0]) / (norm(da) * norm(db));
            if cross.abs() > 1e-6 {
                return Some((origin.add(e1.scale(at[0])).add(e2.scale(at[1])), "crosses itself"));
            }
        }
    }

    // OVERLAPS: samples lying on the loop far from themselves.
    let window = 0.02 * total;
    // A stretch shows as two NEIGHBOURING samples both lying elsewhere on the loop; isolated ones
    // are touches.
    let mut lying: Vec<usize> = Vec::new();
    let blocks = FAST.then(|| fast::Block::index(&samples));
    for (index, sample) in samples.iter().enumerate() {
        // The nearest sample far from this one along the loop, then Newton for the foot.
        let far = |o: &Sample| along(o.s, sample.s) > window;
        let near = match &blocks {
            Some(blocks) => fast::Block::nearest(blocks, sample, far),
            None => samples.iter().filter(|o| far(o))
                .min_by(|x, y| dist(x.p, sample.p).total_cmp(&dist(y.p, sample.p))),
        };
        let Some(near) = near else { continue };
        if dist(near.p, sample.p) > 0.1 * total {
            continue;
        }
        let Some((t, foot)) = newton_foot(&point, &tangent, &domain, near.curve, near.t, sample.p) else { continue };
        if dist(foot, sample.p) > 1e-9 * scale {
            continue;
        }
        // The foot must itself lie far along the loop from the sample: read its arc length from
        // the polyline of its curve.
        let Some(foot_s) = samples
            .iter()
            .filter(|o| o.curve == near.curve)
            .min_by(|x, y| (x.t - t).abs().total_cmp(&(y.t - t).abs()))
            .map(|o| o.s)
        else {
            continue;
        };
        if along(foot_s, sample.s) <= window / 2.0 {
            continue;
        }
        if joints.iter().any(|&j| dist(j, sample.p) <= 1e-7 * scale) {
            continue;
        }
        if lying.last().is_some_and(|&last| last + 1 == index) {
            let at = origin.add(e1.scale(sample.p[0])).add(e2.scale(sample.p[1]));
            return Some((at, "runs back over itself"));
        }
        lying.push(index);
    }
    None
}

fn dist(a: [f64; 2], b: [f64; 2]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt()
}

fn norm(a: [f64; 2]) -> f64 {
    (a[0] * a[0] + a[1] * a[1]).sqrt()
}

/// The fractions along `a0 a1` and `b0 b1` where they cross (each from its start inclusive to its
/// end exclusive, the two not parallel), if they do. A start is taken so that a crossing that falls
/// exactly on a sample (two lines meeting at their midpoints, a symmetric bow-tie) is seen by the
/// segment it starts; the joints between curves are set aside by the caller, and a touch by its
/// tangent test.
fn segment_crossing(a0: [f64; 2], a1: [f64; 2], b0: [f64; 2], b1: [f64; 2]) -> Option<(f64, f64)> {
    let r = [a1[0] - a0[0], a1[1] - a0[1]];
    let s = [b1[0] - b0[0], b1[1] - b0[1]];
    let det = r[0] * s[1] - r[1] * s[0];
    if det.abs() <= 1e-12 * norm(r) * norm(s) {
        return None;
    }
    let d = [b0[0] - a0[0], b0[1] - a0[1]];
    let u = (d[0] * s[1] - d[1] * s[0]) / det;
    let v = (d[0] * r[1] - d[1] * r[0]) / det;
    (u >= 0.0 && u < 1.0 && v >= 0.0 && v < 1.0).then_some((u, v))
}

/// Newton on `A(ta) = B(tb)` in the plane, from the seeds; the parameters and the common point if
/// it settles inside both domains.
fn newton_meet(
    point: &dyn Fn(usize, f64) -> Option<[f64; 2]>,
    tangent: &dyn Fn(usize, f64) -> Option<[f64; 2]>,
    domain: &dyn Fn(usize) -> Option<[f64; 2]>,
    ca: usize,
    mut ta: f64,
    cb: usize,
    mut tb: f64,
) -> Option<(f64, f64, [f64; 2])> {
    let (da, db) = (domain(ca)?, domain(cb)?);
    for _ in 0..50 {
        let (pa, pb) = (point(ca, ta)?, point(cb, tb)?);
        let f = [pa[0] - pb[0], pa[1] - pb[1]];
        let (ga, gb) = (tangent(ca, ta)?, tangent(cb, tb)?);
        // J = [ga, −gb]; solve J·[dta, dtb] = −f.
        let det = ga[0] * (-gb[1]) - (-gb[0]) * ga[1];
        if det.abs() < 1e-300 {
            return None;
        }
        let dta = (-f[0] * (-gb[1]) - (-gb[0]) * (-f[1])) / det;
        let dtb = (ga[0] * (-f[1]) - ga[1] * (-f[0])) / det;
        ta = (ta + dta).clamp(da[0], da[1]);
        tb = (tb + dtb).clamp(db[0], db[1]);
        if dta.abs() <= 1e-15 * (1.0 + ta.abs()) && dtb.abs() <= 1e-15 * (1.0 + tb.abs()) {
            break;
        }
    }
    let (pa, pb) = (point(ca, ta)?, point(cb, tb)?);
    Some((ta, tb, [(pa[0] + pb[0]) / 2.0, (pa[1] + pb[1]) / 2.0]))
}

/// Newton for the foot of `target` on curve `c` from `t`: the parameter and the foot.
fn newton_foot(
    point: &dyn Fn(usize, f64) -> Option<[f64; 2]>,
    tangent: &dyn Fn(usize, f64) -> Option<[f64; 2]>,
    domain: &dyn Fn(usize) -> Option<[f64; 2]>,
    c: usize,
    mut t: f64,
    target: [f64; 2],
) -> Option<(f64, [f64; 2])> {
    let d = domain(c)?;
    for _ in 0..50 {
        let p = point(c, t)?;
        let g = tangent(c, t)?;
        let gg = g[0] * g[0] + g[1] * g[1];
        if gg < 1e-300 {
            return None;
        }
        // Gauss-Newton on |C(t) − target|²: the step that zeroes the tangential component.
        let step = ((target[0] - p[0]) * g[0] + (target[1] - p[1]) * g[1]) / gg;
        t = (t + step).clamp(d[0], d[1]);
        if step.abs() <= 1e-15 * (1.0 + t.abs()) {
            break;
        }
    }
    Some((t, point(c, t)?))
}

