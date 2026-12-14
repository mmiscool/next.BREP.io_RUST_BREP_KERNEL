//! Two CYLINDERS whose axes are not parallel meet in a curve read here in closed form:
//! `BREP_CYLINDER_PAIR_SECTION` (on by default; `=0` leaves the pair to the marcher).
//!
//! A point of the first cylinder `A0 + ra (cos θ ex + sin θ ey) + t da` lies on the second (axis
//! `B0 + s db`, radius `rb`) exactly when, with `w(θ) = A0 − B0 + ra (cos θ ex + sin θ ey)`,
//!
//! `c2 t² + c1(θ) t + c0(θ) = 0`, `c2 = 1 − (da·db)²`, `c1 = 2 (w·da − (w·db)(da·db))`,
//! `c0 = |w|² − (w·db)² − rb²`,
//!
//! so every ruling of the first cylinder meets the second in at most two points, real where the
//! discriminant `D(θ) = c1² − 4 c2 c0` is not negative. Where `D > 0` for every `θ` the
//! intersection is two closed loops `t±(θ)`; otherwise each arc `[θ0, θ1]` where `D > 0` carries
//! one closed loop, the two roots joining where `D` vanishes. On such an arc
//! `θ = θ0 + (θ1 − θ0)(1 − cos φ)/2` with `t = (−c1 + sgn(sin φ) √D)/(2 c2)` runs once round the
//! loop as `φ` runs round the circle, smooth through both folds, since `√D` goes as
//! `|sin(φ/2)|` and `|cos(φ/2)|` there.
//!
//! The boolean takes the section only where the march cannot: when every loop crosses, at every
//! point, at less than the march's start gate (`TRANSVERSE_SEED_CROSS`). Every pair the march reads
//! today stays the march's, so no section that builds today changes.
//!
//! This is what the marcher cannot see for two cylinders overlapping by a hair: the angle between
//! the surfaces along such a sliver's loop never exceeds `√(2δ / r)` for an overlap `δ`, below the
//! start gate's `1e-2` for `δ < 5e-5 r`, so the march finds no start and the bodies read as apart.
//!
//! Each loop is a closed quintic interpolant through stations of the exact curve, refined until the
//! exact curve lies within `tolerance` of it at every mid-station. The section answers
//! only where both carriers are cylinders to `tolerance`, the axes are not parallel, the overlap is
//! deeper than a few tolerances (a contact within the tangency band stays the marcher's, as before)
//! and no two loops come within the band of each other (a node, where the curve crosses itself, is
//! left to the lanes that handle it); anything else is `None`, the paths taken before.
use super::*;

#[path = "cylinder_pair/near_node.rs"]
mod near_node;

/// `BREP_CYLINDER_PAIR_SECTION`: on by default; `=0` leaves two cylinders to the marcher.
pub(super) fn cylinder_pair_section_enabled() -> bool {
    crate::switch!("BREP_CYLINDER_PAIR_SECTION", true)
}

/// A carrier's cylinder: a point of its axis, the unit axis, its radius; `None` unless the surface
/// is one to `band` everywhere on a grid of its domain.
fn cylinder_of(surface: &NurbsSurface, analytic: &AnalyticSurface, tolerance: f64, gate: RuledGate, band: f64) -> Option<(Vec3, Vec3, f64)> {
    let (frame, rho0, rho1, _) = ruled_revolution_data(analytic, tolerance, gate)?;
    if (rho0 - rho1).abs() > band || rho0 <= band {
        return None;
    }
    let axis = frame.axis.normalized().ok()?;
    let ([u0, u1], [v0, v1]) = (surface.domain_u().ok()?, surface.domain_v().ok()?);
    for i in 0..=6 {
        for j in 0..=6 {
            let point = surface.evaluate(u0 + (u1 - u0) * i as f64 / 6.0, v0 + (v1 - v0) * j as f64 / 6.0).ok()?;
            if (off_axis(point, frame.origin, axis) - rho0).abs() > band {
                return None;
            }
        }
    }
    Some((frame.origin, axis, rho0))
}

thread_local! {
    /// Why the last pair on this thread was left to the other lanes, for the census.
    static DECLINE: std::cell::Cell<&'static str> = const { std::cell::Cell::new("declined") };
}

fn debug() -> bool {
    crate::env_read::var_os("BREP_DEBUG_CYLINDER_PAIR").is_some()
}

fn off_axis(point: Vec3, origin: Vec3, axis: Vec3) -> f64 {
    let d = point.sub(origin);
    d.sub(axis.scale(d.dot(axis))).length()
}

/// The pair's quadratic along the first cylinder's rulings.
struct Pair {
    a0: Vec3,
    da: Vec3,
    ex: Vec3,
    ey: Vec3,
    ra: f64,
    b0: Vec3,
    db: Vec3,
    rb: f64,
    c2: f64,
}

impl Pair {
    fn ruling(&self, theta: f64) -> Vec3 {
        self.a0.add(self.ex.scale(self.ra * theta.cos())).add(self.ey.scale(self.ra * theta.sin()))
    }

    /// `(c1, c0)` at `θ`.
    fn coefficients(&self, theta: f64) -> (f64, f64) {
        let w = self.ruling(theta).sub(self.b0);
        let (wa, wb, ab) = (w.dot(self.da), w.dot(self.db), self.da.dot(self.db));
        (2.0 * (wa - wb * ab), w.dot(w) - wb * wb - self.rb * self.rb)
    }

    fn discriminant(&self, theta: f64) -> f64 {
        let (c1, c0) = self.coefficients(theta);
        c1 * c1 - 4.0 * self.c2 * c0
    }

    /// The point on the ruling at `θ`, on the root `sign` picks (`√D` scaled by `sign`).
    fn point(&self, theta: f64, sign: f64) -> Vec3 {
        let (c1, _) = self.coefficients(theta);
        let root = self.discriminant(theta).max(0.0).sqrt();
        let t = (-c1 + sign * root) / (2.0 * self.c2);
        self.ruling(theta).add(self.da.scale(t))
    }

    /// The overlap's depth at `θ`: how far inside the second cylinder the ruling's midpoint between
    /// the two roots lies (the sliver's thickness there).
    fn depth(&self, theta: f64) -> f64 {
        let mid = self.point(theta, 0.0);
        self.rb - off_axis(mid, self.b0, self.db)
    }
}

/// The closed loop `point(φ)` over `φ ∈ [0, 2π)` as a closed quintic, refined until the exact curve
/// lies within `bar` of it at every mid-station; `None` when no station count up to the cap does.
fn closed_fit(point: impl Fn(f64) -> Vec3, bar: f64) -> Option<NurbsCurve> {
    let tau = std::f64::consts::TAU;
    let mut count = 32usize;
    while count <= 512 {
        let stations: Vec<Vec3> = (0..count).map(|k| point(tau * k as f64 / count as f64)).collect();
        // Chord-length parameters, closing the period back to the first station.
        let mut parameters = vec![0.0];
        for k in 0..count {
            let step = stations[(k + 1) % count].sub(stations[k]).length();
            if step <= 0.0 {
                return None;
            }
            parameters.push(parameters[k] + step);
        }
        let curve = crate::fit::interpolate_curve_closed_of_degree(&stations, &parameters, 5).ok()?;
        let mut worst = 0.0f64;
        for k in 0..count {
            let exact = point(tau * (k as f64 + 0.5) / count as f64);
            let foot = crate::project_point_to_curve(&curve, exact).ok()?;
            worst = worst.max(foot.distance);
        }
        if worst <= bar {
            return Some(curve);
        }
        if debug() {
            eprintln!("cylinder pair: {count} stations miss by {worst:.3e} (bar {bar:.1e})");
        }
        count *= 2;
    }
    None
}

/// The section of two cylinders with non-parallel axes, or `None` (see the module).
///
/// `BREP_CYLINDER_PAIR_CENSUS=<dir>` appends one line per cylinder pair the switch admits to
/// `<dir>/cylinder-pair-<pid>.txt`: `section <loops>` where the closed form answered; `marched`
/// where every loop is one the march starts on; `mixed` where some are and some lie under the
/// gate; `declined` for anything else left to the other lanes (parallel, apart, a contact, a node).
pub(super) fn intersect_cylinder_pair(
    surface_a: &NurbsSurface,
    surface_b: &NurbsSurface,
    a: &AnalyticSurface,
    b: &AnalyticSurface,
    tolerance: f64,
    gate: RuledGate,
) -> Option<Vec<NurbsCurve>> {
    if !cylinder_pair_section_enabled() {
        return None;
    }
    DECLINE.with(|d| d.set("declined"));
    let curves = section(surface_a, surface_b, a, b, tolerance, gate, true);
    if let Some(dir) = crate::env_read::var_os("BREP_CYLINDER_PAIR_CENSUS") {
        use std::io::Write;
        let path = std::path::Path::new(&dir).join(format!("cylinder-pair-{}.txt", std::process::id()));
        if let Ok(mut file) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
            let line = match &curves {
                Some(curves) => format!("section {}\n", curves.len()),
                None => format!("{}\n", DECLINE.with(|d| d.get())),
            };
            // One write per line, so lines from concurrent threads do not interleave.
            let _ = file.write_all(line.as_bytes());
        }
    }
    curves
}

fn section(
    surface_a: &NurbsSurface,
    surface_b: &NurbsSurface,
    a: &AnalyticSurface,
    b: &AnalyticSurface,
    tolerance: f64,
    gate: RuledGate,
    only_below_gate: bool,
) -> Option<Vec<NurbsCurve>> {
    let tau = std::f64::consts::TAU;
    let band = tolerance.max(1e-12);
    let first = cylinder_of(surface_a, a, tolerance, gate, band)?;
    let second = cylinder_of(surface_b, b, tolerance, gate, band)?;
    if only_below_gate && crate::switch!("BREP_CYLINDER_PAIR_RESOLVED_NODE", true) {
        if let Some(curves) = near_node::section(surface_a, surface_b, first, second, tolerance) {
            if debug() {
                eprintln!("cylinder pair: retained {} regular loops near a node", curves.len());
            }
            return Some(curves);
        }
    }
    // Parameterize on the thinner cylinder: its rulings are the shorter chords through the other.
    let ((a0, da, ra), (b0, db, rb)) = if first.2 <= second.2 { (first, second) } else { (second, first) };
    let ab = da.dot(db);
    let c2 = 1.0 - ab * ab;
    // Parallel axes (lines or nothing) are the parallel lanes' business.
    if c2 <= 1e-6 {
        return None;
    }
    let ex = {
        let trial = if da.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
        trial.sub(da.scale(trial.dot(da))).normalized().ok()?
    };
    let ey = da.cross(ex);
    let pair = Pair { a0, da, ex, ey, ra, b0, db, rb, c2 };
    // The discriminant round the circle, to find where the rulings meet the other cylinder.
    const N: usize = 2048;
    let thetas: Vec<f64> = (0..N).map(|k| tau * k as f64 / N as f64).collect();
    let values: Vec<f64> = thetas.iter().map(|&t| pair.discriminant(t)).collect();
    if values.iter().all(|&v| v <= 0.0) {
        // No ruling crosses: apart, or touching within the sampling. Either is the marcher's call.
        return None;
    }
    // A node or a contact: anywhere the two roots come within the tangency band of each other
    // without parting (a local minimum of D that is small but not where a loop closes), or a
    // local maximum of D small but negative (two loops all but touching), the section is singular
    // and stays with the lanes that read it.
    let near = |v: f64| v.abs().sqrt() / c2 <= 16.0 * (8.0 * rb.max(ra) * band).sqrt();
    for k in 0..N {
        let (prev, here, next) = (values[(k + N - 1) % N], values[k], values[(k + 1) % N]);
        // A minimum AT zero is a double root (the node of two cylinders of one radius on meeting
        // axes, sampled exactly at its tangent point).
        let minimum = here <= prev && here <= next && here >= 0.0;
        let maximum = here >= prev && here >= next && here < 0.0;
        if (minimum || maximum) && near(here) {
            if debug() {
                eprintln!("cylinder pair: singular at θ {:.4} (D {here:.3e})", thetas[k]);
            }
            return None;
        }
    }
    let mut loops: Vec<Loop> = Vec::new();
    if values.iter().all(|&v| v > 0.0) {
        // The thinner cylinder passes right through: two loops, one per root.
        loops.push(Loop::Through(1.0));
        loops.push(Loop::Through(-1.0));
        return fit_loops(&pair, &loops, tolerance, only_below_gate);
    }
    // Arcs of θ where D > 0, each found from a sample where D ≤ 0 so none wraps the seam.
    let start = (0..N).find(|&k| values[k] <= 0.0)?;
    let root = |lo: f64, hi: f64| {
        // D changes sign on [lo, hi]: bisect to round-off.
        let (mut lo, mut hi) = (lo, hi);
        let positive_at_hi = pair.discriminant(hi) > 0.0;
        for _ in 0..200 {
            let mid = 0.5 * (lo + hi);
            if mid <= lo || mid >= hi {
                break;
            }
            if (pair.discriminant(mid) > 0.0) == positive_at_hi {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        0.5 * (lo + hi)
    };
    let mut k = 0;
    while k < N {
        let index = (start + k) % N;
        let next = (start + k + 1) % N;
        if values[index] <= 0.0 && values[next] > 0.0 {
            let theta0 = root(thetas[index], thetas[index] + tau / N as f64);
            // Walk to the arc's end.
            let mut j = k + 1;
            while j < N && values[(start + j) % N] > 0.0 {
                j += 1;
            }
            let last = thetas[(start + j - 1) % N];
            let last = if last < theta0 { last + tau } else { last };
            let theta1 = {
                let (lo, hi) = (last, last + tau / N as f64);
                // D falls from positive to not positive on [lo, hi].
                let (mut lo, mut hi) = (lo, hi);
                for _ in 0..200 {
                    let mid = 0.5 * (lo + hi);
                    if mid <= lo || mid >= hi {
                        break;
                    }
                    if pair.discriminant(mid) > 0.0 {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                0.5 * (lo + hi)
            };
            let span = theta1 - theta0;
            let theta = |phi: f64| theta0 + span * (1.0 - phi.cos()) / 2.0;
            // A contact within the tangency band is left as it was: the depth of the overlap
            // across the arc must stand clear of the tolerance.
            let deepest = (0..=64).map(|i| pair.depth(theta(std::f64::consts::PI * i as f64 / 64.0))).fold(0.0f64, f64::max);
            if deepest <= 4.0 * band {
                if debug() {
                    eprintln!("cylinder pair: a contact {deepest:.3e} deep, within the band");
                }
                return None;
            }
            loops.push(Loop::Arc { theta0, span });
            k = j;
        } else {
            k += 1;
        }
    }
    if loops.is_empty() {
        return None;
    }
    fit_loops(&pair, &loops, tolerance, only_below_gate)
}

/// One loop of the section: a whole root `t±(θ)` round the circle, or the arc `[θ0, θ0 + span]`
/// of `θ` where both roots are real, run round through its two folds.
enum Loop {
    Through(f64),
    Arc { theta0: f64, span: f64 },
}

impl Pair {
    /// The point at `φ ∈ [0, 2π)` round `lp`.
    fn loop_point(&self, lp: &Loop, phi: f64) -> Vec3 {
        match *lp {
            Loop::Through(sign) => self.point(phi, sign),
            Loop::Arc { theta0, span } => self.point(theta0 + span * (1.0 - phi.cos()) / 2.0, if phi.sin() >= 0.0 { 1.0 } else { -1.0 }),
        }
    }

    /// `|n_a × n_b|` at a point of both cylinders: the angle at which they cross there.
    fn crossing(&self, point: Vec3) -> f64 {
        let radial = |origin: Vec3, axis: Vec3| {
            let d = point.sub(origin);
            d.sub(axis.scale(d.dot(axis))).normalized().ok()
        };
        match (radial(self.a0, self.da), radial(self.b0, self.db)) {
            (Some(na), Some(nb)) => na.cross(nb).length(),
            _ => 0.0,
        }
    }
}

/// The loops as curves. With `only_below_gate`, the boolean's form: only a pair whose every loop
/// crosses everywhere at less than the march's start gate (`TRANSVERSE_SEED_CROSS`) is answered,
/// the pair the march cannot start on; any other pair is the march's, as it always was, so no
/// section the march reads today changes.
fn fit_loops(pair: &Pair, loops: &[Loop], tolerance: f64, only_below_gate: bool) -> Option<Vec<NurbsCurve>> {
    let tau = std::f64::consts::TAU;
    if only_below_gate {
        let steep = loops
            .iter()
            .filter(|lp| (0..256).map(|k| pair.crossing(pair.loop_point(lp, tau * k as f64 / 256.0))).fold(0.0f64, f64::max) >= crate::TRANSVERSE_SEED_CROSS)
            .count();
        if steep > 0 {
            // A pair with a loop the march can start on is the march's, whole. Where another of
            // its loops lies under the gate (a deep crossing on one side, a hair on the other)
            // the march still misses that one: counted apart, for the second attempt to take.
            DECLINE.with(|d| d.set(if steep < loops.len() { "mixed" } else { "marched" }));
            if debug() {
                eprintln!("cylinder pair: {steep} of {} loops the march's", loops.len());
            }
            return None;
        }
    }
    loops.iter().map(|lp| closed_fit(|phi| pair.loop_point(lp, phi), tolerance)).collect()
}

