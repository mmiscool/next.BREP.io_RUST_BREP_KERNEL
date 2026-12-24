//! `BREP_PROJECTION_BOUNDARY_FREE_AXIS` (default off; found on a chamfer that
//! did not finish). A seeded surface Newton walk whose iterate reaches an open parameter boundary keeps
//! taking the coupled 2-D step: the clamped coordinate is pinned by `fit_parameter`, but the free
//! coordinate's step was solved as if the clamped one could still move, so the walk stalls (or
//! cycles) short of the boundary's own stationarity `S_free · (S - p) = 0`. On that chamfer's track 6,924
//! of 10,472 seeded feet stopped on `u = 1` with the free-axis residual over 1e-7 while a fresh
//! search found a nearer foot on the same boundary.
//!
//! After the ordinary walk, and only when it ends exactly on one open boundary (not a corner)
//! with the free-axis residual over the walk's tolerance, this solves the free axis alone along
//! that boundary (1-D Newton). If the clamped axis's descent then points back inside, one
//! ordinary walk runs from that point. The result replaces the walk's only when it is strictly
//! nearer the target and its foot moved by more than the tolerance: on any doubt the ordinary walk's answer is returned, and nothing refuses.
//! The walk's `converged` flag is kept as it was: callers read it to decide whether to run their
//! dense-grid rescue, which may still find a nearer interior foot.
use std::cell::Cell;

use super::NewtonResult;
use crate::{NurbsSurface, Vec3};

const MAX_FREE_ITERATIONS: usize = 50;

thread_local! {
    static INSIDE: Cell<bool> = const { Cell::new(false) };
    /// [entered (stalled on one open boundary), taken, released into a walk, declined] on this thread.
    static COUNTS: Cell<[u64; 4]> = const { Cell::new([0; 4]) };
}

fn count(index: usize) {
    COUNTS.with(|counts| {
        let mut read = counts.get();
        read[index] += 1;
        counts.set(read);
    });
}

/// This thread's polish counts since the last call: [entered, taken, released, declined].
pub fn take_counts() -> [u64; 4] {
    COUNTS.with(|counts| counts.replace([0; 4]))
}

pub(super) fn enabled() -> bool {
    switch!("BREP_PROJECTION_BOUNDARY_FREE_AXIS", false)
}

/// Which axis the walk's answer is pinned on: `Some(true)` = u on an open bound (v free),
/// `Some(false)` = v on an open bound (u free); `None` = interior or a corner.
fn pinned(u: f64, v: f64, domains: [f64; 4], closed_u: bool, closed_v: bool) -> Option<bool> {
    let [u0, u1, v0, v1] = domains;
    let on_u = !closed_u && (u == u0 || u == u1);
    let on_v = !closed_v && (v == v0 || v == v1);
    match (on_u, on_v) {
        (true, false) => Some(true),
        (false, true) => Some(false),
        _ => None,
    }
}

/// The free-axis residual `|S_free · (S - p)| / |S_free|` and the clamped axis's descent pointing
/// inside, at `(u, v)` pinned on `u_pinned`'s axis.
fn read(surface: &NurbsSurface, point: Vec3, u: f64, v: f64, u_pinned: bool, domains: [f64; 4])
    -> Option<(f64, bool, f64)> {
    let d = surface.derivatives_small(u, v, 1).ok()?;
    let residual = d[0][0].sub(point);
    let (free, clamped) = if u_pinned { (d[0][1], d[1][0]) } else { (d[1][0], d[0][1]) };
    let length = free.length();
    if !(length > 0.0) {
        return None;
    }
    let [u0, _, v0, _] = domains;
    // Descent along the clamped axis is -clamped·residual; inside is +t at the low bound and -t at
    // the high one.
    let descent = -clamped.dot(residual);
    let at_low = if u_pinned { u == u0 } else { v == v0 };
    let inward = if at_low { descent > 0.0 } else { descent < 0.0 };
    Some((free.dot(residual).abs() / length, inward, residual.length_squared()))
}

/// Polish the walk's answer `best`; `walk` reruns the ordinary walk from a seed.
#[allow(clippy::too_many_arguments)]
pub(super) fn polish(
    surface: &NurbsSurface, point: Vec3, best: NewtonResult, domains: [f64; 4], closed_u: bool, closed_v: bool,
    linear_tolerance: f64, walk: impl Fn(f64, f64) -> Result<NewtonResult, String>,
) -> NewtonResult {
    if INSIDE.with(|inside| inside.get()) {
        return best;
    }
    let Some(u_pinned) = pinned(best.u, best.v, domains, closed_u, closed_v) else { return best };
    let tolerance = linear_tolerance.max(64.0 * f64::EPSILON * point.length());
    let Some((free_residual, _, _)) = read(surface, point, best.u, best.v, u_pinned, domains) else { return best };
    if free_residual <= tolerance || best.distance_squared.sqrt() <= linear_tolerance {
        return best;
    }
    count(0);
    let [u0, u1, v0, v1] = domains;
    let (lo, hi, closed_free) = if u_pinned { (v0, v1, closed_v) } else { (u0, u1, closed_u) };
    let (mut u, mut v) = (best.u, best.v);
    let mut found = best;
    for _ in 0..MAX_FREE_ITERATIONS {
        let Ok(d) = surface.derivatives_small(u, v, 2) else { break };
        let residual = d[0][0].sub(point);
        let distance_squared = residual.length_squared();
        if distance_squared < found.distance_squared {
            found = NewtonResult { u, v, distance_squared, converged: false };
        }
        let (first, second) = if u_pinned { (d[0][1], d[0][2]) } else { (d[1][0], d[2][0]) };
        let length_squared = first.length_squared();
        if !(length_squared > 0.0) {
            break;
        }
        let g = first.dot(residual);
        if g.abs() / length_squared.sqrt() <= tolerance {
            break;
        }
        let h = second.dot(residual) + length_squared;
        // A negative curvature term is no Newton step; take the Gauss-Newton one instead.
        let step = if h > 0.0 { -g / h } else { -g / length_squared };
        let step = step.clamp(-(hi - lo) / 4.0, (hi - lo) / 4.0);
        let t = if u_pinned { v } else { u };
        let next = super::fit_parameter(t + step, lo, hi, closed_free);
        if (next - t).abs() <= 1e-15 * (hi - lo) {
            break;
        }
        if u_pinned { v = next } else { u = next }
    }
    let Some((_, inward, _)) = read(surface, point, found.u, found.v, u_pinned, domains) else {
        count(3);
        return best;
    };
    if inward {
        count(2);
        INSIDE.with(|inside| inside.set(true));
        let released = walk(found.u, found.v);
        INSIDE.with(|inside| inside.set(false));
        if let Ok(released) = released {
            if released.distance_squared < found.distance_squared {
                found = released;
            }
        }
    }
    // Taken only when strictly nearer AND the foot itself moved by more than the tolerance: a
    // rounding-level gain is noise and would only churn answers downstream.
    let moved = match (surface.evaluate(found.u, found.v), surface.evaluate(best.u, best.v)) {
        (Ok(a), Ok(b)) => a.sub(b).length() > tolerance,
        _ => false,
    };
    if moved && found.distance_squared.is_finite() && found.distance_squared < best.distance_squared {
        count(1);
        found.converged = best.converged;
        found
    } else {
        count(3);
        best
    }
}

