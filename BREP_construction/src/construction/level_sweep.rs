//! Which edges of a part turn's profile sweep a flat face.
//!
//! An edge square to the axis sweeps a plane, a leaning one a cone, however
//! small the lean. An edge is taken as square only when its lean cannot be
//! told from noise at the model's resolution `r`: its two ends lie within `r`
//! of one level along the axis. A drawn profile states a coarser precision
//! ([`drawn_precision`]), used in place of `r`. The bound is a length, so it does not grow
//! with the edge as a fixed angle does.
//!
//! Edges that follow each other are levelled together, so the bound holds for
//! the whole run: a shallow slope cut into many short edges is still a slope.
//! A run that turns back on itself is the two sides of a body thinner than
//! `r`, and one level for both would leave nothing of it. In either case only
//! the edges that are level to rounding keep their plane.
use super::{is_segment, NurbsCurve, Vec3};

/// Off: any edge within 1e-3 of slope is levelled, whatever that moves.
///
/// The limit left when on: a DRAWN profile (the named entries, which the
/// revolve feature builds through) still has a real lean under 1e-5, or under
/// ten `r` on a small model, levelled to a plane without a word, since that is
/// the precision of a sketch's joints. The unnamed entries level under `r`
/// alone.
pub(super) fn enabled() -> bool {
    crate::switch!("BREP_REVOLVE_LEVEL_BY_R", true)
}

/// How well a drawn profile's points are known, never less than `r`: its joints
/// may stand open by `TOLERANCE`, which a solved sketch does use, and noise of
/// that size on an edge meant square to the axis must not make it a cone. On a
/// small model that length would be a real lean, so ten `r` caps it.
pub(super) fn drawn_precision(r: f64) -> f64 {
    super::TOLERANCE.min(10.0 * r).max(r)
}

struct Lean {
    /// Along the axis, at the start and at the end.
    ends: [f64; 2],
    direction: Vec3,
    /// The rounding of the two levels.
    ulps: f64,
}

/// For each curve, whether its swept face is a plane. `on_axis` curves sweep
/// nothing.
pub(super) fn level_curves(
    curves: &[NurbsCurve],
    on_axis: &[bool],
    axis_point: Vec3,
    axis: Vec3,
    r: f64,
) -> Result<Vec<bool>, String> {
    let count = curves.len();
    let mut leans = Vec::with_capacity(count);
    for (curve, on_axis) in curves.iter().zip(on_axis) {
        if *on_axis || !is_segment(curve) {
            leans.push(None);
            continue;
        }
        let [start, end] = curve.domain()?;
        let (a, b) = (curve.evaluate(start)?.sub(axis_point), curve.evaluate(end)?.sub(axis_point));
        let ends = [a.dot(axis), b.dot(axis)];
        let direction = b.sub(a);
        leans.push((direction.length() > r && (ends[1] - ends[0]).abs() <= r).then(|| Lean {
            ends,
            direction,
            ulps: 1e-12 * (1.0 + a.length().max(b.length())),
        }));
    }
    let mut level: Vec<bool> = leans.iter().map(Option::is_some).collect();
    // Start behind a curve that is in no run, so that no run is cut in two.
    let first = leans.iter().position(Option::is_none).unwrap_or(0);
    let mut step = 0;
    while step < count {
        let run: Vec<(usize, &Lean)> = (step..count)
            .map(|k| (first + k) % count)
            .map_while(|index| leans[index].as_ref().map(|lean| (index, lean)))
            .collect();
        step += run.len().max(1);
        let heights = || run.iter().flat_map(|(_, lean)| lean.ends);
        let span = heights().fold(f64::NEG_INFINITY, f64::max) - heights().fold(f64::INFINITY, f64::min);
        let onward = run.windows(2).all(|pair| pair[0].1.direction.dot(pair[1].1.direction) > 0.0);
        if span <= r && onward {
            continue;
        }
        for (index, lean) in &run {
            level[*index] = (lean.ends[1] - lean.ends[0]).abs() <= lean.ulps;
        }
    }
    Ok(level)
}

