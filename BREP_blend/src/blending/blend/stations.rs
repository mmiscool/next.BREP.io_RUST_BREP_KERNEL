mod wall_samples;
mod analytic_foot;
mod torus_plane;
pub mod analytic_rim;
pub(in crate::blend) use analytic_rim::net_bound;
pub mod analytic_network;
pub mod analytic_arc;
pub mod stationary_ball;
mod offset_memo;

use crate::{KernelRefusal, KernelStage, OrRefuse, RefusalClass};
use crate::topology::{BrepSolid, CoedgeRecord, EdgeRecord, FaceRecord};
use crate::offset_point::StationaryChart;
use crate::{fit, NurbsCurve, NurbsSurface, OffsetEvaluator, OffsetNormal, Vec3, Vec4};

/// Fixed uniform station count still used by the OPEN-edge and
/// edge-preserving marches (edge/support.rs, edge/keep.rs).  The CLOSED
/// general march is adaptive — see [`SEED_INTERVALS`] / `MAX_STATIONS`.
pub const STATIONS: usize = 64;

/// Ceiling for the OPEN march's measured refinement ([`STATIONS`] doubled
/// twice).  A stripe that still misses its bar here keeps its best rung rather
/// than refusing: the cap is a COST decision, not an accuracy one -- the rail
/// reading is still falling at 256 (1.419e-6 / 3.534e-7 / 3.019e-8 on the
/// notched cap's lobe) and the spans it buys are paid for by every stage
/// downstream.
pub(super) const MAX_OPEN_STATIONS: usize = 256;
pub const NEWTON_ITERATIONS: usize = 24;
pub const FIT_DEGREE: usize = 3;

/// Uniform seed intervals for sagitta-driven refinement. A span/16 step keeps
/// continuation inside the tangency Newton solver's convergence basin.
pub const SEED_INTERVALS: usize = 16;

/// Shared depth budget for sagitta refinement and Newton step-halving retries.
pub const MAX_REFINEMENT_DEPTH: usize = 4;


/// How an open march's local station refinement ended
/// (`crate::blend::edge::support::march_open_stations_ending`'s `refine_bar`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(in crate::blend) enum StationRefineExit {
    /// No refinement was asked for.
    #[default]
    NotAsked,
    /// Every checked interval's mid-span station sits within the bar of
    /// the cubic the neighbouring stations predict there.
    Converged,
    /// A round's worst miss did not fall below 0.9 of the previous round's.
    NoProgress,
    /// The rounds ran out with misses left.
    RoundBudget,
    /// Inserting the next round's stations would pass the station ceiling.
    StationCeiling,
}

/// What an open march's local refinement did: its exit, the stations it
/// inserted, and the worst mid-span miss still over the bar when it did not
/// converge (with the edge parameter where it sits).
#[derive(Clone, Copy, Debug, Default)]
pub struct StationRefinement {
    pub(in crate::blend) exit: StationRefineExit,
    pub(in crate::blend) inserted: usize,
    pub(in crate::blend) worst_miss: f64,
    pub(in crate::blend) worst_t: f64,
    /// Stations inserted exactly where a contact crosses its carrier's domain
    /// boundary in a bounded direction (the rail passes from the carrier onto
    /// its tangent-plane continuation, a curvature jump the row fit breaks
    /// at: `fit_open_rows_breaking_at`). Up to four, in station order.
    pub(in crate::blend) boundary_breaks: [Option<usize>; 4],
    /// Every station the boundary insertion added (the crossings and their
    /// plain neighbours), in station order; the rows fit drops the ones whose
    /// chord parameter would not increase (`network.rs`). At most five per
    /// crossing.
    pub(in crate::blend) boundary_inserted: [usize; 20],
    pub(in crate::blend) boundary_inserted_count: usize,
}

/// Rounds of local station refinement an open march may take: each halves
/// the spacing of the intervals that still miss, so six rounds reach 1/64 of
/// the uniform spacing where it is needed.
pub const REFINE_ROUNDS: usize = 6;

/// The station ceiling of a refined open march, as a multiple of its uniform
/// station count.
pub(in crate::blend) const REFINE_STATION_FACTOR: usize = 4;

#[derive(Clone, Copy, Debug)]
pub struct Station {
    pub uv1: [f64; 2],
    pub uv2: [f64; 2],
    pub p1: Vec3,
    pub p2: Vec3,
    pub center: Vec3,
    /// cos(α/2), the middle-row weight (4.9.3).
    pub weight: f64,
    /// Tangent-plane intersection point in the section (the arc's middle
    /// control point before weighting).
    pub apex: Vec3,
}

/// The blend march's normal convention: the bare `S_u × S_v` through the C¹
/// domain extension, with the orientation carried in the SIGN OF ρ rather than
/// in the face's `same_sense` (`signed_radii`). That is the shared evaluator's
/// [`OffsetNormal::Raw`] lane; this is its adapter.
pub fn raw_normal(surface: &NurbsSurface, u: f64, v: f64) -> Result<Vec3, KernelRefusal> {
    blend_offset(surface).normal(u, v).or_refuse(KernelStage::Refine, "normal")
}

/// The march's pointwise offset evaluator for one support carrier.
///
/// `center = p + ρ·n` at `stations.rs`'s tangency residual IS an offset-surface
/// evaluation, and requiring the two supports' centres to coincide IS
/// intersecting the two offset surfaces — pointwise, without ever materializing
/// one. Routing it through the shared evaluator says so in code. The march must
/// NOT inherit [`OffsetNormal::FaceStable`]'s singular recovery — a nudged
/// normal would silently change a residual whose bar is `1e-11·(1 + scale)`.
/// Where `S_u × S_v` vanishes, the `Raw` lane reads the cross product's own
/// one-sided limit instead (a support extruded from a profile with a stationary
/// vertex is regular there), and refuses only where no regular point is in
/// reach. Past such a boundary its POINT moves along the same limit, so an
/// overshoot station seated beyond the vertex solves on the face's
/// continuation rather than on a Jacobian column of zeros. Near it the vanishing
/// partial is read from the control net's differences, so the normal's rounding
/// stays below that bar up to the isoline, and the station Newton steps that
/// parameter in a regular chart ([`station_charts`]).
pub(super) fn blend_offset(surface: &NurbsSurface) -> OffsetEvaluator<'_> {
    OffsetEvaluator::new("blend_march", surface, OffsetNormal::Raw)
}

/// The section plane at `t` of a march along `edge` whose stations are
/// `station_step` apart in `t`: the extended point and the edge's unit tangent,
/// read as the one-sided limit where the parameterization is stationary.
///
/// Past a STATIONARY open end the extended point does not move
/// (`P(end) + C'(end)·(t − end)` with `C'(end) = 0`), so every overshoot station
/// would solve on the vertex's own section plane: the chain window's chord
/// parameters repeat, and the open march's rows stand still past the vertex. The
/// overshoot exists to seat the rolling ball's contacts BEYOND the vertex, and a
/// stationary parameterization is a degenerate parameterization of a regular
/// curve, not a degenerate curve: the curve still has a direction there (the
/// one-sided limit) and only its speed is missing. So the section advances along
/// that limit by the chord the march was using, the distance between the vertex
/// station and the station one step inside it, per station step. That keeps the
/// station spacing continuous across the vertex; the regular twin's own
/// extension (a line at constant speed) is the same rule. A regular end is
/// untouched, to the bit. `site` names the march in a refusal.
pub fn march_section(
    edge: &EdgeRecord,
    t: f64,
    station_step: f64,
    site: &str,
) -> Result<(Vec3, Vec3), KernelRefusal> {
    let named = |error: String| format!("{site}: edge {}: {error}", edge.id);
    let (point, tangent) = edge
        .curve
        .point_and_unit_tangent_extended(t, edge.t0, edge.t1)
        .map_err(named).or_refuse(KernelStage::Refine, "map_err")?;
    let Some(boundary) = edge.curve.stationary_open_end(t).map_err(named).or_refuse(KernelStage::Refine, "map_err")? else {
        return Ok((point, tangent));
    };
    let [start, end] = edge.curve.domain().map_err(named).or_refuse(KernelStage::Refine, "map_err")?;
    let outward = if t < boundary { -1.0 } else { 1.0 };
    let previous = (boundary - outward * station_step).clamp(start, end);
    let chord = point
        .sub(edge.curve.evaluate(previous).map_err(named).or_refuse(KernelStage::Refine, "map_err")?)
        .length();
    let steps = (t - boundary).abs() / station_step;
    Ok((point.add(tangent.scale(outward * steps * chord)), tangent))
}

/// Evaluate a coedge's pcurve at the EDGE parameter, honouring traversal
/// direction, and return the face (u, v).
pub fn edge_uv_on_face(
    coedge: &CoedgeRecord,
    edge: &EdgeRecord,
    t: f64,
) -> Result<[f64; 2], KernelRefusal> {
    let [p0, p1] = coedge.pcurve.domain().or_refuse(KernelStage::Refine, "domain")?;
    let span = edge.t1 - edge.t0;
    let fraction = if span.abs() <= 1e-15 {
        0.0
    } else {
        ((t - edge.t0) / span).clamp(0.0, 1.0)
    };
    let parameter = if coedge.forward {
        p0 + (p1 - p0) * fraction
    } else {
        p1 - (p1 - p0) * fraction
    };
    let point = coedge.pcurve.evaluate(parameter).or_refuse(KernelStage::Refine, "evaluate")?;
    Ok([point.x, point.y])
}

pub struct BlendMate<'a> {
    pub face: &'a FaceRecord,
    pub coedge: &'a CoedgeRecord,
    pub loop_index: usize,
    /// Signed radius ρ: center = p + ρ·n_raw(p).
    pub rho: f64,
}

/// Full evaluation of the tangency system (4.9.2) + (4.9.5) at
/// uv = (u, v, a, b): the residual plus every by-product the station
/// construction needs — contact points, ball center, and the RAW surface
/// normals the residual computed anyway.  The solvers hand back the LAST
/// converged evaluation so accepted stations are built without
/// re-evaluating either surface (OCCT's `ComputeValues` unchanged-argument
/// guard, filleting study §6 lesson 8).
pub(super) struct TangencyState {
    pub(super) residual: [f64; 4],
    pub(super) p1: Vec3,
    pub(super) p2: Vec3,
    pub(super) center: Vec3,
    pub(super) n1: Vec3,
    pub(super) n2: Vec3,
}

pub fn tangency_state(
    first: &NurbsSurface,
    second: &NurbsSurface,
    rho: [f64; 2],
    uv: [f64; 4],
    section_point: Vec3,
    section_tangent: Vec3,
) -> Result<TangencyState, KernelRefusal> {
    // The two offset evaluations the whole residual is built from. Each is ONE
    // surface evaluation: `deriv1_extended` returns the point together with the
    // partials the normal needs, and its point is bit-identical to
    // `evaluate_extended` because
    // `derivatives_extended(..,0)[0][0] == derivatives_extended(..,1)[0][0]`.
    let first = blend_offset(first).at(uv[0], uv[1], rho[0]).or_refuse(KernelStage::Refine, "at")?;
    let second = blend_offset(second).at(uv[2], uv[3], rho[1]).or_refuse(KernelStage::Refine, "at")?;
    Ok(tangency_from_samples(first, second, section_point, section_tangent))
}

fn tangency_from_samples(
    first: crate::OffsetSample,
    second: crate::OffsetSample,
    section_point: Vec3,
    section_tangent: Vec3,
) -> TangencyState {
    // Coincident ball centres = the two offset surfaces intersect here.
    let center = first.point;
    let mismatch = center.sub(second.point);
    let plane = center.sub(section_point).dot(section_tangent);
    TangencyState {
        residual: [mismatch.x, mismatch.y, mismatch.z, plane],
        p1: first.source,
        p2: second.source,
        center,
        n1: first.normal,
        n2: second.normal,
    }
}

/// A finite-difference column changes only one carrier. Reuse the other
/// carrier's successful base reading, keeping the residual's arithmetic order.
/// This is local to one Newton iteration; it does not approximate a Jacobian
/// or carry a derivative between stations.
fn tangency_column_state(
    surfaces: [&NurbsSurface; 2],
    rho: [f64; 2],
    probe: [f64; 4],
    column: usize,
    base: &TangencyState,
    section_point: Vec3,
    section_tangent: Vec3,
) -> Result<TangencyState, KernelRefusal> {
    let (first, second) = if column < 2 {
        (
            blend_offset(surfaces[0]).at(probe[0], probe[1], rho[0]).or_refuse(KernelStage::Refine, "at")?,
            crate::OffsetSample { source: base.p2, normal: base.n2, point: base.p2.add(base.n2.scale(rho[1])) },
        )
    } else {
        (
            crate::OffsetSample { source: base.p1, normal: base.n1, point: base.center },
            blend_offset(surfaces[1]).at(probe[2], probe[3], rho[1]).or_refuse(KernelStage::Refine, "at")?,
        )
    };
    Ok(tangency_from_samples(first, second, section_point, section_tangent))
}

/// Residual of (4.9.2) + (4.9.5) at uv = (u, v, a, b).
pub fn tangency_residual(
    first: &NurbsSurface,
    second: &NurbsSurface,
    rho: [f64; 2],
    uv: [f64; 4],
    section_point: Vec3,
    section_tangent: Vec3,
) -> Result<([f64; 4], Vec3, Vec3, Vec3), KernelRefusal> {
    if let Some(law) = super::setback::sides() {
        return super::setback::residual_by_sides(law, [first, second], uv, section_point, section_tangent);
    }
    let state = tangency_state(first, second, rho, uv, section_point, section_tangent)?;
    Ok((state.residual, state.p1, state.p2, state.center))
}

/// Newton on (u, v, a, b) with the section plane fixed, returning the
/// converged unknowns together with the tangency state of the FINAL
/// evaluation, so callers never re-evaluate a solved station.
fn solve_station_state(
    first: &NurbsSurface,
    second: &NurbsSurface,
    rho: [f64; 2],
    seed: [f64; 4],
    section_point: Vec3,
    section_tangent: Vec3,
    scale: f64,
) -> Result<([f64; 4], TangencyState), KernelRefusal> {
    if !newton_trace_on() {
        return solve_station_state_traced(first, second, rho, seed, section_point, section_tangent, scale, None);
    }
    let mut trace = NewtonTrace::default();
    let result = solve_station_state_traced(first, second, rho, seed, section_point, section_tangent, scale, Some(&mut trace));
    emit_newton_trace(seed, 1e-11 * (1.0 + scale), &trace, &result);
    result
}

/// Lane G row 3 (2026-10-14, `closed_wall_predict_on`): the station Newton
/// with its Jacobian CARRIED between neighbouring solves (the chord method).
/// The closed-edge wall check solves 31 exact ball centres per interval, each
/// a few thousandths of the edge from the last; the plain solver rebuilds the
/// finite-difference Jacobian (four more evaluations of the tangency system)
/// at every iteration of every one of them, and from the neighbour's (u, v)
/// needs three iterations: eleven evaluations a centre, 7 936 centres on the
/// half torus's two rims, 89 ms. Here the caller hands in the Jacobian the
/// last centre converged with: a chord step with it is taken first, and the
/// Jacobian is rebuilt only when that step did not cut the residual by four
/// (it is then this centre's, kept for the next). With the caller's
/// extrapolated seed ([`MarchFrame::continue_node_predicted`]) a centre
/// converges in two evaluations. The stop is the plain solver's own
/// (`1e-11 · (1 + scale)` on the residual), so a converged centre is the
/// same root to that tolerance, not the same bits; the wall reading judged on
/// those centres moves in its last digits and its verdict does not, which is
/// why this road is behind its switch until its census. Whatever this solver
/// cannot finish on its own (a column the plain solver would step in a
/// stationary chart, a singular Jacobian, the iterations spent) is handed to
/// the plain solver from `fallback_seed`, the seed the plain road used, and
/// the carried Jacobian is dropped.
#[allow(clippy::too_many_arguments)]
pub(in crate::blend) fn solve_station_state_chord(
    first: &NurbsSurface,
    second: &NurbsSurface,
    rho: [f64; 2],
    seed: [f64; 4],
    fallback_seed: [f64; 4],
    section_point: Vec3,
    section_tangent: Vec3,
    scale: f64,
    jacobian: &mut Option<[[f64; 4]; 4]>,
) -> Result<([f64; 4], TangencyState), KernelRefusal> {
    let memo_enabled = offset_memo::enabled();
    let mut memo = memo_enabled.then(|| offset_memo::Samples::new([first, second]));
    let mut read = |uv| match memo.as_mut() {
        Some(samples) => samples.state(rho, uv, section_point, section_tangent),
        None => tangency_state(first, second, rho, uv, section_point, section_tangent),
    };
    let mut uv = seed;
    let tolerance = 1e-11 * (1.0 + scale);
    let mut previous_error = f64::INFINITY;
    let mut evaluations = 0u64;
    // Every failure inside the loop (an unreadable state from the
    // extrapolated seed, a chart the plain solver would step in, a singular
    // Jacobian, the iterations spent) BREAKS to the plain solve from the
    // plain road's own seed, so the predicted road can refuse nothing the
    // plain road would not.
    for _ in 0..NEWTON_ITERATIONS {
        evaluations += 1;
        let Ok(state) = read(uv) else {
            break;
        };
        let error = state.residual.iter().map(|value| value.abs()).fold(0.0, f64::max);
        if error <= tolerance {
            crate::blend::record_count("count.march.tangency_evals", evaluations);
            return Ok((uv, state));
        }
        if !error.is_finite() {
            break;
        }
        if jacobian.is_none() || error > 0.25 * previous_error {
            let mut fresh = [[0.0f64; 4]; 4];
            // Forward always: a stall here (a difference straddling an open
            // domain end, `difference_step`) falls back to the full solve
            // below, which takes the one-sided difference.
            let step = 1e-7;
            let mut readable = true;
            for column in 0..4 {
                let mut probe = uv;
                probe[column] += step;
                evaluations += 1;
                let probed = if memo_enabled { read(probe) } else {
                    tangency_column_state([first, second], rho, probe, column, &state, section_point, section_tangent)
                };
                let Ok(probed) = probed else {
                    readable = false;
                    break;
                };
                for row in 0..4 {
                    fresh[row][column] = (probed.residual[row] - state.residual[row]) / step;
                }
            }
            if !readable {
                break;
            }
            let Ok(charts) = station_charts([first, second], uv, &fresh) else {
                break;
            };
            if charts.iter().any(|chart| chart.is_some()) {
                break;
            }
            *jacobian = Some(fresh);
        }
        previous_error = error;
        let Ok(delta) = fit::solve_small::<4>(jacobian.expect("a fresh or carried Jacobian"), state.residual, 4) else {
            break;
        };
        for (value, correction) in uv.iter_mut().zip(delta) {
            *value -= correction;
        }
    }
    *jacobian = None;
    crate::blend::record_count("count.march.tangency_evals", evaluations);
    crate::blend::record_count("count.closed.march.wall_centre_fallback", 1);
    solve_station_state(first, second, rho, fallback_seed, section_point, section_tangent, scale)
}

/// The forward-difference step of the station Newton's Jacobian.
const DIFFERENCE_STEP: f64 = 1e-7;

/// Each Newton column's parameter domain when that direction is OPEN (not
/// periodic), in column order: the first surface's (u, v), then the second's.
fn open_column_domains(surfaces: [&NurbsSurface; 2]) -> [Option<[f64; 2]>; 4] {
    let mut domains = [None; 4];
    for (index, surface) in surfaces.into_iter().enumerate() {
        let (Ok([u0, u1]), Ok([v0, v1]), Ok((closed_u, closed_v))) =
            (surface.domain_u(), surface.domain_v(), surface.closed_directions())
        else {
            continue;
        };
        domains[2 * index] = (!closed_u).then_some([u0, u1]);
        domains[2 * index + 1] = (!closed_v).then_some([v0, v1]);
    }
    domains
}

/// The Jacobian's difference step for a column at `value`: forward, unless the
/// forward probe would cross an end of the column's open domain, where it is
/// taken backward so both reads lie on the iterate's own side of that end.
///
/// Past an open end a carrier is read on its C¹ extension (the tangent plane
/// along that boundary, `deriv1_extended`), so the offset point's derivative
/// JUMPS there: on a quarter-round past its rim the normal stops turning and
/// the centre moves at half the rate it does just inside (reported 2026-11-16:
/// the concave ring along a rounded rib's foot on a cylinder, whose
/// flush-join station sits 5e-11 inside the round's rim).
/// A forward difference straddling the rim read that half rate, every Newton
/// step overshot by two, and the iterate cycled ±1.4e-10 about the root for
/// all its iterations.
fn difference_step(value: f64, domain: Option<[f64; 2]>) -> f64 {
    match domain {
        Some([low, high]) if (value <= high && value + DIFFERENCE_STEP > high) || (value < low && value + DIFFERENCE_STEP >= low) => -DIFFERENCE_STEP,
        _ => DIFFERENCE_STEP,
    }
}

/// The station Newton, retried once with side-aware differences
/// ([`difference_step`]) when its forward differences do not converge: a
/// solve that converges is the plain forward-difference Newton, bit for bit.
#[allow(clippy::too_many_arguments)]
fn solve_station_state_traced(
    first: &NurbsSurface,
    second: &NurbsSurface,
    rho: [f64; 2],
    seed: [f64; 4],
    section_point: Vec3,
    section_tangent: Vec3,
    scale: f64,
    mut trace: Option<&mut NewtonTrace>,
) -> Result<([f64; 4], TangencyState), KernelRefusal> {
    match solve_station_state_sided(first, second, rho, seed, section_point, section_tangent, scale, false, trace.as_deref_mut()) {
        Err(refusal) if matches!(&refusal.class, crate::RefusalClass::NonConvergence { what } if what == "tangency_newton") => {
            crate::blend::record_count("count.march.sided_newton_retry", 1);
            solve_station_state_sided(first, second, rho, seed, section_point, section_tangent, scale, true, trace)
        }
        result => result,
    }
}

/// The station Newton itself. `trace`, when given, only RECORDS what each
/// iteration read (its residual, the Jacobian's conditioning, the exit); it is
/// never read back, so a traced solve takes exactly the steps an untraced one
/// does.
#[allow(clippy::too_many_arguments)]
fn solve_station_state_sided(
    first: &NurbsSurface,
    second: &NurbsSurface,
    rho: [f64; 2],
    seed: [f64; 4],
    section_point: Vec3,
    section_tangent: Vec3,
    scale: f64,
    sided: bool,
    mut trace: Option<&mut NewtonTrace>,
) -> Result<([f64; 4], TangencyState), KernelRefusal> {
    let memo_enabled = offset_memo::enabled();
    let mut memo = memo_enabled.then(|| offset_memo::Samples::new([first, second]));
    let mut read = |uv| match memo.as_mut() {
        Some(samples) => samples.state(rho, uv, section_point, section_tangent),
        None => tangency_state(first, second, rho, uv, section_point, section_tangent),
    };
    let mut uv = seed;
    let tolerance = 1e-11 * (1.0 + scale);
    // On the retry, each column's open (non-periodic) parameter domain: a
    // difference that would straddle one of its ends is taken on the
    // iterate's own side.
    let open_domains = if sided { open_column_domains([first, second]) } else { [None; 4] };
    let mut evaluations = 0u64;
    for _ in 0..NEWTON_ITERATIONS {
        evaluations += 1;
        let state = match read(uv) {
            Ok(state) => state,
            Err(error) => {
                if let Some(trace) = trace.as_deref_mut() {
                    trace.exit = "state_unreadable";
                }
                crate::blend::record_count("count.march.tangency_evals", evaluations);
                return Err(error);
            }
        };
        let error = state
            .residual
            .iter()
            .map(|value| value.abs())
            .fold(0.0, f64::max);
        if let Some(trace) = trace.as_deref_mut() {
            // The decision below reads the folded max, which DROPS a NaN
            // component (`f64::max`); the trace keeps each component's own
            // finiteness, read on the raw residual, beside it.
            trace.residuals.push(error);
            trace.components_finite.push(state.residual.iter().all(|value| value.is_finite()));
        }
        if error <= tolerance {
            if let Some(trace) = trace.as_deref_mut() {
                trace.exit = "converged";
                trace.solution = Some(uv);
            }
            crate::blend::record_count("count.march.tangency_evals", evaluations);
            return Ok((uv, state));
        }
        let mut jacobian = [[0.0f64; 4]; 4];
        for column in 0..4 {
            let step = difference_step(uv[column], open_domains[column]);
            let mut probe = uv;
            probe[column] += step;
            evaluations += 1;
            let probed = match if memo_enabled {
                read(probe)
            } else {
                tangency_column_state([first, second], rho, probe, column, &state, section_point, section_tangent)
            } {
                Ok(probed) => probed,
                Err(error) => {
                    crate::blend::record_count("count.march.tangency_evals", evaluations);
                    return Err(error);
                }
            };
            for row in 0..4 {
                jacobian[row][column] = (probed.residual[row] - state.residual[row]) / step;
            }
        }
        // A stationary chart's column is re-read on its chart, forward.
        let step = DIFFERENCE_STEP;
        let charts = station_charts([first, second], uv, &jacobian)?;
        for (column, chart) in charts.iter().enumerate() {
            let Some(chart) = chart else {
                continue;
            };
            let mut probe = uv;
            probe[column] = chart.parameter(chart.regular(uv[column]) + step);
            evaluations += 1;
            let probed = match if memo_enabled {
                read(probe)
            } else {
                tangency_column_state([first, second], rho, probe, column, &state, section_point, section_tangent)
            } {
                Ok(probed) => probed,
                Err(error) => {
                    crate::blend::record_count("count.march.tangency_evals", evaluations);
                    return Err(error);
                }
            };
            for row in 0..4 {
                jacobian[row][column] = (probed.residual[row] - state.residual[row]) / step;
            }
        }
        if let Some(trace) = trace.as_deref_mut() {
            trace.conditioning = Some(jacobian_conditioning(&jacobian));
            trace.charts = charts.iter().filter(|chart| chart.is_some()).count();
        }
        let delta = match fit::solve_small::<4>(jacobian, state.residual, 4) {
            Ok(delta) => delta,
            Err(error) => {
                if let Some(trace) = trace.as_deref_mut() {
                    trace.exit = "singular";
                }
                crate::blend::record_count("count.march.tangency_evals", evaluations);
                return Err(format!("blend: station Newton is singular ({error})")).or_refuse(KernelStage::Refine, "solve_small");
            }
        };
        for ((value, correction), chart) in uv.iter_mut().zip(delta).zip(charts) {
            match chart {
                Some(chart) => *value = chart.parameter(chart.regular(*value) - correction),
                None => *value -= correction,
            }
        }
    }
    if let Some(trace) = trace.as_deref_mut() {
        trace.exit = "iterations_spent";
        trace.solution = Some(uv);
    }
    crate::blend::record_count("count.march.tangency_evals", evaluations);
    Err(KernelRefusal::non_convergence(KernelStage::Refine, "tangency_newton", "blend: tangency Newton did not converge"))
}

// ====================================================================
// `BREP_DEBUG_STATION_NEWTON=1`: a bounded trace of every station Newton
// ====================================================================

/// Where a station Newton runs, as its caller names it: the march `phase`
/// (`open-initial`, `open-march`, `open-refine`, `open-dense`, ...), the
/// station `index` and section parameter `t`, the edge's NATIVE domain (so an
/// overshoot station reads as outside it), and the interval `[left, t]` a
/// continuation solves across. `stage` is set by [`continue_station`]:
/// `continuation` for the plain neighbour-seeded attempt, `retry` for every
/// halved-seed attempt after a branch hop. Diagnostic only.
#[derive(Clone, Copy, Debug, Default)]
pub struct NewtonContext {
    pub phase: &'static str,
    pub stage: &'static str,
    pub index: Option<usize>,
    pub t: Option<f64>,
    pub native: Option<[f64; 2]>,
    pub interval: Option<[f64; 2]>,
    pub depth: usize,
}

thread_local! {
    static NEWTON_CONTEXT: std::cell::Cell<Option<NewtonContext>> = const { std::cell::Cell::new(None) };
}

/// What one traced Newton read: every iteration's max residual, the last
/// Jacobian's conditioning, the charts it stepped in, how it exited and where.
#[derive(Default)]
struct NewtonTrace {
    residuals: Vec<f64>,
    /// Per iteration: whether EVERY raw residual component was finite (the
    /// folded max in `residuals` cannot say; `f64::max` discards a NaN).
    components_finite: Vec<bool>,
    conditioning: Option<JacobianConditioning>,
    charts: usize,
    exit: &'static str,
    solution: Option<[f64; 4]>,
}

/// The Jacobian's conditioning, read on a copy: the smallest and largest
/// column norms, and the Hadamard ratio |det J| / prod(column norms) in
/// [0, 1] (0: singular, 1: orthogonal columns), with whether every entry was
/// finite.
#[derive(Clone, Copy, Debug)]
struct JacobianConditioning {
    finite: bool,
    column_min: f64,
    column_max: f64,
    hadamard: f64,
}

fn jacobian_conditioning(jacobian: &[[f64; 4]; 4]) -> JacobianConditioning {
    let finite = jacobian.iter().flatten().all(|value| value.is_finite());
    let norms: Vec<f64> = (0..4).map(|column| (0..4).map(|row| jacobian[row][column].powi(2)).sum::<f64>().sqrt()).collect();
    let mut a = *jacobian;
    let mut det = 1.0_f64;
    for column in 0..4 {
        let pivot = (column..4).max_by(|&x, &y| a[x][column].abs().total_cmp(&a[y][column].abs())).unwrap_or(column);
        if pivot != column {
            a.swap(pivot, column);
            det = -det;
        }
        let head = a[column][column];
        det *= head;
        if head == 0.0 {
            break;
        }
        for row in column + 1..4 {
            let factor = a[row][column] / head;
            for k in column..4 {
                a[row][k] -= factor * a[column][k];
            }
        }
    }
    let product: f64 = norms.iter().product();
    JacobianConditioning {
        finite,
        column_min: norms.iter().copied().fold(f64::INFINITY, f64::min),
        column_max: norms.iter().copied().fold(0.0, f64::max),
        hadamard: if product > 0.0 { det.abs() / product } else { 0.0 },
    }
}

/// Whether station Newtons are traced: `BREP_DEBUG_STATION_NEWTON=1`, read
/// once, or (tests only) the calling thread's capture.
pub(in crate::blend) fn newton_trace_on() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| brep_geometry::env_read::var("BREP_DEBUG_STATION_NEWTON").ok().as_deref() == Some("1"))
}

/// Run `body` with `context` as the station Newtons' context (the previous
/// one restored after). A no-op wrapper when tracing is off.
pub fn with_newton_context<R>(context: NewtonContext, body: impl FnOnce() -> R) -> R {
    if !newton_trace_on() {
        return body();
    }
    // Restored on EVERY exit -- a return, an error, or a panic unwinding
    // through `body` -- so a context never leaks into a later solve.
    struct Restore(Option<NewtonContext>);
    impl Drop for Restore {
        fn drop(&mut self) {
            NEWTON_CONTEXT.with(|cell| cell.set(self.0));
        }
    }
    let _restore = Restore(NEWTON_CONTEXT.with(|cell| cell.replace(Some(context))));
    body()
}

/// The current context with `edit` applied (tracing on only).
fn newton_context_edited(edit: impl FnOnce(&mut NewtonContext)) -> NewtonContext {
    let mut context = NEWTON_CONTEXT.with(|cell| cell.get()).unwrap_or_default();
    edit(&mut context);
    context
}

/// Emit one bounded line per traced solve (at most
/// `BREP_DEBUG_STATION_NEWTON_MAX` lines a process, default 20000).
fn emit_newton_trace(seed: [f64; 4], tolerance: f64, trace: &NewtonTrace, result: &Result<([f64; 4], TangencyState), KernelRefusal>) {
    static LINES: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
    static MAX: std::sync::OnceLock<usize> = std::sync::OnceLock::new();
    let context = NEWTON_CONTEXT.with(|cell| cell.get()).unwrap_or_default();
    let inside = match (context.t, context.native) {
        (Some(t), Some([a, b])) => Some(t >= a.min(b) && t <= a.max(b)),
        _ => None,
    };
    let line = format!(
        "STATION_NEWTON phase {} stage {} index {:?} t {:?} native {:?} inside {inside:?} interval {:?} depth {} \
         seed {seed:?} exit {} iterations {} residuals {:?} tolerance {tolerance:.3e} folded_max_finite {} \
         components_finite {} first_nonfinite_component_iteration {:?} \
         jacobian {:?} charts {} solution {:?} ok {}",
        if context.phase.is_empty() { "-" } else { context.phase },
        if context.stage.is_empty() { "-" } else { context.stage },
        context.index,
        context.t,
        context.native,
        context.interval,
        context.depth,
        // A Jacobian probe or chart query that refused leaves no exit of its own.
        if !trace.exit.is_empty() { trace.exit } else if result.is_ok() { "converged" } else { "probe_or_chart_error" },
        trace.residuals.len(),
        trace.residuals,
        trace.residuals.iter().all(|value| value.is_finite()),
        trace.components_finite.iter().all(|finite| *finite),
        trace.components_finite.iter().position(|finite| !*finite),
        trace.conditioning,
        trace.charts,
        trace.solution,
        result.is_ok(),
    );
    let max = *MAX.get_or_init(|| brep_geometry::env_read::var("BREP_DEBUG_STATION_NEWTON_MAX").ok().and_then(|value| value.parse().ok()).unwrap_or(20000));
    let count = LINES.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    if count < max {
        eprintln!("{line}");
    } else if count == max {
        eprintln!("STATION_NEWTON truncated after {max} lines (BREP_DEBUG_STATION_NEWTON_MAX)");
    }
}


/// A column whose reach over its carrier's domain is below this fraction of the
/// same carrier's other column is small enough to ask whether a stationary
/// isoline made it so. A gate on cost only: the answer is
/// `OffsetEvaluator::stationary_chart`'s.
const STATION_CHART_REACH: f64 = 0.1;

/// Which of the station Newton's four unknowns `(u, v, a, b)` step in a
/// [`StationaryChart`] this iteration rather than in the carrier's own parameter.
///
/// The station at a stationary VERTEX — an edge whose parameterization stops
/// there, so the extruded support carries that parameter as an isoline with
/// `S_u = 0` — has its contact ON that isoline, a root of multiplicity two (for
/// coincident end poles) in the support's `u`. Solved in `u`, the Newton halves
/// its distance per iteration on a column that shrinks with it. In the chart the
/// point moves at unit speed through the isoline and on along the `Raw` lane's
/// continuation past it, so the column does not vanish. On the open tombstone
/// fixtures that is three steps from the neighbour's seed to 1e-14, where the
/// parameter took 14 and 16 (with the `Raw` normal's rounding fixed) or never
/// settled (without it: 7.5e-11..3.8e-9 against the 5e-11 bar).
///
/// Asked per iteration from the Jacobian already built: a column is a candidate
/// when its reach (norm × domain span) is small against its carrier's other
/// column, and the chart decides. Everywhere else every unknown steps in its own
/// parameter, to the bit.
fn station_charts(
    surfaces: [&NurbsSurface; 2],
    uv: [f64; 4],
    jacobian: &[[f64; 4]; 4],
) -> Result<[Option<StationaryChart>; 4], KernelRefusal> {
    let mut charts = [None; 4];
    let reach = |column: usize, span: f64| -> f64 {
        jacobian
            .iter()
            .map(|row| row[column] * row[column])
            .sum::<f64>()
            .sqrt()
            * span
    };
    for (index, surface) in surfaces.into_iter().enumerate() {
        let [u_column, v_column] = [2 * index, 2 * index + 1];
        let [u0, u1] = surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
        let [v0, v1] = surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
        let reach_u = reach(u_column, u1 - u0);
        let reach_v = reach(v_column, v1 - v0);
        for (column, along_u, small) in [
            (u_column, true, reach_u <= STATION_CHART_REACH * reach_v),
            (v_column, false, reach_v <= STATION_CHART_REACH * reach_u),
        ] {
            if small {
                charts[column] =
                    blend_offset(surface).stationary_chart(along_u, uv[u_column], uv[v_column]).or_refuse(KernelStage::Refine, "stationary_chart")?;
            }
        }
    }
    Ok(charts)
}

/// Newton on (u, v, a, b) with the section plane fixed.
pub fn solve_station(
    first: &NurbsSurface,
    second: &NurbsSurface,
    rho: [f64; 2],
    seed: [f64; 4],
    section_point: Vec3,
    section_tangent: Vec3,
    scale: f64,
) -> Result<[f64; 4], KernelRefusal> {
    solve_station_state(
        first,
        second,
        rho,
        seed,
        section_point,
        section_tangent,
        scale,
    )
    .map(|(uv, _)| uv)
}

/// [`solve_station`] that also returns the converged ball centre, read off
/// the solver's final tangency evaluation instead of re-evaluating both
/// surfaces.  The uniform marches feed it to [`branch_hop`].
pub fn solve_station_centered(
    first: &NurbsSurface,
    second: &NurbsSurface,
    rho: [f64; 2],
    seed: [f64; 4],
    section_point: Vec3,
    section_tangent: Vec3,
    scale: f64,
) -> Result<([f64; 4], Vec3), KernelRefusal> {
    if let Some(law) = super::setback::sides() {
        return super::setback::solve_centered_by_sides(law, [first, second], rho, seed, section_point, section_tangent, scale);
    }
    solve_station_state(
        first,
        second,
        rho,
        seed,
        section_point,
        section_tangent,
        scale,
    )
    .map(|(uv, state)| (uv, state.center))
}

/// One converged station of a march, as the continuation guard reads it:
/// its section parameter, its solve and the ball centre the solve rests on.
/// A pole station of the open march is set from the edge's pcurves rather
/// than solved, so its centre may be unreadable; the centre bar is skipped
/// across such a step and the period bar still applies.
#[derive(Clone, Copy)]
pub struct Continued {
    pub t: f64,
    pub uv: [f64; 4],
    pub center: Option<Vec3>,
}

/// Is the converged station `right` on ANOTHER branch of the tangency
/// system than its neighbour `left`?  `Some(reason)` when it is.
///
/// The tangency Newton is undamped, and a converged answer is only a root
/// of the system — not necessarily the one the march is following.  A
/// section plane can cut the ball-centre locus more than once (an
/// elongated intersection loop is cut again across its own width), and
/// from a seed one station back the first Newton step can fly many
/// carrier periods before settling on the far crossing.  Two readings say
/// a node is on another branch:
///
/// * A contact moved half a period or more round a CLOSED carrier
///   direction.  The 2026-09-23 skew-cylinder report's far-branch root read
///   11.7 periods on the closed-edge march.
/// * The ball CENTRE moved further than the edge chord plus the ball's
///   diameter.  The same document's second loop at radius 1.5 hopped
///   within one period — support 1 moved 0.34 of a lap, the centre 8.7
///   units for an edge chord under one.  On the open march of a 20°
///   crossing's notched crotch arc (2026-09-26) the hop read support 2
///   moved 0.85 of a period and the centre 9.9 for a 2.1 chord, where the
///   root on the followed branch was 0.86 away.
///
/// Neither bar is a theorem about every blend: a sharp crotch swings the
/// centre round the edge faster than the edge advances, and a coarse seed
/// step there can exceed either (a 34° crossing's chain march read a
/// centre step of 3.9 for a 3.0 diameter at its coarsest rung).  Every
/// caller therefore answers a trip with a RETRY from a nearer seed and
/// never with a refusal: [`MarchFrame::continue_node`] bisects its
/// interval, [`continue_station`] halves its seed.
///
/// The edge is read continued past its ends (`point_and_unit_tangent_extended`):
/// the anchored closed march runs t once round past t1, and the open march
/// overshoots both vertices.  A carrier that cannot answer a closure or
/// domain query is not checked here; the solve itself already evaluated
/// it, so any real fault surfaced there.  An unreadable chord skips the
/// centre bar the same way.
pub fn branch_hop(
    surfaces: [&NurbsSurface; 2],
    edge: &EdgeRecord,
    rho_at: &dyn Fn(f64) -> [f64; 2],
    left: &Continued,
    right: &Continued,
) -> Option<KernelRefusal> {
    branch_hop_with_points(surfaces, rho_at, left, right, &|t| {
        edge.curve.point_and_unit_tangent_extended(t, edge.t0, edge.t1).map(|(point, _)| point)
    })
}

fn branch_hop_with_points(
    surfaces: [&NurbsSurface; 2],
    rho_at: &dyn Fn(f64) -> [f64; 2],
    left: &Continued,
    right: &Continued,
    point: &dyn Fn(f64) -> Result<Vec3, String>,
) -> Option<KernelRefusal> {
    for (index, surface) in surfaces.into_iter().enumerate() {
        let (Ok((closed_u, closed_v)), Ok(domain_u), Ok(domain_v)) =
            (surface.closed_directions(), surface.domain_u(), surface.domain_v())
        else {
            continue;
        };
        for (direction, closed, domain) in [(0, closed_u, domain_u), (1, closed_v, domain_v)] {
            let period = domain[1] - domain[0];
            let column = 2 * index + direction;
            let step = (right.uv[column] - left.uv[column]).abs();
            if closed && step >= 0.5 * period {
                return Some(KernelRefusal::non_convergence(
                    KernelStage::Refine,
                    "branch_hop",
                    format!(
                        "blend: the station Newton converged on another branch between t={:.9} \
                         and t={:.9} — support {} moved {:.3} of a period round its closed \
                         carrier in one step",
                        left.t,
                        right.t,
                        index + 1,
                        step / period,
                    ),
                ));
            }
        }
    }
    let (Some(left_center), Some(right_center)) = (left.center, right.center) else {
        return None;
    };
    let chord = point(right.t).and_then(|right| Ok(right.sub(point(left.t)?).length()));
    let Ok(chord) = chord else {
        return None;
    };
    let [rho_left, _] = rho_at(left.t);
    let [rho_right, _] = rho_at(right.t);
    let diameter = 2.0 * rho_left.abs().max(rho_right.abs());
    let moved = right_center.sub(left_center).length();
    if moved > chord + diameter {
        return Some(KernelRefusal::non_convergence(
            KernelStage::Refine,
            "branch_hop",
            format!(
                "blend: the station Newton converged on another branch between t={:.9} \
                 and t={:.9} — the ball centre moved {moved:.6} for an edge chord of \
                 {chord:.6} and a ball diameter of {diameter:.6}",
                left.t, right.t
            ),
        ));
    }
    None
}

/// Solve the station at `t` of a UNIFORM march as the continuation of its
/// converged neighbour `left`, halving the seed toward it when the answer
/// is on another branch ([`branch_hop`]).
///
/// The uniform marches (`chain/march.rs`, `edge/support.rs`) keep their
/// station grid, so unlike [`MarchFrame::march_interval`] a retry inserts
/// no station: the halfway solve is only a nearer SEED for the station
/// asked for, itself continued from `left` under the same guard.  The
/// first attempt is the plain neighbour-seeded solve every station took
/// before the guard existed, so a march that never hops is unchanged to
/// the bit.  Both recursions share one `depth` budget of
/// [`MAX_REFINEMENT_DEPTH`]; at the cap the node is taken as before — the
/// guard adds retries, never a refusal — and a Newton that does not
/// converge surfaces as it always did.
pub fn continue_station(
    solve: &dyn Fn(f64, [f64; 4]) -> Result<([f64; 4], Vec3), KernelRefusal>,
    hop: &dyn Fn(&Continued, &Continued) -> Option<KernelRefusal>,
    left: &Continued,
    t: f64,
    depth: usize,
) -> Result<Continued, KernelRefusal> {
    let context = newton_context_edited(|context| {
        context.stage = if depth == 0 { "continuation" } else { "retry" };
        context.t = Some(t);
        context.interval = Some([left.t, t]);
        context.depth = depth;
    });
    let (uv, center) = with_newton_context(context, || solve(t, left.uv))?;
    let node = Continued { t, uv, center: Some(center) };
    if depth >= MAX_REFINEMENT_DEPTH {
        return Ok(node);
    }
    let Some(reason) = hop(left, &node) else {
        return Ok(node);
    };
    // `BREP_BLEND_STATION_TRACE=1` names every retry, so a march's station
    // trace can be read against the hops it was guarded from.
    if brep_geometry::env_read::var("BREP_BLEND_STATION_TRACE").ok().as_deref() == Some("1") {
        eprintln!("blend guard: depth {depth}, seed halved — {reason}");
    }
    let halfway = continue_station(solve, hop, left, 0.5 * (left.t + t), depth + 1)?;
    continue_station(solve, hop, &halfway, t, depth + 1)
}

/// Anchored start: one surface parameter frozen on a seam meridian while
/// the section plane floats along the edge — unknowns are t plus the
/// three unfrozen surface parameters.  `lock_index` is the frozen slot in
/// (u, v, a, b): 0 anchors the FIRST carrier's meridian, 2 the SECOND's.
#[allow(clippy::too_many_arguments)]
fn solve_anchored_start(
    edge: &EdgeRecord,
    first: &NurbsSurface,
    second: &NurbsSurface,
    rho_at: &dyn Fn(f64) -> [f64; 2],
    lock_index: usize,
    u_lock: f64,
    seed_t: f64,
    seed_uv: [f64; 4],
    scale: f64,
) -> Result<(f64, [f64; 4], TangencyState), KernelRefusal> {
    let free: [usize; 3] = match lock_index {
        0 => [1, 2, 3],
        2 => [0, 1, 3],
        _ => return Err(KernelRefusal::internal(KernelStage::Refine, "anchor_lock", "blend: unsupported anchor lock index")),
    };
    let mut x = [seed_t, seed_uv[free[0]], seed_uv[free[1]], seed_uv[free[2]]];
    let tolerance = 1e-11 * (1.0 + scale);
    let assemble = |x: &[f64; 4]| -> [f64; 4] {
        let mut uv = [0.0f64; 4];
        uv[lock_index] = u_lock;
        uv[free[0]] = x[1];
        uv[free[1]] = x[2];
        uv[free[2]] = x[3];
        uv
    };
    let mut memo = offset_memo::enabled().then(|| offset_memo::Samples::new([first, second]));
    let mut state_at = |x: &[f64; 4]| -> Result<TangencyState, KernelRefusal> {
        let (section_point, section_tangent) = edge
            .curve
            .point_and_unit_tangent_extended(x[0], edge.t0, edge.t1)
            .map_err(|error| format!("blend anchored start: edge {}: {error}", edge.id)).or_refuse(KernelStage::Refine, "point_and_unit_tangent_extended")?;
        match memo.as_mut() {
            Some(samples) => samples.state(rho_at(x[0]), assemble(x), section_point, section_tangent),
            None => tangency_state(first, second, rho_at(x[0]), assemble(x), section_point, section_tangent),
        }
    };
    for _ in 0..NEWTON_ITERATIONS {
        let state = state_at(&x)?;
        let error = state
            .residual
            .iter()
            .map(|value| value.abs())
            .fold(0.0, f64::max);
        if error <= tolerance {
            return Ok((x[0], assemble(&x), state));
        }
        let mut jacobian = [[0.0f64; 4]; 4];
        let step = 1e-7;
        for column in 0..4 {
            let mut probe = x;
            probe[column] += step;
            let probed = state_at(&probe)?;
            for row in 0..4 {
                jacobian[row][column] = (probed.residual[row] - state.residual[row]) / step;
            }
        }
        let delta = fit::solve_small::<4>(jacobian, state.residual, 4)
            .map_err(|error| format!("blend: anchored-start Newton is singular ({error})")).or_refuse(KernelStage::Refine, "solve_small")?;
        for (value, correction) in x.iter_mut().zip(delta) {
            *value -= correction;
        }
    }
    // At an exact periodic seam endpoint the section parameter is already
    // known.  The four-variable system can nevertheless stall because the
    // rational closed edge has two one-sided parameterisations at that point:
    // the contact mismatch converges while the finite-difference t column
    // leaves a tiny section-plane residual.  Pin the known endpoint and solve
    // the three independent center-mismatch equations for the three remaining
    // surface parameters.  Acceptance still requires ALL FOUR original
    // residuals, so this cannot hide a genuinely wrong anchor.
    let mut fixed = [x[1], x[2], x[3]];
    let mut fixed_state = |values: &[f64; 3]| -> Result<TangencyState, KernelRefusal> {
        let full = [seed_t, values[0], values[1], values[2]];
        state_at(&full)
    };
    let fixed_plane_tolerance = 2e-6 * (1.0 + scale);
    for _ in 0..NEWTON_ITERATIONS {
        let state = fixed_state(&fixed)?;
        let mismatch_error = state.residual[..3]
            .iter()
            .map(|value| value.abs())
            .fold(0.0, f64::max);
        if mismatch_error <= tolerance && state.residual[3].abs() <= fixed_plane_tolerance {
            let full = [seed_t, fixed[0], fixed[1], fixed[2]];
            return Ok((seed_t, assemble(&full), state));
        }
        let mut jacobian = [[0.0f64; 3]; 3];
        let step = 1e-7;
        for column in 0..3 {
            let mut probe = fixed;
            probe[column] += step;
            let probed = fixed_state(&probe)?;
            for row in 0..3 {
                jacobian[row][column] =
                    (probed.residual[row] - state.residual[row]) / step;
            }
        }
        let mismatch = [state.residual[0], state.residual[1], state.residual[2]];
        let delta = fit::solve_small::<3>(jacobian, mismatch, 3)
            .map_err(|error| format!("blend: fixed-seam Newton is singular ({error})")).or_refuse(KernelStage::Refine, "solve_small")?;
        for (value, correction) in fixed.iter_mut().zip(delta) {
            *value -= correction;
        }
    }
    if brep_geometry::env_read::var("BREP_DEBUG_BLEND_MARCH").is_ok() {
        if let Ok(state) = fixed_state(&fixed) {
            eprintln!(
                "fixed-seam Newton failed: t={seed_t:.9} values={fixed:?} residual={:?}",
                state.residual
            );
        }
        if let Ok(state) = state_at(&x) {
            eprintln!(
                "anchored Newton failed: lock_index={lock_index} lock={u_lock:.9} \
                 seed_t={seed_t:.9} final=({:.9},{:.9},{:.9},{:.9}) residual={:?}",
                x[0], x[1], x[2], x[3], state.residual
            );
        }
    }
    Err(KernelRefusal::non_convergence(KernelStage::Refine, "anchored_seam_start", "blend: anchored seam start did not converge"))
}

pub fn apex_point(
    p1: Vec3,
    n1: Vec3,
    p2: Vec3,
    n2: Vec3,
    center: Vec3,
) -> Result<Vec3, KernelRefusal> {
    let section_normal = p2
        .sub(p1)
        .cross(center.sub(p1))
        .normalized()
        .map_err(|_| "blend: degenerate section (tangency points collapsed)".to_string()).or_refuse(KernelStage::Refine, "map_err")?;
    let matrix = [
        [n1.x, n1.y, n1.z],
        [n2.x, n2.y, n2.z],
        [section_normal.x, section_normal.y, section_normal.z],
    ];
    let rhs = [n1.dot(p1), n2.dot(p2), section_normal.dot(p1)];
    let solution = fit::solve_small::<3>(matrix, rhs, 3)
        .map_err(|_| "blend: tangent planes are parallel in the section".to_string()).or_refuse(KernelStage::Refine, "map_err")?;
    Ok(Vec3::new(solution[0], solution[1], solution[2]))
}

/// One accepted station of the adaptive march: the edge parameter it was
/// solved at, the converged unknowns (the continuation seed for the next
/// solve), and the finished section sample.
#[derive(Clone)]
struct MarchNode {
    t: f64,
    uv: [f64; 4],
    station: Station,
}

/// The prefix of the refusal a march makes when the ball's tangency has left
/// a carrier's own surface — see [`MarchFrame::check_supports_on_carriers`].
/// Callers match it to tell an ESCAPED march from a merely non-converging one:
/// the fallbacks that answer a non-convergence (the edge-preserving
/// construction, the tool cutter) build a blend the rolling ball never made,
/// so an escape is reported as-is instead.
pub const BALL_OFF_CARRIER: &str = "blend: no ball of radius";

/// The slug of that refusal (`UnsupportedGeometry`).
pub const BALL_OFF_CARRIER_WHAT: &str = "ball_off_carrier";

/// Is this the escaped march's refusal ([`BALL_OFF_CARRIER`])?
/// Read off the class and its slug, which the mint site and this check share.
pub fn is_ball_off_carrier(refusal: &KernelRefusal) -> bool {
    matches!(&refusal.class, RefusalClass::UnsupportedGeometry { what } if what == BALL_OFF_CARRIER_WHAT)
}

/// Shared context of one closed-edge march.
struct MarchFrame<'a> {
    edge: &'a EdgeRecord,
    surface1: &'a NurbsSurface,
    surface2: &'a NurbsSurface,
    rho_at: &'a dyn Fn(f64) -> [f64; 2],
    signs: [f64; 2],
    scale: f64,
    /// Committed fit accuracy the sagitta refinement drives toward — see
    /// the derivation comment in [`march_stations`].
    fit_tolerance: f64,
    /// Depth budget shared by the sagitta refinement and the Newton
    /// step-halving retries: [`MAX_REFINEMENT_DEPTH`] for every march that
    /// refuses a fold, raised rung by rung by the closed-edge lane's CARVE
    /// ladder, whose wall has to stand on the rolling ball between stations
    /// to the network's rail bar before its fold can be cut (the chain lane
    /// climbs its own per-segment ladder for the same reason).
    depth_budget: usize,
    station_solver: Option<torus_plane::Solver>,
}

impl MarchFrame<'_> {
    /// Refuse a converged solve whose contact point is not on the carrier at
    /// all.
    ///
    /// `evaluate_extended` continues an OPEN parameter direction along the
    /// boundary tangent plane, without bound — a required capability, because
    /// the tangency Newton and the projections legitimately probe just past a
    /// trim (a support that runs off its face across a G1 edge overshoots by a
    /// fraction of the patch, and the surgery still trims it there).  Far
    /// outside the domain that continuation is a fictitious plane, and the
    /// solver will happily rest the ball on it: when the radius is larger than
    /// the local wall the true tangency system has NO solution, so the Newton
    /// slides down the degenerate ridge onto the extension and converges to a
    /// station whose contact is nowhere near the solid.  That station passes
    /// every downstream residual and poisons the fit — the reported 2026-09-10
    /// document came back "control points must be finite with positive
    /// weights" from the rational row fit, and "ambiguous preserved boundary
    /// edge" from the fallback the escape routed to.
    ///
    /// One full domain span outside is the sanity bound: it is not a
    /// tolerance to tune but the difference between an overshoot onto a
    /// neighbour (measured 4e-3 of the span on the reported edge's first
    /// station) and an escape (283 spans on its middle ones).  CLOSED
    /// directions are exempt — the march deliberately unwraps a periodic
    /// carrier's parameter and every image is the same real surface.
    fn check_supports_on_carriers(&self, t: f64, uv: [f64; 4]) -> Result<(), KernelRefusal> {
        for (index, surface, uv) in [
            (1usize, self.surface1, [uv[0], uv[1]]),
            (2usize, self.surface2, [uv[2], uv[3]]),
        ] {
            let (closed_u, closed_v) = surface.closed_directions().or_refuse(KernelStage::Refine, "closed_directions")?;
            for (axis, closed, value, domain) in [
                ("u", closed_u, uv[0], surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?),
                ("v", closed_v, uv[1], surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?),
            ] {
                let span = domain[1] - domain[0];
                if closed || (value >= domain[0] - span && value <= domain[1] + span) {
                    continue;
                }
                let radius = (self.rho_at)(t)[index - 1].abs();
                // The anchored march runs t PAST t1 (it starts on the seam
                // meridian and closes one lap later), so the station's own
                // parameter has to come back into the edge's domain before it
                // names a point: `evaluate` would clamp it to the seam and
                // report the wrong end of the lap.
                let point = self.edge.curve.evaluate(self.wrapped(t)).unwrap_or_default();
                return Err(KernelRefusal::unsupported(KernelStage::Refine, BALL_OFF_CARRIER_WHAT, format!(
                    "{BALL_OFF_CARRIER} {radius} is tangent to both faces at \
                     ({:.6}, {:.6}, {:.6}): the contact ran off carrier {index}'s \
                     surface ({axis} = {value:.6} outside [{:.6}, {:.6}])",
                    point.x, point.y, point.z, domain[0], domain[1]
                )));
            }
        }
        Ok(())
    }

    /// A march parameter brought back into the edge's own domain: closed edges
    /// wrap (the anchored march closes a full lap past `t1`), open ones clamp.
    fn wrapped(&self, t: f64) -> f64 {
        let [t0, t1] = [self.edge.t0, self.edge.t1];
        if self.edge.start_vertex_id == self.edge.end_vertex_id && t1 > t0 {
            t0 + (t - t0).rem_euclid(t1 - t0)
        } else {
            t.clamp(t0, t1)
        }
    }

    /// Finish a converged solve into a station, reusing the solver's final
    /// tangency evaluation (points, center, normals) instead of
    /// re-evaluating both surfaces.
    fn node(&self, t: f64, uv: [f64; 4], state: &TangencyState) -> Result<MarchNode, KernelRefusal> {
        self.check_supports_on_carriers(t, uv)?;
        let cos_alpha = self.signs[0] * self.signs[1] * state.n1.dot(state.n2);
        let weight = ((1.0 + cos_alpha) * 0.5).max(0.0).sqrt();
        if weight <= 1e-6 {
            return Err(KernelRefusal::unsupported(KernelStage::Refine, "tangent_faces", "blend: faces are tangent at a station (α = π)"));
        }
        let apex = apex_point(state.p1, state.n1, state.p2, state.n2, state.center)?;
        Ok(MarchNode {
            t,
            uv,
            station: Station {
                uv1: [uv[0], uv[1]],
                uv2: [uv[2], uv[3]],
                p1: state.p1,
                p2: state.p2,
                center: state.center,
                weight,
                apex,
            },
        })
    }

    /// Solve one station at `t`.  `lock` freezes the FIRST carrier's u on a
    /// seam meridian and frees t instead (the anchored endpoint contract).
    /// The seed is a neighbouring converged solution, but that alone does
    /// not keep the uv track continuous: an undamped Newton can still hop to
    /// another root — see [`MarchFrame::continue_node`], which the march
    /// solves through.
    fn solve_node(&self, t: f64, seed: [f64; 4], lock: Option<f64>) -> Result<MarchNode, KernelRefusal> {
        if let Some(u_lock) = lock {
            let (t_solved, uv, state) = solve_anchored_start(
                self.edge,
                self.surface1,
                self.surface2,
                self.rho_at,
                0,
                u_lock,
                t,
                seed,
                self.scale,
            )?;
            self.node(t_solved, uv, &state)
        } else {
            let (section_point, section_tangent) = self
                .edge
                .curve
                .point_and_unit_tangent_extended(t, self.edge.t0, self.edge.t1)
                .map_err(|error| format!("blend march: edge {}: {error}", self.edge.id)).or_refuse(KernelStage::Refine, "point_and_unit_tangent_extended")?;
            let proposed = self.station_solver.as_ref().and_then(|solver| solver.solve(
                [self.surface1, self.surface2], (self.rho_at)(t), seed, section_point, section_tangent, self.scale));
            let (uv, state) = match proposed {
                Some(solved) => solved,
                None => solve_station_state(self.surface1, self.surface2, (self.rho_at)(t), seed,
                    section_point, section_tangent, self.scale)?,
            };
            self.node(t, uv, &state)
        }
    }

    /// Should the interval (left, right) keep its midpoint as a station?
    /// Checked on every row the fit commits: the two rails, the ball
    /// center, and the section apex (the middle-row control point).
    fn needs_refinement(&self, left: &Station, probe: &Station, right: &Station) -> bool {
        [
            (left.p1, probe.p1, right.p1),
            (left.p2, probe.p2, right.p2),
            (left.center, probe.center, right.center),
            (left.apex, probe.apex, right.apex),
        ]
        .into_iter()
        .any(|(a, m, b)| {
            let chord = b.sub(a);
            let chord_sq = chord.dot(chord);
            let offset = m.sub(a);
            // Sagitta: distance from the midpoint sample to the chord line
            // (falling back to the plain offset when the chord collapses —
            // a stalled track with a displaced midpoint must refine).
            let sagitta = if chord_sq > 0.0 {
                offset.cross(chord).length() / chord_sq.sqrt()
            } else {
                offset.length()
            };
            // Three consecutive samples estimate the local track curvature
            // through their circumscribed circle, κ ≈ 8·s/ℓ² (s = sagitta,
            // ℓ = chord).  The committed rows are degree-3 interpolants; a
            // cubic's maximum error over one spacing-ℓ interval of a
            // curvature-κ track is ≈ (5/384)·ℓ⁴·|f⁗| ≈ ℓ⁴·κ³/77, which in
            // the measured quantities is ≈ 8·s³/ℓ².  Refine while that
            // estimate exceeds the committed fit accuracy.
            8.0 * sagitta * sagitta * sagitta > self.fit_tolerance * chord_sq
        })
    }

    /// Solve the station at `t` as the CONTINUATION of the converged station
    /// `(left_t, left_uv)`, refusing a root on another branch.
    ///
    /// The tangency Newton is undamped, and a converged answer is only a root
    /// of the system — not necessarily the one the march is following.  The
    /// 2026-09-23 reported document — a thin cylinder unioned through a fat
    /// one at 34° — hopped past the loop's sharp crotch: from t = 0.625 the
    /// first step moved u₁ by 8.5 periods and the solve converged on the
    /// other side of the loop, 7 units from its neighbour.  Every station
    /// after it walked the wrong branch, the anchored closing station hopped
    /// back, and the rows fitted through both branches ran through the
    /// material the interference gate then found.
    ///
    /// The two readings are [`branch_hop`], shared with the uniform marches.
    /// Either refuses the node like a Newton that did not converge: the
    /// interval bisects and the solve is retried from a nearer seed.  At the
    /// depth cap (`enforce` false) the node is taken as before: halving can
    /// no longer help, and where no nearby root exists at all — a ball over
    /// its ceiling, whose Newton escapes onto a carrier's extension — the
    /// escape guard downstream names the geometry
    /// (`inbox_20260910_fillet_mouth_over_wall` pins that message), which a
    /// branch-hop refusal here would pre-empt.  A trip only ever bisects:
    /// this check adds retries, never a refusal.
    fn continue_node(
        &self,
        left_t: f64,
        left_uv: [f64; 4],
        left_center: Vec3,
        t: f64,
        lock: Option<f64>,
        enforce: bool,
    ) -> Result<MarchNode, KernelRefusal> {
        let node = self.solve_node(t, left_uv, lock)?;
        if !enforce {
            return Ok(node);
        }
        let left = Continued { t: left_t, uv: left_uv, center: Some(left_center) };
        let right = Continued { t: node.t, uv: node.uv, center: Some(node.station.center) };
        match branch_hop([self.surface1, self.surface2], self.edge, self.rho_at, &left, &right) {
            Some(reason) => Err(reason),
            None => Ok(node),
        }
    }

    /// Lane G row 3 (`closed_wall_predict_on`): the station at `t` as the
    /// continuation of `left`, solved by the chord solver from an
    /// extrapolated `seed` with the Jacobian `jacobian` carried from the last
    /// solve ([`solve_station_state_chord`]; the plain solver from `left`'s
    /// own (u, v) is its fall-back), under the same branch guard as
    /// [`MarchFrame::continue_node`] with `enforce`.
    fn continue_node_predicted(
        &self,
        left: &MarchNode,
        seed: [f64; 4],
        t: f64,
        jacobian: &mut Option<[[f64; 4]; 4]>,
        previous_section: &mut Option<(u64, Vec3)>,
    ) -> Result<MarchNode, KernelRefusal> {
        let (section_point, section_tangent) = self
            .edge
            .curve
            .point_and_unit_tangent_extended(t, self.edge.t0, self.edge.t1)
            .map_err(|error| format!("blend march: edge {}: {error}", self.edge.id)).or_refuse(KernelStage::Refine, "point_and_unit_tangent_extended")?;
        let proposed = self.station_solver.as_ref().and_then(|solver| solver.solve(
            [self.surface1, self.surface2], (self.rho_at)(t), seed, section_point, section_tangent, self.scale));
        let (uv, state) = match proposed {
            Some(solved) => solved,
            None => solve_station_state_chord(self.surface1, self.surface2, (self.rho_at)(t), seed,
                left.uv, section_point, section_tangent, self.scale, jacobian)?,
        };
        let node = self.node(t, uv, &state)?;
        let before = Continued { t: left.t, uv: left.uv, center: Some(left.station.center) };
        let after = Continued { t: node.t, uv: node.uv, center: Some(node.station.center) };
        // The solver just read this exact section successfully. The previous
        // successful solve also read its section; reuse only exact t bits.
        let point = |at: f64| {
            if at.to_bits() == t.to_bits() { return Ok(section_point); }
            if let Some((key, point)) = *previous_section {
                if key == at.to_bits() { return Ok(point); }
            }
            self.edge.curve.point_and_unit_tangent_extended(at, self.edge.t0, self.edge.t1).map(|(point, _)| point)
        };
        match branch_hop_with_points([self.surface1, self.surface2], self.rho_at, &before, &after, &point) {
            Some(reason) => Err(reason),
            None => { *previous_section = Some((t.to_bits(), section_point)); Ok(node) },
        }
    }

    /// Solve and append every station in (nodes.last().t, right_t], in
    /// strictly increasing parameter order.  An interval is bisected when
    /// its midpoint sagitta says the fitted rows would miss the tolerance
    /// (the probe becomes a station) or when the continuation Newton cannot
    /// cross it in one step (OCCT's step-halving retry, walking study §1
    /// stage 4).  Both recursions share one `depth` budget, so a march can
    /// never exceed SEED_INTERVALS·2^MAX_REFINEMENT_DEPTH = MAX_STATIONS
    /// intervals; at the cap the best-effort grid stands and only a
    /// persistent Newton failure surfaces (named error, no fallback).
    fn march_interval(
        &self,
        nodes: &mut Vec<MarchNode>,
        right_t: f64,
        lock: Option<f64>,
        presolved: Option<MarchNode>,
        depth: usize,
    ) -> Result<(), KernelRefusal> {
        let (left_t, left_uv, left_center) = {
            let left = nodes
                .last()
                .expect("march interval requires a solved left station");
            (left.t, left.uv, left.station.center)
        };
        // A right station solved before subdivision may belong to a root
        // reached from the old coarse left seed. Once the left interval has
        // refined, continue from its actual last node instead of committing
        // that stale solution. Reuse the existing branch reading; do not add
        // a continuation bar or change the depth-cap geometry policy.
        let mut reseeded = false;
        let mut attempt: Option<u64> = None;
        let presolved = presolved.filter(|node| {
            let left = Continued { t: left_t, uv: left_uv, center: Some(left_center) };
            let right = Continued { t: node.t, uv: node.uv, center: Some(node.station.center) };
            let reuse = branch_hop([self.surface1, self.surface2], self.edge, self.rho_at, &left, &right).is_none();
            reseeded = !reuse;
            if reseeded {
                attempt = Some(next_reseed_attempt());
                trace_closed_reseed(attempt, self.edge.id, left_t, node.t, depth, lock, "attempt", true);
            }
            reuse
        });
        let right = match presolved {
            Some(node) => node,
            None => match self.continue_node(
                left_t,
                left_uv,
                left_center,
                right_t,
                lock,
                depth < self.depth_budget,
            ) {
                Ok(node) => node,
                Err(error) => {
                    if depth >= self.depth_budget {
                        self.trace_reseed_terminal(attempt, nodes, left_t, right_t, depth, lock, "declined_at_cap", Err(&error));
                        return Err(error);
                    }
                    if attempt.is_some() {
                        trace_closed_reseed(attempt, self.edge.id, left_t, right_t, depth, lock, "deferred_newton", true);
                    }
                    let first = self.march_interval(nodes, 0.5 * (left_t + right_t), None, None, depth + 1);
                    let result = first.and_then(|()| self.march_interval(nodes, right_t, lock, None, depth + 1));
                    self.trace_reseed_terminal(attempt, nodes, left_t, right_t, depth, lock, "descendant_newton", result.as_ref().map(|_| ()));
                    return result;
                }
            },
        };
        if reseeded && reseed_census_enabled() {
            let left = Continued { t: left_t, uv: left_uv, center: Some(left_center) };
            let current = Continued { t: right.t, uv: right.uv, center: Some(right.station.center) };
            let incoherent = branch_hop([self.surface1, self.surface2], self.edge, self.rho_at, &left, &current).is_some();
            trace_closed_reseed(attempt, self.edge.id, left_t, right.t, depth, lock, "resolved", incoherent);
        }
        if depth < self.depth_budget {
            let mid_t = 0.5 * (left_t + right.t);
            match self.continue_node(left_t, left_uv, left_center, mid_t, None, true) {
                Ok(probe) => {
                    let split = self.needs_refinement(
                        &nodes.last().expect("left station").station,
                        &probe.station,
                        &right.station,
                    );
                    if split {
                        let right_t = right.t;
                        let first = self.march_interval(nodes, mid_t, None, Some(probe), depth + 1);
                        let result = first.and_then(|()| self.march_interval(nodes, right_t, lock, Some(right), depth + 1));
                        self.trace_reseed_terminal(attempt, nodes, left_t, right_t, depth, lock, "descendant_sagitta", result.as_ref().map(|_| ()));
                        return result;
                    }
                }
                Err(_) => {
                    // The sagitta probe would not converge from the
                    // interval's left seed, so the interval cannot be
                    // certified flat: subdivide into it.  The recursion
                    // re-attempts the SAME solve once per level (cheap and
                    // deterministic) before halving toward it with closer
                    // seeds; if the failure persists at the depth cap the
                    // named Newton error surfaces.
                    let right_t = right.t;
                    let first = self.march_interval(nodes, mid_t, None, None, depth + 1);
                    let result = first.and_then(|()| self.march_interval(nodes, right_t, lock, Some(right), depth + 1));
                    self.trace_reseed_terminal(attempt, nodes, left_t, right_t, depth, lock, "descendant_probe", result.as_ref().map(|_| ()));
                    return result;
                }
            }
        }
        nodes.push(right);
        self.trace_reseed_terminal(attempt, nodes, left_t, right_t, depth, lock, "direct", Ok(()));
        Ok(())
    }

    /// Read-only terminal provenance for a re-seeded cached station: after the
    /// interval returns, the right end it actually installed (the free-t anchor
    /// node when `lock` applies), its installed predecessor, and the existing
    /// branch reading between them. Never feeds back into acceptance or order.
    #[allow(clippy::too_many_arguments)]
    fn trace_reseed_terminal(
        &self,
        attempt: Option<u64>,
        nodes: &[MarchNode],
        left_t: f64,
        right_t: f64,
        depth: usize,
        lock: Option<f64>,
        path: &str,
        result: Result<(), &KernelRefusal>,
    ) {
        let Some(attempt) = attempt else { return };
        if !reseed_census_enabled() {
            return;
        }
        let mut row = serde_json::json!({
            "attempt": attempt, "edge": self.edge.id, "left_t": left_t, "right_t": right_t,
            "depth": depth, "lock": lock, "phase": "terminal", "path": path,
        });
        match result {
            Err(error) => {
                row["outcome"] = serde_json::json!("declined");
                row["error"] = serde_json::json!(error.to_string());
            }
            Ok(()) => {
                row["outcome"] = serde_json::json!("installed");
                if let [.., before, installed] = nodes {
                    let left = Continued { t: before.t, uv: before.uv, center: Some(before.station.center) };
                    let right = Continued { t: installed.t, uv: installed.uv, center: Some(installed.station.center) };
                    let hop = branch_hop([self.surface1, self.surface2], self.edge, self.rho_at, &left, &right);
                    row["installed_t"] = serde_json::json!(installed.t);
                    row["installed_center"] = serde_json::json!([installed.station.center.x, installed.station.center.y, installed.station.center.z]);
                    row["predecessor_t"] = serde_json::json!(before.t);
                    row["predecessor_center"] = serde_json::json!([before.station.center.x, before.station.center.y, before.station.center.z]);
                    row["step"] = serde_json::json!(installed.station.center.sub(before.station.center).length());
                    row["incoherent"] = serde_json::json!(hop.is_some());
                    row["hop"] = serde_json::json!(hop.map(|reason| reason.to_string()));
                }
            }
        }
        write_reseed_row(row);
    }
}

/// Optional read-only census of cached stations re-solved after refinement.
/// The post-solve coherence reading never feeds back into acceptance.
#[allow(clippy::too_many_arguments)]
fn trace_closed_reseed(attempt: Option<u64>, edge: u64, left_t: f64, right_t: f64, depth: usize, lock: Option<f64>, phase: &str, incoherent: bool) {
    if !reseed_census_enabled() {
        return;
    }
    write_reseed_row(serde_json::json!({
        "attempt":attempt,"edge":edge,"left_t":left_t,"right_t":right_t,"depth":depth,
        "lock":lock,"phase":phase,"incoherent":incoherent
    }));
}

/// Whether anything reads the census: the environment file, or a private
/// test sink. Checked before any row or branch reading is built.
fn reseed_census_enabled() -> bool {
    #[cfg(not(test))]
    let sink = false;
    sink || brep_geometry::env_read::var_os("BREP_CLOSED_RESEED_CENSUS").is_some()
}

/// Correlates every census row of one re-seeded station; numbering only.
fn next_reseed_attempt() -> u64 {
    static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
    NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

/// One census row, written whole with a single `write_all` so rows from
/// parallel marches never splice.
fn write_reseed_row(row: serde_json::Value) {
    #[cfg(not(test))]
    let captured = false;
    if captured {
        return;
    }
    if let Ok(path) = brep_geometry::env_read::var("BREP_CLOSED_RESEED_CENSUS") {
        use std::io::Write;
        if let Ok(mut file) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
            let _ = file.write_all(format!("{row}\n").as_bytes());
        }
    }
}


/// Characteristic length of a blend march: the LOCAL model scale of the
/// geometry actually being solved.
///
/// The march is a *local* solve — one edge, its two supports, and a rolling
/// ball — so the length its residual bars are measured against is the extent of
/// that neighbourhood, not the extent of the whole solid and emphatically not
/// its distance from the world origin (see [`crate::model_scale`]).  Two terms:
///
/// * the marched edge's own extent ([`crate::curve_model_scale`]), and
/// * the blend radius, because a fat ball on a short edge puts the contact
///   points and the spine `|ρ|` away from the edge — there the ball, not the
///   edge, sets the size of the geometry being solved.
///
/// Floored at 1.0, exactly as the origin-distance form it replaces was, so the
/// small end of the corpus keeps the bands it was tuned against and this change
/// moves ONE thing: placement-dependence.
pub fn march_model_scale(
    curve: &NurbsCurve,
    t0: f64,
    t1: f64,
    radius: f64,
) -> Result<f64, KernelRefusal> {
    Ok(crate::curve_model_scale(curve, t0, t1).or_refuse(KernelStage::Refine, "curve_model_scale")?
        .max(radius.abs())
        .max(1.0))
}

/// March the closed edge once around with ADAPTIVE, sagitta-driven station
/// placement (OCCT `BRepBlend_Walking` deflection control — filleting
/// study §1 stage 4, §6 lesson 4).  Returns the stations in parameter
/// order; the last is the first again (u-coordinates unwrapped
/// continuously, so on a closed carrier the final u differs from the first
/// by the carrier period).  The endpoint stations sit exactly at t_start /
/// t_start + span (or, when anchored, exactly ON the seam meridian with t
/// freed — unchanged from the fixed grid), and the count adapts between
/// SEED_INTERVALS + 1 and MAX_STATIONS + 1 with the spine's curvature.
/// Fallback eligibility follows the solve phase, never the refusal's wording.
/// Once local refinement starts, keep its anchors and its original typed error.
#[derive(Debug)]
pub(super) enum ClosedMarchFailure {
    Initial(KernelRefusal),
    Refinement(KernelRefusal),
}
impl From<KernelRefusal> for ClosedMarchFailure {
    fn from(error: KernelRefusal) -> Self { Self::Initial(error) }
}
impl ClosedMarchFailure {
    fn into_refusal(self) -> KernelRefusal {
        match self { Self::Initial(error) | Self::Refinement(error) => error }
    }
    pub(super) fn into_initial(self) -> Result<KernelRefusal, KernelRefusal> {
        match self { Self::Initial(error) => Ok(error), Self::Refinement(error) => Err(error) }
    }
}

pub fn march_stations(
    edge: &EdgeRecord,
    first: &BlendMate,
    second: &BlendMate,
    radius_at: &dyn Fn(f64) -> f64,
    anchor_u: Option<f64>,
    fold: super::chain::FoldPolicy,
    depth_budget: usize,
) -> Result<Vec<Station>, KernelRefusal> {
    march_stations_impl(edge, first, second, radius_at, anchor_u, fold, depth_budget, None, None)
        .map_err(ClosedMarchFailure::into_refusal)
}

#[allow(clippy::too_many_arguments)]
pub fn march_stations_with_rail_bar(
    edge: &EdgeRecord,
    first: &BlendMate,
    second: &BlendMate,
    radius_at: &dyn Fn(f64) -> f64,
    anchor_u: Option<f64>,
    fold: super::chain::FoldPolicy,
    depth_budget: usize,
    rail_bar: f64,
    wall: Option<ClosedWallCheck>,
) -> Result<Vec<Station>, ClosedMarchFailure> {
    march_stations_impl(edge, first, second, radius_at, anchor_u, fold, depth_budget, Some(rail_bar), wall)
}

/// The closed-edge FILLET's wall verdict: a constant-radius rolling ball's
/// wall is judged between its rails against the ball's own sweep, at the
/// same declared reading and probes as the closed chain's
/// (`chain::declared_wall_probe`), against the unchanged `bar`
/// (`intersection_fit`). A chamfer, or a varying radius, has no single ball
/// to judge against and passes `None`.
#[derive(Clone, Copy, Debug)]
pub(super) struct ClosedWallCheck {
    pub(super) radius: f64,
    pub(super) bar: f64,
    /// The construction request (`KernelTolerances::model`) a PLAIN fillet's
    /// accepted wall is then refined toward, as the closed chain's is; `None`
    /// judges acceptance only.
    pub(super) model: Option<f64>,
}

thread_local! {
    /// The closed-edge march's unmet construction request, for the lane to
    /// report once its body is built: (declared reading, why it stopped,
    /// local rounds ATTEMPTED, stations of the rung that SHIPS, station
    /// ceiling). On `Rejected` the attempted round is one past the kept rung;
    /// the stations and reading are the kept rung's. Written by the march,
    /// taken by `blend_closed_edge_impl`.
    /// The closed-edge request's last reading: (worst rail over the request
    /// fractions, unreadable rail intervals, worst declared wall), for the
    /// report's detail. Written by the march, taken by `blend_closed_edge_impl`.
    pub(super) static CLOSED_REQUEST_RAILS: std::cell::Cell<Option<(f64, usize, f64)>> = const { std::cell::Cell::new(None) };
    pub(super) static CLOSED_MODEL_UNMET: std::cell::Cell<Option<(f64, crate::BudgetReason, usize, usize, usize)>> =
        const { std::cell::Cell::new(None) };
}

/// Centres per interval for the closed-edge wall verdict (probes at the even
/// ones, as the chain's `2 * LOCAL_RAIL_STENCIL`).
const CLOSED_WALL_CENTRES: usize = 32;
/// Section-angle probes across the wall, k/8 for k = 1..7.
const CLOSED_WALL_SECTIONS: usize = 8;

/// `BREP_BLEND_WALL_CENTRE_REUSE` (on unless `=0`/`off`): the closed-edge
/// wall verdict's exact centres, kept across the refinement ladder's rounds
/// of one march. A round re-reads every interval's wall on its refitted rows,
/// but an interval the round did not split solves the same centres: they are
/// a function of the interval's left node (t, uv, centre), its right t, the
/// predict switch and the Jacobian the previous interval left, all read here
/// to the bit, and the march frame, which one march does not change. A hit
/// returns the stored centres and the Jacobian they left, so every later
/// interval solves from the same state: byte-identical by construction.
/// `BREP_BLEND_WALL_CENTRE_REUSE_CHECK=1` re-solves each hit and panics on a
/// disagreement; `=<path>` also appends each hit's verdict to that file.
#[derive(Default)]
pub(super) struct WallCentreCache {
    entries: std::collections::HashMap<Vec<u64>, (Option<Vec<Vec3>>, Option<[[f64; 4]; 4]>)>,
}

pub(crate) fn wall_centre_reuse_on() -> bool {
    crate::switch!(live "BREP_BLEND_WALL_CENTRE_REUSE", true)
}

impl WallCentreCache {
    fn centres(
        &mut self,
        left: &MarchNode,
        right_t: f64,
        predict: bool,
        jacobian: &mut Option<[[f64; 4]; 4]>,
        solve: impl Fn(&mut Option<[[f64; 4]; 4]>) -> Option<Vec<Vec3>>,
    ) -> Option<Vec<Vec3>> {
        let mut key = Vec::with_capacity(27);
        key.extend([left.t.to_bits(), right_t.to_bits(), predict as u64]);
        key.extend(left.uv.iter().map(|value| value.to_bits()));
        let center = left.station.center;
        key.extend([center.x.to_bits(), center.y.to_bits(), center.z.to_bits()]);
        match jacobian {
            Some(matrix) => {
                key.push(1);
                key.extend(matrix.iter().flatten().map(|value| value.to_bits()));
            }
            None => key.push(0),
        }
        if let Some((centres, after)) = self.entries.get(&key) {
            crate::blend::record_count("count.closed.march.wall_centre_reused", 1);
            if let Some(check) = brep_geometry::env_read::var_os("BREP_BLEND_WALL_CENTRE_REUSE_CHECK") {
                let mut fresh_jacobian = *jacobian;
                let fresh = solve(&mut fresh_jacobian);
                let bits = |c: &Option<Vec<Vec3>>| c.as_ref().map(|c| c.iter().flat_map(|p| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]).collect::<Vec<u64>>());
                let jbits = |j: &Option<[[f64; 4]; 4]>| j.map(|m| m.iter().flatten().map(|v| v.to_bits()).collect::<Vec<u64>>());
                crate::blend::record_count("count.closed.march.wall_centre_reuse_checked", 1);
                let agrees = bits(&fresh) == bits(centres) && jbits(&fresh_jacobian) == jbits(after);
                // A value other than `1` names a file each check appends its
                // verdict to, so a census reads how many hits it checked.
                if check != "1" {
                    use std::io::Write;
                    if let Ok(mut file) = std::fs::OpenOptions::new().create(true).append(true).open(&check) {
                        let _ = writeln!(file, "{}", if agrees { "agree" } else { "DISAGREE" });
                    }
                }
                assert!(agrees, "BREP_BLEND_WALL_CENTRE_REUSE_CHECK: the kept centres of t {} .. {right_t} disagree with a fresh solve", left.t);
            }
            *jacobian = *after;
            return centres.clone();
        }
        let centres = solve(jacobian);
        self.entries.insert(key, (centres.clone(), *jacobian));
        centres
    }
}

/// `BREP_BLEND_CLOSED_REQUEST_STALL` (on unless `=0`/`off`; promoted 2026-11-20): the closed-edge
/// ladder stops refining an accepted rung toward the construction request
/// once a round's reading is no longer under [`REQUEST_STALL_RATIO`] of the
/// best before it. Measured 2026-11-20 on the slant-cut cylinder grown by 1:
/// the request (1e-7) read 5.0, 2.2, 1.75, 1.59, 1.82, 1.70, 1.92e-7 over
/// rounds 0..6 and ended unmet after all six, the fitted wall's own reading
/// plateauing (its uncertainty is 1.5e-11).
pub(crate) fn closed_request_stall_on() -> bool {
    crate::switch!(live "BREP_BLEND_CLOSED_REQUEST_STALL", true)
}

/// A request round must read under this fraction of the best earlier round.
const REQUEST_STALL_RATIO: f64 = 0.8;

/// Every interval's largest DECLARED wall reading (reading + uncertainty)
/// on the fitted fillet `rows`, `None` where any centre did not solve or any
/// probe was unreadable (which fails the interval). Each interval's exact ball
/// centres are continued node to node from its left station, under the
/// march's own branch guard.
fn closed_wall_interval_misses(
    rows: &FittedRows,
    nodes: &[MarchNode],
    parameters: &[f64],
    radius: f64,
    frame: &MarchFrame<'_>,
    mut reuse: Option<&mut WallCentreCache>,
) -> Vec<Option<f64>> {
    let [low, high] = rows.u_domain;
    let [v_low, v_high] = match rows.surface.domain_v() {
        Ok(domain) => domain,
        Err(_) => return vec![None; nodes.len().saturating_sub(1)],
    };
    // Lane G row 3 (`closed_wall_predict_on`): each centre is solved by the
    // chord solver from a seed extrapolated through the last three centres
    // (quadratic in t; linear from two, the neighbour's own (u, v) from one),
    // with the Jacobian carried from centre to centre across the whole rim.
    // Off the switch, the plain continuation from the neighbour, as before.
    let sections: Vec<f64> = (1..CLOSED_WALL_SECTIONS)
        .map(|k| v_low + (v_high - v_low) * k as f64 / CLOSED_WALL_SECTIONS as f64).collect();
    let samples = wall_samples::WallSamples::new(&rows.surface, &sections);
    let predict = crate::blend::closed_wall_predict_switch();
    let mut jacobian: Option<[[f64; 4]; 4]> = None;
    (0..nodes.len().saturating_sub(1))
        .map(|interval| {
            let (left, right) = (&nodes[interval], &nodes[interval + 1]);
            let centres_timing = crate::blend::BlendTimer::start("timing.closed.march.ladder.wall.centres_ms");
            // The interval's exact centres, continued from its left node
            // under the Jacobian the previous interval left (`jacobian`, read
            // and written). `None` where a solve failed.
            let solve = |jacobian: &mut Option<[[f64; 4]; 4]>| -> Option<Vec<Vec3>> {
                let mut centres = Vec::with_capacity(CLOSED_WALL_CENTRES + 1);
                centres.push(left.station.center);
                let mut previous = left.clone();
                let mut previous_section = None;
                let mut history: Vec<(f64, [f64; 4])> = vec![(left.t, left.uv)];
                for step in 1..CLOSED_WALL_CENTRES {
                    let t = left.t + (right.t - left.t) * step as f64 / CLOSED_WALL_CENTRES as f64;
                    previous = if predict {
                        let seed = extrapolated_seed(&history, t);
                        let node = frame.continue_node_predicted(&previous, seed, t, jacobian, &mut previous_section).ok()?;
                        history.push((t, node.uv));
                        if history.len() > 3 {
                            history.remove(0);
                        }
                        crate::blend::record_count("count.closed.march.wall_centre_predicted", 1);
                        node
                    } else {
                        frame.continue_node(previous.t, previous.uv, previous.station.center, t, None, true).ok()?
                    };
                    centres.push(previous.station.center);
                }
                Some(centres)
            };
            let centres = match reuse.as_deref_mut() {
                Some(cache) => cache.centres(left, right.t, predict, &mut jacobian, solve),
                None => solve(&mut jacobian),
            };
            centres_timing.stop();
            let mut centres = centres?;
            crate::blend::record_count("count.closed.march.wall_centres", (CLOSED_WALL_CENTRES - 1) as u64);
            let _probes_timing = crate::blend::BlendTimer::start("timing.closed.march.ladder.wall.probes_ms");
            centres.push(right.station.center);
            let prepared = super::chain::PreparedWall::for_interval(&centres);
            let (from, to) = (parameters[interval], parameters[interval + 1]);
            let mut declared = 0.0_f64;
            for step in (2..CLOSED_WALL_CENTRES).step_by(2) {
                let u = low + (high - low) * (from + (to - from) * step as f64 / CLOSED_WALL_CENTRES as f64);
                let basis = samples.as_ref().map(|samples| samples.row(u));
                for (section, &v) in sections.iter().enumerate() {
                    let point = match (&samples, &basis) {
                        (Some(samples), Some(basis)) => samples.point(basis, section),
                        _ => rows.surface.evaluate(u, v),
                    }.ok()?;
                    let (reading, uncertainty) = match &prepared {
                        Some(cache) => cache.read(point, step, step as f64 / CLOSED_WALL_CENTRES as f64, radius),
                        None => super::chain::declared_wall_probe_located(point, &centres, step, step as f64 / CLOSED_WALL_CENTRES as f64, radius),
                    }?;
                    declared = declared.max(reading + uncertainty);
                }
            }
            declared.is_finite().then_some(declared)
        })
        .collect()
}

/// The (u, v, a, b) at `t` extrapolated through the last solves in `history`
/// (at most three, in increasing t): the Lagrange quadratic through three,
/// the line through two, the last point itself from one. The seed of a
/// predicted centre ([`closed_wall_interval_misses`] under
/// `closed_wall_predict_on`); never a result.
fn extrapolated_seed(history: &[(f64, [f64; 4])], t: f64) -> [f64; 4] {
    match history {
        [.., (ta, a), (tb, b), (tc, c)] if ta < tb && tb < tc => {
            let la = (t - tb) * (t - tc) / ((ta - tb) * (ta - tc));
            let lb = (t - ta) * (t - tc) / ((tb - ta) * (tb - tc));
            let lc = (t - ta) * (t - tb) / ((tc - ta) * (tc - tb));
            let mut seed = [0.0; 4];
            for (index, value) in seed.iter_mut().enumerate() {
                *value = la * a[index] + lb * b[index] + lc * c[index];
            }
            if seed.iter().all(|value| value.is_finite()) { seed } else { *c }
        }
        [.., (tb, b), (tc, c)] if tb < tc => {
            let ratio = (t - tc) / (tc - tb);
            let mut seed = [0.0; 4];
            for (index, value) in seed.iter_mut().enumerate() {
                *value = c[index] + ratio * (c[index] - b[index]);
            }
            if seed.iter().all(|value| value.is_finite()) { seed } else { *c }
        }
        [.., (_, c)] => *c,
        [] => [0.0; 4],
    }
}

fn march_stations_impl(
    edge: &EdgeRecord,
    first: &BlendMate,
    second: &BlendMate,
    radius_at: &dyn Fn(f64) -> f64,
    anchor_u: Option<f64>,
    fold: super::chain::FoldPolicy,
    depth_budget: usize,
    rail_bar: Option<f64>,
    wall: Option<ClosedWallCheck>,
) -> Result<Vec<Station>, ClosedMarchFailure> {
    let span = edge.t1 - edge.t0;
    let radius_extent = [0.0, 0.5, 1.0]
        .into_iter()
        .map(|fraction| radius_at(edge.t0 + span * fraction).abs())
        .fold(0.0, f64::max);
    let scale = march_model_scale(&edge.curve, edge.t0, edge.t1, radius_extent)?;
    crate::report_scale_migration("blend_march_closed", scale, || {
        let a = edge.curve.evaluate(edge.t0).unwrap_or_default();
        let b = edge.curve.evaluate(edge.t0 + span * 0.5).unwrap_or_default();
        a.length().max(b.length()).max(1.0)
    });
    let surface1 = &first.face.surface;
    let surface2 = &second.face.surface;
    let signs = [first.rho.signum(), second.rho.signum()];
    let rho_at = |t: f64| -> [f64; 2] {
        let radius = radius_at(t);
        [signs[0] * radius, signs[1] * radius]
    };
    let u_span = {
        let [u0, u1] = surface1.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
        u1 - u0
    };
    // Anchoring: find the edge parameter whose tangency point sits on ANY
    // periodic image of the F1 seam meridian, then distribute stations from
    // there once around. Boolean pcurves are deliberately allowed to stay
    // unwrapped (for example [0.25, 1.25]); comparing only against the base
    // domain start would choose the wrong meridian and make the anchored
    // Newton cross most of the loop before it could converge.
    let (t_start, anchor_u) = if let Some(base_lock) = anchor_u {
        // Seed t: where the EDGE pcurve on F1 crosses the seam meridian.
        let mut best = (edge.t0, f64::INFINITY, base_lock);
        for index in 0..=64 {
            let t = edge.t0 + span * index as f64 / 64.0;
            let uv = edge_uv_on_face(first.coedge, edge, t)?;
            let lap = ((uv[0] - base_lock) / u_span).round();
            let lock = base_lock + lap * u_span;
            let distance = (uv[0] - lock).abs();
            if distance < best.1 {
                best = (t, distance, lock);
            }
        }
        (best.0, Some(best.2))
    } else {
        (edge.t0, None)
    };
    let mut seed = {
        let t = t_start.clamp(edge.t0, edge.t1);
        let uv1 = edge_uv_on_face(first.coedge, edge, t)?;
        let uv2 = edge_uv_on_face(second.coedge, edge, t)?;
        [uv1[0], uv1[1], uv2[0], uv2[1]]
    };
    if let Some(u_lock) = anchor_u {
        seed[0] = u_lock;
    }
    if brep_geometry::env_read::var("BREP_DEBUG_BLEND_MARCH").is_ok() {
        eprintln!(
            "anchor seed: t={t_start:.9} lock={anchor_u:?} uv={seed:?} u_span={u_span:.9}"
        );
    }
    // Refinement bar: the kernel's committed fit accuracy, from the SAME
    // policy the blending pipeline instantiates at its tolerance sites
    // (fillet/edges.rs, fillet/tool.rs pass model = 1e-7).
    // `intersection_fit` is the "maximum geometric error accepted while
    // fitting" band — the accuracy the marched-and-fitted rows commit to —
    // NOT OCCT's fixed 0.88/0.98 walking constants.  `scale` is this module's
    // march scale ([`march_model_scale`] — the marched edge's own extent, the
    // same convention the Newton and closure tolerances use); its only effect
    // here is the ladder's scale·1e-8 floor, which the 20·model term dominates
    // for anything smaller than ~200 units ACROSS.  (It read "within ~200 units
    // of the origin" until audit slice 0, when the scale stopped depending on
    // where the part sits and started depending on how big it is.)
    let fit_tolerance = crate::KernelTolerances::for_scale(scale, 1e-7).intersection_fit;
    let frame = MarchFrame {
        edge,
        surface1,
        surface2,
        rho_at: &rho_at,
        signs,
        scale,
        fit_tolerance,
        depth_budget,
        station_solver: torus_plane::Solver::new([surface1, surface2]),
    };
    let mut nodes: Vec<MarchNode> = Vec::with_capacity(SEED_INTERVALS + 1);
    let seed_timing = crate::blend::BlendTimer::start("timing.closed.march.seed_ms");
    nodes.push(frame.solve_node(t_start, seed, anchor_u)?);
    for index in 1..=SEED_INTERVALS {
        let t = t_start + span * index as f64 / SEED_INTERVALS as f64;
        // Anchored marches free t and freeze u on the seam meridian at BOTH
        // endpoints so both ends of the support pcurve land exactly on the
        // seam; the closing lock advances by the carrier period travelled.
        let lock = if anchor_u.is_some() && index == SEED_INTERVALS {
            let u_direction = (nodes[1].uv[0] - nodes[0].uv[0]).signum();
            anchor_u.map(|u| u + u_direction * u_span)
        } else {
            None
        };
        frame.march_interval(&mut nodes, t, lock, None, 0)?;
    }
    seed_timing.stop();
    crate::blend::record_count("count.closed.march.seed_stations", nodes.len() as u64);
    // Read-only census: distinguish closing-lock winding from curve/edge wrapping.
    // This flag never changes the marched stations or any acceptance decision.
    if brep_geometry::env_read::var_os("BREP_TRACE_CLOSED_STATIONS").is_some() {
        let edge_uv0 = edge_uv_on_face(first.coedge, edge, edge.t0);
        let edge_uv1 = edge_uv_on_face(first.coedge, edge, edge.t1);
        eprintln!("C3-CLOSE-RANGE edge={} edge_range=[{:.17e},{:.17e}] curve_domain={:?} t_start={:.17e} intended_end={:.17e} anchor={:?} u_span={:.17e} edge_uv0={:?} edge_uv1={:?}",
            edge.id, edge.t0, edge.t1, edge.curve.domain(), t_start, t_start + span, anchor_u, u_span, edge_uv0, edge_uv1);
        for fraction in [1e-6, 1e-3, 0.1] {
            let delta = span * fraction;
            let past = edge.curve.point_and_unit_tangent_extended(edge.t1 + delta, edge.t0, edge.t1);
            let wrapped = edge.curve.point_and_unit_tangent_extended(edge.t0 + delta, edge.t0, edge.t1);
            eprintln!("C3-CLOSE-WRAP edge={} fraction={fraction:.17e} past={past:?} edge_wrapped={wrapped:?}", edge.id);
        }
        for (index, node) in nodes.iter().enumerate() {
            match edge.curve.point_and_unit_tangent_extended(node.t, edge.t0, edge.t1) {
                Ok((point, tangent)) => eprintln!("C3-CLOSE-SPINE {}", serde_json::json!({
                    "edge":edge.id, "index":index, "t":node.t, "spine":point,
                    "tangent":tangent, "weight":node.station.weight, "radius":radius_at(node.t),
                    "reach_ratio":node.station.center.sub(point).length()*node.station.weight/radius_at(node.t).abs()
                })),
                Err(error) => eprintln!("C3-CLOSE-SPINE-ERROR edge={} index={index} {error}", edge.id),
            }
            eprintln!("C3-CLOSE-NODE edge={} index={index} t={:.17e} uv={:?} p1={:?} p2={:?} center={:?}",
                edge.id, node.t, node.uv, node.station.p1, node.station.p2, node.station.center);
        }
    }
    debug_assert!(
        nodes.len() <= (SEED_INTERVALS << depth_budget) + 1,
        "adaptive march exceeded its hard station cap"
    );
    // Does the wall this march would carry FOLD? The centre curve is the same
    // whichever lane marches it, so the closed-edge march asks the same
    // question the chain march does (`blend/fold.rs`) — measured by re-solving
    // the tangency system either side of each station, never off the station
    // spacing, which on a bend the size of the radius reads clean.  Under
    // `FoldPolicy::Carve` the caller has already read the fold and is about to
    // carve the folded lens out of the wall (`blend/carve.rs`), so the march
    // builds it.
    let check_fold = |nodes: &[MarchNode]| -> Result<(), KernelRefusal> {
      let _fold_timing = crate::blend::BlendTimer::start("timing.closed.march.fold_ms");
      if fold == super::chain::FoldPolicy::Refuse {
        // Lane R1 row 2 (lane B's B2): on coaxial revolution mates with one
        // ball the centre curve is a parallel circle and each contact runs
        // along a parallel of its mate, so the two things the probe measures
        // (the centre curve's curvature, each mate's normal curvature along
        // the contact track) are read exactly here; the probe runs whenever
        // the reading is not clear by a margin or the mates are not that.
        if revolution_fold_clear(nodes, first, second, radius_at) {
            crate::blend::record_count("count.closed.march.fold_closed_form", 1);
            return Ok(());
        }
        crate::blend::record_count("count.closed.march.fold_probes", 1);
        let probe = |t: f64,
                     seed: [f64; 4]|
         -> Result<([f64; 4], Vec3, Vec3, Vec3), KernelRefusal> {
            let node = frame.solve_node(t, seed, None)?;
            Ok((node.uv, node.station.p1, node.station.p2, node.station.center))
        };
        let probed: Vec<(f64, [f64; 4])> = nodes.iter().map(|node| (node.t, node.uv)).collect();
        let fold_radius = |t: f64| radius_at(t).abs();
        super::fold::check_wall_fold(
            &fold_radius,
            span,
            &probed,
            &probe,
            edge,
            [first.face, second.face],
            scale,
        )?;
    }
      Ok(())
    };
    check_fold(&nodes)?;
    let mut refinement_started = false;
    if let Some(bar) = rail_bar {
        // Analytic revolution rows already carry the exact rail geometry. The
        // rows builder's only `None` is the axis recogniser's, so the gate asks
        // that and does not build (and discard) the exact rows the caller
        // builds again after the march (lane B row B5, lane R1 row 1).
        if closed_revolution_axis(first, second).is_none() {
            refinement_started = true;
            (|| -> Result<(), KernelRefusal> {
            let original_count = nodes.len();
            let station_ceiling = (SEED_INTERVALS << (MAX_REFINEMENT_DEPTH + 4)) + 1;
            // The rung last ACCEPTED (rails and wall inside their bars) while
            // the construction request refines past it, with its declared
            // wall reading; and why the request stopped short, if it did.
            let mut accepted: Option<(Vec<MarchNode>, f64)> = None;
            let mut unmet: Option<(f64, crate::BudgetReason, usize, usize)> = None;
            // Whether any round replaced the node set (a refinement, or the
            // accepted rung restored over a rejected one): the fold probe
            // after the ladder reads the nodes it ships, and the seed march's
            // probe already read these very nodes when nothing replaced them.
            let mut nodes_changed = false;
            let mut wall_centres = wall_centre_reuse_on().then(WallCentreCache::default);
            let request_stall = closed_request_stall_on();
            let mut best_request: Option<f64> = None;
            for round in 0..=REFINE_ROUNDS {
                crate::blend::record_count("count.closed.march.rounds", 1);
                let stations: Vec<Station> = nodes.iter().map(|node| node.station).collect();
                let parameters = closed_station_parameters(&stations, [surface1, surface2]);
                // The two rails are independent of the rational middle row.
                // Fitting the chamfer rows here lets rail refinement proceed
                // even when a coarse fillet middle row has negative weights.
                let fit_timing = crate::blend::BlendTimer::start("timing.closed.march.ladder.fit_ms");
                let rows = fit_closed_rows(&stations, &parameters, true)?;
                fit_timing.stop();
                if brep_geometry::env_read::var_os("BREP_TRACE_CLOSED_RAIL_FEET").is_some() {
                    trace_closed_rail_feet(&rows, &stations, &parameters,
                        [&first.face.surface, &second.face.surface]);
                }
                let rails_timing = crate::blend::BlendTimer::start("timing.closed.march.ladder.rails_ms");
                let misses = closed_rail_interval_misses(&rows, &stations, &parameters,
                    [&first.face.surface, &second.face.surface])?;
                rails_timing.stop();
                let worst = misses.iter().copied().fold(0.0_f64, f64::max);
                let mut count = misses.iter().filter(|&&miss| miss > bar).count();
                if brep_geometry::env_read::var("BREP_DEBUG_CLOSED_RAILS").is_ok() {
                    eprintln!("closed local rails: edge {} round {round} original {original_count} stations {} failing {count} worst {worst:.9e} bar {bar:.9e} anchor={anchor_u:?}", edge.id, nodes.len());
                }
                // Rails on their carriers, a FILLET's wall is judged between
                // them against the ball's own sweep (`ClosedWallCheck`): the
                // rails can stand on their carriers while the wall stands off
                // the ball (the 20-degree crossing's single closed exit edge
                // shipped a wall 4.98e-6 off the exact sweep against the 2e-6
                // bar, read input-only). An interval whose
                // declared reading is over the bar, or unreadable, refines
                // like a rail interval; one that passes adds no station, so a
                // wall already inside the bar builds exactly as it did.
                let mut wall_failing: Vec<bool> = Vec::new();
                let mut wall_worst = 0.0_f64;
                let mut walls_read: Option<Vec<Option<f64>>> = None;
                if count == 0 {
                    if let Some(check) = wall {
                        let wall_fit_timing = crate::blend::BlendTimer::start("timing.closed.march.ladder.wall.fit_ms");
                        let fillet = fit_closed_rows(&stations, &parameters, false);
                        wall_fit_timing.stop();
                        match fillet {
                            Ok(fillet) => {
                                let wall_read_timing = crate::blend::BlendTimer::start("timing.closed.march.ladder.wall.read_ms");
                                let walls = closed_wall_interval_misses(&fillet, &nodes, &parameters, check.radius, &frame, wall_centres.as_mut());
                                wall_read_timing.stop();
                                wall_failing = walls.iter().map(|wall| !matches!(wall, Some(declared) if *declared <= check.bar)).collect();
                                wall_worst = walls.iter().flatten().copied().fold(0.0_f64, f64::max);
                                count = wall_failing.iter().filter(|&&failing| failing).count();
                                if brep_geometry::env_read::var("BREP_DEBUG_CLOSED_RAILS").is_ok() {
                                    eprintln!("closed local wall: edge {} round {round} stations {} failing {count} ({} unreadable) worst declared {wall_worst:.9e} bar {:.9e}",
                                        edge.id, nodes.len(), walls.iter().filter(|wall| wall.is_none()).count(), check.bar);
                                }
                                walls_read = Some(walls);
                            }
                            // The fillet rows themselves do not fit: the lane's
                            // own fit after the march refuses as it always has.
                            Err(_) => {}
                        }
                    }
                }
                if count == 0 {
                    // ACCEPTED. A plain fillet's wall is then refined toward
                    // the construction request, in exactly the intervals whose
                    // declared reading is over it (the closed chain's request,
                    // `chain::wall_model_missing`, on the same reading), within
                    // the same rounds and ceiling; a wall inside it everywhere
                    // inserts nothing and builds as accepted.
                    let request = wall.and_then(|check| check.model).zip(walls_read.as_ref());
                    let Some((model, walls)) = request else { break };
                    // The RAILS against the same request: the shipped support
                    // curves ARE these rails, so a rail standing off its
                    // carrier ships that miss. Read at j/16 of every interval
                    // (the acceptance read above reads three points); an
                    // unreadable read is short. Acceptance is unchanged.
                    let request_timing = crate::blend::BlendTimer::start("timing.closed.march.ladder.request_ms");
                    let rails = closed_rail_interval_misses_at(&rows, &stations, &parameters,
                        [&first.face.surface, &second.face.surface], &CLOSED_REQUEST_RAIL_FRACTIONS)
                        .unwrap_or_else(|_| vec![f64::NAN; walls.len()]);
                    request_timing.stop();
                    let rails = if rails.len() == walls.len() { rails } else { vec![f64::NAN; walls.len()] };
                    let missing: Vec<bool> = walls
                        .iter()
                        .zip(&rails)
                        .map(|(wall, &rail)| !matches!(wall, Some(declared) if *declared <= model) || !(rail <= model))
                        .collect();
                    let short = missing.iter().filter(|&&missing| missing).count();
                    if short == 0 {
                        break;
                    }
                    let rail_worst = rails.iter().copied().filter(|rail| rail.is_finite()).fold(0.0_f64, f64::max);
                    let declared = walls.iter().flatten().copied().fold(0.0_f64, f64::max).max(rail_worst);
                    CLOSED_REQUEST_RAILS.with(|slot| slot.set(Some((
                        rail_worst,
                        rails.iter().filter(|rail| !rail.is_finite()).count(),
                        walls.iter().flatten().copied().fold(0.0_f64, f64::max),
                    ))));
                    // `BREP_BLEND_CLOSED_REQUEST_STALL` (on by default): a round
                    // whose request reading is not under REQUEST_STALL_RATIO
                    // of the best earlier round's has stalled (the inserted
                    // stations do not lower it), so the rung it reads ships
                    // as the request's last, reported as stalled.
                    // Acceptance is unchanged: this rung passed its bars.
                    if request_stall {
                        if best_request.is_some_and(|best| !(declared < REQUEST_STALL_RATIO * best)) {
                            crate::blend::record_count("count.closed.march.request_stalled", 1);
                            unmet = Some((declared, crate::BudgetReason::Stalled, round, nodes.len()));
                            break;
                        }
                        best_request = Some(best_request.map_or(declared, |best: f64| best.min(declared)));
                    }
                    if round == REFINE_ROUNDS {
                        unmet = Some((declared, crate::BudgetReason::RoundsSpent, round, nodes.len()));
                        break;
                    }
                    if nodes.len() + short > station_ceiling {
                        unmet = Some((declared, crate::BudgetReason::StationCeiling, round, nodes.len()));
                        break;
                    }
                    // Each short interval by its measured declared reading
                    // against the request.
                    let counts: Vec<usize> = walls
                        .iter()
                        .zip(&rails)
                        .map(|(&reading, &rail)| stations_for_miss(reading, model).max(stations_for_miss(Some(rail), model)))
                        .collect();
                    let refine_timing = crate::blend::BlendTimer::start("timing.closed.march.ladder.refine_ms");
                    let refined = refine_closed_node_counts(&nodes, &counts, station_ceiling, |previous, t| {
                        frame.continue_node(previous.t, previous.uv, previous.station.center, t, None, true)
                    });
                    refine_timing.stop();
                    match refined {
                        Ok(refined) => {
                            accepted = Some((nodes.clone(), declared));
                            nodes = refined;
                            nodes_changed = true;
                            continue;
                        }
                        Err(_) => {
                            // The attempted round counts; the rung that ships
                            // is this accepted one.
                            unmet = Some((declared, crate::BudgetReason::Incoherent, round + 1, nodes.len()));
                            break;
                        }
                    }
                }
                // A rung the REQUEST refined that no longer passes acceptance:
                // the accepted rung stands, and says so.
                if let Some((kept, declared)) = accepted.take() {
                    unmet = Some((declared, crate::BudgetReason::Rejected, round, kept.len()));
                    nodes = kept;
                    nodes_changed = true;
                    break;
                }
                if round == REFINE_ROUNDS || nodes.len() + count > station_ceiling {
                    let what = if wall_failing.is_empty() {
                        format!("rails stand {worst:.9e} off their carriers (bar {bar:.9e})")
                    } else {
                        format!("wall stands {wall_worst:.9e} off the rolling ball between its rails ({count} interval(s) over the bar or unreadable)")
                    };
                    return Err(KernelRefusal::non_convergence(KernelStage::Refine,
                        super::miter::MARCHED_FIT_OFF_CARRIERS_WHAT,
                        format!("blend: closed edge {} {what} after {} stations and {round} local rounds; bounded refinement exhausted", edge.id, nodes.len())));
                }
                // The intervals to refine, each by its measured miss: rails
                // over their bar, or (rails passing) walls failing theirs.
                let counts: Vec<usize> = if wall_failing.is_empty() {
                    misses.iter().map(|&miss| stations_for_miss(Some(miss), bar)).collect()
                } else {
                    let walls = walls_read.as_ref().expect("a wall verdict read");
                    let target = wall.map_or(f64::NAN, |check| check.bar);
                    walls.iter().map(|&reading| stations_for_miss(reading, target)).collect()
                };
                let refine_timing = crate::blend::BlendTimer::start("timing.closed.march.ladder.refine_ms");
                let refined = refine_closed_node_counts(&nodes, &counts, station_ceiling, |previous, t| {
                    frame.continue_node(previous.t, previous.uv, previous.station.center, t, None, true)
                });
                refine_timing.stop();
                nodes = refined?;
                nodes_changed = true;
            }
            // Lane G row 1 (2026-10-14): the fold probe is a pure reading of
            // the nodes (`fold::check_wall_fold` solves either side of each
            // station from the nodes alone and keeps nothing), so a ladder
            // that inserted no station ships the nodes the seed march's probe
            // already passed, and probing them again returns the same verdict
            // at the same cost (7 ms of the half torus's 169 ms march). The
            // probe runs again only on nodes the ladder changed.
            if nodes_changed {
                check_fold(&nodes)?;
            }
            // `round` counts the local rounds ATTEMPTED; on `Rejected` the
            // stations (and the declared reading) are the KEPT accepted rung's
            // — the geometry that ships — not the attempted one's.
            CLOSED_MODEL_UNMET.with(|slot| slot.set(unmet.map(|(declared, reason, round, stations)| (declared, reason, round, stations, station_ceiling))));
            Ok(())
            })().map_err(ClosedMarchFailure::Refinement)?;
        }
    }
    let stations: Vec<Station> = nodes.into_iter().map(|node| node.station).collect();
    let first_station = &stations[0];
    let last_station = stations.last().expect("march produced stations");
    if last_station.p1.sub(first_station.p1).length() > 1e-6 * scale
        || last_station.p2.sub(first_station.p2).length() > 1e-6 * scale
    {
        let error = KernelRefusal::non_convergence(KernelStage::Refine, "closed_march_closure", "blend: closed-edge march did not return to its start");
        return Err(if refinement_started { ClosedMarchFailure::Refinement(error) } else { ClosedMarchFailure::Initial(error) });
    }
    Ok(stations)
}


/// Chord-length parameters over the mean of the two support polylines,
/// normalised to [0, 1] (§4.9: station spacing proportional to the mean
/// support arc length).
/// A closed torus/plane rim is smooth in the tube angle. Chord-length
/// parameters retain a small spacing-dependent ripple; use the geometric
/// angle only for a monotone complete tube circuit on recognized carriers.
/// The full solved grid, all refinement probes and all acceptance bars stay.
pub(super) fn closed_station_parameters(stations: &[Station], surfaces: [&NurbsSurface; 2]) -> Vec<f64> {
    if switch!("BREP_COMPACT_CLOSED_ROWS", true) && stations.len() >= 65 {
        for index in 0..2 {
            let Some(crate::AnalyticSurface::Torus { frame, major_radius, .. }) = surfaces[index].analytic() else { continue; };
            let Some(crate::AnalyticSurface::Plane { u_dir, v_dir, .. }) = surfaces[1-index].analytic() else { continue; };
            let Ok(normal) = u_dir.cross(*v_dir).normalized() else { continue; };
            if normal.dot(frame.axis).abs() > 1e-10 { continue; }
            let mut angles: Vec<f64> = Vec::with_capacity(stations.len());
            for station in stations {
                let point = if index == 0 { station.p1 } else { station.p2 };
                let delta = point.sub(frame.origin);
                let axial = delta.dot(frame.axis);
                let radial = delta.sub(frame.axis.scale(axial)).length();
                let mut angle = axial.atan2(radial-major_radius);
                if let Some(&previous) = angles.last() {
                    angle += ((previous-angle)/std::f64::consts::TAU).round()*std::f64::consts::TAU;
                }
                angles.push(angle);
            }
            if let (Some(&first),Some(&last)) = (angles.first(),angles.last()) {
                let span = last-first;
                if (span.abs()-std::f64::consts::TAU).abs() <= 1e-8
                    && angles.windows(2).all(|a| (a[1]-a[0])*span > 0.0) {
                    for value in &mut angles { *value = (*value-first)/span; }
                    crate::blend::record_count("count.closed.torus_angle_parameters", 1);
                    return angles;
                }
            }
        }
    }
    station_parameters(stations)
}

pub fn station_parameters(stations: &[Station]) -> Vec<f64> {
    let mut parameters = Vec::with_capacity(stations.len());
    let mut accumulated = 0.0;
    parameters.push(0.0);
    for pair in stations.windows(2) {
        let step1 = pair[1].p1.sub(pair[0].p1).length();
        let step2 = pair[1].p2.sub(pair[0].p2).length();
        accumulated += 0.5 * (step1 + step2);
        parameters.push(accumulated);
    }
    let total = accumulated.max(1e-12);
    for parameter in &mut parameters {
        *parameter /= total;
    }
    parameters
}

pub struct FittedRows {
    pub surface: NurbsSurface,
    pub cr: NurbsCurve,
    pub cs: NurbsCurve,
    /// Support pcurves in station order (forward traversal).
    pub cr_pcurve: NurbsCurve,
    pub cs_pcurve: NurbsCurve,
    pub u_domain: [f64; 2],
    /// The rolling ball's centre path, fitted over the SAME parameters as the
    /// rows, so `center(u)` is the centre of the section at `surface(u, ·)`.
    /// A constant-radius blend is the radius-r canal of this curve, which is
    /// what lets a sibling stripe's surface be tested as a DISTANCE to it (the
    /// two-edge miter seam, `miter.rs`).  Only the open march fits it.
    pub center: Option<NurbsCurve>,
    /// True when the surface is the EXACT extrusion of one section along a
    /// straight spine (a straight edge between two planes, or between a plane
    /// or cylinder and a cylinder whose axis runs along it: the blend is a
    /// cylinder patch), laid out with the section along v.  The surgery
    /// transposes such a face once it is built so the analytic recogniser —
    /// which wants the circle along u — sees the cylinder it is.
    pub(super) exact_extrusion: bool,
    /// Row parameters of the sections AT the edge's two vertices (the march
    /// snaps one station onto each), start then end.  A stripe that stops at
    /// its own vertex — a flush join with a tangent neighbour, or a capped
    /// end — stops here.  Only the open march sets them.
    pub vertex_stations: Option<[f64; 2]>,
    /// The exact revolution lane's rows (`support::exact_revolution_rows`):
    /// the axis (origin, unit direction) the one section revolves about,
    /// with `center` the exact centre circle, `cr` / `cs` exact circles and
    /// the pcurves exact (the carrier's uv line, the plane's affine image).
    /// `None` on every other row set. Appended last (2026-10-13).
    pub(super) revolution_axis: Option<(Vec3, Vec3)>,
}

/// The fold probe's margin a closed-form reading must clear to stand in for
/// it: the probe refuses at a factor of exactly 1 (and at a rail where the
/// ball's radius exceeds the mate's radius of curvature by `1e-11 (1 + ρ)`);
/// a reading within this fraction of either bar goes to the probe.
const CLOSED_FORM_FOLD_MARGIN: f64 = 1.0e-6;

/// Is every station of a coaxial-revolution march clear of a fold by the
/// closed form? True only when `first` and `second` are revolutions about one
/// axis (`closed_revolution_axis`), the radius is one constant over the
/// stations (the probe's own `1e-11 (1 + ρ)` bar), and at EVERY station the
/// centre's distance from the axis exceeds ρ·(1 + margin) and each mate's
/// normal curvature toward the centre along its parallel at the contact reads
/// ρ·κ_n ≤ 1 − margin (or turns away). Anything unreadable is `false`: the
/// probe decides, as before.
fn revolution_fold_clear(nodes: &[MarchNode], first: &BlendMate, second: &BlendMate, radius_at: &dyn Fn(f64) -> f64) -> bool {
    let Some((axis_origin, axis)) = closed_revolution_axis(first, second) else { return false };
    let Some(head) = nodes.first() else { return false };
    let radius = radius_at(head.t).abs();
    if !(radius > 0.0) || !radius.is_finite() {
        return false;
    }
    let radius_bar = 1.0e-11 * (1.0 + radius);
    let radial = |point: Vec3| {
        let offset = point.sub(axis_origin);
        offset.sub(axis.scale(offset.dot(axis)))
    };
    for node in nodes {
        if (radius_at(node.t).abs() - radius).abs() > radius_bar {
            return false;
        }
        // The centre curve is the parallel circle through the centre: its
        // curvature vector points at the axis with magnitude 1/ρ_c.
        let centre_radial = radial(node.station.center);
        let centre_radius_sq = centre_radial.length_squared();
        if !(centre_radius_sq > 0.0) {
            return false;
        }
        let curvature = centre_radial.scale(-1.0 / centre_radius_sq);
        let Some(factor) = revolution_fold_factor(radius, curvature, node.station.center, node.station.p1, node.station.p2) else {
            return false;
        };
        if !(factor <= 1.0 - CLOSED_FORM_FOLD_MARGIN) {
            return false;
        }
        for (mate, uv, contact) in [
            (first, node.station.uv1, node.station.p1),
            (second, node.station.uv2, node.station.p2),
        ] {
            let Ok(travel) = axis.cross(radial(contact)).normalized() else { return false };
            let Some(curvature) = parallel_normal_curvature(&mate.face.surface, uv, contact, node.station.center, travel) else {
                return false;
            };
            if !(curvature <= 0.0 || radius * curvature <= 1.0 - CLOSED_FORM_FOLD_MARGIN) {
                return false;
            }
        }
    }
    true
}

/// The fold factor `blend/fold.rs::factor_of` reads from a centre-curve
/// curvature vector and the two contacts, here with the EXACT curvature of
/// the parallel circle: ρ times the curvature's component toward the built
/// arc — its larger component along either contact direction, or its full
/// in-plane length when it points into the arc between them.
pub(in crate::blend) fn revolution_fold_factor(radius: f64, curvature: Vec3, centre: Vec3, p1: Vec3, p2: Vec3) -> Option<f64> {
    let first = p1.sub(centre).normalized().ok()?;
    let second = p2.sub(centre).normalized().ok()?;
    let endpoint = curvature.dot(first).max(curvature.dot(second)) * radius;
    let across = second.sub(first.scale(second.dot(first)));
    let Ok(across) = across.normalized() else {
        return Some(endpoint);
    };
    let total = second.dot(first).clamp(-1.0, 1.0).acos();
    let along_first = curvature.dot(first);
    let along_across = curvature.dot(across);
    let angle = along_across.atan2(along_first);
    if !(0.0..=total).contains(&angle) {
        return Some(endpoint);
    }
    let in_plane = along_first.hypot(along_across);
    Some(endpoint.max(radius * in_plane))
}

/// The normal curvature of `surface` at `uv` toward `centre` in the tangent
/// direction `travel` — the carrier's second fundamental form, read as
/// `blend/fold.rs::rail_curvature` reads it (parameter wrapped onto a closed
/// domain, clamped on an open one; `None` off the carrier or on a degenerate
/// first fundamental form).
fn parallel_normal_curvature(surface: &NurbsSurface, uv: [f64; 2], contact: Vec3, centre: Vec3, travel: Vec3) -> Option<f64> {
    let (closed_u, closed_v) = surface.closed_directions().ok()?;
    let onto = |value: f64, [low, high]: [f64; 2], closed: bool| {
        if closed { low + (value - low).rem_euclid(high - low) } else { value.clamp(low, high) }
    };
    let u = onto(uv[0], surface.domain_u().ok()?, closed_u);
    let v = onto(uv[1], surface.domain_v().ok()?, closed_v);
    let derivatives = surface.derivatives(u, v, 2).ok()?;
    if derivatives[0][0].sub(contact).length() > 1.0e-9 * (1.0 + contact.length()) {
        return None;
    }
    let (su, sv) = (derivatives[1][0], derivatives[0][1]);
    let inward = centre.sub(contact).normalized().ok()?;
    let (e, f, g) = (su.dot(su), su.dot(sv), sv.dot(sv));
    let determinant = e * g - f * f;
    if !(determinant > 0.0) {
        return None;
    }
    let (along_u, along_v) = (su.dot(travel), sv.dot(travel));
    let du = (g * along_u - f * along_v) / determinant;
    let dv = (e * along_v - f * along_u) / determinant;
    let first = e * du * du + 2.0 * f * du * dv + g * dv * dv;
    if !(first > 0.0) {
        return None;
    }
    let second = derivatives[2][0].dot(inward) * du * du
        + 2.0 * derivatives[1][1].dot(inward) * du * dv
        + derivatives[0][2].dot(inward) * dv * dv;
    Some(second / first)
}

/// Preserve the exact rotational geometry of a coaxial analytic blend. The
/// general closed-row interpolator is intentionally approximate in the marching
/// direction; when every station is a rigid rotation of one exact section,
/// rebuilding that section as a revolution preserves exact circular support
/// rims. Spheres are symmetric about every axis through their centre; other
/// revolution carriers must expose the same axis line. The axis (origin,
/// direction) a closed edge's blend revolves about when both mates are
/// rotationally symmetric about one line: two spheres, or a framed carrier and
/// a coaxial mate. Decided from the mates alone, before any station is solved.
/// `None` when the pair is not one. `BREP_BLEND_REVOLUTION_SPHERE_PLANE` (on by
/// default; `=0` reads a sphere with a plane by the plane's frame, as before):
/// see `closed_revolution_axis`.
pub(crate) fn revolution_sphere_plane_on() -> bool {
    switch!(live "BREP_BLEND_REVOLUTION_SPHERE_PLANE", true)
}

thread_local! {
    /// Whether the closed rim being built has one section all round (a
    /// constant radius, or a setback law): only then does a sphere with a
    /// plane read as a revolution, since the lanes that follow (the seed
    /// stations, the exact rows) turn ONE section. Set by
    /// [`admit_sphere_plane`] for the rim's build.
    static SPHERE_PLANE_ADMITTED: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// Set while a closed rim whose section varies round it is built (see
    /// [`admit_sphere_plane`]).
    static SECTION_VARIES: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// `BREP_BLEND_REVOLUTION_CONSTANT_SECTION` (on by default since 2026-11-19;
/// `=0` restores the first section turned): a closed rim
/// between two carriers revolved about one axis (a cylinder's or cone's cap,
/// two coaxial carriers, two spheres) is one section turned only when the
/// section does not vary round it. A varying fillet or chamfer there took the
/// exact revolution lane, which turned the FIRST station's section: the body
/// was the constant blend of the first radius (a cylinder's cap rim at 0.5 ->
/// 1 -> 0.5 built bit-identical to a constant 0.5, 2.7e-3 off its
/// sliced-section volume). With the switch the axis reader declines every pair
/// for such a rim, and the march fits it.
pub(crate) fn revolution_constant_section_on() -> bool {
    switch!(live "BREP_BLEND_REVOLUTION_CONSTANT_SECTION", true)
}

/// Admit (or not) the sphere-plane revolution for the closed rim built while
/// the returned guard lives; the previous setting comes back when it drops.
pub(in crate::blend) fn admit_sphere_plane(constant_section: bool) -> impl Drop {
    struct Restore(bool, bool);
    impl Drop for Restore {
        fn drop(&mut self) {
            SPHERE_PLANE_ADMITTED.with(|admitted| admitted.set(self.0));
            SECTION_VARIES.with(|varies| varies.set(self.1));
        }
    }
    let previous = SPHERE_PLANE_ADMITTED.with(|admitted| admitted.replace(constant_section));
    let varies = SECTION_VARIES.with(|varies| varies.replace(!constant_section));
    Restore(previous, varies)
}

pub(in crate::blend) fn closed_revolution_axis(first: &BlendMate, second: &BlendMate) -> Option<(Vec3, Vec3)> {
    if revolution_constant_section_on() && SECTION_VARIES.with(|varies| varies.get()) {
        return None;
    }
    let analytic1 = first.face.surface.analytic()?;
    let analytic2 = second.face.surface.analytic()?;
    let (axis_origin, base_axis) = match (analytic1, analytic2) {
        (
            crate::AnalyticSurface::Sphere { frame: frame1, .. },
            crate::AnalyticSurface::Sphere { frame: frame2, .. },
        ) => {
            // A sphere's stored frame is only its construction history.  Two
            // distinct sphere centres define the actual blend symmetry axis.
            let axis = frame2.origin.sub(frame1.origin).normalized().ok()?;
            (frame1.origin, axis)
        }
        // `BREP_BLEND_REVOLUTION_SPHERE_PLANE`: a sphere and a plane are both
        // symmetric about the plane's normal through the sphere's centre,
        // wherever the plane's frame sits (a box face's corner, after a
        // boolean), and the rim between them is a circle about it.
        (crate::AnalyticSurface::Sphere { frame, .. }, crate::AnalyticSurface::Plane { u_dir, v_dir, .. })
        | (crate::AnalyticSurface::Plane { u_dir, v_dir, .. }, crate::AnalyticSurface::Sphere { frame, .. })
            if revolution_sphere_plane_on() && SPHERE_PLANE_ADMITTED.with(|admitted| admitted.get()) =>
        {
            (frame.origin, u_dir.cross(*v_dir).normalized().ok()?)
        }
        _ => {
            let is_plane = |surface: &crate::AnalyticSurface| matches!(surface, crate::AnalyticSurface::Plane { .. });
            let carrier = if !matches!(analytic1, crate::AnalyticSurface::Sphere { .. })
                && !is_plane(analytic1)
            {
                analytic1.frame()?
            } else {
                analytic2.frame()?
            };
            let axis = carrier.axis.normalized().ok()?;
            let origin = carrier.origin;
            let scale = origin.length().max(1.0);
            let on_same_axis = |surface: &crate::AnalyticSurface| {
                if let crate::AnalyticSurface::Plane { u_dir, v_dir, .. } = surface {
                    return u_dir
                        .cross(*v_dir)
                        .normalized()
                        .is_ok_and(|normal| normal.cross(axis).length() <= 1e-7);
                }
                let (point, aligned) = match surface {
                    crate::AnalyticSurface::Sphere { frame, .. } => (frame.origin, true),
                    other => {
                        let Some(frame) = other.frame() else {
                            return false;
                        };
                        (frame.origin, frame.axis.cross(axis).length() <= 1e-7)
                    }
                };
                let offset = point.sub(origin);
                let distance = offset.sub(axis.scale(offset.dot(axis))).length();
                aligned && distance <= 1e-7 * scale.max(point.length())
            };
            if !on_same_axis(analytic1) || !on_same_axis(analytic2) {
                return None;
            }
            (origin, axis)
        }
    };
    Some((axis_origin, base_axis))
}

/// For a round on a planar cap a small inner parallel need not be a
/// noisy pole. Its signed radius is the cylinder radius less the ball
/// radius. Verify the signed displacement on every section
/// in the near-axis band of the revolution builder. The plane contact,
/// the ball centre and the two outer controls then all have strictly
/// positive radii on one ray, so convex combinations stay off the axis.
pub(in crate::blend) fn rim_clearance(
    stations: &[Station],
    first: &BlendMate,
    second: &BlendMate,
    origin: Vec3,
    axis: Vec3,
) -> Option<Vec3> {
    let is_plane = |m: &BlendMate| matches!(m.face.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. }));
    let plane_first = is_plane(first);
    if plane_first == is_plane(second) || [first, second].iter().any(|m| (m.rho > 0.0) == m.face.same_sense) {
        return None;
    }
    let radial = |p: Vec3| {
        let d = p.sub(origin);
        d.sub(axis.scale(axis.dot(d)))
    };
    let contacts = |s: &Station| if plane_first { (s.p1, s.p2) } else { (s.p2, s.p1) };
    let seat = stations.first()?;
    let (cap, wall) = contacts(seat);
    let outer = radial(wall).length();
    let r = first.rho.abs();
    let clearance = outer - r;
    let model = crate::KernelTolerances::default().model;
    if !(clearance > 10.0 * model && clearance <= 1e-4 * outer + model
        && (seat.weight - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-9) {
        return None;
    }
    let bar = model.min(1e-9 * (1.0 + outer));
    for s in stations {
        let (p, q) = contacts(s);
        let direction = radial(q).normalized().ok()?;
        let cap_offset = p.sub(s.center);
        let radial_step = direction.scale(r);
        if (s.weight - seat.weight).abs() > 1e-9
            || radial(p).sub(direction.scale(clearance)).length() > bar
            || axis.dot(p.sub(cap)).abs() > bar || axis.dot(q.sub(wall)).abs() > bar
            || (cap_offset.dot(axis).abs() - r).abs() > bar || cap_offset.cross(axis).length() > bar
            || q.sub(s.center).sub(radial_step).length() > bar
            || s.apex.sub(p).sub(radial_step).length() > bar {
            return None;
        }
    }
    if crate::debug_flag!("BREP_DEBUG_RIM_CLEARANCE") {
        eprintln!("rim clearance: outer {outer}, ball {r}, cap {clearance}");
    }
    radial(wall).normalized().ok()
}

/// Revolve each control of the certified section on its own circle
/// with common angular parameter. Keep the apex weight in the tensor.
fn rim_with_clearance(
    stations: &[Station],
    first: &BlendMate,
    second: &BlendMate,
    origin: Vec3,
    axis: Vec3,
) -> Option<crate::NurbsSurface> {
    let x = rim_clearance(stations, first, second, origin, axis)?;
    let seat = stations.first()?;
    let circle = |p: Vec3| {
        let d = p.sub(origin);
        let center = origin.add(axis.scale(axis.dot(d)));
        crate::make_arc(center, x, axis.cross(x), d.dot(x), 0.0, std::f64::consts::TAU).ok()
    };
    let mut apex = circle(seat.apex)?;
    for control in apex.control_points_mut() {
        *control = control.scale(seat.weight);
    }
    crate::blend::rows::surface_from_rows(2, &circle(seat.p1)?, &circle(seat.p2)?, Some(&apex), true).ok()
}

pub(super) fn exact_closed_revolution_rows(
    stations: &[Station],
    first: &BlendMate,
    second: &BlendMate,
    chamfer: bool,
) -> Option<Result<FittedRows, KernelRefusal>> {
    let (axis_origin, base_axis) = closed_revolution_axis(first, second)?;
    crate::blend::record_count("count.rows.exact_revolution_built", 1);
    Some((|| {
        let first_station = stations.first().ok_or(KernelRefusal::internal(KernelStage::Refine, "sphere_stations", "blend: no sphere stations"))?;
        let next_station = stations
            .get(1)
            .ok_or(KernelRefusal::internal(KernelStage::Refine, "revolution_stations", "blend: exact revolution needs two stations"))?;
        let radial = |point: Vec3| {
            let offset = point.sub(axis_origin);
            offset.sub(base_axis.scale(offset.dot(base_axis)))
        };
        let sweep_sign = radial(first_station.p1)
            .cross(radial(next_station.p1))
            .dot(base_axis)
            .signum();
        let axis = if sweep_sign < 0.0 {
            base_axis.scale(-1.0)
        } else {
            base_axis
        };
        let generatrix = if chamfer {
            crate::make_line(first_station.p1, first_station.p2).or_refuse(KernelStage::Refine, "make_line")?
        } else {
            NurbsCurve::new(
                2,
                vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                vec![
                    Vec4::from_point(first_station.p1, 1.0),
                    Vec4::from_point(first_station.apex, first_station.weight),
                    Vec4::from_point(first_station.p2, 1.0),
                ],
            ).or_refuse(KernelStage::Refine, "new")?
        };
        let surface = crate::make_revolution(axis_origin, axis, &generatrix, std::f64::consts::TAU)
            .or_else(|error| {
                if !chamfer && crate::switch!("BREP_BLEND_RIM_CLEARANCE", true) {
                    rim_with_clearance(stations, first, second, axis_origin, axis).ok_or(error)
                } else {
                    Err(error)
                }
            }).or_refuse(KernelStage::Refine, "make_revolution")?;
        let cr = surface.iso_curve_v(0.0).or_refuse(KernelStage::Refine, "iso_curve_v")?;
        let cs = surface.iso_curve_v(1.0).or_refuse(KernelStage::Refine, "iso_curve_v")?;
        // The exact 3D rims are circles about the centre line, but on a
        // sphere whose stored polar frame uses another axis their UV tracks
        // are curved.  Fit those marched tracks against the exact rational
        // revolution parameter (not the generic chord-length parameter), so
        // each pcurve parameter evaluates to the same point as the exact rim.
        let mut angle = 0.0;
        let mut revolution_parameters = Vec::with_capacity(stations.len());
        revolution_parameters.push(0.0);
        for pair in stations.windows(2) {
            let from = radial(pair[0].p1).normalized().or_refuse(KernelStage::Refine, "normalized")?;
            let to = radial(pair[1].p1).normalized().or_refuse(KernelStage::Refine, "normalized")?;
            let mut step = from.cross(to).dot(axis).atan2(from.dot(to));
            if step < 0.0 {
                step += std::f64::consts::TAU;
            }
            angle += step;
            revolution_parameters.push(crate::analytic_surface::circle_angle_to_parameter(
                4,
                std::f64::consts::TAU,
                angle.min(std::f64::consts::TAU),
            ));
        }
        *revolution_parameters.last_mut().unwrap() = 1.0;
        let fitted = fit_closed_rows(stations, &revolution_parameters, chamfer)?;
        let sphere_pcurve = |mate: &BlendMate, curve: &NurbsCurve, fallback: NurbsCurve,
                             start_uv: [f64; 2]| -> Result<NurbsCurve, KernelRefusal> {
            if !matches!(mate.face.surface.analytic(), Some(crate::AnalyticSurface::Sphere { .. })) {
                return Ok(fallback);
            }
            // Refining the march against 3D chords does not bound the error
            // of a sphere's curved UV track. Fit against the exact circle's
            // image, checking between interpolation stations on the carrier.
            let mut pcurve = crate::build_pcurve_on_surface_stations(
                &mate.face.surface, &|t| curve.evaluate(t), &curve.knots,
                crate::PCURVE_REFINEMENT_TOLERANCE, 64, 12, 4097,
            ).or_refuse(KernelStage::Refine, "sphere_contact_pcurve")?;
            let start = pcurve.evaluate(0.0).or_refuse(KernelStage::Refine, "sphere_contact_start")?;
            let closed = mate.face.surface.closed_directions().or_refuse(KernelStage::Refine, "closed_directions")?;
            for (axis, periodic, value, target) in [
                (0, closed.0, start.x, start_uv[0]),
                (1, closed.1, start.y, start_uv[1]),
            ] {
                if !periodic { continue; }
                let [low, high] = if axis == 0 { mate.face.surface.domain_u() } else { mate.face.surface.domain_v() }
                    .or_refuse(KernelStage::Refine, "sphere_contact_domain")?;
                let shift = (high - low) * ((target - value) / (high - low)).round();
                for control in pcurve.control_points_mut() {
                    if axis == 0 { control.x += shift * control.w; } else { control.y += shift * control.w; }
                }
            }
            Ok(pcurve)
        };
        let cr_pcurve = sphere_pcurve(first, &cr, fitted.cr_pcurve, first_station.uv1)?;
        let cs_pcurve = sphere_pcurve(second, &cs, fitted.cs_pcurve, first_station.uv2)?;
        // A PLANE mate's rail is a circle on an affine chart, so its pcurve
        // is the rail's own control points carried through the chart — an
        // exact rational circle in (u, v) — read back the same way. Whatever
        // does not read back takes the refined projector the sphere mate
        // takes.
        let plane_pcurve = |mate: &BlendMate, curve: &NurbsCurve, fallback: NurbsCurve| -> Result<NurbsCurve, KernelRefusal> {
            if matches!(mate.face.surface.analytic(), Some(crate::AnalyticSurface::Sphere { .. }))
            {
                return Ok(fallback);
            }
            let is_plane = matches!(mate.face.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. }));
            let surface = &mate.face.surface;
            let [u0, u1] = surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
            let [v0, v1] = surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
            let origin = surface.evaluate(u0, v0).or_refuse(KernelStage::Refine, "plane_origin")?;
            let du = surface.evaluate(u1, v0).or_refuse(KernelStage::Refine, "plane_u")?.sub(origin).scale(1.0 / (u1 - u0));
            let dv = surface.evaluate(u0, v1).or_refuse(KernelStage::Refine, "plane_v")?.sub(origin).scale(1.0 / (v1 - v0));
            let (a, b, c) = (du.dot(du), du.dot(dv), dv.dot(dv));
            let det = a * c - b * b;
            let chart_scale = origin.length().max(du.length()).max(dv.length()).max(1.0);
            let affine = |point: Vec3| -> Option<[f64; 2]> {
                if !(det > 1e-24 * chart_scale.powi(4)) {
                    return None;
                }
                let offset = point.sub(origin);
                let (r, s) = (offset.dot(du), offset.dot(dv));
                Some([u0 + (c * r - b * s) / det, v0 + (a * s - b * r) / det])
            };
            let mapped = (|| -> Option<NurbsCurve> {
                let mut pcurve = if is_plane { curve.clone() } else { fallback.clone() };
                if is_plane {
                    for control in pcurve.control_points_mut() {
                        let weight = control.w;
                        let [u, v] = affine(Vec3::new(control.x / weight, control.y / weight, control.z / weight))?;
                        control.x = u * weight;
                        control.y = v * weight;
                        control.z = 0.0;
                    }
                }
                // Read back: the pcurve must land on the rail, at the rail's
                // own parameter, between the stations it was fitted through.
                let [t0, t1] = curve.domain().ok()?;
                let floor = crate::KernelTolerances::for_scale(chart_scale, 1e-7).model;
                for step in 0..=64 {
                    let t = t0 + (t1 - t0) * step as f64 / 64.0;
                    let uv = pcurve.evaluate(t).ok()?;
                    let on_chart = surface.evaluate(uv.x, uv.y).ok()?;
                    if on_chart.sub(curve.evaluate(t).ok()?).length() > floor {
                        return None;
                    }
                }
                Some(pcurve)
            })();
            match mapped {
                Some(pcurve) => Ok(pcurve),
                None => crate::build_pcurve_on_surface_stations(
                    surface, &|t| curve.evaluate(t), &curve.knots,
                    crate::PCURVE_REFINEMENT_TOLERANCE, 64, 12, 4097,
                ).or_refuse(KernelStage::Refine, "plane_contact_pcurve"),
            }
        };
        let cr_pcurve = plane_pcurve(first, &cr, cr_pcurve)?;
        let cs_pcurve = plane_pcurve(second, &cs, cs_pcurve)?;
        Ok(FittedRows {
            surface,
            cr,
            cs,
            cr_pcurve,
            cs_pcurve,
            u_domain: [0.0, 1.0],
            center: None,
            exact_extrusion: false,
            vertex_stations: None,
            revolution_axis: None,
        })
    })())
}

/// Wrapped-overlap closed interpolation: extend the station list by
/// FIT_DEGREE wrapped stations on each side, interpolate every row with
/// the SAME parameters (shared knots), split out the middle span, then
/// snap the end control columns equal.  The seam endpoints are
/// interpolation points, so all rows close exactly; the wrap keeps the
/// seam tangent mismatch at interpolation-error scale.
pub(super) fn fit_closed_rows(
    stations: &[Station],
    parameters: &[f64],
    chamfer: bool,
) -> Result<FittedRows, KernelRefusal> {
    if switch!("BREP_COMPACT_CLOSED_ROWS", true) && stations.len() >= 65 {
        // Proposal only: preserve every solved section as a reference, and
        // insert the worst omitted sections until the existing track floor
        // is met. All original rail/wall/trim/soundness gates still run.
        let degree = 7;
        let stride = 4;
        let mut indices: Vec<usize> = (0..stations.len()-1).step_by(stride).collect();
        indices.push(stations.len()-1);
        // This stricter proposal screen leaves margin for the unchanged
        // serialized-body one-sided certificate. It does not replace or
        // relax any rail, wall, trim or soundness acceptance tolerance.
        let bar = 1e-9;
        for _ in 0..6 {
            let coarse: Vec<Station> = indices.iter().map(|&i| stations[i]).collect();
            let fractions: Vec<f64> = indices.iter().map(|&i| parameters[i]).collect();
            let Ok(rows) = fit_closed_rows_degree(&coarse, &fractions, chamfer, degree) else { break; };
            let middle = (!chamfer).then(|| NurbsCurve::new(rows.surface.degree_u, rows.surface.knots_u.clone(),
                rows.surface.control_points.iter().map(|row| row[1]).collect())).transpose();
            let Ok(middle) = middle else { break; };
            let mut misses = Vec::new();
            let mut readable = true;
            for (index, (station, &fraction)) in stations.iter().zip(parameters).enumerate() {
                let u = rows.u_domain[0]+(rows.u_domain[1]-rows.u_domain[0])*fraction;
                let (Ok(p1),Ok(p2)) = (rows.cr.evaluate(u),rows.cs.evaluate(u)) else { readable=false; break; };
                let errors=[p1.sub(station.p1).length(),p2.sub(station.p2).length()];
                if !errors.iter().all(|e| e.is_finite()) { readable=false; break; }
                let mut miss=errors[0].max(errors[1]);
                if let Some(middle) = &middle {
                    let Ok(h) = middle.evaluate_homogeneous(u) else { readable=false; break; };
                    let wanted = Vec4::from_point(station.apex,station.weight);
                    for delta in [h.x-wanted.x,h.y-wanted.y,h.z-wanted.z,h.w-wanted.w] {
                        if !delta.is_finite() { readable=false; break; }
                        miss=miss.max(delta.abs()/station.weight.min(1.0));
                    }
                }
                if !miss.is_finite() { readable=false; break; }
                if miss>bar { misses.push((miss,index)); }
            }
            if !readable { break; }
            if misses.is_empty() {
                crate::blend::record_count("count.closed.compact_rows",1);
                crate::blend::record_count("count.closed.compact_sections",indices.len() as u64);
                return Ok(rows);
            }
            misses.sort_by(|a,b| b.0.total_cmp(&a.0));
            let old=indices.len();
            let add: Vec<usize> = misses.iter().filter(|(_,i)| !indices.contains(i)).take(2).map(|(_,i)| *i).collect();
            indices.extend(add);
            indices.sort_unstable(); indices.dedup();
            if indices.len()==old || indices.len()>=stations.len()/2 { break; }
        }
    }
    fit_closed_rows_degree(stations,parameters,chamfer,FIT_DEGREE)
}

fn fit_closed_rows_degree(
    stations: &[Station],
    parameters: &[f64],
    chamfer: bool,
    degree: usize,
) -> Result<FittedRows, KernelRefusal> {
    let count = stations.len();
    // Unwrapped pcurve periods: how far each uv track travelled in one
    // loop (zero on open carriers, ±domain-span across a seam).
    let period1 = stations[count - 1].uv1[0] - stations[0].uv1[0];
    let period1_v = stations[count - 1].uv1[1] - stations[0].uv1[1];
    let period2 = stations[count - 1].uv2[0] - stations[0].uv2[0];
    let period2_v = stations[count - 1].uv2[1] - stations[0].uv2[1];
    let wrap = |index: isize| -> usize {
        let n = (count - 1) as isize;
        (((index % n) + n) % n) as usize
    };
    let mut extended_params = Vec::new();
    let mut samples_cr = Vec::new();
    let mut samples_mid = Vec::new();
    let mut samples_cs = Vec::new();
    let mut samples_uv1 = Vec::new();
    let mut samples_uv2 = Vec::new();
    let mut push = |station: &Station, parameter: f64, laps: f64| {
        extended_params.push(parameter);
        samples_cr.push(Vec4::from_point(station.p1, 1.0));
        samples_cs.push(Vec4::from_point(station.p2, 1.0));
        samples_mid.push(Vec4 {
            x: station.apex.x * station.weight,
            y: station.apex.y * station.weight,
            z: station.apex.z * station.weight,
            w: station.weight,
        });
        samples_uv1.push(Vec4::from_point(
            Vec3::new(
                station.uv1[0] + laps * period1,
                station.uv1[1] + laps * period1_v,
                0.0,
            ),
            1.0,
        ));
        samples_uv2.push(Vec4::from_point(
            Vec3::new(
                station.uv2[0] + laps * period2,
                station.uv2[1] + laps * period2_v,
                0.0,
            ),
            1.0,
        ));
    };
    for offset in (1..=degree).rev() {
        let index = wrap(-(offset as isize));
        push(&stations[index], parameters[index] - 1.0, -1.0);
    }
    for index in 0..count {
        // The final station already carries the +period uv from the march.
        push(&stations[index], parameters[index], 0.0);
    }
    for offset in 1..=degree {
        let index = wrap(offset as isize);
        push(&stations[index], parameters[index] + 1.0, 1.0);
    }
    let low = extended_params[0];
    let high = *extended_params.last().unwrap();
    let range = high - low;
    let normalized: Vec<f64> = extended_params
        .iter()
        .map(|parameter| (parameter - low) / range)
        .collect();
    let seam_low = (0.0 - low) / range;
    let seam_high = (1.0 - low) / range;
    let fit_row = |samples: &[Vec4]| -> Result<NurbsCurve, KernelRefusal> {
        let curve = fit::interpolate_homogeneous(samples, degree, &normalized).or_refuse(KernelStage::Refine, "interpolate_homogeneous")?;
        let (_, tail) = curve.split(seam_low).or_refuse(KernelStage::Refine, "split")?;
        let (middle, _) = tail.split(seam_high).or_refuse(KernelStage::Refine, "split")?;
        Ok(middle)
    };
    let cr = fit_row(&samples_cr)?;
    let cs = fit_row(&samples_cs)?;
    let cr_pcurve = fit_row(&samples_uv1)?;
    let cs_pcurve = fit_row(&samples_uv2)?;
    let mid = if chamfer {
        None
    } else {
        Some(fit_row(&samples_mid)?)
    };
    let u_domain = cr.domain().or_refuse(KernelStage::Refine, "domain")?;
    let surface = crate::blend::rows::surface_from_rows(degree, &cr, &cs, mid.as_ref(), true)?;
    Ok(FittedRows {
        surface,
        cr,
        cs,
        cr_pcurve,
        cs_pcurve,
        u_domain,
        center: None,
        exact_extrusion: false,
        vertex_stations: None,
        revolution_axis: None,
    })
}


/// How many stations a failing interval takes this round, from its MEASURED
/// miss against the target it must meet: an interpolant's error falls about
/// as the fourth power of its spacing, so an interval missing by `miss`
/// is split into ⌈(miss / target)^¼⌉ equal parts (one station — bisection —
/// for a miss within 16 × target, an unreadable or non-finite reading, or a
/// target that is not positive). A PRIORITISATION of the existing local
/// rounds, not an accuracy claim: every refined rung is measured again in
/// full before it is accepted.
fn stations_for_miss(miss: Option<f64>, target: f64) -> usize {
    match miss {
        Some(miss) if miss.is_finite() && target > 0.0 && miss > target => {
            let parts = (miss / target).powf(0.25).ceil();
            if parts.is_finite() && parts >= 2.0 && parts <= 1e6 { parts as usize - 1 } else { 1 }
        }
        Some(miss) if miss.is_finite() && miss <= target => 0,
        _ => 1,
    }
}

/// `refine_closed_node_intervals` with `counts[i]` stations in interval i,
/// at equal fractions of its edge parameter, each continued from the station
/// before it. An interval taking one station gets exactly the midpoint solve
/// from its left station that bisection gives. When the counts would pass
/// `ceiling` stations in all (summed with overflow checks), every refining
/// interval takes one station instead (the plain bisection the rounds always
/// made), and when even that would pass `ceiling` nothing is solved and the
/// call refuses. Only the stations actually inserted are reserved. `counts`
/// must hold one entry per interval, and an interval taking more than one
/// station must run over finite, strictly increasing parameters.
fn refine_closed_node_counts(
    nodes: &[MarchNode],
    counts: &[usize],
    ceiling: usize,
    solve: impl Fn(&MarchNode, f64) -> Result<MarchNode, KernelRefusal>,
) -> Result<Vec<MarchNode>, KernelRefusal> {
    if nodes.len() < 2 || counts.len() != nodes.len() - 1 {
        return Err(KernelRefusal::internal(KernelStage::Refine, "closed_refine_counts", format!(
            "blend: {} station counts for {} intervals", counts.len(), nodes.len().saturating_sub(1))));
    }
    let requested = counts.iter().try_fold(nodes.len(), |sum, &count| sum.checked_add(count));
    let counts: Vec<usize> = match requested {
        Some(total) if total <= ceiling => counts.to_vec(),
        _ => counts.iter().map(|&count| count.min(1)).collect(),
    };
    let total = nodes.len() + counts.iter().sum::<usize>();
    if total > ceiling {
        return Err(KernelRefusal::non_convergence(KernelStage::Refine, "closed_refine_ceiling", format!(
            "blend: refining {} interval(s) would pass the {ceiling}-station ceiling at {} stations",
            counts.iter().filter(|&&count| count > 0).count(), nodes.len())));
    }
    let mut refined = Vec::with_capacity(total);
    for (index, &count) in counts.iter().enumerate() {
        let left = &nodes[index];
        let right = &nodes[index + 1];
        refined.push(left.clone());
        if count > 1 && !(left.t.is_finite() && right.t.is_finite() && left.t < right.t) {
            return Err(KernelRefusal::internal(KernelStage::Refine, "closed_refine_interval", format!(
                "blend: interval {index} runs over [{}, {}], not a finite increasing span", left.t, right.t)));
        }
        let mut previous = left.clone();
        for step in 1..=count {
            // One station: bisection's own midpoint, to the bit.
            let t = if count == 1 { 0.5 * (left.t + right.t) } else { left.t + (right.t - left.t) * step as f64 / (count + 1) as f64 };
            if count > 1 && !(t > previous.t && t < right.t) {
                return Err(KernelRefusal::internal(KernelStage::Refine, "closed_refine_interval", format!(
                    "blend: station {step} of {count} in interval {index} at t {t} is not strictly inside ({}, {})", previous.t, right.t)));
            }
            let node = solve(&previous, t)?;
            refined.push(node.clone());
            previous = node;
        }
    }
    refined.push(nodes.last().expect("closed endpoint").clone());
    Ok(refined)
}

/// Read-only comparison of global, station-seeded and fitted-pcurve feet.
/// The acceptance reading and refinement decisions remain unchanged.
fn trace_closed_rail_feet(
    rows: &FittedRows,
    stations: &[Station],
    parameters: &[f64],
    carriers: [&NurbsSurface; 2],
) {
    let [low, high] = rows.u_domain;
    for (interval, pair) in parameters.windows(2).enumerate() {
        for fraction in [0.25, 0.5, 0.75] {
            let u = low + (high - low) * (pair[0] + (pair[1] - pair[0]) * fraction);
            for (side, rail, pcurve, carrier, left, right) in [
                (0, &rows.cr, &rows.cr_pcurve, carriers[0], stations[interval].uv1, stations[interval + 1].uv1),
                (1, &rows.cs, &rows.cs_pcurve, carriers[1], stations[interval].uv2, stations[interval + 1].uv2),
            ] {
                let read = (|| -> Result<serde_json::Value, String> {
                    let point = rail.evaluate(u)?;
                    let seed = [left[0] + fraction * (right[0] - left[0]), left[1] + fraction * (right[1] - left[1])];
                    let global = crate::project_point_to_surface(carrier, point);
                    let seeded = crate::project_point_to_surface_seeded(carrier, point, seed[0], seed[1]);
                    let uv = pcurve.evaluate(u)?;
                    let represented = carrier.evaluate_extended(uv.x, uv.y)?;
                    let foot = |value: &Result<crate::SurfaceProjection, String>| match value {
                        Ok(p) => serde_json::json!({"uv":[p.u,p.v],"distance":p.distance,
                            "extended_distance":carrier.evaluate_extended(p.u,p.v).ok().map(|q|q.sub(point).length())}),
                        Err(error) => serde_json::json!({"error":error}),
                    };
                    Ok(serde_json::json!({"interval":interval,"fraction":fraction,"side":side,"u":u,
                        "point":[point.x,point.y,point.z],"seed":seed,"left_uv":left,"right_uv":right,
                        "global":foot(&global),"seeded":foot(&seeded),"pcurve_uv":[uv.x,uv.y],
                        "pcurve_distance":represented.sub(point).length(),"closed":carrier.closed_directions()?}))
                })();
                match read {
                    Ok(row) => eprintln!("C3-RAIL-FOOT {row}"),
                    Err(error) => eprintln!("C3-RAIL-FOOT-ERROR interval={interval} side={side} {error}"),
                }
            }
        }
    }
}

/// How far each fitted rail stands off its carrier between stations: an
/// ACCURACY reading, so it is taken against the carrier's own extension
/// (`NurbsSurface::derivatives_extended`), the surface the stations were
/// solved on. A rail whose contact runs past the finite patch — the
/// edge-preserving wall whose ball rests on the bottom rim, 0.5 below a
/// washer's wall — is exactly on that extension, and the finite-patch
/// projector, which clamps its foot to the patch, would read the overshoot
/// as a miss no refinement can shrink. Whether such a contact is FEASIBLE is
/// the edge-preserving / support lane's question, unchanged here. Each foot is
/// seeded on the march's own branch: the interval's two station (u, v),
/// continued and so unwrapped, interpolated at the probe's fraction.
pub fn closed_rail_interval_misses(
    rows: &FittedRows,
    stations: &[Station],
    parameters: &[f64],
    carriers: [&NurbsSurface; 2],
) -> Result<Vec<f64>, KernelRefusal> {
    closed_rail_interval_misses_at(rows, stations, parameters, carriers, &[0.25, 0.5, 0.75])
}

/// The fractions of every interval the closed-edge construction REQUEST reads
/// the rails at, j/16: the shipped support curves are these rails, and a miss
/// between the acceptance read's quarter points ships too.
const CLOSED_REQUEST_RAIL_FRACTIONS: [f64; 15] = [
    1.0 / 16.0, 2.0 / 16.0, 3.0 / 16.0, 4.0 / 16.0, 5.0 / 16.0, 6.0 / 16.0, 7.0 / 16.0, 8.0 / 16.0,
    9.0 / 16.0, 10.0 / 16.0, 11.0 / 16.0, 12.0 / 16.0, 13.0 / 16.0, 14.0 / 16.0, 15.0 / 16.0,
];

/// [`closed_rail_interval_misses`] at the given fractions of every interval.
pub fn closed_rail_interval_misses_at(
    rows: &FittedRows,
    stations: &[Station],
    parameters: &[f64],
    carriers: [&NurbsSurface; 2],
    fractions: &[f64],
) -> Result<Vec<f64>, KernelRefusal> {
    let [low, high] = rows.u_domain;
    parameters.windows(2).enumerate().map(|(interval, pair)| {
        let mut worst = 0.0_f64;
        for &fraction in fractions {
            let normalized = pair[0] + (pair[1] - pair[0]) * fraction;
            let u = low + (high - low) * normalized;
            let (left, right) = (&stations[interval], &stations[interval + 1]);
            let lerp = |a: [f64; 2], b: [f64; 2]| [a[0] + fraction * (b[0] - a[0]), a[1] + fraction * (b[1] - a[1])];
            for (rail, seed, carrier) in [
                (&rows.cr, lerp(left.uv1, right.uv1), carriers[0]),
                (&rows.cs, lerp(left.uv2, right.uv2), carriers[1]),
            ] {
                let point = rail.evaluate(u).or_refuse(KernelStage::Refine, "evaluate")?;
                let gap = extended_foot_distance(carrier, point, seed)?;
                worst = worst.max(gap);
            }
        }
        Ok(worst)
    }).collect()
}

/// Distance from `point` to `carrier`'s extension near `seed`: damped
/// Gauss-Newton on the extended evaluation, taking only steps that bring the
/// carrier closer, so the reading never exceeds the seed's own distance and
/// is always the distance to an actual point of the extended carrier.
pub fn extended_foot_distance(carrier: &NurbsSurface, point: Vec3, seed: [f64; 2]) -> Result<f64, KernelRefusal> {
    if analytic_foot::enabled() {
        if let Some(reading) = analytic_foot::distance(carrier, point, seed) { return reading; }
    }
    let reading = extended_foot_distance_halving(carrier, point, seed, true);
    reading
}


/// [`extended_foot_distance`]'s loop. `shortcut` ends a halving whose trial
/// is the foot itself TO THE BIT: that trial reads `best` again (the
/// distance is a pure function of its inputs, and `best` is the distance at
/// `uv`), so it is not an improvement, and every halved step after it also
/// rounds `uv - step` to `uv` (a correctly rounded subtraction is monotone:
/// a shorter step lands no farther from `uv`), reading `best` again each
/// time; the spent loop then exits with `improved` false, which is where the
/// shortcut breaks. The reading, the exit and the error (an evaluation at
/// `uv` already succeeded) are the spent loop's. On an exact plane Newton's
/// first step lands on the foot and the second is below the uv's ulp, so the
/// spent loop evaluated the carrier thirty more times per foot there
/// (the box fillet's two rails reads: 7 296 feet between them).
fn extended_foot_distance_halving(carrier: &NurbsSurface, point: Vec3, seed: [f64; 2], shortcut: bool) -> Result<f64, KernelRefusal> {
    let distance_at = |uv: [f64; 2]| -> Result<f64, KernelRefusal> {
        Ok(carrier.evaluate_extended(uv[0], uv[1]).or_refuse(KernelStage::Refine, "evaluate_extended")?.sub(point).length())
    };
    if !(point.x.is_finite() && point.y.is_finite() && point.z.is_finite() && seed[0].is_finite() && seed[1].is_finite()) {
        return Ok(f64::INFINITY);
    }
    let mut uv = seed;
    let mut best = distance_at(uv)?;
    if !best.is_finite() {
        return Ok(f64::INFINITY);
    }
    for _ in 0..30 {
        // Only the point and first partials enter this Newton step. The
        // first-partial reader preserves their arithmetic and extension but
        // does not allocate the nested derivative grid at every iteration.
        // Keep the historical reader in the spent-halving comparison arm.
        let (position, su, sv) = if shortcut {
            carrier.deriv1_extended(uv[0], uv[1]).or_refuse(KernelStage::Refine, "derivatives_extended")?
        } else {
            let d = carrier.derivatives_extended(uv[0], uv[1], 1).or_refuse(KernelStage::Refine, "derivatives_extended")?;
            (d[0][0], d[1][0], d[0][1])
        };
        let offset = position.sub(point);
        let (a, b, c) = (su.dot(su), su.dot(sv), sv.dot(sv));
        let (gu, gv) = (su.dot(offset), sv.dot(offset));
        let det = a * c - b * b;
        // UNREADABLE (any non-finite derivative, normal matrix, gradient or
        // step) is never accurate: it reads infinitely far, deterministically.
        if ![a, b, c, gu, gv, det].iter().all(|value| value.is_finite()) {
            return Ok(f64::INFINITY);
        }
        // Finite but singular: no direction to improve in, so the foot stays
        // where it is and its finite distance is the reading.
        if !(det.abs() > 1e-300) {
            break;
        }
        let mut step = [(c * gu - b * gv) / det, (a * gv - b * gu) / det];
        if !(step[0].is_finite() && step[1].is_finite()) {
            return Ok(f64::INFINITY);
        }
        let mut improved = false;
        for _ in 0..30 {
            let trial = [uv[0] - step[0], uv[1] - step[1]];
            if shortcut && trial[0].to_bits() == uv[0].to_bits() && trial[1].to_bits() == uv[1].to_bits() {
                break;
            }
            let distance = distance_at(trial)?;
            if !distance.is_finite() {
                return Ok(f64::INFINITY);
            }
            if distance < best {
                uv = trial;
                best = distance;
                improved = true;
                break;
            }
            step = [0.5 * step[0], 0.5 * step[1]];
        }
        // Zero progress (no decreasing step, or a step below roundoff): the
        // finite distance reached is the reading.
        if !improved || step[0].abs().max(step[1].abs()) < 1e-15 {
            break;
        }
    }
    // `best` only ever takes finite values above; kept explicit because
    // `f64::max` would drop a NaN and read it as accurate.
    Ok(if best.is_finite() { best } else { f64::INFINITY })
}

pub fn locate_mate<'a>(
    solid: &'a BrepSolid,
    edge_id: u64,
    skip: Option<(u64, usize)>,
) -> Result<(&'a FaceRecord, usize, &'a CoedgeRecord), KernelRefusal> {
    for shell in &solid.shells {
        for face in &shell.faces {
            for (loop_index, loop_record) in face.loops.iter().enumerate() {
                if skip == Some((face.id, loop_index)) {
                    continue;
                }
                if let Some(coedge) = loop_record
                    .coedges
                    .iter()
                    .find(|coedge| coedge.edge_id == edge_id)
                {
                    return Ok((face, loop_index, coedge));
                }
            }
        }
    }
    Err(KernelRefusal::internal(KernelStage::Classify, "mating_face", format!("blend: edge {edge_id} has no (second) mating face")))
}

/// The shortest support-side probe [`signed_radii`] tries on a short edge,
/// and how many rungs (a quarter of the edge's chord, then quartered) it
/// tries after the usual quarter-radius step.
const SHORT_PROBE_FLOOR: f64 = 1e-6;
const SHORT_PROBE_RUNGS: usize = 4;

/// Signed radii ρ1/ρ2 (4.9.2): the ball center sits along the inward
/// bisector of the mid-edge cross-section; ρ is its projection sign onto
/// each face's RAW normal times the radius.
pub fn signed_radii(
    edge: &EdgeRecord,
    first_face: &FaceRecord,
    first_coedge: &CoedgeRecord,
    second_face: &FaceRecord,
    second_coedge: &CoedgeRecord,
    radius: f64,
) -> Result<(f64, f64), KernelRefusal> {
    // `BREP_FILLET_ROLLOVER_BUILD`: the consumed-ring lane supplies the radii
    // of the mates it rewired (`blend/consumed_ring.rs`); `None` otherwise.
    if let Some(radii) = crate::blend::consumed_ring::signed_radii_override(edge.id, first_face.id, second_face.id) {
        return Ok(radii);
    }
    let probe_step = (radius * 0.25).max(1e-4);
    // A closed circle's parameter midpoint can land exactly on a periodic
    // carrier seam even though it is far from the edge's topological seam.
    // UV classification calls that probe `Boundary`, so sample symmetric
    // interior fractions until both support-side signs are unambiguous.
    //
    // A SHORT edge beside a narrow face needs a shorter probe too (bug report
    // 2026-11-01; `sliver_edge_support_probe_tests`): a follow-tangent fillet
    // along a crease that runs onto a neighbour fillet's face leaves a
    // 0.005-long edge between the crease face and that fillet face, and a
    // probe a quarter radius (0.025) off it lands outside the crease face's
    // trim on BOTH sides at every station, so the whole chain refused as
    // "could not orient support directions". The material never swaps sides
    // along an edge, so a probe that lands inside the trim at a shorter step
    // reads the same side. The shorter steps are tried only on an edge
    // shorter than four usual steps, and only after the usual step failed at
    // every station: every edge that orients today is unchanged.
    let chord = edge
        .curve
        .evaluate(edge.t1)
        .or_refuse(KernelStage::Refine, "evaluate")?
        .sub(edge.curve.evaluate(edge.t0).or_refuse(KernelStage::Refine, "evaluate")?)
        .length();
    let mut steps = vec![probe_step];
    if chord < 4.0 * probe_step {
        let mut shorter = 0.25 * chord;
        while shorter >= SHORT_PROBE_FLOOR && steps.len() < 1 + SHORT_PROBE_RUNGS {
            steps.push(shorter);
            shorter *= 0.25;
        }
    }
    let mut seed = None;
    'steps: for step in steps {
        for fraction in [0.5, 0.375, 0.625, 0.25, 0.75] {
            let t = edge.t0 + (edge.t1 - edge.t0) * fraction;
            let point = edge.curve.evaluate(t).or_refuse(KernelStage::Refine, "evaluate")?;
            let tangent = edge
                .curve
                .unit_tangent(t, edge.t0, edge.t1)
                .map_err(|error| format!("blend: edge {}: {error}", edge.id)).or_refuse(KernelStage::Refine, "unit_tangent")?;
            let Ok(into1) = crate::fillet::into_face_direction(first_face, point, tangent, point, tangent, step) else {
                continue;
            };
            let Ok(into2) = crate::fillet::into_face_direction(second_face, point, tangent, point, tangent, step) else {
                continue;
            };
            let uv1 = edge_uv_on_face(first_coedge, edge, t)?;
            let uv2 = edge_uv_on_face(second_coedge, edge, t)?;
            seed = Some((point, into1, into2, uv1, uv2));
            break 'steps;
        }
    }
    let (mid_point, into1, into2, uv1_mid, uv2_mid) =
        seed.ok_or(KernelRefusal::internal(KernelStage::Classify, "support_orientation", "blend: could not orient support directions away from carrier seams"))?;
    let n1_mid = raw_normal(&first_face.surface, uv1_mid[0], uv1_mid[1])?;
    let n2_mid = raw_normal(&second_face.surface, uv2_mid[0], uv2_mid[1])?;
    let cos_theta = into1.dot(into2).clamp(-1.0, 1.0);
    let theta = cos_theta.acos();
    if theta <= 1e-6 || theta >= std::f64::consts::PI - 1e-6 {
        return Err(KernelRefusal::unsupported(KernelStage::Classify, "degenerate_dihedral", "blend: dihedral angle too degenerate"));
    }
    let bisector = into1.add(into2).normalized().or_refuse(KernelStage::Refine, "normalized")?;
    let center_seed = mid_point.add(bisector.scale(radius / (theta * 0.5).sin()));
    let tangent_offset = radius / (theta * 0.5).tan();
    let p1_seed = mid_point.add(into1.scale(tangent_offset));
    let p2_seed = mid_point.add(into2.scale(tangent_offset));
    let rho1 = if center_seed.sub(p1_seed).dot(n1_mid) >= 0.0 {
        radius
    } else {
        -radius
    };
    let rho2 = if center_seed.sub(p2_seed).dot(n2_mid) >= 0.0 {
        radius
    } else {
        -radius
    };
    Ok((rho1, rho2))
}





