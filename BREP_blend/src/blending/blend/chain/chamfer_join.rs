//! Chord contacts on either side of a tangent join can have different
//! speeds when one wall's curvature changes. Keep the common contact
//! but allow independent one-sided derivatives at each segment boundary.
use super::*;
use std::cell::Cell;

thread_local! {
    static PIECES: Cell<bool> = const { Cell::new(false) };
}

pub(super) fn retry(
    solid: &BrepSolid,
    segments: &[ChainSegment<'_>],
    radius: f64,
    name: Option<&str>,
    bar: f64,
) -> Option<BrepSolid> {
    if segments.len() < 2 || crate::blend::setback::sides().is_none() || PIECES.with(|slot| slot.replace(true)) {
        return None;
    }
    struct Reset;
    impl Drop for Reset {
        fn drop(&mut self) {
            PIECES.with(|slot| slot.set(false));
        }
    }
    let _guard = Reset;
    let n = segments.len();
    let common = (0..2).find(|&side| segments.iter().all(|s| s.mate(side).face.id == segments[0].mate(side).face.id))?;
    let walls: Vec<_> = segments.iter().map(|s| s.mate(1 - common).face).collect();
    let bounds: Vec<_> = walls.iter().map(|w| w.surface.domain_u().ok()).collect::<Option<_>>()?;
    let mut charts = Vec::new();
    for i in 0..n {
        let next = |step: usize| (1..n).map(|j| walls[(i + step * j) % n]).find(|f| f.id != walls[i].id);
        let (a, b) = (next(n - 1)?, next(1)?);
        charts.push(pad(walls[i], a, b).or_else(|| pad(walls[i], b, a))?);
    }
    let padded: Vec<_> = segments.iter().zip(&charts).map(|(s, wall)| {
        let mate = |i| {
            let m = s.mate(i);
            BlendMate { face: if i == common { m.face } else { wall }, coedge: m.coedge, loop_index: m.loop_index, rho: m.rho }
        };
        ChainSegment { edge: s.edge, forward: s.forward, first: mate(0), second: mate(1) }
    }).collect();
    let segments = &padded;
    let _scope = dense_contact_scope();
    let mut budget = ChainBudget::uniform(CHAIN_PER_SEGMENT, segments.len());
    if crate::debug_flag!("BREP_DEBUG_CHAMFER_JOIN") {
        eprintln!("chamfer joins: split chord rail fit");
    }
    loop {
        let result = match march_joins(segments, radius, &budget, common, &bounds) {
            Ok(mut samples) => {
                assign_chain_parameters(&mut samples, segments.len(), &budget, false);
                CHAIN_DEEPEST_ROUND.with(|deepest| deepest.set(0));
                build_closed_chain_from_samples(
                    solid, segments, radius, true, name, &budget, FoldPolicy::Refuse, bar, samples, 0,
                )
            }
            Err(ChainMarchError::Station(failure)) => Ok(Rung::StationFailed(failure)),
            Err(ChainMarchError::Incoherent(_)) => return None,
            Err(ChainMarchError::Other(e)) => Err(e),
        };
        match result {
            Ok(Rung::Built(mut body)) => {
                wall_trims(solid, &mut body, &walls, bar)?;
                return body.validate().is_empty().then_some(body);
            }
            Err(e) if !matches!(&e.class, crate::RefusalClass::NonConvergence { what } if what == "setback_station") => return None,
            _ if budget.largest() * 2 >= CHAIN_CARVE_MAX_PER_SEGMENT => return None,
            _ => budget = budget.doubled(),
        }
    }
}

fn march_joins(
    segments: &[ChainSegment<'_>],
    radius: f64,
    budget: &ChainBudget,
    common: usize,
    bounds: &[[f64; 2]],
) -> Result<Vec<ChainSample>, ChainMarchError> {
    let mut samples = march_chain_typed(segments, radius, false, budget, FoldPolicy::Refuse)?;
    let mut counts = budget.counts.clone();
    // The contact changes curvature where it crosses a generator
    // of the join, in general away from the spine's own join.
    let u = |s: &ChainSample| if common == 0 { s.station.uv2[0] } else { s.station.uv1[0] };
    for _ in 0..5 {
        samples.sort_by(|a, b| (a.segment, a.position).cmp(&(b.segment, b.position))
            .then_with(|| a.offset.total_cmp(&b.offset)));
        let mut refine = Vec::new();
        for (i, pair) in samples.windows(2).enumerate() {
            let (a, b) = (&pair[0], &pair[1]);
            if a.segment != b.segment || a.position < 0 || a.position >= budget.counts[a.segment] as isize {
                continue;
            }
            if bounds[a.segment].iter().any(|v| (u(a) - v) * (u(b) - v) <= 0.0) {
                for j in i.saturating_sub(1)..=(i + 1).min(samples.len() - 2) {
                    let left = &samples[j];
                    if left.segment == a.segment && left.position >= 0 && left.position < budget.counts[a.segment] as isize {
                        refine.push(j);
                    }
                }
            }
        }
        refine.sort_unstable();
        refine.dedup();
        if refine.is_empty() { break; }
        for &index in &refine {
            let n = &mut counts[samples[index].segment];
            *n += 1;
            if *n > CHAIN_CARVE_MAX_PER_SEGMENT {
                return Ok(samples);
            }
        }
        insert_chain_stations(segments, radius, budget, &mut samples, &refine)?;
    }
    Ok(samples)
}

pub(super) fn fit(
    global: &[(f64, &ChainSample)],
    normalized: &[f64],
    row: &[Vec4],
    degree: usize,
) -> Option<NurbsCurve> {
    if !PIECES.with(Cell::get) || global.first()?.0 != 0.0 {
        return None;
    }
    let mut ends: Vec<_> = global.iter().enumerate().filter_map(|(i, (_, sample))| {
        (sample.position == 0 && sample.offset == 0.0).then_some(i + degree)
    }).collect();
    if ends.len() < 2 || ends[0] <= degree {
        return None;
    }
    // The chain seam runs through the middle of the first span. Fit
    // the wrapped stations across it just as the unsplit row does.
    ends.insert(0, 0);
    ends.push(normalized.len() - 1);
    let mut poles = Vec::new();
    let mut knots = vec![normalized[0]; degree + 1];
    for span in ends.windows(2) {
        let (a, b) = (span[0], span[1]);
        let (lo, hi) = (normalized[a], normalized[b]);
        if b - a < degree || !(hi > lo) {
            return None;
        }
        let local: Vec<f64> = normalized[a..=b].iter().map(|u| (u - lo) / (hi - lo)).collect();
        let piece = fit::interpolate_homogeneous(&row[a..=b], degree, &local).ok()?;
        poles.extend_from_slice(&piece.control_points[..b - a]);
        for &u in &piece.knots[degree + 1..piece.control_points.len()] {
            knots.push(lo + u * (hi - lo));
        }
        knots.extend(std::iter::repeat_n(hi, degree));
    }
    poles.push(row[*ends.last()?]);
    knots.push(normalized[*ends.last()?]);
    let curve = NurbsCurve::new(degree, knots, poles).ok()?;
    let (_, tail) = curve.split(normalized[degree]).ok()?;
    let (middle, _) = tail.split(normalized[degree + global.len()]).ok()?;
    Some(middle)
}

// A wall chord can cross the join before its spine does. Cover the
// neighbouring generators as well, preserving this wall's UV map.
// Match parameter speed at both ends before joining the quadratic nets.
fn pad(face: &FaceRecord, prev: &FaceRecord, next: &FaceRecord) -> Option<FaceRecord> {
    let net = |s: &NurbsSurface| {
        if s.degree_v != 1 || s.knots_v != face.surface.knots_v || s.knots_v.len() != 4 {
            return None;
        }
        let [a, b] = s.domain_u().ok()?;
        let [v, _] = s.domain_v().ok()?;
        let speed = |u| {
            let du = s.deriv1_extended(u, v).ok()?.1.length();
            (du.is_finite() && du > 0.).then_some(du)
        };
        let mut rows = s.control_points.clone();
        let knots = if s.degree_u == 1 && rows.len() == 2 {
            let middle = rows[0].iter().zip(&rows[1]).map(|(x, y)| x.add(*y).scale(0.5)).collect();
            rows.insert(1, middle);
            vec![a, a, a, b, b, b]
        } else if s.degree_u == 2 {
            s.knots_u.clone()
        } else {
            return None;
        };
        Some((knots, rows, speed(a)?, speed(b)?))
    };
    let (lk, mut rows, _, left) = net(&prev.surface)?;
    let (mk, body, start, finish) = net(&face.surface)?;
    let (rk, tail, right, _) = net(&next.surface)?;
    let same = |a: &[Vec4], b: &[Vec4]| a.len() == b.len() && a.iter().zip(b).all(|(p, q)| {
        (p.w - q.w).abs() + (p.x - q.x).abs() + (p.y - q.y).abs() + (p.z - q.z).abs() < 1e-10
    });
    if !same(rows.last()?, body.first()?) || !same(body.last()?, tail.first()?) {
        return None;
    }
    let mut knots: Vec<_> = lk[..lk.len() - 3].iter()
        .map(|t| mk[0] + (t - lk[lk.len() - 1]) * left / start).collect();
    knots.extend_from_slice(&mk[1..mk.len() - 1]);
    knots.extend(rk[3..].iter().map(|t| mk[mk.len() - 1] + (t - rk[0]) * right / finish));
    rows.extend_from_slice(&body[1..]);
    rows.extend_from_slice(&tail[1..]);
    let mut chart = face.clone();
    chart.surface = NurbsSurface::new(2, 1, knots, face.surface.knots_v.clone(), rows).ok()?;
    Some(chart)
}

// Several consecutive spine segments can occupy the same wall. The
// support edge then spans their union, whereas a station pcurve may
// cover just one segment. Project the finished edge between the actual
// spokes onto the original, unpadded carrier.
fn wall_trims(
    original: &BrepSolid,
    body: &mut BrepSolid,
    walls: &[&FaceRecord],
    bar: f64,
) -> Option<()> {
    for face in body.shells.iter_mut().flat_map(|shell| &mut shell.faces) {
        if !walls.iter().any(|wall| wall.id == face.id) {
            continue;
        }
        for coedge in face.loops.iter_mut().flat_map(|rim| &mut rim.coedges) {
            if original.edges.iter().any(|edge| edge.id == coedge.edge_id) {
                continue;
            }
            let edge = body.edges.iter().find(|edge| edge.id == coedge.edge_id)?;
            refit_wall_trim(edge, &face.surface, coedge, bar)?;
        }
    }
    Some(())
}

/// Fit a finished rail to the original wall and check its lift on every rail span.
pub(super) fn refit_wall_trim(
    edge: &EdgeRecord,
    surface: &NurbsSurface,
    coedge: &mut CoedgeRecord,
    bar: f64,
) -> Option<()> {
    let piece = &edge.curve;
    let uv = project_piece_pcurve_within_knot_retry(piece, surface, false, false, None, &[]).ok()?;
    coedge.pcurve = if coedge.forward { uv } else { uv.reversed().ok()? };
    for window in piece.knots.windows(2).filter(|w| w[0] < w[1]) {
        for i in 0..=8 {
            let t = window[0] + (window[1] - window[0]) * (i as f64 / 8.);
            let [u, v] = crate::blend::stations::edge_uv_on_face(coedge, edge, t).ok()?;
            let miss = piece.evaluate(t).ok()?.sub(surface.evaluate(u, v).ok()?).length();
            if !(miss <= bar) {
                return None;
            }
        }
    }
    Some(())
}
