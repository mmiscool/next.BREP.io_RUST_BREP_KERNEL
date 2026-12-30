//! `BREP_WELD_ENDS_ON_CURVES` (default on): an edge whose end a weld moved is cut on its own
//! curve, not bent.
//!
//! The welds of [`super::refusal_welds`] join two vertices and then move the end control of every
//! curve that ended on the one given up. A curve is bent by that along its whole length: two rounds
//! of radius 10.001 on opposite edges of a cube 20 wide overlap by 0.002, the rail vertices 0.002
//! apart are made one, and the arc that ended on the other stood 5e-4 off its cylinder, with the
//! trims on its two faces left where they were.
//!
//! Where the vertex kept lies within `r` of the curve as it was, with its foot inside the edge's
//! span, the curve is cut there instead and laid back on the edge's own interval, and the trim on
//! each face is cut at the same point. An edge and its trims are re-ended together or not at all:
//! where one of them cannot be, or the body would no longer validate, the weld's own result stands.
//! It stands too where another pass rebuilt the curve after the weld, and where the cut would take
//! off more of the curve than the end was moved: the foot is then on another part of the edge, or
//! a spike would go with it. How much it takes off is bounded, not read at points.
//! Nothing is refused here.
//!
//! `BREP_WELD_LEGAL_COUNT` prints, for every vertex a weld kept, how far the pair stood apart and
//! how far the vertex kept, and the one given up, stand off the worst of the faces it now bounds;
//! it changes nothing.
use super::nearest_corner::worst;
use super::off_carriers::faces_at;
use crate::topology::{EdgeRecord, FaceRecord};
use crate::{BrepSolid, NurbsCurve, NurbsSurface, Vec3, Vec4};
use std::cell::RefCell;

/// The trims are read against their edge at this many stations, and searched at this many.
const STATIONS: u32 = 8;
const SEARCH: u32 = 64;

/// An edge at a welded vertex.
struct Seen {
    /// As it was before the first weld touched it.
    before: EdgeRecord,
    /// Its curve as the last weld left it: `None` once another pass has rebuilt it.
    left: Option<NurbsCurve>,
}

struct Watch {
    r: f64,
    edges: Vec<Seen>,
    /// The vertex kept, and where the one given up stood.
    pairs: Vec<(u64, Vec3)>,
}

thread_local! {
    static WATCH: RefCell<Option<Watch>> = const { RefCell::new(None) };
}

/// One assembly's welds are watched while this lives.
pub(super) struct Scope(Option<Watch>);

impl Scope {
    pub(super) fn open<'a>(operands: impl Iterator<Item = &'a BrepSolid>) -> Self {
        let asked = crate::switch!("BREP_WELD_ENDS_ON_CURVES", true) || crate::debug_flag!("BREP_WELD_LEGAL_COUNT");
        let watch = asked
            .then(|| brep_topology::Resolution::of(&operands.collect::<Vec<_>>()))
            .flatten()
            .map(|resolution| Watch { r: resolution.r, edges: Vec::new(), pairs: Vec::new() });
        Self(WATCH.with(|slot| slot.replace(watch)))
    }
}

impl Drop for Scope {
    fn drop(&mut self) {
        WATCH.with(|slot| *slot.borrow_mut() = self.0.take());
    }
}

/// A weld is about to give the vertex at `given_up` up for `survivor`.
pub(super) fn pair(survivor: u64, given_up: Vec3) {
    WATCH.with(|slot| {
        if let Some(watch) = slot.borrow_mut().as_mut() {
            watch.pairs.push((survivor, given_up));
        }
    });
}

/// `edge` as it stands before that weld re-ends it.
pub(super) fn note(edge: &EdgeRecord, loser: u64, survivor: u64) {
    if edge.degenerate || ![loser, survivor].iter().any(|id| edge.start_vertex_id == *id || edge.end_vertex_id == *id) {
        return;
    }
    WATCH.with(|slot| {
        if let Some(watch) = slot.borrow_mut().as_mut() {
            match watch.edges.iter_mut().find(|seen| seen.before.id == edge.id) {
                Some(seen) => seen.left = seen.left.take().filter(|left| same_inside(left, &edge.curve)),
                None => watch.edges.push(Seen { before: edge.clone(), left: Some(edge.curve.clone()) }),
            }
        }
    });
}

/// The weld onto `survivor` is done: its edges' curves are as it left them.
pub(super) fn done(edges: &[EdgeRecord], survivor: u64) {
    WATCH.with(|slot| {
        let mut slot = slot.borrow_mut();
        let Some(watch) = slot.as_mut() else { return };
        for edge in edges.iter().filter(|edge| edge.start_vertex_id == survivor || edge.end_vertex_id == survivor) {
            if let Some(left) = watch.edges.iter_mut().find(|seen| seen.before.id == edge.id).and_then(|seen| seen.left.as_mut()) {
                left.clone_from(&edge.curve);
            }
        }
    });
}

/// The same curve but for its first and last controls, which are all a clamp onto a vertex moves.
fn same_inside(a: &NurbsCurve, b: &NurbsCurve) -> bool {
    let count = a.control_points.len();
    a.degree == b.degree
        && a.knots == b.knots
        && count == b.control_points.len()
        && (1..count.saturating_sub(1)).all(|k| {
            let (p, q) = (a.control_points[k], b.control_points[k]);
            [p.x, p.y, p.z, p.w] == [q.x, q.y, q.z, q.w]
        })
}

/// Re-ends on their own curves the edges the welds bent, with their trims, where `sound` still
/// holds of the body after it.
pub(super) fn finish(solid: &mut BrepSolid, sound: impl Fn(&BrepSolid) -> bool) {
    let Some((r, edges, pairs)) = WATCH.with(|slot| {
        slot.borrow_mut().as_mut().map(|watch| (watch.r, std::mem::take(&mut watch.edges), std::mem::take(&mut watch.pairs)))
    }) else {
        return;
    };
    if crate::debug_flag!("BREP_WELD_LEGAL_COUNT") {
        for (survivor, given_up) in pairs {
            let Some((at, surfaces)) = faces_at(solid, survivor) else { continue };
            let off = |at: Vec3| worst(&surfaces, at);
            let apart = given_up.sub(at).length();
            match (off(at), off(given_up)) {
                (Some(kept), Some(other)) => eprintln!(
                    "WELDLEGAL vertex {survivor} pair {apart:.3e} ({:.1} r) apart, worst face {kept:.3e} ({:.2} r) of {}, {other:.3e} ({:.2} r) at the one given up, r {r:.3e} {} {}",
                    apart / r,
                    kept / r,
                    surfaces.len(),
                    other / r,
                    if kept <= r { "passes" } else { "FAILS" },
                    if other <= r { "other-passes" } else { "other-FAILS" }
                ),
                _ => eprintln!("WELDLEGAL vertex {survivor} pair {apart:.3e} ({:.1} r) apart, faces unread", apart / r),
            }
        }
    }
    if !crate::switch!("BREP_WELD_ENDS_ON_CURVES", true) {
        return;
    }
    let fires = crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES");
    let mut trial = solid.clone();
    let mut cut = 0;
    for Seen { before, left } in &edges {
        match re_ended(&mut trial, before, left.as_ref(), r) {
            Ok(Some(bend)) => {
                cut += 1;
                if fires {
                    eprintln!("weld end: edge {} bent {bend:.3e} ({:.1} r) is cut on its curve", before.id, bend / r);
                }
            }
            Ok(None) => {}
            Err((bend, why)) => {
                if fires {
                    eprintln!("weld end: edge {} bent {bend:.3e} ({:.1} r) is left: {why}", before.id, bend / r);
                }
            }
        }
    }
    if cut == 0 {
        return;
    }
    if sound(&trial) {
        *solid = trial;
    } else if fires {
        eprintln!("weld end: {cut} cuts undone, the body no longer validates");
    }
}

/// Cuts the edge `before` was, and its trims, at the vertices it ends on now. `Ok(None)` where no
/// end was moved farther than `r`; otherwise how far the worst was moved, and why it is left.
/// `welded` is its curve as the last weld left it.
fn re_ended(solid: &mut BrepSolid, before: &EdgeRecord, welded: Option<&NurbsCurve>, r: f64) -> Result<Option<f64>, (f64, &'static str)> {
    let Some(index) = solid.edges.iter().position(|edge| edge.id == before.id) else { return Ok(None) };
    let now = &solid.edges[index];
    let at = |id: u64| solid.vertices.iter().find(|vertex| vertex.id == id).map(|vertex| vertex.point);
    let (Some(start), Some(end)) = (at(now.start_vertex_id), at(now.end_vertex_id)) else { return Ok(None) };
    let (Ok(was_start), Ok(was_end)) = (before.curve.evaluate(before.t0), before.curve.evaluate(before.t1)) else { return Ok(None) };
    let moved = [was_start.sub(start).length(), was_end.sub(end).length()];
    let bend = moved[0].max(moved[1]);
    if bend <= r {
        return Ok(None);
    }
    let left = |why| Err((bend, why));
    if now.degenerate || now.start_vertex_id == now.end_vertex_id || now.t0 != before.t0 || now.t1 != before.t1 {
        return left("its ends or interval changed");
    }
    if !welded.is_some_and(|welded| same_inside(welded, &now.curve)) {
        return left("its curve was rebuilt since the weld");
    }
    let mut span = [before.t0, before.t1];
    for (k, to) in [start, end].into_iter().enumerate() {
        if moved[k] <= r {
            continue;
        }
        let Ok(foot) = crate::project_point_to_curve(&before.curve, to) else { return left("its curve cannot be read") };
        if foot.distance > r {
            if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                let runs = before.curve.domain().unwrap_or([f64::NAN; 2]);
                eprintln!(
                    "weld end: edge {} end {k} foot {:.3e} ({:.1} r) away at {:.9} of span {:.9}..{:.9} domain {:.9}..{:.9} moved {:.3e}",
                    before.id, foot.distance, foot.distance / r, foot.u, before.t0, before.t1, runs[0], runs[1], moved[k]
                );
            }
            return left("the vertex is off its curve");
        }
        let u = cut_at(&before.curve, foot.u);
        if !(u > before.t0 && u < before.t1) {
            return left("the vertex is past its span");
        }
        if u != foot.u && !before.curve.evaluate(u).is_ok_and(|on| on.sub(to).length() <= r) {
            return left("the vertex is off the knot beside it");
        }
        let [a, b] = [[before.t0, u], [u, before.t1]][k];
        let gone = no_less_than(&before.curve, a, b).and_then(|part| no_longer_than(&part));
        if !gone.is_some_and(|gone| gone <= reach(moved[k], r)) {
            return left("the vertex is on another part of its curve");
        }
        span[k] = u;
    }
    let Some(mut curve) = laid(&before.curve, span, [before.t0, before.t1]) else { return left("its curve cannot be cut") };
    let last = curve.control_points.len() - 1;
    for (k, to) in [(0, start), (last, end)] {
        let weight = curve.control_points[k].w;
        curve.control_points_mut()[k] = Vec4::from_point(to, weight);
    }
    let mut trims = Vec::new();
    for (f, face) in solid.shells.iter().flat_map(|shell| &shell.faces).enumerate() {
        for (l, ring) in face.loops.iter().enumerate() {
            for (c, coedge) in ring.coedges.iter().enumerate().filter(|(_, coedge)| coedge.edge_id == before.id) {
                let Some(trim) = trim(face, &coedge.pcurve, before, &curve, [start, end], moved, r) else {
                    return left("a trim cannot be cut with it");
                };
                trims.push((f, l, c, trim));
            }
        }
    }
    solid.edges[index].curve = curve;
    for (f, face) in solid.shells.iter_mut().flat_map(|shell| &mut shell.faces).enumerate() {
        for (_, l, c, trim) in trims.iter().filter(|(of, ..)| *of == f) {
            face.loops[*l].coedges[*c].pcurve = trim.clone();
        }
    }
    Ok(Some(bend))
}

/// Where a cut of `curve` at `u` is made: at a knot nearer than two parameters are told apart, if there is one, as a split does. What
/// is read of the cut is read there, for on a steep stretch the knot may lie far from the point at `u`.
fn cut_at(curve: &NurbsCurve, u: f64) -> f64 {
    curve.knots.iter().copied().find(|knot| (knot - u).abs() <= brep_geometry::KNOT_IDENTITY_TOL).unwrap_or(u)
}

/// The most of a curve a cut may take off an end that was moved by `moved`. The foot of a vertex
/// that far away lies about that far along the curve, unless it is the foot on another part of it.
fn reach(moved: f64, r: f64) -> f64 {
    2.0 * moved + r
}

/// A part of `curve` that has all of `[a, b]` in it, and a hair more where it must: a split beside a knot is made at the knot,
/// and the part would begin after `a` or end before `b`.
fn no_less_than(curve: &NurbsCurve, a: f64, b: f64) -> Option<NurbsCurve> {
    [0.0, 3e-9, 1e-8, 1e-7].into_iter().find_map(|more| {
        let part = brep_geometry::trimmed_curve::trimmed_curve(curve, a - more, b + more).ok()?;
        let [from, to] = part.domain().ok()?;
        (from <= a && to >= b).then_some(part)
    })
}

/// A length `curve` does not pass: its control polygon's, for no plane meets a curve of positive weights more often than it
/// meets that. Points read along the curve would miss a spike between two of them.
fn no_longer_than(curve: &NurbsCurve) -> Option<f64> {
    let controls: Option<Vec<Vec3>> = curve.control_points.iter().map(|control| (control.w > 0.0).then(|| control.point().ok()).flatten()).collect();
    Some(controls?.windows(2).map(|leg| leg[1].sub(leg[0]).length()).sum())
}

/// A length the image of `trim` on `surface` does not pass: on a patch of one square, [`over_a_square`]. On any other, each
/// direction of the chart is walked no farther than the polygon walks it, at no more than the surface's speed that way about the
/// trim. `None` where the trim leaves the chart, for the speed is not read there, or a bound cannot be had.
fn image_no_longer_than(surface: &NurbsSurface, trim: &NurbsCurve) -> Option<f64> {
    let controls: Option<Vec<Vec3>> = trim.control_points.iter().map(|control| (control.w > 0.0).then(|| control.point().ok()).flatten()).collect();
    let controls = controls?;
    if let Some(length) = over_a_square(surface, &controls) {
        return Some(length);
    }
    let mut patch = surface.clone();
    let mut walked = [0.0f64; 2];
    for (k, domain) in [surface.domain_u().ok()?, surface.domain_v().ok()?].into_iter().enumerate() {
        let places: Vec<f64> = controls.iter().map(|uv| [uv.x, uv.y][k]).collect();
        let (low, high) = places.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), &at| (low.min(at), high.max(at)));
        let wide = domain[1] - domain[0];
        if !(low >= domain[0] && high <= domain[1]) {
            return None;
        }
        // A trim along the chart has no width across it: the patch is taken a little wider.
        let range = [(low - 1e-3 * wide).max(domain[0]), (high + 1e-3 * wide).min(domain[1])];
        // Beside a knot it is cut at the knot, and may lose what the trim runs up to there: then all of the patch is read.
        let narrow = crate::imprint::support::restrict_direction(&patch, range, k == 0).ok()?;
        let held = if k == 0 { narrow.domain_u() } else { narrow.domain_v() }.ok()?;
        if held[0] <= low && held[1] >= high {
            patch = narrow;
        }
        walked[k] = places.windows(2).map(|leg| (leg[1] - leg[0]).abs()).sum();
    }
    Some(walked[0] * no_faster_than(&patch, true)? + walked[1] * no_faster_than(&patch, false)?)
}

/// A length the image of a trim of these `controls` does not pass on a patch of one square with equal weights, as flat faces are.
/// About the first control, `p` and `q` away from it, the surface is `S + a p + b q + m p q`, beyond the chart too. The first part
/// carries the polygon over; the twist `m`, rounding alone on a flat face, adds no more than the two walks times how far the other
/// one gets. Whether the face passes for flat is not asked: that is told within a tolerance. `None` for any other patch.
fn over_a_square(surface: &NurbsSurface, controls: &[Vec3]) -> Option<f64> {
    let net = &surface.control_points;
    if surface.degree_u != 1 || surface.degree_v != 1 || net.len() != 2 || net.iter().any(|row| row.len() != 2) || surface.closed_directions().ok()? != (false, false) {
        return None;
    }
    if net.iter().flatten().any(|control| control.w != net[0][0].w) {
        return None;
    }
    let ([u0, u1], [v0, v1]) = (surface.domain_u().ok()?, surface.domain_v().ok()?);
    let corner = |i: usize, j: usize| net[i][j].point().ok();
    let (start, along_u, along_v) = (corner(0, 0)?, corner(1, 0)?, corner(0, 1)?);
    let (along_u, along_v, across) = (along_u.sub(start), along_v.sub(start), corner(1, 1)?.sub(along_v));
    let twist = across.sub(along_u).scale(1.0 / ((u1 - u0) * (v1 - v0)));
    let first = *controls.first()?;
    let a = along_u.scale(1.0 / (u1 - u0)).add(twist.scale(first.y - v0));
    let b = along_v.scale(1.0 / (v1 - v0)).add(twist.scale(first.x - u0));
    let (mut length, mut walked, mut away) = (0.0f64, [0.0f64; 2], [0.0f64; 2]);
    for leg in controls.windows(2) {
        let (p, q) = (leg[1].x - leg[0].x, leg[1].y - leg[0].y);
        length += a.scale(p).add(b.scale(q)).length();
        walked = [walked[0] + p.abs(), walked[1] + q.abs()];
        away = [away[0].max((leg[1].x - first.x).abs()), away[1].max((leg[1].y - first.y).abs())];
    }
    Some(length + twist.length() * (away[0] * walked[1] + away[1] * walked[0]))
}

/// A speed the points of `patch` do not pass along u, or along v: from its control points, for with `c` one of its points,
/// `S - c = A / w` and `S' = (A' - (S - c) w') / w`, where each of `A'`, `S - c`, `w'` and `w` stays in the hull of its controls.
fn no_faster_than(patch: &NurbsSurface, along_u: bool) -> Option<f64> {
    let net = &patch.control_points;
    let middle = net.first()?.first()?.point().ok()?;
    let (mut thin, mut far) = (f64::INFINITY, 0.0f64);
    for control in net.iter().flatten() {
        if !(control.w > 0.0) {
            return None;
        }
        (thin, far) = (thin.min(control.w), far.max(control.point().ok()?.sub(middle).length()));
    }
    let (degree, knots) = if along_u { (patch.degree_u, &patch.knots_u) } else { (patch.degree_v, &patch.knots_v) };
    let (rows, columns) = (net.len(), net[0].len());
    let (steps, lines) = if along_u { (rows, columns) } else { (columns, rows) };
    let at = |step: usize, line: usize| if along_u { net[step][line] } else { net[line][step] };
    let (mut points, mut weights) = (0.0f64, 0.0f64);
    for step in 0..steps.checked_sub(1)? {
        let span = knots[step + degree + 1] - knots[step + 1];
        if !(span > 0.0) {
            return None;
        }
        let rate = degree as f64 / span;
        for line in 0..lines {
            let (one, next) = (at(step, line), at(step + 1, line));
            let moved = next.point().ok()?.sub(middle).scale(next.w).sub(one.point().ok()?.sub(middle).scale(one.w));
            (points, weights) = (points.max(rate * moved.length()), weights.max(rate * (next.w - one.w).abs()));
        }
    }
    Some((points + far * weights) / thin)
}

/// The part of `curve` over `span`, on the interval `onto`: the same points, no control moved. `None` where the curve is not cut
/// at the very places asked for: beside a knot it is cut at the knot, and on a steep stretch that takes off, or leaves on, more than
/// was asked and bounded. To the bit: a split that finds no knot ends where it was asked to, and far out on the parameter the last
/// bits are as wide as that snap.
fn laid(curve: &NurbsCurve, [a, b]: [f64; 2], [t0, t1]: [f64; 2]) -> Option<NurbsCurve> {
    (a < b).then_some(())?;
    let part = brep_geometry::trimmed_curve::trimmed_curve(curve, a, b).ok()?;
    let [from, to] = part.domain().ok()?;
    (from == a && to == b).then_some(())?;
    let knots = part
        .knots
        .iter()
        .map(|&knot| if knot <= from { t0 } else if knot >= to { t1 } else { t0 + (knot - from) * (t1 - t0) / (to - from) })
        .collect();
    NurbsCurve::new(part.degree, knots, part.control_points.clone()).ok()
}

/// The trim `pcurve` of the edge on `face`, cut where the edge was: at the points of the trim
/// nearest the vertices the edge ends on now. `None` where a cut is not inside the trim or takes off
/// more of it than [`reach`], or the trim would stand farther from the edge than it did, by more
/// than `r`.
fn trim(face: &FaceRecord, pcurve: &NurbsCurve, before: &EdgeRecord, curve: &NurbsCurve, ends: [Vec3; 2], moved: [f64; 2], r: f64) -> Option<NurbsCurve> {
    let [s0, s1] = pcurve.domain().ok()?;
    let image = |trim: &NurbsCurve, s: f64| {
        let uv = trim.evaluate(s).ok()?;
        face.surface.evaluate_extended(uv.x, uv.y).ok()
    };
    let stands = |trim: &NurbsCurve, edge: &NurbsCurve| {
        (0..=STATIONS).try_fold(0.0f64, |worst, k| {
            let on = image(trim, s0 + (s1 - s0) * f64::from(k) / f64::from(STATIONS))?;
            Some(worst.max(crate::project_point_to_curve(edge, on).ok()?.distance))
        })
    };
    let stood = stands(pcurve, &before.curve)?;
    // A trim runs with its edge or against it: its ends are told by where they lie.
    let (first, second) = (image(pcurve, s0)?, image(pcurve, s1)?);
    let (was_start, was_end) = (before.curve.evaluate(before.t0).ok()?, before.curve.evaluate(before.t1).ok()?);
    let with = first.sub(was_start).length() + second.sub(was_end).length() <= first.sub(was_end).length() + second.sub(was_start).length();
    let mut span = [s0, s1];
    for k in 0..2 {
        if moved[k] <= r {
            continue;
        }
        let away = |s: f64| image(pcurve, s).map(|on| on.sub(ends[k]).length());
        let step = (s1 - s0) / f64::from(SEARCH);
        let mut best = (f64::INFINITY, s0);
        for j in 0..=SEARCH {
            let s = s0 + step * f64::from(j);
            let far = away(s)?;
            if far < best.0 {
                best = (far, s);
            }
        }
        // The nearest point lies between the stations beside the best: a section search there.
        let (mut low, mut high) = ((best.1 - step).max(s0), (best.1 + step).min(s1));
        for _ in 0..60 {
            let (one, two) = (low + (high - low) * 0.381_966_011_250_105, low + (high - low) * 0.618_033_988_749_895);
            if away(one)? <= away(two)? {
                high = two;
            } else {
                low = one;
            }
        }
        let s = cut_at(pcurve, 0.5 * (low + high));
        (away(s)? <= stood + r && s > s0 && s < s1).then_some(())?;
        let side = usize::from(with != (k == 0));
        let [a, b] = [[s0, s], [s, s1]][side];
        let gone = no_less_than(pcurve, a, b)?;
        (image_no_longer_than(&face.surface, &gone)? <= reach(moved[k], r)).then_some(())?;
        span[side] = s;
    }
    let cut = laid(pcurve, span, [s0, s1])?;
    (stands(&cut, curve)? <= stood + r).then_some(cut)
}

