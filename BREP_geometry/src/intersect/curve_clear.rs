//! A curve proved clear of a surface: no point of the curve within a tolerance of any point of the
//! surface, shown by Bézier hull boxes.
//!
//! A general curve-surface search (`intersect_curve_surface`) only ever returns a hit whose gap is
//! within its tolerance. Each Bézier piece of the curve lies in the hull of its control points, and
//! each Bézier patch of the surface in the hull of its own (weights positive); a piece and a patch
//! whose hull boxes stand apart by more than the tolerance (and a roundoff cushion) on some axis hold
//! no such pair, and a pair that does not stand apart is halved (the larger one, by de Casteljau)
//! until it does. Where every pair is cleared, the search's answer is known to be empty; where any
//! pair will not clear within the budget, the proof says nothing. Callers (the imprint's pierce
//! search, the point classifier's rays) each put it behind their own switch.
use crate::{NurbsCurve, NurbsSurface, Vec3, Vec4};

/// Close pairs met plus pairs halved before the proof gives up (each halving costs two hull boxes).
const SPLIT_BUDGET: usize = 4096;
/// Halvings along one branch before the proof gives up (a pair this deep is near or touching).
const DEPTH_LIMIT: usize = 18;

/// The same for two curves, both of them halved: beside a corner each may need some twenty
/// halvings to come from a part's size down to the gap.
const CURVE_DEPTH_LIMIT: usize = 56;

type Box3 = ([f64; 3], [f64; 3]);

fn hull_box<'a>(points: impl IntoIterator<Item = &'a Vec4>) -> Option<Box3> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in points {
        if !(p.w > 0.0) || !p.w.is_finite() {
            return None; // the hull holds the curve only for positive weights
        }
        let q = [p.x / p.w, p.y / p.w, p.z / p.w];
        for k in 0..3 {
            if !q[k].is_finite() {
                return None;
            }
            lo[k] = lo[k].min(q[k]);
            hi[k] = hi[k].max(q[k]);
        }
    }
    Some((lo, hi))
}

fn apart(a: &Box3, b: &Box3, margin: f64) -> bool {
    (0..3).any(|k| a.0[k] > b.1[k] + margin || b.0[k] > a.1[k] + margin)
}

fn extent(b: &Box3) -> f64 {
    (0..3).map(|k| b.1[k] - b.0[k]).fold(0.0, f64::max)
}

fn half(a: Vec4, b: Vec4) -> Vec4 {
    a.add(b).scale(0.5)
}

/// De Casteljau at the middle, in homogeneous coordinates: the two halves' control points.
fn halve(points: &[Vec4]) -> (Vec<Vec4>, Vec<Vec4>) {
    let mut work = points.to_vec();
    let n = work.len();
    let mut left = Vec::with_capacity(n);
    let mut right = vec![work[n - 1]; n];
    left.push(work[0]);
    right[n - 1] = work[n - 1];
    for level in 1..n {
        for i in 0..n - level {
            work[i] = half(work[i], work[i + 1]);
        }
        left.push(work[0]);
        right[n - 1 - level] = work[n - 1 - level];
    }
    (left, right)
}

/// A Bézier patch as rows along u, each row a column of points along v.
type Patch = Vec<Vec<Vec4>>;

fn halve_u(patch: &Patch) -> (Patch, Patch) {
    let columns = patch[0].len();
    let (mut a, mut b) = (vec![Vec::with_capacity(columns); patch.len()], vec![Vec::with_capacity(columns); patch.len()]);
    for j in 0..columns {
        let column: Vec<Vec4> = patch.iter().map(|row| row[j]).collect();
        let (l, r) = halve(&column);
        for i in 0..patch.len() {
            a[i].push(l[i]);
            b[i].push(r[i]);
        }
    }
    (a, b)
}

fn halve_v(patch: &Patch) -> (Patch, Patch) {
    let mut a = Vec::with_capacity(patch.len());
    let mut b = Vec::with_capacity(patch.len());
    for row in patch {
        let (l, r) = halve(row);
        a.push(l);
        b.push(r);
    }
    (a, b)
}

/// The longer way across the patch's net: along u (rows) or along v.
fn longer_along_u(patch: &Patch) -> bool {
    let dist = |p: Vec4, q: Vec4| {
        let (p, q) = ([p.x / p.w, p.y / p.w, p.z / p.w], [q.x / q.w, q.y / q.w, q.z / q.w]);
        ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)).sqrt()
    };
    let (rows, columns) = (patch.len(), patch[0].len());
    let along_u = (0..columns).map(|j| dist(patch[0][j], patch[rows - 1][j])).fold(0.0, f64::max);
    let along_v = (0..rows).map(|i| dist(patch[i][0], patch[i][columns - 1])).fold(0.0, f64::max);
    along_u >= along_v
}

/// A surface's Bézier patches (each column decomposed along u, then each row of a u span along
/// v) and their hull boxes: built once per surface ([`NurbsSurface::bezier_patches`]). None where
/// the net does not decompose or a patch weight is not positive.
pub struct SurfacePatches {
    patches: Vec<Patch>,
    boxes: Vec<Box3>,
    /// Patches along v per u span (the patches run u span by u span).
    v_spans: usize,
}

impl std::fmt::Debug for SurfacePatches {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "SurfacePatches({})", self.patches.len())
    }
}

fn surface_patches(surface: &NurbsSurface) -> Option<SurfacePatches> {
    let zero = Vec4 { x: 0.0, y: 0.0, z: 0.0, w: 0.0 };
    let blend = |a: Vec4, b: Vec4, alpha: f64| a.scale(alpha).add(b.scale(1.0 - alpha));
    let columns = surface.control_points.first()?.len();
    if columns == 0 || surface.control_points.iter().any(|row| row.len() != columns) {
        return None;
    }
    let mut fibres = Vec::with_capacity(columns);
    for column in 0..columns {
        let controls: Vec<Vec4> = surface.control_points.iter().map(|row| row[column]).collect();
        fibres.push(crate::curve::bezier_decompose_raw(&surface.knots_u, &controls, surface.degree_u, zero, blend)?);
    }
    let mut patches: Vec<Patch> = Vec::new();
    for u_span in 0..fibres[0].len() {
        let mut across = Vec::with_capacity(surface.degree_u + 1);
        for row in 0..=surface.degree_u {
            let controls: Vec<Vec4> = fibres.iter().map(|fibre| fibre[u_span][row]).collect();
            across.push(crate::curve::bezier_decompose_raw(&surface.knots_v, &controls, surface.degree_v, zero, blend)?);
        }
        for v_span in 0..across[0].len() {
            patches.push(across.iter().map(|row| row[v_span].clone()).collect());
        }
    }
    let boxes = patches.iter().map(|patch| hull_box(patch.iter().flatten())).collect::<Option<Vec<_>>>()?;
    // `fibres[0]` holds one polygon per u span.
    let v_spans = patches.len() / fibres[0].len().max(1);
    Some(SurfacePatches { patches, boxes, v_spans })
}

/// Is every point of `curve` farther than `tolerance` from every point of `surface`, by the
/// hull proof above? False where it cannot be shown.
pub fn curve_clear_of_surface(curve: &NurbsCurve, surface: &NurbsSurface, tolerance: f64) -> bool {
    curve_clear_within(curve, surface, tolerance, SPLIT_BUDGET)
}

/// [`curve_clear_of_surface`] with its budget given.
pub fn curve_clear_within(curve: &NurbsCurve, surface: &NurbsSurface, tolerance: f64, split_budget: usize) -> bool {
    if !(tolerance.is_finite() && tolerance >= 0.0) || surface.control_points.is_empty() || surface.control_points[0].is_empty() {
        return false;
    }
    let zero = Vec4 { x: 0.0, y: 0.0, z: 0.0, w: 0.0 };
    let blend = |a: Vec4, b: Vec4, alpha: f64| a.scale(alpha).add(b.scale(1.0 - alpha));
    let Some(pieces) = crate::curve::bezier_decompose_raw(&curve.knots, &curve.control_points, curve.degree, zero, blend) else { return false };
    // The carrier's patches and their boxes, read once per surface.
    let Some(carrier) = surface.bezier_patches.get_or_init(|| surface_patches(surface).map(std::sync::Arc::new)).clone() else { return false };
    let (patches, patch_boxes) = (&carrier.patches, &carrier.boxes);
    // Boxes, and the scale for the roundoff cushion.
    let mut piece_boxes = Vec::with_capacity(pieces.len());
    for piece in &pieces {
        let Some(b) = hull_box(piece) else { return false };
        piece_boxes.push(b);
    }
    let scale = piece_boxes
        .iter()
        .chain(patch_boxes.iter())
        .flat_map(|b| b.0.iter().chain(&b.1))
        .fold(1.0f64, |m, x| m.max(x.abs()));
    let degrees = (curve.degree + 1 + surface.degree_u + 1 + surface.degree_v + 1) as f64;
    let margin = tolerance + 1024.0 * f64::EPSILON * scale * degrees * (DEPTH_LIMIT as f64 + 1.0);
    // The flat descent settles the same pairs as the nested one in the same
    // order with the same arithmetic, without allocating per halving.
    descend_flat(&pieces, &piece_boxes, patches, patch_boxes, margin, split_budget)
}

/// The vertex at which one curve ends and another begins or ends. Each is read with its end put on
/// it, if it misses it by no more than `slack`.
#[derive(Clone, Copy, Debug)]
pub struct Corner {
    pub point: Vec3,
    pub slack: f64,
}

/// The least sine at which a curve must leave a corner to be told from the other curve there.
const CORNER_SINE: f64 = 0.05;
/// How far the plane at a corner is tilted off the fixed curve.
const CORNER_TILT: f64 = 0.01;
/// Halvings of a curve's end piece in search of the part that leaves its corner to one side.
const CORNER_HALVINGS: usize = 24;

/// Is every point of `a` farther than `tolerance` from every point of `b`, save where `b` leaves a
/// corner the two share? `corners`: that at which `b` begins and that at which it ends, if `a` has
/// them too.
///
/// By such a corner no distance can tell the two apart. There a plane through the corner has to:
/// every control point of `a` below it, but an end that is the corner; every
/// control point of a first part of `b` above it, at a sine of [`CORNER_SINE`] or more, but its
/// end, which is the corner. Below and above by more than the rounding of the heights, so the two
/// meet at the corner alone. The rest of `b` has no exemption and must be clear by hull boxes, as
/// in the proof above. False where either cannot be shown.
///
/// The two as they stand may meet once more, where their ends miss the corner: no farther from it
/// than 21 times the sum of the two misses and `16 * f64::EPSILON` of the largest coordinate. That
/// last is what an end put on a corner may be off it (see `digit`) and a miss be measured short.
/// For a curve is off the one read by a share of its misses, at most the larger. So where they
/// meet, the one read of `b` is at most both misses above the plane, by the sine at most 20 times
/// that from the corner, and `b` one more. Elsewhere the misses are added to `tolerance`: the
/// clearance is that of the two as they stand.
pub fn curves_clear_but_at(a: &NurbsCurve, b: &NurbsCurve, tolerance: f64, corners: [Option<Corner>; 2]) -> bool {
    if !(tolerance.is_finite() && tolerance >= 0.0) {
        return false;
    }
    let zero = Vec4 { x: 0.0, y: 0.0, z: 0.0, w: 0.0 };
    let blend = |p: Vec4, q: Vec4, alpha: f64| p.scale(alpha).add(q.scale(1.0 - alpha));
    let pieces = |c: &NurbsCurve| crate::curve::bezier_decompose_raw(&c.knots, &c.control_points, c.degree, zero, blend);
    let (Some(mut first), Some(mut second)) = (pieces(a), pieces(b)) else { return false };
    let mut scale = 1.0f64;
    for piece in first.iter().chain(&second) {
        let Some(hull) = hull_box(piece) else { return false };
        scale = hull.0.iter().chain(&hull.1).fold(scale, |m, x| m.max(x.abs()));
    }
    let degrees = (a.degree + 1 + b.degree + 1) as f64;
    let roundoff = 1024.0 * f64::EPSILON * scale * degrees * (CURVE_DEPTH_LIMIT as f64 + 1.0);
    // By how much each curve is moved: `a` where it ends at a corner, `b` at every corner told.
    let mut missed = [0.0f64; 2];
    let on_corner = |mut end: Option<&mut Vec4>| corners.iter().flatten().find_map(|corner| put_on(end.as_deref_mut(), *corner)).unwrap_or(0.0);
    missed[0] = on_corner(first.first_mut().and_then(|piece| piece.first_mut())).max(on_corner(first.last_mut().and_then(|piece| piece.last_mut())));
    for (corner, end) in corners.into_iter().zip([0, 1]) {
        let Some(corner) = corner else { continue };
        let at = if end == 0 { second.first_mut().and_then(|piece| piece.first_mut()) } else { second.last_mut().and_then(|piece| piece.last_mut()) };
        let Some(miss) = put_on(at, corner) else { return false };
        missed[1] = missed[1].max(miss);
    }
    let margin = tolerance + missed[0] + missed[1] + roundoff;
    // An end put on a corner may come back from its products a last digit off; it is the corner.
    let digit = 4.0 * f64::EPSILON * scale;
    let fixed: Vec<Vec3> = first
        .iter()
        .flatten()
        .map(|p| Vec3::new(p.x / p.w, p.y / p.w, p.z / p.w))
        .map(|p| corners.iter().flatten().map(|corner| corner.point).find(|c| c.sub(p).length() <= digit).unwrap_or(p))
        .collect();
    if let Some(corner) = corners[0] {
        if second.is_empty() {
            return false;
        }
        let Some(mut rest) = past_corner(&fixed, second.remove(0), corner.point, scale) else { return false };
        rest.append(&mut second);
        second = rest;
    }
    if let Some(corner) = corners[1] {
        let Some(mut last) = second.pop() else { return false };
        last.reverse();
        let Some(rest) = past_corner(&fixed, last, corner.point, scale) else { return false };
        second.extend(rest);
    }
    let mut budget = SPLIT_BUDGET;
    let mut stack: Vec<(Vec<Vec4>, Vec<Vec4>, usize)> = Vec::new();
    for p in &first {
        for q in &second {
            stack.push((p.clone(), q.clone(), 0));
            while let Some((p, q, depth)) = stack.pop() {
                let (Some(pb), Some(qb)) = (hull_box(&p), hull_box(&q)) else { return false };
                if apart(&pb, &qb, margin) {
                    continue;
                }
                if depth >= CURVE_DEPTH_LIMIT || budget == 0 {
                    return false;
                }
                budget -= 1;
                if extent(&pb) >= extent(&qb) {
                    let (l, r) = halve(&p);
                    stack.push((l, q.clone(), depth + 1));
                    stack.push((r, q, depth + 1));
                } else {
                    let (l, r) = halve(&q);
                    stack.push((p.clone(), l, depth + 1));
                    stack.push((p, r, depth + 1));
                }
            }
        }
    }
    true
}

/// Put an end on `corner`, if it misses it by no more than its slack: by how much it does.
fn put_on(end: Option<&mut Vec4>, corner: Corner) -> Option<f64> {
    let end = end?;
    let miss = Vec3::new(end.x / end.w, end.y / end.w, end.z / end.w).sub(corner.point).length();
    if miss > corner.slack {
        return None;
    }
    *end = Vec4::from_point(corner.point, end.w);
    Some(miss)
}

/// `part` begins at `corner`: what is left of it, in order, past the largest first part (halving)
/// that a plane parts from the control points `fixed`.
fn past_corner(fixed: &[Vec3], mut part: Vec<Vec4>, corner: Vec3, scale: f64) -> Option<Vec<Vec<Vec4>>> {
    // Each halving rounds a control point once for every degree, a height some ten times more.
    let rounding = (CORNER_HALVINGS * part.len() + 16) as f64 * f64::EPSILON * scale;
    let mut rest = Vec::new();
    for _ in 0..=CORNER_HALVINGS {
        if leaves_corner(fixed, &part, corner, rounding) {
            rest.reverse();
            return Some(rest);
        }
        let (near, far) = halve(&part);
        rest.push(far);
        part = near;
    }
    None
}

fn farthest(points: impl Iterator<Item = Vec3>) -> Vec3 {
    points.fold(Vec3::default(), |most, p| if p.length() > most.length() { p } else { most })
}

/// The first control point of `part` is `corner`.
fn leaves_corner(fixed: &[Vec3], part: &[Vec4], corner: Vec3, rounding: f64) -> bool {
    let Some((_, after)) = part.split_first() else { return false };
    let after: Vec<Vec3> = after.iter().map(|p| Vec3::new(p.x / p.w, p.y / p.w, p.z / p.w).sub(corner)).collect();
    let below: Vec<Vec3> = fixed.iter().map(|p| p.sub(corner)).filter(|p| [p.x, p.y, p.z] != [0.0; 3]).collect();
    let (Some(end), Ok(along)) = (after.last(), farthest(below.iter().copied()).normalized()) else { return false };
    let across = |p: Vec3| p.sub(along.scale(p.dot(along)));
    // The normals tried: straight on from the fixed curve; the way the part goes, square to it;
    // that of the plane a bent fixed curve lies in, both ways. Each tilted back from the fixed
    // curve, which would else lie in the plane.
    let bend = along.cross(farthest(below.iter().map(|p| across(*p))));
    [along.scale(-1.0), across(*end), bend, bend.scale(-1.0)].into_iter().any(|normal| {
        let Ok(normal) = normal.normalized().and_then(|normal| normal.sub(along.scale(CORNER_TILT)).normalized()) else { return false };
        below.iter().all(|p| p.dot(normal) < -rounding)
            && after.iter().all(|p| {
                let height = p.dot(normal);
                height > rounding && height >= CORNER_SINE * p.length()
            })
    })
}

/// The hull-box descent of [`curve_clear_within`] over every close pair of a
/// curve piece and a surface patch, each halving allocating its halves.
fn descend_nested(pieces: &[Vec<Vec4>], piece_boxes: &[Box3], patches: &[Patch], patch_boxes: &[Box3], margin: f64, split_budget: usize) -> bool {
    // Each overlapping pair is settled on its own small stack, one at a time, against one budget
    // that also counts the pairs themselves: memory stays at one branch, and a net with too many
    // close pairs gives up early rather than queue them all.
    let mut budget = split_budget;
    let mut stack: Vec<(Vec<Vec4>, Patch, usize)> = Vec::new();
    for (i, cb) in piece_boxes.iter().enumerate() {
        for (j, sb) in patch_boxes.iter().enumerate() {
            if apart(cb, sb, margin) {
                continue;
            }
            if budget == 0 {
                return false;
            }
            budget -= 1;
            stack.clear();
            stack.push((pieces[i].clone(), patches[j].clone(), 0));
            while let Some((piece, patch, depth)) = stack.pop() {
                let (Some(cb), Some(sb)) = (hull_box(&piece), hull_box(patch.iter().flatten())) else { return false };
                if apart(&cb, &sb, margin) {
                    continue;
                }
                if depth >= DEPTH_LIMIT || budget == 0 {
                    return false;
                }
                budget -= 1;
                if extent(&cb) >= extent(&sb) {
                    let (l, r) = halve(&piece);
                    stack.push((l, patch.clone(), depth + 1));
                    stack.push((r, patch, depth + 1));
                } else {
                    let (a, b) = if longer_along_u(&patch) { halve_u(&patch) } else { halve_v(&patch) };
                    stack.push((piece.clone(), a, depth + 1));
                    stack.push((piece, b, depth + 1));
                }
            }
        }
    }
    true
}

/// [`halve`] into caller buffers: the same de Casteljau steps on the same
/// values, so the halves are bit for bit [`halve`]'s.
fn halve_into(points: &[Vec4], work: &mut [Vec4], left: &mut [Vec4], right: &mut [Vec4]) {
    let n = points.len();
    work[..n].copy_from_slice(points);
    left[0] = work[0];
    right[n - 1] = work[n - 1];
    for level in 1..n {
        for i in 0..n - level {
            work[i] = half(work[i], work[i + 1]);
        }
        left[level] = work[0];
        right[n - 1 - level] = work[n - 1 - level];
    }
}

/// [`hull_box`] of a flat patch (rows along u, `columns` per row, row-major):
/// the same points in the same order as `patch.iter().flatten()`.
fn flat_hull_box(points: &[Vec4]) -> Option<Box3> {
    hull_box(points.iter())
}

/// [`longer_along_u`] of a flat patch, with the same distances folded in the
/// same order.
fn flat_longer_along_u(patch: &[Vec4], rows: usize, columns: usize) -> bool {
    let dist = |p: Vec4, q: Vec4| {
        let (p, q) = ([p.x / p.w, p.y / p.w, p.z / p.w], [q.x / q.w, q.y / q.w, q.z / q.w]);
        ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)).sqrt()
    };
    let along_u = (0..columns).map(|j| dist(patch[j], patch[(rows - 1) * columns + j])).fold(0.0, f64::max);
    let along_v = (0..rows).map(|i| dist(patch[i * columns], patch[i * columns + columns - 1])).fold(0.0, f64::max);
    along_u >= along_v
}

/// [`descend_nested`] without per-halving allocation. The stack entry at
/// position `k` keeps its piece at `k * n` and its patch at `k * m` of two
/// buffers that grow with the deepest stack; a popped entry is copied out
/// before its children overwrite its slot. Pairs are met, halved, pushed and
/// popped in [`descend_nested`]'s order against the same budget, and every
/// box, halving and length is the same arithmetic on the same values, so the
/// answer is [`descend_nested`]'s.
fn descend_flat(pieces: &[Vec<Vec4>], piece_boxes: &[Box3], patches: &[Patch], patch_boxes: &[Box3], margin: f64, split_budget: usize) -> bool {
    let n = match pieces.first() { Some(piece) => piece.len(), None => return true };
    let (rows, columns) = match patches.first() { Some(patch) => (patch.len(), patch.first().map_or(0, Vec::len)), None => return true };
    // Mixed sizes do not occur (one degree per curve and per surface); keep the nested descent's
    // answer for them rather than reason about it.
    if n == 0 || rows == 0 || columns == 0 || pieces.iter().any(|piece| piece.len() != n) || patches.iter().any(|patch| patch.len() != rows || patch.iter().any(|row| row.len() != columns)) {
        return descend_nested(pieces, piece_boxes, patches, patch_boxes, margin, split_budget);
    }
    let m = rows * columns;
    let zero = Vec4 { x: 0.0, y: 0.0, z: 0.0, w: 0.0 };
    let mut piece_slots: Vec<Vec4> = Vec::new();
    let mut patch_slots: Vec<Vec4> = Vec::new();
    let mut depths: Vec<usize> = Vec::new();
    let (mut piece, mut patch) = (vec![zero; n], vec![zero; m]);
    let (mut left, mut right) = (vec![zero; n], vec![zero; n]);
    let (mut patch_a, mut patch_b) = (vec![zero; m], vec![zero; m]);
    let longest = rows.max(columns).max(n);
    let (mut work, mut line, mut line_left, mut line_right) = (vec![zero; longest], vec![zero; longest], vec![zero; longest], vec![zero; longest]);
    let place = |slots: &mut Vec<Vec4>, at: usize, size: usize, values: &[Vec4]| {
        if slots.len() < (at + 1) * size {
            slots.resize((at + 1) * size, zero);
        }
        slots[at * size..(at + 1) * size].copy_from_slice(values);
    };
    let mut budget = split_budget;
    for (i, cb) in piece_boxes.iter().enumerate() {
        for (j, sb) in patch_boxes.iter().enumerate() {
            if apart(cb, sb, margin) {
                continue;
            }
            if budget == 0 {
                return false;
            }
            budget -= 1;
            depths.clear();
            place(&mut piece_slots, 0, n, &pieces[i]);
            for (r, row) in patches[j].iter().enumerate() {
                patch[r * columns..(r + 1) * columns].copy_from_slice(row);
            }
            place(&mut patch_slots, 0, m, &patch);
            depths.push(0);
            while let Some(depth) = depths.pop() {
                let at = depths.len();
                piece.copy_from_slice(&piece_slots[at * n..(at + 1) * n]);
                patch.copy_from_slice(&patch_slots[at * m..(at + 1) * m]);
                let (Some(cb), Some(sb)) = (hull_box(piece.iter()), flat_hull_box(&patch)) else { return false };
                if apart(&cb, &sb, margin) {
                    continue;
                }
                if depth >= DEPTH_LIMIT || budget == 0 {
                    return false;
                }
                budget -= 1;
                if extent(&cb) >= extent(&sb) {
                    halve_into(&piece, &mut work, &mut left, &mut right);
                    place(&mut piece_slots, at, n, &left);
                    place(&mut patch_slots, at, m, &patch);
                    place(&mut piece_slots, at + 1, n, &right);
                    place(&mut patch_slots, at + 1, m, &patch);
                } else {
                    if flat_longer_along_u(&patch, rows, columns) {
                        // halve_u: each column (one point per row) halved along u.
                        for jc in 0..columns {
                            for r in 0..rows {
                                line[r] = patch[r * columns + jc];
                            }
                            halve_into(&line[..rows], &mut work, &mut line_left, &mut line_right);
                            for r in 0..rows {
                                patch_a[r * columns + jc] = line_left[r];
                                patch_b[r * columns + jc] = line_right[r];
                            }
                        }
                    } else {
                        // halve_v: each row halved along v.
                        for r in 0..rows {
                            halve_into(&patch[r * columns..(r + 1) * columns], &mut work, &mut line_left, &mut line_right);
                            patch_a[r * columns..(r + 1) * columns].copy_from_slice(&line_left[..columns]);
                            patch_b[r * columns..(r + 1) * columns].copy_from_slice(&line_right[..columns]);
                        }
                    }
                    place(&mut piece_slots, at, n, &piece);
                    place(&mut patch_slots, at, m, &patch_a);
                    place(&mut piece_slots, at + 1, n, &piece);
                    place(&mut patch_slots, at + 1, m, &patch_b);
                }
                depths.push(depth + 1);
                depths.push(depth + 1);
            }
        }
    }
    true
}


/// The control polygon of `polygon` (a Bézier curve over [0, 1]) restricted
/// to `[low, high]`, by two de Casteljau splits.
fn bezier_piece(polygon: &[Vec4], low: f64, high: f64) -> Vec<Vec4> {
    // Both splits run in place on the one copy, each blend the same
    // `a·(1 − t) + b·t` of the same two points as the triangle scheme's.
    let mut piece = polygon.to_vec();
    let n = piece.len();
    if high < 1.0 {
        // the left part: entry k ends as the first point of level k
        for level in 1..n {
            for k in (level..n).rev() {
                piece[k] = piece[k - 1].scale(1.0 - high).add(piece[k].scale(high));
            }
        }
    }
    if low > 0.0 && high > 0.0 {
        // the right part: entry n − 1 − level keeps the last point of its level
        let t = low / high;
        for level in 1..n {
            for k in 0..n - level {
                piece[k] = piece[k].scale(1.0 - t).add(piece[k + 1].scale(t));
            }
        }
    }
    piece
}


/// [`bezier_piece`] into a caller buffer: the same splits, the same blends
/// in the same order, so the piece is bit for bit [`bezier_piece`]'s.
fn bezier_piece_into(polygon: &[Vec4], low: f64, high: f64, piece: &mut [Vec4]) {
    let n = polygon.len();
    piece[..n].copy_from_slice(polygon);
    if high < 1.0 {
        for level in 1..n {
            for k in (level..n).rev() {
                piece[k] = piece[k - 1].scale(1.0 - high).add(piece[k].scale(high));
            }
        }
    }
    if low > 0.0 && high > 0.0 {
        let t = low / high;
        for level in 1..n {
            for k in 0..n - level {
                piece[k] = piece[k].scale(1.0 - t).add(piece[k + 1].scale(t));
            }
        }
    }
}

/// The piece-box memo: [`PatchPieceReader::piece_box`] keeps the boxes it
/// splits, by carrier and range bits, for the next ray on the same carrier. A
/// box is a function of the patch controls and the range alone, so a kept box
/// is the one a split would read.
///
/// Entries the piece-box memo keeps before it starts over (about 6 MB).
const PIECE_BOX_MEMO_ENTRIES: usize = 1 << 16;

type PieceBoxKey = (usize, usize, [u64; 4]);

#[derive(Default)]
struct PieceBoxMemo {
    boxes: rustc_hash::FxHashMap<PieceBoxKey, Option<([f64; 3], [f64; 3])>>,
    pinned: rustc_hash::FxHashMap<usize, std::sync::Arc<SurfacePatches>>,
}

thread_local! {
    static PIECE_BOX_MEMO: std::cell::RefCell<PieceBoxMemo> = std::cell::RefCell::new(PieceBoxMemo::default());
}

/// The hull box of a piece of one surface's Bézier patches, for many pieces,
/// reading its patches once and splitting into reused buffers. Every box is the one
/// a fresh split of the piece's controls ([`patch_piece_controls`]) gives: the same splits of the
/// same polygons in the same order, the same checks and the same folds.
pub struct PatchPieceReader {
    carrier: std::sync::Arc<SurfacePatches>,
    across_u: Vec<Vec4>,
    polygon: Vec<Vec4>,
    piece: Vec<Vec4>,
}

impl PatchPieceReader {
    /// `None` where the surface's net does not decompose into patches.
    pub fn new(surface: &NurbsSurface) -> Option<Self> {
        let carrier = surface.bezier_patches.get_or_init(|| surface_patches(surface).map(std::sync::Arc::new)).clone()?;
        Some(Self { carrier, across_u: Vec::new(), polygon: Vec::new(), piece: Vec::new() })
    }

    pub(crate) fn homogeneous_patch(&self, u_span: usize, v_span: usize) -> Option<&[Vec<Vec4>]> {
        if v_span >= self.carrier.v_spans {
            return None;
        }
        self.carrier.patches.get(u_span * self.carrier.v_spans + v_span).map(Vec::as_slice)
    }

    /// The hull box of the piece `[u0, u1] × [v0, v1]` (fractions of the span) of
    /// the patch of knot spans `u_span`, `v_span`, as (low, high).
    pub fn piece_box(&mut self, u_span: usize, v_span: usize, [u0, u1]: [f64; 2], [v0, v1]: [f64; 2]) -> Option<([f64; 3], [f64; 3])> {
        let carrier = &*self.carrier;
        if v_span >= carrier.v_spans {
            return None;
        }
        let index = u_span * carrier.v_spans + v_span;
        carrier.patches.get(index)?;
        // The whole patch: `bezier_piece` over [0, 1] splits nothing, so the controls are the
        // patch's own and their box is the carrier's `hull_box` of them (the same divisions and
        // folds; the carrier exists only where every patch box does).
        if [u0, u1] == [0.0, 1.0] && [v0, v1] == [0.0, 1.0] {
            return carrier.boxes.get(index).copied();
        }
        let key = (std::sync::Arc::as_ptr(&self.carrier) as usize, index, [u0.to_bits(), u1.to_bits(), v0.to_bits(), v1.to_bits()]);
        if let Some(hit) = PIECE_BOX_MEMO.with(|memo| memo.borrow().boxes.get(&key).copied()) {
            return hit;
        }
        let read = self.read_piece_box(index, [u0, u1], [v0, v1]);
        PIECE_BOX_MEMO.with(|memo| {
            let mut memo = memo.borrow_mut();
            if memo.boxes.len() >= PIECE_BOX_MEMO_ENTRIES {
                memo.boxes.clear();
                memo.pinned.clear();
            }
            // The carrier stays alive while its boxes are kept, so its address names it.
            memo.pinned.entry(key.0).or_insert_with(|| self.carrier.clone());
            memo.boxes.insert(key, read);
        });
        read
    }

    /// The box [`Self::piece_box`] reads for patch `index`, split afresh.
    fn read_piece_box(&mut self, index: usize, [u0, u1]: [f64; 2], [v0, v1]: [f64; 2]) -> Option<([f64; 3], [f64; 3])> {
        let carrier = &*self.carrier;
        let patch = carrier.patches.get(index)?;
        let (rows, columns) = (patch.len(), patch.first()?.len());
        let zero = Vec4 { x: 0.0, y: 0.0, z: 0.0, w: 0.0 };
        let longest = rows.max(columns);
        if self.polygon.len() < longest {
            self.polygon.resize(longest, zero);
            self.piece.resize(longest, zero);
        }
        if self.across_u.len() < rows * columns {
            self.across_u.resize(rows * columns, zero);
        }
        // across_u[b * rows + a]: column b split along u, entry a.
        for b in 0..columns {
            for a in 0..rows {
                self.polygon[a] = patch[a][b];
            }
            bezier_piece_into(&self.polygon[..rows], u0, u1, &mut self.across_u[b * rows..(b + 1) * rows]);
        }
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for a in 0..rows {
            for b in 0..columns {
                self.polygon[b] = self.across_u[b * rows + a];
            }
            bezier_piece_into(&self.polygon[..columns], v0, v1, &mut self.piece[..columns]);
            for control in &self.piece[..columns] {
                if !(control.w > 0.0) || !control.w.is_finite() {
                    return None;
                }
                let point = crate::Vec3::new(control.x / control.w, control.y / control.w, control.z / control.w);
                if !(point.x.is_finite() && point.y.is_finite() && point.z.is_finite()) {
                    return None;
                }
                for (k, value) in [point.x, point.y, point.z].into_iter().enumerate() {
                    lo[k] = lo[k].min(value);
                    hi[k] = hi[k].max(value);
                }
            }
        }
        Some((lo, hi))
    }
}

/// How many Bezier patches `surface` splits into along u and along v (its
/// knot spans), `None` when the patches cannot be read.
pub fn patch_span_counts(surface: &NurbsSurface) -> Option<(usize, usize)> {
    let carrier = surface.bezier_patches.get_or_init(|| surface_patches(surface).map(std::sync::Arc::new)).clone()?;
    (carrier.v_spans > 0).then(|| (carrier.patches.len() / carrier.v_spans, carrier.v_spans))
}

/// The control points (Cartesian, row-major along u, `columns` per row) of
/// the piece `[u0, u1] × [v0, v1]` of the Bézier patch of `surface`'s knot
/// spans `u_span`, `v_span`, and `columns`; `None` where the net does not
/// decompose, a span is out of range or a weight is not positive.
pub fn patch_piece_controls(surface: &NurbsSurface, u_span: usize, v_span: usize, [u0, u1]: [f64; 2], [v0, v1]: [f64; 2]) -> Option<(Vec<crate::Vec3>, usize)> {
    let carrier = surface.bezier_patches.get_or_init(|| surface_patches(surface).map(std::sync::Arc::new)).clone()?;
    if v_span >= carrier.v_spans {
        return None;
    }
    let patch = carrier.patches.get(u_span * carrier.v_spans + v_span)?;
    // patch[a][b]: a along u, b along v.
    let (rows, columns) = (patch.len(), patch.first()?.len());
    let mut across_u: Vec<Vec<Vec4>> = vec![Vec::with_capacity(rows); columns];
    for (b, fibre) in across_u.iter_mut().enumerate() {
        let polygon: Vec<Vec4> = (0..rows).map(|a| patch[a][b]).collect();
        *fibre = bezier_piece(&polygon, u0, u1);
    }
    let mut controls = Vec::with_capacity(rows * columns);
    for a in 0..rows {
        let polygon: Vec<Vec4> = (0..columns).map(|b| across_u[b][a]).collect();
        for control in bezier_piece(&polygon, v0, v1) {
            if !(control.w > 0.0) || !control.w.is_finite() {
                return None;
            }
            let point = crate::Vec3::new(control.x / control.w, control.y / control.w, control.z / control.w);
            if !(point.x.is_finite() && point.y.is_finite() && point.z.is_finite()) {
                return None;
            }
            controls.push(point);
        }
    }
    Some((controls, columns))
}

