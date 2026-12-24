//! Two bodies turned about one axis: their union, intersection or
//! difference, taken on the two flat profiles ([`super::turned`]) and turned
//! once at the end.
//!
//! The profiles' segments are cut where they meet, each piece is kept or
//! dropped by which side of the other profile it lies on, and the kept pieces
//! are linked end to end. Each becomes a face on the surface it came from.
//!
//! Declined: a meeting that is neither exact nor clear by the margin (two
//! points nearly one, two sides nearly touching), a joint other than two
//! pieces end to end (a body touching itself), a result in more than one
//! piece or with a void, and two different faces that would have to join into
//! one.
use super::ball_cut::{backwards, ranged_line};
use super::through_hole::in_plane;
use super::turned::{self, Band, Carrier, Frame, Rz, Segment, Shape};
use super::{Built, Decline};
use crate::boolean::BooleanOperation;
use crate::curve::parameter_line;
use crate::topology::{BrepSolid, CoedgeRecord, EdgeRecord, FaceRecord, LoopRecord, ShellRecord, VertexRecord};
use crate::{AnalyticSurface, KernelTolerances, NurbsCurve, Vec3, Vec4};

const BUILD: Decline = "the turned result does not build";
const NEAR: Decline = "the profiles nearly meet";

/// `BREP_COAXIAL_TURNED` (default off): the rule answers.
pub(super) fn enabled() -> bool {
    crate::switch!("BREP_COAXIAL_TURNED", false)
}

/// A kept piece of a segment, from share `s[0]` to `s[1]` along it; walked
/// the other way when `flipped`.
#[derive(Clone, Copy)]
struct Piece<'a> {
    segment: Segment<'a>,
    owner: u8,
    s: [f64; 2],
    flipped: bool,
    /// How many cuts of the segment lie before the piece along its seam.
    cuts_below: usize,
}

impl Piece<'_> {
    /// The share at the end the result's walk starts (0) or finishes (1).
    fn share(&self, end: usize) -> f64 {
        self.s[if self.flipped { 1 - end } else { end }]
    }

    fn at(&self, end: usize) -> Rz {
        self.segment.at(self.share(end))
    }
}

/// Where two segments' carriers cross.
fn crossings(a: &Segment, b: &Segment, exact: f64, margin: f64) -> Result<Vec<Rz>, Decline> {
    let line = |segment: &Segment| {
        let [from, to] = [segment.ends[0].at, segment.ends[1].at];
        let length = from.distance(to);
        (from, (to.r - from.r) / length, (to.z - from.z) / length)
    };
    let line_arc = |straight: &Segment, centre: f64, radius: f64| -> Result<Vec<Rz>, Decline> {
        let (from, dr, dz) = line(straight);
        let along = -(from.r * dr + (from.z - centre) * dz);
        let foot = Rz { r: from.r + dr * along, z: from.z + dz * along };
        let height = foot.r.hypot(foot.z - centre);
        if (height - radius).abs() <= exact {
            return Ok(vec![foot]);
        }
        if (height - radius).abs() < margin {
            // Tangent within the margin, where the touching point is on both.
            let on_both = straight.nearest(foot).1 < margin;
            return if on_both { Err(NEAR) } else { Ok(Vec::new()) };
        }
        if height > radius {
            return Ok(Vec::new());
        }
        let half = ((radius - height) * (radius + height)).sqrt();
        Ok([along - half, along + half].map(|t| Rz { r: from.r + dr * t, z: from.z + dz * t }).to_vec())
    };
    match (a.shape, b.shape) {
        (Shape::Line, Shape::Line) => {
            let ((p, pr, pz), (q, qr, qz)) = (line(a), line(b));
            let cross = pr * qz - pz * qr;
            // Parallel, or so nearly that they part by less than `exact`: the
            // ends decide.
            if cross.abs() * a.length().max(b.length()) <= exact {
                return Ok(Vec::new());
            }
            let t = ((q.r - p.r) * qz - (q.z - p.z) * qr) / cross;
            Ok(vec![Rz { r: p.r + pr * t, z: p.z + pz * t }])
        }
        (Shape::Line, Shape::Arc { centre, radius }) => line_arc(a, centre, radius),
        (Shape::Arc { centre, radius }, Shape::Line) => line_arc(b, centre, radius),
        (Shape::Arc { centre: ca, radius: ra }, Shape::Arc { centre: cb, radius: rb }) => {
            let apart = (ca - cb).abs();
            if apart <= exact && (ra - rb).abs() <= exact {
                return Ok(Vec::new());
            }
            if (apart - (ra + rb)).abs() < margin || (apart - (ra - rb).abs()).abs() < margin {
                return Err(NEAR);
            }
            if apart > ra + rb || apart < (ra - rb).abs() {
                return Ok(Vec::new());
            }
            let reach = (apart * apart + (ra - rb) * (ra + rb)) / (2.0 * apart);
            let r = ((ra - reach) * (ra + reach)).max(0.0).sqrt();
            Ok(vec![Rz { r, z: ca + reach * (cb - ca).signum() }])
        }
    }
}

/// The shares each segment of both profiles is cut at.
fn cuts(profiles: [&[Segment]; 2], exact: f64, margin: f64) -> Result<[Vec<Vec<f64>>; 2], Decline> {
    let mut found = profiles.map(|profile| vec![Vec::new(); profile.len()]);
    // Marks `point` on a segment it is on: at an end, or a cut.
    let mark = |segment: &Segment, point: Rz, into: &mut Vec<f64>| -> Result<bool, Decline> {
        let (s, off) = segment.nearest(point);
        if off > exact {
            return if off < margin { Err(NEAR) } else { Ok(false) };
        }
        let to_end = segment.ends.iter().map(|end| end.at.distance(point)).fold(f64::INFINITY, f64::min);
        if to_end > exact {
            if to_end < margin {
                return Err(NEAR);
            }
            into.push(s);
        }
        Ok(true)
    };
    for (i, a) in profiles[0].iter().enumerate() {
        for (j, b) in profiles[1].iter().enumerate() {
            for end in a.ends {
                mark(b, end.at, &mut found[1][j])?;
            }
            for end in b.ends {
                mark(a, end.at, &mut found[0][i])?;
            }
            for point in crossings(a, b, exact, margin)? {
                // A crossing of the carriers counts where it is on both.
                if a.nearest(point).1 < margin && b.nearest(point).1 < margin {
                    let on_a = mark(a, point, &mut found[0][i])?;
                    let on_b = mark(b, point, &mut found[1][j])?;
                    if !on_a || !on_b {
                        return Err(NEAR);
                    }
                }
            }
        }
    }
    for (profile, found) in profiles.iter().zip(&mut found) {
        for (segment, shares) in profile.iter().zip(found.iter_mut()) {
            let length = segment.length();
            shares.sort_by(f64::total_cmp);
            shares.dedup_by(|a, b| (*a - *b).abs() * length <= 2.0 * exact);
            if shares.windows(2).any(|pair| (pair[1] - pair[0]) * length < margin) {
                return Err(NEAR);
            }
        }
    }
    Ok(found)
}

/// Which side of a profile a piece lies on.
enum Side {
    Inside,
    Outside,
    /// On it, facing the same way or the other.
    On { same: bool },
}

fn classify(segment: &Segment, s: [f64; 2], other: &[Segment], exact: f64) -> Result<Side, Decline> {
    let mut clearest = (0.0, 0.0);
    let mut touching = None;
    for share in [0.5, 0.27, 0.71] {
        let here = s[0] + (s[1] - s[0]) * share;
        let point = segment.at(here);
        let (on, near) = other
            .iter()
            .map(|segment| (segment, segment.nearest(point)))
            .min_by(|a, b| a.1 .1.total_cmp(&b.1 .1))
            .ok_or(BUILD)?;
        if near.1 > clearest.1 {
            clearest = (here, near.1);
        }
        let (mine, theirs) = (segment.outward(here), on.outward(near.0));
        touching = Some(mine.r * theirs.r + mine.z * theirs.z > 0.0);
    }
    if clearest.1 <= exact {
        return touching.map(|same| Side::On { same }).ok_or(BUILD);
    }
    Ok(if turned::inside(other, segment.at(clearest.0)) { Side::Inside } else { Side::Outside })
}

/// Whether two segments lie on one carrier, so that pieces of them end to
/// end are one face to the kernel.
fn one_carrier(a: &Segment, b: &Segment, exact: f64) -> bool {
    match (a.shape, b.shape) {
        (Shape::Line, Shape::Line) => {
            let (m, n) = (a.outward(0.5), b.outward(0.5));
            let off = |point: Rz| ((point.r - a.ends[0].at.r) * m.r + (point.z - a.ends[0].at.z) * m.z).abs();
            (m.r * n.r + m.z * n.z).abs() > 0.5 && b.ends.iter().all(|end| off(end.at) <= exact)
        }
        (Shape::Arc { centre: ca, radius: ra }, Shape::Arc { centre: cb, radius: rb }) => (ca - cb).abs() <= exact && (ra - rb).abs() <= exact,
        _ => false,
    }
}

/// Whether every edge of the ball `solid` as given lies in what it loses, so
/// that the faces it leaves carry no seam or pole: turned onto the axis, a
/// kept cap would gain both, and a later cut through that pole reads worse.
fn seam_goes(solid: &BrepSolid, frame: &Frame, other: &[Segment], loses_inside: bool, margin: f64) -> Result<bool, Decline> {
    for edge in &solid.edges {
        for step in 0..=8 {
            let point = edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * step as f64 / 8.0).map_err(|_| BUILD)?;
            let at = frame.turned(point);
            let on = other.iter().any(|segment| segment.nearest(at).1 <= margin);
            if !on && turned::inside(other, at) != loses_inside {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

pub(super) fn combine(first: &BrepSolid, second: &BrepSolid, operation: BooleanOperation, policy: &KernelTolerances) -> Result<Built, Decline> {
    let frame = turned::common_frame([first, second])?;
    let (a, b) = (turned::on_frame(first, &frame)?, turned::on_frame(second, &frame)?);
    let profiles = [turned::profile(&a, &frame)?, turned::profile(&b, &frame)?];
    let exact = frame.exact;
    let margin = 4.0 * policy.sew_search;
    // What each body loses: a union's two and a difference's first lose what
    // lies inside the other, the rest what lies outside it.
    let loses_inside = [!matches!(operation, BooleanOperation::Intersect), matches!(operation, BooleanOperation::Union)];
    for (owner, (given, read)) in [(first, &a), (second, &b)].into_iter().enumerate() {
        let turned = matches!(read, std::borrow::Cow::Owned(_));
        if turned && seam_goes(given, &frame, &profiles[1 - owner], loses_inside[owner], margin)? {
            return Err("turning a ball would bring its seam into the result");
        }
    }
    if margin <= 4.0 * exact {
        return Err("the bodies are too far from the origin for their size");
    }
    let cut = cuts([&profiles[0], &profiles[1]], exact, margin)?;
    let mut pieces: Vec<Piece> = Vec::new();
    for owner in 0..2 {
        for (segment, shares) in profiles[owner].iter().zip(&cut[owner]) {
            let mut stops = vec![0.0];
            stops.extend(shares);
            stops.push(1.0);
            for (index, pair) in stops.windows(2).enumerate() {
                let s = [pair[0], pair[1]];
                let side = classify(segment, s, &profiles[1 - owner], exact)?;
                let flipped = owner == 1 && matches!(operation, BooleanOperation::Subtract);
                let keep = match (operation, side) {
                    (BooleanOperation::Union, Side::Outside) | (BooleanOperation::Intersect, Side::Inside) => true,
                    (BooleanOperation::Subtract, Side::Outside) => owner == 0,
                    (BooleanOperation::Subtract, Side::Inside) => owner == 1,
                    // Of two pieces in one place the first body's is kept.
                    (BooleanOperation::Subtract, Side::On { same }) => owner == 0 && !same,
                    (_, Side::On { same }) => owner == 0 && same,
                    _ => false,
                };
                if keep {
                    let rising = matches!(segment.carrier, Carrier::Side(Band { t, .. }) if t[0] < t[1]);
                    let cuts_below = if rising { index } else { shares.len() - index };
                    pieces.push(Piece { segment: *segment, owner: owner as u8, s, flipped, cuts_below });
                }
            }
        }
    }
    if pieces.is_empty() {
        return Err("nothing is left");
    }
    let shared = |pieces: &[Piece], point: Rz| pieces.iter().flat_map(|piece| [piece.at(0), piece.at(1)]).filter(|end| end.distance(point) <= 2.0 * exact).count();
    // Two pieces of one face with nothing else at their joint are one piece.
    let mut index = 1;
    while index < pieces.len() {
        let (before, after) = (pieces[index - 1], pieces[index]);
        let one = std::ptr::eq(before.segment.face, after.segment.face) && before.s[1] == after.s[0];
        if one && shared(&pieces, before.segment.at(before.s[1])) == 2 {
            pieces[index - 1].s[1] = after.s[1];
            pieces[index - 1].cuts_below = before.cuts_below.min(after.cuts_below);
            pieces.remove(index);
        } else {
            index += 1;
        }
    }
    let next = joints(&pieces, exact)?;
    build(&a, &frame, &pieces, &next)
}

/// For each piece the one its end meets, `None` where it ends on the axis.
fn joints(pieces: &[Piece], exact: f64) -> Result<Vec<Option<usize>>, Decline> {
    let near = |point: Rz, end: usize| -> Vec<usize> { (0..pieces.len()).filter(|&other| pieces[other].at(end).distance(point) <= 2.0 * exact).collect() };
    let mut next = Vec::with_capacity(pieces.len());
    let mut starts = Vec::new();
    for (index, piece) in pieces.iter().enumerate() {
        for end in 0..2 {
            let point = piece.at(end);
            let (starting, ending) = (near(point, 0), near(point, 1));
            // On the axis a piece simply ends. A second may end there too: a
            // cone hollowed by one with its apex keeps an apex on each wall.
            let on_axis = point.r <= exact;
            let alone = (usize::from(end == 0), usize::from(end == 1));
            let met = (starting.len(), ending.len());
            if met != (1, 1) && !(on_axis && met == alone) {
                return Err("the result touches itself");
            }
            if end == 1 {
                next.push(starting.first().copied().filter(|_| !on_axis));
            } else if on_axis {
                starts.push(index);
            }
        }
    }
    // One chain from the axis to the axis, or one closed ring.
    if starts.len() > 1 {
        return Err("the result is in more than one piece");
    }
    let mut at = Some(starts.first().copied().unwrap_or(0));
    let mut seen = 0;
    while let Some(index) = at {
        seen += 1;
        at = next[index].filter(|_| seen < pieces.len());
    }
    if seen != pieces.len() || next.iter().flatten().count() != pieces.len() - starts.len() {
        return Err("the result is in more than one piece");
    }
    for (index, to) in next.iter().enumerate() {
        if let Some(to) = to {
            if index != *to && one_carrier(&pieces[index].segment, &pieces[*to].segment, exact) {
                return Err("two faces would join into one");
            }
        }
    }
    Ok(next)
}

/// A rim of the result.
struct Rim {
    vertex: u64,
    edge: u64,
    curve: NurbsCurve,
    /// Whether the circle runs anticlockwise about the axis.
    anticlockwise: bool,
}

/// The surface's `v` at a share along a side piece's segment.
fn v_at(segment: &Segment, band: &Band, share: f64, frame: &Frame) -> Result<f64, Decline> {
    if share == 0.0 || share == 1.0 {
        return Ok(band.v[share as usize]);
    }
    let surface = &segment.face.surface;
    let height = |v: f64| surface.evaluate(0.0, v).map(|point| point.sub(frame.origin).dot(frame.axis)).map_err(|_| BUILD);
    let v = match segment.shape {
        Shape::Line => band.v[0] + (band.v[1] - band.v[0]) * share,
        Shape::Arc { .. } => {
            let level = segment.at(share).z;
            let rising = height(band.v[1])? > height(band.v[0])?;
            let (mut low, mut high) = if rising { (band.v[0], band.v[1]) } else { (band.v[1], band.v[0]) };
            for _ in 0..60 {
                let middle = 0.5 * (low + high);
                if height(middle)? < level { low = middle } else { high = middle }
            }
            0.5 * (low + high)
        }
    };
    let point = surface.evaluate(0.0, v).map_err(|_| BUILD)?;
    let on = frame.half_plane(point).ok_or(BUILD)?;
    if on.distance(segment.at(share)) > frame.exact { Err(BUILD) } else { Ok(v) }
}

fn section_name(a: &FaceRecord, b: &FaceRecord) -> Option<String> {
    match (&a.name, &b.name) {
        (Some(a), Some(b)) => Some(if a <= b { format!("{a}|{b}") } else { format!("{b}|{a}") }),
        _ => None,
    }
}

fn build(first: &BrepSolid, frame: &Frame, pieces: &[Piece], next: &[Option<usize>]) -> Result<Built, Decline> {
    let mut vertices = Vec::new();
    let mut edges: Vec<EdgeRecord> = Vec::new();
    let mut id = 0;
    let mut fresh = || {
        id += 1;
        id
    };
    // The rim at each piece's end, shared with the next piece's start.
    let mut rims: Vec<Option<Rim>> = Vec::with_capacity(pieces.len());
    for (index, to) in next.iter().enumerate() {
        let Some(to) = to else {
            rims.push(None);
            continue;
        };
        let sides = [(&pieces[index], 1_usize), (&pieces[*to], 0)];
        let original = {
            let mut held: Vec<_> = sides
                .iter()
                .filter_map(|(piece, end)| {
                    let share = piece.share(*end);
                    let at_end = (share == 0.0 || share == 1.0).then(|| piece.segment.ends[share as usize])?;
                    Some((piece.owner, at_end.point, at_end.rim?))
                })
                .collect();
            held.sort_by_key(|held| held.0);
            held.first().copied()
        };
        let (point, curve, name) = match original {
            Some((_, point, rim)) => (point, rim.curve.clone(), rim.name.clone()),
            None => {
                let (piece, end, band) = sides
                    .iter()
                    .find_map(|(piece, end)| match &piece.segment.carrier {
                        Carrier::Side(band) => Some((piece, *end, band)),
                        Carrier::Cap { .. } => None,
                    })
                    .ok_or(BUILD)?;
                let v = v_at(&piece.segment, band, piece.share(end), frame)?;
                let surface = &piece.segment.face.surface;
                // The surface's own circle, its common weight divided out
                // (see `ball_cut`).
                let circle = surface.iso_curve_v(v).map_err(|_| BUILD)?;
                let common = circle.control_points.first().map(|control| control.w).filter(|weight| *weight > 0.0).ok_or(BUILD)?;
                let controls = circle
                    .control_points
                    .iter()
                    .map(|control| Vec4 { x: control.x / common, y: control.y / common, z: control.z / common, w: control.w / common })
                    .collect();
                let circle = NurbsCurve::new(circle.degree, circle.knots.clone(), controls).map_err(|_| BUILD)?;
                let point = surface.evaluate(0.0, v).map_err(|_| BUILD)?;
                (point, circle, section_name(sides[0].0.segment.face, sides[1].0.segment.face))
            }
        };
        let quarter = curve.evaluate(0.25).map_err(|_| BUILD)?.sub(point);
        let anticlockwise = frame.zero.cross(quarter).dot(frame.axis) > 0.0;
        let (vertex, edge) = (fresh(), fresh());
        vertices.push(VertexRecord { id: vertex, point });
        edges.push(EdgeRecord { id: edge, curve: curve.clone(), t0: 0.0, t1: 1.0, start_vertex_id: vertex, end_vertex_id: vertex, degenerate: false, name });
        rims.push(Some(Rim { vertex, edge, curve, anticlockwise }));
    }
    let before = |index: usize| next.iter().position(|to| *to == Some(index));
    let line = |u0: f64, v0: f64, u1: f64, v1: f64| parameter_line(u0, v0, u1, v1).map_err(|_| BUILD);
    let mut faces = Vec::with_capacity(pieces.len());
    for (index, piece) in pieces.iter().enumerate() {
        let source = piece.segment.face;
        let same_sense = source.same_sense != piece.flipped;
        // The rims at the piece's two ends as its segment runs.
        let mut at_ends = [before(index).and_then(|before| rims[before].as_ref()), rims[index].as_ref()];
        if piece.flipped {
            at_ends.reverse();
        }
        let loops = match &piece.segment.carrier {
            Carrier::Cap { up } => {
                let Some(AnalyticSurface::Plane { origin, u_dir, v_dir, .. }) = source.surface.analytic() else { return Err(BUILD) };
                let up = *up != piece.flipped;
                let outer = usize::from(piece.segment.at(piece.s[1]).r > piece.segment.at(piece.s[0]).r);
                let mut loops = Vec::new();
                for (rim, is_outer) in [(at_ends[outer], true), (at_ends[1 - outer], false)] {
                    let Some(rim) = rim else {
                        if is_outer { return Err(BUILD) } else { continue }
                    };
                    let forward = (rim.anticlockwise == up) == is_outer;
                    let flat = in_plane(&rim.curve, *origin, *u_dir, *v_dir)?;
                    let pcurve = if forward { flat } else { flat.reversed().map_err(|_| BUILD)? };
                    loops.push(LoopRecord { id: 0, coedges: vec![CoedgeRecord { id: 0, edge_id: rim.edge, forward, pcurve }] });
                }
                loops
            }
            Carrier::Side(band) => {
                let share = |v: f64| band.t[0] + (band.t[1] - band.t[0]) * (v - band.v[0]) / (band.v[1] - band.v[0]);
                let mut stops = Vec::with_capacity(2);
                for (s, rim) in piece.s.into_iter().zip(at_ends) {
                    let v = v_at(&piece.segment, band, s, frame)?;
                    let t = if s == 0.0 || s == 1.0 { band.t[s as usize] } else { share(v) };
                    // The rim against the surface: with `u`, or against it.
                    let (vertex, edge, with) = match rim {
                        Some(rim) => {
                            let at = |u: f64| source.surface.evaluate(u, v).map_err(|_| BUILD);
                            let on = |t: f64| rim.curve.evaluate(t).map_err(|_| BUILD);
                            let with = at(0.25)?.sub(on(0.25)?).length() <= at(0.75)?.sub(on(0.25)?).length();
                            for step in 0..=8 {
                                let t = step as f64 / 8.0;
                                if at(if with { t } else { 1.0 - t })?.sub(on(t)?).length() > 4.0 * frame.exact {
                                    return Err("a rim does not follow a side's parameters");
                                }
                            }
                            (rim.vertex, rim.edge, with)
                        }
                        None => {
                            // A pole or an apex.
                            let point = source.surface.evaluate(0.0, v).map_err(|_| BUILD)?;
                            let (vertex, edge) = (fresh(), fresh());
                            vertices.push(VertexRecord { id: vertex, point });
                            edges.push(EdgeRecord {
                                id: edge,
                                curve: crate::make_line(point, point).map_err(|_| BUILD)?,
                                t0: 0.0,
                                t1: 1.0,
                                start_vertex_id: vertex,
                                end_vertex_id: vertex,
                                degenerate: true,
                                name: None,
                            });
                            (vertex, edge, true)
                        }
                    };
                    stops.push((v, t, vertex, edge, with, rim.is_none()));
                }
                stops.sort_by(|a, b| a.0.total_cmp(&b.0));
                let [low, high] = stops[..] else { return Err(BUILD) };
                if !(low.1 < high.1) {
                    return Err("a seam runs against its surface");
                }
                let seam = EdgeRecord {
                    id: fresh(),
                    t0: low.1,
                    t1: high.1,
                    start_vertex_id: low.2,
                    end_vertex_id: high.2,
                    // Pieces of one edge after the first are numbered.
                    name: band.seam.name.as_ref().map(|name| if piece.cuts_below == 0 { name.clone() } else { format!("{name}_{}", piece.cuts_below) }),
                    ..band.seam.clone()
                };
                let seam_line = |u: f64| ranged_line((u, low.0), (u, high.0), low.1, high.1);
                let mut coedges = vec![
                    CoedgeRecord { id: 0, edge_id: low.3, forward: low.4, pcurve: line(0.0, low.0, 1.0, low.0)? },
                    CoedgeRecord { id: 0, edge_id: seam.id, forward: true, pcurve: seam_line(1.0)? },
                    CoedgeRecord { id: 0, edge_id: high.3, forward: high.5 || !high.4, pcurve: line(1.0, high.0, 0.0, high.0)? },
                    CoedgeRecord { id: 0, edge_id: seam.id, forward: false, pcurve: backwards(&seam_line(0.0)?)? },
                ];
                if !same_sense {
                    // Read from its other side: the loop runs the other way.
                    coedges = vec![
                        CoedgeRecord { id: 0, edge_id: low.3, forward: low.5 || !low.4, pcurve: line(1.0, low.0, 0.0, low.0)? },
                        CoedgeRecord { id: 0, edge_id: seam.id, forward: true, pcurve: seam_line(0.0)? },
                        CoedgeRecord { id: 0, edge_id: high.3, forward: high.4, pcurve: line(0.0, high.0, 1.0, high.0)? },
                        CoedgeRecord { id: 0, edge_id: seam.id, forward: false, pcurve: backwards(&seam_line(1.0)?)? },
                    ];
                }
                edges.push(seam);
                vec![LoopRecord { id: 0, coedges }]
            }
        };
        // Pieces of one face after the first are numbered.
        let earlier = pieces[..index].iter().filter(|other| std::ptr::eq(other.segment.face, source)).count();
        let name = source.name.as_ref().map(|name| if earlier == 0 { name.clone() } else { format!("{name}_{earlier}") });
        faces.push(FaceRecord { id: 0, surface: source.surface.clone(), same_sense, loops, name });
    }
    let mut solid = BrepSolid {
        vertices,
        edges,
        shells: vec![ShellRecord { id: first.shells[0].id, faces }],
        mass_properties_cache: Default::default(),
        ..first.clone()
    };
    super::renumber(&mut solid);
    super::super::refresh_derived_genus(&mut solid);
    let made = &solid.shells[0].faces;
    let touched = made.iter().map(|face| face.id).collect();
    let operand_of = made.iter().zip(pieces).map(|(face, piece)| (face.id, piece.owner)).collect();
    Ok(Built { solid, touched, operand_of })
}
