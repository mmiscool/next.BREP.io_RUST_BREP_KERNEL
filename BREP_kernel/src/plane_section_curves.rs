//! The area of a plane's cut of a solid measured from the faces' own plane-section curves, with no
//! boolean (`BREP_SECTION_FACE_CURVES`, default on; =0 restores the refusal). For a cut the split cannot cap: every region
//! of it thinner than the boolean's weld band (a sliver where two rods overlap by a hair), so the
//! split sews the faces either side straight across the plane and leaves no face on it.
//!
//! The cut's boundary is where the plane crosses the solid's faces. On each face that is the
//! plane's section of the face's carrier, kept where it lies inside the face's trim, and it ends
//! where the plane pierces the face's edges. So for each face: the carrier's section is marched,
//! the plane's pierces of the face's edges are found on their curves (sign changes of the height,
//! bisected), the section is split at them, and an arc between two pierces is kept where its middle
//! lies inside the trim (a whole loop with no pierce, where it lies inside). Each kept arc is turned
//! so the solid lies on its left, seen down the plane's normal (the face's outward normal points
//! away from the solid), and the area is Green's `½ ∮ (r × dr) · n` over all the arcs, by Simpson's
//! rule on arcs halved until each half bows from its chord by at most a thousandth of the chord (a
//! parabola through its middle then carries the area to about 1e-5 of chord times bow), from its
//! middle. Every point it reads is a point of the face's carrier and the plane (refined onto both).
//!
//! A face the plane only grazes (tangent along a curve or at a point) contributes no arc: the
//! march has no transverse start there, and a tangency bounds no area. When no arc is kept, or the
//! sum is not positive, the cut stays refused.
use crate::{parameter_point_in_face, project_point_to_surface, BrepSolid, FaceRecord, NurbsCurve, NurbsSurface, PolygonClass, SurfaceIntersectionOptions, Vec2, Vec3};
use brep_geometry::surface_surface_intersection::refine_to_intersection;

/// `BREP_SECTION_FACE_CURVES`: off by default; `=1` measures a cut the split leaves no face on
/// from the faces' plane-section curves.
pub(crate) fn face_curves_enabled() -> bool {
    crate::switch!("BREP_SECTION_FACE_CURVES", true)
}

/// The plane's pierces of an edge's `curve` over `ends`, by sign changes of the height over 64 samples, bisected.
fn pierces(curve: &NurbsCurve, ends: [f64; 2], origin: Vec3, unit: Vec3) -> Vec<Vec3> {
    let height = |t: f64| curve.evaluate(t).ok().map(|p| p.sub(origin).dot(unit));
    let (t0, t1) = (ends[0].min(ends[1]), ends[0].max(ends[1]));
    let samples = 64;
    let mut found = Vec::new();
    let mut previous: Option<(f64, f64)> = None;
    for index in 0..=samples {
        let t = t0 + (t1 - t0) * index as f64 / samples as f64;
        let Some(h) = height(t) else { continue };
        if h == 0.0 {
            if let Ok(point) = curve.evaluate(t) {
                found.push(point);
            }
        } else if let Some((tp, hp)) = previous {
            if hp != 0.0 && (hp < 0.0) != (h < 0.0) {
                let (mut a, mut b, mut ha) = (tp, t, hp);
                for _ in 0..100 {
                    let m = 0.5 * (a + b);
                    let Some(hm) = height(m) else { break };
                    if hm == 0.0 || (b - a) <= 1e-16 * (t1 - t0).max(1.0) {
                        (a, b) = (m, m);
                        break;
                    }
                    if (hm < 0.0) == (ha < 0.0) {
                        (a, ha) = (m, hm);
                    } else {
                        b = m;
                    }
                }
                if let Ok(point) = curve.evaluate(0.5 * (a + b)) {
                    found.push(point);
                }
            }
        }
        previous = Some((t, h));
    }
    found
}

/// A marched polyline with its arc lengths.
struct Run {
    points: Vec<Vec3>,
    lengths: Vec<f64>,
    closed: bool,
    /// The longest segment.
    spacing: f64,
}

impl Run {
    fn new(mut points: Vec<Vec3>, closed: bool) -> Run {
        if closed && points.len() > 1 && points[0].sub(points[points.len() - 1]).length() > 0.0 {
            points.push(points[0]);
        }
        let mut lengths = vec![0.0];
        for pair in points.windows(2) {
            lengths.push(lengths[lengths.len() - 1] + pair[1].sub(pair[0]).length());
        }
        let spacing = points.windows(2).map(|pair| pair[1].sub(pair[0]).length()).fold(0.0, f64::max);
        Run { points, lengths, closed, spacing }
    }
    fn total(&self) -> f64 {
        self.lengths[self.lengths.len() - 1]
    }
    /// The polyline's point at arc length `s` (wrapped on a closed run).
    fn at(&self, s: f64) -> Vec3 {
        let total = self.total();
        let s = if self.closed && total > 0.0 { s.rem_euclid(total) } else { s.clamp(0.0, total) };
        let index = self.lengths.partition_point(|&l| l <= s).clamp(1, self.points.len() - 1);
        let (l0, l1) = (self.lengths[index - 1], self.lengths[index]);
        let f = if l1 > l0 { (s - l0) / (l1 - l0) } else { 0.0 };
        self.points[index - 1].add(self.points[index].sub(self.points[index - 1]).scale(f))
    }
    /// The arc length of the polyline's nearest point to `point`, and the distance.
    fn locate(&self, point: Vec3) -> (f64, f64) {
        let mut best = (0.0, f64::INFINITY);
        for (index, pair) in self.points.windows(2).enumerate() {
            let chord = pair[1].sub(pair[0]);
            let length2 = chord.dot(chord);
            let f = if length2 > 0.0 { (point.sub(pair[0]).dot(chord) / length2).clamp(0.0, 1.0) } else { 0.0 };
            let distance = point.sub(pair[0].add(chord.scale(f))).length();
            if distance < best.1 {
                best = (self.lengths[index] + f * length2.sqrt(), distance);
            }
        }
        best
    }
}

/// Green's `½ ∮ (r × dr) · n` over the arc of `run` from `s0` to `s1` (with ends `a`, `b` exact),
/// relative to `centre`, by Simpson's rule on halved spans; `None` where a point does not refine.
/// Every point it reads after `a` is pushed onto `points`, in order along the arc.
#[allow(clippy::too_many_arguments)]
fn arc_area(run: &Run, s0: f64, s1: f64, a: Vec3, b: Vec3, surface: &NurbsSurface, plane: &NurbsSurface, unit: Vec3, centre: Vec3, tolerance: f64, point_tolerance: f64, depth: u32, points: &mut Vec<Vec3>) -> Option<f64> {
    let middle = 0.5 * (s0 + s1);
    // The polyline lies within its own chords' sagitta of the curve, which does not shrink as the
    // span does: reach the run's longest segment past the span.
    let reach = run.spacing + (s1 - s0).abs().max(b.sub(a).length()) + 10.0 * tolerance;
    let m = refine_to_intersection(surface, plane, run.at(middle), point_tolerance, reach).ok()??;
    let chord = b.sub(a);
    let sagitta = m.sub(a.add(chord.scale(0.5))).length();
    if depth < 3 || (depth < 40 && sagitta > SAGITTA * chord.length() && chord.length() > 1e-3 * tolerance) {
        let left = arc_area(run, s0, middle, a, m, surface, plane, unit, centre, tolerance, point_tolerance, depth + 1, points)?;
        let right = arc_area(run, middle, s1, m, b, surface, plane, unit, centre, tolerance, point_tolerance, depth + 1, points)?;
        return Some(left + right);
    }
    points.push(m);
    points.push(b);
    let (a, m, b) = (a.sub(centre), m.sub(centre), b.sub(centre));
    // ½∫ r × r' over the parabola through a, m, b (m at its middle parameter), exactly.
    Some((a.cross(m).add(m.cross(b)).scale(2.0 / 3.0).sub(a.cross(b).scale(1.0 / 6.0))).dot(unit))
}

/// The face's outward unit normal at the foot of `point`, and the foot's parameters.
fn outward(face: &FaceRecord, point: Vec3) -> Option<(Vec3, Vec2)> {
    let foot = project_point_to_surface(&face.surface, point).ok()?;
    let normal = face.surface.normal(foot.u, foot.v).ok()?;
    Some((if face.same_sense { normal } else { normal.scale(-1.0) }, Vec2 { x: foot.u, y: foot.v }))
}

/// The area of the cut of `solid` by the plane through `origin` square to the unit `unit`, from
/// the faces' plane-section curves; `None` where it cannot be read (see the module).
pub(crate) fn face_curve_area(solid: &BrepSolid, origin: Vec3, unit: Vec3) -> Option<f64> {
    match read_area(solid, origin, unit, false) {
        Ok(area) => Some(area),
        Err(why) => {
            if brep_geometry::env_read::var("BREP_DEBUG_SECTION_CURVES").is_ok() {
                eprintln!("section face curves: {why}");
            }
            None
        }
    }
}

pub(super) fn read_area(solid: &BrepSolid, origin: Vec3, unit: Vec3, refine_area: bool) -> Result<f64, String> {
    // The plane as a patch over the solid's extent.
    let mut extent = 0.0f64;
    for control in solid.shells.iter().flat_map(|shell| &shell.faces).flat_map(|face| face.surface.control_points.iter().flatten()) {
        extent = extent.max(control.point()?.sub(origin).length());
    }
    let size = 2.0 * extent + 1.0;
    let helper = if unit.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
    let u = unit.cross(helper).normalized().map_err(|_| "the plane has no frame".to_string())?;
    let v = unit.cross(u);
    let corner = origin.sub(u.scale(0.5 * size)).sub(v.scale(0.5 * size));
    let plane = crate::make_plane(corner, u, v, size, size)?;
    let tolerance = 1e-9 * (1.0 + extent);
    // In a thin cut the two Green integrals nearly cancel. Refine only
    // the quadrature points more closely, keeping the same reach, arc
    // subdivision limits and tests of which spans lie inside the trim.
    let point_tolerance = if refine_area { 1e-4 * tolerance } else { tolerance };
    let options = SurfaceIntersectionOptions { tolerance: 1e-7 * (1.0 + extent).min(1e3), ..Default::default() };
    let mut total = 0.0;
    let mut arcs = 0usize;
    let mut kept: Vec<Vec<Vec3>> = Vec::new();
    for face in solid.shells.iter().flat_map(|shell| &shell.faces) {
        let mut cuts: Vec<Vec3> = Vec::new();
        for coedge in face.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
            let edge = solid.edges.iter().find(|edge| edge.id == coedge.edge_id).ok_or("an edge is missing")?;
            if edge.degenerate {
                continue;
            }
            for point in pierces(&edge.curve, [edge.t0, edge.t1], origin, unit) {
                if cuts.iter().all(|other| other.sub(point).length() > 1e3 * tolerance) {
                    cuts.push(point);
                }
            }
        }
        let branches = crate::intersect_surfaces(&face.surface, &plane, &options)?;
        for branch in branches {
            if branch.points.len() < 2 {
                continue;
            }
            let run = Run::new(branch.points.clone(), branch.closed);
            let total_length = run.total();
            let spacing = run.spacing;
            // The pierces on this branch, by arc length.
            let mut stops: Vec<(f64, Vec3)> = cuts
                .iter()
                .filter_map(|&point| {
                    let (s, distance) = run.locate(point);
                    (distance <= spacing + 1e3 * tolerance).then_some((s, point))
                })
                .collect();
            stops.sort_by(|x, y| x.0.total_cmp(&y.0));
            let mut spans: Vec<(f64, f64, Vec3, Vec3)> = Vec::new();
            if stops.is_empty() {
                if !run.closed {
                    continue;
                }
                // A whole loop: four quarters, each refined from its own ends.
                let quarter = total_length / 4.0;
                let corners: Option<Vec<Vec3>> = (0..=4)
                    .map(|k| refine_to_intersection(&face.surface, &plane, run.at(quarter * k as f64), tolerance, run.spacing + 10.0 * tolerance).ok().flatten())
                    .collect();
                let corners = corners.ok_or("a loop's quarter point does not refine")?;
                for k in 0..4 {
                    spans.push((quarter * k as f64, quarter * (k + 1) as f64, corners[k], corners[k + 1]));
                }
            } else {
                for pair in stops.windows(2) {
                    spans.push((pair[0].0, pair[1].0, pair[0].1, pair[1].1));
                }
                if run.closed {
                    let (first, last) = (stops[0], stops[stops.len() - 1]);
                    spans.push((last.0, first.0 + total_length, last.1, first.1));
                }
            }
            for (s0, s1, a, b) in spans {
                if s1 - s0 <= 0.0 {
                    continue;
                }
                let reach = run.spacing + (s1 - s0) + 10.0 * tolerance;
                let middle = refine_to_intersection(&face.surface, &plane, run.at(0.5 * (s0 + s1)), tolerance, reach)?.ok_or("an arc's middle does not refine")?;
                let (normal, uv) = outward(face, middle).ok_or("no normal at an arc's middle")?;
                if parameter_point_in_face(face, uv, 1e-9)? != PolygonClass::Inside {
                    continue;
                }
                let mut points = vec![a];
                let area = arc_area(&run, s0, s1, a, b, &face.surface, &plane, unit, origin, tolerance, point_tolerance, 0, &mut points).ok_or("a point of an arc does not refine")?;
                // The solid lies against the outward normal: on the arc's left when (n × t)·(−n_f) > 0.
                let ahead = refine_to_intersection(&face.surface, &plane, run.at(0.5 * (s0 + s1) + 1e-3 * (s1 - s0)), tolerance, reach)?.ok_or("the tangent point does not refine")?;
                let tangent = ahead.sub(middle);
                let left = unit.cross(tangent).dot(normal.scale(-1.0)) > 0.0;
                total += if left { area } else { -area };
                // Kept turned the way it is summed, so each arc's end meets the next one's start.
                if !left {
                    points.reverse();
                }
                kept.push(points);
                arcs += 1;
            }
        }
    }
    if arcs == 0 {
        return Err("no arc of the cut lies inside a face".into());
    }
    closed_and_simple(&kept, u, v, 1e3 * tolerance)?;
    total += gaps(&kept, origin, unit, 1e3 * tolerance)?;
    if !(total > 0.0) {
        return Err(format!("the arcs bound {total:e}, not a positive area"));
    }
    Ok(total)
}

/// Green's sum over the straight gaps between each arc's end and the start of the arc it meets.
/// Pierces closer than the merge are read as one, and the arc between them (the side of a cut
/// thinner than the merge, as of a sliver slab 1e-7 thick) is then not kept; its gap is that
/// side's chord, which a curve that short (within `reach`) follows to its sagitta. Without it the
/// sum leaves the side out, half the area of such a slab's cut. The arcs must run head to tail: an
/// end that meets another arc's end, not its start, refuses.
fn gaps(arcs: &[Vec<Vec3>], origin: Vec3, unit: Vec3, reach: f64) -> Result<f64, String> {
    let mut sum = 0.0;
    for (index, arc) in arcs.iter().enumerate() {
        let end = arc[arc.len() - 1];
        // Another arc's start, or its own (a closed section with one pierce is one arc).
        let start = arcs
            .iter()
            .enumerate()
            .find(|(other, next)| *other != index && next[0].sub(end).length() <= reach)
            .map(|(_, next)| next[0])
            .or_else(|| (arc[0].sub(end).length() <= reach).then_some(arc[0]))
            .ok_or("an arc's end meets no arc's start: the arcs do not run head to tail")?;
        sum += 0.5 * end.sub(origin).cross(start.sub(origin)).dot(unit);
    }
    Ok(sum)
}

/// Whether the arcs close into loops that do not cross: every end of an arc meets exactly one end
/// of another (the pierce both faces share), and no two chords of the arcs, seen in the plane's
/// frame `u`, `v`, cross inside both. An open or self-crossing set of arcs bounds no area.
/// How far a chord of a kept arc may lie from it, as a fraction of its length: the subdivision
/// stops below this.
const SAGITTA: f64 = 1e-3;

pub(super) fn closed_and_simple(arcs: &[Vec<Vec3>], u: Vec3, v: Vec3, reach: f64) -> Result<(), String> {
    let ends: Vec<Vec3> = arcs.iter().flat_map(|arc| [arc[0], arc[arc.len() - 1]]).collect();
    for (index, end) in ends.iter().enumerate() {
        let meets = ends.iter().enumerate().filter(|(other, point)| *other != index && point.sub(*end).length() <= reach).count();
        if meets != 1 {
            return Err(format!("an arc's end meets {meets} other ends, not one: the arcs do not close into loops"));
        }
    }
    let flat = |p: Vec3| (p.dot(u), p.dot(v));
    let plane: Vec<Vec<(f64, f64)>> = arcs.iter().map(|arc| arc.iter().map(|&p| flat(p)).collect()).collect();
    // Twice: on the chords, and on spans of two chords (a crossing at a sample, which both chords
    // there end on, lies inside a span), each against its own bound on how far it may lie from the
    // arc (a span's sag is about four of its chords').
    for (stride, sag) in [(1usize, SAGITTA), (2, 4.0 * SAGITTA)] {
        let chords: Vec<Vec<Chord>> = plane
            .iter()
            .map(|arc| (0..arc.len().saturating_sub(stride)).map(|k| (arc[k], arc[k + stride])).collect())
            .collect();
        if let Some(message) = crossing(&chords, sag, reach, stride + 1) {
            return Err(message);
        }
    }
    Ok(())
}

type Chord = ((f64, f64), (f64, f64));

/// Whether two of `chords` cross: each one's ends on both sides of the other, farther from its
/// line than that chord may lie from its arc (`sag` of its length, plus the reach), so a crossing
/// of the curves themselves, not of two polylines within their error, as the two sides of a thin
/// sliver or two arcs at a shared end are. Within one arc, chords `gap` or more apart only.
fn crossing(chords: &[Vec<Chord>], sag: f64, reach: f64, gap: usize) -> Option<String> {
    let length = |a: (f64, f64), b: (f64, f64)| (b.0 - a.0).hypot(b.1 - a.1);
    let side = |a: (f64, f64), b: (f64, f64), c: (f64, f64)| ((b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)) / length(a, b).max(f64::MIN_POSITIVE);
    let apart = |x: f64, y: f64, e: f64| (x > e && y < -e) || (x < -e && y > e);
    let cross = |(p, q): Chord, (r, s): Chord| -> bool {
        let e = 2.0 * sag * (length(p, q) + length(r, s)) + 2.0 * reach;
        apart(side(r, s, p), side(r, s, q), e) && apart(side(p, q, r), side(p, q, s), e)
    };
    let bounds = |chords: &[Chord]| {
        chords.iter().fold([f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY], |b, (p, q)| {
            [b[0].min(p.0).min(q.0), b[1].min(p.1).min(q.1), b[2].max(p.0).max(q.0), b[3].max(p.1).max(q.1)]
        })
    };
    let boxes: Vec<[f64; 4]> = chords.iter().map(|arc| bounds(arc)).collect();
    for i in 0..chords.len() {
        for j in i..chords.len() {
            let (a, b) = (boxes[i], boxes[j]);
            if a[0] > b[2] || b[0] > a[2] || a[1] > b[3] || b[1] > a[3] {
                continue;
            }
            for (k, first) in chords[i].iter().enumerate() {
                let start = if i == j { k + gap } else { 0 };
                for second in chords[j].iter().skip(start) {
                    if cross(*first, *second) {
                        return Some("two arcs of the cut cross: the arcs do not bound one area".into());
                    }
                }
            }
        }
    }
    None
}
