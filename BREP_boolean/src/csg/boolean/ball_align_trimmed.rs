//! `BREP_BALL_ALIGN_TRIMMED` (default off): a TRIMMED ball face with a pole of its carrier on a
//! cut gets the same sphere with its poles and its seam clear of the face.
//!
//! [`super::ball_align`] turns a whole ball off a cut through its pole; a face that is only part
//! of a ball, a cap read from a file say, kept its carrier as it came. A pole has no longitude, so
//! the trim of a cut that ends there takes an arbitrary one and swings across the face's own rim
//! in the last 2e-3 before the pole: a cap of radius 5, its rim through its carrier's pole, was
//! refused when a box halved it through that pole, or built 1.9e-7 off where a later pass moved the
//! stray vertex back.
//!
//! The face's middle direction is read off its boundary. The new poles stand at right angles to it
//! and the new seam behind it, so both lie outside a face that is less than a half ball by some
//! margin. Every trim is fitted again to its own edge, within the operands' resolution; the point
//! edges the old poles needed go. No edge that has length and no vertex on one moves. A face that
//! is a half ball or more, that holds a seam, or that has an inner loop is left, and so is one with
//! a trim that cannot be fitted or whose area changes, and the whole operand when the body no longer
//! validates. Nothing is refused here.
//!
//! Only planar cuts are looked at. The clearance of the new poles is read from the cuts' whole
//! planes, so a face cut from several sides may be left although it could have been turned.

use super::*;

/// How far, in radii, the face's boundary must stand on the face's own side of the plane through
/// the centre and the new poles.
const CLEAR: f64 = 0.05;
/// A pole this near a plane, in radii, is on it ([`super::pole_on_a_cut`]).
const ON: f64 = 1e-3;

/// The bars a trim is fitted to in turn, in shares of the resolution.
const FITS: [f64; 3] = [1e-4, 1e-2, 1.0];

/// `solid` with every such face turned; `None` when there is none, or any doubt.
pub(super) fn turned(solid: &BrepSolid, others: &[&BrepSolid]) -> Option<BrepSolid> {
    if !crate::switch!("BREP_BALL_ALIGN_TRIMMED", false) {
        return None;
    }
    let mut out: Option<BrepSolid> = None;
    let mut resolution = None;
    for (s, shell) in solid.shells.iter().enumerate() {
        for (f, face) in shell.faces.iter().enumerate() {
            let Some(crate::AnalyticSurface::Sphere { frame, radius }) = face.surface.analytic() else { continue };
            let (centre, radius, axis) = (frame.origin, *radius, frame.axis);
            let planes = cuts(centre, radius, others);
            let poles = [centre.add(axis.scale(radius)), centre.sub(axis.scale(radius))];
            let cut = |pole: Vec3| planes.iter().any(|(origin, normal, bounds)| pole.sub(*origin).dot(*normal).abs() <= ON * radius && bounds.contains(pole));
            if !poles.into_iter().any(cut) {
                continue;
            }
            let r = match resolution {
                Some(r) => r,
                None => {
                    let bodies: Vec<&BrepSolid> = std::iter::once(solid).chain(others.iter().copied()).collect();
                    *resolution.insert(brep_topology::Resolution::of(&bodies)?.r)
                }
            };
            let Some(face) = turned_face(solid, face, centre, radius, poles, &planes, r) else { continue };
            out.get_or_insert_with(|| solid.clone()).shells[s].faces[f] = face;
        }
    }
    let mut out = out?;
    // The old poles' point edges, and vertices nothing ends on now.
    let used: std::collections::HashSet<u64> = out.shells.iter().flat_map(|shell| &shell.faces).flat_map(|face| &face.loops).flat_map(|ring| &ring.coedges).map(|coedge| coedge.edge_id).collect();
    out.edges.retain(|edge| !edge.degenerate || used.contains(&edge.id));
    let ends: std::collections::HashSet<u64> = out.edges.iter().flat_map(|edge| [edge.start_vertex_id, edge.end_vertex_id]).collect();
    out.vertices.retain(|vertex| ends.contains(&vertex.id));
    out.mass_properties_cache = Default::default();
    out.cells = Default::default();
    if !out.validate().is_empty() {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("ball align: a trimmed ball is turned, its poles clear of the cut");
    }
    Some(out)
}

type Cut = (Vec3, Vec3, crate::spatial::Aabb);

/// The planar faces of `others` whose plane cuts the ball: a point, the normal and the box.
fn cuts(centre: Vec3, radius: f64, others: &[&BrepSolid]) -> Vec<Cut> {
    let mut planes = Vec::new();
    for face in others.iter().flat_map(|other| &other.shells).flat_map(|shell| &shell.faces) {
        let Some(crate::AnalyticSurface::Plane { origin, u_dir, v_dir, .. }) = face.surface.analytic() else { continue };
        let (Ok(normal), Ok(bounds)) = (u_dir.cross(*v_dir).normalized(), crate::Aabb::from_surface_controls(&face.surface)) else { continue };
        if origin.sub(centre).dot(normal).abs() <= radius {
            planes.push((*origin, normal, bounds.expanded(ON * radius)));
        }
    }
    planes
}

fn turned_face(solid: &BrepSolid, face: &crate::topology::FaceRecord, centre: Vec3, radius: f64, poles: [Vec3; 2], planes: &[Cut], r: f64) -> Option<crate::topology::FaceRecord> {
    let [ring] = face.loops.as_slice() else { return None };
    let edge_of = |id: u64| solid.edges.iter().find(|edge| edge.id == id);
    let mut kept = Vec::new();
    for coedge in &ring.coedges {
        let edge = edge_of(coedge.edge_id)?;
        if !edge.degenerate {
            kept.push((coedge, edge));
        }
    }
    // A seam is walked twice.
    if kept.is_empty() || (1..kept.len()).any(|k| kept[..k].iter().any(|(_, edge)| edge.id == kept[k].1.id)) {
        return None;
    }
    let mut boundary = Vec::new();
    for (coedge, edge) in &kept {
        for k in 0..32 {
            let share = f64::from(k) / 32.0;
            let share = if coedge.forward { share } else { 1.0 - share };
            let point = edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * share).ok()?;
            boundary.push(point.sub(centre).scale(1.0 / radius));
        }
    }
    // The loop's vector area: a mean of the points would lean to where a rim is cut into short edges.
    // A loop runs counter-clockwise about its face's own outward side, so the area's sign tells the
    // cap from the rest of the ball, which has the same rim.
    let area = (0..boundary.len()).fold(Vec3::default(), |sum, k| sum.add(boundary[k].cross(boundary[(k + 1) % boundary.len()])));
    let away = |surface: &crate::NurbsSurface| {
        let ([u0, u1], [v0, v1]) = (surface.domain_u().ok()?, surface.domain_v().ok()?);
        let (u, v) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        Some(surface.normal(u, v).ok()?.dot(surface.evaluate(u, v).ok()?.sub(centre)) > 0.0)
    };
    let outside = away(&face.surface)? == face.same_sense;
    let middle = area.scale(if outside { 1.0 } else { -1.0 }).normalized().ok()?;
    if boundary.iter().any(|point| point.dot(middle) < CLEAR) {
        return None;
    }
    // A pole well away from the face is no matter.
    let least = boundary.iter().map(|point| point.dot(middle)).fold(f64::INFINITY, f64::min);
    if !poles.iter().any(|pole| pole.sub(centre).dot(middle) >= (least - ON) * radius) {
        return None;
    }
    // Of the lines at right angles to the middle, the one whose poles stand farthest from the cuts:
    // the cuts' own normals first, which make a cut through the middle a latitude.
    let across = middle.perpendicular().ok()?;
    let along = middle.cross(across).normalized().ok()?;
    let clearance = |line: Vec3| {
        [centre.add(line.scale(radius)), centre.sub(line.scale(radius))]
            .into_iter()
            .flat_map(|pole| planes.iter().map(move |(origin, normal, _)| pole.sub(*origin).dot(*normal).abs()))
            .fold(f64::INFINITY, f64::min)
    };
    let normals = planes.iter().filter_map(|(_, normal, _)| normal.sub(middle.scale(normal.dot(middle))).normalized().ok());
    let fan = (0..6).map(|k| f64::from(k) * std::f64::consts::PI / 6.0).map(|angle| across.scale(angle.cos()).add(along.scale(angle.sin())));
    let mut best: Option<(Vec3, f64)> = None;
    for line in normals.chain(fan) {
        let reading = clearance(line);
        if best.is_none_or(|(_, seen)| reading > seen + 1e-9 * radius) {
            best = Some((line, reading));
        }
    }
    let (line, reading) = best?;
    if reading < CLEAR * radius {
        return None;
    }
    let mut ball = crate::make_sphere_brep_framed(centre, radius, line, Some(middle.scale(-1.0))).ok()?;
    let surface = ball.shells.pop()?.faces.pop()?.surface;
    if away(&surface)? != away(&face.surface)? {
        return None;
    }
    let coedges = refitted(&surface, &kept, r)?;
    // The area its edges enclose on the ball, about `middle`: the old trims are the fault and are not asked.
    let (mut enclosed, mut round) = (0.0f64, 0.0f64);
    for (coedge, edge) in kept {
        let along = share_enclosed(edge, centre, middle)?;
        enclosed += if coedge.forward { along } else { -along };
        round += crate::curve_arc_length(&edge.curve, edge.t0, edge.t1).ok()?;
    }
    let loops = vec![crate::topology::LoopRecord { id: ring.id, coedges }];
    let turned = crate::topology::FaceRecord { surface, loops, ..face.clone() };
    // Each trim keeps to its edge within the resolution, which explains a strip that wide along the rim.
    let (enclosed, area, explained) = (enclosed.abs() * radius * radius, crate::face_area(&turned).ok()?, r * round);
    let same = (area - enclosed).abs() <= explained;
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("ball align: face {} turned, area {area:.9} off what its edges enclose by {:.3e}, {explained:.3e} explained: {same}", face.id, area - enclosed);
    }
    same.then_some(turned)
}

/// The coedges of `kept`, each with its trim fitted again to its own edge on `surface`, a ball whose
/// poles and seam are off the face; `None` where one cannot be fitted within `r`.
pub(super) fn refitted(surface: &crate::NurbsSurface, kept: &[(&crate::topology::CoedgeRecord, &crate::topology::EdgeRecord)], r: f64) -> Option<Vec<crate::topology::CoedgeRecord>> {
    let fitted = kept.iter().map(|(coedge, edge)| {
        // The chart is regular all over the face, so a trim fits far under the resolution; the
        // looser bars are for an edge that itself stands off the ball.
        let pcurve = FITS.iter().find_map(|share| {
            crate::build_pcurve_on_surface_range(surface, &edge.curve, edge.t0, edge.t1, coedge.forward, share * r).ok()
        })?;
        Some(crate::topology::CoedgeRecord { pcurve, ..(*coedge).clone() })
    });
    fitted.collect()
}

/// What `edge` adds to the area its loop encloses on the unit ball about `middle`:
/// the integral of `middle . (p x dp) / (1 + p . middle)`, for `p` never opposite `middle`.
fn share_enclosed(edge: &crate::topology::EdgeRecord, centre: Vec3, middle: Vec3) -> Option<f64> {
    /// Four points of Gauss on [0, 1].
    const GAUSS: [(f64, f64); 4] = [
        (0.069_431_844_202_973_71, 0.173_927_422_568_726_93),
        (0.330_009_478_207_571_87, 0.326_072_577_431_273_07),
        (0.669_990_521_792_428_1, 0.326_072_577_431_273_07),
        (0.930_568_155_797_026_3, 0.173_927_422_568_726_93),
    ];
    let mut breaks = vec![edge.t0];
    for &knot in &edge.curve.knots {
        if knot > breaks[breaks.len() - 1] && knot < edge.t1 {
            breaks.push(knot);
        }
    }
    breaks.push(edge.t1);
    let mut sum = 0.0;
    for span in breaks.windows(2) {
        let step = (span[1] - span[0]) / 8.0;
        for k in 0..8 {
            for (at, weight) in GAUSS {
                let t = span[0] + step * (f64::from(k) + at);
                let [point, slope] = edge.curve.derivatives(t, 1).ok()?.try_into().ok()?;
                let from = point.sub(centre);
                let size = from.length();
                let p = from.scale(1.0 / size);
                sum += weight * step * middle.dot(p.cross(slope)) / (size * (1.0 + p.dot(middle)));
            }
        }
    }
    Some(sum)
}

