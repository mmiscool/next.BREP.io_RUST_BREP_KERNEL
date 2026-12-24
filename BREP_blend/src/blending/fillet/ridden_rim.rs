//! THE RIDDEN RIM: a concave round at the foot of a wall whose floor ends at a
//! convex rim nearer the wall than the ball's contact (fillets/rides-a-rim: a
//! wall standing `g` back from a ledge's front edge, `g` under the radius; a
//! boss on a disc whose ledge is narrower than the round). The rolling ball,
//! outside the solid, cannot reach the floor: it rests on the wall and on the
//! rim, its centre `r` from the wall and `r` from the rim, and the fill is the
//! section the wall, the floor up to the rim and that ball bound.
//!
//! Today such an edge takes the outline clip (`analyze::concave_clip_outline`):
//! the ball rolled on the floor's extension, its fill cut at
//! the rim's wall. That section is the ridden one raised `r − h` up the wall
//! (`h = √(r² − (r − g)²)` with the faces square), so it lifts a band of the
//! rim face into air no ball touching the solid reaches. Which answer a fillet
//! gets is its own choice: [`with_ridden_rims`] or [`with_clipped_rims`] (the
//! fillet feature's `rim` option, `FilletOptions::rim`); a fillet that makes
//! neither choice rides. `BREP_FILLET_RIDE=0` clips every fillet (the
//! behaviour before the ride was the default).
//!
//! Built here only where it is exact: every station's contact leaves the floor
//! across one outline edge at the same distance `g` (a line parallel to a
//! straight edge, a circle coaxial with a circular one), `g` under the reach,
//! the floor a plane, and the wall straight along the section up to where the
//! ball touches it. The section (corner, rim, the ball's arc, its contact on
//! the wall) then takes the clip's place in the exact cutter, extruded or
//! turned as the plain section is. Anything else keeps the clip.

use super::*;
use std::cell::Cell;

thread_local! {
    /// The running fillet's own choice: `Some(true)` ride, `Some(false)`
    /// clip, `None` none made (rides).
    static RIDE: Cell<Option<bool>> = const { Cell::new(None) };
    /// Inside [`build`]: the support direction is probed closer on a narrow
    /// floor (`analyze::into_face_direction`).
    static NARROW: Cell<bool> = const { Cell::new(false) };
    /// Set when the exact tool took the ridden section (`tool.rs`).
    static RODE: Cell<bool> = const { Cell::new(false) };
    /// Inside [`build`] for a convex edge: `(edge, ledge)`, the short support
    /// whose far edge the ball rides (`tool.rs` reads it in the clip's place).
    static CONVEX: Cell<Option<(u64, u64)>> = const { Cell::new(None) };
}

/// The convex ride (`BREP_FILLET_CONVEX_RIDE`, default on): a convex edge
/// rounded with the ball inside the solid, whose shorter support ends at a
/// CONCAVE edge within the ball's reach (a block's top front edge where the
/// block stands less than the radius on a slab). The ball cannot touch that
/// support's far side, so it rides the concave edge at its foot: tangent to
/// the other support, through the concave edge, and the round takes the
/// short support whole and meets the face beyond it in a crease. It is the
/// ridden section of the module docs turned inside out (the same wedge, the
/// ball inside the solid, the section taken from it), cut by the same exact
/// cutter. Asked before the plain round, which either refuses it (reach) or
/// runs past the foot through the face beyond.
pub(super) fn convex_on() -> bool {
    crate::switch!("BREP_FILLET_CONVEX_RIDE", true)
}

/// Inside [`build`] for the convex edge `edge_id`: the short support it rides
/// past (read by the exact tool in the clip's place).
pub(super) fn convex_ledge(edge_id: u64) -> Option<u64> {
    CONVEX.with(|cell| cell.get()).filter(|(edge, _)| *edge == edge_id).map(|(_, ledge)| ledge)
}

/// The short support of the convex edge `edge_id` whose ball must ride the
/// concave edge at its far side ([`convex_on`]): a planar support crossed,
/// along the section, first by a sharp concave edge, where [`ridden_profile`]
/// builds the section exactly. `None` for any other edge.
fn convex_site(solid: &BrepSolid, edge_id: u64, radius: f64) -> Option<u64> {
    let profile = super::analyze::scan_dihedral(solid, edge_id).ok()?;
    if !(profile.any_convex && !profile.any_concave) {
        return None;
    }
    let (edge, faces) = super::analyze::edge_and_faces(solid, edge_id).ok()?;
    let [first, second] = faces.as_slice() else {
        return None;
    };
    let cross = super::analyze::analyze_edge(solid, edge_id, radius).ok()?;
    // The section's directions are read at the start of a turned edge: from
    // anywhere else round it they point off to the side, and from the far side
    // of a closed rim straight out of the face.
    let turned = matches!(cross.path, EdgePath::Circular { .. }) && crate::switch!("BREP_FILLET_CONVEX_RIDE_TURNED_SITE", false);
    let middle = if turned { cross.start } else { edge.curve.evaluate(0.5 * (edge.t0 + edge.t1)).ok()? };
    let theta = cross.into_first.dot(cross.into_second).clamp(-1.0, 1.0).acos();
    let reach = radius / (theta * 0.5).tan();
    let tol = 10.0 * crate::KernelTolerances::for_solid(solid, 1e-7).model;
    [(*first, cross.into_first), (*second, cross.into_second)].into_iter().find_map(|(face, u)| {
        let crossed = match super::analyze::PlanarRegion::of(solid, face) {
            Some(region) => region.first_crossing(middle, middle.add(u.scale(2.0 * reach + radius)), edge_id)?,
            None => convex_rim(solid, face, edge_id, middle, u, &cross.path, reach, tol)?.0,
        };
        let rim = super::analyze::scan_dihedral(solid, crossed).ok()?;
        if !(rim.any_concave && !rim.any_convex) {
            return None;
        }
        convex_profile(solid, edge_id, &cross, radius, face.id).map(|_| face.id)
    })
}

/// Inside [`build`], where a floor narrower than the direction probe's step
/// (a ledge in front of a wall) is probed closer rather than refused.
pub(super) fn narrow_probe() -> bool {
    NARROW.with(|cell| cell.get())
}

/// The exact tool took the ridden section in place of the clip.
pub(super) fn mark_ridden() {
    RODE.with(|cell| cell.set(true));
}

/// `action` with every concave round whose ball must ride a rim built as the
/// ridden section instead of the outline clip, where [`ridden_profile`] can
/// build it exactly. Restored on return or unwind.
pub fn with_ridden_rims<T>(action: impl FnOnce() -> T) -> T {
    with_rim_choice(true, action)
}

/// `action` with every such concave round built as the outline clip (a
/// document saved before the ride was offered; `FilletRim::Clip`). Restored
/// on return or unwind.
pub fn with_clipped_rims<T>(action: impl FnOnce() -> T) -> T {
    with_rim_choice(false, action)
}

fn with_rim_choice<T>(ride: bool, action: impl FnOnce() -> T) -> T {
    struct Restore(Option<bool>);
    impl Drop for Restore {
        fn drop(&mut self) {
            RIDE.with(|cell| cell.set(self.0));
        }
    }
    let _restore = Restore(RIDE.with(|cell| cell.replace(Some(ride))));
    action()
}

/// Whether the running fillet rides rims: `BREP_FILLET_RIDE=0` clips every
/// fillet; otherwise the fillet's own choice ([`with_ridden_rims`],
/// [`with_clipped_rims`]), and with none made it rides (default on).
pub(super) fn ride_on() -> bool {
    switch_on() && RIDE.with(|cell| cell.get()).unwrap_or(true)
}

/// `BREP_FILLET_RIDE` (default on), or a test's forced reading of it.
fn switch_on() -> bool {
    crate::switch!("BREP_FILLET_RIDE", true)
}

/// The ridden round of `edge_id` alone, after the plain round refused it:
/// through the exact cutter, where [`ridden_profile`] takes the clip's place,
/// when the edge's fill would be clipped by its floor's outline. `None` when it
/// is not that edge or the body does not validate.
pub(super) fn build(solid: &BrepSolid, edge_id: u64, radius: f64, name: Option<&str>) -> Option<BrepSolid> {
    struct Restore(bool, bool);
    impl Drop for Restore {
        fn drop(&mut self) {
            NARROW.with(|cell| cell.set(self.0));
            RODE.with(|cell| cell.set(self.1));
        }
    }
    let _restore = Restore(NARROW.with(|cell| cell.replace(true)), RODE.with(|cell| cell.replace(false)));
    super::analyze::concave_clip_face(solid, edge_id, radius)?;
    let built = super::tool::fillet_or_chamfer(solid, edge_id, radius, false, name, super::tool::ToolEnds::default(), super::tool::Lane::CutterFirst).ok()?;
    // Only the ridden section answers here: a clip (or any other round) the
    // exact tool made instead is left to the plain round, as before.
    if !RODE.with(|cell| cell.get()) {
        return None;
    }
    built.validate().is_empty().then_some(built)
}

/// The convex ride of `edge_id` alone ([`convex_on`]): through the exact
/// cutter with the ridden section, when [`convex_site`] finds the short
/// support it rides past. `None` when it is not that edge or the body does
/// not validate. Asked before the periodic re-seam, whose stop (a turned
/// boss's seam vertex inside the round's reach) would end the round first.
pub(super) fn build_convex(solid: &BrepSolid, edge_id: u64, radius: f64, name: Option<&str>) -> Option<BrepSolid> {
    struct Restore(bool, bool, Option<(u64, u64)>);
    impl Drop for Restore {
        fn drop(&mut self) {
            NARROW.with(|cell| cell.set(self.0));
            RODE.with(|cell| cell.set(self.1));
            CONVEX.with(|cell| cell.set(self.2));
        }
    }
    // A short support is narrower than the direction probe's step: it is
    // probed closer for the site's own read too, as for the build.
    let _restore = Restore(NARROW.with(|cell| cell.replace(true)), RODE.with(|cell| cell.replace(false)), CONVEX.with(|cell| cell.get()));
    let ledge = convex_site(solid, edge_id, radius)?;
    CONVEX.with(|cell| cell.set(Some((edge_id, ledge))));
    let built = super::tool::fillet_or_chamfer(solid, edge_id, radius, false, name, super::tool::ToolEnds::default(), super::tool::Lane::CutterFirst).ok()?;
    if !RODE.with(|cell| cell.get()) {
        return None;
    }
    built.validate().is_empty().then_some(built)
}

/// Stations read along the edge (fractions of its parameter range).
const STATIONS: usize = 9;

/// The ridden section of `edge_id` at `cross.start`, in the cutter's curve
/// order (the first face's leg from the corner, the ball's arc, the second
/// face's leg back), when `ledge` is the floor the clip would cut by and the
/// ride is exact (module docs). `None` otherwise.
pub(super) fn ridden_profile(solid: &BrepSolid, edge_id: u64, cross: &EdgeCross, radius: f64, ledge: u64) -> Option<Vec<NurbsCurve>> {
    ridden_profile_in(solid, edge_id, cross, radius, ledge, false)
}

/// [`ridden_profile`] for the convex ride ([`convex_on`]): the short support
/// may be any face straight along the section (a boss's side), its far edge
/// read by [`convex_rim`].
pub(super) fn convex_profile(solid: &BrepSolid, edge_id: u64, cross: &EdgeCross, radius: f64, ledge: u64) -> Option<Vec<NurbsCurve>> {
    ridden_profile_in(solid, edge_id, cross, radius, ledge, true)
}

fn ridden_profile_in(solid: &BrepSolid, edge_id: u64, cross: &EdgeCross, radius: f64, ledge: u64, convex: bool) -> Option<Vec<NurbsCurve>> {
    let (edge, faces) = super::analyze::edge_and_faces(solid, edge_id).ok()?;
    let [first, second] = faces.as_slice() else {
        return None;
    };
    let ledge_first = if first.id == ledge {
        true
    } else if second.id == ledge {
        false
    } else {
        return None;
    };
    let wall = if ledge_first { *second } else { *first };
    let ledge_face = if ledge_first { *first } else { *second };
    let (u0, w0) = if ledge_first { (cross.into_first, cross.into_second) } else { (cross.into_second, cross.into_first) };
    let theta = u0.dot(w0).clamp(-1.0, 1.0).acos();
    if !(1e-6..std::f64::consts::PI - 1e-6).contains(&theta) {
        return None;
    }
    let reach = radius / (theta * 0.5).tan();
    let tol = 10.0 * crate::KernelTolerances::for_solid(solid, 1e-7).model;
    let region = super::analyze::PlanarRegion::of(solid, ledge_face);
    if region.is_none() && !convex {
        return None;
    }
    // The section frame at a point of the edge: `u` into the floor, `w` up the wall.
    let frame = |point: Vec3| -> Option<(Vec3, Vec3)> {
        match &cross.path {
            EdgePath::Straight { .. } => Some((u0, w0)),
            EdgePath::Circular { center, axis, .. } => {
                let radial = |p: Vec3| {
                    let d = p.sub(*center);
                    d.sub(axis.scale(d.dot(*axis)))
                };
                let (a, b) = (radial(cross.start).normalized().ok()?, radial(point).normalized().ok()?);
                let angle = a.cross(b).dot(*axis).atan2(a.dot(b));
                let turn = |v: Vec3| {
                    let along = axis.scale(v.dot(*axis));
                    let flat = v.sub(along);
                    along.add(flat.scale(angle.cos())).add(axis.cross(flat).scale(angle.sin()))
                };
                Some((turn(u0), turn(w0)))
            }
        }
    };
    let mut ride: Option<f64> = None;
    for step in 0..STATIONS {
        let fraction = (step as f64 + 0.5) / STATIONS as f64;
        let point = edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * fraction).ok()?;
        let (u, w) = frame(point)?;
        let g = match &region {
            Some(region) => {
                let far = point.add(u.scale(2.0 * reach + radius));
                let crossed = region.first_crossing(point, far, edge_id)?;
                let border = solid.edges.iter().find(|e| e.id == crossed)?;
                rim_distance(border, point, u, &cross.path, tol)?
            }
            None => convex_rim(solid, ledge_face, edge_id, point, u, &cross.path, reach, tol)?.1,
        };
        if !(g > tol && g < reach - tol) {
            return None;
        }
        match ride {
            None => ride = Some(g),
            Some(seen) if (seen - g).abs() <= tol => {}
            Some(_) => return None,
        }
        // The wall straight along `w` from the corner up past where the ball touches it.
        let s = wall_contact(u, w, radius, g)?;
        for k in 1..=4 {
            let probe = point.add(w.scale(s * k as f64 / 4.0));
            let uv = crate::project_point_to_surface(&wall.surface, probe).ok()?;
            if wall.surface.evaluate(uv.u, uv.v).ok()?.sub(probe).length() > tol {
                return None;
            }
        }
        let top = wall
            .loops
            .iter()
            .flat_map(|l| &l.coedges)
            .filter_map(|c| solid.edges.iter().find(|e| e.id == c.edge_id))
            .flat_map(|e| (0..=16).filter_map(move |k| e.curve.evaluate(e.t0 + (e.t1 - e.t0) * k as f64 / 16.0).ok()))
            .map(|p| p.sub(point).dot(w))
            .fold(f64::NEG_INFINITY, f64::max);
        if top < s - tol {
            return None;
        }
    }
    let g = ride?;
    let corner = cross.start;
    let s = wall_contact(u0, w0, radius, g)?;
    let n_w = u0.sub(w0.scale(u0.dot(w0))).normalized().ok()?;
    let centre = corner.add(w0.scale(s)).add(n_w.scale(radius));
    let rim = corner.add(u0.scale(g));
    let touch = corner.add(w0.scale(s));
    let arc = |from: Vec3, to: Vec3| -> Option<NurbsCurve> {
        let x = from.sub(centre).scale(1.0 / radius);
        let y_raw = to.sub(centre).scale(1.0 / radius);
        let phi = x.dot(y_raw).clamp(-1.0, 1.0).acos();
        let y = y_raw.sub(x.scale(x.dot(y_raw))).normalized().ok()?;
        crate::make_arc(centre, x, y, radius, 0.0, phi).ok()
    };
    let line = |from: Vec3, to: Vec3| crate::make_line(from, to).ok();
    Some(if ledge_first {
        vec![line(corner, rim)?, arc(rim, touch)?, line(touch, corner)?]
    } else {
        vec![line(corner, touch)?, arc(touch, rim)?, line(rim, corner)?]
    })
}

/// How far up the wall (along `w`) the ball of radius `r` resting on the wall
/// and on the rim `g` out along `u` touches it: the larger root of
/// `|s·w + r·n − g·u| = r`, `n` the wall's normal toward the floor.
fn wall_contact(u: Vec3, w: Vec3, r: f64, g: f64) -> Option<f64> {
    let n = u.sub(w.scale(u.dot(w))).normalized().ok()?;
    let v = n.scale(r).sub(u.scale(g));
    let b = w.dot(v);
    let disc = b * b - (v.dot(v) - r * r);
    (disc >= 0.0).then(|| -b + disc.sqrt()).filter(|s| *s > 0.0)
}

/// The distance along `u` from `point` to the rim `border`, when `border` is a
/// straight line parallel to a straight path or a circle coaxial with a
/// circular one (sampled to `tol`). `None` for any other rim.
fn rim_distance(border: &EdgeRecord, point: Vec3, u: Vec3, path: &EdgePath, tol: f64) -> Option<f64> {
    let samples: Vec<Vec3> = (0..=8).filter_map(|k| border.curve.evaluate(border.t0 + (border.t1 - border.t0) * k as f64 / 8.0).ok()).collect();
    if samples.len() != 9 {
        return None;
    }
    match path {
        EdgePath::Straight { direction, .. } => {
            let (a, b) = (samples[0], samples[8]);
            let along = b.sub(a).normalized().ok()?;
            if along.cross(*direction).length() > 1e-9 {
                return None;
            }
            if samples.iter().any(|p| p.sub(a).sub(along.scale(p.sub(a).dot(along))).length() > tol) {
                return None;
            }
            // The rim line's foot from `point`, read along `u`.
            let offset = a.sub(point);
            let across = offset.sub(along.scale(offset.dot(along)));
            let g = across.dot(u);
            (across.sub(u.scale(g)).length() <= tol).then_some(g)
        }
        EdgePath::Circular { center, axis, .. } => {
            let polar = |p: Vec3| {
                let d = p.sub(*center);
                let height = d.dot(*axis);
                (d.sub(axis.scale(height)).length(), height)
            };
            let (rho, height) = polar(samples[0]);
            if samples.iter().any(|p| {
                let (r, h) = polar(*p);
                (r - rho).abs() > tol || (h - height).abs() > tol
            }) {
                return None;
            }
            let (rho_edge, height_edge) = polar(point);
            if (height - height_edge).abs() > tol {
                return None;
            }
            let outward = point.sub(*center);
            let outward = outward.sub(axis.scale(outward.dot(*axis))).normalized().ok()?;
            let sign = u.dot(outward);
            if sign.abs() < 1.0 - 1e-9 {
                return None;
            }
            Some((rho - rho_edge) * sign.signum())
        }
    }
}

/// The far edge of the convex ride's short support `face` (not a plane) from
/// `point` along `u`: its nearest boundary edge whose distance along `u`
/// [`coaxial_distance`] reads (a circle coaxial with a circular edge, at any
/// offset in the meridian), within `reach`, with the face straight along `u`
/// from `point` to it. `(edge, distance)`; `None` for any other face.
#[allow(clippy::too_many_arguments)]
fn convex_rim(solid: &BrepSolid, face: &FaceRecord, edge_id: u64, point: Vec3, u: Vec3, path: &EdgePath, reach: f64, tol: f64) -> Option<(u64, f64)> {
    let (rim, g) = face
        .loops
        .iter()
        .flat_map(|l| &l.coedges)
        .filter(|c| c.edge_id != edge_id)
        .filter_map(|c| solid.edges.iter().find(|e| e.id == c.edge_id))
        .filter_map(|e| coaxial_distance(e, point, u, path, tol).filter(|g| *g > tol && *g < reach + tol).map(|g| (e.id, g)))
        .min_by(|a, b| a.1.total_cmp(&b.1))?;
    for k in 1..=4 {
        let probe = point.add(u.scale(g * k as f64 / 4.0));
        let uv = crate::project_point_to_surface(&face.surface, probe).ok()?;
        if face.surface.evaluate(uv.u, uv.v).ok()?.sub(probe).length() > tol {
            return None;
        }
    }
    Some((rim, g))
}

/// [`rim_distance`], with a circular edge's rim read at any offset in its
/// meridian along `u` (a boss's foot below its top rim), not only radially.
fn coaxial_distance(border: &EdgeRecord, point: Vec3, u: Vec3, path: &EdgePath, tol: f64) -> Option<f64> {
    let EdgePath::Circular { center, axis, .. } = path else {
        return rim_distance(border, point, u, path, tol);
    };
    let polar = |p: Vec3| {
        let d = p.sub(*center);
        let height = d.dot(*axis);
        (d.sub(axis.scale(height)).length(), height)
    };
    let samples: Vec<(f64, f64)> = (0..=8).filter_map(|k| border.curve.evaluate(border.t0 + (border.t1 - border.t0) * k as f64 / 8.0).ok()).map(polar).collect();
    let &[(rho, height), ..] = samples.as_slice() else {
        return None;
    };
    if samples.len() != 9 || samples.iter().any(|(r, h)| (r - rho).abs() > tol || (h - height).abs() > tol) {
        return None;
    }
    let (rho_edge, height_edge) = polar(point);
    let outward = point.sub(*center);
    let outward = outward.sub(axis.scale(outward.dot(*axis))).normalized().ok()?;
    let (ur, ua) = (u.dot(outward), u.dot(*axis));
    if (ur * ur + ua * ua - 1.0).abs() > 1e-9 {
        return None;
    }
    let (dr, da) = (rho - rho_edge, height - height_edge);
    let g = dr * ur + da * ua;
    ((dr - g * ur).hypot(da - g * ua) <= tol).then_some(g)
}
