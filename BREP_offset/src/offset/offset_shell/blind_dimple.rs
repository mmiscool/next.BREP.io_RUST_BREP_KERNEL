//! A convex polyhedron with one blind cylindrical bore. When d exceeds
//! the radius, the wall fills the hole up to its mouth. A floor deeper
//! than d cannot reach above it. Grow the unperforated body once and
//! use the ordinary rim carve, including its clearance checks.
use super::*;

pub(super) fn blind_wall(source: &BrepSolid) -> Option<&FaceRecord> {
    let [shell] = source.shells.as_slice() else {
        return None;
    };
    if source.genus != 0 || shell.faces.iter().filter(|f| f.loops.len() == 2).count() != 1 {
        return None;
    }
    let mut curved = shell
        .faces
        .iter()
        .filter(|f| !matches!(f.surface.analytic(), Some(AnalyticSurface::Plane { .. })));
    let wall = curved.next()?;
    if curved.next().is_some()
        || wall.loops.len() != 1
        || !matches!(wall.surface.analytic(), Some(AnalyticSurface::RuledRevolution {rho0,rho1,..}) if rho0 == rho1)
    {
        return None;
    }
    Some(wall)
}

pub(crate) fn grow_blind_bore(source: &BrepSolid, d: f64) -> Option<BrepSolid> {
    let wall = blind_wall(source)?;
    if !(cylinder_of(&wall.surface)?.2 < d) {
        return None;
    }
    let scale = crate::solid_scale(source);
    let found = bores(source, scale, |r| r < d && r > 1e-5 * scale);
    let [bore] = found.as_slice() else {
        return None;
    };
    let depth = bore.span[1] - bore.span[0];
    if bore.open[0] == bore.open[1] || !(depth > d && bore.faces == [wall.id]) {
        return None;
    }

    let (filled, _, _) = fill(source, wall, bore.axis)?;
    if !volume_agrees(source, &filled, bore.radius, depth)? {
        return None;
    }
    let (parallel, _) =
        crate::blend::convex_parallel::convex_polyhedron_parallel(&filled, d).ok()??;
    carve_bore_dimples(source, &parallel, d)
}

/// Rounded shoulders can approach the cylinder enclosing the dimple
/// without ever intruding into the void. Close a single blind hole and
/// let pipe_parallel certify the remaining convex body, preserving even
/// short tangent joins. Its planar mouth is then a supporting plane.
/// Above the open disc the closest material is the rim: everything
/// outside the cylinder is no closer horizontally and lies at or below
/// the plane. The whole cylinder down to the floor was removed, and
/// the floor is deeper than the growth. A single rim carve is exact.
pub(crate) fn grow_rounded_bore(source: &BrepSolid, d: f64) -> Option<BrepSolid> {
    let [shell] = source.shells.as_slice() else {
        return None;
    };
    if source.genus != 0 || !shell.faces.iter().any(|f| f.loops.len() == 2) {
        return None;
    }
    // Require one concave, full cylindrical wall. Leave polyhedra and
    // through holes to their existing paths.
    let mut walls = shell.faces.iter().filter(|f| {
        matches!(f.surface.analytic(), Some(AnalyticSurface::RuledRevolution { rho0, rho1, height, .. })
            if rho0 == rho1 && *rho0 < d && f.same_sense != (*height > 0.))
    });
    let wall = walls.next()?;
    if walls.next().is_some()
        || wall.loops.len() != 1
        || !shell.faces.iter().any(|f| {
            f.id != wall.id && !matches!(f.surface.analytic(), Some(AnalyticSurface::Plane { .. }))
        })
    {
        return None;
    }
    let scale = crate::solid_scale(source);
    let found = bores(source, scale, |r| r < d && r > 1e-5 * scale);
    let [bore] = found.as_slice() else {
        return None;
    };
    let depth = bore.span[1] - bore.span[0];
    if bore.open[0] == bore.open[1] || !(depth > d && bore.faces == [wall.id]) {
        return None;
    }
    let (filled, _, _) = fill_wall(source, wall, bore.axis, true)?;
    if !volume_agrees(source, &filled, bore.radius, depth)? {
        return None;
    }
    let grown = super::super::pipe_parallel::pipe_parallel(&filled, d)?.solid;
    let end = usize::from(bore.open[1]);
    let centre = bore.origin.add(bore.axis.scale(bore.span[end]));
    let out = if end == 1 {
        bore.axis
    } else {
        bore.axis.scale(-1.)
    };
    let void = dimple(centre, out, bore.radius, d).ok()?;
    let carved = boolean_operation(
        &grown,
        &void,
        BooleanOperation::Subtract,
        &BooleanOptions::default(),
    )
    .ok()?;
    carved.validate().is_empty().then_some(carved)
}

pub(super) fn fill(
    source: &BrepSolid,
    wall: &FaceRecord,
    axis: Vec3,
) -> Option<(BrepSolid, u64, u64)> {
    fill_wall(source, wall, axis, false)
}

fn fill_wall(
    source: &BrepSolid,
    wall: &FaceRecord,
    axis: Vec3,
    rounded: bool,
) -> Option<(BrepSolid, u64, u64)> {
    plug(source, wall, axis, rounded, false)
}

/// Remove both circular wires of one complete cylindrical wall. A blind
/// bore loses its single-loop floor. A through bore loses only the inner
/// wires of its two caps, and hence one handle.
pub(super) fn plug(
    source: &BrepSolid,
    wall: &FaceRecord,
    axis: Vec3,
    rounded: bool,
    through: bool,
) -> Option<(BrepSolid, u64, u64)> {
    let edges = face_edges(source, wall);
    let on_wall = |lp: &crate::topology::LoopRecord| {
        lp.coedges.len() == 1
            && edges
                .iter()
                .any(|e| e.id == lp.coedges[0].edge_id && e.start_vertex_id == e.end_vertex_id)
    };
    let mut filled = source.clone();
    let mut floor = None;
    let mut mouth = None;
    for face in &mut filled.shells[0].faces {
        if face.id == wall.id {
            continue;
        }
        if rounded && matches!(face.loops.as_slice(), [lp] if !on_wall(lp)) {
            continue;
        }
        let AnalyticSurface::Plane { u_dir, v_dir, .. } = face.surface.analytic()? else {
            return None;
        };
        let normal = u_dir.cross(*v_dir).normalized().ok()?;
        match face.loops.as_slice() {
            [lp] if !on_wall(lp) => continue,
            [lp] if !through && on_wall(lp) && floor.is_none() => floor = Some(face.id),
            [a, b] if on_wall(a) != on_wall(b) && mouth.is_none() => {
                mouth = Some(face.id);
                face.loops.retain(|lp| !on_wall(lp));
            }
            [a, b] if through && on_wall(a) != on_wall(b) && floor.is_none() => {
                floor = Some(face.id);
                face.loops.retain(|lp| !on_wall(lp));
            }
            _ => return None,
        }
        if !(normal.cross(axis).length() < 1e-10) {
            return None;
        }
    }
    let floor = floor?;
    let mouth = mouth?;
    filled.shells[0]
        .faces
        .retain(|f| f.id != wall.id && (through || f.id != floor));
    if through {
        filled.genus = 0;
    }
    filled.edges.retain(|e| !edges.iter().any(|w| w.id == e.id));
    filled.vertices.retain(|v| {
        !edges
            .iter()
            .any(|e| e.start_vertex_id == v.id || e.end_vertex_id == v.id)
    });
    if !rounded
        && filled
            .edges
            .iter()
            .any(|e| e.curve.degree != 1 || e.curve.control_points.len() != 2)
        || !filled.validate().is_empty()
    {
        return None;
    }
    Some((filled, mouth, floor))
}

pub(super) fn volume_agrees(
    source: &BrepSolid,
    filled: &BrepSolid,
    radius: f64,
    depth: f64,
) -> Option<bool> {
    let volume = |s: &BrepSolid| Some(crate::solid_mass_properties(s).ok()?.volume);
    let base = volume(filled)?;
    Some((base - volume(source)? - PI * radius.powi(2) * depth).abs() < 1e-10 * base)
}

