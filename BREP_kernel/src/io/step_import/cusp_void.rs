//! Two shells can meet at a cusp without crossing. Certify the point contact
//! from the one-sided control hulls of the incident faces.
use super::*;

pub(super) fn cusp_void_enabled() -> bool {
    crate::switch!("BREP_STEP_CUSP_VOID", true)
}

fn cusp_axis(surface: &NurbsSurface, point: Vec3, band: f64) -> Option<Vec3> {
    let net = &surface.control_points;
    for along_u in [true, false] {
        let (ribbons, poles) = if along_u { (net.len(), net.first()?.len()) } else { (net.first()?.len(), net.len()) };
        if ribbons < 3 || poles < 2 {
            continue;
        }
        let control = |ribbon: usize, pole: usize| {
            if along_u { net[ribbon][pole] } else { net[pole][ribbon] }
        };
        for (end, adjacent) in [(0, 1), (ribbons - 1, ribbons - 2)] {
            let next = control(adjacent, 0).point().ok()?;
            if next.sub(point).length() <= band
                || !(0..poles).all(|pole| {
                    control(end, pole).point().is_ok_and(|p| p.sub(point).length() <= band)
                        && control(adjacent, pole).point().is_ok_and(|p| p.sub(next).length() <= band)
                })
            {
                continue;
            }
            let axis = next.sub(point).normalized().ok()?;
            if net.iter().flatten().all(|p| p.point().is_ok_and(|p| {
                let offset = p.sub(point);
                offset.dot(axis) >= -band - 64.0 * f64::EPSILON * offset.length()
            })) {
                return Some(axis);
            }
        }
    }
    None
}

fn contact_band(point: Vec3) -> f64 {
    64.0 * f64::EPSILON * point.length().max(1.0)
}

fn shell_cusp_axis(
    shell: &ShellRecord,
    point: Vec3,
    edges: &HashMap<u64, &EdgeRecord>,
    vertices: &HashMap<u64, Vec3>,
    band: f64,
) -> Option<Vec3> {
    let mut axis: Option<Vec3> = None;
    for face in &shell.faces {
        let incident = face.loops.iter().flat_map(|loop_record| &loop_record.coedges)
            .filter_map(|coedge| edges.get(&coedge.edge_id))
            .flat_map(|edge| [edge.start_vertex_id, edge.end_vertex_id])
            .filter_map(|id| vertices.get(&id))
            .any(|vertex| vertex.sub(point).length() <= band);
        if incident {
            let next = cusp_axis(&face.surface, point, band)?;
            if axis.is_some_and(|axis| axis.sub(next).length() > 1e-9) {
                return None;
            }
            axis = Some(next);
        }
    }
    axis
}

pub(super) fn opposing_shell_cusps(
    outer: &ShellRecord,
    inner: &ShellRecord,
    point: Vec3,
    edges: &HashMap<u64, &EdgeRecord>,
    vertices: &HashMap<u64, Vec3>,
) -> bool {
    let band = contact_band(point);
    let Some(inside) = shell_cusp_axis(inner, point, edges, vertices, band) else {
        return false;
    };
    shell_cusp_axis(outer, point, edges, vertices, band)
        .is_some_and(|outside| inside.add(outside).length() <= 1e-9)
}

pub(super) fn void_volume_floor(points: impl Iterator<Item = Vec3>, face_count: usize) -> f64 {
    let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    let mut coordinate_scale: f64 = 0.0;
    let mut points = points.peekable();
    let has_points = points.peek().is_some();
    for point in points {
        lo = Vec3::new(lo.x.min(point.x), lo.y.min(point.y), lo.z.min(point.z));
        hi = Vec3::new(hi.x.max(point.x), hi.y.max(point.y), hi.z.max(point.z));
        coordinate_scale = coordinate_scale.max(point.x.abs()).max(point.y.abs()).max(point.z.abs());
    }
    let extent = if has_points { hi.sub(lo).length() } else { 0.0 };
    256.0 * f64::EPSILON * face_count.max(1) as f64 * coordinate_scale.max(extent) * extent * extent
}

/// For a cusp void the volume integral is local to the cavity. Its roundoff
/// allowance follows its own extent and coordinates. Leave uncertified small
/// shells to the existing check.
pub(crate) fn cusp_void_volume_floor(
    solid: &BrepSolid,
    inner: &ShellRecord,
    exterior: Option<&ShellRecord>,
) -> Option<f64> {
    if !cusp_void_enabled() {
        return None;
    }
    let edges: HashMap<_, _> = solid.edges.iter().map(|edge| (edge.id, edge)).collect();
    let vertices: HashMap<_, _> = solid.vertices.iter().map(|vertex| (vertex.id, vertex.point)).collect();
    let ids: HashSet<_> = inner.faces.iter()
        .flat_map(|face| &face.loops)
        .flat_map(|loop_record| &loop_record.coedges)
        .filter_map(|coedge| edges.get(&coedge.edge_id))
        .flat_map(|edge| [edge.start_vertex_id, edge.end_vertex_id])
        .collect();
    let touches = |outer| ids.iter()
        .filter_map(|id| vertices.get(id))
        .any(|point| opposing_shell_cusps(outer, inner, *point, &edges, &vertices));
    let certified = match exterior {
        Some(outer) => touches(outer),
        None => solid.shells.iter().filter(|outer| outer.id != inner.id).any(|outer| {
            touches(outer) && crate::mass_properties::shell_signed_volume(outer).is_ok_and(|volume| volume > 0.0)
        }),
    };
    certified.then(|| void_volume_floor(ids.iter().filter_map(|id| vertices.get(id).copied()), inner.faces.len()))
}
