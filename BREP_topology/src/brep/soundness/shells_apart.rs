//! A body of several shells, read one shell at a time
//! (`BREP_SOUNDNESS_SHELLS_APART`, default off).
//!
//! The other certificates read the body whole, so a box with a turned void is
//! none of theirs although the box is one's and the void is another's. Here:
//! - every weight is positive, so each face lies in the box of its controls,
//!   and no box of one shell comes within the margin of a box of another. No
//!   two faces of different shells then meet. The margin is at least the
//!   body's resolution and the scan's own bands, so shells that touch, or
//!   nearly do, are left to the scan;
//! - a shell that, read alone under the whole body's options, is certified by
//!   the certificates of `solid_self_intersections` has no crossing and no fold
//!   of its own.
//! A crossing or a fold is between faces of one shell or of two, so any there
//! is lies in the shells no certificate reads, and the scan is given those
//! alone. With every shell certified there is nothing to scan. That a shell is
//! CLOSED is neither used nor shown. Shells not apart, or none of them
//! certified, leave the whole body to the scan.
use super::*;

/// Why a body was left to the full scan.
pub type Decline = &'static str;

/// The report of a body whose shells are apart and of which some are certified;
/// `None` leaves the whole body to the scan.
pub(super) fn read(
    solid: &BrepSolid,
    options: SelfIntersectionOptions,
    scan: impl FnOnce(&BrepSolid) -> Result<SelfIntersectionReport, String>,
) -> Option<SelfIntersectionReport> {
    if solid.shells.len() < 2 || !crate::switch!("BREP_SOUNDNESS_SHELLS_APART", true) {
        return None;
    }
    match uncertified(solid, options) {
        Ok(None) => Some(SelfIntersectionReport { certificate: Some("shells_apart"), ..empty_intersection_report(options) }),
        // A scan cut short or failed on the part says nothing the whole body's would not.
        Ok(Some(rest)) => scan(&rest).ok().filter(|report| !report.truncated),
        Err(reason) => {
            if brep_geometry::env_read::var_os("BREP_DEBUG_SHELLS_APART").is_some() {
                eprintln!("soundness.shells_apart decline: {reason}");
            }
            None
        }
    }
}

/// The boxes of a shell's faces' controls, or `None` where a weight or a
/// coordinate does not bound its face.
fn boxes(shell: &crate::topology::ShellRecord) -> Option<Vec<Aabb>> {
    shell
        .faces
        .iter()
        .map(|face| {
            let mut bounds = Aabb::empty();
            for control in face.surface.control_points.iter().flatten() {
                let point = control.point().ok()?;
                if !(control.w > 0.0 && control.w.is_finite() && point.length().is_finite()) {
                    return None;
                }
                bounds.include_point(point);
            }
            Some(bounds)
        })
        .collect()
}

/// `shells` as a body of their own, with the edges and vertices they use.
fn alone(solid: &BrepSolid, shells: Vec<crate::topology::ShellRecord>) -> BrepSolid {
    let used: HashSet<u64> = shells.iter().flat_map(|shell| &shell.faces).flat_map(|face| &face.loops).flat_map(|ring| &ring.coedges).map(|coedge| coedge.edge_id).collect();
    let edges: Vec<_> = solid.edges.iter().filter(|edge| used.contains(&edge.id)).cloned().collect();
    let ends: HashSet<u64> = edges.iter().flat_map(|edge| [edge.start_vertex_id, edge.end_vertex_id]).collect();
    BrepSolid {
        mass_properties_cache: Default::default(),
        cells: Default::default(),
        id: solid.id,
        vertices: solid.vertices.iter().filter(|vertex| ends.contains(&vertex.id)).cloned().collect(),
        edges,
        shells,
        genus: 0,
        kind: solid.kind,
    }
}

/// Whether one of the certificates `solid_self_intersections` asks reads `shell`.
fn certified(shell: &BrepSolid, options: SelfIntersectionOptions) -> bool {
    analytic_body::enabled() && analytic_body::certifies(shell, options)
        || coaxial_revolution::certifies(shell, options)
        || tube_grid::enabled() && tube_grid::certifies(shell, options)
        || blend_patch::enabled() && blend_patch::certifies(shell, options)
        || torus_face::certifies(shell).is_some()
        || disjoint_balls::certifies(shell, options)
        || sphere_certificate::enabled() && sphere_certificate::certifies(shell, options)
}

/// The shells no certificate reads, as a body of their own (`None` where every
/// shell is certified), of a body in the class the module documents; else the
/// first reason it is not.
pub fn uncertified(solid: &BrepSolid, options: SelfIntersectionOptions) -> Result<Option<BrepSolid>, Decline> {
    if solid.shells.len() < 2 || solid.shells.iter().any(|shell| shell.faces.is_empty()) {
        return Err("not several shells");
    }
    let r = crate::resolution::Resolution::of(&[solid]).ok_or("no size")?.r;
    let margin = [options.straddle_band, options.weld, options.min_crossing_length].into_iter().fold(r, f64::max);
    if !(margin > 0.0 && margin.is_finite()) {
        return Err("no margin");
    }
    let boxes: Vec<Vec<Aabb>> = solid.shells.iter().map(boxes).collect::<Option<_>>().ok_or("a face its controls do not bound")?;
    for (at, first) in boxes.iter().enumerate() {
        for second in &boxes[at + 1..] {
            if first.iter().any(|a| second.iter().any(|b| !(a.separation(*b) > margin))) {
                return Err("two shells are not apart");
            }
        }
    }
    let rest: Vec<_> = solid.shells.iter().filter(|shell| !certified(&alone(solid, vec![(*shell).clone()]), options)).cloned().collect();
    match rest.len() {
        0 => Ok(None),
        left if left == solid.shells.len() => Err("no shell has a certificate of its own"),
        _ => Ok(Some(alone(solid, rest))),
    }
}
