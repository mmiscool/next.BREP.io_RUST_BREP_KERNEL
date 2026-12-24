//! A later component can cut away a pick that an earlier component left
//! sharp. The final material test would then count both walls. Look for the
//! original edge on both original supports before handing the body on.
use super::{resolve_edge_by_point, walls_missing, BrepSolid, KernelRefusal, KernelStage, Vec3};
use crate::fillet::analyze::edge_and_faces;
use brep_boolean::{face_merge::same_surface, imprint::support::curves_bitwise_equal};

fn retained(before: &BrepSolid, after: &BrepSolid, pick: Vec3) -> bool {
    let Ok(id) = resolve_edge_by_point(before, pick) else { return false };
    let Ok((source, faces)) = edge_and_faces(before, id) else { return false };
    let [a, b] = faces.as_slice() else { return false };
    // Sewing can renumber every face and edge. Compare the finite curve
    // and both carrier nets exactly, independent of incidence order.
    after.edges.iter().any(|edge| {
        if edge.degenerate || edge.t0 != source.t0 || edge.t1 != source.t1
            || !curves_bitwise_equal(&source.curve, &edge.curve)
        {
            return false;
        }
        let Ok((_, mates)) = edge_and_faces(after, edge.id) else { return false };
        let [x, y] = mates.as_slice() else { return false };
        (same_surface(&a.surface, &x.surface, 0.) && same_surface(&b.surface, &y.surface, 0.))
            || (same_surface(&a.surface, &y.surface, 0.) && same_surface(&b.surface, &x.surface, 0.))
    })
}

pub(super) fn check(
    before: &BrepSolid,
    after: &BrepSolid,
    points: &[Vec3],
    radius: f64,
) -> Result<(), KernelRefusal> {
    let suspects: Vec<_> = (0..points.len()).filter(|&i| retained(before, after, points[i])).collect();
    if suspects.is_empty() {
        return Ok(());
    }
    // Use the same visibility and material test as the complete selection.
    // An inconclusive read leaves the existing final check in charge.
    if let Ok(missing) = walls_missing(before, after, points, &suspects, radius, false, "fillet_edges") {
        if let Some(&i) = missing.first() {
            let p = points[i];
            if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                eprintln!("fillet.component_wall retained {p:?} radius={radius}");
            }
            return Err(KernelRefusal::ill_posed(
                KernelStage::Select,
                "incomplete_selection",
                format!(
                    "fillet_edges: a disconnected component left the picked edge at ({:.6}, {:.6}, {:.6}) without a blend wall",
                    p.x, p.y, p.z
                ),
            ));
        }
    }
    Ok(())
}
