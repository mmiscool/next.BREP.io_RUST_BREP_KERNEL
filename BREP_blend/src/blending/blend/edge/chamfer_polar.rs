//! A sphere and a cylinder can have a perfectly regular section at
//! a chart pole. Keep both distances and the edge and face identities
//! while retrying the section on the same sphere with a new polar axis.
use super::*;

pub(super) fn retry(
    solid: &BrepSolid,
    edge_id: u64,
    build: impl FnOnce(&BrepSolid) -> Result<BrepSolid, KernelRefusal>,
) -> Option<BrepSolid> {
    let (first, index, _) = locate_mate(solid, edge_id, None).ok()?;
    let (second, _, _) = locate_mate(solid, edge_id, Some((first.id, index))).ok()?;
    let changed = sphere_rechart::away_from_cylinder(solid, first, second)?;
    if crate::debug_flag!("BREP_DEBUG_CHAMFER_POLAR_RAIL") {
        eprintln!("chamfer polar rail: retrying a chord on a different chart");
    }
    let body = build(&changed).map_err(|error| {
        if crate::debug_flag!("BREP_DEBUG_CHAMFER_POLAR_RAIL") {
            eprintln!("chamfer polar rail: {error}");
        }
    }).ok()?;
    body.validate().is_empty().then_some(body)
}
