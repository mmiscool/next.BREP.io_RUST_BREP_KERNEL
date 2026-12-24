//! A fitted slab has the scale of the mark, even on a very large carrier.
use crate::{BrepSolid, FaceRecord};
use brep_topology::Resolution;

fn enabled() -> bool {
    crate::switch!("BREP_EMBOSS_REGION_SNAP", true)
}

/// Rule A. Sample the bounded 3D edges of this region, including the
/// endpoints. Neither the carrier nor the rest of the split solid sets r.
pub(super) fn base_band(region: &FaceRecord, split: &BrepSolid) -> Option<f64> {
    if !enabled() {
        return None;
    }
    let mut points = Vec::new();
    for coedge in region.loops.iter().flat_map(|ring| &ring.coedges) {
        let edge = split.edges.iter().find(|edge| edge.id == coedge.edge_id)?;
        for i in 0..=16 {
            let t = if i == 16 { edge.t1 } else { edge.t0 + (edge.t1 - edge.t0) * i as f64 / 16.0 };
            points.push(edge.curve.evaluate(t).ok()?);
        }
    }
    Resolution::of_points(points).map(|res| res.r)
}

/// Keep the direction and nonzero checks. Only a change small enough to
/// trip the old guard needs a local volume measurement. Use the slabs
/// before joining, so the subtraction of two large volumes sets no scale.
pub(super) fn too_small(before: f64, after: f64, slabs: &[(&str, BrepSolid, u64)]) -> bool {
    let delta = (after - before).abs();
    let small = delta <= 1e-12 * before.abs();
    if !small || delta == 0.0 || !enabled() {
        return small;
    }
    let mut volume = 0.0;
    for (_, slab, _) in slabs {
        let Ok(mass) = brep_topology::solid_mass_properties(slab) else { return true };
        volume += mass.volume.abs();
    }
    !(volume > 0.0 && delta > 1e-12 * volume)
}
