//! Connected components are normally found from curve ends. On an imported
//! solid, one of the curves can stop short of its own vertex. Separating
//! that edge from the other two grows all three walls but loses their joint.
//! Keep a complete star together and require the network to close it.

use super::*;
use std::cell::Cell;

const MISSING: &str = "fillet_corner_patch_missing";

pub(super) fn missing_patch(error: &KernelRefusal) -> bool {
    matches!(&error.class, RefusalClass::UnsupportedGeometry { what } if what == MISSING)
}

pub(super) struct Star {
    vertex: u64,
    selected: Vec<usize>,
}

pub(super) fn required(
    solid: &BrepSolid,
    ids: &[u64],
    ends: &[(Vec3, Vec3)],
    chamfer: bool,
) -> Vec<Star> {
    if chamfer || ids.len() < 3 || !crate::switch!("BREP_FILLET_CORNER_VERTEX_ID", true) {
        return Vec::new();
    }
    let mut incidents = rustc_hash::FxHashMap::<u64, Vec<(usize, Vec3)>>::default();
    for (i, &id) in ids.iter().enumerate() {
        let Some(edge) = solid.edges.iter().find(|e| e.id == id) else {
            continue;
        };
        if edge.degenerate || edge.start_vertex_id == edge.end_vertex_id {
            continue;
        }
        for (v, p) in [
            (edge.start_vertex_id, ends[i].0),
            (edge.end_vertex_id, ends[i].1),
        ] {
            let group = incidents.entry(v).or_default();
            if !group.iter().any(|&(j, _)| ids[j] == id) {
                group.push((i, p));
            }
        }
    }
    let mut stars = Vec::new();
    for (vertex, group) in incidents {
        // Use the same representative and strict boundary as the ordinary
        // clustering loop. No new distance tolerance or neighbouring vertex.
        if group.len() < 3
            || group
                .iter()
                .all(|&(_, p)| p.sub(group[0].1).length() < 1e-6)
        {
            continue;
        }
        // A partial selection can end on another edge without a patch.
        if solid.edges.iter().any(|e| {
            !e.degenerate
                && (e.start_vertex_id == vertex || e.end_vertex_id == vertex)
                && !group.iter().any(|&(i, _)| ids[i] == e.id)
        }) {
            continue;
        }
        let selected = group.into_iter().map(|(i, _)| i).collect();
        stars.push(Star { vertex, selected });
    }
    stars.sort_by_key(|s| s.vertex);
    if !stars.is_empty() && brep_geometry::env_read::var_os("BREP_DEBUG_CORNER_VERTEX_ID").is_some()
    {
        eprintln!(
            "fillet.corner_vertex_id stars={} edges={}",
            stars.len(),
            ids.len()
        );
    }
    stars
}

impl Star {
    pub(super) fn connects(&self, a: usize, b: usize) -> bool {
        self.selected.contains(&a) && self.selected.contains(&b)
    }

    pub(super) fn refusal(&self) -> KernelRefusal {
        KernelRefusal::unsupported(KernelStage::Refine, MISSING,
            format!("fillet: could not close the corner patch at vertex {} across the selected edge gaps",self.vertex))
    }
}

/// The network requests the corner name when it queues the closure, even
/// for unnamed edges. It builds every queued patch before returning success.
/// Count distinct closures by selection indices, without changing face names.
pub(super) fn close(
    stars: &[Star],
    solid: &BrepSolid,
    ids: &[u64],
    radius: f64,
    names: &[Option<String>],
    corner_name: &dyn Fn(&[usize]) -> Option<String>,
    wrap_concave: bool,
) -> Result<BrepSolid, KernelRefusal> {
    let attempt = || {
        let seen = vec![Cell::new(false); stars.len()];
        let record = |adjacent: &[usize]| {
            if let Some(i) = stars
                .iter()
                .enumerate()
                .position(|(i, star)| !seen[i].get() && star.selected == adjacent)
            {
                seen[i].set(true);
            }
            corner_name(adjacent)
        };
        let body = crate::blend::blend_star_network_with_corner_policy(
            solid,
            ids,
            radius,
            false,
            names,
            &record,
            wrap_concave,
        )?;
        if let Some(i) = seen.iter().position(|s| !s.get()) {
            return Err(stars[i].refusal());
        }
        Ok(body)
    };
    attempt().or_else(|error| {
        if crate::blend::is_pcurve_floor_refusal(&error) {
            crate::blend::with_pcurve_knot_retry(attempt).map_err(|_| error)
        } else {
            Err(error)
        }
    })
}
