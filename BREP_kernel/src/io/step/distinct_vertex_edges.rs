//! Omitting a pole from an EDGE_LOOP must leave consecutive uses joined
//! at the same VERTEX_POINT. A producer's distance test can mark a short
//! edge degenerate even when it connects two distinct vertices.

use super::{BrepSolid, EdgeRecord};

fn needs_edge(edge: &EdgeRecord) -> bool {
    edge.degenerate && edge.start_vertex_id != edge.end_vertex_id
}

/// Give validation, shell measurements, adjacency and loop emission the
/// same topology. In particular, restoring a one-use edge on a solid must
/// trigger the usual OpenEdge error before writing the file.
pub(super) fn with_export_bodies<T>(
    bodies: &[(String, &BrepSolid)],
    write: impl FnOnce(&[(String, &BrepSolid)]) -> T,
) -> T {
    if !crate::switch!("BREP_STEP_DISTINCT_VERTEX_EDGES", true)
        || !bodies
            .iter()
            .any(|(_, solid)| solid.edges.iter().any(needs_edge))
    {
        return write(bodies);
    }
    let restored: Vec<_> = bodies
        .iter()
        .map(|(_, solid)| {
            solid.edges.iter().any(needs_edge).then(|| {
                let mut copy = (*solid).clone();
                copy.mass_properties_cache = Default::default();
                for edge in &mut copy.edges {
                    if needs_edge(edge) {
                        edge.degenerate = false;
                    }
                }
                copy
            })
        })
        .collect();
    let views: Vec<_> = bodies
        .iter()
        .zip(&restored)
        .map(|((name, original), copy)| (name.clone(), copy.as_ref().unwrap_or(original)))
        .collect();
    write(&views)
}

