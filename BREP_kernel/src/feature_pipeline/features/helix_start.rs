//! An axis end vertex can sit slightly off the curve endpoint. That residual
//! carries no angle information. An arbitrary sketch point still does.
use crate::feature_pipeline::{EdgeRef, SceneMap};
use crate::Vec3;
use brep_topology::Resolution;

pub(super) fn axis_end(
    scene: &SceneMap,
    edge: Option<EdgeRef>,
    name: &str,
    start: Vec3,
    radial: f64,
) -> bool {
    if !crate::switch!("BREP_HELIX_START_BAND", true) {
        return false;
    }
    let (Some(edge), Some((owner, _))) = (edge, name.split_once('@')) else {
        return false;
    };
    if scene.resolve_point(name).is_some() || scene.resolve_solid(owner) != Some(edge.handle) {
        return false;
    }
    crate::with_registered_solid_str(edge.handle, |body| {
        let Some(edge) = body.edges.iter().find(|e| e.id == edge.edge_id) else {
            return Ok(false);
        };
        let Some(res) = Resolution::of(&[body]) else {
            return Ok(false);
        };
        // Rules A and C. Only suppress an unresolved radial component
        // when this pick identifies one of this edge's own vertices.
        if !res.r.is_finite() || radial >= res.r {
            return Ok(false);
        }
        for v in body
            .vertices
            .iter()
            .filter(|v| v.id == edge.start_vertex_id || v.id == edge.end_vertex_id)
        {
            let d = v.point.sub(start).length();
            if d < res.r
                && body
                    .vertices
                    .iter()
                    .all(|other| other.id == v.id || other.point.sub(start).length() > 2. * d)
            {
                return Ok(true);
            }
        }
        Ok(false)
    })
    .unwrap_or(false)
}
