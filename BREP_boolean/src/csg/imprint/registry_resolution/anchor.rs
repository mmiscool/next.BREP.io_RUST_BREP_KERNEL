//! At an isolated tangency a marched end can satisfy both surfaces yet
//! stop well short of their contact. Recover an existing junction only
//! when the two face boundaries already crossed at that exact vertex.
//! This proof runs inside the registry after feature and source checks.
use crate::imprint::{
    builder::ImprintBuilder, classify_tangent_contact, loopback, ImprintVertex, TaggedFace,
};
use crate::{project_point_to_surface, NurbsCurve, Vec3};

// Require the same original edge on the round and on its neighbour.
// Its recorded split and the neighbour's straight section must both
// witness the vertex. A second nearby split makes the choice ambiguous.
fn crossing(
    builder: &ImprintBuilder<'_>,
    face: TaggedFace<'_>,
    id: u64,
    point: Vec3,
    gap: f64,
    tol: f64,
) -> Option<Vec3> {
    let input = *builder.inputs.get(face.operand as usize)?;
    let mut along = None;
    for co in face.face.loops.iter().flat_map(|l| &l.coedges) {
        let key = (face.operand, co.edge_id);
        let Some(splits) = builder.edge_splits.get(&key) else {
            continue;
        };
        let edge = *builder.edges.get(&key)?;
        for &t in splits {
            let foot = edge.curve.evaluate(t).ok()?;
            let distance = foot.sub(point).length();
            if distance > 2. * gap {
                continue;
            }
            if !(distance <= tol
                && edge.t0 < t
                && t < edge.t1
                && edge.curve.degree == 1
                && edge.curve.control_points.len() == 2
                && !edge.degenerate)
            {
                return None;
            }
            let axis = edge
                .curve
                .evaluate(edge.t1)
                .ok()?
                .sub(edge.curve.evaluate(edge.t0).ok()?)
                .normalized()
                .ok()?;
            let section = builder.pieces.iter().any(|p| {
                if p.curve.degree != 1
                    || p.curve.control_points.len() != 2
                    || (p.start_vertex_id != id && p.end_vertex_id != id)
                    || builder.marched_pieces.contains(&p.id)
                {
                    return false;
                }
                let same_edge = input.shells.iter().flat_map(|s| &s.faces).any(|f| {
                    f.id != face.face.id
                        && p.support_faces
                            .iter()
                            .any(|k| k.operand == face.operand && k.face_id == f.id)
                        && f.loops
                            .iter()
                            .flat_map(|l| &l.coedges)
                            .any(|c| c.edge_id == edge.id)
                });
                if !same_edge {
                    return false;
                }
                let Some(a) = p.curve.evaluate(p.t0).ok() else {
                    return false;
                };
                let Some(b) = p.curve.evaluate(p.t1).ok() else {
                    return false;
                };
                let end = if p.start_vertex_id == id { a } else { b };
                end.sub(point).length() <= tol
                    && a.sub(b).length() > 2. * gap
                    && a.sub(point).cross(axis).length() <= tol
                    && b.sub(point).cross(axis).length() <= tol
            });
            if !section || along.replace(axis).is_some() {
                return None;
            }
        }
    }
    along
}

/// An untrimmed end of a marched intersection of two bounded faces.
pub(in crate::imprint) struct MarchEnd<'a> {
    pub(in crate::imprint) faces: [TaggedFace<'a>; 2],
    pub(in crate::imprint) curve: &'a NurbsCurve,
    pub(in crate::imprint) at: f64,
    pub(in crate::imprint) opposite: f64,
}

impl MarchEnd<'_> {
    pub(in crate::imprint) fn proves_contact(
        &self,
        builder: &ImprintBuilder<'_>,
        prev: &ImprintVertex,
        from: Vec3,
        base: f64,
    ) -> bool {
        self.contact(builder, prev, from, base).is_some()
    }

    fn contact(
        &self,
        builder: &ImprintBuilder<'_>,
        prev: &ImprintVertex,
        from: Vec3,
        base: f64,
    ) -> Option<()> {
        let [first, second] = self.faces;
        let (piece, at, opposite) = (self.curve, self.at, self.opposite);
        let r = loopback::working_resolution()?;
        let tol = r.min(builder.tolerance);
        let p = prev.point;
        let gap = p.sub(from).length();
        if first.operand == second.operand || builder.open_carriers {
            return None;
        }
        if builder
            .inputs
            .iter()
            .flat_map(|s| &s.vertices)
            .any(|v| v.point.sub(p).length() <= 2. * gap)
            || builder.vertices.iter().any(|v| {
                v.id != prev.id
                    && (v.point.sub(p).length() <= 2. * gap || v.point.sub(from).length() <= base)
            })
        {
            return None;
        }
        // Use the same ambiguity radius as land_run_ends_on_tangent_node.
        // The radius limits the search. Identity requires the independent
        // saddle solve and an existing transverse crossing on both rims.
        let contact = classify_tangent_contact(
            &first.face.surface,
            &second.face.surface,
            from,
            builder.tolerance,
        )
        .ok()??;
        if !(contact.saddle
            && contact.is_isolated_node()
            && contact.point.sub(p).length() <= tol
            && contact.curvature_scale > 0.
            && gap <= 3. * (2. * tol / contact.curvature_scale).sqrt())
        {
            return None;
        }
        let a = crossing(builder, first, prev.id, p, gap, tol)?;
        let b = crossing(builder, second, prev.id, p, gap, tol)?;
        // A sine above one half limits transverse error amplification to two.
        if !(a.cross(b).length() > 0.5) {
            return None;
        }
        // Extend the branch in its own direction and check the entire
        // missing stretch with the driver's ordinary chord test.
        let dir = piece.derivatives(at, 1).ok()?[1]
            .scale((opposite - at).signum())
            .normalized()
            .ok()?;
        if !(dir.dot(from.sub(p)) > 0. && dir.cross(from.sub(p)).length() <= tol) {
            return None;
        }
        for x in [from, p] {
            for face in [first, second] {
                if !(project_point_to_surface(&face.face.surface, x)
                    .ok()?
                    .distance
                    <= tol)
                {
                    return None;
                }
            }
        }
        crate::imprint::driver::landing_segment_within(
            &first.face.surface,
            &second.face.surface,
            from,
            p,
            tol,
        )
        .then_some(())
    }
}
