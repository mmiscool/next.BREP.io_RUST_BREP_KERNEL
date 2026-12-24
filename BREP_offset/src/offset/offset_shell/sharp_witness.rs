//! Reads a sharp offset body back against its definition: it is bounded by the
//! moved carriers alone, and encloses material on one side of each of them.
//!
//! Two departures validate as closed bodies and are looked for here:
//! - a FIN: two plane faces back to back across a shared edge, a sheet of no
//!   thickness, which adds area and no volume;
//! - a STRAY plane face: one on no source face moved by the distance, where
//!   every source face is a plane, so nothing else may bound the body. A
//!   connector that cuts a corner off is one.
use super::*;

/// What is wrong with `grown` as the sharp offset of `source` by `distance`
/// (positive grows), or `None`.
pub(super) fn departure(source: &BrepSolid, grown: &BrepSolid, distance: f64) -> Option<String> {
    let faces = |solid: &BrepSolid| solid.shells.iter().flat_map(|s| &s.faces).map(|f| (f.id, plane(f))).collect::<Vec<_>>();
    let built = faces(grown);
    let of: HashMap<u64, (Vec3, Vec3)> = built.iter().filter_map(|(id, p)| Some((*id, (*p)?))).collect();
    let mut beside: HashMap<u64, Vec<u64>> = HashMap::default();
    for face in grown.shells.iter().flat_map(|s| &s.faces) {
        for coedge in face.loops.iter().flat_map(|l| &l.coedges) {
            beside.entry(coedge.edge_id).or_default().push(face.id);
        }
    }
    for uses in beside.values() {
        if let &[a, b] = uses.as_slice() {
            if let (Some((_, m)), Some((_, n))) = (of.get(&a), of.get(&b)) {
                // Opposed to rounding: a wedge as thin as this is no body.
                if a != b && m.dot(*n) < 0.0 && m.cross(*n).length() <= 1e-9 {
                    return Some(format!("faces {a} and {b} lie back to back, a sheet of no thickness"));
                }
            }
        }
    }
    let moved = faces(source)
        .into_iter()
        .map(|(_, p)| p.map(|(at, normal)| (at.add(normal.scale(distance)), normal)))
        .collect::<Option<Vec<_>>>()?;
    let band = 1e-7 * crate::solid_scale(source).max(distance.abs());
    let stray = built.iter().find(|(_, p)| {
        p.is_some_and(|(at, normal)| {
            !moved.iter().any(|(on, m)| m.dot(normal) > 0.0 && m.cross(normal).length() <= 1e-7 && at.sub(*on).dot(*m).abs() <= band)
        })
    })?;
    Some(format!("face {} lies on no moved source face", stray.0))
}

/// A point of a plane face within its trim, and its outward unit normal.
fn plane(face: &FaceRecord) -> Option<(Vec3, Vec3)> {
    let Some(crate::AnalyticSurface::Plane { u_dir, v_dir, .. }) = face.surface.analytic() else { return None };
    let normal = u_dir.cross(*v_dir).normalized().ok()?;
    let coedge = face.loops.first()?.coedges.first()?;
    let [t0, _] = coedge.pcurve.domain().ok()?;
    let at = coedge.pcurve.evaluate(t0).ok()?;
    Some((face.surface.evaluate(at.x, at.y).ok()?, if face.same_sense { normal } else { normal.scale(-1.0) }))
}
