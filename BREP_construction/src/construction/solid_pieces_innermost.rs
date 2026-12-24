//! Assign each cavity to the nearest enclosing material shell.
use super::refuse;
use crate::{
    classify_point, parameter_point_in_face, BrepSolid, KernelRefusal, KernelStage, OrRefuse,
    PointClass, PolygonClass, Vec2, Vec3,
};

fn probe(single: &BrepSolid) -> Option<Vec3> {
    if let Some(vertex) = single.vertices.first() {
        return Some(vertex.point);
    }
    // A seamless periodic shell may have no vertices. Stay on the trimmed
    // face: the carrier centre alone can lie in a cutout.
    for face in single.shells.iter().flat_map(|shell| &shell.faces) {
        let (Ok([u0, u1]), Ok([v0, v1])) = (face.surface.domain_u(), face.surface.domain_v())
        else {
            continue;
        };
        let whole =
            face.loops.is_empty() && face.surface.closed_directions().ok() == Some((true, true));
        for a in [0.5, 0.25, 0.75] {
            for b in [0.5, 0.25, 0.75] {
                let uv = Vec2 {
                    x: u0 + (u1 - u0) * a,
                    y: v0 + (v1 - v0) * b,
                };
                if !whole
                    && !matches!(
                        parameter_point_in_face(face, uv, 1e-9),
                        Ok(PolygonClass::Inside)
                    )
                {
                    continue;
                }
                if let Ok(p) = face.surface.evaluate(uv.x, uv.y) {
                    return Some(p);
                }
            }
        }
    }
    None
}

pub(super) fn home<'a>(
    hollow: &BrepSolid,
    outers: impl Iterator<Item = (&'a BrepSolid, f64)>,
) -> Result<usize, KernelRefusal> {
    let p = probe(hollow).ok_or_else(|| {
        refuse(
            "pieces_hollow",
            "a hollow shell has no usable boundary point".into(),
        )
    })?;
    // In a valid solid the disjoint closed boundaries containing p are
    // nested. Their enclosed volumes strictly increase outwards. Compare
    // the original outer shells alone, before subtracting any cavities.
    let mut best = None;
    let mut least = f64::INFINITY;
    let mut tied = false;
    for (index, (outer, volume)) in outers.enumerate() {
        match classify_point(p, outer, 1e-9)
            .or_refuse(KernelStage::Select, "solidPieces.classify")?
            .class
        {
            PointClass::Out => continue,
            PointClass::On => {
                return Err(refuse(
                    "pieces_hollow_ambiguous",
                    "a hollow touches a possible containing shell".into(),
                ))
            }
            PointClass::In => {}
        }
        if volume < least {
            best = Some(index);
            least = volume;
            tied = false;
        } else if volume == least {
            tied = true;
        }
    }
    if tied {
        return Err(refuse(
            "pieces_hollow_ambiguous",
            "a hollow has no unique innermost containing shell".into(),
        ));
    }
    best.ok_or_else(|| refuse("pieces_hollow", "a hollow shell lies in no piece".into()))
}

