//! An outward chord on a pocket can meet the adjacent wall just
//! beyond its trimmed lip. Retry the free end on that carrier only
//! after the ordinary boundary crossing fails.
use super::*;
use std::cell::Cell;

thread_local! {
    static EXTENDING: Cell<bool> = const { Cell::new(false) };
}

pub(super) fn retry(
    first: &KernelRefusal,
    build: impl FnOnce() -> Result<BrepSolid, KernelRefusal>,
) -> Option<BrepSolid> {
    if !matches!(&first.class, crate::RefusalClass::UnsupportedGeometry { what } if what == "support_crossing_none")
        || EXTENDING.with(|held| held.replace(true))
    {
        return None;
    }
    struct Reset;
    impl Drop for Reset {
        fn drop(&mut self) {
            EXTENDING.with(|held| held.set(false));
        }
    }
    let _guard = Reset;
    if crate::debug_flag!("BREP_DEBUG_CHAMFER_FREE_REACH") {
        eprintln!("chamfer free reach: retrying a chordal support crossing");
    }
    let body = build().ok()?;
    body.validate().is_empty().then_some(body)
}

// At the lip of a pocket the upper chord can run out to the continuation
// of the next wall's upper edge. Intersect the rail with the wall itself.
// trim_edge_at marches from the old endpoint to the contact on both
// carriers and fits the extended edge and its two pcurves together.
pub(super) fn crossing(
    solid: &BrepSolid,
    rail: &NurbsCurve,
    boundary: &EdgeRecord,
    cap: &FaceRecord,
    end_id: u64,
    corner: u64,
    start: f64,
    radius: f64,
) -> Option<(f64, f64, Vec3, bool)> {
    if !EXTENDING.with(Cell::get) || !matches!(cap.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. })) {
        return None;
    }
    let end = solid.shells.iter().flat_map(|shell| &shell.faces).find(|f| f.id == end_id)?;
    let (at, sign) = if corner == boundary.start_vertex_id {
        (boundary.t0, -1.)
    } else if corner == boundary.end_vertex_id {
        (boundary.t1, 1.)
    } else {
        return None;
    };
    let jets = boundary.curve.derivatives(at, 1).ok()?;
    let coedge = end.loops.iter().flat_map(|l| &l.coedges).find(|c| c.edge_id == boundary.id)?;
    let mut uv = crate::blend::setback::edge_uv_on_face(coedge, boundary, at).ok()?;
    let [lo, hi] = rail.domain().ok()?;
    let mut t = start;
    for _ in 0..24 {
        let d = rail.derivatives(t, 1).ok()?;
        let (p, du, dv) = end.surface.deriv1_extended(uv[0], uv[1]).ok()?;
        let gap = d[0].sub(p);
        if gap.length() < 1e-10 {
            let chord = d[0].sub(jets[0]);
            let along = sign * jets[1].normalized().ok()?.dot(chord);
            if !(along > 0.5 * chord.length() && chord.length() < 2. * radius) {
                return None;
            }
            // Require material on the lip all the way out to the hit.
            for i in 1..=8 {
                let q = jets[0].add(chord.scale(i as f64 / 8.));
                let foot = crate::project_point_to_surface(&cap.surface, q).ok()?;
                let here = crate::Vec2 { x: foot.u, y: foot.v };
                if foot.distance > 1e-8 || crate::parameter_point_in_face(cap, here, 1e-9).ok()? == crate::PolygonClass::Outside {
                    return None;
                }
            }
            let parameter = at + sign * chord.length() / jets[1].length();
            if crate::debug_flag!("BREP_DEBUG_CHAMFER_FREE_REACH") {
                eprintln!("chamfer free reach: edge {} extension {} wall miss {}", boundary.id, chord.length(), gap.length());
            }
            return Some((t, parameter, d[0], true));
        }
        // Newton for rail(t) = end(u,v), continued from the corner.
        let n = du.cross(dv);
        let det = d[1].dot(n);
        if det.abs() <= 1e-10 * d[1].length() * n.length() {
            return None;
        }
        t -= gap.dot(n) / det;
        uv[0] += gap.dot(dv.cross(d[1])) / det;
        uv[1] += gap.dot(d[1].cross(du)) / det;
        if !(lo..=hi).contains(&t) {
            return None;
        }
    }
    None
}
