//! A split can leave the right vertices but pull the connecting arcs
//! off the side surfaces. Estimate the resulting area error on the cap
//! and consult the original faces when the estimate exceeds the budget.
#[path = "plane_section_continuation.rs"]
mod continuation;
use crate::CoedgeRecord;
use super::{face_curves, BrepSolid, FaceRecord, KernelRefusal, KernelStage, Vec3};
use brep_topology::mass_properties::{GAUSS_W, GAUSS_X};

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_SECTION_CAP_AREA_GUARD", true) || brep_boolean::imprint::registry_resolution_enabled()
}

/// First-order signed displacement of the section boundary. The side
/// normal projected onto the cutting plane has length sin(angle). Moving
/// within the plane by d along that projected normal therefore changes
/// signed distance to the side by d * sin(angle).
fn offset(side: &FaceRecord, mut uv: Vec3, point: Vec3, unit: Vec3) -> Option<f64> {
    // The opposite trim gives a local seed. Remove tangential parameter
    // drift before reading the residual against the actual carrier.
    let [u0, u1] = side.surface.domain_u().ok()?;
    let [v0, v1] = side.surface.domain_v().ok()?;
    for i in 0..=3 {
        let jet = side.surface.derivatives_small(uv.x, uv.y, 1).ok()?;
        let delta = point.sub(jet[0][0]);
        let (u, v) = (jet[1][0], jet[0][1]);
        let cross = u.cross(v);
        let jacobian = cross.length();
        let normal = cross.normalized().ok()?;
        let du = delta.cross(v).dot(normal) / jacobian;
        let dv = u.cross(delta).dot(normal) / jacobian;
        let next_u = (uv.x + du).clamp(u0, u1);
        let next_v = (uv.y + dv).clamp(v0, v1);
        if i == 3 || (next_u == uv.x && next_v == uv.y) {
            let sine = normal.cross(unit).length();
            let sign = if side.same_sense { 1.0 } else { -1.0 };
            return (sine > f64::EPSILON.sqrt()).then(|| sign * delta.dot(normal) / sine);
        }
        uv.x = next_u;
        uv.y = next_v;
    }
    None
}

/// Integrate normal displacement against arclength on each smooth span.
/// Opposite signs matter since the requested measure is the total area.
fn strip(cap: &FaceRecord, edge: &CoedgeRecord, side: &FaceRecord, mate: &CoedgeRecord, unit: Vec3) -> Option<f64> {
    let curve = &edge.pcurve;
    let [a, b] = curve.domain().ok()?;
    let [lo, hi] = mate.pcurve.domain().ok()?;
    let (start, end) = if edge.forward == mate.forward { (lo, hi) } else { (hi, lo) };
    let mut total = 0.;
    for pair in curve.knots.windows(2) {
        let low = pair[0].max(a);
        let high = pair[1].min(b);
        if low >= high {
            continue;
        }
        let half = 0.5 * (high - low);
        for (&x, w) in GAUSS_X.iter().zip(GAUSS_W) {
            let t = low + (1. + x) * half;
            let [p, dp, _] = curve.derivatives_small(t, 1).ok()?;
            let jet = cap.surface.derivatives_small(p.x, p.y, 1).ok()?;
            let speed = jet[1][0].scale(dp.x).add(jet[0][1].scale(dp.y)).length();
            let uv = mate.pcurve.evaluate(start + (end - start) * ((t - a) / (b - a))).ok()?;
            total += half * w * speed * offset(side, uv, jet[0][0], unit)?;
        }
    }
    Some(total)
}

fn displacement_area(piece: &BrepSolid, caps: &[usize], unit: Vec3) -> Option<f64> {
    let mut sides = rustc_hash::FxHashMap::default();
    let mut boundary = Vec::new();
    for (i, face) in piece.shells.iter().flat_map(|s| &s.faces).enumerate() {
        for coedge in face.loops.iter().flat_map(|l| &l.coedges) {
            if caps.contains(&i) {
                boundary.push((face, coedge));
            } else {
                sides.insert(coedge.edge_id, (face, coedge));
            }
        }
    }
    let mut total = 0.;
    for (cap, coedge) in &boundary {
        if let Some(&(side, mate)) = sides.get(&coedge.edge_id) {
            total += strip(cap, coedge, side, mate, unit)?;
        } else if !piece.edges.iter().any(|e| e.id == coedge.edge_id && e.degenerate)
            && !boundary.iter().any(|(_, other)| other.edge_id == coedge.edge_id && other.id != coedge.id)
        {
            // Only a pole or an internal edge between caps has no side.
            return None;
        }
    }
    total.is_finite().then_some(total)
}

pub(super) fn check_area(
    solid: &BrepSolid,
    origin: Vec3,
    normal: Vec3,
    piece: &BrepSolid,
    caps: &[usize],
    area: f64,
) -> Result<f64, KernelRefusal> {
    let displacement = normal.normalized().ok().and_then(|unit| displacement_area(piece, caps, unit));
    if displacement.is_some_and(|d| d.abs() <= 1e-7 * area) {
        return Ok(area);
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("section.cap_area_guard displacement={displacement:?} area={area:e}");
    }
    read_curves(solid, origin, normal).or_else(|err| {
        // Surface intersection may miss an arc even though the split
        // found closed loops. Use them to seed a new integral on the
        // original sides, never to return the disputed cap area.
        let value = displacement.and_then(|d| continuation::area(solid, piece, caps, origin, normal, area - d));
        if value.is_some() && crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
            eprintln!("section.cap_continuation");
        }
        value.ok_or(err)
    })
}

/// A cut with a missing pierce or an excessive trim displacement cannot
/// supply an area if the independent boundary integral also fails.
pub(super) fn read_curves(solid: &BrepSolid, origin: Vec3, normal: Vec3) -> Result<f64, KernelRefusal> {
    if face_curves::face_curves_enabled() {
        if let Some(value) = normal.normalized().ok().and_then(|unit| face_curves::read_area(solid, origin, unit, true).ok()) {
            return Ok(value);
        }
    }
    Err(KernelRefusal::internal(
        KernelStage::Fragment,
        "section_split",
        "section: cannot resolve the cut area from cap trims or face curves",
    ))
}

