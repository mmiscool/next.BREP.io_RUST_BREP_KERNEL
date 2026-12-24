//! A tangency along a ruling can fall between the pinch grid's samples.
//! Even on the grid, a short angular step on small cylinders may never open
//! the gap beyond the separation threshold. Whole cylinders let us witness
//! the contact directly, without relaxing that threshold for other surfaces.

use super::{through_hole::recognise, BrepSolid};

pub(in crate::boolean) fn witnessed(first: &BrepSolid, second: &BrepSolid, tolerance: f64) -> bool {
    if !first.kind.is_solid() || !second.kind.is_solid() || !(tolerance > 0.0) {
        return false;
    }
    // The drill reader checks the whole side, both rims, the caps and the
    // outward sense. At internal contact the outward normals therefore agree.
    let (Ok(outer), Ok(inner)) = (recognise(first), recognise(second)) else {
        return false;
    };
    let gap = outer.radius - inner.radius;
    // Test equality to roundoff at the local radius. A resolvable clearance
    // or crossing, even inside the ordinary contact band, is not a witness.
    let roundoff = 128.0 * f64::EPSILON * outer.radius;
    let z0 = outer.axial(inner.base);
    let z1 = z0 + outer.axis.dot(inner.axis) * inner.height;
    let overlap = outer.height.min(z0.max(z1)) - 0.0_f64.max(z0.min(z1));
    let drift = outer.axis.cross(inner.axis).length() * inner.height;
    let distance = outer.radial(inner.base).length();
    let witness = roundoff < tolerance
        && gap > tolerance
        && overlap > tolerance
        && (distance - gap).abs() + drift <= roundoff;
    if witness && crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("boolean internal cylinder tangency: radius gap={gap:e} overlap={overlap:e}");
    }
    witness
}

