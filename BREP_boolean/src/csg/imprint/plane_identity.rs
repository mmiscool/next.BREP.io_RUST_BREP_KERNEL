//! A shared corner does not make two tilted planes interchangeable. Once
//! the hull test admits such a pair, section it if either trim can leave
//! the other plane's resolution band. Apply the same decision when looking
//! for a neighbouring face that would already exchange the section.
use super::{loopback, support, FaceRecord, NurbsSurface, Vec3};
use crate::KernelRefusal;

#[path = "plane_identity/stock_lip.rs"]
pub(crate) mod stock_lip;

pub(super) fn registered_wedge(
    first: support::TaggedFace<'_>,
    second: support::TaggedFace<'_>,
    features: &crate::feature_scale::FeatureScale,
) -> bool {
    let (zero, one) = if first.operand == 0 {
        (first.face.id, second.face.id)
    } else {
        (second.face.id, first.face.id)
    };
    first.operand != second.operand
        && features.operand_wedge(zero, one)
}

pub(super) fn same_surface(
    first: &FaceRecord,
    second: &FaceRecord,
    operands: (u8, u8),
    classified: bool,
    tolerance: f64,
    registered: impl FnOnce() -> bool,
) -> Result<bool, KernelRefusal> {
    if !classified && !support::cosurface_pair(&first.surface, &second.surface, tolerance)? {
        return Ok(false);
    }
    if !crate::pair_classification::hull_separation_enabled() {
        return Ok(true);
    }
    // Rule A. Use the inherited source resolution. Without a Boolean
    // frame, only police the first-corner override, in its existing band.
    let band = match loopback::working_resolution() {
        Some(r) => r,
        None if !classified => support::coplanar_band(tolerance),
        None => return Ok(true),
    };
    let Some(gap) = tilt_gap(first, second) else {
        return Ok(true);
    };
    if gap > band && support::section_angle_supported(&first.surface, &second.surface, registered()) {
        if classified && stock_lip::active() {
            let (stock, tool) = match operands {
                (0, 1) => (first, second),
                (1, 0) => (second, first),
                _ => return Ok(false),
            };
            if let Some(height) = stock_lip::height(stock, tool, band) {
                if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                    eprintln!("stock lip {}x{} height={height:e} r={band:e}", stock.id, tool.id);
                }
                return Ok(true);
            }
        }
        if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
            eprintln!(
                "tilted planes {}x{} classified={classified} gap={gap:e} band={band:e}",
                first.id, second.id
            );
        }
        return Ok(false);
    }
    Ok(true)
}

struct Plane {
    origin: Vec3,
    u: Vec3,
    v: Vec3,
    normal: Vec3,
}

impl Plane {
    fn of(s: &NurbsSurface) -> Option<Self> {
        if !s.is_affine().ok()? {
            return None;
        }
        let origin = s.control_points[0][0].point().ok()?;
        let u = s.control_points[1][0].point().ok()?.sub(origin);
        let v = s.control_points[0][1].point().ok()?.sub(origin);
        Some(Self {
            origin,
            u,
            v,
            normal: u.cross(v).normalized().ok()?,
        })
    }

    fn trim_gap(&self, face: &FaceRecord, other: &Self) -> Option<f64> {
        // The signed distance is affine in UV. Its values on a positive-
        // weight trim lie between its values at the pcurve controls. Map
        // those by the affine chart even outside the evaluator's rectangle.
        let [u0, u1] = face.surface.domain_u().ok()?;
        let [v0, v1] = face.surface.domain_v().ok()?;
        let base = self.origin.sub(other.origin).dot(other.normal);
        let du = self.u.dot(other.normal) / (u1 - u0);
        let dv = self.v.dot(other.normal) / (v1 - v0);
        let mut worst: Option<f64> = None;
        for edge in face.loops.iter().flat_map(|l| &l.coedges) {
            for c in &edge.pcurve.control_points {
                if !c.w.is_finite() || c.w <= 0.0 {
                    return None;
                }
                let uv = c.point().ok()?;
                let d = (base + du * (uv.x - u0) + dv * (uv.y - v0)).abs();
                if !d.is_finite() {
                    return None;
                }
                worst = Some(worst.unwrap_or(0.).max(d));
            }
        }
        worst
    }
}

pub(crate) fn tilt_gap(first: &FaceRecord, second: &FaceRecord) -> Option<f64> {
    let a = Plane::of(&first.surface)?;
    let b = Plane::of(&second.surface)?;
    // Leave parallel offsets to the separate hull-distance rule. The
    // angular allowance here covers roundoff in two unit normals only.
    if a.normal.cross(b.normal).length() <= 64.0 * f64::EPSILON {
        return None;
    }
    gap_between(first, &a, second, &b)
}

/// The largest distance of either face's trim from the other face's plane, both ways, bounded by
/// the trims' control hulls; parallel planes included. `None` when either carrier is not an
/// affine plane or a trim cannot be read.
pub(crate) fn plane_gap(first: &FaceRecord, second: &FaceRecord) -> Option<f64> {
    gap_between(first, &Plane::of(&first.surface)?, second, &Plane::of(&second.surface)?)
}

fn gap_between(first: &FaceRecord, a: &Plane, second: &FaceRecord, b: &Plane) -> Option<f64> {
    Some(a.trim_gap(first, b)?.max(b.trim_gap(second, a)?))
}

