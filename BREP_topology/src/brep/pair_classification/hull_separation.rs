//! The centre tangent planes can be parallel and apart while the two
//! patches intersect. Use the normals only as candidate separating axes.
use super::{controls_bound_the_surface, NurbsSurface, SurfaceClassifyData, Vec3};

pub fn enabled() -> bool {
    crate::switch!("BREP_PAIR_HULL_SEPARATION", true)
}

// Cache a property of the geometry alone. Building or reusing the surface
// data with the switch off does not require another pass over its controls.
pub(super) fn valid(
    first: &NurbsSurface,
    a: &SurfaceClassifyData,
    second: &NurbsSurface,
    b: &SurfaceClassifyData,
) -> bool {
    *a.hull_valid
        .get_or_init(|| controls_bound_the_surface(first))
        && *b
            .hull_valid
            .get_or_init(|| controls_bound_the_surface(second))
}

fn interval(surface: &NurbsSurface, axis: Vec3) -> Option<(f64, f64)> {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for control in surface.control_points.iter().flatten() {
        let p = control.point().ok()?;
        let h = p.dot(axis);
        // Enclose rounding in dehomogenization, normalization and the
        // three-term dot product, including cancellation far from zero.
        let pad = 16.0 * f64::EPSILON * (p.x.abs() + p.y.abs() + p.z.abs());
        if !h.is_finite() || !pad.is_finite() {
            return None;
        }
        lo = lo.min(h - pad);
        hi = hi.max(h + pad);
    }
    (lo.is_finite() && hi.is_finite()).then_some((lo, hi))
}

/// Requires positive finite weights on both nets. The signed projection of
/// any point on a patch is then a convex combination of the projections of
/// its Euclidean controls. One common axis with a strict gap suffices.
pub(super) fn separated(
    first: &NurbsSurface,
    second: &NurbsSurface,
    normals: [Vec3; 2],
    contact: f64,
) -> bool {
    normals.into_iter().any(|normal| {
        let Ok(axis) = normal.normalized() else {
            return false;
        };
        let Some((a, b)) = interval(first, axis) else {
            return false;
        };
        let Some((c, d)) = interval(second, axis) else {
            return false;
        };
        let gap = (c - b).max(a - d);
        gap.is_finite() && gap > contact
    })
}

impl SurfaceClassifyData {
    /// Use the two cached support normals as candidate axes for the same
    /// pair of surfaces used to build the supplied classification data.
    #[doc(hidden)]
    pub fn planar_hulls_apart(
        first: &NurbsSurface,
        a: &Self,
        second: &NurbsSurface,
        b: &Self,
        distance: f64,
    ) -> bool {
        let (Some((_, n)), Some((_, m))) = (a.planar, b.planar) else {
            return false;
        };
        // Bounds::from_surface_controls includes the full dehomogenized
        // carrier nets, even when the face trims cover only a small part.
        let magnitude = [
            a.bounds.minimum,
            a.bounds.maximum,
            b.bounds.minimum,
            b.bounds.maximum,
        ]
            .into_iter()
            .flat_map(|p| [p.x.abs(), p.y.abs(), p.z.abs()])
            .fold(0.0, f64::max);
        let roundoff = 64. * f64::EPSILON * magnitude;
        distance.is_finite()
            && distance > 0.
            && valid(first, a, second, b)
            && separated(first, second, [n, m], distance + roundoff)
    }
}

