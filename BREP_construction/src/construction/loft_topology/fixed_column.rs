//! Tangent magnitudes are measured along a column, including very short ones.
use super::{NurbsCurve, Vec3, Vec4};

pub(super) fn interpolate(
    points: &[Vec3],
    parameters: &[f64],
    start: Vec3,
    end: Vec3,
    chord: f64,
    tolerance: f64,
) -> Result<NurbsCurve, String> {
    let fit = |length| {
        crate::interpolate_curve_with_end_tangents(
            points,
            parameters,
            start.scale(length),
            end.scale(length),
        )
    };
    if chord > tolerance {
        return fit(chord);
    }
    if !crate::switch!("BREP_LOFT_TANGENT_FIXED_COLUMN", true) {
        return fit(1.0);
    }
    // Preserve the common knot vector, including interior stations. Distinct
    // points need their own endpoints even below the loft tolerance, or the
    // skin could separate from the cap. If the solve fails propagate the
    // interpolation error: retrying a unit tangent can bulge a fixed column.
    let mut curve = fit(chord)?;
    let first = points[0];
    if points
        .iter()
        .all(|p| p.x == first.x && p.y == first.y && p.z == first.z)
    {
        // The dense solve can leave roundoff on a constant column.
        curve.control_points.fill(Vec4::from_point(first, 1.0));
    }
    Ok(curve)
}

