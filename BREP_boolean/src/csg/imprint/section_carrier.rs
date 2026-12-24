//! A stopped refiner reports misses on its stations. A long knot span of
//! the final interpolant can still leave either surface between them.
//! Use the curve's own interior samples to route a retry. Passing these
//! samples alone does not certify a bound over the entire span.
use super::{
    driver::knot_interior_carrier_upper, hermite, FaceRecord, NurbsCurve, NurbsSurface, SurfacePairRelation, Vec3,
};
use crate::SurfaceIntersectionCurve;

fn retry_reading(
    fit: &NurbsCurve,
    a: &NurbsSurface,
    b: &NurbsSurface,
    tolerance: f64,
) -> Option<f64> {
    let miss = knot_interior_carrier_upper(fit, a, b);
    // An unreadable sample (NaN) also gets a retry.
    if miss <= tolerance {
        None
    } else {
        Some(miss)
    }
}

fn retry_budget(miss: f64, tolerance: f64) -> Option<f64> {
    // A gross miss inside a knot span merits the same recovery budget
    // as a gross miss at a refinement station. For smaller misses even
    // on open runs, one-sided sag can accumulate around a face. Require
    // the tighter carried-UV budget, in the same frame as the readings.
    if miss > super::driver::HERMITE_3D_GROSS_MISS * tolerance {
        Some(tolerance)
    } else {
        hermite::carried_uv_emission_budget(None, tolerance)
    }
}

fn admits_retry(original: f64, candidate: f64, budget: f64) -> bool {
    candidate.is_finite() && candidate <= budget && (original.is_nan() || candidate <= original)
}

/// Only reached for an unconverged fit the gross and ringing tests would
/// keep. A failed optional retry leaves that fit and its pcurves alone.
pub(super) fn replacement(
    fit: &NurbsCurve,
    [a, b]: [&FaceRecord; 2],
    run: &[Vec3],
    branch: &SurfaceIntersectionCurve,
    tolerance: f64,
    relation: SurfacePairRelation,
    paired_grazing_crossings: bool,
) -> Option<(NurbsCurve, [NurbsCurve; 2])> {
    let miss = retry_reading(fit, &a.surface, &b.surface, tolerance)?;
    let budget = retry_budget(miss, tolerance)?;
    let mut candidate = f64::NAN;
    // At a singular contact a grazing interval can continue along a trim.
    // A closer fit to both surfaces need not preserve the split between
    // that tail and the actual crossing. Keep the established boundary
    // treatment until the retry can distinguish the two.
    let (replacement, outcome) = if relation == SurfacePairRelation::Singular && paired_grazing_crossings {
        (None, "singular-grazing")
    } else {
        match hermite::hermite_section_3d(run, branch, &a.surface, &b.surface, budget) {
            Ok(Some(curves)) => {
                candidate = knot_interior_carrier_upper(&curves.0, &a.surface, &b.surface);
                if admits_retry(miss, candidate, budget) {
                    (Some(curves), "replaced")
                } else {
                    (None, "over-budget")
                }
            }
            Ok(None) => (None, "declined"),
            Err(_) => (None, "error"),
        }
    };
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!(
            "section carrier {}x{} miss={miss:e} tolerance={tolerance:e} closed={} budget={budget:e} retry={candidate:e} {outcome}",
            a.id, b.id, branch.closed
        );
    }
    replacement
}

