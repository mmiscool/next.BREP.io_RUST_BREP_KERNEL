//! A guide's knot span is a parameter interval, independent of its length.
use super::{BrepSolid, KernelRefusal, NurbsCurve};
use crate::RefusalClass;
use brep_geometry::scale_frame::{legacy_forced, ScaleFrame};

fn extent_limit(sections: &[Vec<NurbsCurve>]) -> f64 {
    // Use each section's own diagonal, excluding the travel between stations.
    let largest = sections
        .iter()
        .map(|section| {
            ScaleFrame::of_points(
                section
                    .iter()
                    .flat_map(|curve| &curve.control_points)
                    .filter_map(|pole| pole.point().ok()),
            )
            .size
        })
        .fold(0.0, f64::max);
    1e-9 * largest
}

pub(super) fn recover(
    sections: &[Vec<NurbsCurve>],
    guide: &NurbsCurve,
    old: KernelRefusal,
    build: impl FnOnce(&NurbsCurve, f64) -> Result<BrepSolid, KernelRefusal>,
) -> Result<BrepSolid, KernelRefusal> {
    let short = match &old.class {
        RefusalClass::InvalidInput { what } if what == "guide_domain" => true,
        RefusalClass::InvalidInput { what } if what == "guide_extent" => false,
        _ => return Err(old),
    };
    if !crate::switch!("BREP_LOFT_GUIDE_DOMAIN", true) || legacy_forced() {
        return Err(old);
    }
    let limit = extent_limit(sections);
    if !short {
        if limit >= super::GUIDE_TOLERANCE {
            return Err(old);
        }
        return build(guide, limit).or(Err(old));
    }

    // Require a positive finite span. Apply the same affine map to every
    // knot so projection, frame transport and evaluation use the same units.
    let Ok((mut unit, true)) = brep_geometry::coons::compat::normalise_domain(guide) else {
        return Err(old);
    };
    if guide
        .knots
        .windows(2)
        .zip(unit.knots.windows(2))
        .any(|(before, after)| {
            before[0] > before[1] || (before[0] < before[1] && after[0] >= after[1])
        })
    {
        return Err(old);
    }
    unit.set_imported(guide.is_imported());
    build(&unit, limit).or(Err(old))
}

