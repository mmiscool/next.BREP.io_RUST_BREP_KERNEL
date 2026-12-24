//! Keep all tool dimensions referenced to the requested sketch plane.
pub(super) fn back(diagonal: f64, material_behind: bool, legacy: f64) -> f64 {
    if !fit_enabled() {
        return legacy;
    }
    if material_behind {
        0.
    } else {
        legacy.min(1e-3 * diagonal)
    }
}

pub(super) fn radius(diameter: f64) -> Result<f64, String> {
    if !size_enabled() {
        return Ok((diameter * 0.5).max(1e-4));
    }
    // The kernel's modelling tolerance is 1e-7 mm. Never silently enlarge
    // a hole to make a tool, including when diameter is absent.
    if !(diameter.is_finite() && diameter >= 10. * 1e-7) {
        return Err("hole: diameter must be at least 0.000001 mm".into());
    }
    Ok(diameter * 0.5)
}

pub(super) fn fit_enabled() -> bool {
    crate::switch!("BREP_HOLE_BACK_OFFSET_FIT", true)
}

pub(super) fn size_enabled() -> bool {
    crate::switch!("BREP_HOLE_SMALL_DIAMETER", true)
}
