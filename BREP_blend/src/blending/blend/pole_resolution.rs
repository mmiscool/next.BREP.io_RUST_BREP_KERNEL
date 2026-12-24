//! A fit allowance can be wider than a whole end section. Only an
//! unresolved gap can collapse to a pole.

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_BLEND_POLE_RESOLUTION", true)
}

pub(super) fn limit(fit: f64) -> f64 {
    if !enabled() {
        return fit;
    }
    // pole_end uses <=. Equality at r is resolved and must survive.
    // With no reliable scale only coincident offset points are a pole.
    super::source_resolution::get().map_or(0., |r| fit.min(r.next_down()))
}

