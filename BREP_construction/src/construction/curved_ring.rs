//! A curved profile needs the same control-hull clearance proof as a line.
//! Only enable it when subtraction can also preserve its small circular trim.

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_REVOLVE_CURVED_RING", true)
        && super::profile_scale_enabled()
}

