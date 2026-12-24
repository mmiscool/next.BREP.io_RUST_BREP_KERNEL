//! A ball at a blend limit can coincide with either support foot.
pub(super) fn collapsed(la: f64, lb: f64) -> bool {
    crate::switch!("BREP_XT_SECTION_ZERO_GUARD", true) && !(la > 0.0 && lb > 0.0)
}
