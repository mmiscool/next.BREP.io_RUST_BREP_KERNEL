//! First partials for Newton iterations in the inherited trim check.
//! The C¹ extension uses S, Su, Sv and Suv at its anchor. The trim
//! evaluator omits the unused pure second partials and specializes the
//! small degrees. It retains the extension arithmetic and knot clamping.
use crate::{NurbsSurface, Vec3};

#[inline]
pub(super) fn read(surface: &NurbsSurface, u: f64, v: f64) -> Result<(Vec3, Vec3, Vec3), String> {
    if crate::switch!("BREP_HEAL_TRIM_PARTIALS", true) && matches!((surface.degree_u, surface.degree_v), (1..=3, 1..=3)) {
        if let Ok(first) = surface.deriv1_extended_trim(u, v) {
            if crate::profile::profile_enabled() {
                static USED: std::sync::Once = std::sync::Once::new();
                USED.call_once(|| eprintln!("heal.trim_partials used"));
            }
            return Ok(first);
        }
    }
    surface.deriv1_extended(u, v)
}

