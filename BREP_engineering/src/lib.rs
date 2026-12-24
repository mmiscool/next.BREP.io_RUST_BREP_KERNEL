//! Engineering reference data and formulas independent of CAD geometry.
//!
//! Catalog dimensions are in millimetres unless a name specifies another unit.
//! Formula names and documentation identify their units and assumptions.
//! Catalogs document the standards and size ranges they cover.

#![forbid(unsafe_code)]

pub mod drills;
pub mod drives;
pub mod fits;
pub mod gears;
pub mod holes;
pub mod keys;
pub mod machining;
pub mod mechanics;
pub mod metrology;
pub mod pipes;
pub mod sheet_metal;
pub mod springs;
pub mod tapers;
pub mod threads;

/// Exact millimetres per international inch.
pub const MM_PER_INCH: f64 = 25.4;

/// Build-time identity for consumers caching geometry derived from this crate.
pub const SOURCE_HASH: Option<&str> = option_env!("BREP_KERNEL_SOURCE_HASH");

fn positive(value: f64) -> bool {
    value.is_finite() && value > 0.0
}

fn nonnegative(value: f64) -> bool {
    value.is_finite() && value >= 0.0
}

fn finite(value: f64) -> Option<f64> {
    value.is_finite().then_some(value)
}



