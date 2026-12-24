//! A last-place change to a knot can change the stations chosen when the
//! reader fits a trim. Keep every digit needed to reconstruct each f64.

use std::fmt::Write;

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_STEP_LOSSLESS_REAL", true)
}

/// The caller has already rejected non-finite values. Part 21 requires a
/// decimal point even for a one-digit mantissa, and an uppercase exponent.
pub(super) fn append(out: &mut String, value: f64) {
    if value == 0.0 {
        out.push_str(if value.is_sign_negative() { "-0." } else { "0." });
    } else if (1e-4..1e16).contains(&value.abs()) {
        let _ = write!(out, "{value}");
        if value.fract() == 0.0 {
            out.push('.');
        }
    } else {
        let start = out.len();
        let _ = write!(out, "{value:E}");
        let after_digit = start + usize::from(value.is_sign_negative()) + 1;
        if out.as_bytes()[after_digit] == b'E' {
            out.insert(after_digit, '.');
        }
    }
}

