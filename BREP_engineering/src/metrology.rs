//! Sine-bar geometry, legacy Ra grades, and evenly spaced profile statistics.

use crate::{finite, nonnegative, positive};

/// Gauge-block height for a sine bar. The roller distance is centre to centre.
/// See Machinery's Handbook, 27th ed., pp. 695–697.
pub fn sine_bar_height_mm(roller_distance_mm: f64, angle_degrees: f64) -> Option<f64> {
    if !positive(roller_distance_mm) || !(0.0..=90.0).contains(&angle_degrees) {
        return None;
    }
    Some(roller_distance_mm * angle_degrees.to_radians().sin())
}

/// Measured sine-bar angle in degrees from roller distance and gauge-block height.
pub fn sine_bar_angle_degrees(roller_distance_mm: f64, gauge_height_mm: f64) -> Option<f64> {
    if !positive(roller_distance_mm)
        || !nonnegative(gauge_height_mm)
        || gauge_height_mm > roller_distance_mm
    {
        return None;
    }
    Some((gauge_height_mm / roller_distance_mm).asin().to_degrees())
}

/// Convert a legacy N1–N12 surface finish grade to its nominal Ra in micrometres.
pub fn roughness_grade_ra_um(grade: u8) -> Option<f64> {
    const RA_UM: [f64; 12] = [
        0.025, 0.05, 0.1, 0.2, 0.4, 0.8, 1.6, 3.2, 6.3, 12.5, 25.0, 50.0,
    ];
    RA_UM.get(usize::from(grade.checked_sub(1)?)).copied()
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoughnessProfile {
    /// Arithmetic mean of the absolute heights from the mean line.
    pub ra_um: f64,
    /// Root mean square height from the mean line.
    pub rq_um: f64,
    /// Difference between the highest and lowest measured points.
    pub total_height_um: f64,
}

/// Calculate statistics for an already levelled and filtered, uniformly sampled profile.
/// Heights are offsets from the established mean line, in micrometres. The
/// caller supplies that preprocessing and the sample spacing and length.
pub fn sampled_profile(samples_um: &[f64]) -> Option<RoughnessProfile> {
    let (&first, rest) = samples_um.split_first()?;
    if !samples_um.iter().all(|sample| sample.is_finite()) {
        return None;
    }
    let (low, high) = rest.iter().fold((first, first), |(low, high), &value| {
        (low.min(value), high.max(value))
    });
    let scale = low.abs().max(high.abs());
    let squared_scale = if scale > 0.0 { scale } else { 1.0 };
    let count = samples_um.len() as f64;
    let ra_um = samples_um.iter().map(|v| v.abs() / count).sum();
    let mean_square: f64 = samples_um
        .iter()
        .map(|v| (v / squared_scale).powi(2) / count)
        .sum();
    Some(RoughnessProfile {
        ra_um: finite(ra_um)?,
        rq_um: finite(scale * mean_square.sqrt())?,
        total_height_um: finite(high - low)?,
    })
}
