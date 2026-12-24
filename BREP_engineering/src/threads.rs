//! Common ISO metric coarse (ISO 261) and Unified inch (ASME B1.1) threads.

use crate::MM_PER_INCH;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThreadSeries {
    MetricCoarse,
    UnifiedCoarse,
    UnifiedFine,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThreadSize {
    pub designation: &'static str,
    pub series: ThreadSeries,
    pub major_diameter_mm: f64,
    pub pitch_mm: f64,
    /// A drill diameter for a cutting tap. Form taps require different sizes.
    pub cut_tap_drill_mm: f64,
}

impl ThreadSize {
    /// Basic pitch diameter of a 60° thread, before tolerance and allowance.
    pub fn basic_pitch_diameter_mm(self) -> f64 {
        self.major_diameter_mm - (3.0 * 3.0_f64.sqrt() / 8.0) * self.pitch_mm
    }

    /// Theoretical cutting-tap hole before rounding to a commercial drill.
    /// `fraction` is the desired fraction of full thread, from 0 to 1.
    pub fn theoretical_cut_tap_drill_mm(self, fraction: f64) -> Option<f64> {
        if !(0.0..=1.0).contains(&fraction) {
            return None;
        }
        Some(self.major_diameter_mm - (5.0 * 3.0_f64.sqrt() / 8.0) * self.pitch_mm * fraction)
    }
}

const fn metric(designation: &'static str, diameter: f64, pitch: f64, drill: f64) -> ThreadSize {
    ThreadSize {
        designation,
        series: ThreadSeries::MetricCoarse,
        major_diameter_mm: diameter,
        pitch_mm: pitch,
        cut_tap_drill_mm: drill,
    }
}

const fn unified(
    designation: &'static str,
    series: ThreadSeries,
    diameter: f64,
    tpi: u32,
    drill: f64,
) -> ThreadSize {
    ThreadSize {
        designation,
        series,
        major_diameter_mm: diameter * MM_PER_INCH,
        pitch_mm: MM_PER_INCH / tpi as f64,
        cut_tap_drill_mm: drill * MM_PER_INCH,
    }
}

use ThreadSeries::{UnifiedCoarse as UNC, UnifiedFine as UNF};

/// Selected shop sizes from M1.6 to M24 and #4 to 1/2 inch.
/// Drill selections and percentage formula reference Machinery's Handbook,
/// 27th ed., pp. 1934 and 1937 (cutting taps).
pub const THREAD_SIZES: &[ThreadSize] = &[
    metric("M1.6x0.35", 1.6, 0.35, 1.25),
    metric("M2x0.4", 2.0, 0.4, 1.6),
    metric("M2.5x0.45", 2.5, 0.45, 2.05),
    metric("M3x0.5", 3.0, 0.5, 2.5),
    metric("M3.5x0.6", 3.5, 0.6, 2.9),
    metric("M4x0.7", 4.0, 0.7, 3.3),
    metric("M5x0.8", 5.0, 0.8, 4.2),
    metric("M6x1", 6.0, 1.0, 5.0),
    metric("M7x1", 7.0, 1.0, 6.0),
    metric("M8x1.25", 8.0, 1.25, 6.8),
    metric("M10x1.5", 10.0, 1.5, 8.5),
    metric("M12x1.75", 12.0, 1.75, 10.2),
    metric("M14x2", 14.0, 2.0, 12.0),
    metric("M16x2", 16.0, 2.0, 14.0),
    metric("M18x2.5", 18.0, 2.5, 15.5),
    metric("M20x2.5", 20.0, 2.5, 17.5),
    metric("M22x2.5", 22.0, 2.5, 19.5),
    metric("M24x3", 24.0, 3.0, 21.0),
    unified("#4-40 UNC", UNC, 0.112, 40, 0.089),
    unified("#4-48 UNF", UNF, 0.112, 48, 0.0935),
    unified("#6-32 UNC", UNC, 0.138, 32, 0.1065),
    unified("#6-40 UNF", UNF, 0.138, 40, 0.113),
    unified("#8-32 UNC", UNC, 0.164, 32, 0.136),
    unified("#8-36 UNF", UNF, 0.164, 36, 0.136),
    unified("#10-24 UNC", UNC, 0.190, 24, 0.1495),
    unified("#10-32 UNF", UNF, 0.190, 32, 0.159),
    unified("#12-24 UNC", UNC, 0.216, 24, 0.177),
    unified("#12-28 UNF", UNF, 0.216, 28, 0.182),
    unified("1/4-20 UNC", UNC, 0.25, 20, 0.201),
    unified("1/4-28 UNF", UNF, 0.25, 28, 0.213),
    unified("5/16-18 UNC", UNC, 5.0 / 16.0, 18, 0.257),
    unified("5/16-24 UNF", UNF, 5.0 / 16.0, 24, 0.272),
    unified("3/8-16 UNC", UNC, 3.0 / 8.0, 16, 5.0 / 16.0),
    unified("3/8-24 UNF", UNF, 3.0 / 8.0, 24, 0.332),
    unified("7/16-14 UNC", UNC, 7.0 / 16.0, 14, 0.368),
    unified("7/16-20 UNF", UNF, 7.0 / 16.0, 20, 25.0 / 64.0),
    unified("1/2-13 UNC", UNC, 0.5, 13, 27.0 / 64.0),
    unified("1/2-20 UNF", UNF, 0.5, 20, 29.0 / 64.0),
];

/// Look up a catalog designation, ignoring ASCII case and outer whitespace.
/// Metric designations also accept the multiplication sign in place of `x`.
pub fn thread_size(designation: &str) -> Option<&'static ThreadSize> {
    let designation = designation.trim().replace('×', "x");
    THREAD_SIZES
        .iter()
        .find(|thread| thread.designation.eq_ignore_ascii_case(&designation))
}

/// ISO 724 basic dimensions for the specified 60° metric thread.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MetricThreadProfile {
    pub pitch_diameter_mm: f64,
    pub internal_minor_diameter_mm: f64,
    /// External minor diameter d3 on the design profile.
    pub external_minor_diameter_mm: f64,
}

impl MetricThreadProfile {
    /// Nominal tensile stress area from the mean of the pitch and external minor diameters.
    pub fn tensile_stress_area_mm2(self) -> f64 {
        let mean = self.pitch_diameter_mm / 2.0 + self.external_minor_diameter_mm / 2.0;
        std::f64::consts::PI / 4.0 * mean.powi(2)
    }
}

/// Calculate the ISO 724 basic and design-profile diameters from nominal diameter and pitch.
/// Accepts metric coarse or fine inputs before tolerances and allowances.
pub fn metric_thread_profile(major_diameter_mm: f64, pitch_mm: f64) -> Option<MetricThreadProfile> {
    if !crate::positive(major_diameter_mm) || !crate::positive(pitch_mm) {
        return None;
    }
    let triangle_height = (3.0_f64.sqrt() / 2.0) * pitch_mm;
    let external_minor_diameter_mm = major_diameter_mm - (17.0 / 12.0) * triangle_height;
    crate::positive(external_minor_diameter_mm).then_some(MetricThreadProfile {
        pitch_diameter_mm: major_diameter_mm - 0.75 * triangle_height,
        internal_minor_diameter_mm: major_diameter_mm - 1.25 * triangle_height,
        external_minor_diameter_mm,
    })
}

/// Wire diameter that contacts the pitch line of a 60° thread in an axial section.
pub fn best_measurement_wire_mm(pitch_mm: f64) -> Option<f64> {
    if !crate::positive(pitch_mm) {
        return None;
    }
    Some(pitch_mm / 3.0_f64.sqrt())
}

fn wire_allowance_mm(pitch_mm: f64, wire_diameter_mm: f64) -> Option<f64> {
    if !crate::positive(pitch_mm) || !crate::positive(wire_diameter_mm) {
        return None;
    }
    crate::finite(3.0 * wire_diameter_mm - (3.0_f64.sqrt() / 2.0) * pitch_mm)
}

/// Expected distance over three wires for a 60° external thread. This uses
/// axial geometry, with rigid wires sized to make contact on the flanks.
pub fn measurement_over_wires_mm(
    pitch_diameter_mm: f64,
    pitch_mm: f64,
    wire_diameter_mm: f64,
) -> Option<f64> {
    if !crate::positive(pitch_diameter_mm) {
        return None;
    }
    let over_wires = pitch_diameter_mm + wire_allowance_mm(pitch_mm, wire_diameter_mm)?;
    crate::positive(over_wires).then_some(over_wires)
}

/// Pitch diameter from a measurement over three wires under the same assumptions
/// as [`measurement_over_wires_mm`].
pub fn pitch_diameter_from_wires_mm(
    over_wires_mm: f64,
    pitch_mm: f64,
    wire_diameter_mm: f64,
) -> Option<f64> {
    if !crate::positive(over_wires_mm) {
        return None;
    }
    let pitch_diameter = over_wires_mm - wire_allowance_mm(pitch_mm, wire_diameter_mm)?;
    crate::positive(pitch_diameter).then_some(pitch_diameter)
}
