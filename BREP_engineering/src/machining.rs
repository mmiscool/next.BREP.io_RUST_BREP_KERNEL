//! Speeds, feeds, cutting times, and geometric material-removal rates.
//!
//! Cutting speed uses m/min. Linear feed uses mm/min. Material removal rates
//! use mm³/min. See Machinery's Handbook, 27th ed., pp. 1016–1017 and CD p. 3042.

use crate::{finite, nonnegative, positive};
use std::f64::consts::{PI, TAU};

/// Convert cutting speed and tool or work diameter to spindle revolutions per minute.
pub fn spindle_rpm(cutting_speed_m_min: f64, diameter_mm: f64) -> Option<f64> {
    if !nonnegative(cutting_speed_m_min) || !positive(diameter_mm) {
        return None;
    }
    finite((cutting_speed_m_min / diameter_mm) * (1000.0 / PI))
}

/// Peripheral cutting speed at the given diameter and spindle RPM.
pub fn cutting_speed_m_min(rpm: f64, diameter_mm: f64) -> Option<f64> {
    if !nonnegative(rpm) || !positive(diameter_mm) {
        return None;
    }
    finite((PI / 1000.0) * diameter_mm * rpm)
}

/// Linear feed from spindle speed and feed per revolution.
pub fn feed_mm_min(rpm: f64, feed_per_rev_mm: f64) -> Option<f64> {
    if !nonnegative(rpm) || !nonnegative(feed_per_rev_mm) {
        return None;
    }
    finite(rpm * feed_per_rev_mm)
}

/// Linear milling feed from chip load and the number of effective cutting teeth.
pub fn milling_feed_mm_min(rpm: f64, teeth: u32, feed_per_tooth_mm: f64) -> Option<f64> {
    if teeth == 0 {
        return None;
    }
    feed_mm_min(rpm, f64::from(teeth) * feed_per_tooth_mm)
}

/// Feed per tooth from a milling feed and spindle speed.
pub fn milling_feed_per_tooth_mm(feed_mm_min: f64, rpm: f64, teeth: u32) -> Option<f64> {
    if !nonnegative(feed_mm_min) || !positive(rpm) || teeth == 0 {
        return None;
    }
    finite((feed_mm_min / f64::from(teeth)) / rpm)
}

/// Axis feed synchronized to a thread's lead. Lead equals pitch times starts.
pub fn threading_feed_mm_min(rpm: f64, pitch_mm: f64, starts: u32) -> Option<f64> {
    if !positive(pitch_mm) || starts == 0 {
        return None;
    }
    feed_mm_min(rpm, f64::from(starts) * pitch_mm)
}

/// Time at constant feed for the supplied travel, including any caller-supplied approach or overrun.
pub fn cutting_time_min(travel_mm: f64, feed_mm_min: f64) -> Option<f64> {
    if !nonnegative(travel_mm) || !positive(feed_mm_min) {
        return None;
    }
    finite(travel_mm / feed_mm_min)
}

/// Full-diameter drilling rate. Uses the cylindrical cross-section after the point enters.
pub fn drilling_removal_mm3_min(diameter_mm: f64, feed_mm_min: f64) -> Option<f64> {
    if !positive(diameter_mm) || !nonnegative(feed_mm_min) {
        return None;
    }
    finite(PI * (diameter_mm / 2.0).powi(2) * feed_mm_min)
}

/// Milling rate for constant radial and axial engagement.
pub fn milling_removal_mm3_min(
    radial_engagement_mm: f64,
    axial_engagement_mm: f64,
    feed_mm_min: f64,
) -> Option<f64> {
    if ![radial_engagement_mm, axial_engagement_mm, feed_mm_min]
        .into_iter()
        .all(nonnegative)
    {
        return None;
    }
    finite(radial_engagement_mm * axial_engagement_mm * feed_mm_min)
}

/// Turning rate from the exact area of the removed annulus and the axial feed.
/// `stock_diameter_mm` is the diameter before cutting.
pub fn turning_removal_mm3_min(
    stock_diameter_mm: f64,
    radial_depth_mm: f64,
    axial_feed_mm_min: f64,
) -> Option<f64> {
    if !positive(stock_diameter_mm)
        || !nonnegative(radial_depth_mm)
        || radial_depth_mm > stock_diameter_mm / 2.0
        || !nonnegative(axial_feed_mm_min)
    {
        return None;
    }
    finite(PI * radial_depth_mm * (stock_diameter_mm - radial_depth_mm) * axial_feed_mm_min)
}

/// Mechanical spindle power in watts from shaft torque and rotational speed.
pub fn spindle_power_w(torque_nm: f64, rpm: f64) -> Option<f64> {
    if !nonnegative(torque_nm) || !nonnegative(rpm) {
        return None;
    }
    finite((TAU / 60.0) * torque_nm * rpm)
}
