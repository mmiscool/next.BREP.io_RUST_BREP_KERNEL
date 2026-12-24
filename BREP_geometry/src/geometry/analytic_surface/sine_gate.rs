//! Tilt and branch gates of the exact analytic section lanes.
//!
//! The perpendicular-plane lanes admit a plane when `|n · axis| >= 1 - 1e-12`, a tilt of up
//! to 1.41e-6 rad, then return circles square to the axis. A circle of radius `r` centred at
//! `c` on the axis is then off the plane by up to `|n · (c - o)| + r |n × axis|`, which passes
//! the 1e-7 model tolerance at `r = 50` for any tilt above 2e-9 (geom-a-02, CONFIRMED). The
//! near-cylinder frustum rule picks the cylinder branch for `Δρ` up to `sqrt(64 ε h ρ)`, about
//! 1.2e-5 at `h = ρ = 100`, so the returned section is off the frustum by up to `Δρ`
//! (geom-a-04, CONFIRMED).
//!
//! These are wrong-answer fixes, so no switch here ever returns a legacy answer that its own
//! check rejects: a legacy answer is returned only when it is provably within tolerance (then
//! it is bit-identical to today), and otherwise the lane declines to the general marcher (the
//! route every wider tilt already takes) or to the other exact branch, which is checked too.
//!
//! - `BREP_PERPENDICULAR_PLANE_SINE_GATE` (1a, mode, default on (`=0` off)): the plane x revolution,
//!   plane x ruled revolution and plane x torus perpendicular lanes return their circles only
//!   when the closed-form distance of every circle (and, for a "provably empty" verdict, of the
//!   carrier's widest circle) to the plane is within tolerance. Otherwise ruled carriers take
//!   their exact oblique conic, and the torus and general revolution decline (`None`).
//! - `BREP_COAXIAL_SINE_GATE` (1b, mode, default on (`=0` off)): two revolutions about one axis are
//!   admitted on `|cos| >= 1 - 1e-9` (a tilt of 4.5e-5 rad) and an axis offset of `1e-9` times
//!   their largest coordinate, and the section arcs are swept about the first axis with nothing
//!   checked on the second surface (geom-a-01). An axial plane is admitted on an absolute
//!   1e-9 sine (geom-a-09). With the switch on, a pair whose tilt times reach and axis offset
//!   are within tolerance (64 ulp of the coordinates for the offset) is admitted as today; any
//!   other pair the legacy gate admits keeps its answer only when every curve lies on the
//!   second carrier (or the plane) at stations, and otherwise declines. The coaxial lane's
//!   near-axis drop and duplicate merge use `max(10 tol, 64 ulp(|coordinates|))`, not `1e-9`
//!   of the largest coordinate, which merged circles 1e-3 apart at 1e6.
//! - `BREP_FRUSTUM_BRANCH_BY_TOLERANCE` (1c, mode, default on (`=0` off)): a frustum whose radii differ by
//!   more than the tolerance is no longer read as a cylinder. Its cone-branch section is taken
//!   when it lies on both carriers; else the legacy cylinder section when it does; else the lane
//!   declines.
//!
//! `=check` on either switch keeps today's answer and prints one
//! `sine_gate check site=<site> deviation=<d> tolerance=<t>` line per pair the gate would
//! change, for the census. [`census`] counts the pairs each site rejected, in every mode.
use std::sync::atomic::{AtomicUsize, Ordering};

use crate::env_read::Mode;
use crate::tolerance::sine_between;
use crate::{NurbsCurve, Vec3};

use super::RevolutionFrame;

/// The 1a switch's name.
#[allow(dead_code)]
pub(super) const PERPENDICULAR: &str = "BREP_PERPENDICULAR_PLANE_SINE_GATE";
/// The 1b switch's name.
#[allow(dead_code)]
pub(super) const COAXIAL: &str = "BREP_COAXIAL_SINE_GATE";
/// The 1c switch's name.
#[allow(dead_code)]
pub(super) const FRUSTUM: &str = "BREP_FRUSTUM_BRANCH_BY_TOLERANCE";


/// The 1a mode (`BREP_PERPENDICULAR_PLANE_SINE_GATE`, default on (`=0` off)).
pub(super) fn perpendicular_mode() -> Mode {
    crate::mode_switch!("BREP_PERPENDICULAR_PLANE_SINE_GATE", true)
}

/// The 1b mode (`BREP_COAXIAL_SINE_GATE`, default on (`=0` off)).
pub(super) fn coaxial_mode() -> Mode {
    crate::mode_switch!("BREP_COAXIAL_SINE_GATE", true)
}

/// The 1c mode (`BREP_FRUSTUM_BRANCH_BY_TOLERANCE`, default on (`=0` off)).
pub(super) fn frustum_mode() -> Mode {
    crate::mode_switch!("BREP_FRUSTUM_BRANCH_BY_TOLERANCE", true)
}


/// The sites a gate can reject at, in [`census`] order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Site {
    PerpendicularRevolution,
    PerpendicularRuled,
    PerpendicularTorus,
    FrustumSection,
    FrustumArc,
    CoaxialRevolutions,
    AxialPlane,
}

const SITES: [Site; 7] = [
    Site::PerpendicularRevolution,
    Site::PerpendicularRuled,
    Site::PerpendicularTorus,
    Site::FrustumSection,
    Site::FrustumArc,
    Site::CoaxialRevolutions,
    Site::AxialPlane,
];

impl Site {
    fn name(self) -> &'static str {
        match self {
            Site::PerpendicularRevolution => "perpendicular_revolution",
            Site::PerpendicularRuled => "perpendicular_ruled",
            Site::PerpendicularTorus => "perpendicular_torus",
            Site::FrustumSection => "frustum_section",
            Site::FrustumArc => "frustum_arc",
            Site::CoaxialRevolutions => "coaxial_revolutions",
            Site::AxialPlane => "axial_plane",
        }
    }
}

static REJECTS: [AtomicUsize; 7] = [const { AtomicUsize::new(0) }; 7];

/// How many pairs each site's gate has rejected in this process (any mode but off).
pub fn census() -> Vec<(&'static str, usize)> {
    SITES.iter().map(|site| (site.name(), REJECTS[*site as usize].load(Ordering::Relaxed))).collect()
}

fn record(mode: Mode, site: Site, deviation: f64, tolerance: f64) {
    REJECTS[site as usize].fetch_add(1, Ordering::Relaxed);
    if mode == Mode::Check {
        eprintln!(
            "sine_gate check site={} deviation={deviation:.3e} tolerance={tolerance:.3e}",
            site.name()
        );
    } else if crate::profile::profile_enabled() {
        crate::profile_line!(
            "sine_gate on site={} deviation={deviation:.3e} tolerance={tolerance:.3e}",
            site.name()
        );
    }
}

/// The largest distance from the plane `(plane_origin, normal)` of a circle of `radius` centred
/// at `center` in the plane square to `axis`: `|n · (c - o)| + r |n × axis|`, exact for a full
/// circle and an upper bound for any arc of it. NaN for a degenerate direction.
pub(super) fn circle_off_plane(normal: Vec3, plane_origin: Vec3, center: Vec3, axis: Vec3, radius: f64) -> f64 {
    let normal_length = normal.length();
    center.sub(plane_origin).dot(normal).abs() / normal_length + radius.abs() * sine_between(normal, axis)
}

/// 1a's verdict on a perpendicular lane's answer whose worst circle is `deviation` off the
/// plane: `true` to return today's answer, `false` to decline. Off and check always keep it;
/// check and on count and report a rejection. A NaN deviation is a rejection.
pub(super) fn perpendicular_keeps(mode: Mode, site: Site, deviation: f64, tolerance: f64) -> bool {
    if mode == Mode::Off || deviation <= tolerance {
        return true;
    }
    record(mode, site, deviation, tolerance);
    mode == Mode::Check
}

/// 1a for a "provably empty" verdict at axial height `z` (read at the plane's origin) against
/// the band `[low, high]` of a carrier of widest radius `reach`: the verdict holds when the
/// plane is within tolerance of the square plane over the whole carrier, or when the band is
/// missed by more than the plane's axial wobble over the carrier.
#[allow(clippy::too_many_arguments)]
pub(super) fn empty_keeps(
    mode: Mode,
    site: Site,
    normal: Vec3,
    plane_origin: Vec3,
    frame: &RevolutionFrame,
    z: f64,
    band: [f64; 2],
    reach: f64,
    tolerance: f64,
) -> bool {
    if mode == Mode::Off {
        return true;
    }
    let center = frame.origin.add(frame.axis.scale(z));
    let deviation = circle_off_plane(normal, plane_origin, center, frame.axis, reach);
    if deviation <= tolerance {
        return true;
    }
    let alignment = normal.dot(frame.axis).abs() / normal.length();
    let miss = (band[0] - z).max(z - band[1]);
    if miss * alignment > deviation + tolerance {
        return true;
    }
    perpendicular_keeps(mode, site, deviation, tolerance)
}

/// The 1c decision for a frustum the legacy rule reads as a cylinder.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum FrustumBranch {
    /// Today's branch choice.
    Legacy,
    /// The radii differ by more than the tolerance: try the cone branch, check both.
    ConeFirst,
}

/// 1c: called only where the legacy rule took the cylinder branch for radii that are not
/// equal to 1e-12. `ConeFirst` when the switch is on and `|rho1 - rho0| > tolerance`.
pub(super) fn frustum_branch(mode: Mode, site: Site, rho0: f64, rho1: f64, tolerance: f64) -> FrustumBranch {
    let delta = (rho1 - rho0).abs();
    if mode == Mode::Off || delta <= tolerance {
        return FrustumBranch::Legacy;
    }
    record(mode, site, delta, tolerance);
    if mode == Mode::Check {
        FrustumBranch::Legacy
    } else {
        FrustumBranch::ConeFirst
    }
}

/// Stations per curve [`section_on_frustum`] reads.
pub(super) const SECTION_STATIONS: usize = 8;

/// True when `curve` lies within `tolerance` of the plane and of the frustum
/// `rho(z) = rho0 + (rho1 - rho0) z / height` about `frame`, at `SECTION_STATIONS + 1`
/// stations. False on any unreadable station.
#[allow(clippy::too_many_arguments)]
pub(super) fn curve_on_frustum(
    curve: &NurbsCurve,
    plane_origin: Vec3,
    normal: Vec3,
    frame: &RevolutionFrame,
    rho0: f64,
    rho1: f64,
    height: f64,
    tolerance: f64,
) -> bool {
    let Ok([d0, d1]) = curve.domain() else { return false };
    let Ok(normal) = normal.normalized() else { return false };
    let slope = if height == 0.0 { 0.0 } else { (rho1 - rho0) / height };
    for step in 0..=SECTION_STATIONS {
        let Ok(point) = curve.evaluate(d0 + (d1 - d0) * (step as f64 / SECTION_STATIONS as f64)) else {
            return false;
        };
        let delta = point.sub(frame.origin);
        let axial = delta.dot(frame.axis);
        let radial = delta.sub(frame.axis.scale(axial)).length();
        let off_ruled = (radial - (rho0 + slope * axial).abs()).abs();
        let off_plane = point.sub(plane_origin).dot(normal).abs();
        if !(off_ruled <= tolerance && off_plane <= tolerance) {
            return false;
        }
    }
    true
}

/// 1c's choice between a frustum section built by the cone branch and the legacy cylinder
/// branch's: the cone's when it lies on both carriers, else the legacy one when it does, else
/// `None` (the marcher). An empty answer is kept only when both branches agree it is empty.
pub(super) fn choose_frustum_section(
    cone: Option<Vec<NurbsCurve>>,
    legacy: impl FnOnce() -> Option<Vec<NurbsCurve>>,
    on_both: impl Fn(&NurbsCurve) -> bool,
) -> Option<Vec<NurbsCurve>> {
    let cone_empty = matches!(&cone, Some(curves) if curves.is_empty());
    if let Some(curves) = cone {
        if !curves.is_empty() && curves.iter().all(&on_both) {
            return Some(curves);
        }
    }
    let legacy = legacy()?;
    if legacy.is_empty() {
        return cone_empty.then_some(legacy);
    }
    legacy.iter().all(&on_both).then_some(legacy)
}

/// The ulp count 1b allows for an axis offset read at the coordinates' magnitude.
pub(super) const COAXIAL_OFFSET_ULPS: f64 = 64.0;

/// 1b's offset band: `max(tolerance, 64 ulp(magnitude))`.
pub(super) fn coaxial_offset_band(tolerance: f64, magnitude: f64) -> f64 {
    tolerance.max(COAXIAL_OFFSET_ULPS * f64::EPSILON * magnitude.abs())
}

/// 1b's near-axis drop and duplicate-merge floor: `max(10 tol, 64 ulp(magnitude))`.
pub(super) fn coaxial_radius_floor(tolerance: f64, magnitude: f64) -> f64 {
    (10.0 * tolerance).max(COAXIAL_OFFSET_ULPS * f64::EPSILON * magnitude.abs())
}

/// The largest distance from `pivot` of the control points of `surfaces`, dehomogenised: the
/// reach over which a tilt about `pivot` moves the geometry.
pub(super) fn reach_from(pivot: Vec3, surfaces: &[&crate::NurbsSurface]) -> f64 {
    let mut reach = 0.0_f64;
    for surface in surfaces {
        for control in surface.control_points.iter().flatten() {
            match control.point() {
                Ok(point) => reach = reach.max(point.sub(pivot).length()),
                Err(_) => return f64::NAN,
            }
        }
    }
    reach
}

/// 1b in `=check`: report a pair the tight gate does not admit, with its measured worst
/// station distance, whether or not that is within tolerance (the plan's step-0 census).
pub(super) fn note_loose(mode: Mode, site: Site, worst: f64, tolerance: f64) {
    if mode == Mode::Check {
        eprintln!("sine_gate check site={}_loose worst={worst:.3e} tolerance={tolerance:.3e}", site.name());
    }
}

/// 1b's tight admission: the tilt between the axes over `reach` and the axis offset are both
/// within their bands. False on NaN.
pub(super) fn coaxial_tight(a: Vec3, b: Vec3, reach: f64, offset: f64, tolerance: f64, magnitude: f64) -> bool {
    crate::tolerance::tilt_within(a, b, reach, tolerance) && offset <= coaxial_offset_band(tolerance, magnitude)
}

/// Stations per curve [`curves_on_surface`] and [`curves_on_plane`] read.
pub(super) const COAXIAL_STATIONS: usize = 8;

fn curve_stations(curve: &NurbsCurve) -> Option<Vec<Vec3>> {
    let [d0, d1] = curve.domain().ok()?;
    (0..=COAXIAL_STATIONS)
        .map(|i| curve.evaluate(d0 + (d1 - d0) * i as f64 / COAXIAL_STATIONS as f64).ok())
        .collect()
}

/// The worst distance of any curve station to `surface` (projection), NaN when a station or a
/// projection is unreadable. 0 for no curves.
pub(super) fn worst_off_surface(curves: &[NurbsCurve], surface: &crate::NurbsSurface) -> f64 {
    let mut worst = 0.0_f64;
    for curve in curves {
        let Some(points) = curve_stations(curve) else { return f64::NAN };
        for point in points {
            match crate::projection::project_point_to_surface(surface, point) {
                Ok(foot) if foot.distance.is_finite() => worst = worst.max(foot.distance),
                _ => return f64::NAN,
            }
        }
    }
    worst
}

/// The worst distance of any curve station to the plane, NaN when unreadable.
pub(super) fn worst_off_plane(curves: &[NurbsCurve], plane_origin: Vec3, normal: Vec3) -> f64 {
    let Ok(normal) = normal.normalized() else { return f64::NAN };
    let mut worst = 0.0_f64;
    for curve in curves {
        let Some(points) = curve_stations(curve) else { return f64::NAN };
        for point in points {
            worst = worst.max(point.sub(plane_origin).dot(normal).abs());
        }
    }
    worst
}

