//! A section that leaves a boundary edge and comes back to it is its own path.
//!
//! Shared-section reuse swaps a section piece for the sub-arc of a boundary
//! edge between the piece's two ends when the two lie within a band of one
//! another that is set by the solids' size. That is right for a section that
//! retraces the edge a hair off it. It is wrong for a small closed section cut
//! in two by the edge: each half lies within the band of the edge only because
//! the whole section is small, and swapping both halves for the edge drops the
//! cut from both faces.
//!
//! Cause: a block bored from opposite faces by two ball-ended drills whose
//! ball ends just open into one another. The throat is a circle of radius
//! 2·√(depth·radius), cut into two half circles by the ball faces' seam
//! meridians. With the throat under a thousandth of the block both halves were
//! swapped for the seam's sub-arc and the bores came back apart, valid, their
//! caps passing through one another.
//!
//! The rule reads two things. The shape: a copy of the edge stays close to it
//! against the distance between its ends, a path of its own does not. And the
//! edge: a section lies on both of its faces, so an edge that leaves the other
//! face between the piece's ends is not the section, while one that stays on
//! it is, however the fitted piece wanders between two surfaces that touch
//! there (a bar entering a pipe bend of its own bore: the fit strays 3.7e-4
//! over 2.3e-3 where the two are 3e-9 apart, and keeping it made a sliver
//! face). It only ever keeps a cut that would have been dropped; it never
//! swaps a piece that today keeps its cut, and an edge it cannot read against
//! the other face is swapped as today.
//!
//! Not here: a bar in the operands' resolution (a piece ten resolutions off
//! the sub-arc kept as its own path whatever its span). Tried, it kept the
//! sliver sections that ride a real edge (a pin a thousandth off its bore:
//! 1e-3 off the wall's seam over a span of 6), and that build went from right
//! to refused. Those need the band itself mended, not this hook.

use super::*;

/// `BREP_IMPRINT_SECTION_OWN_PATH`: a section that bulges off a boundary
/// edge's sub-arc keeps its own cut (on by default).
fn switched_on() -> bool {
    crate::switch!("BREP_IMPRINT_SECTION_OWN_PATH", true)
}

/// The most a copy of an edge may stand off it, as a fraction of the distance
/// between its ends. A section that grazes an edge it retraces is off it by
/// thousandths of its span; a half circle is off its chord by half of it.
const BULGE: f64 = 1.0 / 16.0;

/// Whether a section piece that stands `deviation` off a boundary edge's
/// sub-arc `arc`, over the distance `chord` between its ends, is a path of its
/// own: it bulges off the edge, and the edge leaves one of the `others`, the
/// surfaces of the piece's faces that the edge does not bound, by over `weld`.
pub(super) fn is_own_path<'a>(deviation: f64, chord: f64, arc: &NurbsCurve, others: impl Iterator<Item = &'a NurbsSurface>, weld: f64) -> bool {
    if !(switched_on() && bulges(deviation, chord)) {
        return false;
    }
    let own = leaves(off_surfaces(arc, others), weld);
    if own && crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("section own path: {deviation:.3e} off the edge over {chord:.3e}");
    }
    own
}

/// The most `arc` stands off any of `surfaces` at seven stations within it;
/// `None` where a station or a foot cannot be read, or there is no surface.
fn off_surfaces<'a>(arc: &NurbsCurve, surfaces: impl Iterator<Item = &'a NurbsSurface>) -> Option<f64> {
    let [t0, t1] = arc.domain().ok()?;
    let stations = (1..8).map(|k| arc.evaluate(t0 + (t1 - t0) * f64::from(k) / 8.0)).collect::<Result<Vec<_>, _>>().ok()?;
    let mut worst = None;
    for surface in surfaces {
        for &station in &stations {
            let off = project_point_to_surface(surface, station).ok()?.distance;
            worst = Some(off.max(worst.unwrap_or(0.0)));
        }
    }
    worst
}

/// Whether an edge `off` a face has left it: only a length past `weld` has.
fn leaves(off: Option<f64>, weld: f64) -> bool {
    off.is_some_and(|off| off.is_finite() && weld.is_finite() && off > weld)
}

fn bulges(deviation: f64, chord: f64) -> bool {
    deviation.is_finite() && chord.is_finite() && chord > 0.0 && deviation > BULGE * chord
}

