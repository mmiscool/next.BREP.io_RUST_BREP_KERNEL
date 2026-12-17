use super::*;


pub const MAX_EDGE_SPANS: usize = 512;
pub(super) const MAX_REFINE_PASSES: usize = 12;

thread_local! {
    static EXPORT_ANGLE: std::cell::Cell<Option<f64>> = const { std::cell::Cell::new(None) };
}

pub(super) fn export_angle() -> Option<f64> {
    EXPORT_ANGLE.get()
}

pub(super) struct ExportAngleScope(Option<f64>);

impl ExportAngleScope {
    pub(super) fn set(angle: Option<f64>) -> Self {
        Self(EXPORT_ANGLE.replace(angle))
    }
}

impl Drop for ExportAngleScope {
    fn drop(&mut self) {
        EXPORT_ANGLE.set(self.0);
    }
}

pub(super) fn export_chord_for_radius(chord: f64, radius: f64) -> f64 {
    export_angle().map_or(chord, |angle| chord.min(radius * 2.0 * (angle / 4.0).sin().powi(2)))
}

/// Curvature-adaptive (angular) interior refinement threshold, in radians —
/// the surface-normal-deviation analog of OpenCASCADE's 0.5-rad angular
/// deflection in `BRepMesh_IncrementalMesh(shape, linDefl, false, 0.5, false)`.
///
/// The chord criterion alone refines by 3D sag, so at a fine (small-relative)
/// chord tolerance a curved face is already dense while at a coarse one it
/// facets. This adds a FLOOR on interior curved-face density: an interior
/// edge is also split when the surface normal swings more than `ANGULAR_TOL`
/// across it, regardless of how little the chord sags. Applied to face
/// INTERIOR edges only (shared boundary/seam edges are never split), so both
/// faces of every shared edge keep identical samples — the watertight
/// guarantee is untouched. Purely a function of the face surface and the two
/// endpoint uvs (symmetric in the endpoints), so it is deterministic and
/// independent of edge iteration order — the serial==parallel face-stride
/// fingerprint holds. `MAX_REFINE_PASSES` bounds the total work (each pass
/// halves an edge's normal swing, so it converges in a few passes).
pub(super) const ANGULAR_TOL_LEGACY: f64 = 0.35;

/// `BREP_TESS_ANGULAR_CAP` (default off): the
/// display angular caps fall from 0.35 rad (20 deg) to 10 deg per segment on curved edges
/// ([`edge_angular_tol`]) and face interiors ([`angular_tol`]), and the interior sag floor
/// from 1/4 to 1/16 of the chord, IN ADDITION to the chord. The chord comes from the
/// solid's distance from the origin, so a small bend far from it (a lead at 5 units with a
/// 0.1 bend) got a chord near its own sagitta and showed 17 deg facets. Floors: the edge
/// spans stay under [`MAX_EDGE_SPANS`] and face refinement under `MAX_REFINE_PASSES`;
/// the sag floor stops angular splitting once a segment sags under chord/16.
pub(super) const ANGULAR_CAP_DEFAULT: bool = false;
pub(super) const ANGULAR_CAP_DEGREES: f64 = 10.0;

/// The cap in radians: [`ANGULAR_CAP_DEGREES`], or `BREP_TESS_ANGULAR_CAP_DEG`
/// (a measurement knob for the cost of other caps; frozen builds take the const).
pub(super) fn angular_cap_radians() -> f64 {
    if let Some(angle) = export_angle() {
        return angle;
    }
    static CELL: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    *CELL.get_or_init(|| {
        let degrees = if brep_geometry::env_read::FROZEN {
            ANGULAR_CAP_DEGREES
        } else {
            brep_geometry::env_read::var("BREP_TESS_ANGULAR_CAP_DEG")
                .ok()
                .and_then(|value| value.parse::<f64>().ok())
                .filter(|degrees| *degrees >= 1.0 && *degrees <= 30.0)
                .unwrap_or(ANGULAR_CAP_DEGREES)
        };
        degrees.to_radians()
    })
}

pub(super) fn angular_cap_enabled() -> bool {
    export_angle().is_some() || crate::switch!("BREP_TESS_ANGULAR_CAP", ANGULAR_CAP_DEFAULT)
}

/// The face-interior angular threshold (radians): see [`ANGULAR_TOL_LEGACY`].
pub(super) fn angular_tol() -> f64 {
    if angular_cap_enabled() { angular_cap_radians() } else { ANGULAR_TOL_LEGACY }
}

/// Lower bound, as a fraction of the chord tolerance, on the 3D chord sag an
/// interior edge must still have for the angular criterion to keep splitting
/// it. A split quarters an edge's sag but only halves its normal swing, so on a
/// small, high-curvature feature the angular test alone would cascade several
/// levels deep. Once an edge sags less than this fraction of the chord target
/// it is already far flatter than the display needs, so angular refinement
/// stops there — bounding it to roughly one subdivision beyond the chord-driven
/// mesh (the primitives whose seed grid sits at ≈ chord sag keep their
/// curvature win; a pathological face cannot explode).
pub(super) const ANGULAR_SAG_FLOOR_LEGACY: f64 = 0.25;

/// The interior sag floor (fraction of the chord): see [`ANGULAR_SAG_FLOOR_LEGACY`].
pub(super) fn angular_sag_floor() -> f64 {
    if export_angle().is_some() {
        0.0
    } else if angular_cap_enabled() {
        0.0625
    } else {
        ANGULAR_SAG_FLOOR_LEGACY
    }
}

/// Curvature-adaptive (angular) EDGE-sampling threshold, in radians — the edge
/// analog of OpenCASCADE's scale-independent angular deflection.
///
/// The chord criterion in [`edge_fractions`] samples an edge purely by 3D chord
/// SAG, and the caller's chord tolerance is relative to the whole SOLID's scale
/// (`solid_scale × 1.5e-3`). For a small-radius circle on a large part that
/// chord is coarse relative to the radius, so only ~6–8 segments survive and the
/// circle renders as a polygon (the octagonal shaft / hexagonal head of a long
/// bolt). This adds an ANGULAR floor: an edge interval is also split when the
/// edge's own 3D-CURVE unit TANGENT rotates more than `EDGE_ANGULAR_TOL` across
/// it, so a circle gets ~`2π / EDGE_ANGULAR_TOL` segments at ANY radius, exactly
/// as OCC does.
///
/// WATERTIGHT-SAFE: the criterion is a pure function of the SHARED edge's 3D
/// curve (its tangent/curvature), evaluated at parameter values that depend only
/// on the interval fractions. It is symmetric in the endpoints and carries no
/// per-face dependence, so both adjacent faces still receive byte-identical
/// samples for the shared edge — unlike a surface-normal criterion, which
/// differs per face (that is why the interior fix above never touches edges).
/// Deterministic and independent of edge iteration order, so the serial==
/// parallel face-stride fingerprint holds. Bounded by `MAX_EDGE_SPANS`: the
/// total tangent rotation of an edge is finite (2π for a full circle → ~32
/// bisected segments), so a tiny high-curvature edge cannot explode.
pub(super) const EDGE_ANGULAR_TOL_LEGACY: f64 = 0.35;

/// The edge angular threshold (radians): see [`EDGE_ANGULAR_TOL_LEGACY`].
pub(super) fn edge_angular_tol() -> f64 {
    if angular_cap_enabled() { angular_cap_radians() } else { EDGE_ANGULAR_TOL_LEGACY }
}

/// Perpendicular distance from `point` to the segment [a, b] — the true
/// chordal deflection. Distance-to-midpoint would add the tangential offset
/// of non-uniform (rational) parameterizations and over-refine several-fold.
pub fn deflection_to_chord(point: Vec3, a: Vec3, b: Vec3) -> f64 {
    let ab = b.sub(a);
    let length_squared = ab.dot(ab);
    if length_squared <= 1e-30 {
        return point.sub(a).length();
    }
    let t = (point.sub(a).dot(ab) / length_squared).clamp(0.0, 1.0);
    point.sub(a.add(ab.scale(t))).length()
}

/// Adaptive fractions in [0, 1] over the edge's [t0, t1] range such that the
/// 3D chord between consecutive samples sags less than `chord_tolerance`.
///
/// The second return value is TRUE when [`MAX_EDGE_SPANS`] stopped the
/// subdivision before the chord criterion was satisfied — i.e. the returned
/// chain does NOT meet the tolerance. Callers use it to floor the interior
/// refinement of the adjacent faces: refining a face interior below the
/// accuracy its own boundary can express buys nothing and costs everything
/// (a 215-long ruled strip whose rails want ~7000 spans but are capped at 512
/// drove `refine_interior` to 500k triangles chasing a tolerance the rails
/// missed by ~180x).
pub fn edge_fractions(
    edge: &EdgeRecord,
    chord_tolerance: f64,
) -> Result<(Vec<f64>, bool), String> {
    edge_fractions_with_guard(edge, chord_tolerance, false)
}

fn edge_fractions_with_guard(
    edge: &EdgeRecord,
    chord_tolerance: f64,
    guard: bool,
) -> Result<(Vec<f64>, bool), String> {
    if edge.degenerate {
        return Ok((vec![0.0, 1.0], false));
    }
    let evaluate = |fraction: f64| -> Result<Vec3, String> {
        edge.curve
            .evaluate(edge.t0 + (edge.t1 - edge.t0) * fraction)
    };
    // Unit tangent of the edge's 3D curve at a fraction, or `None` where the
    // first derivative degenerates (a pole/cusp). A degenerate tangent is
    // treated as "within angle" below so a zero-length tangent never
    // force-splits — there the chord criterion governs.
    let angular_cos = edge_angular_tol().cos();
    let tangent = |fraction: f64| -> Result<Option<Vec3>, String> {
        let parameter = edge.t0 + (edge.t1 - edge.t0) * fraction;
        let (_, derivative) = edge.curve.deriv1(parameter)?;
        Ok(derivative.normalized().ok())
    };
    let mut fractions = vec![0.0, 1.0];
    // Seed every distinct interior knot of the represented span before the
    // bisection: midpoint chord deflection alone TERMINATES on S-shaped
    // multi-span fitted curves whose midpoint swings back near the chord
    // while interior spans wander — the sampled chain then short-circuits
    // whole lobes of the boundary and the face triangulates a region far
    // larger than its trim (the merged revolve-wall faces of the
    // 2026-07-30 user model meshed at 3x their trimmed area). Knot seeds
    // protect spans that a whole-domain midpoint would skip (Golovanov §4.12:
    // steps must budget the whole span, not probe one midpoint). Single-span
    // inflections need the optional rectangle boundary guard below as well.
    let span = edge.t1 - edge.t0;
    if span.abs() > 1e-12 && edge.curve.knots.len() > 2 * edge.curve.degree {
        let interior =
            &edge.curve.knots[edge.curve.degree..edge.curve.knots.len() - edge.curve.degree];
        for &knot in interior {
            let fraction = (knot - edge.t0) / span;
            if fraction > 1e-9 && fraction < 1.0 - 1e-9 {
                fractions.push(fraction);
            }
        }
        fractions.sort_by(f64::total_cmp);
        fractions.dedup_by(|a, b| (*a - *b).abs() <= 1e-9);
        // A knot seed a hair from its neighbour is no station. A marched
        // intersection curve can end in a knot span a few 1e-8 long (the
        // threaded shank's point cut: 2.3e-8 before its vertex); seeded, that
        // station makes a spike a few 1e-10 long at the corner of the next
        // face's chart, the ear clip runs an ear's base along the boundary
        // through it and fans the collinear remainder, and refinement then
        // splits the fan's chords onto the boundary's own samples (2430 edges
        // used twice each way). Only spans that are short in the parameter are
        // measured, and both the chord and the midpoint must be under the
        // floor, so a seed is dropped only where the curve under its span is
        // that small. The seed nearer the edge's end goes; the ends stay.
        if fractions.len() > 2 {
            let floor_at = |a: Vec3, b: Vec3| (1e-6 * (1.0 + a.length().max(b.length()))).min(1e-3 * chord_tolerance);
            let hair = |f0: f64, f1: f64| -> Result<bool, String> {
                if f1 - f0 >= 1e-4 {
                    return Ok(false);
                }
                let (a, b, middle) = (evaluate(f0)?, evaluate(f1)?, evaluate((f0 + f1) * 0.5)?);
                Ok(b.sub(a).length().max(middle.sub(a).length()) < floor_at(a, b))
            };
            let last = fractions.len() - 1;
            let mut kept = Vec::with_capacity(fractions.len());
            kept.push(fractions[0]);
            for &fraction in &fractions[1..last] {
                if !hair(*kept.last().unwrap(), fraction)? {
                    kept.push(fraction);
                }
            }
            while kept.len() > 1 && hair(*kept.last().unwrap(), fractions[last])? {
                kept.pop();
            }
            kept.push(fractions[last]);
            fractions = kept;
        }
        if fractions.len() > MAX_EDGE_SPANS {
            // Keep endpoints, thin the interior uniformly.
            let step = fractions.len() as f64 / MAX_EDGE_SPANS as f64;
            let thinned: Vec<f64> = (0..MAX_EDGE_SPANS)
                .map(|index| fractions[(index as f64 * step) as usize])
                .chain(std::iter::once(1.0))
                .collect();
            fractions = thinned;
        }
    }
    // HOOK (`BREP_TESS_PINCH_CUSP`): a span whose chord is shorter than a
    // micron-relative floor is not split. An edge cut at a tangent touch can carry
    // a hook a few 1e-8 long at its end (brep-bench midsphere-common: the curve
    // runs 2.3e-8 back from its vertex and turns): its tangent flips there, the
    // angular test bisects into the turn until `MAX_EDGE_SPANS` stops it, and the
    // 500 samples left within 1e-8 of the vertex weld together in f32 and make
    // every sphere chart refuse its constraints. Both the chord and the midpoint
    // must be under the floor, so a span is left whole only where the curve under
    // it is that small.
    let hook_floor = pinch_cusp_switch();
    loop {
        let mut refined = Vec::with_capacity(fractions.len() * 2);
        let mut split_any = false;
        for pair in fractions.windows(2) {
            refined.push(pair[0]);
            if fractions.len() <= MAX_EDGE_SPANS {
                let middle = (pair[0] + pair[1]) * 0.5;
                let curve_mid = evaluate(middle)?;
                let a = evaluate(pair[0])?;
                let b = evaluate(pair[1])?;
                // The midpoint is measured too: a closed edge's first span has a
                // zero chord and a whole curve under it.
                if hook_floor
                    && b.sub(a).length().max(curve_mid.sub(a).length())
                        < 1e-6 * (1.0 + a.length().max(b.length()))
                {
                    continue;
                }
                let mut chord_sags = deflection_to_chord(curve_mid, a, b) > chord_tolerance;
                // Angular (curvature) criterion: split when the edge's 3D-curve
                // unit tangent rotates more than `EDGE_ANGULAR_TOL` across the
                // interval. `t_a · t_b >= cos(EDGE_ANGULAR_TOL)` means the swing
                // is within tolerance; below it we bisect. Scale-independent, so
                // a small-radius circle on a large part still gets ~2π/tol
                // segments instead of a coarse polygon. A degenerate tangent at
                // either end (pole/cusp) leaves the chord criterion in charge.
                let mut tangent_swings = match (tangent(pair[0])?, tangent(pair[1])?) {
                    (Some(ta), Some(tb)) => ta.dot(tb) < angular_cos,
                    _ => false,
                };
                if guard && edge.curve.degree >= 3 {
                    for q in [0.25, 0.75] {
                        let f = pair[0] + q * (pair[1] - pair[0]);
                        chord_sags |= deflection_to_chord(evaluate(f)?, a, b) > chord_tolerance;
                    }
                    if let Some(tm) = tangent(middle)? {
                        for f in [pair[0], pair[1]] {
                            if let Some(t) = tangent(f)? {
                                tangent_swings |= t.dot(tm) < angular_cos;
                            }
                        }
                    }
                }
                if chord_sags || tangent_swings {
                    refined.push(middle);
                    split_any = true;
                }
            }
        }
        refined.push(1.0);
        fractions = refined;
        if !split_any || fractions.len() > MAX_EDGE_SPANS {
            break;
        }
    }
    // Both ways the budget can bite — the knot-seed thinning and the bisection
    // break — leave the chain longer than the cap, so this one test covers them.
    // A chain that merely crossed the cap on its LAST needed pass is flagged too,
    // harmlessly: the caller measures the sag it actually achieved, which is then
    // within tolerance and floors nothing.
    let capped = fractions.len() > MAX_EDGE_SPANS;
    if capped && export_angle().is_some() {
        return Err(format!(
            "export quality exceeds the sampling budget of edge {}; choose a coarser quality",
            edge.id
        ));
    }
    Ok((fractions, capped))
}

#[derive(Clone)]
pub struct EdgeSamples {
    pub fractions: Vec<f64>,
    /// 3D positions; endpoints are the exact shared vertex-record points so
    /// corners coincide across every incident edge.
    pub positions: Vec<Vec3>,
    /// Worst chord sag this chain actually achieves, but ONLY when
    /// [`MAX_EDGE_SPANS`] cut the subdivision short; `0.0` whenever the sampler
    /// converged (the overwhelmingly common case, where the chain is within
    /// tolerance by construction and the floor must stay inert).
    pub worst_sag: f64,
}

impl EdgeSamples {
    pub(super) fn same_bits(&self, other: &Self) -> bool {
        self.worst_sag.to_bits() == other.worst_sag.to_bits()
            && self.fractions.len() == other.fractions.len()
            && self.fractions.iter().zip(&other.fractions).all(|(a, b)| a.to_bits() == b.to_bits())
            && self.positions.len() == other.positions.len()
            && self.positions.iter().zip(&other.positions).all(|(a, b)| {
                [a.x.to_bits(), a.y.to_bits(), a.z.to_bits()]
                    == [b.x.to_bits(), b.y.to_bits(), b.z.to_bits()]
            })
    }
}

/// Where an edge curve crosses a chart boundary of `atlas`, as fractions of the
/// edge's own `[t0, t1]` range.
///
/// A chart boundary is one of the six planes `|x_i| = |x_j|` through the sphere
/// centre, so the crossing is a root of a scalar function of ONE variable along
/// the edge — a bracketed bisection on the curve, never a surface solve, so
/// nothing here can converge onto extrapolated geometry outside the patch.
/// Brackets come from the chord-adaptive samples the edge already has, and only
/// a root where the tied pair of coordinates is the LARGEST pair is on a cube
/// edge; anywhere else the plane runs through a chart interior and means
/// nothing.
fn chart_crossing_fractions(
    edge: &EdgeRecord,
    atlas: &crate::sphere_chart::SphereAtlas,
    fractions: &[f64],
) -> Result<Vec<f64>, String> {
    if edge.degenerate || fractions.len() < 2 {
        return Ok(Vec::new());
    }
    let at = |fraction: f64| -> Result<[f64; 3], String> {
        let point = edge
            .curve
            .evaluate(edge.t0 + (edge.t1 - edge.t0) * fraction)?;
        Ok(atlas.axis_coordinates(point))
    };
    let mut coordinates = Vec::with_capacity(fractions.len());
    for &fraction in fractions {
        coordinates.push(at(fraction)?);
    }
    // A curve that LIES IN one of the six planes evaluates that plane's function
    // as rounding noise, whose sign flips at random along the edge. Every one of
    // those flips brackets a "root", and each root inserts a sample a few
    // ulps from its neighbours — a cluster of near-duplicate boundary points that
    // no consumer can weld. A crossing has to be a real transversal one, so a
    // bracket counts only when the function is meaningfully non-zero at an end.
    let scale = coordinates
        .iter()
        .flat_map(|x| x.iter().map(|value| value.abs()))
        .fold(0.0, f64::max);
    let significant = 1e-9 * scale;
    let mut crossings = Vec::new();
    for (i, j) in [(0usize, 1usize), (1, 2), (2, 0)] {
        for combination in [1.0f64, -1.0] {
            let value = |x: &[f64; 3]| x[i] - combination * x[j];
            for window in 0..fractions.len() - 1 {
                let (mut lo, mut hi) = (fractions[window], fractions[window + 1]);
                let (mut low_value, high_value) =
                    (value(&coordinates[window]), value(&coordinates[window + 1]));
                if (low_value > 0.0) == (high_value > 0.0) || low_value == high_value {
                    continue;
                }
                if low_value.abs().max(high_value.abs()) <= significant {
                    continue;
                }
                // TOUCH (`BREP_TESS_PINCH_CUSP`): a bracket whose end sample already
                // lies on the plane is not a crossing beside it. A curve TANGENT to
                // the plane there (a cube face's inscribed circle at the edge
                // midpoint the ball touches: |x| - |y| ~ -s^2) reads rounding noise
                // of either sign at that sample, and bisecting the noise put a
                // "crossing" 1e-8 along the curve, 1e-7 from the vertex: a sliver
                // span every sphere chart refused. The sample itself is the
                // boundary point, as `arc_chart_crossings` reads it.
                if pinch_cusp_switch() && low_value.abs().min(high_value.abs()) <= significant {
                    continue;
                }
                // 60 bisections exhaust the f64 mantissa over any bracket.
                for _ in 0..60 {
                    let middle = 0.5 * (lo + hi);
                    if middle <= lo || middle >= hi {
                        break;
                    }
                    let middle_value = value(&at(middle)?);
                    if (middle_value > 0.0) == (low_value > 0.0) {
                        lo = middle;
                        low_value = middle_value;
                    } else {
                        hi = middle;
                    }
                }
                let root = 0.5 * (lo + hi);
                let x = at(root)?;
                let tied = x[i].abs().max(x[j].abs());
                let third = x[3 - i - j].abs();
                let scale = x[0].abs().max(x[1].abs()).max(x[2].abs());
                if scale > 0.0 && tied > 0.0 && tied >= third - 1e-9 * scale {
                    crossings.push(root);
                }
            }
        }
    }
    Ok(crossings)
}

/// The default mesher's edge samples. Under the chord budget an edge whose
/// curve end misses its vertex by more than the chord, but within the band
/// `validate` accepts as one point, is certified against its own curve ends
/// rather than failing the whole body (vendor edges that miss their vertices
/// by a few um, meshed at a 1 um chord). The typed [`sample_all_edges_checked`]
/// stays strict.
pub fn sample_all_edges(
    solid: &BrepSolid,
    chord_tolerance: f64,
) -> Result<HashMap<u64, EdgeSamples>, String> {
    sample_display_edges(solid, chord_tolerance, None, None, None)
}

pub(super) fn sample_display_edges(
    solid: &BrepSolid,
    chord_tolerance: f64,
    chords: Option<&HashMap<u64, f64>>,
    circular_edges: Option<&HashSet<u64>>,
    ordinary: Option<&HashMap<u64, EdgeSamples>>,
) -> Result<HashMap<u64, EdgeSamples>, String> {
    let strict = chord_budget::enabled();
    let band = if strict { solid.vertex_match_band() } else { 0.0 };
    sample_all_edges_banded(solid, chord_tolerance, strict, band, chords, circular_edges, ordinary)
        .map_err(|e| e.to_string())
}

pub fn sample_all_edges_checked(
    solid: &BrepSolid,
    chord_tolerance: f64,
    strict: bool,
) -> Result<HashMap<u64, EdgeSamples>, TessellationError> {
    sample_all_edges_banded(solid, chord_tolerance, strict, 0.0, None, None, None)
}

/// Redistribute the stations of a complete, canonical rational quadratic
/// circular edge by angle. Its tangent control is on the chord bisector at
/// half the chord length times tan(half sweep), and the middle weight is
/// cos(half sweep) times the common endpoint weight. All three controls
/// therefore agree with one circle. Unproved, trimmed and multi-span curves
/// keep the adaptive sampler.
fn circular_edge_fractions(
    edge: &EdgeRecord,
    chord: f64,
    start: Vec3,
    end: Vec3,
) -> Option<Vec<f64>> {
    let [first, middle, last] = edge.curve.control_points.as_slice() else {
        return None;
    };
    if edge.degenerate || edge.curve.degree != 2 || edge.curve.knots.len() != 6 {
        return None;
    }
    let [lo, hi] = edge.curve.domain().ok()?;
    if edge.curve.knots[..3] != [lo; 3]
        || edge.curve.knots[3..] != [hi; 3]
        || hi <= lo
        || edge.t0.min(edge.t1) != lo
        || edge.t0.max(edge.t1) != hi
        || first.w != last.w
        || first.w <= 0.0
    {
        return None;
    }
    let weight = middle.w / first.w;
    if !(0.0 < weight && weight < 1.0) {
        return None;
    }
    let half_sweep = weight.acos();
    let (first, last) = (first.point().ok()?, last.point().ok()?);
    let half_chord = last.sub(first).scale(0.5);
    let rise = middle.point().ok()?.sub(first).sub(half_chord);
    let length = half_chord.length();
    let radius = length / half_sweep.sin();
    let end_error = if edge.t0 == lo {
        start.sub(first).length().max(end.sub(last).length())
    } else {
        start.sub(last).length().max(end.sub(first).length())
    };
    let band = 2e-12 * radius + 64.0 * f64::EPSILON * first.length().max(last.length());
    let chord = chord - 4.0 * band - end_error;
    if !(radius > 0.0
        && band < 1e-7 * rise.length()
        && (rise.length() - length * half_sweep.tan()).abs() <= band
        && rise.dot(half_chord).abs() <= band * length
        && chord > 0.0)
    {
        return None;
    }
    let sweep = 2.0 * half_sweep;
    let chord_step = 4.0 * (chord / (2.0 * radius)).sqrt().min(1.0).asin();
    let step = chord_step.min(angular_cap_radians()).min(edge_angular_tol());
    let count = (sweep / step).ceil() as usize;
    if !(1..MAX_EDGE_SPANS).contains(&count) {
        return None;
    }
    let mut fractions = Vec::with_capacity(count + 1);
    fractions.push(0.0);
    for i in 1..count {
        let angle = sweep * i as f64 / count as f64;
        fractions.push(brep_geometry::circle_angle_to_parameter(1, sweep, angle));
    }
    fractions.push(1.0);
    Some(fractions)
}


fn sample_all_edges_banded(
    solid: &BrepSolid,
    chord_tolerance: f64,
    strict: bool,
    endpoint_band: f64,
    chords: Option<&HashMap<u64, f64>>,
    circular_edges: Option<&HashSet<u64>>,
    ordinary: Option<&HashMap<u64, EdgeSamples>>,
) -> Result<HashMap<u64, EdgeSamples>, TessellationError> {
    // id -> point index built once; the linear `vertices.iter().find(id==)`
    // below was called ~2x per edge, i.e. O(E*V) on every display refresh.
    // Lookup-only, so it yields the exact same point the scan would.
    let vertex_points: FxHashMap<u64, Vec3> = solid
        .vertices
        .iter()
        .map(|vertex| (vertex.id, vertex.point))
        .collect();
    let vertex_point = |id: u64| -> Result<Vec3, String> {
        vertex_points
            .get(&id)
            .copied()
            .ok_or_else(|| format!("watertight tessellation: missing vertex {id}"))
    };
    // Edges that bound a SPHERICAL face need one extra guarantee: wherever the
    // edge crosses a boundary of that sphere's internal cube atlas, BOTH adjacent
    // faces must carry the crossing as a sample. The sphere's chart tessellation
    // has to split its trim there, and a split the neighbour does not share is a
    // T-junction — a crack. Inserting it HERE, in the one place every face reads
    // its edge samples from, keeps the watertight invariant intact: the criterion
    // is a pure function of the shared edge curve and the adjacent spheres, so
    // both faces still receive byte-identical samples. Edges bounding no sphere
    // are untouched.
    let mut chart_atlases: FxHashMap<u64, Vec<crate::sphere_chart::SphereAtlas>> =
        FxHashMap::default();
    for face in solid.shells.iter().flat_map(|shell| shell.faces.iter()) {
        let Some(atlas) = crate::sphere_chart::SphereAtlas::of_surface(&face.surface) else {
            continue;
        };
        for coedge in face.loops.iter().flat_map(|record| record.coedges.iter()) {
            chart_atlases.entry(coedge.edge_id).or_default().push(atlas);
        }
    }
    let mut samples = HashMap::new();
    let degenerate_edges: HashSet<u64> = solid
        .edges
        .iter()
        .filter(|e| e.degenerate)
        .map(|e| e.id)
        .collect();
    let guarded: HashSet<u64> = solid
        .shells
        .iter()
        .flat_map(|s| &s.faces)
        .filter(|f| rectangle_edge_guard(f))
        // The pole-patch lane owns collapsed rims and their shared seams.
        .filter(|f| {
            f.loops[0]
                .coedges
                .iter()
                .all(|c| !degenerate_edges.contains(&c.edge_id))
        })
        .flat_map(|f| f.loops[0].coedges.iter().map(|c| c.edge_id))
        .collect();
    for edge in &solid.edges {
        let chord = chords.and_then(|map| map.get(&edge.id)).copied().unwrap_or(chord_tolerance);
        let circular = circular_edges.is_some_and(|edges| edges.contains(&edge.id));
        if !circular && chord.to_bits() == chord_tolerance.to_bits() {
            if let Some(known) = ordinary.and_then(|samples| samples.get(&edge.id)) {
                samples.insert(edge.id, known.clone());
                continue;
            }
        }
        let chord_tolerance = chord;
        let guard = guarded.contains(&edge.id) && edge.curve.degree >= 3;
        let circular_fractions = if circular {
            circular_edge_fractions(edge, chord_tolerance, vertex_point(edge.start_vertex_id)?, vertex_point(edge.end_vertex_id)?)
        } else {
            None
        };
        let (mut fractions, capped) = if let Some(fractions) = circular_fractions {
            (fractions, false)
        } else if strict && edge.curve.degree == 1 && edge.curve.control_points.len() == 2 {
            // A single positive-weight linear span cannot turn between its
            // endpoints. Let the full certificate validate it directly,
            // including weights, trim endpoints and displaced shared vertices.
            (vec![0.0, 1.0], false)
        } else if guard {
            edge_fractions_with_guard(edge, chord_tolerance, true)?
        } else {
            edge_fractions(edge, chord_tolerance)?
        };
        // Discover chart crossings on the refined chain: a capped or aliased
        // seed chain can hide crossings which the adjacent sphere must share.
        let atlases = chart_atlases.get(&edge.id);
        // An edge bounding a sphere keeps the strict endpoint check: moving its
        // end back onto a displaced vertex could cross a cube-atlas boundary
        // its shared samples do not carry (a T-junction with the neighbour).
        let endpoint_band = if atlases.is_some() { 0.0 } else { endpoint_band };
        let certified = if strict {
            // An edge certified against its own curve ends (an endpoint miss
            // inside the band) reports how far its end chords stand off the
            // curve, so the faces it bounds do not chase a finer interior.
            let (chain, standoff) = chord_budget::refine_banded(edge, vertex_point(edge.start_vertex_id)?,
                vertex_point(edge.end_vertex_id)?, chord_tolerance, &fractions, chord_budget::HARD_SPANS, endpoint_band)?;
            // Only chart insertion needs a separate copy of the certified
            // fractions. Otherwise consume the certified chain directly below.
            if atlases.is_some() { fractions = chain.iter().map(|p| p.0).collect(); }
            Some((chain, standoff))
        } else {
            None
        };
        if let Some(atlases) = atlases {
            let mut extra = Vec::new();
            for atlas in atlases {
                extra.extend(chart_crossing_fractions(edge, atlas, &fractions)?);
            }
            if !extra.is_empty() {
                fractions.extend(extra);
                fractions.sort_by(f64::total_cmp);
                // Two of the six planes meet at every cube CORNER, so a curve
                // through one produces two roots a few ulps apart. Merge them:
                // they are one point, and keeping both would seed a sliver.
                fractions.dedup_by(|a, b| (*a - *b).abs() <= 1e-9);
                fractions.retain(|fraction| *fraction >= 0.0 && *fraction <= 1.0);
            }
        }
        if let Some((chain, worst_sag)) = certified {
            let chain = if atlases.is_none() || (chain.len() == fractions.len()
                && chain.iter().zip(&fractions).all(|(p, f)| p.0 == *f)) {
                chain
            } else {
                // Chart insertion changes the chords; certify those actual
                // chords too before any face consumes the shared positions.
                chord_budget::refine_banded(edge, vertex_point(edge.start_vertex_id)?,
                    vertex_point(edge.end_vertex_id)?, chord_tolerance, &fractions, chord_budget::HARD_SPANS, endpoint_band)?.0
            };
            samples.insert(edge.id, EdgeSamples {
                fractions: chain.iter().map(|p| p.0).collect(),
                positions: chain.into_iter().map(|p| p.1).collect(),
                worst_sag,
            });
            continue;
        }
        let fractions = fractions;
        let start = vertex_point(edge.start_vertex_id)?;
        let end = vertex_point(edge.end_vertex_id)?;
        let mut positions = Vec::with_capacity(fractions.len());
        for (index, fraction) in fractions.iter().enumerate() {
            if index == 0 {
                positions.push(start);
            } else if index == fractions.len() - 1 {
                positions.push(end);
            } else if edge.degenerate {
                positions.push(start);
            } else {
                positions.push(
                    edge.curve
                        .evaluate(edge.t0 + (edge.t1 - edge.t0) * fraction)?,
                );
            }
        }
        // Only a capped chain can miss the tolerance, so only a capped chain is
        // measured — one extra curve evaluation per span, on the rare edge whose
        // span budget ran out.
        let mut worst_sag = 0.0f64;
        if capped && !edge.degenerate {
            for index in 0..fractions.len() - 1 {
                let probes: &[f64] = if guard { &[0.25, 0.5, 0.75] } else { &[0.5] };
                for &q in probes {
                    let middle = if guard {
                        fractions[index] + q * (fractions[index + 1] - fractions[index])
                    } else {
                        (fractions[index] + fractions[index + 1]) * 0.5
                    };
                    let curve_mid = edge
                        .curve
                        .evaluate(edge.t0 + (edge.t1 - edge.t0) * middle)?;
                    worst_sag = worst_sag.max(deflection_to_chord(
                        curve_mid,
                        positions[index],
                        positions[index + 1],
                    ));
                }
            }
        }
        samples.insert(
            edge.id,
            EdgeSamples {
                fractions,
                positions,
                worst_sag,
            },
        );
    }
    Ok(samples)
}

#[derive(Clone, Copy)]
pub struct FaceVertex {
    pub uv: [f64; 2],
    pub position: Vec3,
}
