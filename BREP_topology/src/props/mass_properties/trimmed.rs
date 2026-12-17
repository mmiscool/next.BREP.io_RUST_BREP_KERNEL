use super::*;
use super::mass_profile;
use std::cell::Cell;

thread_local! {
    /// Set while the check mode of `BREP_MASS_ISO_RECT_ROUNDOFF` reads a face
    /// on the old route for comparison, so that reading does not re-enter
    /// the round-off route.
    static ROUNDOFF_COMPARING: Cell<bool> = const { Cell::new(false) };
    /// While set, [`curved_boundary_correction`] skips the chords whose
    /// pcurve is straight in uv ([`is_straight_in_uv`]): their sliver has no
    /// area and the correction is zero to rounding. Set only by
    /// [`with_straight_corrections_skipped`], for the volume SIGN reading;
    /// the exact integration never sees it.
    static SKIP_STRAIGHT_CORRECTIONS: Cell<bool> = const { Cell::new(false) };
    /// How many chords were skipped so far on this thread (a test reads the
    /// delta to prove the route was taken).
    static STRAIGHT_CORRECTIONS_SKIPPED: Cell<u64> = const { Cell::new(0) };
}

/// Run `f` with the straight-chord corrections skipped (see
/// [`SKIP_STRAIGHT_CORRECTIONS`]); the flag is restored afterwards.
/// Whether a sign reading's scope is open on this thread (the straight
/// chords skipped, the coarse quadtree, the sliver measure): a face then
/// reads otherwise than the exact reading does.
pub(super) fn sign_scope_open() -> bool {
    SKIP_STRAIGHT_CORRECTIONS.with(|cell| cell.get())
        || COARSE_QUADTREE.with(|cell| cell.get()).is_some()
        || SLIVER_MEASURE.with(|cell| cell.get()).is_some()
}

pub fn with_straight_corrections_skipped<T>(f: impl FnOnce() -> T) -> T {
    let previous = SKIP_STRAIGHT_CORRECTIONS.with(|cell| cell.replace(true));
    let result = f();
    SKIP_STRAIGHT_CORRECTIONS.with(|cell| cell.set(previous));
    result
}

/// What [`with_coarse_quadtree`] reads in place of the boundary cells it
/// does not refine: `skipped` is the sum, over every boundary cell left at
/// `depth`, of the absolute signed areas of the trim fragments clipped to it
/// (the parameter-plane measure of the region those cells would have
/// integrated, for simple trim loops); `declined` marks a face whose route
/// reads an AREA to choose its region (the hopped unwrap), which a skipped
/// region could flip.
#[derive(Clone, Copy, Default, Debug)]
pub struct CoarseMeasure {
    pub depth: usize,
    pub skipped: f64,
    /// `Σ |K| · n_K · r_K` over the skipped regions `K`, with `(n_K, r_K)` the
    /// control-net bounds of `|S_u × S_v|` and `|S - reference|` on the knot
    /// span holding `K` (the whole net's past the domain), about the
    /// `VolumeAbout` reference of the call's kinds.
    pub flux: f64,
    /// `Σ |K| · n_K`: what an offset of the reference adds per unit length.
    pub normal: f64,
    pub declined: bool,
}

thread_local! {
    /// Set only inside [`with_coarse_quadtree`]: the deepest a trimmed face's
    /// boundary cells refine (the exact reading refines to `MAX_DEPTH`), and
    /// the measure of the boundary region left unintegrated.
    static COARSE_QUADTREE: Cell<Option<CoarseMeasure>> = const { Cell::new(None) };
}

/// Run `f` with every trimmed face's boundary cells refined only to `depth`
/// and the partial cells left at that depth NOT integrated: their region's
/// parameter-plane measure is added to the returned [`CoarseMeasure`]
/// instead, so the caller can bound what they would contribute
/// ([`super::solid_props::solid_sign_coarse_certificate`]). Every other cell,
/// the chord corrections and every other route integrate as the exact
/// reading does. Nothing read under it is memoised (the station memo holds
/// surface evaluations only, the same at every depth). The previous state is
/// restored afterwards.
pub fn with_coarse_quadtree<T>(depth: usize, f: impl FnOnce() -> T) -> (T, CoarseMeasure) {
    let start = CoarseMeasure { depth, ..CoarseMeasure::default() };
    let previous = COARSE_QUADTREE.with(|cell| cell.replace(Some(start)));
    let result = f();
    let measure = COARSE_QUADTREE.with(|cell| cell.replace(previous)).unwrap_or(start);
    (result, measure)
}

fn note_coarse(update: impl FnOnce(&mut CoarseMeasure)) {
    COARSE_QUADTREE.with(|cell| {
        if let Some(mut measure) = cell.get() {
            update(&mut measure);
            cell.set(Some(measure));
        }
    });
}

/// What the sliver bound (`BREP_SIGN_SLIVER_BOUND`, `solid_props`) reads in
/// place of the chord corrections: `measure` is the sum, over every station
/// [`curved_boundary_correction`] would have evaluated, of the station's
/// |weight · jacobian| (the factor its integrand is multiplied by), so the
/// skipped correction of any slot is at most `measure` times that slot's
/// integrand bound. `declined` marks a face whose route reads its own
/// corrections (the hopped unwrap's area test) or evaluates past an open
/// direction (where no control-net bound holds); `complement` is the largest
/// untrimmed total a complete sphere subtracted its cells from (a rounding
/// scale for the certificate's slack).
#[derive(Clone, Copy, Default, Debug)]
pub(super) struct SliverMeasure {
    pub(super) measure: f64,
    pub(super) declined: bool,
    pub(super) complement: f64,
}

thread_local! {
    /// Set only inside [`with_sliver_measure`]: the chord corrections
    /// evaluate no surface station and add their measure here instead.
    static SLIVER_MEASURE: Cell<Option<SliverMeasure>> = const { Cell::new(None) };
}

/// Run `f` (one face's sign terms) with the chord corrections replaced by
/// their measure; returns `f`'s value (cells only) and the measure.
pub(super) fn with_sliver_measure<T>(f: impl FnOnce() -> T) -> (T, SliverMeasure) {
    let previous = SLIVER_MEASURE.with(|cell| cell.replace(Some(SliverMeasure::default())));
    let result = f();
    let measure = SLIVER_MEASURE.with(|cell| cell.replace(previous)).unwrap_or_default();
    (result, measure)
}

fn sliver_measure_active() -> bool {
    SLIVER_MEASURE.with(|cell| cell.get().is_some())
}

fn note_sliver(update: impl FnOnce(&mut SliverMeasure)) {
    SLIVER_MEASURE.with(|cell| {
        if let Some(mut measure) = cell.get() {
            update(&mut measure);
            cell.set(Some(measure));
        }
    });
}


/// Integrate all `kinds` over the trimmed parameter region in ONE pass over
/// a conforming cell decomposition (Golovanov §8.10): knot-span grid cells,
/// fully covered cells by tensor Gauss–Legendre, boundary cells by the
/// degree-5 triangle cubature over the trim clipped to the cell (signed
/// fans — loop winding subtracts holes).  Replaces the scanline that
/// re-scanned every trim segment at every Gauss station (quadratic in trim
/// complexity), and evaluates the surface once per station for every
/// integrand at once.
pub fn integrate_trimmed_multi(
    face: &FaceRecord,
    kinds: &[Integrand],
) -> Result<Vec<f64>, String> {
    integrate_trimmed_multi_with(face, kinds, true)
}

/// `integrate_trimmed_multi` with the winding boundary integral switchable
/// off, so a test can read the chord-polygon paths on the same face.
pub fn integrate_trimmed_multi_with(
    face: &FaceRecord,
    kinds: &[Integrand],
    allow_winding: bool,
) -> Result<Vec<f64>, String> {
    // `BREP_MASS_SPHERE_CAPS` (default off): a sphere face trimmed only by
    // circles is read in closed form (`sphere_caps`). Not while a coarse or
    // sliver-bound measure runs: those read the trimmed route's own cells.
    let caps_mode = super::sphere_caps::sphere_caps_mode();
    if caps_mode != crate::env_read::Mode::Off
        && COARSE_QUADTREE.with(|cell| cell.get().is_none())
        && !sliver_measure_active()
    {
        if let Some(closed) = super::sphere_caps::sphere_caps_integral(face, kinds)? {
            if caps_mode == crate::env_read::Mode::On {
                return Ok(closed);
            }
            let trimmed = integrate_trimmed_route(face, kinds, allow_winding)?;
            let scale = trimmed.iter().chain(&closed).map(|v| v.abs()).fold(0.0, f64::max).max(1e-300);
            let worst = trimmed.iter().zip(&closed).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
            let area = kinds.iter().position(|k| matches!(k, Integrand::Area));
            eprintln!(
                "MASS-SPHERE-CAPS face={} kinds={} worst_abs={worst:.3e} worst_rel={:.3e} area={:?}",
                face.id,
                kinds.len(),
                worst / scale,
                area.map(|i| (trimmed[i], closed[i])),
            );
            return Ok(trimmed);
        } else if caps_mode == crate::env_read::Mode::Check {
            if let Ok(Err(reason)) = super::sphere_caps::sphere_face_caps(face) {
                if reason != "not a sphere" {
                    eprintln!("MASS-SPHERE-CAPS face={} declined={reason}", face.id);
                }
            }
        }
    }
    integrate_trimmed_route(face, kinds, allow_winding)
}

/// One `mass.iso_rect_roundoff` line for a face the round-off rule admits,
/// in its check mode: every integrand on the old route and on the
/// iso-rectangle route, and the carrier's control-net diagonal, so a census
/// can scale each term by what it measures.
fn log_roundoff_check(face: &FaceRecord, kinds: &[Integrand], rectangle: [f64; 4], old: &[f64], admitted: &[f64]) {
    let label = |kind: &Integrand| -> String {
        match kind {
            Integrand::Area => "area".into(),
            Integrand::Volume | Integrand::VolumeAbout(_) => "volume".into(),
            Integrand::NormalX => "nx".into(),
            Integrand::NormalY => "ny".into(),
            Integrand::NormalZ => "nz".into(),
            Integrand::MomentX => "m0".into(),
            Integrand::MomentY => "m1".into(),
            Integrand::MomentZ => "m2".into(),
            Integrand::MomentAbout(axis, _) => format!("m{axis}"),
            Integrand::SecondXX => "s0".into(),
            Integrand::SecondYY => "s1".into(),
            Integrand::SecondZZ => "s2".into(),
            Integrand::SecondAbout(axis, _) => format!("s{axis}"),
            Integrand::ProductXY => "p0".into(),
            Integrand::ProductXZ => "p1".into(),
            Integrand::ProductYZ => "p2".into(),
            Integrand::ProductAbout(pair, _) => format!("p{pair}"),
        }
    };
    let infinite = f64::INFINITY;
    let (mut low, mut high) = (Vec3::new(infinite, infinite, infinite), Vec3::new(-infinite, -infinite, -infinite));
    for control in face.surface.control_points.iter().flatten() {
        if let Ok(point) = control.point() {
            low = Vec3::new(low.x.min(point.x), low.y.min(point.y), low.z.min(point.z));
            high = Vec3::new(high.x.max(point.x), high.y.max(point.y), high.z.max(point.z));
        }
    }
    let scale = high.sub(low).length();
    // An independent reference over the same rectangle: 8-point Gauss on a
    // grid at least 16 cells a side, cut at the carrier's knots, and again at
    // twice that density; `oracle_change` is how far the two levels differ,
    // relative to the term's natural size (area times scale to its power).
    let (oracle, change) = match (roundoff_oracle(face, kinds, rectangle, 16), roundoff_oracle(face, kinds, rectangle, 32)) {
        (Ok(Some(coarse)), Ok(Some(fine))) => {
            let area = fine.iter().zip(kinds).find(|(_, kind)| matches!(kind, Integrand::Area)).map(|(value, _)| value.abs());
            let change = kinds
                .iter()
                .zip(coarse.iter().zip(&fine))
                .map(|(kind, (a, b))| {
                    let natural = area.map(|area| area * scale.powi(roundoff_power(kind) - 2)).unwrap_or(0.0);
                    (a - b).abs() / natural.max(a.abs()).max(b.abs()).max(f64::MIN_POSITIVE)
                })
                .fold(0.0f64, f64::max);
            (Some(fine), change)
        }
        _ => (None, f64::NAN),
    };
    let terms: Vec<String> = kinds
        .iter()
        .enumerate()
        .map(|(index, kind)| match &oracle {
            Some(oracle) => format!("{}:{:.17e}:{:.17e}:{:.17e}", label(kind), old[index], admitted[index], oracle[index]),
            None => format!("{}:{:.17e}:{:.17e}", label(kind), old[index], admitted[index]),
        })
        .collect();
    eprintln!(
        "mass.iso_rect_roundoff face={} same_sense={} rectangle={:?} scale={scale:.17e} oracle_change={change:.3e} {}",
        face.id,
        face.same_sense,
        rectangle,
        terms.join(" ")
    );
}

/// The power of length an integrand carries: area and the vector area 2,
/// volume 3, first moments 4, second and product moments 5.
fn roundoff_power(kind: &Integrand) -> i32 {
    match kind {
        Integrand::Area | Integrand::NormalX | Integrand::NormalY | Integrand::NormalZ => 2,
        Integrand::Volume | Integrand::VolumeAbout(_) => 3,
        Integrand::MomentX | Integrand::MomentY | Integrand::MomentZ | Integrand::MomentAbout(..) => 4,
        _ => 5,
    }
}

/// `=check` only: every `kind` over the rectangle by 8-point Gauss on a grid
/// cut at the carrier's knots and refined to at least `per_direction` cells a
/// side, with compensated sums. `None` when the grid would pass 4096 knot
/// cells (a dense fitted carrier), where it costs too much to be a check.
fn roundoff_oracle(face: &FaceRecord, kinds: &[Integrand], rectangle: [f64; 4], per_direction: usize) -> Result<Option<Vec<f64>>, String> {
    let breaks = |knots: &[f64], lo: f64, hi: f64| {
        let mut out = vec![lo];
        for &knot in knots {
            if knot > lo && knot < hi && knot > out[out.len() - 1] {
                out.push(knot);
            }
        }
        out.push(hi);
        out
    };
    let refine = |coarse: Vec<f64>| {
        let pieces = per_direction.div_ceil(coarse.len() - 1).max(1);
        let mut out = vec![coarse[0]];
        for pair in coarse.windows(2) {
            for step in 1..=pieces {
                out.push(if step == pieces { pair[1] } else { pair[0] + (pair[1] - pair[0]) * step as f64 / pieces as f64 });
            }
        }
        out
    };
    let (knot_u, knot_v) = (breaks(&face.surface.knots_u, rectangle[0], rectangle[1]), breaks(&face.surface.knots_v, rectangle[2], rectangle[3]));
    if (knot_u.len() - 1) * (knot_v.len() - 1) > 4096 {
        return Ok(None);
    }
    let (grid_u, grid_v) = (refine(knot_u), refine(knot_v));
    let sign = if face.same_sense { 1.0 } else { -1.0 };
    let (mut sum, mut carry) = (vec![0.0f64; kinds.len()], vec![0.0f64; kinds.len()]);
    for cell_u in grid_u.windows(2) {
        let (middle_u, half_u) = (0.5 * (cell_u[0] + cell_u[1]), 0.5 * (cell_u[1] - cell_u[0]));
        for cell_v in grid_v.windows(2) {
            let (middle_v, half_v) = (0.5 * (cell_v[0] + cell_v[1]), 0.5 * (cell_v[1] - cell_v[0]));
            for i in 0..GAUSS_COUNT {
                for j in 0..GAUSS_COUNT {
                    let (point, su, sv) = face.surface.deriv1(middle_u + half_u * GAUSS_X[i], middle_v + half_v * GAUSS_X[j])?;
                    let normal = su.cross(sv).scale(sign);
                    let weight = GAUSS_W[i] * GAUSS_W[j] * half_u * half_v;
                    for (slot, kind) in kinds.iter().enumerate() {
                        // Neumaier's compensated sum.
                        let term = weight * integrand_value(*kind, point, normal);
                        let total = sum[slot] + term;
                        carry[slot] += if sum[slot].abs() >= term.abs() { (sum[slot] - total) + term } else { (term - total) + sum[slot] };
                        sum[slot] = total;
                    }
                }
            }
        }
    }
    Ok(Some(sum.iter().zip(&carry).map(|(a, b)| a + b).collect()))
}

fn integrate_trimmed_route(
    face: &FaceRecord,
    kinds: &[Integrand],
    allow_winding: bool,
) -> Result<Vec<f64>, String> {
    // A face whose one loop is
    // an iso-rectangle of its carrier (pole sides included) is read on the
    // untrimmed sweep's rules over that rectangle, as the sign reading
    // already does, instead of by chord polygons and the cell quadtree.
    // brep-bench tangent/half-balls-overlapping: the kept quarter sphere,
    // [0.25, 0.75] x [0.5, 1] with its pole side stored over the whole
    // period, read 78.541228 on the trimmed route against πR² = 78.539816.
    // Only on a face that keeps its carrier's orientation: the recognizer
    // accepts counter-clockwise loops, and on a reversed face
    // (`same_sense = false`) a counter-clockwise loop bounds the COMPLEMENT
    // of the rectangle (`spherical_hole_measures_the_complement_in_both_face_
    // orientations`). `BREP_MASS_ISO_RECT=0` keeps it off with the sign
    // reading's own route.
    if face.same_sense && super::measures::iso_rectangle_route_on() {
        if let Some(rectangle) = iso_rectangle_trim(face)? {
            return integrate_iso_rectangle_multi(face, rectangle, kinds);
        }
    }
    // `BREP_MASS_ISO_RECT_ROUNDOFF`: the same route for a trim the exact
    // recognizer declines only for round-off, and for a reversed face's
    // clockwise rectangle (`polygons::iso_rect_roundoff_mode` states the
    // admission and its bound).
    let roundoff = super::polygons::iso_rect_roundoff_mode();
    if roundoff != crate::env_read::Mode::Off
        && super::measures::iso_rectangle_route_on()
        && !ROUNDOFF_COMPARING.with(|cell| cell.get())
    {
        if let Some(rectangle) = super::polygons::iso_rectangle_trim_roundoff(face)? {
            let admitted = integrate_iso_rectangle_multi(face, rectangle, kinds)?;
            if roundoff == crate::env_read::Mode::On {
                return Ok(admitted);
            }
            let previous = ROUNDOFF_COMPARING.with(|cell| cell.replace(true));
            let old = integrate_trimmed_route(face, kinds, allow_winding);
            ROUNDOFF_COMPARING.with(|cell| cell.set(previous));
            let old = old?;
            log_roundoff_check(face, kinds, rectangle, &old, &admitted);
            return Ok(old);
        }
    }
    let ku = crate::KnotVector::new(face.surface.knots_u.clone(), face.surface.degree_u)?;
    let kv = crate::KnotVector::new(face.surface.knots_v.clone(), face.surface.degree_v)?;
    let [u0, u1] = ku.domain();
    let [v0, v1] = kv.domain();
    let domain = [u0, u1, v0, v1];
    let (closed_u, closed_v) = face.surface.closed_directions()?;
    if crate::topology::doubly_periodic_has_only_collapsed_loops(face)? {
        return kinds
            .iter()
            .map(|&kind| integrate_untrimmed(face, kind))
            .collect();
    }
    // A periodic face whose trim loop hops an IMPLICIT seam is integrated on the
    // unwrapped covering plane; every other face keeps the exact (bit-identical)
    // in-domain path. The unwrapped polygon set is the geometrically faithful
    // trim: every seam-hopping loop is reconnected across the seam, so a WIDE
    // band that rides one seam keeps its full extent AND a hole that straddles
    // the seam subtracts correctly. The raw in-domain polygon instead carries a
    // whole-period teleport at the seam, so its winding/area is only a proxy:
    //   - a wide band collapses its raw polygon to the thin uncovered complement
    //     (46× too small — under-counts);
    //   - a seam-straddling HOLE fails to subtract in the raw polygon, leaving
    //     the face LARGER than the real region (over-counts — ABC 00000003
    //     face #87, an 82% area / 70% volume inflation).
    // So the unwrapped set is preferred whenever it is a real region. It is only
    // distrusted when `loop_seam_offsets` could not reconnect the loop and the
    // unwrap DEGENERATES to a sliver, in which case the raw path is the only
    // usable estimate.
    if closed_u || closed_v {
        // Loops that wind around the periodic direction bound no region of the
        // covering plane; the boundary integral across the winding direction
        // reads them exactly, with no proxy region and no chord.
        if allow_winding {
            if let Some(values) = winding::winding_band_integral(face, kinds)? {
                mass_profile(|p| p.route_winding += 1);
                return Ok(values);
            }
        }
        // A doubly-periodic (torus) face whose trim is a full-wrap band bounded
        // by a constant-level seam rim (at a cross extreme) and a single-valued
        // wavy cut collapses to a sliver on the raw winding path. Rebuild the
        // band as one in-domain polygon so the winding integrator fills it.
        if closed_u && closed_v {
            if let Some(polygons) = doubly_periodic_seam_band_polygons(face, domain)? {
                mass_profile(|p| p.route_seam_band += 1);
                return integrate_trimmed_polys(face, kinds, &polygons, false, domain);
            }
        }
        // A singly-periodic wall bounded by two implicit-seam rim circles at the
        // cross-domain extremes collapses to a sliver on the raw path (both rims
        // are zero-area iso lines). Rebuild it as a full-domain band rectangle
        // (minus its hole loops) so the winding integrator fills the wall.
        if closed_u != closed_v {
            if let Some(polygons) =
                singly_periodic_sphere_cap_polygons(face, closed_u, closed_v, domain)?
            {
                let extended = polygons.iter().flat_map(|p| p.points.iter()).any(|point| {
                    point[0] < u0 - 1e-9
                        || point[0] > u1 + 1e-9
                        || point[1] < v0 - 1e-9
                        || point[1] > v1 + 1e-9
                });
                mass_profile(|p| p.route_cap += 1);
                return integrate_trimmed_polys(face, kinds, &polygons, extended, domain);
            }
            if let Some(polygons) = singly_periodic_wall_polygons(face, closed_u, closed_v, domain)?
            {
                let extended = polygons.iter().flat_map(|p| p.points.iter()).any(|point| {
                    point[0] < u0 - 1e-9
                        || point[0] > u1 + 1e-9
                        || point[1] < v0 - 1e-9
                        || point[1] > v1 + 1e-9
                });
                mass_profile(|p| p.route_wall += 1);
                return integrate_trimmed_polys(face, kinds, &polygons, extended, domain);
            }
        }
        let polygons_started = super::profile::profile_started();
        let (unwrapped, hopped) =
            trim_polygons_unwrapped(face, closed_u, closed_v, u1 - u0, v1 - v0)?;
        mass_profile(|p| p.polygons_ms += super::profile::elapsed_ms(polygons_started));
        if hopped {
            if COARSE_QUADTREE.with(|cell| cell.get().is_some()) {
                // The route picks raw or unwrapped by an area read over the
                // cells; a skipped boundary region could flip that pick.
                note_coarse(|m| m.declined = true);
                return Ok(vec![0.0; kinds.len()]);
            }
            if sliver_measure_active() {
                // The route picks raw or unwrapped by an area read WITH its
                // corrections; the bound cannot stand in for it.
                note_sliver(|m| m.declined = true);
                return Ok(vec![0.0; kinds.len()]);
            }
            let raw = trim_polygons_tagged(face)?;
            let raw_area =
                integrate_trimmed_polys(face, &[Integrand::Area], &raw, false, domain)?[0];
            // The unwrapped pass carries the requested kinds AND the area probe
            // in one sweep: every slot of `integrate_trimmed_polys` accumulates
            // on its own (the cells, the clipping, the correction and the
            // orientation never read a kind), so the area slot here is the
            // number a standalone `[Area]` pass returns, bit for bit, and the
            // kinds are the numbers a second pass over the same polygons would
            // return. Two passes per hopped face were 0.6 s of
            // `anotherBooleanFail` across its five integrator calls.
            let mut probed: Vec<Integrand> = kinds.to_vec();
            probed.push(Integrand::Area);
            let unwrapped_values =
                integrate_trimmed_polys(face, &probed, &unwrapped, true, domain)?;
            let unwrapped_area = unwrapped_values[kinds.len()];
            // Fall back to raw ONLY when the unwrap collapsed to a sliver (a torn
            // covering-plane polygon); a substantial unwrapped region is trusted
            // even when it is SMALLER than raw (the seam-straddling-hole case).
            let unwrap_degenerate = unwrapped_area.abs() < 1e-3 * raw_area.abs();
            return if unwrap_degenerate {
                mass_profile(|p| p.route_hopped_raw += 1);
                integrate_trimmed_polys(face, kinds, &raw, false, domain)
            } else {
                mass_profile(|p| p.route_hopped_unwrapped += 1);
                Ok(unwrapped_values[..kinds.len()].to_vec())
            };
        }
        // No seam hop between coedges, but a single edge that straddles the
        // seam carries a CONTINUOUS pcurve just past the domain boundary (the
        // pcurve fitter keeps closed directions unwrapped rather than clamping
        // straddling geometry onto the seam). Integrate such a run on the tiled
        // covering grid so the wrapped sliver past the boundary is counted.
        // A trim may also run past an OPEN end of the carrier (an EXTEND
        // landing trims onto the carrier's extension, which `validate` reads
        // through `evaluate_extended`); the covering-plane path integrates
        // that strip on the same extension instead of clipping it away.
        let straddles = runs_past_domain(face, &unwrapped, domain)?;
        mass_profile(|p| if straddles { p.route_straddle += 1 } else { p.route_periodic_raw += 1 });
        return integrate_trimmed_polys(face, kinds, &unwrapped, straddles, domain);
    }
    let polygons_started = super::profile::profile_started();
    let raw = trim_polygons_tagged(face)?;
    mass_profile(|p| {
        p.route_raw += 1;
        p.polygons_ms += super::profile::elapsed_ms(polygons_started);
    });
    let extended = runs_past_domain(face, &raw, domain)?;
    integrate_trimmed_polys(face, kinds, &raw, extended, domain)
}

/// Whether any trim point lies past the carrier's domain, in any direction:
/// the region it bounds is then integrated on the extension `validate`
/// accepts (`deriv1_extended`), never clipped to the domain.
/// `BREP_MASS_OPEN_EXTENSION=0` restores the earlier reading (only a closed
/// direction's straddle counted) for an A/B census.
fn runs_past_domain(face: &FaceRecord, polygons: &[TrimPolygon], [u0, u1, v0, v1]: [f64; 4]) -> Result<bool, String> {
    static OPEN: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    let open = *OPEN.get_or_init(|| brep_geometry::env_read::var("BREP_MASS_OPEN_EXTENSION").as_deref() != Ok("0"));
    let (closed_u, closed_v) = face.surface.closed_directions()?;
    if switch!("BREP_MASS_EXACT_DOMAIN_COVER", true) {
        // Sampled chord vertices cannot certify that the arcs stay inside:
        // a trim can leave the carrier between two samples. Positive-weight
        // control hulls provide the conservative certificate instead. An
        // uncertain hull takes the existing extended evaluator; no geometry
        // is replaced or clamped to make the shortcut applicable.
        for coedge in face.loops.iter().flat_map(|rim| &rim.coedges) {
            for control in &coedge.pcurve.control_points {
                if control.w <= 0.0 { return Ok(true); }
                let point = control.point()?;
                if ((open || closed_u) && (point.x < u0 || point.x > u1))
                    || ((open || closed_v) && (point.y < v0 || point.y > v1))
                {
                    return Ok(true);
                }
            }
        }
        return Ok(polygons.iter().flat_map(|p| &p.points).any(|point| {
            ((open || closed_u) && (point[0] < u0 || point[0] > u1))
                || ((open || closed_v) && (point[1] < v0 || point[1] > v1))
        }));
    }
    Ok(polygons.iter().flat_map(|p| p.points.iter()).any(|point| {
        ((open || closed_u) && (point[0] < u0 - 1e-9 || point[0] > u1 + 1e-9))
            || ((open || closed_v) && (point[1] < v0 - 1e-9 || point[1] > v1 + 1e-9))
    }))
}

/// Integrate every `kind` over the trim `polygons` by the conforming
/// cell decomposition. `extended` selects the covering-plane path (grid tiled
/// across the wrapped periods, domain-wrapping evaluator) for an unwrapped
/// seam-hopping loop; `false` is the exact in-domain path.
///
/// The cells see the CHORD polygons; the face is bounded by the pcurve ARCS
/// behind them. The two regions differ by the signed sliver between every
/// chord and its arc, which [`curved_boundary_correction`] integrates
/// exactly, so the result does not depend on how finely the trim was
/// sampled — a fitted sphere rim curved in uv, sampled at 128 chords, put the
/// r = 1 two-sphere fillet 5e-2 above its closed form before this term.

pub fn integrate_trimmed_polys(
    face: &FaceRecord,
    kinds: &[Integrand],
    polygons: &[TrimPolygon],
    extended: bool,
    domain: [f64; 4],
) -> Result<Vec<f64>, String> {
    let [u0, u1, v0, v1] = domain;
    // The scanline used even-odd coverage; winding-signed fans reproduce it
    // for well-formed loops up to the OVERALL orientation, normalized here.
    let orientation = if polygons
        .iter()
        .map(|p| polygon_signed_area(&p.points))
        .sum::<f64>()
        < 0.0
    {
        -1.0
    } else {
        1.0
    };
    let loop_boxes: Vec<[f64; 4]> = polygons
        .iter()
        .map(|polygon| {
            let mut bounds = [
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
            ];
            for point in &polygon.points {
                bounds[0] = bounds[0].min(point[0]);
                bounds[1] = bounds[1].max(point[0]);
                bounds[2] = bounds[2].min(point[1]);
                bounds[3] = bounds[3].max(point[1]);
            }
            bounds
        })
        .collect();
    let base_u = cell_breaks(&face.surface.knots_u, face.surface.degree_u, u0, u1);
    let base_v = cell_breaks(&face.surface.knots_v, face.surface.degree_v, v0, v1);
    // The unwrapped trim runs past the domain in whichever direction it wrapped;
    // tile the conforming grid across those periods so every covered period
    // keeps its knot-aligned cells. The straddled direction keeps its base grid.
    let (u_breaks, v_breaks) = if extended {
        let bounds = polygons.iter().flat_map(|p| p.points.iter()).fold(
            [
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
            ],
            |mut acc, point| {
                acc[0] = acc[0].min(point[0]);
                acc[1] = acc[1].max(point[0]);
                acc[2] = acc[2].min(point[1]);
                acc[3] = acc[3].max(point[1]);
                acc
            },
        );
        (
            tiled_breaks(&base_u, bounds[0], bounds[1], u1 - u0),
            tiled_breaks(&base_v, bounds[2], bounds[3], v1 - v0),
        )
    } else {
        (base_u, base_v)
    };

    let sign = if face.same_sense { 1.0 } else { -1.0 };
    // One weight reading per knot cell for the whole walk: the quadtree asks
    // the same cell for panels at four depths.
    let mut rules = rule::SurfaceRules::new(&face.surface)?;
    // A fully covered cell's 8x8 tensor Gauss block asks the surface for the
    // same eight u rows and eight v rows sixty-four times; `deriv1_tensor_each`
    // evaluates each once and hands back bit-identical stations. The
    // covering-plane path keeps the per-station `deriv1_extended` (its wrap is
    // a per-station decision), and so does a patch above the stack-basis
    // degree.
    let extension_partials = switch!("BREP_MASS_EXTENSION_PARTIALS", true);
    let prepared_trim = if extended && switch!("BREP_MASS_TRIM_BASIS", true) {
        crate::surface::PreparedTrimPartials::new(&face.surface).ok().flatten()
    } else { None };
    let tensor_block = !extended && face.surface.deriv1_tensor_supported();
    if tensor_block && (face.surface.degree_u, face.surface.degree_v) == (2, 1)
        && kinds.iter().any(|kind| matches!(kind, Integrand::Area))
    {
        rules.ruled_area_mode = super::ruled_revolution::mode();
    }
    let mut totals = vec![0.0f64; kinds.len()];
    let station = |u: f64, v: f64, weight: f64, totals: &mut [f64]| -> Result<(), String> {
        // On the unwrapped grid a station can sit one or more periods past the
        // domain; the periodic extension wraps it back onto the real surface
        // (identical to `derivatives` in-domain, so the non-extended path is
        // bit-for-bit unchanged).
        let in_domain = u >= u0 && u <= u1 && v >= v0 && v <= v1;
        let (point, su, sv) = if let Some(prepared) = &prepared_trim {
            prepared.deriv1(u,v)?
        } else if extended && !in_domain {
            if extension_partials { face.surface.deriv1_extended_trim(u,v)? }
            else { face.surface.deriv1_extended(u,v)? }
        } else {
            face.surface.deriv1(u, v)?
        };
        let weighted_normal = su.cross(sv).scale(sign);
        for (slot, kind) in kinds.iter().enumerate() {
            totals[slot] += weight * integrand_value(*kind, point, weighted_normal);
        }
        Ok(())
    };

    // Boundary cells refine as a quadtree so accuracy concentrates where
    // the trim actually runs (tangency cusps, slivers).  Clipping is
    // HIERARCHICAL: each cell carries its loops already clipped to it, and
    // children clip the parent's fragments — re-clipping the full trim
    // polygon at every leaf was the dominant cost, not the quadrature.
    const MAX_DEPTH: usize = 4;
    let coarse = COARSE_QUADTREE.with(|cell| cell.get()).is_some();
    // The skipped regions' integrand bound is read about the call's own
    // volume reference; per knot span, memoised for this call only.
    let coarse_reference = kinds.iter().find_map(|kind| match kind {
        Integrand::VolumeAbout(reference) => Some(*reference),
        _ => None,
    });
    let mut coarse_spans: rustc_hash::FxHashMap<(usize, usize), Option<(f64, f64)>> = Default::default();
    let mut coarse_whole: Option<Option<(f64, f64)>> = None;
    // A skipped region past the domain in an OPEN direction lies on the
    // carrier's extension, where no control-net bound holds: decline there.
    let (coarse_open_u, coarse_open_v) = if coarse && extended {
        match face.surface.closed_directions() {
            Ok((closed_u, closed_v)) => (!closed_u, !closed_v),
            Err(_) => (true, true),
        }
    } else {
        (false, false)
    };
    let max_depth = COARSE_QUADTREE.with(|cell| cell.get()).map_or(MAX_DEPTH, |m| m.depth);
    mass_profile(|p| p.polygon_chords += polygons.iter().map(|poly| poly.points.len() as u64).sum::<u64>());
    let base_clip_started = super::profile::profile_started();
    let mut stack: Vec<([f64; 4], usize, Vec<Vec<[f64; 2]>>)> = Vec::new();
    // Two working vectors for every Sutherland–Hodgman pass in this call; only
    // a surviving fragment is handed to the stack as its own allocation.
    let mut clip_scratch: Vec<[f64; 2]> = Vec::new();
    let mut clip_result: Vec<[f64; 2]> = Vec::new();
    for upair in u_breaks.windows(2) {
        // The base grid's clip of every trim loop to every cell runs its u
        // passes once per grid column instead of once per cell
        // ([`clip_polygon_to_column_into`], filled the first time a cell of
        // the column needs that loop); the fragments are the four-pass
        // clip's, bit for bit.
        let mut columns: Vec<Option<Vec<[f64; 2]>>> = vec![None; polygons.len()];
        for vpair in v_breaks.windows(2) {
            let cell = [upair[0], upair[1], vpair[0], vpair[1]];
            let mut clipped: Vec<Vec<[f64; 2]>> = Vec::new();
            for (index, (polygon, bounds)) in polygons.iter().zip(&loop_boxes).enumerate() {
                // A loop wholly outside the cell clips to nothing —
                // unless it ENCLOSES the cell, which the bbox test
                // keeps (an enclosing loop's bbox covers the cell).
                if !(bounds[0] <= cell[1]
                    && bounds[1] >= cell[0]
                    && bounds[2] <= cell[3]
                    && bounds[3] >= cell[2])
                {
                    continue;
                }
                let column = columns[index].get_or_insert_with(|| {
                    let mut column = Vec::new();
                    clip_polygon_to_column_into(&polygon.points, cell[0], cell[1], &mut clip_scratch, &mut column);
                    column
                });
                clip_column_to_cell_into(column, cell[2], cell[3], &mut clip_scratch, &mut clip_result);
                if clip_result.len() >= 3 {
                    // Copy the fragment out rather than donating the buffer:
                    // the ping-pong vectors carry the WHOLE trim loop's
                    // capacity (thousands of chords on a big face) and handing
                    // that to a four-vertex fragment made every later cell
                    // re-grow it from nothing.
                    clipped.push(clip_result.clone());
                }
            }
            stack.push((cell, 0, clipped));
        }
    }
    mass_profile(|p| {
        p.base_cells += stack.len() as u64;
        p.base_clip_ms += super::profile::elapsed_ms(base_clip_started);
    });
    let memo_before = super::cell_memo::counts();
    let cells_started = super::profile::profile_started();
    while let Some((cell, depth, clipped)) = stack.pop() {
        // Inside [`with_coarse_quadtree`], a face's cells stop at the first
        // one that declines the reading. A declined measure never clears
        // (every update only sets `declined`), and its one caller, the coarse
        // sign certificate, drops a declined face's terms (reading it exactly
        // instead, or settling nothing), so the cells after it change nothing
        // that is used.
        if coarse && COARSE_QUADTREE.with(|cell| cell.get()).is_some_and(|m| m.declined) {
            break;
        }
        let cell_area = (cell[1] - cell[0]) * (cell[3] - cell[2]);
        if cell_area <= 0.0 {
            continue;
        }
        let mut winding = 0.0;
        let mut partial = false;
        for polygon in &clipped {
            let area = polygon_signed_area(polygon);
            if area.abs() >= cell_area * (1.0 - 1e-9) {
                winding += area.signum();
            } else if area.abs() > cell_area * 1e-12 {
                partial = true;
                break;
            }
        }
        if !partial {
            if winding.abs() <= 0.5 {
                continue;
            }
            mass_profile(|p| p.full_cells += 1);
            let full_started = super::profile::profile_started();
            let interior_stations = if extended && cell[0] >= u0 && cell[1] <= u1
                && cell[2] >= v0 && cell[3] <= v1 {
                super::integration::integrate_interior_cell_base(
                    face, cell, winding * orientation, kinds, &mut totals, &mut rules,
                )?
            } else { None };
            if let Some(stations) = interior_stations {
                mass_profile(|p| p.full_stations += stations as u64);
            } else if tensor_block {
                // The cell's own tensor blocks: the same stations, order and
                // weights as the one-block rule on a polynomial carrier, and
                // the panels and orders a RATIONAL one's weights ask for
                // (`rule`). Either way the u spans/basis rows and v
                // spans/basis rows of a block are evaluated once for it
                // instead of once per station.
                let stations = integrate_cell_scaled(
                    face,
                    cell,
                    winding * orientation,
                    kinds,
                    &mut totals,
                    &mut rules,
                )?;
                mass_profile(|p| p.full_stations += stations as u64);
            } else {
                // The covering-plane path keeps its per-station wrap, so it
                // reads the cell through `station` — at the same panels and
                // orders.
                let half_u = (cell[1] - cell[0]) * 0.5;
                let middle_u = (cell[1] + cell[0]) * 0.5;
                let half_v = (cell[3] - cell[2]) * 0.5;
                let middle_v = (cell[3] + cell[2]) * 0.5;
                let (u_panels, v_panels) = rules.panels(&face.surface, cell)?;
                let one_block = u_panels.len() == 1 && v_panels.len() == 1 && u_panels[0].order == GAUSS_COUNT && v_panels[0].order == GAUSS_COUNT;
                if one_block {
                    for i in 0..GAUSS_X.len() {
                        for j in 0..GAUSS_X.len() {
                            station(
                                middle_u + half_u * GAUSS_X[i],
                                middle_v + half_v * GAUSS_X[j],
                                winding * orientation * GAUSS_W[i] * GAUSS_W[j] * half_u * half_v,
                                &mut totals,
                            )?;
                        }
                    }
                    mass_profile(|p| p.full_stations += (GAUSS_X.len() * GAUSS_X.len()) as u64);
                } else {
                    for u_panel in &u_panels {
                        for v_panel in &v_panels {
                            for (u, u_weight) in u_panel.stations() {
                                for (v, v_weight) in v_panel.stations() {
                                    station(u, v, winding * orientation * u_weight * v_weight, &mut totals)?;
                                }
                            }
                            mass_profile(|p| p.full_stations += (u_panel.order * v_panel.order) as u64);
                        }
                    }
                }
            }
            mass_profile(|p| p.full_ms += super::profile::elapsed_ms(full_started));
            continue;
        }
        if depth < max_depth {
            let child_started = super::profile::profile_started();
            let middle_u = (cell[0] + cell[1]) * 0.5;
            let middle_v = (cell[2] + cell[3]) * 0.5;
            for child in [
                [cell[0], middle_u, cell[2], middle_v],
                [middle_u, cell[1], cell[2], middle_v],
                [cell[0], middle_u, middle_v, cell[3]],
                [middle_u, cell[1], middle_v, cell[3]],
            ] {
                let mut child_clipped: Vec<Vec<[f64; 2]>> = Vec::new();
                for polygon in &clipped {
                    clip_polygon_to_cell_into(
                        polygon,
                        child,
                        &mut clip_scratch,
                        &mut clip_result,
                    );
                    if clip_result.len() >= 3 {
                        child_clipped.push(clip_result.clone());
                    }
                }
                stack.push((child, depth + 1, child_clipped));
            }
            mass_profile(|p| p.child_clip_ms += super::profile::elapsed_ms(child_started));
            continue;
        }
        if coarse {
            // Left unintegrated: its fragments' measure, for the caller's bound.
            let (eps_u, eps_v) = (1e-12 * (u1 - u0).abs(), 1e-12 * (v1 - v0).abs());
            let past_open = (coarse_open_u && (cell[0] < u0 - eps_u || cell[1] > u1 + eps_u))
                || (coarse_open_v && (cell[2] < v0 - eps_v || cell[3] > v1 + eps_v));
            let measure: f64 = clipped.iter().map(|polygon| polygon_signed_area(polygon).abs()).sum();
            let bounds = coarse_reference.and_then(|reference| {
                let inside = cell[0] >= u0 && cell[1] <= u1 && cell[2] >= v0 && cell[3] <= v1;
                let span = inside.then(|| {
                    let surface = &face.surface;
                    let rows = surface.control_points.len();
                    let columns = surface.control_points.first().map_or(0, |row| row.len());
                    let i = knot_span_of(&surface.knots_u, surface.degree_u, rows, 0.5 * (cell[0] + cell[1]))?;
                    let j = knot_span_of(&surface.knots_v, surface.degree_v, columns, 0.5 * (cell[2] + cell[3]))?;
                    // The sub-net bound holds on the span only: a cell that
                    // reaches past it takes the whole net's.
                    let within = cell[0] >= surface.knots_u[i] && cell[1] <= surface.knots_u[i + 1]
                        && cell[2] >= surface.knots_v[j] && cell[3] <= surface.knots_v[j + 1];
                    within.then_some((i, j))
                }).flatten();
                match span {
                    Some(span) => *coarse_spans.entry(span).or_insert_with(|| {
                        super::solid_props::surface_flux_bounds_on_span(&face.surface, reference, span.0, span.1)
                            .or_else(|| super::solid_props::surface_flux_bounds(&face.surface, reference))
                    }),
                    None => *coarse_whole.get_or_insert_with(|| super::solid_props::surface_flux_bounds(&face.surface, reference)),
                }
            });
            note_coarse(|m| {
                m.skipped += measure;
                match bounds {
                    Some((n, r)) => {
                        m.flux += measure * n * r;
                        m.normal += measure * n;
                    }
                    None => m.declined = true,
                }
                m.declined |= past_open || !measure.is_finite();
            });
            continue;
        }
        mass_profile(|p| p.leaf_cells += 1);
        let leaf_started = super::profile::profile_started();
        for polygon in &clipped {
            for index in 1..polygon.len() - 1 {
                mass_profile(|p| p.tri_stations += TRIANGLE_CUBATURE.len() as u64);
                let a = polygon[0];
                let b = polygon[index];
                let c = polygon[index + 1];
                let jacobian =
                    0.5 * ((b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]));
                if jacobian.abs() <= 1e-30 {
                    continue;
                }
                for (bary, weight) in TRIANGLE_CUBATURE {
                    station(
                        bary[0] * a[0] + bary[1] * b[0] + bary[2] * c[0],
                        bary[0] * a[1] + bary[1] * b[1] + bary[2] * c[1],
                        orientation * weight * jacobian,
                        &mut totals,
                    )?;
                }
            }
        }
        mass_profile(|p| p.leaf_ms += super::profile::elapsed_ms(leaf_started));
    }
    mass_profile(|p| p.cells_ms += super::profile::elapsed_ms(cells_started));
    rules.ruled_area.report(rules.ruled_area_mode);
    if crate::profile::profile_enabled() {
        let after = super::cell_memo::counts();
        eprintln!("mass.cell_memo hits={} misses={}", after.0 - memo_before.0, after.1 - memo_before.1);
    }
    let corr_started = super::profile::profile_started();
    curved_boundary_correction(face, polygons, extended, domain, orientation, &station, &mut totals)?;
    mass_profile(|p| p.corr_ms += super::profile::elapsed_ms(corr_started));
    // On a complete sphere, clockwise trims can be holes in the whole
    // carrier. Normalizing their winding integrates the removed caps, while
    // containment and meshing retain their complement. Measure that same
    // complement. Winding rims and pole caps keep their existing routes.
    if let Some(crate::AnalyticSurface::Sphere { frame, radius }) = face.surface.analytic() {
        let mut no_winding = true;
        for rim in &face.loops {
            let mut travel = 0.0;
            for coedge in &rim.coedges {
                let [a, b] = coedge.pcurve.domain()?;
                travel += coedge.pcurve.evaluate(b)?.x - coedge.pcurve.evaluate(a)?.x;
            }
            no_winding &= travel.abs() <= 1e-7 * (u1 - u0);
        }
        let bottom = face.surface.evaluate(u0, v0)?;
        let top = face.surface.evaluate(u0, v1)?;
        let pole = frame.axis.scale(*radius);
        let band = 1e-8 * radius;
        let complete = face.surface.closed_directions()? == (true, false)
            && ((bottom.sub(frame.origin.sub(pole)).length() <= band
                && top.sub(frame.origin.add(pole)).length() <= band)
                || (bottom.sub(frame.origin.add(pole)).length() <= band
                    && top.sub(frame.origin.sub(pole)).length() <= band));
        if complete && no_winding && orientation != sign {
            for (value, kind) in totals.iter_mut().zip(kinds) {
                let whole = integrate_untrimmed(face, *kind)?;
                note_sliver(|m| m.complement = m.complement.max(whole.abs()));
                *value = whole - *value;
            }
        }
    }
    Ok(totals)
}

/// The knot span `i` (`knots[i] <= x < knots[i + 1]`, nonempty) holding
/// `x`, clamped to the net's last span at the domain's end; `None` outside
/// the knot vector or for a net of the wrong size.
fn knot_span_of(knots: &[f64], degree: usize, count: usize, x: f64) -> Option<usize> {
    if count <= degree || knots.len() < count + degree + 1 || !x.is_finite() {
        return None;
    }
    if !(x >= knots[degree] && x <= knots[count]) {
        return None;
    }
    let mut span = degree;
    while span + 1 < count && knots[span + 1] <= x {
        span += 1;
    }
    (knots[span] < knots[span + 1]).then_some(span)
}

/// Three-point Gauss–Legendre on [0, 1], across the sliver.
const ACROSS_X: [f64; 3] = [0.1127016653792583, 0.5, 0.8872983346207417];
const ACROSS_W: [f64; 3] = [5.0 / 18.0, 8.0 / 18.0, 5.0 / 18.0];

/// Add the signed region between every chord and the pcurve arc behind it.
///
/// Map the unit square onto the sliver: `Q(s, λ) = A(s) + λ·(C(t(s)) − A(s))`
/// with `A` the chord and `C` the arc, both from the chord's start at `s = 0`
/// to its end at `s = 1`. The square's boundary lands on the chord forward and
/// the arc backward, so by the degree formula ∫∫ f(Q)·det(DQ) ds dλ is the
/// integral of `f` weighted by the winding number of (chord − arc) — exactly
/// minus the piece the chord polygon is missing, with the sign coming out of
/// the Jacobian whichever side the arc bulges to and however it crosses the
/// chord. The polygon's own fans carry `orientation`, so the correction does
/// too. The sliver is thin and the integrand smooth, so eight stations along
/// the chord and three across resolve it to quadrature precision.
///
/// On the in-domain path the cells discard everything outside the domain, and
/// so does this: a station past the domain edge is skipped there and wrapped
/// by the periodic evaluator on the covering-plane path.
fn curved_boundary_correction(
    face: &FaceRecord,
    polygons: &[TrimPolygon],
    extended: bool,
    domain: [f64; 4],
    orientation: f64,
    station: &dyn Fn(f64, f64, f64, &mut [f64]) -> Result<(), String>,
    totals: &mut [f64],
) -> Result<(), String> {
    let [u0, u1, v0, v1] = domain;
    let eps_u = 1e-12 * (u1 - u0).abs();
    let eps_v = 1e-12 * (v1 - v0).abs();
    let skip_straight = SKIP_STRAIGHT_CORRECTIONS.with(|cell| cell.get());
    let measuring = sliver_measure_active();
    // On the covering-plane path a station past an OPEN direction reads the
    // carrier's tangent-plane extension, which the control net does not
    // bound; the measure declines the face at the first such station (a
    // closed direction wraps onto the carrier, and the in-domain path skips
    // or clamps a station past the domain).
    let (open_u, open_v) = if measuring && extended {
        match face.surface.closed_directions() {
            Ok((closed_u, closed_v)) => (!closed_u, !closed_v),
            Err(_) => (true, true),
        }
    } else {
        (false, false)
    };
    let mut measure = 0.0f64;
    // One straightness reading per coedge, taken the first time one of its
    // chords asks.
    let mut straight: Vec<Vec<Option<bool>>> = if skip_straight {
        face.loops.iter().map(|loop_record| vec![None; loop_record.coedges.len()]).collect()
    } else {
        Vec::new()
    };
    for polygon in polygons {
        let n = polygon.points.len();
        for (k, arc) in polygon.arcs.iter().enumerate() {
            let Some(arc) = arc else {
                continue;
            };
            if skip_straight {
                let slot = &mut straight[arc.loop_index][arc.coedge_index];
                let is_straight = *slot.get_or_insert_with(|| {
                    is_straight_in_uv(&face.loops[arc.loop_index].coedges[arc.coedge_index].pcurve)
                });
                if is_straight {
                    STRAIGHT_CORRECTIONS_SKIPPED.with(|cell| cell.set(cell.get() + 1));
                    continue;
                }
            }
            let p0 = polygon.points[k];
            let p1 = polygon.points[(k + 1) % n];
            let chord = [p1[0] - p0[0], p1[1] - p0[1]];
            let curve = &face.loops[arc.loop_index].coedges[arc.coedge_index].pcurve;
            let span = arc.t1 - arc.t0;
            mass_profile(|p| p.corr_chords += 1);
            // The sliver is walked in the chord's own parameter s ∈ [0, 1];
            // the arc behind it is this pcurve over [t0, t1], so the panels
            // and orders are ITS weights', mapped back to s.
            let panels = rule::curve_panels(curve, arc.t0, arc.t1)?;
            for panel in &panels {
                let (nodes, weights) = panel.nodes();
                let (lo, hi) = ((panel.lo - arc.t0) / span, (panel.hi - arc.t0) / span);
                mass_profile(|p| p.corr_stations += (nodes.len() * ACROSS_X.len()) as u64);
                for i in 0..nodes.len() {
                    let s = lo + (hi - lo) * 0.5 * (nodes[i] + 1.0);
                    let weight_s = 0.5 * weights[i] * (hi - lo);
                    let (point, tangent) = curve.deriv1(arc.t0 + s * span)?;
                    let on_arc = [point.x + arc.offset[0], point.y + arc.offset[1]];
                    let on_chord = [p0[0] + s * chord[0], p0[1] + s * chord[1]];
                    let deviation = [on_arc[0] - on_chord[0], on_arc[1] - on_chord[1]];
                    let deviation_s = [tangent.x * span - chord[0], tangent.y * span - chord[1]];
                    for j in 0..ACROSS_X.len() {
                        let lambda = ACROSS_X[j];
                        let q_s = [chord[0] + lambda * deviation_s[0], chord[1] + lambda * deviation_s[1]];
                        let jacobian = q_s[0] * deviation[1] - q_s[1] * deviation[0];
                        let u = on_chord[0] + lambda * deviation[0];
                        let v = on_chord[1] + lambda * deviation[1];
                        if !extended && (u < u0 - eps_u || u > u1 + eps_u || v < v0 - eps_v || v > v1 + eps_v) {
                            continue;
                        }
                        if measuring {
                            if (open_u && (u < u0 - eps_u || u > u1 + eps_u)) || (open_v && (v < v0 - eps_v || v > v1 + eps_v)) {
                                note_sliver(|m| m.declined = true);
                                return Ok(());
                            }
                            measure += (weight_s * ACROSS_W[j] * jacobian).abs();
                            continue;
                        }
                        station(u, v, -orientation * weight_s * ACROSS_W[j] * jacobian, totals)?;
                    }
                }
            }
        }
    }
    if measuring {
        if !measure.is_finite() {
            note_sliver(|m| m.declined = true);
        }
        note_sliver(|m| m.measure += measure);
    }
    Ok(())
}

pub fn integrate_trimmed(face: &FaceRecord, kind: Integrand) -> Result<f64, String> {
    Ok(integrate_trimmed_multi(face, &[kind])?[0])
}

pub(super) fn planar_metric(face: &FaceRecord) -> Result<f64, String> {
    let ku = crate::KnotVector::new(face.surface.knots_u.clone(), face.surface.degree_u)?;
    let kv = crate::KnotVector::new(face.surface.knots_v.clone(), face.surface.degree_v)?;
    let derivatives = face
        .surface
        .derivatives(ku.domain()[0], kv.domain()[0], 1)?;
    Ok(derivatives[1][0].cross(derivatives[0][1]).length())
}

