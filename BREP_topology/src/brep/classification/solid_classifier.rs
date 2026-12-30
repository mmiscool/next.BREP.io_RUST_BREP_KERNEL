use super::*;
use brep_geometry::certified_planar::line_surface::{span_hulls_meet, PreparedLineSurface};

fn spline_ray_cover_mode() -> crate::env_read::Mode {
    crate::mode_switch!("BREP_CLASSIFY_SPLINE_RAY_COVER", true)
}

fn face_normal(face: &FaceRecord, u: f64, v: f64) -> Result<Vec3, String> {
    let normal = match face.surface.normal(u, v) {
        Ok(normal) => normal,
        Err(error) => {
            // POLE RESCUE: at a collapsed parameterization pole (sphere pole,
            // cone apex) du×dv vanishes and `normal()` errors — which used to
            // propagate and kill the ENTIRE boolean (trial 9: a sphere placed
            // TANGENT at its pole dies with "Vec3.normalized: zero-length
            // vector" before any fragment is classified). The GEOMETRIC
            // normal is well-defined and continuous there; recover it by
            // stepping slightly inside the domain (at the pole every azimuth
            // shares the same limit normal, so the offset direction does not
            // matter). Escape hatch: BREP_POLE_NORMAL_RESCUE=0.
            if !error.contains("zero-length")
                || env_read!("BREP_POLE_NORMAL_RESCUE").as_deref() == Some("0")
            {
                return Err(error);
            }
            let [u0, u1] = face.surface.domain_u()?;
            let [v0, v1] = face.surface.domain_v()?;
            let step_u = (u1 - u0) * 1e-4;
            let step_v = (v1 - v0) * 1e-4;
            let inner_u = u.clamp(u0 + step_u, u1 - step_u);
            let inner_v = v.clamp(v0 + step_v, v1 - step_v);
            let mut recovered = None;
            for (cu, cv) in [(u, inner_v), (inner_u, v), (inner_u, inner_v)] {
                if let Ok(normal) = face.surface.normal(cu, cv) {
                    recovered = Some(normal);
                    break;
                }
            }
            match recovered {
                Some(normal) => normal,
                None => return Err(error),
            }
        }
    };
    Ok(if face.same_sense {
        normal
    } else {
        normal.scale(-1.0)
    })
}

/// UV band equivalent to a spatial band of `spatial` at (u, v), derived
/// from the local surface derivative magnitudes (`tolerance.rs`
/// `surface_uv_tolerance`).  Capped to a fraction of the smaller domain
/// span so a pole or collapsed direction cannot widen the band into the
/// whole face.
fn face_uv_tolerance(face: &FaceRecord, u: f64, v: f64, spatial: f64) -> f64 {
    surface_uv_band(&face.surface, u, v, spatial)
}

/// [`face_uv_tolerance`] for a bare carrier.
pub fn surface_uv_band(surface: &crate::NurbsSurface, u: f64, v: f64, spatial: f64) -> f64 {
    let Ok(derivatives) = surface.derivatives_small(u, v, 1) else {
        return spatial;
    };
    let band = crate::tolerance::surface_uv_tolerance(
        spatial,
        derivatives[1][0].length(),
        derivatives[0][1].length(),
    );
    band.min(surface_uv_band_cap(surface))
}

fn surface_uv_band_cap(surface: &crate::NurbsSurface) -> f64 {
    match (surface.domain_u(), surface.domain_v()) {
        (Ok([u0, u1]), Ok([v0, v1])) => ((u1 - u0).min(v1 - v0) * 0.05).max(1e-12),
        _ => f64::INFINITY,
    }
}

/// Upper bound for the face trim band of either ray path. Also covers the
/// spatial fallback when the local derivative evaluation fails.
#[doc(hidden)]
pub fn ray_trim_uv_band_upper(surface: &crate::NurbsSurface, tolerance: f64) -> f64 {
    surface_uv_band_cap(surface).max((tolerance * 10.0) * SINGLE_RAY_TRIM_MARGIN)
}

/// Upper band for the first centre read with a proved lower bound on the
/// smaller rounded partial length. A clear centre read never takes the
/// optional metric trim samples. A failed derivative read returns spatial
/// directly, so include that fallback separately from the chart cap.
#[doc(hidden)]
pub fn affine_ray_trim_uv_band_upper(
    surface: &crate::NurbsSurface,
    tolerance: f64,
    partial_length_lower: f64,
) -> f64 {
    let former = ray_trim_uv_band_upper(surface, tolerance);
    let spatial = ((tolerance * 10.0).next_up() * SINGLE_RAY_TRIM_MARGIN).next_up();
    let band = crate::tolerance::parametric_tolerance(spatial, partial_length_lower).next_up();
    if !spatial.is_finite() || !band.is_finite() || !partial_length_lower.is_finite()
        || partial_length_lower < 0.0
    {
        return former;
    }
    former.min(band.min(surface_uv_band_cap(surface)).max(spatial))
}

/// `BREP_CLASSIFY_METRIC_TRIM_CHECK` (default off): compute the old read and
/// the metric read side by side and print each ray hit where they differ.
fn metric_trim_check() -> bool {
    switch!("BREP_CLASSIFY_METRIC_TRIM_CHECK", false)
}

/// The trim read of a ray's crossing at `(u, v)`, with its `Boundary` band
/// measured in space along each parameter direction. [`face_uv_tolerance`]
/// is one uv radius, `spatial / min(|Su|, |Sv|)`: on a wall 5e-3 tall and a
/// dozen long (|Su| 11, |Sv| 8.8e-3) a 1e-6 band read 1.1e-4 in u, 1.25e-3 in
/// space, and every ray from a point within a millimetre of the wall's corner
/// edge read `Boundary` there and gave up ("no clean ray direction").
///
/// The spatial band is the ellipse with semi-axes `spatial / |Su|` and
/// `spatial / |Sv|` about the hit. When the two differ by more than 4×, a hit
/// the isotropic band reads `Boundary` is read again with the ellipse's minor
/// radius at its centre and at its eight tips every 45°. It stays `Boundary`
/// unless all nine reads agree on one side. A straight trim within the
/// ellipse misses all nine only if it cuts off a cap between two tips, at
/// least `cos 22.5°` (0.92) of the band from the hit. Hits on a near-isotropic
/// chart and hits the old band reads `Inside` or `Outside` read as before.
fn metric_trim(
    face: &FaceRecord,
    u: f64,
    v: f64,
    spatial: f64,
    trim: &dyn Fn(Vec2, f64) -> Result<PolygonClass, String>,
) -> Result<PolygonClass, String> {
    let band = face_uv_tolerance(face, u, v, spatial);
    let old = trim(Vec2 { x: u, y: v }, band)?;
    let check = metric_trim_check();
    if old != PolygonClass::Boundary {
        return Ok(old);
    }
    let Ok(derivatives) = face.surface.derivatives(u, v, 1) else {
        return Ok(old);
    };
    let cap = match (face.surface.domain_u(), face.surface.domain_v()) {
        (Ok([u0, u1]), Ok([v0, v1])) => ((u1 - u0).min(v1 - v0) * 0.05).max(1e-12),
        _ => f64::INFINITY,
    };
    let along_u = crate::tolerance::parametric_tolerance(spatial, derivatives[1][0].length()).min(cap);
    let along_v = crate::tolerance::parametric_tolerance(spatial, derivatives[0][1].length()).min(cap);
    let minor = along_u.min(along_v);
    if !(minor > 0.0) || along_u.max(along_v) <= 4.0 * minor {
        return Ok(old);
    }
    let centre = trim(Vec2 { x: u, y: v }, minor)?;
    let mut answer = centre;
    if centre != PolygonClass::Boundary {
        for step in 0..8 {
            let angle = step as f64 * std::f64::consts::FRAC_PI_4;
            let tip = Vec2 { x: u + along_u * angle.cos(), y: v + along_v * angle.sin() };
            if trim(tip, minor)? != centre {
                answer = PolygonClass::Boundary;
                break;
            }
        }
    }
    if check && answer != old {
        eprintln!(
            "classify metric trim: face {} uv ({u:.9}, {v:.9}) band {band:.3e} axes ({along_u:.3e}, {along_v:.3e}) old {old:?} metric {answer:?}",
            face.id
        );
    }
    Ok(answer)
}

#[path = "solid_classifier_on_metric_trim.rs"]
mod on_metric_trim;

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum PointClass {
    In,
    Out,
    On,
}

#[derive(Clone, Copy, Debug, Serialize)]
pub struct PointClassification {
    pub class: PointClass,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub on_normal: Option<Vec3>,
}

/// Per-thread counters for the classifier, printed by
/// [`classify_profile_report`] when `BREP_PROFILE` is set: how many point
/// queries ran, how many face projections and trim tests the On band cost,
/// how many rays were cast and how many face intersections and trim tests
/// they cost, and the wall time of each part. When the switch is off every
/// counter is one thread-local flag test.
#[derive(Default, Clone, Copy)]
pub struct ClassifyProfile {
    pub enabled: bool,
    pub classify_calls: u64,
    pub band_candidates: u64,
    pub band_project_ms: f64,
    pub band_trim_tests: u64,
    pub band_trim_ms: f64,
    pub rays: u64,
    pub ray_faces: u64,
    pub ray_csi_ms: f64,
    /// Ray-face intersections the exact lane seeded and
    /// the ones it declined to the sampled search.
    pub ray_exact_faces: u64,
    pub ray_fallback_faces: u64,
    pub ray_trim_tests: u64,
    pub ray_trim_ms: f64,
    pub coincident_calls: u64,
    pub coincident_ms: f64,
    pub classifier_builds: u64,
    pub classifier_build_ms: f64,
}

thread_local! {
    static CLASSIFY_PROFILE: std::cell::Cell<ClassifyProfile> =
        const { std::cell::Cell::new(ClassifyProfile {
            enabled: false, classify_calls: 0, band_candidates: 0, band_project_ms: 0.0,
            band_trim_tests: 0, band_trim_ms: 0.0, rays: 0, ray_faces: 0, ray_csi_ms: 0.0,
            ray_exact_faces: 0, ray_fallback_faces: 0, ray_trim_tests: 0, ray_trim_ms: 0.0, coincident_calls: 0, coincident_ms: 0.0,
            classifier_builds: 0, classifier_build_ms: 0.0,
        }) };
}

impl crate::profile::Counters for ClassifyProfile {
    fn armed(&self) -> bool {
        self.enabled
    }
}

fn classify_profile(update: impl FnOnce(&mut ClassifyProfile)) {
    crate::profile::update(&CLASSIFY_PROFILE, update)
}

fn classify_profile_started() -> Option<web_time::Instant> {
    crate::profile::started(&CLASSIFY_PROFILE)
}

use crate::profile::elapsed_ms as classify_elapsed_ms;

/// Arm the classifier counters (reset to zero) when `BREP_PROFILE` is set.
pub fn classify_profile_begin() {
    let enabled = crate::profile::profile_enabled();
    CLASSIFY_PROFILE.with(|cell| {
        cell.set(ClassifyProfile {
            enabled,
            ..ClassifyProfile::default()
        })
    });
}

/// Print the counters gathered since [`classify_profile_begin`] under
/// `label` and disarm them. Silent when profiling is off.
pub fn classify_profile_report(label: &str) {
    let p = CLASSIFY_PROFILE.with(|cell| cell.get());
    if !p.enabled {
        return;
    }
    profile_line!(
        "classify.profile {label} calls={} builds={} build_ms={:.2} band: candidates={} project_ms={:.2} trim_tests={} trim_ms={:.2} rays={} ray_faces={} csi_ms={:.2} exact_faces={} fallback_faces={} ray_trim_tests={} ray_trim_ms={:.2} coincident: calls={} ms={:.2}",
        p.classify_calls, p.classifier_builds, p.classifier_build_ms, p.band_candidates,
        p.band_project_ms, p.band_trim_tests, p.band_trim_ms, p.rays, p.ray_faces,
        p.ray_csi_ms, p.ray_exact_faces, p.ray_fallback_faces, p.ray_trim_tests, p.ray_trim_ms, p.coincident_calls, p.coincident_ms,
    );
    CLASSIFY_PROFILE.with(|cell| cell.set(ClassifyProfile::default()));
}

/// One ray-face intersection of the ray pass: a ray against an ANALYTIC face
/// is seeded with its closed-form roots (`crate::exact_line_surface`) instead
/// of the sampled search's 32-sample scan, then solved and filtered by the
/// same code; a face that admits no seeds takes the sampled search. Counted on
/// the profile as `exact_faces` / `fallback_faces` (never timed).
fn ray_face_intersections(
    sub_ray: &NurbsCurve,
    surface: &crate::NurbsSurface,
    tolerance: f64,
) -> Result<Vec<crate::CurveSurfaceIntersection>, String> {
    ray_face_hits(sub_ray, surface, tolerance).map(|(hits, _)| hits)
}

/// [`ray_face_intersections`], with whether every hit is a closed-form root:
/// `true` only when the face took the exact analytic lane and each of its
/// seeds solved to its own hit (no seed dropped by the gap filter or merged
/// by the duplicate guard). A hit set read this way cannot have lost a root
/// to sampling, the failure the ray-agreement vote guards against.
fn ray_face_hits(
    sub_ray: &NurbsCurve,
    surface: &crate::NurbsSurface,
    tolerance: f64,
) -> Result<(Vec<crate::CurveSurfaceIntersection>, bool), String> {
    if let Some(seeds) = crate::exact_line_surface::exact_line_surface_seeds(sub_ray, surface, tolerance) {
        classify_profile(|p| p.ray_exact_faces += 1);
        let roots = seeds.len();
        let hits = crate::curve_surface_intersection::intersect_curve_surface_from_seeds(sub_ray, surface, tolerance, seeds)?;
        let exact = hits.len() == roots;
        return Ok((hits, exact));
    }
    ray_face_sampled(sub_ray, surface, tolerance).map(|hits| (hits, false))
}

fn ray_face_sampled(
    sub_ray: &NurbsCurve,
    surface: &crate::NurbsSurface,
    tolerance: f64,
) -> Result<Vec<crate::CurveSurfaceIntersection>, String> {
    classify_profile(|p| p.ray_fallback_faces += 1);
    crate::curve_surface_intersection::intersect_ray_surface(sub_ray, surface, tolerance)
}

/// `BREP_CLASSIFY_SINGLE_EXACT_RAY` (default on; `=0` off, `=check` compares): the ray-agreement
/// vote takes the FIRST clean direction's verdict without a second one when that ray is exact
/// and clear of every trim:
/// - every face it met took the closed-form analytic lane with no root dropped or merged
///   ([`ray_face_hits`]), and none took the spline ray cover;
/// - every crossing (in or out of its face's trim) lies more than
///   [`SINGLE_RAY_TRIM_MARGIN`] On bands from that face's trim boundary, read in space;
/// - along the ray, every hit lies more than that margin from the point and from every other hit;
/// - every face it hits has straight trim edges in its parameters (a box's faces, the walls of a
///   cylinder, cone or sphere between iso-lines), so its trim test reads the exact boundary;
/// - its crossings, read by the outward normal, alternate leaving and entering and the last one
///   leaves. On the conformance suite's shaft a hair off its bore's axis a single ray otherwise read
///   the other parity: a cap crescent narrower than the margin read a passing hit Inside its trim.
///
/// The vote guards against a root lost by the sampled search, and against a ray grazing a trim edge
/// or vertex, where two faces both count the hit or neither does. The first cannot happen to
/// closed-form roots; the margin excludes the second. Otherwise the vote runs as before.
/// On a ray that may still qualify, each crossing's trim is read first at the margin band; only a
/// `Boundary` there takes the ordinary read (which then disqualifies the ray).
/// In check mode the vote always runs, the qualifying verdict is computed alongside, and each point
/// where the two differ, or where the margin read and the ordinary read of a crossing disagree, is
/// reported (`classify.single_exact_ray DIFFERS`) and counted; the counts print once when the
/// classifier is dropped (`CLASSIFY_SINGLE_EXACT_RAY`).
fn single_exact_ray_mode() -> crate::env_read::Mode {
    crate::mode_switch!("BREP_CLASSIFY_SINGLE_EXACT_RAY", true)
}

/// Whether a trim curve is exact as a polygon in parameter space: degree one, or every control
/// point on the chord between its ends (to 1e-12 of the chord's length).
fn straight_pcurve(curve: &NurbsCurve) -> bool {
    if curve.degree == 1 {
        return true;
    }
    let points: Option<Vec<Vec3>> = curve.control_points.iter().map(|point| point.point().ok()).collect();
    let Some(points) = points else { return false };
    let (Some(&first), Some(&last)) = (points.first(), points.last()) else { return false };
    let chord = last.sub(first);
    let length = (chord.x * chord.x + chord.y * chord.y).sqrt();
    if !(length > 0.0) {
        return false;
    }
    points.iter().all(|point| {
        let offset = point.sub(first);
        ((offset.x * chord.y - offset.y * chord.x) / length).abs() <= 1e-12 * length
            && offset.x * chord.x + offset.y * chord.y >= -1e-12 * length * length
            && offset.x * chord.x + offset.y * chord.y <= (1.0 + 1e-12) * length * length
    })
}

/// The clearance a single exact ray's crossings need from their trims, from the point and from
/// one another, in On bands (spatial).
const SINGLE_RAY_TRIM_MARGIN: f64 = 100.0;


/// Point-in-solid classification with per-solid precomputation: face
/// bounds, the solid box, and a face BVH are built once so repeated
/// queries (boolean fragment selection asks once per fragment) prune to
/// the few faces a probe point or ray can actually touch.
pub struct SolidClassifier<'a> {
    faces: Vec<&'a FaceRecord>,
    face_boxes: Vec<Aabb>,
    bounds: Aabb,
    bvh: Bvh,
    tolerance: f64,
    /// `(region, cap)`: within `region` the On and coincident-On bands reach
    /// at most `cap` (the feature-scale design's B6/B6′; empty unless the boolean
    /// sets it with [`Self::with_coincident_caps`]).
    coincident_caps: Vec<(Aabb, f64)>,
    /// Each face's prepared trim record, held for the classifier's life.
    prepared: std::cell::RefCell<Vec<Option<std::rc::Rc<PreparedFace>>>>,
    /// Proof preparation belongs to the immutable faces borrowed for this
    /// classifier. Ordinary mode never allocates these slots.
    spline_ray_covers: std::cell::RefCell<Vec<std::cell::OnceCell<Option<PreparedLineSurface<'a>>>>>,
    spline_ray_check: std::cell::Cell<(usize, usize)>,
    spline_ray_reach: std::cell::Cell<(usize, usize, usize)>,
    /// `BREP_CLASSIFY_SINGLE_EXACT_RAY=check`: (points voted, points a single exact ray
    /// qualified for, verdicts that differed from the vote, crossings whose margin and
    /// ordinary trim reads differed).
    single_ray_check: std::cell::Cell<[usize; 4]>,
    /// `BREP_CLASSIFY_SINGLE_EXACT_RAY`: per face, whether every trim edge is straight in the
    /// face's parameters (read on first need).
    straight_trims: std::cell::RefCell<Vec<Option<bool>>>,
}

impl Drop for SolidClassifier<'_> {
    fn drop(&mut self) {
        let (points, changed) = self.spline_ray_check.get();
        if points > 0 {
            let (rays, candidates, covered) = self.spline_ray_reach.get();
            eprintln!("CLASSIFY_SPLINE_RAY_COVER points={points} changed={changed} rays={rays} candidates={candidates} covered={covered}");
        }
        let [points, qualified, differ, trim_differ] = self.single_ray_check.get();
        if points > 0 {
            eprintln!("CLASSIFY_SINGLE_EXACT_RAY points={points} qualified={qualified} differ={differ} trim_differ={trim_differ}");
        }
    }
}

/// Clip the segment `start + s·direction, s ∈ [0, length]` to `bounds`
/// (slab test).  Returns the clipped `[s_entry, s_exit]` span, or None when
/// the segment misses the box.
fn clip_segment_to_aabb(
    start: Vec3,
    direction: Vec3,
    length: f64,
    bounds: &Aabb,
) -> Option<[f64; 2]> {
    let mut s0 = 0.0f64;
    let mut s1 = length;
    for axis in 0..3 {
        let (origin, delta, minimum, maximum) = match axis {
            0 => (start.x, direction.x, bounds.minimum.x, bounds.maximum.x),
            1 => (start.y, direction.y, bounds.minimum.y, bounds.maximum.y),
            _ => (start.z, direction.z, bounds.minimum.z, bounds.maximum.z),
        };
        if delta.abs() <= 1e-15 {
            if origin < minimum || origin > maximum {
                return None;
            }
            continue;
        }
        let mut near = (minimum - origin) / delta;
        let mut far = (maximum - origin) / delta;
        if near > far {
            std::mem::swap(&mut near, &mut far);
        }
        s0 = s0.max(near);
        s1 = s1.min(far);
        if s0 > s1 {
            return None;
        }
    }
    Some([s0, s1])
}

/// The box of a planar face is its boundary's (the control points of the edges its loops
/// use), not its carrier's. A linear function over a plane region takes its
/// extremes on the region's boundary, so the region lies in the boundary's
/// box. A boolean's planar faces keep the carrier they were cut from: on a
/// molded bottle cap 180 of 484 planes span up to 85 times their trims, every
/// ray met about 100 face boxes against 14 on the same body read back from
/// STEP, and 4096 points took 57 s against 8 s.
///
/// The box of a planar face's boundary curves, when every coedge's edge is
/// known; `None` for a curved face, a face with no loop, or a missing edge.
fn planar_trim_box(face: &FaceRecord, edges: &std::collections::HashMap<u64, &crate::topology::EdgeRecord>) -> Option<Aabb> {
    if edges.is_empty() || face.loops.is_empty() || !face.surface.is_affine().unwrap_or(false) {
        return None;
    }
    let mut trimmed = Aabb::empty();
    for coedge in face.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
        let edge = edges.get(&coedge.edge_id)?;
        trimmed.include(Aabb::from_curve_controls(&edge.curve).ok()?);
    }
    Some(trimmed)
}

impl<'a> SolidClassifier<'a> {
    pub fn new(solid: &'a BrepSolid, tolerance: f64) -> Result<Self, String> {
        let build_started = classify_profile_started();
        let faces: Vec<&FaceRecord> = solid.shells.iter().flat_map(|shell| &shell.faces).collect();
        let edges: std::collections::HashMap<u64, &crate::topology::EdgeRecord> = solid.edges.iter().map(|edge| (edge.id, edge)).collect();
        let face_boxes = faces
            .iter()
            .map(|face| match planar_trim_box(face, &edges) {
                Some(trimmed) => Ok(trimmed),
                None => Aabb::from_surface_controls(&face.surface),
            })
            .collect::<Result<Vec<_>, _>>()?;
        let mut bounds = Aabb::empty();
        for face_box in &face_boxes {
            bounds.include(*face_box);
        }
        let bvh = Bvh::build(&face_boxes);
        classify_profile(|p| {
            p.classifier_builds += 1;
            p.classifier_build_ms += classify_elapsed_ms(build_started);
        });
        Ok(Self {
            faces,
            face_boxes,
            bounds,
            bvh,
            tolerance,
            coincident_caps: Vec::new(),
            prepared: std::cell::RefCell::new(Vec::new()),
            spline_ray_covers: std::cell::RefCell::new(Vec::new()),
            spline_ray_check: std::cell::Cell::new((0, 0)),
            spline_ray_reach: std::cell::Cell::new((0, 0, 0)),
            single_ray_check: std::cell::Cell::new([0; 4]),
            straight_trims: std::cell::RefCell::new(Vec::new()),
        })
    }

    /// The trim test of face `index` (`face`) at `point`: [`parameter_point_in_face`],
    /// read on the face's prepared record held by this classifier. `prepared_face` hashes the
    /// whole face to find that record on every call (3.1% of kernel CPU on
    /// the conformance cases around the board's median, S1's prof6); the
    /// record is the one the cache returns, so the answer is the same.
    fn trim_test(&self, index: usize, face: &FaceRecord, point: Vec2, tolerance: f64) -> Result<PolygonClass, String> {
        let prepared = {
            let mut held = self.prepared.borrow_mut();
            if held.len() != self.faces.len() {
                held.resize(self.faces.len(), None);
            }
            match &held[index] {
                Some(record) => record.clone(),
                None => {
                    let record = prepared_face(face);
                    held[index] = Some(record.clone());
                    record
                }
            }
        };
        parameter_point_in_face_prepared(face, &prepared, point, tolerance)
    }

    /// The orientation a chord through `through` along `direction` reads, or
    /// `None` when the chord cannot tell (the boolean's sign chords).
    ///
    /// The chord runs from outside the faces' box to outside it, so a closed,
    /// consistently oriented boundary is entered and left in turn: its hits,
    /// ordered along the chord, alternate between outward normals against
    /// the chord and along it, and their number is even. `Some(true)` when
    /// they do and the first is an entry (material lies behind the normals,
    /// as on a solid of positive volume), `Some(false)` when they do and the
    /// first is an exit (inside out). `None` when any hit is tangential,
    /// grazes (`|n · d|` under 1e-2), falls in a trim's boundary band, sits
    /// within the On band of another hit, when the hits do not alternate or
    /// are odd in number (a root the finder lost, or a face reversed against
    /// its neighbours), or when no hit lies within the On band of `through`
    /// (the aimed face itself was missed).
    pub fn chord_orientation(&self, through: Vec3, direction: Vec3) -> Result<Option<bool>, String> {
        let on_tolerance = self.tolerance * 10.0;
        let direction = direction.normalized()?;
        let middle = self.bounds.minimum.add(self.bounds.maximum).scale(0.5);
        let reach = self.bounds.diagonal() + through.sub(middle).length() + 1.0;
        let start = through.sub(direction.scale(reach));
        let length = 2.0 * reach;
        let end = start.add(direction.scale(length));
        let mut candidates = Vec::new();
        self.bvh.intersecting_segment(start, end, on_tolerance, &mut candidates);
        candidates.sort_unstable();
        // (distance along the chord, the outward normal along it).
        let mut hits: Vec<(f64, bool)> = Vec::new();
        let mut aimed = false;
        for &index in &candidates {
            let face = self.faces[index];
            let margin = on_tolerance.max(self.face_boxes[index].diagonal() * 1e-3);
            let Some([span_start, span_end]) =
                clip_segment_to_aabb(start, direction, length, &self.face_boxes[index].expanded(margin))
            else {
                continue;
            };
            let span_start = (span_start - margin).max(0.0);
            let span_end = (span_end + margin).min(length);
            if span_end - span_start <= 1e-12 {
                continue;
            }
            let sub_ray = make_line(start.add(direction.scale(span_start)), start.add(direction.scale(span_end)))?;
            for intersection in ray_face_intersections(&sub_ray, &face.surface, self.tolerance)? {
                if intersection.tangential {
                    return Ok(None);
                }
                let uv = Vec2 { x: intersection.u, y: intersection.v };
                match self.trim_test(index, face, uv, face_uv_tolerance(face, uv.x, uv.y, on_tolerance))? {
                    PolygonClass::Outside => continue,
                    PolygonClass::Boundary => return Ok(None),
                    PolygonClass::Inside => {}
                }
                let along = face_normal(face, uv.x, uv.y)?.dot(direction);
                if along.abs() < 1e-2 {
                    return Ok(None);
                }
                if intersection.point.sub(through).length() <= on_tolerance {
                    aimed = true;
                }
                hits.push((intersection.point.sub(start).dot(direction), along > 0.0));
            }
        }
        if !aimed || hits.is_empty() || hits.len() % 2 == 1 {
            return Ok(None);
        }
        hits.sort_by(|a, b| a.0.total_cmp(&b.0));
        for pair in hits.windows(2) {
            if pair[1].0 - pair[0].0 <= on_tolerance || pair[1].1 == pair[0].1 {
                return Ok(None);
            }
        }
        Ok(Some(!hits[0].1))
    }

    /// Cheap On-band probe: is the point within the classifier's On
    /// tolerance of ANY face carrier (trim not checked — conservative)?
    /// Used to guard adjacency propagation: fragments near the other
    /// solid's surface need the full normal-based On decision, everything
    /// else can inherit its fate from a neighbor.
    pub fn near_surface(&self, point: Vec3) -> Result<bool, String> {
        let on_tolerance = self.tolerance * 10.0;
        if !self.bounds.expanded(on_tolerance).contains(point) {
            return Ok(false);
        }
        let mut candidates = Vec::new();
        self.bvh
            .containing_point(point, on_tolerance, &mut candidates);
        for &index in &candidates {
            let projection = project_point_to_surface(&self.faces[index].surface, point)?;
            if projection.distance <= on_tolerance {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Conservative carrier-proximity probe: is `point` within `band` of ANY
    /// face's carrier surface (trim NOT checked)?  A strict superset of the
    /// `On` verdict (which additionally requires the point to fall in a face's
    /// trim), so callers that want to skip every point that *might* be on or
    /// near the boundary — the semantic oracle's On-skip — can rely on a `true`
    /// here to mean "not safely In/Out".  `band` is taken explicitly so the
    /// caller can widen it to a size-relative width and absorb near-coincidence
    /// gaps (Golovanov §4.13 derived tolerances).
    pub fn within_band(&self, point: Vec3, band: f64) -> Result<bool, String> {
        if !self.bounds.expanded(band).contains(point) {
            return Ok(false);
        }
        let mut candidates = Vec::new();
        self.bvh.containing_point(point, band, &mut candidates);
        for &index in &candidates {
            let projection = project_point_to_surface(&self.faces[index].surface, point)?;
            if projection.distance <= band {
                return Ok(true);
            }
        }
        Ok(false)
    }

    pub fn classify(&self, point: Vec3) -> Result<PointClassification, String> {
        // `BREP_REAL_ROOTS_QUADRATIC=check`: the point is read with the degree-2 closed form off
        // and on, every differing verdict is reported, and the reading without it is returned.
        if crate::poly::quadratic_closed_form_mode() == crate::env_read::Mode::Check
            && !crate::poly::quadratic_closed_form_forced()
        {
            let kept = crate::poly::with_quadratic_closed_form(false, || self.classify(point));
            let closed = crate::poly::with_quadratic_closed_form(true, || self.classify(point));
            let same = match (&kept, &closed) {
                (Ok(a), Ok(b)) => a.class == b.class,
                (Err(a), Err(b)) => a == b,
                _ => false,
            };
            if !same {
                eprintln!(
                    "classify.real_roots_quadratic_check VERDICT_DIFFERS point={point:?} bisected={:?} closed={:?}",
                    kept.as_ref().map(|r| r.class),
                    closed.as_ref().map(|r| r.class)
                );
            }
            return kept;
        }
        match spline_ray_cover_mode() {
            crate::env_read::Mode::Off => self.classify_unchecked(point, false),
            crate::env_read::Mode::On => self.classify_unchecked(point, true),
            crate::env_read::Mode::Check => {
                let kept = self.classify_unchecked(point, false);
                let covered = self.classify_unchecked(point, true);
                let verdict = |result: &Result<PointClassification, String>| {
                    result.as_ref().map(|read| read.class).map_err(String::clone)
                };
                let (old, new) = (verdict(&kept), verdict(&covered));
                let changed = old != new;
                let (points, differences) = self.spline_ray_check.get();
                self.spline_ray_check.set((points + 1, differences + usize::from(changed)));
                if changed {
                    eprintln!("classify.spline_ray_cover VERDICT_DIFFERS point={point:?} sampled={old:?} covered={new:?}");
                }
                kept
            }
        }
    }


    fn classify_unchecked(&self, point: Vec3, spline_ray_cover: bool) -> Result<PointClassification, String> {
    let _wall = crate::wall_profile::Scope::enter(crate::wall_profile::CLASSIFY);
        classify_profile(|p| p.classify_calls += 1);
        let tolerance = self.tolerance;
        if !self.bounds.expanded(tolerance).contains(point) {
            return Ok(PointClassification {
                class: PointClass::Out,
                on_normal: None,
            });
        }
        // FEATURE SCALE B6′ (no caps unless the boolean sets them):
        // the On band (1e-6) reaches across a slab 1e-6 thick, so the middle
        // of the hairline slot's strips read On its walls, not In the saw.
        let on_tolerance = self.capped_band(point, tolerance * 10.0);
        if !self.coincident_caps.is_empty() && env_read!("BREP_DEBUG_FEATURE_SCALE").is_some() {
            eprintln!("feature_scale: classify at {point:?} on band {on_tolerance:.3e} (uncapped {:.3e}, {} caps)", tolerance * 10.0, self.coincident_caps.len());
        }
        // THIN-BODY BAND: where the body is
        // thinner than four On bands at a face the point lies within the band
        // of, the band is capped at a quarter of the body's local thickness
        // there, measured exactly along the face's inward normal from the
        // point's foot to the next face. A lens 1.8e-6 thick read a point
        // 4.7e-7 outside it On its wall (the band is 1e-6), so inside.
        if let Some(cap) = self.thin_body_cap(point, on_tolerance)? {
            if cap < on_tolerance {
                // The rays then read crossings at a tenth of the cap: at
                // the classifier's own tolerance two crossings of a wall
                // 8e-7 across merge into one.
                let ray_tolerance = (0.1 * cap).min(self.tolerance);
                return self.classify_banded(point, cap, ray_tolerance, spline_ray_cover);
            }
        }
        self.classify_banded(point, on_tolerance, self.tolerance, spline_ray_cover)
    }

    /// The least quarter of the body's local thickness at every face whose
    /// band `band` reaches the point inside its trim, where that thickness is
    /// under four bands: from the point's foot on the face, along the face's
    /// inward normal, to the nearest other boundary point within four bands
    /// (a face's own surface is passed over at its foot). `None` where the
    /// body is no thinner than that.
    fn thin_body_cap(&self, point: Vec3, band: f64) -> Result<Option<f64>, String> {
        let mut candidates = Vec::new();
        self.bvh.containing_point(point, band, &mut candidates);
        let mut cap: Option<f64> = None;
        let reach = 4.0 * band;
        for &index in &candidates {
            let face = self.faces[index];
            let projection = project_point_to_surface(&face.surface, point)?;
            if projection.distance > band {
                continue;
            }
            let uv = Vec2 { x: projection.u, y: projection.v };
            if self.trim_test(index, face, uv, face_uv_tolerance(face, projection.u, projection.v, band))? == PolygonClass::Outside {
                continue;
            }
            let Ok(normal) = face_normal(face, projection.u, projection.v) else { continue };
            let inward = normal.scale(-1.0);
            // The probe starts a thousandth of a band inside, past its own
            // wall (no self-hit to exclude, at any distance from the origin),
            // and reads the hits at that resolution (the intersection merges
            // hits within ten of its tolerance; at the classifier's own a
            // wall 8e-7 across would merge with its foot).
            let resolution = 1e-3 * band;
            let foot = projection.point;
            // At least four ulps of the foot (`BREP_CLASSIFY_PROBE_ULP`, default on).
            let offset = crate::band_hygiene::probe_offset(band, foot);
            let from = foot.add(inward.scale(offset));
            let to = foot.add(inward.scale(reach));
            let mut hits = Vec::new();
            self.bvh.intersecting_segment(from, to, band, &mut hits);
            let ray = make_line(from, to)?;
            for &other in &hits {
                let other_face = self.faces[other];
                for hit in ray_face_intersections(&ray, &other_face.surface, resolution)? {
                    let distance = hit.point.sub(foot).length();
                    if !(distance > offset) || distance > reach {
                        continue;
                    }
                    let trim = self.trim_test(other,
                        other_face,
                        Vec2 { x: hit.u, y: hit.v },
                        face_uv_tolerance(other_face, hit.u, hit.v, resolution),
                    )?;
                    if trim != PolygonClass::Outside {
                        let quarter = distance / 4.0;
                        cap = Some(cap.map_or(quarter, |c: f64| c.min(quarter)));
                    }
                }
            }
        }
        Ok(cap)
    }

    fn covered_ray(
        &self,
        index: usize,
        ray: &NurbsCurve,
        tolerance: f64,
    ) -> Option<Vec<crate::CurveSurfaceIntersection>> {
        let surface = &self.faces[index].surface;
        let (rays, candidates, covered) = self.spline_ray_reach.get();
        self.spline_ray_reach.set((rays + 1, candidates, covered));
        if surface.analytic().is_some() {
            return None;
        }
        if !span_hulls_meet(ray, surface, tolerance)? {
            return Some(Vec::new());
        }
        let mut covers = self.spline_ray_covers.borrow_mut();
        if covers.is_empty() {
            covers.resize_with(self.faces.len(), Default::default);
        }
        let hits = covers[index]
            .get_or_init(|| PreparedLineSurface::new(surface))
            .as_ref()
            .and_then(|cover| cover.intersections(ray, tolerance));
        self.spline_ray_reach.set((rays + 1, candidates + 1, covered + usize::from(hits.is_some())));
        hits
    }

    /// Whether every trim edge of face `index` is a straight segment in the face's parameters, so
    /// the trim test reads its exact boundary, with no chord of a curved edge in between.
    fn straight_trim(&self, index: usize) -> bool {
        let mut held = self.straight_trims.borrow_mut();
        if held.len() != self.faces.len() {
            held.resize(self.faces.len(), None);
        }
        *held[index].get_or_insert_with(|| {
            self.faces[index].loops.iter().flat_map(|loop_record| &loop_record.coedges).all(|coedge| straight_pcurve(&coedge.pcurve))
        })
    }

    /// `BREP_CLASSIFY_SINGLE_EXACT_RAY=check`: counts one voted point, and reports it when a
    /// single exact ray qualified and read another verdict than the vote's.
    fn note_single_ray(&self, point: Vec3, single: Option<PointClass>, voted: Option<PointClass>, trim_differ: usize, trace: &str) {
        let [points, qualified, differ, trims] = self.single_ray_check.get();
        let differs = single.is_some() && single != voted;
        if differs {
            eprintln!("classify.single_exact_ray DIFFERS verdict point={point:?} single={single:?} vote={voted:?} {trace}");
        }
        self.single_ray_check.set([points + 1, qualified + usize::from(single.is_some()), differ + usize::from(differs), trims + trim_differ]);
    }


    /// [`Self::classify`] at the On band `on_tolerance`, its rays' crossings
    /// read at `tolerance`.
    fn classify_banded(&self, point: Vec3, on_tolerance: f64, tolerance: f64, spline_ray_cover: bool) -> Result<PointClassification, String> {
        let mut candidates = Vec::new();
        self.bvh
            .containing_point(point, on_tolerance, &mut candidates);
        candidates.sort_unstable();
        // All faces the point lies On, split by whether it sits in the trim
        // interior or within the boundary band.  Where the point is on an
        // edge or vertex shared by several faces, the classification normal
        // is the normalized sum of their normals (Golovanov §4.11/§6.3) —
        // a single face's normal is ambiguous there, and falling through to
        // ray casting made the answer direction-dependent.
        let mut interior_normals: Vec<Vec3> = Vec::new();
        let mut boundary_normals: Vec<Vec3> = Vec::new();
        for &index in &candidates {
            let face = self.faces[index];
            let project_started = classify_profile_started();
            let projection = project_point_to_surface(&face.surface, point)?;
            classify_profile(|p| {
                p.band_candidates += 1;
                p.band_project_ms += classify_elapsed_ms(project_started);
            });
            if projection.distance > on_tolerance {
                continue;
            }
            let uv_tolerance = face_uv_tolerance(face, projection.u, projection.v, on_tolerance);
            let trim_started = classify_profile_started();
            let trim = self.trim_test(index,
                face,
                Vec2 {
                    x: projection.u,
                    y: projection.v,
                },
                uv_tolerance,
            )?;
            let trim = on_metric_trim::on_trim(
                face,
                Vec2 { x: projection.u, y: projection.v },
                on_tolerance,
                trim,
                &|uv, band| self.trim_test(index, face, uv, band),
            )?;
            classify_profile(|p| {
                p.band_trim_tests += 1;
                p.band_trim_ms += classify_elapsed_ms(trim_started);
            });
            match trim {
                PolygonClass::Inside => {
                    interior_normals.push(face_normal(face, projection.u, projection.v)?)
                }
                PolygonClass::Boundary => {
                    boundary_normals.push(face_normal(face, projection.u, projection.v)?)
                }
                PolygonClass::Outside => {}
            }
        }
        let pool = if interior_normals.is_empty() {
            &boundary_normals
        } else {
            &interior_normals
        };
        if !pool.is_empty() {
            let mut sum = Vec3::default();
            for normal in pool {
                sum = sum.add(*normal);
            }
            // A near-zero sum means opposed normals (knife edge, coincident
            // back-to-back faces): genuinely ambiguous, let the ray casting
            // below decide.
            if sum.length() > 1e-3 {
                return Ok(PointClassification {
                    class: PointClass::On,
                    on_normal: Some(sum.normalized()?),
                });
            }
        }
        let directions = [
            Vec3::new(0.577215, 0.618034, 0.532088),
            Vec3::new(-0.707107, 0.267949, 0.654321),
            Vec3::new(0.316228, -0.741657, 0.585786),
            Vec3::new(-0.414214, -0.552786, -0.723607),
            Vec3::new(0.9482, 0.11893, -0.29456),
            Vec3::new(-0.13947, 0.90271, -0.40718),
            Vec3::new(0.62361, -0.33912, -0.70414),
            Vec3::new(0.20912, 0.51293, 0.83261),
        ];
        let ray_length = self.bounds.diagonal() * 3.0 + 1.0;
        // RAY-AGREEMENT VOTING: a single ray's parity flips when the root
        // finder loses one of two close crossings through a thin feature
        // (trial 533's 00000231-p4: a ray pierced a curved flange twice ~3 mm
        // apart, intersect_curve_surface returned one root, and a point 2 mm
        // clear of the material classified In). One lost root is a
        // direction-specific accident, so require TWO clean directions to
        // AGREE before trusting the parity; on disagreement keep sampling
        // directions and return the first verdict confirmed twice. Escape
        // hatch: BREP_CLASSIFY_RAY_AGREE=0 restores first-clean-ray. Read
        // through the call site's once-cell (live under
        // BREP_ENV_READ_ONCE=0): a live read here was about 1% of the
        // conformance board's typical case (2026-12-15).
        let require_agreement = env_read!("BREP_CLASSIFY_RAY_AGREE").as_deref() != Some("0");
        let mut verdicts: Vec<PointClass> = Vec::new();
        // BREP_CLASSIFY_SINGLE_EXACT_RAY: `single` while a qualifying ray may still decide alone;
        // in check mode the vote decides and `single_verdict` keeps what the single ray read.
        let single_mode = if require_agreement { single_exact_ray_mode() } else { crate::env_read::Mode::Off };
        let single_check = single_mode == crate::env_read::Mode::Check;
        let mut single = single_mode != crate::env_read::Mode::Off;
        let mut single_verdict: Option<PointClass> = None;
        let mut trim_differ = 0usize;
        let mut single_trace = String::new();
        'directions: for direction in directions {
            classify_profile(|p| p.rays += 1);
            // This ray qualifies so far: exact roots only, every crossing clear of its trim.
            let mut qualifies = single;
            // Distances along the ray of every hit read on a ray that still qualifies.
            let mut hit_distances: Vec<f64> = Vec::new();
            let mut crossing_sides: Vec<(f64, f64)> = Vec::new();
            // Check mode: what the qualifying ray read, for the DIFFERS line.
            let mut hit_trace = String::new();
            let direction = direction.normalized()?;
            let ray_end = point.add(direction.scale(ray_length));
            candidates.clear();
            self.bvh
                .intersecting_segment(point, ray_end, on_tolerance, &mut candidates);
            candidates.sort_unstable();
            let mut crossings = 0;
            for &index in &candidates {
                let face = self.faces[index];
                // Intersect the ray with this face over the SHORT span the
                // ray actually spends near the face's bounding box, not the
                // whole solid-diagonal-scale ray.  The root finder seeds one
                // Newton start per curve sample segment, so a long ray gives
                // a small face a single seed — a ray that crosses a small
                // curved face twice within one sample segment (e.g. a probe
                // from a tangency line through a blend tube) silently loses
                // a crossing and flips the parity.  Clipping the ray to the
                // face box makes the seed density match the face scale.
                let margin = on_tolerance.max(self.face_boxes[index].diagonal() * 1e-3);
                let Some([span_start, span_end]) = clip_segment_to_aabb(
                    point,
                    direction,
                    ray_length,
                    &self.face_boxes[index].expanded(margin),
                ) else {
                    continue;
                };
                let span_start = (span_start - margin).max(0.0);
                let span_end = (span_end + margin).min(ray_length);
                if span_end - span_start <= 1e-12 {
                    continue;
                }
                let sub_ray = make_line(
                    point.add(direction.scale(span_start)),
                    point.add(direction.scale(span_end)),
                )?;
                let csi_started = classify_profile_started();
                let covered = spline_ray_cover.then(|| self.covered_ray(index, &sub_ray, tolerance)).flatten();
                let intersections = match covered {
                    Some(hits) => {
                        qualifies = false;
                        hits
                    }
                    None => {
                        let (hits, exact) = ray_face_hits(&sub_ray, &face.surface, tolerance)?;
                        qualifies &= exact;
                        if qualifies && !hits.is_empty() {
                            qualifies = self.straight_trim(index);
                        }
                        hits
                    }
                };
                classify_profile(|p| {
                    p.ray_faces += 1;
                    p.ray_csi_ms += classify_elapsed_ms(csi_started);
                });
                for intersection in intersections {
                    if intersection.point.sub(point).length() <= on_tolerance {
                        let trim_started = classify_profile_started();
                        let trim = self.trim_test(index,
                            face,
                            Vec2 {
                                x: intersection.u,
                                y: intersection.v,
                            },
                            face_uv_tolerance(face, intersection.u, intersection.v, on_tolerance),
                        )?;
                        let trim = on_metric_trim::on_trim(
                            face,
                            Vec2 { x: intersection.u, y: intersection.v },
                            on_tolerance,
                            trim,
                            &|uv, band| self.trim_test(index, face, uv, band),
                        )?;
                        classify_profile(|p| {
                            p.ray_trim_tests += 1;
                            p.ray_trim_ms += classify_elapsed_ms(trim_started);
                        });
                        if trim != PolygonClass::Outside {
                            if single_check {
                                self.note_single_ray(point, single_verdict, Some(PointClass::On), trim_differ, &single_trace);
                            }
                            return Ok(PointClassification {
                                class: PointClass::On,
                                on_normal: Some(face_normal(face, intersection.u, intersection.v)?),
                            });
                        }
                        continue;
                    }
                    if intersection.tangential {
                        continue 'directions;
                    }
                    if qualifies {
                        hit_distances.push(intersection.point.sub(point).length());
                    }
                    let trim_started = classify_profile_started();
                    // A ray that may still decide alone reads the crossing at the margin band
                    // first: clear of the trim there, that is its side (check mode also reads the
                    // ordinary way and counts a difference); otherwise the ordinary read decides
                    // and the ray no longer qualifies.
                    let margin_class = if qualifies {
                        let band = face_uv_tolerance(face, intersection.u, intersection.v, on_tolerance * SINGLE_RAY_TRIM_MARGIN);
                        Some(self.trim_test(index, face, Vec2 { x: intersection.u, y: intersection.v }, band)?)
                            .filter(|class| *class != PolygonClass::Boundary)
                    } else {
                        None
                    };
                    qualifies &= margin_class.is_some();
                    if single_check {
                        use std::fmt::Write as _;
                        let _ = write!(
                            hit_trace,
                            " [face {} {:?} s={:.9e} uv=({:.9},{:.9}) margin={margin_class:?}]",
                            face.id,
                            face.surface.analytic().map(|a| std::mem::discriminant(a)),
                            intersection.point.sub(point).length(),
                            intersection.u,
                            intersection.v
                        );
                    }
                    let trim_class = match margin_class {
                        Some(class) if !single_check => class,
                        _ => {
                            let ordinary = metric_trim(face, intersection.u, intersection.v, on_tolerance, &|uv, band| self.trim_test(index, face, uv, band))?;
                            if margin_class.is_some_and(|class| class != ordinary) {
                                trim_differ += 1;
                                eprintln!(
                                    "classify.single_exact_ray DIFFERS trim face={} uv=({:.12},{:.12}) margin={margin_class:?} ordinary={ordinary:?}",
                                    face.id, intersection.u, intersection.v
                                );
                            }
                            ordinary
                        }
                    };
                    classify_profile(|p| {
                        p.ray_trim_tests += 1;
                        p.ray_trim_ms += classify_elapsed_ms(trim_started);
                    });
                    if env_read!("BREP_DEBUG_CLASSIFY").is_some() {
                        eprintln!(
                            "classify ray dir=({:.3},{:.3},{:.3}) face={} hit=({:.4},{:.4},{:.4}) t3d={:.4} uv=({:.6},{:.6}) trim={:?}",
                            direction.x, direction.y, direction.z,
                            face.id,
                            intersection.point.x, intersection.point.y, intersection.point.z,
                            intersection.point.sub(point).length(),
                            intersection.u, intersection.v,
                            trim_class
                        );
                    }
                    match trim_class {
                        PolygonClass::Boundary => continue 'directions,
                        PolygonClass::Inside => {
                            crossings += 1;
                            // A qualifying ray keeps the side of each crossing: leaving the solid
                            // (+1, along the outward normal) or entering it (-1).
                            if qualifies {
                                let along = face_normal(face, intersection.u, intersection.v)
                                    .map(|normal| normal.dot(direction))
                                    .unwrap_or(0.0);
                                if along.abs() <= 1e-3 {
                                    qualifies = false;
                                } else {
                                    crossing_sides.push((intersection.point.sub(point).length(), along.signum()));
                                }
                            }
                        }
                        PolygonClass::Outside => {}
                    }
                }
            }
            let verdict = if crossings % 2 == 1 {
                PointClass::In
            } else {
                PointClass::Out
            };
            if env_read!("BREP_DEBUG_CLASSIFY").is_some() {
                eprintln!(
                    "classify verdict dir=({:.3},{:.3},{:.3}) crossings={crossings} -> {verdict:?}",
                    direction.x, direction.y, direction.z
                );
            }
            // Along the ray too: no hit within the margin of the point or of another hit (a thin
            // body, two surfaces a hair apart, is where one ray's parity can slip).
            if qualifies {
                let margin = on_tolerance * SINGLE_RAY_TRIM_MARGIN;
                hit_distances.sort_by(f64::total_cmp);
                let mut previous = 0.0;
                for &distance in &hit_distances {
                    if distance - previous <= margin {
                        qualifies = false;
                        break;
                    }
                    previous = distance;
                }
            }
            // The crossings of a closed boundary alternate, leaving and entering, and the last one
            // leaves (the ray ends outside). A crossing read wrongly (a trim test on a sliver
            // face narrower than the margin counted a hit Inside) breaks that order.
            if qualifies {
                crossing_sides.sort_by(|a, b| a.0.total_cmp(&b.0));
                let alternating = crossing_sides.windows(2).all(|pair| pair[0].1 != pair[1].1);
                let leaves_last = crossing_sides.last().is_none_or(|last| last.1 > 0.0);
                qualifies = alternating && leaves_last;
            }
            if qualifies && single_verdict.is_none() {
                if !single_check {
                    return Ok(PointClassification {
                        class: verdict,
                        on_normal: None,
                    });
                }
                single_verdict = Some(verdict);
            }
            if single_check {
                single_trace.push_str(&format!(
                    " | ray qualifies={qualifies} dir=({:.4},{:.4},{:.4}) crossings={crossings} on_band={on_tolerance:.3e} faces={}{hit_trace}",
                    direction.x, direction.y, direction.z, self.faces.len()
                ));
            }
            // Only the first clean ray may decide alone.
            single = false;
            if !require_agreement || verdicts.contains(&verdict) {
                if single_check {
                    self.note_single_ray(point, single_verdict, Some(verdict), trim_differ, &single_trace);
                }
                return Ok(PointClassification {
                    class: verdict,
                    on_normal: None,
                });
            }
            verdicts.push(verdict);
        }
        if single_check {
            self.note_single_ray(point, single_verdict, verdicts.last().copied(), trim_differ, &single_trace);
        }
        // Every direction bailed (tangential/boundary) or, under agreement
        // voting, the clean directions never confirmed one another. A single
        // unconfirmed verdict is still far better than an error.
        if let Some(&verdict) = verdicts.last() {
            return Ok(PointClassification {
                class: verdict,
                on_normal: None,
            });
        }
        Err("classifyPointVsSolid: no clean ray direction found".into())
    }

    /// Wider-band On probe for near-coincident faces.  A model built from
    /// noisy input carries faces that are geometrically coincident with the
    /// other solid's boundary yet separated by a gap that scales with the
    /// model (a few microns), not with the absolute model tolerance.  Such a
    /// gap slips a face fragment's interior test point past the fixed On band
    /// (`classify`), so it reads as a stray In/Out.  This probe re-checks
    /// whether `point` sits in the trim INTERIOR of a coincident boundary
    /// face within a band derived from the solid's size (Golovanov §4.13
    /// derived tolerances), returning the mean outward normal of the
    /// coincident faces when it does.  It only ever RESCUES an On verdict —
    /// callers keep the tight-band In/Out otherwise — so the general
    /// classification path is unchanged.  Interior-only (boundary hits are
    /// ignored) so it fires only on a genuine surface overlap, never on mere
    /// proximity to an edge.
    /// Caps the coincident-On band within each region (see
    /// `coincident_caps`): a test point a sliver's width from the other
    /// solid's face is a feature, not noise to rescue to On.
    pub fn with_coincident_caps(mut self, caps: Vec<(Aabb, f64)>) -> Self {
        self.coincident_caps = caps;
        self
    }

    /// `band` capped by every `coincident_caps` region within its reach of
    /// `point`, strictly (a point exactly at a cap's distance is a feature).
    fn capped_band(&self, point: Vec3, band: f64) -> f64 {
        self.coincident_caps
            .iter()
            .filter(|(region, _)| region.expanded(band).contains(point))
            .fold(band, |band, &(_, cap)| band.min(cap * (1.0 - 1e-9)))
    }

    pub fn coincident_on_normal(&self, point: Vec3) -> Result<Option<Vec3>, String> {
        let started = classify_profile_started();
        let result = self.coincident_on_normal_inner(point);
        classify_profile(|p| {
            p.coincident_calls += 1;
            p.coincident_ms += classify_elapsed_ms(started);
        });
        result
    }

    fn coincident_on_normal_inner(&self, point: Vec3) -> Result<Option<Vec3>, String> {
        let band = (self.tolerance * 10.0).max(self.bounds.diagonal() * 1e-7);
        // A point at a capped band's edge is a feature, not noise: strictly
        // inside the cap only (`< cap`, as the projection test below reads
        // `> band` as off).
        let band = self.capped_band(point, band);
        if !self.bounds.expanded(band).contains(point) {
            return Ok(None);
        }
        let mut candidates = Vec::new();
        self.bvh.containing_point(point, band, &mut candidates);
        let mut interior_normals: Vec<Vec3> = Vec::new();
        for &index in &candidates {
            let face = self.faces[index];
            let projection = project_point_to_surface(&face.surface, point)?;
            if projection.distance > band {
                continue;
            }
            let uv_tolerance = face_uv_tolerance(face, projection.u, projection.v, band);
            if let PolygonClass::Inside = self.trim_test(index,
                face,
                Vec2 {
                    x: projection.u,
                    y: projection.v,
                },
                uv_tolerance,
            )? {
                interior_normals.push(face_normal(face, projection.u, projection.v)?);
            }
        }
        if interior_normals.is_empty() {
            return Ok(None);
        }
        let mut sum = Vec3::default();
        for normal in &interior_normals {
            sum = sum.add(*normal);
        }
        if sum.length() <= 1e-3 {
            return Ok(None);
        }
        Ok(Some(sum.normalized()?))
    }
}

pub fn classify_point(
    point: Vec3,
    solid: &BrepSolid,
    tolerance: f64,
) -> Result<PointClassification, String> {
    let _wall = crate::wall_profile::Scope::enter(crate::wall_profile::CLASSIFY);
    classify_profile_begin();
    let result = SolidClassifier::new(solid, tolerance)?.classify(point);
    classify_profile_report("classify_point");
    result
}






