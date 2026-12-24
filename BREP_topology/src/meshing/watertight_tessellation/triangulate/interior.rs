use super::*;
use super::earclip::{edge_key, lawson_flips, lawson_flips_guarded_with_memo, FaceMemo};
use std::cell::Cell;

#[derive(Clone, Copy)]
pub(in crate::watertight_tessellation) struct AzimuthCap {
    origin: Vec3,
    x_axis: Vec3,
    y_axis: Vec3,
    cosine: f64,
}

impl AzimuthCap {
    pub(in crate::watertight_tessellation) fn new(frame: &brep_geometry::RevolutionFrame, angle: f64) -> Self {
        Self { origin: frame.origin, x_axis: frame.x_axis, y_axis: frame.y_axis, cosine: (angle + 1e-12).cos() }
    }

    fn exceeds(self, a: Vec3, b: Vec3) -> bool {
        let a = a.sub(self.origin);
        let b = b.sub(self.origin);
        let (ax, ay) = (a.dot(self.x_axis), a.dot(self.y_axis));
        let (bx, by) = (b.dot(self.x_axis), b.dot(self.y_axis));
        ax * bx + ay * by < ax.hypot(ay) * bx.hypot(by) * self.cosine
    }
}

thread_local! {
    static AZIMUTH_CAP: Cell<Option<AzimuthCap>> = const { Cell::new(None) };
}

pub(in crate::watertight_tessellation) struct AzimuthCapScope(Option<AzimuthCap>);

impl AzimuthCapScope {
    pub(in crate::watertight_tessellation) fn set(cap: AzimuthCap) -> Self {
        Self(AZIMUTH_CAP.replace(Some(cap)))
    }
}

impl Drop for AzimuthCapScope {
    fn drop(&mut self) {
        AZIMUTH_CAP.set(self.0);
    }
}

/// `BREP_TESS_RULING_SEED`: the seed's diagonal correction with a relative
/// slack, so a twist at rounding level never opens a station row across a
/// straight ruling.
///
/// On a cylinder wall one direction is a straight ruling: its second
/// derivative is exactly zero, its step is infinite and its cell is the whole
/// extent, while the curved direction's step solves `Suu·du² = 8·tol` — so the
/// cell diagonal's quadratic form equals the target by construction, plus a
/// twist term that is exactly zero on paper and 7e-15 on the rational
/// cylinder's evaluated derivatives. `diagonal > 8·tol` then reads true by
/// rounding, both steps shrink by a factor that is 1 to fourteen digits, the
/// infinite step becomes the finite extent, and the grid gains a second row:
/// 13 stations across the wall's mid-height, whose long diagonals to the rim
/// stations start a twelve-pass bisection cascade (189 splits, 466 triangles
/// from a 66-vertex rim pair; the rims alone already carry the curvature, and
/// their 64-triangle zigzag meets the chord and angular bars as it stands).
/// With the rule on, the correction fires only when the diagonal exceeds the
/// target by more than [`RULING_SEED_SLACK`] of it; a genuinely twisted ruled
/// strip or cone exceeds it by a comparable fraction, a doubly curved face by
/// at least twice, so both keep their stations. On by default since the
/// census in the tessellator-cost record (2026-10-11): `BREP_TESS_RULING_SEED=0`
/// is the off lever, unset or anything else on.
const RULING_SEED_DEFAULT: bool = true;
/// The most triangles one face's refinement may reach. Each pass can split every interior edge, so
/// the passes could multiply a face's triangles by millions; a face that needs more than this at the
/// asked chord is refused with a named error, where it would otherwise exhaust memory. The largest
/// whole solid the conformance suite's scaled cases mesh within the chord takes about 2.0 million.
pub(in crate::watertight_tessellation) const MAX_FACE_TRIANGLES: usize = 4_000_000;

/// The relative margin the diagonal must exceed its target by before the
/// correction fires under the ruling-seed rule.
pub(in crate::watertight_tessellation) const RULING_SEED_SLACK: f64 = 1e-9;

#[cfg(not(target_arch = "wasm32"))]
fn ruling_seed_from_env() -> bool {
    match brep_geometry::env_read::var("BREP_TESS_RULING_SEED") {
        Err(_) => RULING_SEED_DEFAULT,
        Ok(value) => !(value.is_empty() || value == "0"),
    }
}

/// No env vars in the browser: the shipped wasm path reads the default.
#[cfg(target_arch = "wasm32")]
fn ruling_seed_from_env() -> bool {
    RULING_SEED_DEFAULT
}

thread_local! {
    /// A test's override of the rule on its own thread (the environment is
    /// process-wide).
    static RULING_SEED_OVERRIDE: Cell<Option<bool>> = const { Cell::new(None) };
}

pub fn ruling_seed_enabled() -> bool {
    RULING_SEED_OVERRIDE.with(|cell| cell.get()).unwrap_or_else(ruling_seed_from_env)
}




/// How the boundary triangulation `seed_interior_grid` densifies was built —
/// it decides how a grid station's containment is tested. See the parameter
/// docs on [`seed_interior_grid`].
#[derive(Clone, Copy, PartialEq, Eq)]
pub(in crate::watertight_tessellation) enum BoundaryForm {
    /// One closed ring occupying vertices `0..boundary_count` (bridged ear-clip).
    SingleRing,
    /// Several authored loops held as CDT constraints.
    Constrained,
}

/// Seed the face interior with a uv grid whose spacing follows directional
/// curvature (chord sag) and the boundary sampling density, clipped to the
/// trimmed polygon with a safety margin. Grid points are inserted by
/// splitting their containing triangle, so the boundary triangulation and
/// its index pairs stay untouched; Lawson flips afterwards turn the result
/// into a near-Delaunay structured mesh instead of boundary fans.
///
/// `domains` is the parameter box the grid spans — normally the surface domain,
/// but a PERIODIC region lifted past the domain end (a cross-seam torus band)
/// passes its OWN uv box; `periodic` then selects the domain-wrapping evaluator
/// (Golovanov §3.15) so stations outside `[u0,u1]×[v0,v1]` still land on the
/// real surface. Every in-domain caller passes `false` and keeps the plain
/// evaluator (bit-identical path).
pub(in crate::watertight_tessellation) fn seed_interior_grid(
    face: &FaceRecord,
    vertices: &mut Vec<FaceVertex>,
    triangles: &mut Vec<[usize; 3]>,
    boundary_pairs: &rustc_hash::FxHashSet<(usize, usize)>,
    chord_tolerance: f64,
    domains: [f64; 4],
    scale: [f64; 2],
    periodic: bool,
    // The boundary triangulation this grid is dropped into. `SingleRing` is the
    // bridged ear-clip polygon, whose vertices 0..n are one closed ring, so a
    // crossing-parity test decides containment. `Constrained` is a CDT of the
    // authored outer + hole loops: those vertices form SEVERAL rings, parity
    // over their concatenation is meaningless, and containment instead comes
    // from the host-triangle search below (the CDT covers exactly the trimmed
    // region, so "lands in a triangle" IS "inside the trim").
    boundary: BoundaryForm,
    triangle_limit: usize,
) -> Result<bool, String> {
    let _timer = stage_timer(Stage::Seed);
    let [u0, u1, v0, v1] = domains;
    let [su, sv] = scale;
    let boundary_count = vertices.len();
    // Directional curvature magnitudes over a coarse uv sweep. `suv` (the twist)
    // joins them because the chords this grid actually produces are the CELL
    // DIAGONALS, not the axis steps — see the diagonal correction below.
    let mut suu: f64 = 0.0;
    let mut svv: f64 = 0.0;
    let mut suv: f64 = 0.0;
    for i in 0..=4 {
        for j in 0..=4 {
            let u = u0 + (u1 - u0) * i as f64 / 4.0;
            let v = v0 + (v1 - v0) * j as f64 / 4.0;
            let derivatives = if periodic {
                face.surface.derivatives_extended_small(u, v, 2)?
            } else {
                face.surface.derivatives_small(u, v, 2)?
            };
            suu = suu.max(derivatives[2][0].length());
            svv = svv.max(derivatives[0][2].length());
            suv = suv.max(derivatives[1][1].length());
        }
    }
    // Curvature-driven density: interior stations exist only where the
    // surface actually curves (chord sag per direction); flat directions
    // keep tall anisotropic strips and planar faces get no interior points
    // at all. The boundary sampling already carries the stations along a
    // singly-curved face's curved edges, so seeding is needed only when
    // BOTH directions curve.
    let step = |second_derivative: f64| -> f64 {
        if second_derivative > 1e-12 {
            (8.0 * chord_tolerance / second_derivative).sqrt()
        } else {
            f64::INFINITY
        }
    };
    let mut du = step(suu);
    let mut dv = step(svv);
    // DIAGONAL correction. `step` solves `S·d²/8 = tol` per AXIS, but the grid
    // is triangulated: the chord that actually spans a cell is its DIAGONAL,
    // whose second directional derivative is the full quadratic form
    // `Suu·du² + 2·Suv·du·dv + Svv·dv²`. With both directions curving that is
    // ≥ 2× the axis target even at zero twist, so EVERY diagonal starts one
    // split over tolerance and `refine_interior` — which can only halve, i.e.
    // quarter the sag — quadruples the whole interior to fix a 2× miss. Scaling
    // both steps by the single factor that makes the diagonal meet tolerance
    // costs ~2x stations but removes that cascade, so the converged mesh is both
    // coarser and (because the seed is a structured grid rather than a bisected
    // fan) better shaped. Scaling BOTH steps by one factor is the optimum, not a
    // convenience: maximising `du·dv` (i.e. minimising stations) under the
    // quadratic constraint puts `dv/du` at `sqrt(Suu/Svv)`, which is exactly the
    // ratio the per-axis steps already have.
    {
        // A step wider than the region cannot be taken, so measure the diagonal
        // of the widest cell that can actually occur — for a FLAT direction that
        // is the whole extent. A flat direction is NOT excused from this test:
        // zero second derivative along an axis says the axis is a straight
        // ruling, not that the cell diagonal is straight. On a TWISTED ruled
        // strip (`Suv != 0`, `Svv == 0`) the diagonal curves even though both the
        // rulings and one boundary are straight, and bailing out there left the
        // whole interior to bisection. A genuine extrusion keeps `Suv == 0`, so
        // its diagonal already meets tolerance, nothing shrinks, and it still
        // seeds nothing — unchanged.
        let cell_u = du.min(u1 - u0);
        let cell_v = dv.min(v1 - v0);
        let diagonal =
            suu * cell_u * cell_u + 2.0 * suv * cell_u * cell_v + svv * cell_v * cell_v;
        // The ruling-seed rule (`BREP_TESS_RULING_SEED`, see the switch above):
        // a diagonal that exceeds its target by rounding alone is at it.
        let target = 8.0 * chord_tolerance;
        let exceeds = if ruling_seed_enabled() {
            diagonal > target * (1.0 + RULING_SEED_SLACK)
        } else {
            diagonal > target
        };
        if exceeds {
            let shrink = (8.0 * chord_tolerance / diagonal).sqrt();
            du = cell_u * shrink;
            dv = cell_v * shrink;
            tess_profile(|p| p.seed_diagonal_shrunk += 1);
        }
    }
    tess_profile(|p| {
        p.seed_suu += suu;
        p.seed_svv += svv;
        p.seed_suv += suv;
    });
    let clamp = |d: f64, extent: f64| -> f64 {
        if d.is_finite() {
            d.min(extent).max(extent / 256.0)
        } else {
            f64::INFINITY
        }
    };
    let du = clamp(du, u1 - u0);
    let dv = clamp(dv, v1 - v0);
    let nu = if du.is_finite() {
        ((u1 - u0) / du).ceil() as usize
    } else {
        1
    };
    let nv = if dv.is_finite() {
        ((v1 - v0) / dv).ceil() as usize
    } else {
        1
    };
    tess_profile(|p| {
        p.seed_grid_u += nu as u64;
        p.seed_grid_v += nv as u64;
    });
    if nu <= 1 || nv <= 1 {
        return Ok(false);
    }
    // Station budget. Skipping the seed entirely when the chord-driven grid
    // exceeded it (the old behavior) was catastrophic at fine tolerances: the
    // refinement cascade then converges the coarse boundary fan at 3×
    // triangles per full pass, overshooting the target density ~10× and
    // spending minutes (a unit sphere at chord 3e-4 produced 513k triangles
    // over 12 passes — the "Ultra render detail hangs" report; at
    // 5e-4, just under the cap, the same sphere was 31k triangles in 3 s).
    // CLAMP the grid to the budget instead: seed at the densest allowed
    // spacing and let refinement close the (now small) remaining gap.
    const STATION_BUDGET: usize = 8_192;
    // The budget caps the STATIONS this face receives, but the grid is laid over
    // the whole `domains` box while only the TRIMMED part of it can host one. On
    // a small trim of a large surface (a window in a full torus / cylinder
    // domain) most grid points are discarded, so budgeting the raw nu×nv spent
    // the allowance on empty parameter space and throttled the real density
    // several-fold — the seed then missed the tolerance by that factor and
    // `refine_interior` made it up by bisection, at 4x the stations per level.
    // Scale the allowance by the share of the box the region actually covers,
    // measured exactly as the uv area of the boundary triangulation (which
    // covers the trim, ear-clip and CDT alike). A region filling its box is
    // unchanged.
    let box_area = ((u1 - u0) * (v1 - v0)).abs();
    let region_area: f64 = triangles
        .iter()
        .map(|&[a, b, c]| triangle_area(vertices[a].uv, vertices[b].uv, vertices[c].uv).abs())
        .sum();
    let share = if box_area > 0.0 {
        (region_area / box_area).clamp(1.0 / 256.0, 1.0)
    } else {
        1.0
    };
    let budget = (STATION_BUDGET as f64 / share) as usize;
    let stations = nu.saturating_mul(nv);
    let (nu, nv) = if stations > budget {
        let shrink = (stations as f64 / budget as f64).sqrt();
        (
            ((nu as f64 / shrink).floor() as usize).max(2),
            ((nv as f64 / shrink).floor() as usize).max(2),
        )
    } else {
        (nu, nv)
    };
    // Effective spacing after the clamp (feeds the boundary-crowding margin).
    let du = du.max((u1 - u0) / nu as f64);
    let dv = dv.max((v1 - v0) / nv as f64);
    // Protected segments to keep clear of. For the bridged ear-clip polygon
    // these are exactly its consecutive ring pairs, so the distance test is the
    // same one the ring form always ran; for a CDT they are the authored loop
    // edges. Sorted so the scan order is deterministic.
    let single_ring = matches!(boundary, BoundaryForm::SingleRing);
    let segments: Vec<([f64; 2], [f64; 2])> = if single_ring {
        (0..boundary_count)
            .map(|index| {
                (
                    vertices[index].uv,
                    vertices[(index + 1) % boundary_count].uv,
                )
            })
            .collect()
    } else {
        let mut keys: Vec<(usize, usize)> = boundary_pairs.iter().copied().collect();
        keys.sort_unstable();
        keys.into_iter()
            .map(|(first, second)| (vertices[first].uv, vertices[second].uv))
            .collect()
    };
    let polygon: Vec<[f64; 2]> = (0..boundary_count)
        .map(|index| vertices[index].uv)
        .collect();
    let margin = 0.35 * (du * su).min(dv * sv).max(1e-12);
    // Both rejection tests below are decided by geometry local to the station,
    // so they are bucket lookups rather than scans of the whole boundary — the
    // candidates each station receives are a conservative superset of the ones
    // a scan would have tested, and each receives the identical test, so the
    // answer is the same boolean. See `station_index.rs`.
    let index = BoundaryIndex::new(
        &segments,
        if single_ring { &polygon } else { &[] },
        scale,
        margin,
    );
    let inside_with_margin = |uv: [f64; 2]| -> bool {
        if index.near_segment(uv) {
            return false;
        }
        if !single_ring {
            // Containment is decided by the host-triangle search.
            return true;
        }
        index.ring_encloses(uv)
    };
    tess_profile(|p| p.stations += (nu.saturating_sub(1) * nv.saturating_sub(1)) as u64);
    let station_count = nu.saturating_sub(1).saturating_mul(nv.saturating_sub(1));
    if triangle_limit < MAX_FACE_TRIANGLES && triangles.len() + 2 * station_count > triangle_limit {
        return Err("tessellation budget: interior seed would exceed the candidate limit".into());
    }
    let mut hosts = super::host_index::HostIndex::new(vertices, triangles, [u0, u1, v0, v1], station_count);
    for iu in 1..nu {
        for iv in 1..nv {
            let uv = [
                u0 + (u1 - u0) * iu as f64 / nu as f64,
                v0 + (v1 - v0) * iv as f64 / nv as f64,
            ];
            if !inside_with_margin(uv) {
                continue;
            }
            // Containing triangle by strict barycentric sign test. Reverse
            // order: row-major grid points land in freshly split triangles,
            // so the newest entries are the likeliest hosts.
            tess_profile(|p| p.stations_placed += 1);
            let host_timer = stage_timer(Stage::Host);
            let mut visits = 0u64;
            let mut contains = |triangle_index: usize| {
                let triangle = &triangles[triangle_index];
                visits += 1;
                let a = vertices[triangle[0]].uv;
                let b = vertices[triangle[1]].uv;
                let c = vertices[triangle[2]].uv;
                let total = triangle_area(a, b, c);
                if total <= 1e-30 {
                    return false;
                }
                // The three weights, each read only while the ones before it
                // pass (the same three comparisons, in the same order).
                triangle_area(uv, b, c) / total > 1e-6
                    && triangle_area(uv, c, a) / total > 1e-6
                    && triangle_area(uv, a, b) / total > 1e-6
            };
            let host = match hosts.host(uv, &mut contains) {
                Some(host) => host,
                None => (0..triangles.len()).rev().find(|&id| contains(id)),
            };
            tess_profile(|p| p.host_visits += visits);
            drop(host_timer);
            let Some(host) = host else {
                continue;
            };
            let position = if periodic {
                face.surface.evaluate_extended(uv[0], uv[1])?
            } else {
                face.surface.evaluate(uv[0], uv[1])?
            };
            let index = vertices.len();
            vertices.push(FaceVertex { uv, position });
            let [a, b, c] = triangles[host];
            triangles[host] = [a, b, index];
            triangles.push([b, c, index]);
            triangles.push([c, a, index]);
            for id in [host, triangles.len() - 2, triangles.len() - 1] {
                hosts.update(id, triangles[id], vertices);
            }
        }
    }
    Ok(lawson_flips(vertices, triangles, boundary_pairs, scale))
}

// The caller passes the seed's convergence only while its vertices, triangles,
// boundary pairs and metric are unchanged. A round-budget exit is false and
// must retry. Bounded refinement restores exactly this seed before fallback,
// so the same certificate applies there; no modified mesh inherits it.
fn report_seed_reuse(triangles: usize) {
    if crate::profile::profile_enabled() {
        crate::profile::profile_emit(format_args!("tess.seed_fixed_point triangles={triangles}"));
    }
}

/// Maximum first-derivative magnitude per UV axis, used to judge CDT and
/// Lawson flip quality in approximately unrolled world-space proportions.
pub(in crate::watertight_tessellation) fn face_metric_scale(
    face: &FaceRecord,
    [u0, u1, v0, v1]: [f64; 4],
) -> Result<[f64; 2], String> {
    let mut scale = [1e-12f64, 1e-12f64];
    for i in 0..=3 {
        for j in 0..=3 {
            let derivatives = face.surface.derivatives_small(
                u0 + (u1 - u0) * i as f64 / 3.0,
                v0 + (v1 - v0) * j as f64 / 3.0,
                1,
            )?;
            scale[0] = scale[0].max(derivatives[1][0].length());
            scale[1] = scale[1].max(derivatives[0][1].length());
        }
    }
    Ok(scale)
}

pub(in crate::watertight_tessellation) fn refine_interior(
    face: &FaceRecord,
    vertices: &mut Vec<FaceVertex>,
    triangles: &mut Vec<[usize; 3]>,
    boundary_pairs: &rustc_hash::FxHashSet<(usize, usize)>,
    chord_tolerance: f64,
    scale: [f64; 2],
    // An UNWRAPPED periodic ribbon (helical thread) carries interior vertices
    // whose periodic parameter runs many periods outside [u0,u1]; evaluate the
    // midpoints with the domain-wrapping extended evaluator (Golovanov §3.15
    // cyclic wrap of the closed direction) so positions land on the real
    // surface. Every non-periodic face passes `false` (bit-identical path).
    periodic: bool,
    seed_fixed_point: bool,
    skew_cone: Option<&crate::watertight_tessellation::skew_cone_trim::TrimDomain>,
    triangle_limit: usize,
) -> Result<(), String> {
    let azimuth = AZIMUTH_CAP.get();
    let _timer = stage_timer(Stage::Refine);
    // The soundness scan's bounded mesh (`scan_mesh.rs`, default on): an
    // analytic face refines until every triangle's closed-form deviation bound
    // meets the chord. A face that does not meet it within the pass budget
    // meshes from its seed with the display refinement below.
    if let Some(bound) = crate::watertight_tessellation::scan_mesh::face_bound(face) {
        let (seed_vertices, seed_triangles) = (vertices.clone(), triangles.clone());
        if refine_interior_bounded(BoundedCarrier::Scan(&bound), face, vertices, triangles, boundary_pairs, chord_tolerance, scale, periodic, seed_fixed_point)? {
            crate::watertight_tessellation::scan_mesh::count(true);
            return Ok(());
        }
        crate::watertight_tessellation::scan_mesh::count(false);
        *vertices = seed_vertices;
        *triangles = seed_triangles;
    }
    // The raw ear-clip output is a boundary fan; flips must reshape it
    // BEFORE the chord criterion runs, or fan diagonals trigger an
    // avalanche of unnecessary splits. UNGUARDED: nothing in an ear-clip fan is
    // within the chord tolerance yet, so the accuracy guard has nothing to
    // protect here — and this is the largest candidate set the flipper ever
    // sees, so paying two surface evaluations per candidate is pure cost.
    let mut converged = seed_fixed_point || lawson_flips(vertices, triangles, boundary_pairs, scale);
    if seed_fixed_point { report_seed_reuse(triangles.len()); }
    // Midpoint and normal readings shared across the passes and with the
    // guarded flipper; vertices never move once placed.
    let mut memo = FaceMemo::default();
    let mut corners: Vec<u64> = Vec::new();
    for _ in 0..MAX_REFINE_PASSES {
        tess_profile(|p| p.refine_passes += 1);
        // Corner list sorted into edge groups rather than a map of `Vec`s: the
        // groups come out in ascending edge order, which is what the explicit
        // `candidates.sort_unstable()` below produced, so the midpoint indices
        // — and therefore `lawson_flips`' cocircular tie-break — are unchanged.
        //
        // Each corner is its edge packed in one word (`edge_key`: the same
        // order as the `(min, max)` pairs); the triangle index the triples
        // carried was only ever counted, so the groups and their sizes are
        // the same ones.
        assert!(vertices.len() <= u32::MAX as usize);
        corners.clear();
        corners.reserve(triangles.len() * 3);
        for triangle in triangles.iter() {
            for corner in 0..3 {
                corners.push(edge_key(triangle[corner], triangle[(corner + 1) % 3]));
            }
        }
        corners.sort_unstable();
        let mut splits: rustc_hash::FxHashMap<(usize, usize), usize> = rustc_hash::FxHashMap::default();
        // Iterate the candidate edges in SORTED order, not `HashMap` order. The
        // midpoint vertices are pushed as they are accepted, so the iteration
        // order decides their INDICES — and `lawson_flips` breaks cocircular
        // ties by sorted index, so a shuffled numbering yields a different (also
        // Delaunay) triangulation. `RandomState` reseeds every map it builds, so
        // two runs over the same face would otherwise number the midpoints
        // differently and mesh a dense, highly cocircular grid (a torus) two
        // different ways — the snapshot round-trip fixtures caught exactly that.
        let mut group = 0usize;
        while group < corners.len() {
            let edge = corners[group];
            let (a, b) = ((edge >> 32) as usize, (edge & u32::MAX as u64) as usize);
            let mut end = group + 1;
            while end < corners.len() && corners[end] == edge {
                end += 1;
            }
            let users = end - group;
            group = end;
            if boundary_pairs.contains(&(a, b)) {
                continue;
            }
            if users != 2 {
                continue;
            }
            let uv_mid = [
                (vertices[a].uv[0] + vertices[b].uv[0]) * 0.5,
                (vertices[a].uv[1] + vertices[b].uv[1]) * 0.5,
            ];
            let surface_mid = memo.midpoint(face, vertices, a, b, periodic)?;
            let chord_sag =
                deflection_to_chord(surface_mid, vertices[a].position, vertices[b].position);
            if chord_sag <= chord_tolerance
                && !azimuth.is_some_and(|cap| cap.exceeds(vertices[a].position, vertices[b].position))
            {
                // Chord sag is within tolerance; the curvature-adaptive
                // criterion can still force a split where the surface normal
                // swings too far across this interior edge (angular
                // deflection). Interior edges only — the boundary guard above
                // means shared/seam edges are never touched, so watertightness
                // is preserved. The sag floor bounds how far below the chord
                // target angular refinement may cascade.
                let angular_gated = chord_sag < angular_sag_floor() * chord_tolerance || {
                    let _timer = stage_timer(Stage::AngleGate);
                    tess_profile(|p| p.angle_gate_tests += 1);
                    interior_edge_within_angle_memo(face, vertices, a, b, periodic, &mut memo)
                };
                if angular_gated {
                    continue;
                }
            }
            // The midpoint of an interior diagonal in the sampled UV
            // polygon can sit past the exact skew trim. That evaluated point
            // would add an exterior station. Ambiguous UVs use the old split.
            if skew_cone.is_some_and(|trim| trim.excludes(uv_mid)) {
                continue;
            }
            let index = vertices.len();
            vertices.push(FaceVertex {
                uv: uv_mid,
                position: surface_mid,
            });
            splits.insert((a, b), index);
            tess_profile(|p| p.splits += 1);
        }
        if brep_geometry::env_read::var("BREP_DEBUG_TESS").is_ok() {
            // Histogram the split midpoints by v-band + the worst sag, so a
            // runaway concentrated at the poles (or anywhere) is visible
            // without printing per-split lines.
            let mut bands = [0usize; 5];
            let mut worst_sag = 0.0f64;
            for (&(a, b), &mid) in &splits {
                let v = vertices[mid].uv[1];
                let band = ((v * 5.0) as usize).min(4);
                bands[band] += 1;
                let surface_mid = vertices[mid].position;
                let sag = deflection_to_chord(
                    surface_mid,
                    vertices[a].position,
                    vertices[b].position,
                );
                worst_sag = worst_sag.max(sag);
            }
            eprintln!(
                "  refine pass: {} triangles, {} splits v-bands={:?} worst_sag={:.3e}",
                triangles.len(),
                splits.len(),
                bands,
                worst_sag
            );
        }
        if splits.is_empty() {
            // An unchanged mesh at an unguarded (or identical guarded) fixed
            // point cannot gain an allowed flip from a stricter chord guard.
            // A round-budget exit carries no certificate and still retries.
            if !converged {
                lawson_flips_guarded_with_memo(
                    vertices,
                    triangles,
                    boundary_pairs,
                    scale,
                    Some((face, chord_tolerance, periodic)),
                    &mut memo,
                );
            }
            return Ok(());
        }
        // Each split adds about two triangles (one in each triangle sharing the edge). A face that
        // would pass the budget is refused by name rather than refined until memory runs out.
        let projected = triangles.len() + 2 * splits.len();
        if projected > triangle_limit {
            return Err(format!(
                "tessellation budget: refining this face would take more than {triangle_limit} triangles ({projected} after this pass)"
            ));
        }
        let mut next_triangles = Vec::with_capacity(triangles.len() + splits.len() * 2);
        for triangle in triangles.iter() {
            // Split each triangle at every split midpoint on its edges
            // (1–3 splits per triangle), keeping the mesh conforming.  The
            // fan MUST start at a midpoint: fanning from an original corner
            // adjacent to a split edge emits a zero-UV-area sliver whose
            // off-chord 3D midpoint folds the mesh.
            let mut polygon: Vec<usize> = Vec::with_capacity(6);
            let mut first_midpoint: Option<usize> = None;
            for corner in 0..3 {
                let a = triangle[corner];
                let b = triangle[(corner + 1) % 3];
                polygon.push(a);
                if let Some(&middle) = splits.get(&(a.min(b), a.max(b))) {
                    if first_midpoint.is_none() {
                        first_midpoint = Some(polygon.len());
                    }
                    polygon.push(middle);
                }
            }
            let start = first_midpoint.unwrap_or(0);
            for offset in 1..polygon.len() - 1 {
                next_triangles.push([
                    polygon[start],
                    polygon[(start + offset) % polygon.len()],
                    polygon[(start + offset + 1) % polygon.len()],
                ]);
            }
        }
        *triangles = next_triangles;
        // Accuracy-guarded quality pass: reshaping must not hand back a
        // diagonal that sags past the chord tolerance (see
        // `lawson_flips_guarded`), or this loop spends its passes re-splitting
        // what the previous round's flips lengthened.
        converged = lawson_flips_guarded_with_memo(
            vertices,
            triangles,
            boundary_pairs,
            scale,
            Some((face, chord_tolerance, periodic)),
            &mut memo,
        );
    }
    // Every pass found edges to split. This exit keeps the display budget
    // and leaves the resulting mesh without another sampled chord check.
    tess_profile(|p| p.refine_pass_limit_hits += 1);
    if !converged {
        lawson_flips_guarded_with_memo(
            vertices,
            triangles,
            boundary_pairs,
            scale,
            Some((face, chord_tolerance, periodic)),
            &mut memo,
        );
    }
    Ok(())
}

/// Pass budget of the bounded scan refinement (twice the display's).
const SCAN_REFINE_PASSES: usize = 2 * MAX_REFINE_PASSES;

#[derive(Clone, Copy)]
pub(in crate::watertight_tessellation) enum BoundedCarrier<'a> {
    Scan(&'a scan_mesh::FaceBound),
    Torus(&'a torus_band::Band),
    Spline(&'a scan_mesh::SplineBound),
}

#[allow(clippy::too_many_arguments)]
pub(in crate::watertight_tessellation) fn refine_certified_interior(
    bound: BoundedCarrier<'_>,
    face: &FaceRecord,
    vertices: &mut Vec<FaceVertex>,
    triangles: &mut Vec<[usize; 3]>,
    boundary_pairs: &rustc_hash::FxHashSet<(usize, usize)>,
    chord: f64,
    scale: [f64; 2],
    periodic: bool,
) -> Result<bool, String> {
    // The display path has already triangulated, seeded and refined this
    // polygon. Keep its diagonals until a certified pass needs a split.
    refine_interior_bounded(
        bound, face, vertices, triangles, boundary_pairs, chord, scale, periodic, true,
    )
}

/// Bisect the splittable edge with the greatest sag of each over-chord
/// triangle. The scan can allow for the deviation of a protected segment.
/// The display certificate requires every protected segment and triangle
/// to meet the requested chord.
#[allow(clippy::too_many_arguments)]
fn refine_interior_bounded(
    carrier: BoundedCarrier<'_>,
    face: &FaceRecord,
    vertices: &mut Vec<FaceVertex>,
    triangles: &mut Vec<[usize; 3]>,
    boundary_pairs: &rustc_hash::FxHashSet<(usize, usize)>,
    chord_tolerance: f64,
    scale: [f64; 2],
    periodic: bool,
    seed_fixed_point: bool,
) -> Result<bool, String> {
    use crate::watertight_tessellation::scan_mesh::{apex_census, apex_exempt_applies, reaches_apex, triangle_bound, triangle_bound_apex};
    // `BREP_SCAN_MESH_APEX_EXEMPT` (`scan_mesh::apex_exempt_mode`): a face
    // whose carrier cannot fold keeps the bounded refinement, read by the
    // apex bound (`triangle_bound_apex`), and a triangle over its bound with
    // no splittable edge sends the face back rather than standing.
    let mut apex_exempt = false;
    if let BoundedCarrier::Scan(bound) = carrier {
        if reaches_apex(bound, vertices.iter().map(|vertex| vertex.position), 4.0 * chord_tolerance) {
            let exempt = apex_exempt_applies(face);
            apex_census(face, bound, exempt);
            if !exempt {
                return Ok(false);
            }
            apex_exempt = true;
        }
    }
    let strict = !matches!(carrier, BoundedCarrier::Scan(_));
    if seed_fixed_point {
        report_seed_reuse(triangles.len());
    } else {
        lawson_flips(vertices, triangles, boundary_pairs, scale);
    }
    let mut memo = FaceMemo::default();
    // A spline carrier's bound reads the corners' uv (`SplineBound`), plus
    // each corner's residual `|position − S(uv)|` (a shared edge sample is
    // not an evaluation at its uv), read once per vertex.
    let mut residuals = Vec::new();
    let spline = match carrier {
        BoundedCarrier::Scan(scan_mesh::FaceBound::Spline(spline)) => Some(spline.as_ref()),
        BoundedCarrier::Spline(spline) => Some(spline),
        _ => None,
    };
    let mut bound_of = |vertices: &[FaceVertex], corners: [usize; 3]| {
        if let Some(spline) = spline {
            return scan_mesh::spline_triangle_bound(
                spline, face, vertices, corners, &mut residuals, strict.then_some(chord_tolerance),
            );
        }
        let t = corners.map(|index| vertices[index].position);
        match carrier {
            BoundedCarrier::Torus(band) => {
                let value = band.chord_bound(t, chord_tolerance);
                value.is_finite().then_some(value)
            }
            BoundedCarrier::Scan(bound) if apex_exempt => triangle_bound_apex(bound, t),
            BoundedCarrier::Scan(bound) => triangle_bound(bound, t),
            BoundedCarrier::Spline(_) => unreachable!("spline handled above"),
        }
    };
    // A spline face reads its splits by the bound's metric and stops when
    // a pass makes no headway.
    // A boundary edge is shared with the neighbouring face and is never
    // split, so its own sag stays. A triangle that only touches its end
    // gets none of it as allowance, and refining toward the edge chases that
    // sag without end: the teapot body's seam edge (0.25 of v, bound
    // 2.9e-2 against a 4.95e-3 chord) held its corner fans at 1.29e-2 for
    // every pass. Such a face keeps the display refinement from the start.
    if spline.is_some() || strict {
        let mut pairs: Vec<(usize, usize)> = boundary_pairs.iter().copied().collect();
        pairs.sort_unstable();
        for (a, b) in pairs {
            match bound_of(vertices, [a, b, b]) {
                Some(own) if own <= chord_tolerance => {}
                _ => return Ok(false),
            }
        }
    }
    let mut previous_count: Option<usize> = None;
    let mut idle_passes = 0usize;
    let mut stall_from = f64::INFINITY;
    for _ in 0..SCAN_REFINE_PASSES {
        tess_profile(|p| p.refine_passes += 1);
        let mut users: rustc_hash::FxHashMap<(usize, usize), u32> = rustc_hash::FxHashMap::with_capacity_and_hasher(triangles.len() * 2, Default::default());
        for triangle in triangles.iter() {
            for corner in 0..3 {
                let (a, b) = (triangle[corner], triangle[(corner + 1) % 3]);
                *users.entry((a.min(b), a.max(b))).or_insert(0) += 1;
            }
        }
        let splittable = |edge: &(usize, usize)| !boundary_pairs.contains(edge) && users.get(edge) == Some(&2);
        let mut chosen: Vec<(usize, usize)> = Vec::new();
        let mut worst_over = 0.0f64;
        for triangle in triangles.iter() {
            let Some(deviation) = bound_of(vertices, *triangle) else {
                return Ok(false);
            };
            if deviation <= chord_tolerance {
                continue;
            }
            // Split the splittable edge with the largest own bound (its sag:
            // a cylinder's ruling reads zero), the longer on a tie, then the
            // smaller key.
            let mut allowance = 0.0f64;
            let mut longest: Option<((f64, f64), (usize, usize))> = None;
            for corner in 0..3 {
                let (a, b) = (triangle[corner], triangle[(corner + 1) % 3]);
                let edge = (a.min(b), a.max(b));
                let (pa, pb) = (vertices[a].position, vertices[b].position);
                let Some(edge_bound) = bound_of(vertices, [a, b, b]) else {
                    return Ok(false);
                };
                if splittable(&edge) {
                    let own = match &spline {
                        Some(spline) => match spline.edge_metric(vertices[a].uv, vertices[b].uv) {
                            Some(metric) => metric,
                            None => return Ok(false),
                        },
                        None => edge_bound,
                    };
                    let rank = (own, pb.sub(pa).dot(pb.sub(pa)));
                    if longest.map_or(true, |(best, best_edge)| rank > best || (rank == best && edge < best_edge)) {
                        longest = Some((rank, edge));
                    }
                } else {
                    allowance = allowance.max(edge_bound);
                }
            }
            if !strict && deviation <= chord_tolerance + allowance {
                continue;
            }
            if let Some((_, edge)) = longest {
                worst_over = worst_over.max(deviation);
                chosen.push(edge);
            } else if apex_exempt || strict {
                return Ok(false);
            }
        }
        if chosen.is_empty() {
            return Ok(true);
        }
        if spline.is_some() {
            // No headway: three passes in a row each split no fewer edges
            // than the one before while the worst triangle over the chord
            // fell by under 5% across them (the teapot's seam slivers creep
            // down 1-3% a pass toward a floor above the chord). The face
            // goes back to the display refinement then, not after the whole
            // pass budget.
            let no_fewer = previous_count.is_some_and(|count| chosen.len() >= count);
            idle_passes = if no_fewer { idle_passes + 1 } else { 0 };
            if idle_passes == 1 {
                stall_from = worst_over;
            }
            if idle_passes >= 3 && worst_over >= 0.95 * stall_from {
                return Ok(false);
            }
            previous_count = Some(chosen.len());
        }
        // Sorted, so the midpoint indices (and the flips' cocircular
        // tie-break) do not depend on hash order.
        chosen.sort_unstable();
        chosen.dedup();
        let mut splits: rustc_hash::FxHashMap<(usize, usize), usize> = rustc_hash::FxHashMap::with_capacity_and_hasher(chosen.len(), Default::default());
        for (a, b) in chosen {
            let uv = [
                (vertices[a].uv[0] + vertices[b].uv[0]) * 0.5,
                (vertices[a].uv[1] + vertices[b].uv[1]) * 0.5,
            ];
            let position = memo.midpoint(face, vertices, a, b, periodic)?;
            splits.insert((a, b), vertices.len());
            vertices.push(FaceVertex { uv, position });
            tess_profile(|p| p.splits += 1);
        }
        // Each split adds about two triangles (one in each triangle sharing the edge). A face that
        // would pass the budget is refused by name rather than refined until memory runs out.
        let projected = triangles.len() + 2 * splits.len();
        if projected > MAX_FACE_TRIANGLES {
            return Err(format!(
                "tessellation budget: refining this face would take more than {MAX_FACE_TRIANGLES} triangles ({projected} after this pass)"
            ));
        }
        let mut next_triangles = Vec::with_capacity(triangles.len() + splits.len() * 2);
        for triangle in triangles.iter() {
            // As the display refinement: fan from a midpoint, never a corner.
            let mut polygon: Vec<usize> = Vec::with_capacity(6);
            let mut first_midpoint: Option<usize> = None;
            for corner in 0..3 {
                let (a, b) = (triangle[corner], triangle[(corner + 1) % 3]);
                polygon.push(a);
                if let Some(&middle) = splits.get(&(a.min(b), a.max(b))) {
                    if first_midpoint.is_none() {
                        first_midpoint = Some(polygon.len());
                    }
                    polygon.push(middle);
                }
            }
            let start = first_midpoint.unwrap_or(0);
            for offset in 1..polygon.len() - 1 {
                next_triangles.push([
                    polygon[start],
                    polygon[(start + offset) % polygon.len()],
                    polygon[(start + offset + 1) % polygon.len()],
                ]);
            }
        }
        *triangles = next_triangles;
        // The display's chord-guarded flips: unguarded Delaunay flips in the
        // parameter plane make a cylinder's long ruling-aligned triangles
        // isotropic and multiply the splits. The guard only shapes the mesh;
        // the next pass's bound check is what decides.
        lawson_flips_guarded_with_memo(
            vertices,
            triangles,
            boundary_pairs,
            scale,
            Some((face, chord_tolerance, periodic)),
            &mut memo,
        );
    }
    Ok(false)
}

/// True when the unit surface normal swings by at most [`angular_tol`] between
/// the two endpoints of an INTERIOR edge — the curvature-adaptive refinement
/// gate. Returns `true` (do not force an angular split) when either normal is
/// indeterminate (e.g. a degenerate Su×Sv at a pole), leaving such edges to the
/// chord criterion alone. The normals are read from (and left in) `memo`:
/// `Su × Sv` normalised at the vertex, through the extended evaluator on an
/// unwrapped periodic ribbon, as the gate always computed them. Symmetric in
/// the two endpoints and a pure function of the surface, so both adjacent
/// faces — and serial vs. parallel passes — agree on every shared edge.
fn interior_edge_within_angle_memo(
    face: &FaceRecord,
    vertices: &[FaceVertex],
    a: usize,
    b: usize,
    periodic: bool,
    memo: &mut FaceMemo,
) -> bool {
    let (Some(na), Some(nb)) = (memo.normal(face, vertices, a, periodic), memo.normal(face, vertices, b, periodic))
    else {
        return true;
    };
    na.dot(nb) >= angular_tol().cos()
}


pub(in crate::watertight_tessellation) fn face_normal_at(face: &FaceRecord, uv: [f64; 2], domains: [f64; 4]) -> Result<Vec3, String> {
    let (_, su, sv) = face.surface.deriv1(uv[0], uv[1])?;
    let mut normal = su.cross(sv);
    if normal.length() <= 1e-12 {
        let [u0, u1, v0, v1] = domains;
        let epsilon = 1e-4;
        let nudged_u = uv[0].clamp(u0 + epsilon * (u1 - u0), u1 - epsilon * (u1 - u0));
        let nudged_v = uv[1].clamp(v0 + epsilon * (v1 - v0), v1 - epsilon * (v1 - v0));
        let (_, nsu, nsv) = face.surface.deriv1(nudged_u, nudged_v)?;
        normal = nsu.cross(nsv);
        if normal.length() <= 1e-12 {
            normal = Vec3::new(0.0, 0.0, 1.0);
        }
    }
    let mut normal = normal.normalized()?;
    if !face.same_sense {
        normal = normal.scale(-1.0);
    }
    Ok(normal)
}

