use crate::{KernelRefusal, KernelStage, OrRefuse};
use super::*;
use super::types::{Chain, ChainSource};
use super::sampling::{enforce_boundary_crossing_parity, refine_near_hints, sag_refine_chain, sample_boundary_chain, sample_chain, trimmed_curve};
pub use super::loops::{build_loop, edge_for, interior_points, pcurve_for, point_in_polygon, segment_tag, tag_chain, vertex_point};
pub use super::loop_split::{fragments_agree, loop_split_census, loop_split_face, loop_split_mode, LoopSplitMode};
/// `BREP_BOUNDARY_VERTEX_HINTS=0|off` restores boundary sampling that is blind
/// to the face's other loops (see the BOUNDARY-VERTEX HINTS note in
/// `fragment_face`).
fn boundary_vertex_hints_enabled() -> bool {
    switch!("BREP_BOUNDARY_VERTEX_HINTS", true)
}

/// Imprint id-index shared across every face of one operand. Built ONCE in
/// `fragment_solid`; without it each face rebuilt `pieces_by_id`/`vertex_by_id`
/// over ALL pieces (O(F*(P + P*V))) and linear-scanned `by_face`. Lookup-only,
/// so every face gets the identical pieces/points the scans returned.
/// `BREP_FRAGMENT_SMALL_RING` (default on; `0`/`off` restores the old
/// thinning): a chain smaller than the arrangement's junction radius keeps its
/// shape (see SMALL RING in `fragment_face_arranged`) instead of collapsing
/// onto its ends.
pub fn small_ring_enabled() -> bool {
    switch!("BREP_FRAGMENT_SMALL_RING", true)
}

/// `BREP_FRAGMENT_RING_THIN_TO_SIZE` (default on): a closed chain smaller than
/// twice the face's junction radius is thinned at a tenth of its own size.
pub fn ring_thin_to_size_enabled() -> bool {
    switch!("BREP_FRAGMENT_RING_THIN_TO_SIZE", true)
}

/// `BREP_FRAGMENT_CHAIN_SPACING` (default on; `=0` restores the original chain): a section chain of eight or
/// more steps, each shorter than three arrangement tolerances, keeps no interior
/// point within one tolerance of the point kept before it or of its end.
pub fn chain_spacing_enabled() -> bool {
    switch!("BREP_FRAGMENT_CHAIN_SPACING", true)
}

/// `BREP_BRIDGE_T_JUNCTION_ANCHOR` (default on; `=0` restores): a cut end lying
/// on the run of another cut chain is a T-junction the arrangement nodes
/// exactly, not half of a broken cut, so it is no bridge candidate. Without
/// this, two independent T-ends close together on one chain read as a broken
/// junction and are welded to their midpoint, or refused as a missing piece.
fn bridge_t_junction_anchor_enabled() -> bool {
    switch!("BREP_BRIDGE_T_JUNCTION_ANCHOR", true)
}

/// `BREP_BRIDGE_BOUNDARY_T_JUNCTION_ANCHOR` (default on; `=0` restores): a cut end lying on
/// the run of one of the face's own BOUNDARY chains is a T-junction with the
/// trim, which the arrangement nodes like any cut meeting the boundary, so it is
/// no bridge candidate either. Cause (a reported box and pin model at 2.51 and
/// 2.52): on the wall offset x = d, the bore and floor sections end on the
/// opening edge 0.25 apart. Their other ends lie within the junction radius of
/// the front offset's section (d - 2.5 = 0.01 from them), which reads them as
/// anchored, so the two ends on the opening edge read as a broken cut and were
/// welded to their midpoint, deleting the short bore arc there.
fn bridge_boundary_t_junction_anchor_enabled() -> bool {
    switch!("BREP_BRIDGE_BOUNDARY_T_JUNCTION_ANCHOR", true)
}

/// `BREP_BRIDGE_SKIP_CROSSING_PAIRS` (default on; `=0` restores): two loose cut ends whose
/// chains cross each other are not a broken cut. The crossing is their
/// junction, which the arrangement nodes, and its degree-1 pruning drops both
/// overshoot stubs, so the pair is never bridged. Cause (a reported
/// box and pin model at 2.54): on the floor offset, the wall and bore sections cross
/// 0.061 from the wall section's end, inside the junction radius 0.064, so the
/// overshoot exclusion did not see it; their ends lay 0.066 apart, just past
/// that radius, so both read as loose and were welded to their midpoint, which
/// left the loops open.
fn bridge_skip_crossing_pairs_enabled() -> bool {
    switch!("BREP_BRIDGE_SKIP_CROSSING_PAIRS", true)
}

pub struct FragmentIndex<'a> {
    pub by_face: HashMap<(u8, u64), &'a [u64]>,
    pub pieces_by_id: HashMap<u64, &'a ImprintPieceRecord>,
    pub(super) vertex_points: HashMap<u64, Vec3>,
    pub(super) cosurface_pairs: HashSet<(FaceKey, FaceKey)>,
    opposite_cylinders: HashSet<FaceKey>,
    /// `BREP_FEATURE_SCALE_OPERAND_SLIVERS`: the operand slivers' regions.
    pub(super) operand_sliver_regions: Vec<crate::spatial::Aabb>,
}

impl<'a> FragmentIndex<'a> {
    pub fn build(imprint: &'a ImprintResultRecord) -> Self {
        let mut by_face: HashMap<(u8, u64), &'a [u64]> = HashMap::default();
        for entry in &imprint.by_face {
            // `.entry().or_insert` keeps the FIRST entry, matching the previous
            // `by_face.iter().find(...)` (keys are unique in practice anyway).
            by_face
                .entry((entry.operand, entry.face_id))
                .or_insert_with(|| entry.piece_ids.as_slice());
        }
        FragmentIndex {
            by_face,
            opposite_cylinders: HashSet::default(),
            cosurface_pairs: imprint.cosurface_pairs.iter()
                .flat_map(|&(a,b)| [(a,b),(b,a)]).collect(),
            operand_sliver_regions: imprint
                .operand_sliver_regions
                .iter()
                .map(|(lo, hi)| crate::spatial::Aabb { minimum: Vec3::new(lo[0], lo[1], lo[2]), maximum: Vec3::new(hi[0], hi[1], hi[2]) })
                .collect(),
            pieces_by_id: imprint
                .pieces
                .iter()
                .map(|piece| (piece.id, piece))
                .collect(),
            vertex_points: imprint
                .vertices
                .iter()
                .map(|vertex| (vertex.id, vertex.point))
                .collect(),
        }
    }
}

/// Back-compat entry point: builds the imprint index for this single face.
/// `fragment_solid` builds it once and calls `fragment_face_indexed` directly.
pub fn fragment_face(
    solid: &BrepSolid,
    operand: u8,
    face: &FaceRecord,
    imprint: &ImprintResultRecord,
) -> Result<Vec<FaceFragmentRecord>, KernelRefusal> {
    let index = FragmentIndex::build(imprint);
    let mut profile = FragmentProfile::new();
    let fragments = fragment_face_indexed(solid, operand, face, &index, &mut profile)?;
    profile.report(operand);
    Ok(fragments)
}

/// The winding the SOURCE face's own outer loop uses in its (u,v) chart:
/// `Some(true)` when it is negative (clockwise), `Some(false)` when positive,
/// `None` when the sign cannot be trusted.
///
/// `build_loop` orients a rebuilt fragment loop against the arrangement, whose
/// outer cycles are ALWAYS positive-area (`arrangement.rs`: a cycle goes to
/// `positive` only when `area > tol²`, and negative cycles become holes), and
/// reversed it only for `!same_sense` — *material runs counter-clockwise in
/// (u,v) exactly when `same_sense`*.
///
/// That rule is CORRECT and is this kernel's stated invariant: it is what
/// `validate_uv_wire` checks (`brep/topology/validate.rs`, "wire winding
/// disagrees with face sense"), what `watertight_tessellation::periodic::trim`
/// cites as the authority for the same question, and what nine sites in `src/`
/// compare a winding against. It is also forced by the definitions — with
/// `n_s = S_u × S_v` and `n_f = same_sense ? n_s : −n_s`, material-on-the-left
/// projected into the chart with `n_s` up leaves no freedom.
///
/// So a face carrying a CW outer loop with `same_sense = true` is MALFORMED,
/// not merely unusual. This function exists because one arrives anyway: nothing
/// refuses it on the way in, and `validate_uv_wire`'s verdict is filed under
/// `ValidationReport::wire_warnings`, which `validate()` does not return — so
/// every `validate().is_empty()` in the kernel reads clean on it.
///
/// Reading the source winding here is DEFENCE IN DEPTH, not a blessing of the
/// chart: it stops the boolean refusing on such a face and builds the correct
/// body instead. It does not make the face correct, and the real defect is
/// upstream in whatever produced it.
///
/// Measured on the 2026-09-21 through-tunnel body: five of the stretched
/// wedge's six faces wind positive, `Box_PZ` winds −1.2334e3 with `same_sense =
/// true` (the plain box's `Box_PZ` winds +1.2143e3; `TF3` is what flips it).
/// Rebuilding `Box_PZ` against the arrangement's CCW convention flips every
/// coedge on it, which is the six same-sense edges the boolean then refuses on.
///
/// Restricted to OPEN charts on purpose. On a closed/periodic chart a raw
/// shoelace is meaningless without the seam unwrap the arrangement scan does,
/// and that path already has its own material-orientation authority in
/// `full_span_loop_area`; leaving periodic faces on the old rule keeps this
/// change to the case it was measured on. `None` also covers a loop with too
/// few samples or an area too small to carry a reliable sign — the caller then
/// keeps today's `!same_sense`.
fn source_loop_winding_negative(face: &FaceRecord) -> Result<Option<bool>, KernelRefusal> {
    let closed = face
        .surface
        .closed_directions()
        .or_refuse(KernelStage::Fragment, "closed_directions")?;
    if closed.0 || closed.1 {
        return Ok(None);
    }
    // The OUTER loop is the one bounding the most parameter area; holes wind
    // against it. Reading `loops[0]` would trust a convention this function
    // exists to stop trusting.
    let mut best: Option<f64> = None;
    for loop_record in &face.loops {
        let mut points: Vec<Vec2> = Vec::new();
        for coedge in &loop_record.coedges {
            let [d0, d1] = coedge
                .pcurve
                .domain()
                .or_refuse(KernelStage::Fragment, "domain")?;
            const SAMPLES: usize = 24;
            for step in 0..SAMPLES {
                let fraction = step as f64 / SAMPLES as f64;
                // `d0 -> d1` ALWAYS. A pcurve is stored in its coedge's own
                // traversal direction -- `reverse_fragment` flips `forward` and
                // calls `pcurve.reversed()` together, and the loop-polygon
                // builder below walks every pcurve `d0 -> d1` regardless of
                // `forward`. Consulting `forward` here would reverse those
                // segments in place and trace a zig-zag: on the plain box's
                // `Box_NZ` (60.715 x 20 in parameter space) that yields 607.15,
                // exactly half the 1214.3 the loop actually bounds, and the
                // sign of a self-intersecting polygon is not the loop's
                // winding.
                let t = d0 + (d1 - d0) * fraction;
                let point = coedge
                    .pcurve
                    .evaluate(t)
                    .or_refuse(KernelStage::Fragment, "evaluate")?;
                points.push(Vec2 { x: point.x, y: point.y });
            }
        }
        if points.len() < 3 {
            continue;
        }
        let mut area = 0.0;
        for (index, point) in points.iter().enumerate() {
            let next = points[(index + 1) % points.len()];
            area += 0.5 * (crate::polygon::area_term([point.x, point.y], [next.x, next.y]));
        }
        if best.map(|current: f64| area.abs() > current.abs()).unwrap_or(true) {
            best = Some(area);
        }
    }
    // Scale the "is this sign real" floor to the chart, so a millimetre-wide
    // face is not judged by a millimetre-squared absolute.
    let u_domain = KnotVector::new(face.surface.knots_u.clone(), face.surface.degree_u)
        .or_refuse(KernelStage::Fragment, "new")?
        .domain();
    let v_domain = KnotVector::new(face.surface.knots_v.clone(), face.surface.degree_v)
        .or_refuse(KernelStage::Fragment, "new")?
        .domain();
    let chart = (u_domain[1] - u_domain[0]) * (v_domain[1] - v_domain[0]);
    let floor = (chart.abs() * 1e-9).max(f64::MIN_POSITIVE);
    Ok(match best {
        Some(area) if area.abs() > floor => Some(area < 0.0),
        _ => None,
    })
}

/// A cut against the other operand's coincident copy of an incident face
/// inherits that already-established face identity. This permits bounded rim
/// repair without treating an unrelated nearby curve as the same boundary.
fn boundary_has_cosurface_partner(
    solid: &BrepSolid,
    face: FaceKey,
    boundary_edge: u64,
    piece: &ImprintPieceRecord,
    index: &FragmentIndex,
) -> bool {
    piece.support_faces.iter().filter(|other| other.operand != face.operand).any(|other| {
        solid.shells.iter().flat_map(|shell| &shell.faces).any(|neighbour| {
            neighbour.id != face.face_id
                && index.cosurface_pairs.contains(&(FaceKey { operand:face.operand, face_id:neighbour.id }, *other))
                && neighbour.loops.iter().flat_map(|lp| &lp.coedges)
                    .any(|coedge| coedge.edge_id == boundary_edge)
        })
    })
}

/// Whether a cut of `face` may be read by the arrangement as the other
/// operand's copy of one of the face's boundary edges
/// ([`boundary_has_cosurface_partner`], [`boundary_is_cosurface_corner`]):
/// the loop split has no such reading, so under `BREP_LOOP_SPLIT_COSURFACE`
/// it leaves such a face to the arrangement.
pub(super) fn cosurface_copy_possible(solid: &BrepSolid, face: &FaceRecord, face_key: FaceKey, piece_ids: &[u64], index: &FragmentIndex) -> bool {
    piece_ids.iter().filter_map(|id| index.pieces_by_id.get(id)).any(|piece| {
        face.loops.iter().flat_map(|lp| &lp.coedges).any(|coedge| {
            boundary_has_cosurface_partner(solid, face_key, coedge.edge_id, piece, index)
                || (cosurface_corner_copy_on() && boundary_is_cosurface_corner(solid, face_key, coedge.edge_id, piece, index))
        })
    })
}

/// `BREP_COSURFACE_CORNER_COPY` (default on; `=0` restores the 1e-7 bound): a cut on a face that reads as one
/// surface with the cut's other support face, lying along a boundary edge whose
/// neighbouring face also reads as one surface with a face of the other operand
/// that carries the cut too, is that operand's copy of the same corner edge: the two corners sit within the
/// pairs' separations of one another, so the duplicate test measures it at the
/// weld floor. Without it a copy a little more than the model tolerance off the
/// boundary splits off a sub-resolution strip whose test point can read Out
/// beside a side face that reads On.
fn dup_cut_space_nomination_enabled() -> bool {
    crate::switch!("BREP_DUP_CUT_SPACE_NOMINATION", true)
}

fn cosurface_corner_copy_on() -> bool {
    crate::switch!("BREP_COSURFACE_CORNER_COPY", true)
}

fn boundary_is_cosurface_corner(
    solid: &BrepSolid,
    face: FaceKey,
    boundary_edge: u64,
    piece: &ImprintPieceRecord,
    index: &FragmentIndex,
) -> bool {
    let Some(other) = piece.support_faces.iter().find(|other| other.operand != face.operand) else {
        return false;
    };
    if !index.cosurface_pairs.contains(&(face, *other)) {
        return false;
    }
    solid.shells.iter().flat_map(|shell| &shell.faces).any(|neighbour| {
        neighbour.id != face.face_id
            && neighbour.loops.iter().flat_map(|lp| &lp.coedges).any(|coedge| coedge.edge_id == boundary_edge)
            && index.cosurface_pairs.iter().any(|(first, second)| {
                // The partner must carry the cut itself: then the cut runs along
                // its edge with the cut's other support, not merely near a face
                // that happens to read as one surface with the neighbour.
                first.operand == face.operand
                    && first.face_id == neighbour.id
                    && second.operand != face.operand
                    && index.by_face.get(&(second.operand, second.face_id)).is_some_and(|ids| ids.contains(&piece.id))
            })
    })
}

/// Detect a distinct narrow strip before replacing its curves by chords.
/// Search tolerance only nominates a nearby boundary; positive separation in
/// model space and parallel interior tangents establish a resolvable strip.
///
/// FEATURE SCALE B4 (`BREP_FEATURE_SCALE_FRAGMENT`, default on, `=0` off): a
/// strip between two CUTS is measured the same way. brep-bench
/// tangent/hairline-slot: the saw's two walls cross the cube's top 1e-6
/// apart, under the 1.4e-5 resolution of its 10-wide chart, so the
/// arrangement read them as one line and the strip between them was never
/// formed.
fn thin_boundary_resolution(
    solid: &BrepSolid,
    face: &FaceRecord,
    face_key: FaceKey,
    piece_ids: &[u64],
    index: &FragmentIndex,
    search: f64,
) -> (Option<(f64, f64)>, bool, Option<(f64, f64)>, bool) {
    let mut resolution: Option<(f64, f64)> = None;
    // The wedges' resolution, kept apart: it narrows the arrangement and the
    // sampling but not the bands a chain end is matched in. Whether a lens
    // asked for it ([`lens_enabled`]).
    let mut wedged: Option<(f64, f64)> = None;
    let mut lens_found = false;
    let mut take_wedge = |found: Option<(f64, f64, bool)>| {
        if let Some((arrangement, sampling, lens)) = found {
            lens_found |= lens;
            wedged = Some(match wedged {
                Some((a, s)) => (a.min(arrangement), s.min(sampling)),
                None => (arrangement, sampling),
            });
        }
    };
    // Whether a feature-scale measure (a near touch, or a strip between two
    // cuts) found a strip: only then are the image bands narrowed.
    let mut feature_found = false;
    let mut take = |strip: Option<(f64, f64)>| {
        if let Some((arrangement, sampling)) = strip {
            resolution = Some(match resolution {
                Some((a, s)) => (a.min(arrangement), s.min(sampling)),
                None => (arrangement, sampling),
            });
        }
    };
    let cuts: Vec<&NurbsCurve> = piece_ids
        .iter()
        .filter_map(|piece_id| index.pieces_by_id.get(piece_id).and_then(|piece| pcurve_for(piece, face_key).ok()))
        .collect();
    for piece_id in piece_ids {
        let Some(piece) = index.pieces_by_id.get(piece_id) else { continue };
        let Ok(cut) = pcurve_for(piece, face_key) else { continue };
        for boundary in face.loops.iter().flat_map(|lp| &lp.coedges) {
            if boundary_has_cosurface_partner(solid, face_key, boundary.edge_id, piece, index) {
                continue;
            }
            let strip = strip_between(face, &cut, &boundary.pcurve, search);
            take(match strip {
                None if crate::feature_scale::fragment_enabled() => {
                    let touch = near_touch(face, &cut, &boundary.pcurve, search);
                    if touch.is_some() && env_read!("BREP_DEBUG_FEATURE_SCALE").is_some() {
                        eprintln!("feature_scale: face {} near touch cut p{piece_id} / boundary e{} -> {touch:?}", face.id, boundary.edge_id);
                    }
                    feature_found |= touch.is_some();
                    touch
                }
                strip => strip,
            });
            if wedge_enabled() {
                let found = wedge(face, &cut, &boundary.pcurve, search);
                if found.is_some() && env_read!("BREP_DEBUG_FEATURE_SCALE").is_some() {
                    eprintln!("feature_scale: face {} wedge cut p{piece_id} / boundary e{} -> {found:?}", face.id, boundary.edge_id);
                }
                take_wedge(found);
            }
            if end_gap_enabled() {
                let gap = end_gap(face, &cut, &boundary.pcurve, search);
                if gap.is_some() && env_read!("BREP_DEBUG_FEATURE_SCALE").is_some() {
                    eprintln!("feature_scale: face {} end gap cut p{piece_id} / boundary e{} -> {gap:?}", face.id, boundary.edge_id);
                }
                feature_found |= gap.is_some();
                take(gap);
            }
        }
    }
    if crate::feature_scale::fragment_enabled() {
        for (i, cut) in cuts.iter().enumerate() {
            for other in &cuts[i + 1..] {
                let strip = strip_between(face, cut, other, search);
                let found = strip.or_else(|| near_touch(face, cut, other, search));
                if wedge_enabled() {
                    let found = match (wedge(face, cut, other, search), wedge(face, other, cut, search)) {
                        (Some(x), Some(y)) => Some((x.0.min(y.0), x.1.min(y.1), x.2 || y.2)),
                        (x, y) => x.or(y),
                    };
                    if found.is_some() && env_read!("BREP_DEBUG_FEATURE_SCALE").is_some() {
                        eprintln!("feature_scale: face {} wedge cut pair {i} -> {found:?}", face.id);
                    }
                    take_wedge(found);
                }
                if found.is_some() && env_read!("BREP_DEBUG_FEATURE_SCALE").is_some() {
                    eprintln!("feature_scale: face {} cut pair {i} {} -> {} {found:?}", face.id, if strip.is_some() { "strip" } else { "near touch" }, i);
                }
                feature_found |= found.is_some();
                take(found);
            }
        }
    }
    // A lens of the face's own boundary (`BREP_FEATURE_SCALE_LENS`): two
    // coedges leaving both of their ends together, a cap 1.8e-6 deep between
    // two crossing circles, which no cut touches. Only pairs whose ends meet
    // are read.
    if lens_enabled() {
        let coedges: Vec<&NurbsCurve> = face.loops.iter().flat_map(|lp| &lp.coedges).map(|coedge| &coedge.pcurve).collect();
        let ends = |curve: &NurbsCurve| -> Option<[Vec3; 2]> {
            let [lo, hi] = curve.domain().ok()?;
            Some([curve.evaluate(lo).ok()?, curve.evaluate(hi).ok()?])
        };
        let ends: Vec<Option<[Vec3; 2]>> = coedges.iter().map(|curve| ends(curve)).collect();
        for i in 0..coedges.len() {
            for j in (i + 1)..coedges.len() {
                let (Some(a), Some(b)) = (ends[i], ends[j]) else { continue };
                let near = |p: Vec3, q: Vec3| p.sub(q).length() <= search;
                let shared = (near(a[0], b[0]) && near(a[1], b[1])) || (near(a[0], b[1]) && near(a[1], b[0]));
                if !shared || near(a[0], a[1]) {
                    continue;
                }
                let found = match (wedge(face, coedges[i], coedges[j], search), wedge(face, coedges[j], coedges[i], search)) {
                    (Some(x), Some(y)) => Some((x.0.min(y.0), x.1.min(y.1), x.2 || y.2)),
                    (x, y) => x.or(y),
                };
                let found = found.filter(|found| found.2);
                if found.is_some() && env_read!("BREP_DEBUG_FEATURE_SCALE").is_some() {
                    eprintln!("feature_scale: face {} boundary lens {i}/{j} -> {found:?}", face.id);
                }
                take_wedge(found);
            }
        }
    }
    (resolution, feature_found, wedged, lens_found)
}

/// FEATURE SCALE, wedge (`BREP_FEATURE_SCALE_WEDGE`, default on; `=0` leaves
/// wedges to the bands as before): see [`wedge`].
fn wedge_enabled() -> bool {
    crate::switch!("BREP_FEATURE_SCALE_WEDGE", true)
}

/// The arrangement and sampling resolutions a WEDGE needs: `cut` and `other`
/// leave one end point together at a small angle in the chart and part in
/// space. Within `resolution / angle` of the shared point the two polylines
/// stand inside the arrangement's band, and there their chords cross and
/// re-cross on round-off: a tool's wall (|Su| 11, |Sv| 5e-3) held the cut of a
/// sweep's side wall and its own split edge leaving one vertex 8e-5 apart in
/// the chart over its whole height (10° in space); at the 1.4e-6 resolution
/// the first 1e-2 of the cut read as crossing the edge, minting slivers of
/// 1e-9 whose loops missed each other by 1e-5. The resolution asked for keeps
/// that stretch within 1e-3 of the cut's chart length. `None` unless the two
/// leave a common end (within `search` in the chart) at under 0.2 rad, part
/// by more than 8e-7 in model space a tenth of the way along the cut, and need
/// a resolution finer than `search` yet no finer than the identity band along
/// the chart's stiffer direction (the isotropic band takes the softer one,
/// which on such a chart is wider than the wedge): a narrower wedge, or a
/// tangent departure, is left to the bands as before.
fn wedge(face: &FaceRecord, cut: &NurbsCurve, other: &NurbsCurve, search: f64) -> Option<(f64, f64, bool)> {
    let [lo, hi] = cut.domain().ok()?;
    let [other_lo, other_hi] = other.domain().ok()?;
    // The cut's length in the chart, along a 16-chord polyline; a closed cut
    // (its ends together) has no wedge end.
    let mut chart_length = 0.0;
    let mut previous = cut.evaluate(lo).ok()?;
    for step in 1..=16 {
        let point = cut.evaluate(lo + (hi - lo) * step as f64 / 16.0).ok()?;
        chart_length += point.sub(previous).length();
        previous = point;
    }
    if !(chart_length > 0.0) || cut.evaluate(lo).ok()?.sub(cut.evaluate(hi).ok()?).length() <= search {
        return None;
    }
    let mut found: Option<(f64, f64, bool)> = None;
    for (end, inward) in [(lo, 1.0), (hi, -1.0)] {
        let Ok(cut_sample) = cut.derivatives_small(end, 1) else { continue };
        for (other_end, other_inward) in [(other_lo, 1.0), (other_hi, -1.0)] {
            let Ok(other_sample) = other.derivatives_small(other_end, 1) else { continue };
            if cut_sample[0].sub(other_sample[0]).length() > search {
                continue;
            }
            let a = cut_sample[1].scale(inward);
            let b = other_sample[1].scale(other_inward);
            if !(a.length() * b.length() > 1e-30) {
                continue;
            }
            // A narrow wedge only: at a wider angle the curves part within
            // the band at once, and narrowing a face for an ordinary junction
            // (a spout's cut leaving a dome's pole) changed answers that were
            // right.
            let angle = a.cross(b).length().atan2(a.dot(b));
            if !(angle.is_finite()) || angle > 0.2 {
                continue;
            }
            let resolution = angle * chart_length * 1e-3;
            if resolution >= search {
                continue;
            }
            // How far the two part in model space and in the chart, a tenth of
            // the way along the cut and (`BREP_FEATURE_SCALE_LENS`) halfway:
            // a LENS, the cut and the other leaving both of its ends together
            // (a cap's rim and the crossing circle 1.8e-6 inside it), parts
            // most at its middle, by less than 8e-7 at a tenth.
            let parting = |fraction: f64| -> Option<(f64, f64)> {
                let parameter = if inward > 0.0 { lo + fraction * (hi - lo) } else { hi - fraction * (hi - lo) };
                let probe = cut.evaluate(parameter).ok()?;
                let foot = project_point_to_curve(other, probe).ok()?;
                let here = face.surface.evaluate(probe.x, probe.y).ok()?;
                let there = face.surface.evaluate(foot.point.x, foot.point.y).ok()?;
                Some((here.sub(there).length(), probe.sub(foot.point).length()))
            };
            let Some((space, _)) = parting(0.1) else { continue };
            let Ok(probe) = cut.evaluate(if inward > 0.0 { lo + 0.1 * (hi - lo) } else { hi - 0.1 * (hi - lo) }) else { continue };
            let Ok(derivatives) = face.surface.derivatives_small(probe.x, probe.y, 1) else { continue };
            let stiff = derivatives[1][0].length().max(derivatives[0][1].length());
            let identity = crate::tolerance::parametric_tolerance(1e-7, stiff);
            // A lens leaves the other's far end too: the cut's other end lies
            // on one of the other's ends.
            let far_end = if inward > 0.0 { hi } else { lo };
            let far_point = cut.evaluate(far_end).ok();
            let far_partner = far_point.and_then(|far| {
                [other_lo, other_hi]
                    .iter()
                    .filter_map(|&end| other.evaluate(end).ok())
                    .filter(|point| point.sub(far).length() <= search)
                    .min_by(|p, q| p.sub(far).length().total_cmp(&q.sub(far).length()))
                    .map(|point| (far, point))
            });
            let two_ended = far_partner.is_some();
            // How far apart the two stand in model space at their ends: a
            // lens bulges, parting at its middle by more than twice either
            // end's gap. Two straight runs leaving both ends within the search
            // part halfway by the mean of their end gaps, a wedge however the
            // chart reads (a box face turned 1e-4 degrees on itself).
            let end_gaps = far_partner.and_then(|(far, partner)| {
                let gap = |p: Vec3, q: Vec3| -> Option<f64> {
                    Some(face.surface.evaluate(p.x, p.y).ok()?.sub(face.surface.evaluate(q.x, q.y).ok()?).length())
                };
                Some(gap(cut_sample[0], other_sample[0])?.max(gap(far, partner)?))
            });
            // Where the ordinary reading declines (parting under 8e-7 a tenth
            // along, or a resolution under the identity band), a lens is read
            // halfway instead.
            let lens = if two_ended && lens_enabled() && (space <= 8e-7 || resolution < identity) {
                parting(0.5).filter(|(space, _)| *space > 8e-7 && end_gaps.is_some_and(|ends| *space > 2.0 * ends))
            } else {
                None
            };
            if space <= 8e-7 && lens.is_none() {
                continue;
            }
            // A lens is resolved no finer than the identity band, its chains
            // sampled to an eighth of its parting.
            let (resolution, sampling) = match lens {
                Some((_, chart)) => (resolution.max(identity), Some(chart / 8.0)),
                None if resolution < identity => continue,
                None => (resolution, None),
            };
            // Never more than 64 times finer than the face's own resolution:
            // the sampling follows the arrangement down, and a dome's pole
            // wedge asking for 2e-9 ran its chains out of points. A lens's
            // chains are as short as the lens, and it may go 1024 times finer
            // (a plane cutting a lens 1.8e-6 deep, on a cap 40 wide).
            let resolution = resolution.max(search / if lens.is_some() { 1024.0 } else { 64.0 });
            // A lens is resolved only where it parts by eight resolutions in
            // the chart; a narrower one is left to the bands as before.
            if lens.is_some_and(|(_, chart)| chart < 8.0 * resolution) {
                continue;
            }
            let wanted = (resolution, search.min(resolution * 16.0).min(sampling.unwrap_or(f64::INFINITY)), lens.is_some());
            found = Some(match found {
                Some((x, y, l)) => (x.min(wanted.0), y.min(wanted.1), l || wanted.2),
                None => wanted,
            });
        }
    }
    found
}

/// FEATURE SCALE, lens (`BREP_FEATURE_SCALE_LENS`, default on, `=0` off): a
/// [`wedge`] whose two curves share both ends, which the ordinary reading
/// declines (parting under 8e-7 a tenth of the way along the cut, or asking a
/// resolution under the identity band), is read again halfway, and one
/// parting by eight resolutions there is resolved no finer than the identity
/// band.
fn lens_enabled() -> bool {
    crate::switch!("BREP_FEATURE_SCALE_LENS", true)
}

/// `BREP_FRAGMENT_EXACT_END_STAYS` (default on; `=0` restores the snap): see the endpoint snap in
/// [`fragment_face_arranged`].
fn exact_end_stays_on() -> bool {
    crate::switch!("BREP_FRAGMENT_EXACT_END_STAYS", true)
}

/// FEATURE SCALE, end gap (`BREP_FEATURE_SCALE_END_GAP`, default on, `=0` off): an
/// open cut that ENDS near a boundary edge of the face without ending on it.
/// `near_touch` declines every approach at a cut's end, because a marched cut
/// stops a few 1e-6 short of the boundary it ends on and resolving to that
/// slack kept its end from snapping to its junction. A section that ends at a
/// genuine vertex a small but real distance off the boundary is another
/// thing: a cube against a copy turned 0.01 deg has a section on the cube's
/// side that ends where the turned top edge pierces it, 3.9e-4 below the
/// side's own top edge, inside the chart's wide bands (1.4e-3 image band and
/// 2.1e-2 junction radius on a 10-wide face), and the arrangement joined that
/// end to the top edge: a vertex the solid does not have, and a valid shell
/// 1.9e-5 out in volume. An end is a gap when it stands off the boundary by
/// more than the weld floor in model space (so a marched cut's slack is not
/// one) and within the wide bands in the chart; the face's resolutions are
/// then taken to that gap, as for a near touch.
pub fn end_gap_enabled() -> bool {
    crate::switch!("BREP_FEATURE_SCALE_END_GAP", true)
}

fn end_gap(face: &FaceRecord, cut: &NurbsCurve, other: &NurbsCurve, search: f64) -> Option<(f64, f64)> {
    // Planar faces whose cut and boundary are both straight: the regime the
    // measure was read on. Curved faces and curved trims keep their bands
    // (fillet corners, pole bridges and rim strips are tuned to them).
    let straight = |curve: &NurbsCurve| curve.degree == 1 && curve.control_points.len() == 2;
    if !face.surface.is_affine().ok()? || !straight(cut) || !straight(other) {
        return None;
    }
    let [lo, hi] = cut.domain().ok()?;
    let start = cut.evaluate(lo).ok()?;
    let end = cut.evaluate(hi).ok()?;
    if start.sub(end).length() <= search {
        return None;
    }
    let u_domain = face.surface.domain_u().ok()?;
    let v_domain = face.surface.domain_v().ok()?;
    let diagonal = ((u_domain[1] - u_domain[0]).powi(2) + (v_domain[1] - v_domain[0]).powi(2)).sqrt();
    let reach = (search * 100.0).max(diagonal * 1.5e-3);
    let mut found: Option<(f64, f64)> = None;
    for point in [start, end] {
        let Ok(foot) = project_point_to_curve(other, point) else { continue };
        if foot.distance > reach {
            continue;
        }
        let (Ok(here), Ok(there)) = (face.surface.evaluate(point.x, point.y), face.surface.evaluate(foot.point.x, foot.point.y)) else {
            continue;
        };
        if here.sub(there).length() <= crate::tolerance::WELD_FLOOR {
            continue;
        }
        let identity = crate::classification::surface_uv_band(&face.surface, point.x, point.y, 1e-7);
        if foot.distance <= identity * 8.0 {
            continue;
        }
        let resolution = (search.min((foot.distance / 128.0).max(identity)), search.min(foot.distance / 8.0));
        found = Some(match found {
            Some((a, s)) => (a.min(resolution.0), s.min(resolution.1)),
            None => resolution,
        });
    }
    found
}

/// FEATURE SCALE B4, near touch (`BREP_FEATURE_SCALE_FRAGMENT`): the
/// resolutions a cut needs where it comes closer to `other` than the
/// arrangement resolves without meeting it. brep-bench
/// tangent/bore-a-micron-from-the-wall: the bore's circle on each cap passes
/// 1e-6 inside the rim circle at (5, 0), under the cap's 1.4e-5 resolution, so
/// the two circles fused there and both cap loops opened. The gaps vary from
/// 1e-6 to 2 around the circle, which `strip_between` reads as a tangency. The
/// closest approach is found by 257 samples refined by golden section; it is
/// a near touch when it lies within `8·search` in the chart yet more than 8e-7
/// apart in model space and beyond the chart's identity band.
fn near_touch(face: &FaceRecord, cut: &NurbsCurve, other: &NurbsCurve, search: f64) -> Option<(f64, f64)> {
    // Curves lie in their control hulls: hulls farther apart than the reach
    // cannot hold a near touch, and most pairs on a face are that far apart.
    let hull = |curve: &NurbsCurve| crate::spatial::Aabb::from_curve_controls(curve).ok();
    if !hull(cut)?.intersects(hull(other)?, search * 8.0) {
        return None;
    }
    if !near_touch_held_enabled() {
        return near_touch_search(face, cut, other, search, None);
    }
    let held = crate::projection::HeldCurve::new(other.clone());
    let quick = NearTouchQuick { held: &held, spans: span_hulls(other) };
    let found = near_touch_search(face, cut, other, search, Some(&quick));
    if near_touch_held_check() {
        let fresh = near_touch_search(face, cut, other, search, None);
        let bits = |found: Option<(f64, f64)>| found.map(|(a, b)| (a.to_bits(), b.to_bits()));
        assert_eq!(bits(found), bits(fresh), "near touch held check: held {found:?} vs fresh {fresh:?}");
    }
    found
}

/// `BREP_NEAR_TOUCH_HELD` (default on; =0 runs the full scan with fresh projections): [`near_touch`] projects onto `other`
/// through a [`crate::projection::HeldCurve`] (its seed samples read once, not
/// its content hashed into the seed cache on each of the search's ~420
/// projections; the same answers bit for bit) and its closest-approach scan
/// projects only the samples whose distance bound from `other`'s span hulls
/// could reach the scan's minimum. The scan's pick, the first sample at the
/// least distance, is the same. `BREP_NEAR_TOUCH_HELD_CHECK=1` (read only with
/// the switch on, like every check mode of a default-off switch) searches both
/// ways and stops on any difference.
fn near_touch_held_enabled() -> bool {
    crate::switch!("BREP_NEAR_TOUCH_HELD", true)
}

fn near_touch_held_check() -> bool {
    crate::switch!("BREP_NEAR_TOUCH_HELD_CHECK", false)
}

/// What the quick search holds for `other`: the held curve and the boxes of
/// its spans' control points.
struct NearTouchQuick<'a> {
    held: &'a crate::projection::HeldCurve,
    spans: Option<Vec<crate::spatial::Aabb>>,
}

/// The box of each knot span's control points. A span of a curve with finite
/// positive weights lies in the hull of its `degree + 1` controls, so every
/// point of the curve lies in one of these boxes; `None` when a weight or a
/// coordinate does not allow that.
fn span_hulls(curve: &NurbsCurve) -> Option<Vec<crate::spatial::Aabb>> {
    let degree = curve.degree;
    let controls = &curve.control_points;
    if controls.iter().any(|c| !(c.w.is_finite() && c.w > 0.0 && c.x.is_finite() && c.y.is_finite() && c.z.is_finite())) {
        return None;
    }
    let mut boxes = Vec::new();
    for index in degree..controls.len() {
        if index + 1 >= curve.knots.len() || curve.knots[index] >= curve.knots[index + 1] {
            continue;
        }
        let points = controls[index - degree..=index].iter().map(|c| c.point()).collect::<Result<Vec<_>, _>>().ok()?;
        boxes.push(crate::spatial::Aabb::from_points(points));
    }
    (!boxes.is_empty()).then_some(boxes)
}

/// A lower bound of the distance from `point` to any point in `boxes`,
/// cushioned for the rounding of the gap and of an evaluated curve point
/// (relative 1e-9 plus 64 ulps of the coordinates' size); never above the
/// true distance from `point` to the curve the boxes hold.
fn distance_floor(point: Vec3, boxes: &[crate::spatial::Aabb]) -> f64 {
    let single = crate::spatial::Aabb { minimum: point, maximum: point };
    boxes
        .iter()
        .map(|bounds| {
            let gap = single.separation(*bounds);
            let cushion = 64.0 * f64::EPSILON * (point.length() + bounds.minimum.length() + bounds.maximum.length());
            gap * (1.0 - 1e-9) - cushion
        })
        .fold(f64::INFINITY, f64::min)
        .max(0.0)
}

fn near_touch_search(
    face: &FaceRecord,
    cut: &NurbsCurve,
    other: &NurbsCurve,
    search: f64,
    quick: Option<&NearTouchQuick>,
) -> Option<(f64, f64)> {
    let project = |point: Vec3| match quick {
        Some(quick) => quick.held.project(point),
        None => project_point_to_curve(other, point),
    };
    let [lo, hi] = cut.domain().ok()?;
    let [other_lo, other_hi] = other.domain().ok()?;
    // A cut that ENDS on `other` has no near touch with it, and saying so
    // takes two projections instead of the search's 417 (brep-bench
    // boolean/cross-drilled-cube: the Steinmetz arcs of crossing bores meet
    // at their ends, and this search was 70% of that case's time). The search
    // below samples the cut's ends exactly, so its closest approach is no
    // wider in the chart than this end's gap (under 1e-3 of the reach and
    // the identity band, below any gap it takes as a near touch), and the refined approach then lies
    // at an open cut's end (`at_end`) or within 8e-7 in model space: None
    // either way. The gap must be tiny in the chart AND in space (at a pole
    // the chart's points meet in space while far apart in the chart). A cut
    // that stops short of a boundary (a marched cut, by a few 1e-6) keeps
    // the search.
    let ends_on_other = [lo, hi].into_iter().any(|t| {
        let Ok(point) = cut.evaluate(t) else { return false };
        let Ok(foot) = project(point) else { return false };
        let identity = crate::classification::surface_uv_band(&face.surface, point.x, point.y, 1e-7);
        if foot.distance > (search * 1e-3).min(identity) {
            return false;
        }
        match (face.surface.evaluate(point.x, point.y), face.surface.evaluate(foot.point.x, foot.point.y)) {
            (Ok(here), Ok(there)) => here.sub(there).length() <= 1e-9,
            _ => false,
        }
    });
    if ends_on_other {
        return None;
    }
    let gap = |parameter: f64| -> Option<(f64, Vec3, Vec3, f64)> {
        let point = cut.evaluate(parameter).ok()?;
        let projected = project(point).ok()?;
        Some((projected.distance, point, projected.point, projected.u))
    };
    // A closed curve's ends are a seam, not a junction; an open one's are
    // where it meets the rest of the arrangement.
    let closed = |curve: &NurbsCurve, a: f64, b: f64| -> bool {
        match (curve.evaluate(a), curve.evaluate(b)) {
            (Ok(start), Ok(end)) => start.sub(end).length() <= search,
            _ => false,
        }
    };
    let (cut_closed, other_closed) = (closed(cut, lo, hi), closed(other, other_lo, other_hi));
    const SAMPLES: usize = 256;
    let step = (hi - lo) / SAMPLES as f64;
    let mut best: Option<(f64, f64)> = None;
    match quick.and_then(|quick| quick.spans.as_deref()) {
        None => {
            for i in 0..=SAMPLES {
                let parameter = lo + step * i as f64;
                if let Some((distance, _, _, _)) = gap(parameter) {
                    if best.is_none_or(|(_, d)| distance < d) {
                        best = Some((parameter, distance));
                    }
                }
            }
        }
        Some(spans) => {
            // The same pick: the FIRST sample at the least distance. Samples
            // are projected in order of their distance floor until the floor
            // passes the least distance found, so every sample left unprojected
            // is strictly farther than the pick and cannot tie with it.
            let mut order = Vec::with_capacity(SAMPLES + 1);
            for i in 0..=SAMPLES {
                let parameter = lo + step * i as f64;
                // A sample that does not evaluate is tried as the full scan tries it.
                let floor = cut.evaluate(parameter).map_or(0.0, |point| distance_floor(point, spans));
                order.push((floor, i));
            }
            order.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
            let mut least: Option<(usize, f64)> = None;
            for (floor, i) in order {
                if least.is_some_and(|(_, d)| floor > d) {
                    break;
                }
                if let Some((distance, _, _, _)) = gap(lo + step * i as f64) {
                    if distance.is_nan() {
                        return near_touch_search(face, cut, other, search, None);
                    }
                    if least.is_none_or(|(j, d)| distance < d || (distance == d && i < j)) {
                        least = Some((i, distance));
                    }
                }
            }
            best = least.map(|(i, distance)| (lo + step * i as f64, distance));
        }
    }
    let (centre, _) = best?;
    let (mut a, mut b) = ((centre - step).max(lo), (centre + step).min(hi));
    let ratio = 0.5 * (5f64.sqrt() - 1.0);
    for _ in 0..80 {
        let c = b - ratio * (b - a);
        let d = a + ratio * (b - a);
        if gap(c)?.0 < gap(d)?.0 { b = d } else { a = c }
    }
    let parameter = 0.5 * (a + b);
    let (low_gap, point, foot, foot_parameter) = gap(parameter)?;
    if low_gap > search * 8.0 {
        return None;
    }
    // Only an approach in the middle of both curves is a near touch. A marched
    // cut stops a few 1e-6 short of the boundary it ends on (its slack past the
    // trim), and resolving the arrangement to that gap kept its end from
    // snapping to its junction (r16: eleven boolean fixtures refused).
    let at_end = |t: f64, a: f64, b: f64| (t - a).abs() <= 0.01 * (b - a) || (b - t).abs() <= 0.01 * (b - a);
    if (!cut_closed && at_end(parameter, lo, hi)) || (!other_closed && at_end(foot_parameter, other_lo, other_hi)) {
        return None;
    }
    let actual = face.surface.evaluate(point.x, point.y).ok()?;
    let rim = face.surface.evaluate(foot.x, foot.y).ok()?;
    if actual.sub(rim).length() <= 8e-7 {
        return None;
    }
    let identity = crate::classification::surface_uv_band(&face.surface, point.x, point.y, 1e-7);
    if low_gap <= identity * 8.0 {
        return None;
    }
    Some((search.min((low_gap / 128.0).max(identity)), search.min(low_gap / 8.0)))
}

/// The arrangement and sampling resolutions a strip between `cut` and
/// `other` (both pcurves on `face`) needs, or `None` when they do not bound a
/// strip: some sample of `cut` farther than `8·search` from `other`, a
/// tangent not parallel to it, a sample within 8e-7 of it in model space or
/// within the chart's identity band, or gaps varying more than fourfold (a
/// crossing or an isolated tangency).
fn strip_between(face: &FaceRecord, cut: &NurbsCurve, other: &NurbsCurve, search: f64) -> Option<(f64, f64)> {
    let [lo, hi] = cut.domain().ok()?;
    let middle = cut.evaluate((lo + hi) * 0.5).ok()?;
    let nearest = project_point_to_curve(other, middle).ok()?;
    if nearest.distance > search * 8.0 { return None; }
    let mut low_gap = f64::INFINITY;
    let mut high_gap = 0.0f64;
    let mut identity = 0.0f64;
    for fraction in [0.125, 0.25, 0.5, 0.75, 0.875] {
        let parameter = lo + (hi - lo) * fraction;
        let cut_sample = cut.derivatives(parameter, 1).ok()?;
        let point = cut_sample[0];
        let projected = project_point_to_curve(other, point).ok()?;
        if projected.distance > search * 8.0 { return None; }
        let other_sample = other.derivatives(projected.u, 1).ok()?;
        let a = cut_sample[1];
        let b = other_sample[1];
        let lengths = a.length() * b.length();
        if lengths <= 1e-30 || a.dot(b).abs() < 0.995 * lengths { return None; }
        let actual = face.surface.evaluate(point.x, point.y).ok()?;
        let rim = face.surface.evaluate(projected.point.x, projected.point.y).ok()?;
        if actual.sub(rim).length() <= 8e-7 { return None; }
        let floor = crate::classification::surface_uv_band(
            &face.surface, point.x, point.y, 1e-7,
        );
        if projected.distance <= floor * 8.0 { return None; }
        low_gap = low_gap.min(projected.distance);
        high_gap = high_gap.max(projected.distance);
        identity = identity.max(floor);
    }
    // A crossing or isolated tangency does not describe a strip.
    if high_gap > low_gap * 4.0 { return None; }
    Some((search.min((low_gap / 128.0).max(identity)), search.min(low_gap / 8.0)))
}

fn fragment_face_indexed(
    solid: &BrepSolid,
    operand: u8,
    face: &FaceRecord,
    index: &FragmentIndex,
    profile: &mut FragmentProfile,
) -> Result<Vec<FaceFragmentRecord>, KernelRefusal> {
    let face_started = profile.enabled.then(Instant::now);
    let mut lap_start = face_started;
    let result = fragment_face_stages(solid, operand, face, index, profile, &mut lap_start);
    profile.face_done(face.id, face_started);
    result
}

fn fragment_face_stages(
    solid: &BrepSolid,
    operand: u8,
    face: &FaceRecord,
    index: &FragmentIndex,
    profile: &mut FragmentProfile,
    lap_start: &mut Option<Instant>,
) -> Result<Vec<FaceFragmentRecord>, KernelRefusal> {
    let face_key = FaceKey {
        operand,
        face_id: face.id,
    };
    let piece_ids = index
        .by_face
        .get(&(operand, face.id))
        .copied()
        .unwrap_or(&[]);
    if piece_ids.is_empty() {
        profile.uncut_probe_faces += 1;
        let u = KnotVector::new(face.surface.knots_u.clone(), face.surface.degree_u).or_refuse(KernelStage::Fragment, "new")?.domain();
        let v = KnotVector::new(face.surface.knots_v.clone(), face.surface.degree_v).or_refuse(KernelStage::Fragment, "new")?.domain();
        let uv = Vec2 {
            x: (u[0] + u[1]) / 2.0,
            y: (v[0] + v[1]) / 2.0,
        };
        let probe_started = profile.enabled.then(Instant::now);
        let centre_inside = parameter_point_in_face(face, uv, 1e-9).or_refuse(KernelStage::Fragment, "parameter_point_in_face")? == PolygonClass::Inside;
        if let Some(started) = probe_started { profile.uncut_probe += started.elapsed(); }
        if !centre_inside {
            // Trimmed faces need the arrangement path even without cuts to
            // find a point in their actual outer loop.
        } else {
            let mut extra_test_points = Vec::new();
            for (fu, fv) in [(0.35, 0.35), (0.65, 0.65)] {
                let candidate = Vec2 {
                    x: u[0] + (u[1] - u[0]) * fu,
                    y: v[0] + (v[1] - v[0]) * fv,
                };
                let probe_started = profile.enabled.then(Instant::now);
                let inside = parameter_point_in_face(face, candidate, 1e-9).or_refuse(KernelStage::Fragment, "parameter_point_in_face")? == PolygonClass::Inside;
                if let Some(started) = probe_started { profile.uncut_probe += started.elapsed(); }
                if inside {
                    extra_test_points.push(face.surface.evaluate(candidate.x, candidate.y).or_refuse(KernelStage::Fragment, "evaluate")?);
                }
            }
            let untouched = vec![untouched_fragment(face, operand, uv, extra_test_points)?];
            profile.untouched += profile.lap(lap_start);
            return Ok(untouched);
        }
    }
    if !piece_ids.is_empty() {
        profile.cut_faces += 1;
    }
    // LOOP SPLIT (`fragment/loop_split.rs`): a face whose pieces are simple is
    // split loop by loop; `check` runs both paths and returns the
    // arrangement's; `on` returns the split's where it applies.
    let mode = loop_split_mode();
    let mut split_result: Option<Result<Vec<FaceFragmentRecord>, super::loop_split::Decline>> = None;
    if mode != LoopSplitMode::Off && !piece_ids.is_empty() {
        let started = profile.enabled.then(Instant::now);
        let outcome = loop_split_face(solid, operand, face, face_key, piece_ids, index)?;
        if let Some(started) = started {
            profile.loop_split += started.elapsed();
        }
        match &outcome {
            Ok(_) => profile.loop_split_faces += 1,
            Err(_) => profile.loop_split_declined += 1,
        }
        // A cosurface face under `BREP_LOOP_SPLIT_COSURFACE=check` is split
        // for the census only: the arrangement's fragments are returned.
        let cosurface_check = super::loop_split::has_cosurface_partner(index, face_key)
            && super::loop_split::cosurface_mode() == crate::env_read::Mode::Check;
        if mode == LoopSplitMode::On && !cosurface_check {
            if let Ok(fragments) = outcome {
                if brep_geometry::env_read::var("BREP_DEBUG_FRAG_COUNT").is_ok() {
                    eprintln!("frag count: operand {operand} face {} pieces {:?} loop-split -> {} fragments", face.id, piece_ids, fragments.len());
                }
                *lap_start = profile.enabled.then(Instant::now);
                return Ok(fragments);
            }
        }
        split_result = Some(outcome);
        *lap_start = profile.enabled.then(Instant::now);
    }
    let arranged = fragment_face_arranged(solid, operand, face, face_key, piece_ids, index, profile, lap_start);
    // A face no section touches that the arrangement answered with NOTHING is
    // not gone: it is one fragment, itself, and all it needs is a point of
    // its own material, found beside its trim (`trim_interior_probe`). The
    // arrangement keeps every face it does split (a pinched loop into two).
    if piece_ids.is_empty() && trim_probe_enabled() && matches!(&arranged, Ok(fragments) if fragments.is_empty()) {
        let u = KnotVector::new(face.surface.knots_u.clone(), face.surface.degree_u).or_refuse(KernelStage::Fragment, "new")?.domain();
        let v = KnotVector::new(face.surface.knots_v.clone(), face.surface.degree_v).or_refuse(KernelStage::Fragment, "new")?.domain();
        if let Some((uv, extra_test_points)) = trim_interior_probe(face, u, v)? {
            return Ok(vec![untouched_fragment(face, operand, uv, extra_test_points)?]);
        }
    }
    if let Some(split) = &split_result {
        let verdict = match (split, &arranged) {
            (Err(decline), _) => format!("declined {decline}"),
            (Ok(_), Err(refusal)) => format!("MISMATCH split built {} fragments, arrangement refused: {refusal}", split.as_ref().map_or(0, Vec::len)),
            (Ok(split), Ok(arranged)) => match fragments_agree(split, arranged) {
                Ok(agreement) => agreement.to_string(),
                Err(why) => format!("MISMATCH {why}"),
            },
        };
        loop_split_census(|| format!("operand {operand} face {} pieces {} loops {} {verdict}", face.id, piece_ids.len(), face.loops.len()));
    }
    if brep_geometry::env_read::var("BREP_DEBUG_FRAG_COUNT").is_ok() && !piece_ids.is_empty() {
        match (&split_result, &arranged) {
            (Some(Err(decline)), Ok(fragments)) => eprintln!("frag count: operand {operand} face {} pieces {:?} loop split declined ({decline}); arrangement -> {} fragments", face.id, piece_ids, fragments.len()),
            (_, Ok(fragments)) => eprintln!("frag count: operand {operand} face {} pieces {:?} arrangement -> {} fragments", face.id, piece_ids, fragments.len()),
            (_, Err(refusal)) => eprintln!("frag count: operand {operand} face {} arrangement refused: {refusal}", face.id),
        }
    }
    arranged
}


#[allow(clippy::too_many_arguments)]
fn fragment_face_arranged(
    solid: &BrepSolid,
    operand: u8,
    face: &FaceRecord,
    face_key: FaceKey,
    piece_ids: &[u64],
    index: &FragmentIndex,
    profile: &mut FragmentProfile,
    lap_start: &mut Option<Instant>,
) -> Result<Vec<FaceFragmentRecord>, KernelRefusal> {

    let u_domain = KnotVector::new(face.surface.knots_u.clone(), face.surface.degree_u).or_refuse(KernelStage::Fragment, "new")?.domain();
    let v_domain = KnotVector::new(face.surface.knots_v.clone(), face.surface.degree_v).or_refuse(KernelStage::Fragment, "new")?.domain();
    let diagonal =
        ((u_domain[1] - u_domain[0]).powi(2) + (v_domain[1] - v_domain[0]).powi(2)).sqrt();
    let original_resolution = 1e-7f64.max(diagonal * 1e-6);
    let (strip_resolution, feature_strip, wedge_resolution, lens_face) = thin_boundary_resolution(solid, face, face_key, piece_ids, index, original_resolution);
    let (band_tolerance, band_sampling) = strip_resolution
        .unwrap_or((original_resolution, original_resolution));
    // A wedge narrows the arrangement and the sampling only; the bands a chain
    // end is matched in stay the face's own (a marched cut stops a few 1e-6
    // short of the boundary it ends on, and a dome's pole wedge that narrowed
    // them kept that end from its junction).
    let (arrangement_tolerance, sampling_bound) = match wedge_resolution {
        Some((arrangement, sampling)) => (band_tolerance.min(arrangement), band_sampling.min(sampling)),
        None => (band_tolerance, band_sampling),
    };
    // FEATURE SCALE B4 (`BREP_FEATURE_SCALE_FRAGMENT`): with a thin strip
    // between two cuts or a near touch on the face, a chain end is matched to another vertex's image only within
    // the strip's own sampling bound in the chart and 1e-7 in model space
    // (`strip_between` admits only strips over 8e-7 wide), not 100
    // resolutions and 1e-5: the hairline slot's two walls end 1e-6 apart on
    // the cube's top, and each wall's cut took the other's far end.
    // Only for a strip a feature-scale measure found: a cut-against-boundary
    // strip the fragmenter always measured kept its wide bands (narrowing them
    // too opened loops on revolve ∪ wedge fixtures with coincident side planes).
    // OPERAND SLIVERS (`BREP_FEATURE_SCALE_OPERAND_SLIVERS`): a face that meets
    // a sliver FeatureScale registered between the two operands matches its
    // chain ends in the strip's bands too. Two boxes whose +y faces stand 1e-5
    // apart: a side face's strip between its own edge and the other box's
    // edge (the cosurface exchange's cut) is exactly 1e-5 wide, the wide
    // bands (1e-5 in model space) took the strip's corners for one vertex, the
    // cut read as a duplicate of the bent boundary and was dropped, and the
    // slab lost its four side faces.
    let strip_snap = feature_strip
        || (strip_resolution.is_some()
            && !index.operand_sliver_regions.is_empty()
            && crate::spatial::Aabb::from_surface_controls(&face.surface)
                .is_ok_and(|face_box| index.operand_sliver_regions.iter().any(|region| face_box.intersects(*region, original_resolution))));
    let (image_band, image_band_3d) = if strip_snap {
        (sampling_bound, 1e-7)
    } else {
        (band_tolerance * 100.0, 1e-5)
    };
    let snap_threshold = 0.1 * diagonal;
    let junction_radius = (band_tolerance * 50.0).max(diagonal * 1.5e-3);
    // WRAPPED-BAND RE-BASE: a face on a closed direction whose material is the
    // wrapped COMPLEMENT of its trim hull (two full-wrap rims at the hull
    // edges, material crossing the seam between them — trial 35's torus face:
    // rims at v=0.25/1.0, material v∈[0,0.25]) cannot be arranged in the flat
    // domain rectangle: a cut through the band ends at v=0 while its junction
    // partner (the split rim vertex) sits at v=1, so every cut dangles, cycle
    // extraction fails, and the face is dropped wholesale (one-use cascade).
    // Re-base into the material-coherent frame [hull_high, hull_low+period]:
    // shift every chain point on the low side of the hull window (+period), so
    // rims and cuts junction in ONE unwrapped chart, and wrap region test
    // points back into the domain on exit. Detection mirrors the imprint's
    // restricted-carrier wrap guard: the hull-complement strip contains no
    // loop curves, so one sample at its middle decides materiality exactly.
    // Escape hatch: BREP_BAND_REBASE=0.
    let band_rebase: [Option<(f64, f64)>; 2] = {
        let mut rebase = [None, None];
        let closed = face.surface.closed_directions().or_refuse(KernelStage::Fragment, "closed_directions")?;
        if (closed.0 || closed.1) && brep_geometry::env_read::var("BREP_BAND_REBASE").as_deref() != Ok("0") {
            // Per-coedge hulls on each axis, plus whether any ISO-RIM
            // (a coedge whose pcurve is near-constant on the axis) sits at a
            // domain edge — the discriminator for the wrapped-band class.
            // A seam-straddling boundary band (helmet Face_15, whose source
            // pcurves are already unwrapped past the domain) has no such rim
            // and its frame is already coherent; it must NOT be re-based.
            let mut coverage: [Vec<[f64; 2]>; 2] = [Vec::new(), Vec::new()];
            let mut edge_rim = [false, false];
            let mut hull = [
                [f64::INFINITY, f64::NEG_INFINITY],
                [f64::INFINITY, f64::NEG_INFINITY],
            ];
            for coedge in face
                .loops
                .iter()
                .flat_map(|loop_record| &loop_record.coedges)
            {
                let mut extent = [
                    [f64::INFINITY, f64::NEG_INFINITY],
                    [f64::INFINITY, f64::NEG_INFINITY],
                ];
                for control in &coedge.pcurve.control_points {
                    if control.w.abs() <= 1e-300 {
                        continue;
                    }
                    let point = [control.x / control.w, control.y / control.w];
                    for axis in 0..2 {
                        extent[axis][0] = extent[axis][0].min(point[axis]);
                        extent[axis][1] = extent[axis][1].max(point[axis]);
                        hull[axis][0] = hull[axis][0].min(point[axis]);
                        hull[axis][1] = hull[axis][1].max(point[axis]);
                    }
                }
                for axis in 0..2 {
                    if !extent[axis][0].is_finite() {
                        continue;
                    }
                    let domain = if axis == 0 { u_domain } else { v_domain };
                    let span = domain[1] - domain[0];
                    coverage[axis].push(extent[axis]);
                    let flat = extent[axis][1] - extent[axis][0] <= 1e-3 * span;
                    let at_edge = (extent[axis][0] - domain[0]).abs() <= 1e-6 * span
                        || (extent[axis][1] - domain[1]).abs() <= 1e-6 * span;
                    if flat && at_edge {
                        edge_rim[axis] = true;
                    }
                }
            }
            for axis in 0..2 {
                if !(if axis == 0 { closed.0 } else { closed.1 }) || !edge_rim[axis] {
                    continue;
                }
                let domain = if axis == 0 { u_domain } else { v_domain };
                let span = domain[1] - domain[0];
                // Merge the coverage intervals (clamped into the domain) and
                // find the largest uncovered gap. The gap contains no boundary
                // curve, so it is uniformly material or uniformly void — one
                // sample at its middle decides exactly. A strictly INTERIOR
                // void gap means the material wraps through the domain edge.
                let mut intervals: Vec<[f64; 2]> = coverage[axis]
                    .iter()
                    .map(|window| {
                        [window[0].max(domain[0]), window[1].min(domain[1])]
                    })
                    .filter(|window| window[1] >= window[0])
                    .collect();
                intervals.sort_by(|a, b| a[0].total_cmp(&b[0]));
                let mut gaps: Vec<[f64; 2]> = Vec::new();
                let mut reach = domain[0];
                for window in &intervals {
                    if window[0] > reach {
                        gaps.push([reach, window[0]]);
                    }
                    reach = reach.max(window[1]);
                }
                if reach < domain[1] {
                    gaps.push([reach, domain[1]]);
                }
                let other_mid = (hull[1 - axis][0].max(if axis == 0 {
                    v_domain[0]
                } else {
                    u_domain[0]
                }) + hull[1 - axis][1].min(if axis == 0 {
                    v_domain[1]
                } else {
                    u_domain[1]
                })) / 2.0;
                let mut void: Option<[f64; 2]> = None;
                for gap in gaps {
                    if gap[1] - gap[0] <= 1e-6 * span {
                        continue;
                    }
                    let mid = (gap[0] + gap[1]) / 2.0;
                    let sample = if axis == 0 {
                        Vec2 {
                            x: mid,
                            y: other_mid,
                        }
                    } else {
                        Vec2 {
                            x: other_mid,
                            y: mid,
                        }
                    };
                    if parameter_point_in_face(face, sample, 1e-9).or_refuse(KernelStage::Fragment, "parameter_point_in_face")? != PolygonClass::Inside
                        && void
                            .map(|best| gap[1] - gap[0] > best[1] - best[0])
                            .unwrap_or(true)
                    {
                        void = Some(gap);
                    }
                }
                if let Some([g0, g1]) = void {
                    // The material+boundary arc wraps the domain edge exactly
                    // when boundary coverage touches BOTH edge representations
                    // (the on-seam rim at one, the material-side chains at the
                    // other) with the void between them. An ordinary band
                    // (material inside the rims) touches only one edge and
                    // must keep the flat frame.
                    let touches_low = intervals
                        .iter()
                        .any(|window| window[0] <= domain[0] + 1e-6 * span);
                    let touches_high = intervals
                        .iter()
                        .any(|window| window[1] >= domain[1] - 1e-6 * span);
                    if touches_low && touches_high {
                        // Shift everything on the low side of the void up one
                        // period so the band is contiguous in the arrangement
                        // frame.
                        rebase[axis] = Some(((g0 + g1) / 2.0, span));
                    }
                }
            }
        }
        rebase
    };
    let rebase_point = |mut point: Vec2| -> Vec2 {
        if let Some((cutoff, period)) = band_rebase[0] {
            if point.x < cutoff {
                point.x += period;
            }
        }
        if let Some((cutoff, period)) = band_rebase[1] {
            if point.y < cutoff {
                point.y += period;
            }
        }
        point
    };
    // Region test points computed in a re-based or unwrapped frame must be
    // folded back into the domain before trim classification / evaluation.
    // Wrapping is gated on the axis being CLOSED (a coherent flat face never
    // produces out-of-domain interior points, so this is a no-op there).
    let wrap_back = {
        let closed = face.surface.closed_directions().or_refuse(KernelStage::Fragment, "closed_directions")?;
        move |mut point: Vec2| -> Vec2 {
            if closed.0 {
                let span = u_domain[1] - u_domain[0];
                if point.x < u_domain[0] || point.x > u_domain[1] {
                    point.x = u_domain[0] + (point.x - u_domain[0]).rem_euclid(span);
                }
            }
            if closed.1 {
                let span = v_domain[1] - v_domain[0];
                if point.y < v_domain[0] || point.y > v_domain[1] {
                    point.y = v_domain[0] + (point.y - v_domain[0]).rem_euclid(span);
                }
            }
            point
        }
    };
    profile.setup += profile.lap(lap_start);
    let pieces_by_id = &index.pieces_by_id;
    let mut cut_hints = Vec::new();
    let mut active_pieces = Vec::new();
    let mut cut_keys = HashMap::default();
    for piece_id in piece_ids {
        let piece = pieces_by_id
            .get(piece_id)
            .ok_or_else(|| KernelRefusal::internal(KernelStage::Fragment, "fragment.face_split", "fragment_face: missing imprint piece"))?;
        let pcurve = pcurve_for(piece, face_key)?;
        let [start, end] = pcurve.domain().or_refuse(KernelStage::Fragment, "domain")?;
        let a = pcurve.evaluate(start).or_refuse(KernelStage::Fragment, "evaluate")?;
        let b = pcurve.evaluate(end).or_refuse(KernelStage::Fragment, "evaluate")?;
        let middle = pcurve.evaluate((start + end) / 2.0).or_refuse(KernelStage::Fragment, "evaluate")?;
        for point in [a, b] {
            cut_hints.push(Vec2 {
                x: point.x,
                y: point.y,
            });
        }
        let quantize = |point: Vec3| {
            (
                (point.x / arrangement_tolerance).round() as i64,
                (point.y / arrangement_tolerance).round() as i64,
            )
        };
        let mut endpoints = [quantize(a), quantize(b)];
        endpoints.sort();
        let key = (endpoints[0], quantize(middle), endpoints[1]);
        if cut_keys.insert(key, *piece_id).is_none() {
            active_pieces.push(*piece_id);
        }
    }

    let mut segments = Vec::new();
    let mut chains = Vec::new();
    let mut vertex_images: std::collections::HashMap<String, Vec<Vec2>> =
        std::collections::HashMap::new();
    let mut endpoint_images: Vec<(Vec3, Vec2)> = Vec::new();
    // Each boundary image carries its 3D vertex point so the boundary-side
    // canonicalization can refuse to unify two DISTINCT boundary vertices.
    let mut boundary_images: Vec<(Vec2, Vec3)> = Vec::new();
    // BOUNDARY-VERTEX ANCHOR (t427 box-corner graze). The boundary-side snap
    // below (rule 3) merges a chain endpoint onto a same-side boundary image
    // within arr_tol*100 with NO 3D check. For a CUT/section terminus that is
    // the intended near-tangent graze bridge onto a trim edge. For a BOUNDARY
    // endpoint it is a bug: two genuinely-distinct same-operand boundary
    // vertices (t427: box corner v8 at v=68.4851 vs the edge-16 split A at
    // v=68.4783, 6.8e-3 apart on the u=max domain edge, 6.8e-3 apart in 3D ≫
    // the 1e-5 weld floor) get unified, which droops edge 21's pcurve and
    // mints a phantom corner lens bounded by derived edges → a one-use cluster
    // that only strands in UNION (where the unsectioned neighbour keeps the
    // whole edge 21). Anchor a boundary endpoint to a same-side image only when
    // they are the SAME physical vertex (3D-coincident within the weld floor).
    // Hatch BREP_BOUNDARY_VERTEX_ANCHOR=0 restores the pre-fix behaviour.
    let boundary_vertex_anchor_off =
        brep_geometry::env_read::var("BREP_BOUNDARY_VERTEX_ANCHOR").as_deref() == Ok("0");
    let boundary_side = |point: Vec2| {
        let distances = [
            (point.x - u_domain[0]).abs(),
            (point.x - u_domain[1]).abs(),
            (point.y - v_domain[0]).abs(),
            (point.y - v_domain[1]).abs(),
        ];
        let index = distances
            .iter()
            .enumerate()
            .min_by(|a, b| a.1.total_cmp(b.1))
            .map(|entry| entry.0)
            .unwrap();
        (distances[index] <= arrangement_tolerance * 50.0).then_some(index)
    };

    // RIM BRIDGE (`BREP_RIM_BRIDGE`, default on, `=0` off; the imprint mints the
    // bridge): a straight section a few `tol / |tan·n|` long between two
    // rim pierces, one end on a vertex of this face's rim (within the weld)
    // and the other a distinct vertex just inside it. The far end lies far closer to the rim in the chart
    // than in space, so rule 3 below (a cut end onto a same-side boundary
    // image, no 3-D check) would fold the bridge onto the rim vertex and the
    // sections meeting it would skip it. Its ends keep their own images.
    let bridge_keys: HashSet<String> = if rim_bridge_enabled() {
        let weld = crate::tolerance::assembler_weld(1e-7);
        // The face's own boundary vertices: a bridge has one end on its rim.
        let mut rim_points = Vec::new();
        for coedge in face.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
            if let Some(edge) = solid.edges.iter().find(|edge| edge.id == coedge.edge_id) {
                for vertex_id in [edge.start_vertex_id, edge.end_vertex_id] {
                    rim_points.push(vertex_point(solid, vertex_id)?);
                }
            }
        }
        let on_rim = |point: &Vec3| rim_points.iter().any(|rim| rim.sub(*point).length() <= weld);
        piece_ids
            .iter()
            .filter_map(|piece_id| pieces_by_id.get(piece_id))
            .filter(|piece| {
                piece.start_vertex_id != piece.end_vertex_id
                    && piece.curve.degree == 1
                    && piece.curve.control_points.len() == 2
                    && match (index.vertex_points.get(&piece.start_vertex_id), index.vertex_points.get(&piece.end_vertex_id)) {
                        (Some(a), Some(b)) => {
                            let gap = a.sub(*b).length();
                            gap > weld && gap <= 1e-3 && (on_rim(a) || on_rim(b))
                        }
                        _ => false,
                    }
            })
            .flat_map(|piece| [format!("i:{}", piece.start_vertex_id), format!("i:{}", piece.end_vertex_id)])
            .collect()
    } else {
        HashSet::default()
    };
    // Vertices where two or more cut pieces of this face meet: an interior
    // junction of the section, never a boundary vertex it merely nears.
    let junction_keys: HashSet<String> = if crate::switch!("BREP_NEAR_SEAM_CLOSED_RUN", true) {
        let mut seen: HashMap<u64, usize> = HashMap::default();
        for piece in active_pieces.iter().filter_map(|piece_id| pieces_by_id.get(piece_id)) {
            if piece.start_vertex_id != piece.end_vertex_id {
                *seen.entry(piece.start_vertex_id).or_default() += 1;
                *seen.entry(piece.end_vertex_id).or_default() += 1;
            }
        }
        seen.into_iter().filter(|(_, uses)| *uses >= 2).map(|(id, _)| format!("i:{id}")).collect()
    } else {
        HashSet::default()
    };
    // A straight cylinder section can bound a planar strip narrower than the
    // image band. Preserve its endpoint when it already maps to its 3D vertex.
    let exact_cut_images = !index.opposite_cylinders.is_empty()
        && face.surface.is_affine().unwrap_or(false)
        && !index.cosurface_pairs.iter().any(|(first, _)| *first == face_key);
    let mut add_chain = |mut points: Vec<Vec2>,
                         source: ChainSource,
                         vertex_start_key: String,
                         vertex_start_point: Vec3,
                         vertex_end_key: String,
                         vertex_end_point: Vec3,
                         is_boundary: bool|
     -> Result<(), KernelRefusal> {
        let exact_cut = exact_cut_images && match &source {
            ChainSource::Cut { piece_id, .. } => pieces_by_id.get(piece_id).is_some_and(|piece| {
                piece.curve.degree == 1
                    && piece.curve.control_points.len() == 2
                    && piece.support_faces.iter().any(|support| index.opposite_cylinders.contains(support))
            }),
            ChainSource::Boundary { .. } => false,
        };
        for (at, key, point3) in [
            (0usize, vertex_start_key, vertex_start_point),
            (points.len() - 1, vertex_end_key, vertex_end_point),
        ] {
            let point = points[at];
            let at_vertex = |image: Vec2| {
                face.surface.evaluate(image.x, image.y).is_ok_and(|mapped| {
                    mapped.sub(point3).length() <= crate::tolerance::DEFAULT_MODEL
                })
            };
            let exact_endpoint = exact_cut && at_vertex(point);
            let preserves_endpoint = |image| !exact_endpoint || at_vertex(image);
            let bridged = bridge_keys.contains(&key);
            let junction = junction_keys.contains(&key);
            let images = vertex_images.entry(key).or_default();
            let canonical = images
                .iter()
                .copied()
                .find(|image| image.sub(point).length() <= snap_threshold && preserves_endpoint(*image))
                .or_else(|| {
                    endpoint_images
                        .iter()
                        .find(|(candidate3, candidate)| {
                            candidate3.sub(point3).length() <= image_band_3d
                                && candidate.sub(point).length() <= image_band
                                && preserves_endpoint(*candidate)
                        })
                        .map(|candidate| candidate.1)
                })
                .or_else(|| {
                    if bridged {
                        return None;
                    }
                    boundary_side(point).and_then(|side| {
                        boundary_images
                            .iter()
                            .find(|(candidate, candidate3)| {
                                boundary_side(*candidate) == Some(side)
                                    && candidate.sub(point).length()
                                        <= image_band
                                    // Boundary endpoints only merge to a same-side
                                    // image when 3D-coincident (same physical
                                    // vertex); cut endpoints keep the graze bridge.
                                    && (boundary_vertex_anchor_off
                                        || (!is_boundary && !junction)
                                        || candidate3.sub(point3).length() <= 1e-5)
                                    && preserves_endpoint(*candidate)
                            })
                            .map(|(candidate, _)| *candidate)
                    })
                });
            if let Some(canonical) = canonical {
                points[at] = canonical;
                images.push(canonical);
            } else {
                images.push(point);
                endpoint_images.push((point3, point));
                if is_boundary && boundary_side(point).is_some() {
                    boundary_images.push((point, point3));
                }
            }
        }
        if points.len() > 2 {
            let start = points[0];
            let end = points[points.len() - 1];
            let thin = |radius: f64| {
                let mut kept = vec![start];
                kept.extend(points[1..points.len() - 1].iter().copied().filter(|point| {
                    point.sub(start).length() > radius && point.sub(end).length() > radius
                }));
                kept.push(end);
                kept
            };
            let mut kept = thin(junction_radius);
            // SMALL RING (`BREP_FRAGMENT_SMALL_RING`): a chain that lies wholly
            // inside the junction radius of its own ends (the 0.028 pinhole on a
            // plane charted over [0, 30]², radius 0.064) loses every interior
            // point: a closed one bounds nothing and two half-circles fold onto
            // one chord, so the region they ring is never carved. When the
            // thinning would leave the chain flatter than it is (its bulge off
            // the chord, or off its vertex when closed, past ten tolerances),
            // thin it at a tenth of that bulge instead.
            let closed = start.sub(end).length() <= arrangement_tolerance;
            let chord = end.sub(start);
            let span = chord.length();
            let bulge = points
                .iter()
                .map(|point| {
                    let offset = point.sub(start);
                    if closed || span <= arrangement_tolerance {
                        offset.length()
                    } else {
                        (offset.x * chord.y - offset.y * chord.x).abs() / span
                    }
                })
                .fold(0.0, f64::max);
            // RING THIN TO SIZE (`BREP_FRAGMENT_RING_THIN_TO_SIZE`, default
            // on): the junction radius is read from the face's chart, so on
            // a cap cut from a cube 1e4 across (radius 21.2) a section circle
            // 22.19 across kept only the points of its far side: two chords
            // across its middle closed it, they crossed the inner circle's
            // chain, and the face refused ("chain 0 fragmented into an
            // incomplete run").
            // A closed chain less than twice the radius across (its bulge is
            // then its reach from its own vertex) is thinned as a small ring
            // is, at a tenth of its own size; an open one is left as it was.
            let undersized = ring_thin_to_size_enabled() && closed && bulge < 2.0 * junction_radius;
            if (kept.len() < if closed { 4 } else { 3 } || undersized) && small_ring_enabled() {
                // On a lens's face the arcs bound a strip eight resolutions
                // wide, at least one of them bulging by four.
                if bulge > arrangement_tolerance * if lens_face { 4.0 } else { 10.0 } {
                    kept = thin(bulge * 0.1);
                }
            }
            points = kept;
            // CHAIN SPACING (`BREP_FRAGMENT_CHAIN_SPACING`, default on): the
            // arrangement merges nodes within its tolerance, so a run of
            // points closer than that is not a polyline to it. A ball a hair
            // off a rod's axis meets the rod in a loop that the ball's seam
            // crosses twice 1.4e-4 apart, at its tip: the piece between the
            // crossings is sampled 1.3e-6 to 2.9e-6 apart on the rod's face (tolerance
            // 1.4e-6), the arrangement folded the tip's two sides together,
            // and the loop bounded no region; the face was kept whole and the
            // intersection refused with a non-integral genus. Only a section chain of
            // eight or more steps every one of which is shorter than three
            // tolerances is touched (a run of short steps inside a longer
            // chain, where a section grazes or turns, is left as it is); its
            // interior points within one tolerance of the point kept before
            // them, or of its end, go.
            let crowded = || {
                points.len() > 8
                    && points.windows(2).all(|pair| pair[1].sub(pair[0]).length() < 3.0 * arrangement_tolerance)
            };
            if chain_spacing_enabled() && !is_boundary && points.len() > 2 && crowded() {
                let end = points[points.len() - 1];
                let reach = arrangement_tolerance;
                let mut spaced = vec![points[0]];
                for &point in &points[1..points.len() - 1] {
                    if point.sub(spaced[spaced.len() - 1]).length() > reach && point.sub(end).length() > reach {
                        spaced.push(point);
                    }
                }
                spaced.push(end);
                points = spaced;
            }
        }
        let chain_index = chains.len();
        let chain_segments = points
            .windows(2)
            .map(|pair| (pair[0], pair[1]))
            .collect::<Vec<_>>();
        for (segment_index, pair) in points.windows(2).enumerate() {
            segments.push(Segment2 {
                a: pair[0],
                b: pair[1],
                tag: segment_tag(chain_index, segment_index),
            });
        }
        chains.push(Chain {
            source,
            count: points.len() - 1,
            start: points[0],
            end: points[points.len() - 1],
            segments: chain_segments,
        });
        Ok(())
    };

    profile.hints += profile.lap(lap_start);
    // SEAM-IMAGE LOOPS: per-loop u-control-hulls, computed once for the
    // straddling-hole gate below (does any OTHER loop span the full closed-u
    // domain — the rectangle-with-seam outer that closes the strip walls).
    let loop_hull_u: Vec<[f64; 2]> = face
        .loops
        .iter()
        .map(|loop_record| {
            let mut hull = [f64::INFINITY, f64::NEG_INFINITY];
            for coedge in &loop_record.coedges {
                for control in &coedge.pcurve.control_points {
                    if control.w.abs() <= 1e-300 {
                        continue;
                    }
                    hull[0] = hull[0].min(control.x / control.w);
                    hull[1] = hull[1].max(control.x / control.w);
                }
            }
            hull
        })
        .collect();
    // Signed area of the face's full-u-span loop (the rectangle-with-seam
    // outer), recorded as it is processed: it defines the chart's material
    // orientation, so a HOLE is any loop winding OPPOSITE to it (the absolute
    // sign is chart-dependent — mirrored charts flip both).
    let mut full_span_loop_area: Option<f64> = None;
    // Post-rebase boundary polyline segments (incl. seam-image copies), kept
    // for the sag-refinement boundary-crossing parity guard on cut chains.
    let mut boundary_segments: Vec<(Vec2, Vec2)> = Vec::new();
    // The u and v extent of the boundary chains as the arrangement places
    // them — after the seam-hop unwrap and the band re-base, before any
    // seam-image copy — which is the period window the face's material lives
    // in. See the cut-chain period lift below.
    let mut band_hull = [[f64::INFINITY, f64::NEG_INFINITY]; 2];
    // BOUNDARY-VERTEX HINTS (2026-11-02): a curved boundary chord is refined
    // where ANOTHER boundary vertex of the face lies within its length, exactly
    // as `refine_near_hints` already refines it near a cut's endpoints.
    // `sample_boundary_chain` only keeps a chord within a ten-thousandth of the
    // domain diagonal of its pcurve, and that bound cannot see a second loop:
    // the plate's top face (diagonal 222) drew its r 10.7 blend-corner arc at
    // 16 chords sagging 0.0128, while the corner vertex of the hole the earlier
    // subtracts cut sits 0.011 inside that arc. The hole loop poked through the
    // outer loop's polyline, the arrangement cut the rim at the chord crossings
    // (0.04 from the true arc, on the far side of the hole vertex), and the
    // subtract refused with four one-use rim edges and a 0.0125 vertex gap. The
    // face's own vertices are hints, so a chord that a neighbouring vertex
    // approaches within its length is drawn sixteen times finer there (sag 5e-5
    // against the 0.011 clearance). A chord's own endpoints are not hints for
    // it (every chord ends at a vertex), and a straight pcurve has no chords to
    // refine. Escape hatch `BREP_BOUNDARY_VERTEX_HINTS=0|off`.
    let boundary_vertex_hints: Vec<Vec2> = if boundary_vertex_hints_enabled() {
        let mut hints = Vec::new();
        for loop_record in &face.loops {
            for coedge in &loop_record.coedges {
                let [start, end] = coedge.pcurve.domain().or_refuse(KernelStage::Fragment, "domain")?;
                for parameter in [start, end] {
                    let point = coedge.pcurve.evaluate(parameter).or_refuse(KernelStage::Fragment, "evaluate")?;
                    hints.push(Vec2 { x: point.x, y: point.y });
                }
            }
        }
        hints
    } else {
        Vec::new()
    };
    for (loop_index, loop_record) in face.loops.iter().enumerate() {
        // SEAM-HOP UNWRAP: a loop whose pcurves are drawn IN-DOMAIN but hop
        // the seam between consecutive coedges (t91's face 675: the boundary
        // jumps u=1→0 at v≈0.967 and back at v≈0.453) is incoherent in the
        // flat chart — its cut chains mint fine and then dangle against the
        // hopping boundary, cycle extraction fails, and the face drops
        // wholesale (the trial-35 zero-fragment signature, third variant).
        // Unwrap onto the covering plane with the SAME per-coedge offsets the
        // mass integrator / tessellator / seam-band classifier use
        // (`loop_seam_offsets`); a continuous loop gets all-zero offsets and
        // is untouched (helmet-class unwrapped sources, native seam-edge
        // loops, plain faces). Composes with the band re-base above: offsets
        // normalize the boundary FIRST, after which the re-base's
        // below-cutoff boundary shifts are no-ops and only its cut-chain
        // shifts still apply. Escape hatch: BREP_LOOP_UNWRAP=0.
        let closed = face.surface.closed_directions().or_refuse(KernelStage::Fragment, "closed_directions")?;
        let offsets = if (closed.0 || closed.1)
            && brep_geometry::env_read::var("BREP_LOOP_UNWRAP").as_deref() != Ok("0")
        {
            crate::topology::loop_seam_offsets(
                &loop_record.coedges,
                closed.0,
                closed.1,
                u_domain[1] - u_domain[0],
                v_domain[1] - v_domain[0],
            ).or_refuse(KernelStage::Fragment, "csg.fragment.face_split")?
        } else {
            vec![[0.0, 0.0]; loop_record.coedges.len()]
        };
        let mut sampled: Vec<(usize, Vec<Vec2>, NurbsCurve, u64, u64)> =
            Vec::with_capacity(loop_record.coedges.len());
        for (coedge_index, coedge) in loop_record.coedges.iter().enumerate() {
            let edge = edge_for(solid, coedge.edge_id)?;
            let (start_vertex, end_vertex) = if coedge.forward {
                (edge.start_vertex_id, edge.end_vertex_id)
            } else {
                (edge.end_vertex_id, edge.start_vertex_id)
            };
            let offset = offsets
                .get(coedge_index)
                .copied()
                .unwrap_or([0.0, 0.0]);
            // Adaptive samples are not uniformly spaced in parameter. Do not
            // feed them to refine_near_hints, which assumes uniform input.
            let boundary_points = if strip_resolution.is_some() || wedge_resolution.is_some() {
                let initial = sample_chain(&coedge.pcurve)?;
                sag_refine_chain(&coedge.pcurve, initial, sampling_bound)?.0
            } else {
                // A curved boundary is drawn within a ten-thousandth of the
                // domain's diagonal of itself (`sample_boundary_chain`), so a
                // narrow face's two rims cannot cross each other.
                let initial = sample_boundary_chain(&coedge.pcurve, (diagonal * 1e-4).max(sampling_bound), 1024)?;
                if boundary_vertex_hints.is_empty() || initial.len() < 3 {
                    refine_near_hints(&initial, &coedge.pcurve, &cut_hints)?
                } else {
                    let own = [initial[0], initial[initial.len() - 1]];
                    let hints: Vec<Vec2> = cut_hints
                        .iter()
                        .copied()
                        .chain(boundary_vertex_hints.iter().copied().filter(|hint| {
                            own.iter().all(|end| hint.sub(*end).length() > arrangement_tolerance)
                        }))
                        .collect();
                    refine_near_hints(&initial, &coedge.pcurve, &hints)?
                }
            };
            let points: Vec<Vec2> = boundary_points
                    .into_iter()
                    .map(|point| {
                        rebase_point(Vec2 {
                            x: point.x + offset[0],
                            y: point.y + offset[1],
                        })
                    })
                    .collect();
            let curve = trimmed_curve(&edge.curve, edge.t0, edge.t1)?;
            let curve = if coedge.forward {
                curve
            } else {
                curve.reversed().or_refuse(KernelStage::Fragment, "reversed")?
            };
            sampled.push((coedge_index, points, curve, start_vertex, end_vertex));
        }
        // SEAM-IMAGE for a STRADDLING HOLE loop: an inner (hole) loop whose
        // unwrapped chains poke past a closed-u domain wall exists at only ONE
        // period image in the arrangement strip, so the strip's OTHER side
        // never sees it — the seam-adjacent region there keeps a boundary
        // running straight through the hole opening (t181/00000312#p7: face
        // 519's decagon hole unwraps to u∈[−0.039,0.039]; the region left of
        // the seam used the FULL seam edge 475 while the right region split at
        // the hole crossings; the hole's far-half rim edges stranded one-use
        // and an 18mm derived chord bridged the gap). Insert a duplicate of
        // the loop's chains shifted one period toward the strip's other side,
        // so BOTH walls are split by the hole and the half-hole phantom
        // regions (rejected by the cross-frame containment) carve it out.
        // STRUCTURAL GATE (all required): u-closed face; ≥2 loops; the loop's
        // unwrapped span crosses a u-wall by > junction slack; loop width ≤
        // half the period (a compact hole, never a rim/horizon); winding
        // OPPOSITE to the full-span outer loop (hole orientation relative to
        // the chart — an outer loop copy would double-cover material); and
        // some OTHER loop's control hull spans the full u-domain (the
        // seam-carrying rectangle exists). Escape hatch:
        // BREP_SEAM_IMAGE_LOOPS=0.
        let image_shift: Option<f64> = {
            let span = u_domain[1] - u_domain[0];
            let slack = arrangement_tolerance * 50.0;
            if !closed.0
                || face.loops.len() < 2
                || span <= 0.0
                || brep_geometry::env_read::var("BREP_SEAM_IMAGE_LOOPS").as_deref() == Ok("0")
            {
                None
            } else {
                let mut min_u = f64::INFINITY;
                let mut max_u = f64::NEG_INFINITY;
                let mut area = 0.0;
                let mut flat: Vec<Vec2> = sampled
                    .iter()
                    .flat_map(|(_, points, ..)| points.iter().copied())
                    .collect();
                if flat.len() < 3 {
                    flat.clear();
                }
                for (index, point) in flat.iter().enumerate() {
                    min_u = min_u.min(point.x);
                    max_u = max_u.max(point.x);
                    let next = flat[(index + 1) % flat.len()];
                    area += crate::polygon::area_term([point.x, point.y], [next.x, next.y]);
                }
                // Full-span discrimination must use the UNWRAPPED width: a
                // straddling hole's raw control hull spans the whole domain
                // (its halves are stored at both seam sides), but its
                // unwrapped chains are compact; only the true outer rectangle
                // stays period-wide after unwrapping.
                let spans_full_domain =
                    !flat.is_empty() && max_u - min_u >= span * (1.0 - 1e-6);
                if spans_full_domain && full_span_loop_area.is_none() {
                    full_span_loop_area = Some(area);
                }
                let straddles_low = min_u < u_domain[0] - slack;
                let straddles_high = max_u > u_domain[1] + slack;
                let compact = max_u - min_u <= 0.5 * span;
                let is_hole = full_span_loop_area
                    .map(|outer| !spans_full_domain && area * outer < 0.0)
                    .unwrap_or(false);
                let has_full_span_other = loop_hull_u.iter().enumerate().any(|(other, hull)| {
                    other != loop_index
                        && hull[0] <= u_domain[0] + 1e-6 * span
                        && hull[1] >= u_domain[1] - 1e-6 * span
                });
                if compact && is_hole && has_full_span_other && (straddles_low ^ straddles_high) {
                    if env_read!("BREP_DEBUG_FRAG")
                        .map(|value| value == face.id.to_string())
                        .unwrap_or(false)
                    {
                        eprintln!(
                            "  seam-image: face {} loop {loop_index} straddles u-wall (u=[{min_u:.6},{max_u:.6}]) — inserting {} period image",
                            face.id,
                            if straddles_low { "+1" } else { "-1" }
                        );
                    }
                    Some(if straddles_low { span } else { -span })
                } else {
                    None
                }
            }
        };
        for (coedge_index, points, curve, start_vertex, end_vertex) in sampled {
            let coedge = &loop_record.coedges[coedge_index];
            for point in &points {
                band_hull[0] = [band_hull[0][0].min(point.x), band_hull[0][1].max(point.x)];
                band_hull[1] = [band_hull[1][0].min(point.y), band_hull[1][1].max(point.y)];
            }
            boundary_segments.extend(points.windows(2).map(|pair| (pair[0], pair[1])));
            add_chain(
                points.clone(),
                ChainSource::Boundary {
                    coedge: coedge.clone(),
                    curve: curve.clone(),
                },
                format!("b:{operand}:{start_vertex}"),
                vertex_point(solid, start_vertex)?,
                format!("b:{operand}:{end_vertex}"),
                vertex_point(solid, end_vertex)?,
                true,
            )?;
            if let Some(shift) = image_shift {
                let shifted: Vec<Vec2> = points
                    .iter()
                    .map(|point| Vec2 {
                        x: point.x + shift,
                        y: point.y,
                    })
                    .collect();
                boundary_segments
                    .extend(shifted.windows(2).map(|pair| (pair[0], pair[1])));
                add_chain(
                    shifted,
                    ChainSource::Boundary {
                        coedge: coedge.clone(),
                        curve,
                    },
                    format!("b:{operand}:{start_vertex}"),
                    vertex_point(solid, start_vertex)?,
                    format!("b:{operand}:{end_vertex}"),
                    vertex_point(solid, end_vertex)?,
                    true,
                )?;
            }
        }
    }
    // CUT-CHAIN CLAMP BOUND: on a CLOSED direction the face's boundary band may
    // legitimately extend past the surface domain — a seam-straddling face is
    // arranged in UNWRAPPED coordinates (helmet Face_15's boundary chains run
    // u∈[-0.178, 0.295] on a [0,1]-domain surface). Clamping a cut pcurve to
    // the surface domain there tears it off the band: the branch-preserved
    // truncation bridge collapsed to a count=1 sliver hugging u=0 and the face
    // never split. Widen the clamp bound to domain ∪ trim-pcurve control hulls
    // (the hulls bound the boundary chains); a cut already inside the domain is
    // untouched, and OPEN directions keep the plain domain clamp. Escape hatch
    // BREP_FRAG_ENV_CLAMP=0.
    let (clamp_u, clamp_v) = {
        let mut clamp_u = u_domain;
        let mut clamp_v = v_domain;
        let (closed_u, closed_v) = face.surface.closed_directions().or_refuse(KernelStage::Fragment, "closed_directions")?;
        // NOTE (2026-09-16): this hatch's ONLY tamper guard,
        // `csg/fragment/tests.rs::seam_band_cut_chain_splits_periodic_face`, went
        // INERT when the march-window lift landed — that test now passes with this
        // hatch off, so nothing tamper-verifies this mechanism any more. Not that it
        // is untested: no other test NAMES this hatch.
        if (closed_u || closed_v) && brep_geometry::env_read::var("BREP_FRAG_ENV_CLAMP").as_deref() != Ok("0") {
            for loop_record in &face.loops {
                for coedge in &loop_record.coedges {
                    for point in &coedge.pcurve.control_points {
                        if point.w.abs() <= 1e-300 {
                            continue;
                        }
                        if closed_u {
                            clamp_u[0] = clamp_u[0].min(point.x / point.w);
                            clamp_u[1] = clamp_u[1].max(point.x / point.w);
                        }
                        if closed_v {
                            clamp_v[0] = clamp_v[0].min(point.y / point.w);
                            clamp_v[1] = clamp_v[1].max(point.y / point.w);
                        }
                    }
                }
            }
        }
        (clamp_u, clamp_v)
    };
    profile.boundary += profile.lap(lap_start);
    for piece_id in active_pieces {
        let piece = pieces_by_id[&piece_id];
        let pcurve = pcurve_for(piece, face_key)?.clone();
        // SAG-BOUNDED CUT-CHAIN FIDELITY (t70 split-set asynchrony class).
        // `sample_chain`'s uniform sampling is knot-driven, so the SAME
        // imprint piece gets a 16-segment polyline on one support face and a
        // 92-segment one on the other (the counts follow each face's pcurve
        // knot structure, not the curvature). A coarse chord can then sag
        // MILLIMETRE-scale away from the true pcurve and invade a trim
        // region the true curve clears — t70: piece 55's chord on face
        // 1:405 sagged ~3e-3 into a hole corner the true pcurve misses by
        // 1.3e-3, so the arrangement carved phantom micro-junctions on that
        // face only, the two owners' split sets diverged (whole Imprint
        // edge vs a 4-piece Derived chain of the same locus), and every op
        // failed with one-use edges. Refining every cut chain until its
        // chords hug the true pcurve within the arrangement's own tolerance
        // makes both owners' polylines faithful to the ONE shared curve, so
        // their junction sets agree structurally (no proximity decisions
        // anywhere). Escape hatch: BREP_CHAIN_SAG_REFINE=0.
        let (mut points, original_flags) = sag_refine_chain(
            &pcurve,
            sample_chain(&pcurve)?,
            sampling_bound,
        )?;
        for point in &mut points {
            if point.x < clamp_u[0] {
                point.x = clamp_u[0] + arrangement_tolerance * 10.0;
            } else if point.x > clamp_u[1] {
                point.x = clamp_u[1] - arrangement_tolerance * 10.0;
            }
            if point.y < clamp_v[0] {
                point.y = clamp_v[0] + arrangement_tolerance * 10.0;
            } else if point.y > clamp_v[1] {
                point.y = clamp_v[1] - arrangement_tolerance * 10.0;
            }
        }
        let snap_endpoint_to_domain = |point: Vec2| {
            let candidates = [
                (
                    (point.x - u_domain[0]).abs(),
                    Vec2 {
                        x: u_domain[0],
                        y: point.y,
                    },
                ),
                (
                    (point.x - u_domain[1]).abs(),
                    Vec2 {
                        x: u_domain[1],
                        y: point.y,
                    },
                ),
                (
                    (point.y - v_domain[0]).abs(),
                    Vec2 {
                        x: point.x,
                        y: v_domain[0],
                    },
                ),
                (
                    (point.y - v_domain[1]).abs(),
                    Vec2 {
                        x: point.x,
                        y: v_domain[1],
                    },
                ),
            ];
            let nearest = candidates
                .into_iter()
                .min_by(|first, second| first.0.total_cmp(&second.0))
                .unwrap();
            if nearest.0 <= arrangement_tolerance * 50.0 {
                nearest.1
            } else {
                point
            }
        };
        let last = points.len() - 1;
        // A rim bridge's ends keep their own place (see RIM BRIDGE above): the
        // end inside the face is a distinct vertex a chart hair from the edge.
        // A cut's end at a vertex INSIDE the face a few 1e-5 of the period
        // from the seam (another body's seam vertex on a section that runs
        // along this face's seam) is inside the snap band, and snapping it
        // onto the domain edge moved that vertex to the seam: the section's
        // short piece then closed into a whole ring and the face never split.
        // With `BREP_NEAR_SEAM_CLOSED_RUN` an end snaps across a closed
        // direction (onto the seam) only when the edge's image is at least as
        // near the piece's own vertex as its place is. The end's own vertex is
        // the piece's vertex nearest its image (the piece's vertex order need
        // not follow its pcurve). A snap onto an OPEN domain edge is a rim, not
        // a seam, and always snaps: an offset's intersection vertex a few 1e-6
        // inside a quarter cylinder's rim is that rim's vertex, and keeping it
        // in place stranded the section's piece one-use beside the rim.
        let closed_axes = face.surface.closed_directions().unwrap_or((false, false));
        let keeps_vertex = |snapped: Vec2, original: Vec2, _vertex_id: u64| -> bool {
            let onto_seam = (closed_axes.0 && snapped.x != original.x) || (closed_axes.1 && snapped.y != original.y);
            if !crate::switch!("BREP_NEAR_SEAM_CLOSED_RUN", true) || !onto_seam {
                return true;
            }
            let (Ok(at), Ok(moved)) = (face.surface.evaluate(original.x, original.y), face.surface.evaluate(snapped.x, snapped.y)) else {
                return true;
            };
            let own = [piece.start_vertex_id, piece.end_vertex_id]
                .iter()
                .filter_map(|id| index.vertex_points.get(id))
                .min_by(|a, b| a.sub(at).length().total_cmp(&b.sub(at).length()));
            let keep = own.is_none_or(|vertex| moved.sub(*vertex).length() <= at.sub(*vertex).length());
            keep
        };
        // `BREP_FRAGMENT_EXACT_END_STAYS` (default on, `=0` restores): on a plane, a straight
        // cut's end is an exact vertex, not a marched end's slack. One that its
        // own vertex places a resolvable distance off the domain edge (more
        // than eight identity bands in model space) stays where it is: a box
        // turned a few 1e-6 rad has a corner edge piercing the other's face
        // 4e-6 inside its edge, and snapping that end onto the edge put the
        // vertex where the solid has none while its mates kept the true one.
        // A face read as one surface with a face of the other operand keeps the
        // snap: its pair's slivers are below resolution and its vertices are
        // read at the pair's band, not placed exactly.
        let straight_on_plane = exact_end_stays_on()
            && !index.cosurface_pairs.iter().any(|(first, _)| *first == face_key)
            && face.surface.is_affine().unwrap_or(false)
            && piece.curve.degree == 1
            && piece.curve.control_points.len() == 2;
        let exact_end_off_edge = |snapped: Vec2, original: Vec2, vertex_id: u64| -> bool {
            if !straight_on_plane || (snapped.x == original.x && snapped.y == original.y) {
                return false;
            }
            let (Some(vertex), Ok(moved)) = (index.vertex_points.get(&vertex_id), face.surface.evaluate(snapped.x, snapped.y)) else {
                return false;
            };
            let identity = crate::classification::surface_uv_band(&face.surface, original.x, original.y, 1e-7);
            let off = original.sub(snapped).length();
            off > identity * 8.0 && moved.sub(*vertex).length() > 8e-7
        };
        if !bridge_keys.contains(&format!("i:{}", piece.start_vertex_id)) {
            let snapped = snap_endpoint_to_domain(points[0]);
            if keeps_vertex(snapped, points[0], piece.start_vertex_id)
                && !exact_end_off_edge(snapped, points[0], piece.start_vertex_id)
            {
                points[0] = snapped;
            }
        }
        if !bridge_keys.contains(&format!("i:{}", piece.end_vertex_id)) {
            let snapped = snap_endpoint_to_domain(points[last]);
            if keeps_vertex(snapped, points[last], piece.end_vertex_id)
                && !exact_end_off_edge(snapped, points[last], piece.end_vertex_id)
            {
                points[last] = snapped;
            }
        }
        for point in &mut points {
            *point = rebase_point(*point);
        }
        // CUT-CHAIN PERIOD LIFT. A section's pcurve on a closed carrier is
        // drawn on the carrier's own period, but the boundary chains above can
        // sit a period away from it: an imported face whose seam edge is not
        // at the carrier's parameter origin carries rims split AT that origin,
        // so its loop hops the branch cut between coedges and the seam-hop
        // unwrap lays it out over [seam, seam + period] (the 2026-09-14 gear:
        // cone and fillet torus with seam edges at u = 1/2, boundary chains on
        // u ∈ [0.5, 1.5], section arcs on [0, 0.5] and [0.5, 1]). The arc a
        // period off never meets the band, the section never closes across the
        // face, the face stays one fragment and is kept or dropped whole — one
        // rim and the section ring then strand one-use. Every piece the imprint
        // attaches to a face has its midpoint inside that face's trim, so the
        // chain's image whose middle lies inside the band is the one the
        // arrangement must see; a whole-period shift is exact on a periodic
        // carrier. The chain is lifted only when its middle is OUTSIDE the band
        // and exactly one period image puts it inside, so a chain already
        // coherent with its band — every native face, every re-based band —
        // is untouched. The pcurve keeps the carrier's own period (the lift is
        // an arrangement coordinate, recorded on the chain for the partial-run
        // rescue). A lifted chain that still crosses a wall of the band crosses
        // the face's seam edge unsplit, and the face refuses by name. Escape
        // hatch `BREP_CUT_PERIOD_LIFT=0`.
        let mut lift = Vec2 { x: 0.0, y: 0.0 };
        if brep_geometry::env_read::var("BREP_CUT_PERIOD_LIFT").as_deref() != Ok("0") {
            let closed = face.surface.closed_directions().or_refuse(KernelStage::Fragment, "closed_directions")?;
            for axis in 0..2 {
                let (is_closed, domain) = if axis == 0 { (closed.0, u_domain) } else { (closed.1, v_domain) };
                let [low, high] = band_hull[axis];
                let span = domain[1] - domain[0];
                if !is_closed || !(span > 0.0) || !(low < domain[0] || high > domain[1]) {
                    continue;
                }
                let coordinate = |point: &Vec2| if axis == 0 { point.x } else { point.y };
                let middle = coordinate(&points[points.len() / 2]);
                let inside = |value: f64| value > low && value < high;
                if inside(middle) {
                    continue;
                }
                let images: Vec<f64> = [-2.0, -1.0, 1.0, 2.0]
                    .into_iter()
                    .map(|periods| periods * span)
                    .filter(|shift| inside(middle + shift))
                    .collect();
                let [shift] = images[..] else {
                    continue;
                };
                let slack = arrangement_tolerance * 50.0;
                let (reach_low, reach_high) = points.iter().map(coordinate).fold(
                    (f64::INFINITY, f64::NEG_INFINITY),
                    |(lo, hi), value| (lo.min(value), hi.max(value)),
                );
                if reach_low + shift < low - slack || reach_high + shift > high + slack {
                    let [first, second] = piece.support_faces;
                    return Err(KernelRefusal::internal(
                        KernelStage::Fragment,
                        "fragment.face_split",
                        format!(
                            "fragment_face: section piece {piece_id} of faces {}:{} x {}:{} crosses \
                             the seam wall of face {}:{}'s unwrapped band ({} in [{low:.9}, {high:.9}], \
                             the section's period image [{:.9}, {:.9}]) without a vertex there",
                            first.operand,
                            first.face_id,
                            second.operand,
                            second.face_id,
                            operand,
                            face.id,
                            if axis == 0 { "u" } else { "v" },
                            reach_low + shift,
                            reach_high + shift,
                        ),
                    ));
                }
                for point in &mut points {
                    if axis == 0 {
                        point.x += shift;
                    } else {
                        point.y += shift;
                    }
                }
                if axis == 0 {
                    lift.x = shift;
                } else {
                    lift.y = shift;
                }
                if env_read!("BREP_DEBUG_FRAG")
                    .map(|value| value == face.id.to_string())
                    .unwrap_or(false)
                {
                    eprintln!(
                        "  period lift: face {} cut p{piece_id} {} {shift:+} into the band [{low:.6},{high:.6}]",
                        face.id,
                        if axis == 0 { "u" } else { "v" }
                    );
                }
            }
        }
        // Guard runs on the FINAL (clamped/snapped/rebased) coordinates — the
        // same frame the boundary chains were sampled into — so crossing
        // parity is measured exactly where the arrangement would see it.
        points = enforce_boundary_crossing_parity(
            points,
            &original_flags,
            &boundary_segments,
            arrangement_tolerance,
            env_read!("BREP_DEBUG_FRAG")
                .map(|value| value == face.id.to_string())
                .unwrap_or(false),
            face.id,
        );
        let start_point = index
            .vertex_points
            .get(&piece.start_vertex_id)
            .copied()
            .ok_or_else(|| KernelRefusal::internal(KernelStage::Fragment, "fragment.face_split", "fragment_face: missing imprint start vertex"))?;
        let end_point = index
            .vertex_points
            .get(&piece.end_vertex_id)
            .copied()
            .ok_or_else(|| KernelRefusal::internal(KernelStage::Fragment, "fragment.face_split", "fragment_face: missing imprint end vertex"))?;
        add_chain(
            points,
            ChainSource::Cut {
                piece_id,
                pcurve,
                lift,
                curve: trimmed_curve(&piece.curve, piece.t0, piece.t1)?,
                shared_ring: piece.shared_edge.filter(|_| {
                    piece
                        .curve
                        .evaluate(piece.t0)
                        .ok()
                        .zip(piece.curve.evaluate(piece.t1).ok())
                        .is_some_and(|(a, b)| a.sub(b).length() <= 1e-6)
                }),
            },
            format!("i:{}", piece.start_vertex_id),
            start_point,
            format!("i:{}", piece.end_vertex_id),
            end_point,
            false,
        )?;
    }
    drop(add_chain);

    // POLE-GAP BRIDGE (single-loop periodic cap; corpus fixture 25 cube-pierce).
    // A face closed in one parameter direction can carry a DEGENERATE pole
    // iso-line — a whole domain-edge row of one parameter collapsing to a
    // single 3D point (the dome apex v2 at v=0 here). The imported trim
    // represents the pole with a partial arc plus a degenerate self-edge that
    // stop SHORT of the opposite seam foot, so the outer boundary is OPEN in
    // the flat UV chart at the pole: the two seam feet sit a FRACTION of a
    // period apart (never a whole period), so no covering-strip period-image
    // can ever join them — this case is structurally outside the seam-image
    // loops machinery above. When a section cut then splits the cap,
    // `arrange_segments` closes only the lens region that avoids the pole and
    // DROPS the seam-and-pole-spanning outside region: the cap fragments to 1
    // not 2, its section + outer-rim edges strand one-use (union/subtract fail
    // `S=1 genus=1`), while intersect keeps the lens and succeeds. Close the
    // boundary in-chart: pair the two dangling (odd-incidence) boundary
    // endpoints that are UV images of the SAME solid vertex (structural
    // identity via `vertex_images`, never proximity clustering), VERIFY the
    // straight UV connector between them is degenerate (every sample collapses
    // to one 3D point — a genuine pole, not a real seam that would cross
    // material), and add a bridge chain that REUSES an existing degenerate
    // pole edge as its source. The reused edge is 3D-zero-length, so the
    // minted coedge is s==e and exempt from the two-use rule — no new edge is
    // introduced (the zero-regression reuse pattern), and the outside fragment
    // reproduces the original cap loop's own pole/seam structure. A
    // cleanly-closing boundary has no odd node and is byte-identical untouched;
    // a genuine (non-degenerate) seam gap fails the degeneracy check and is
    // left alone (the safe direction). Escape hatch: BREP_POLE_GAP_BRIDGE=0.
    let pole_gap_closed = face.surface.closed_directions().or_refuse(KernelStage::Fragment, "closed_directions")?;
    if (pole_gap_closed.0 || pole_gap_closed.1)
        && brep_geometry::env_read::var("BREP_POLE_GAP_BRIDGE").as_deref() != Ok("0")
    {
        // A degenerate pole iso-line only exists on a surface closed in the
        // seam direction; a non-periodic face never reaches this block and is
        // byte-identical untouched.
        //
        // `add_chain` canonicalizes shared endpoints to a bit-identical `Vec2`,
        // so a TIGHT epsilon groups exactly the coincident nodes and never
        // over-merges two distinct nearby vertices (which would corrupt the
        // incidence parity on a small face).
        let node_tol = arrangement_tolerance * 10.0;
        // Incidence over BOUNDARY chain endpoints only — the pole gap is a
        // property of the trim boundary, and cut chains anchor to it elsewhere.
        let mut nodes: Vec<(Vec2, usize)> = Vec::new();
        for chain in &chains {
            if !matches!(chain.source, ChainSource::Boundary { .. }) {
                continue;
            }
            for point in [chain.start, chain.end] {
                if let Some(entry) = nodes.iter_mut().find(|(q, _)| q.sub(point).length() <= node_tol)
                {
                    entry.1 += 1;
                } else {
                    nodes.push((point, 1));
                }
            }
        }
        // Odd incidence => the boundary is UV-open at that endpoint.
        let odd: Vec<Vec2> = nodes
            .iter()
            .filter(|(_, count)| count % 2 == 1)
            .map(|(point, _)| *point)
            .collect();
        // Each odd node's owning solid vertex: the canonical image lists in
        // `vertex_images` are keyed "b:{operand}:{vertex_id}".
        let vertex_of = |point: Vec2| -> Option<u64> {
            vertex_images.iter().find_map(|(key, images)| {
                images
                    .iter()
                    .any(|image| image.sub(point).length() <= node_tol)
                    .then(|| key.rsplit(':').next().and_then(|id| id.parse::<u64>().ok()))
                    .flatten()
            })
        };
        let mut by_vertex: HashMap<u64, Vec<Vec2>> = HashMap::default();
        for point in &odd {
            if let Some(vertex_id) = vertex_of(*point) {
                by_vertex.entry(vertex_id).or_default().push(*point);
            }
        }
        // Forward-evaluate only (the projector is a poisoned oracle; evaluate
        // is exact). A degenerate 3D curve collapses to a point over its span.
        let curve_degenerate = |curve: &NurbsCurve| -> bool {
            let Ok(domain) = curve.domain() else {
                return false;
            };
            let Ok(base) = curve.evaluate(domain[0]) else {
                return false;
            };
            [0.5, 1.0].iter().all(|fraction| {
                curve
                    .evaluate(domain[0] + (domain[1] - domain[0]) * fraction)
                    .map(|point| point.sub(base).length() <= 1e-5)
                    .unwrap_or(false)
            })
        };
        for (vertex_id, images) in by_vertex {
            // A pole slit unclosed in exactly one place has EXACTLY two dangling
            // images of its apex vertex; anything else is not this class.
            if images.len() != 2 {
                continue;
            }
            let (a, b) = (images[0], images[1]);
            // The straight UV connector must be a degenerate iso-line: every
            // sample collapses to one 3D point. This is the gate that keeps a
            // real seam (whose connector crosses material) from being bridged.
            let mut base: Option<Vec3> = None;
            let mut degenerate = true;
            for step in 0..=8 {
                let fraction = step as f64 / 8.0;
                let uv = a.add(b.sub(a).scale(fraction));
                match face.surface.evaluate(uv.x, uv.y) {
                    Ok(point) => match base {
                        None => base = Some(point),
                        Some(reference) => {
                            if point.sub(reference).length() > 1e-5 {
                                degenerate = false;
                                break;
                            }
                        }
                    },
                    Err(_) => {
                        degenerate = false;
                        break;
                    }
                }
            }
            if !degenerate {
                continue;
            }
            // Reuse an existing degenerate pole edge's source (its 3D curve is a
            // point, so the minted coedge is s==e and validation-exempt).
            let Some(source) = chains.iter().find_map(|chain| match &chain.source {
                ChainSource::Boundary { coedge, curve }
                    if chain.start.sub(chain.end).length() <= node_tol
                        && chain.count <= 1
                        && (chain.start.sub(a).length() <= node_tol
                            || chain.start.sub(b).length() <= node_tol)
                        && curve_degenerate(curve) =>
                {
                    Some(ChainSource::Boundary {
                        coedge: coedge.clone(),
                        curve: curve.clone(),
                    })
                }
                _ => None,
            }) else {
                continue;
            };
            let chain_index = chains.len();
            segments.push(Segment2 {
                a,
                b,
                tag: segment_tag(chain_index, 0),
            });
            chains.push(Chain {
                source,
                count: 1,
                start: a,
                end: b,
                segments: vec![(a, b)],
            });
            boundary_segments.push((a, b));
            if env_read!("BREP_DEBUG_FRAG")
                .map(|value| value == face.id.to_string())
                .unwrap_or(false)
            {
                eprintln!(
                    "  pole-gap bridge: face {} vertex {vertex_id} joins \
                     ({:.6},{:.6})->({:.6},{:.6}) along a degenerate iso-line",
                    face.id, a.x, a.y, b.x, b.y
                );
            }
        }
    }

    // A cut chain that coincides with a boundary chain cannot split the
    // interior — the face's own edge already bounds it there. Worse, the
    // duplicate overlapping segments corrupt arrangement cycle extraction
    // and silently swallow every region that touches the overlap (seen when
    // endpoint polishing snaps a face/face intersection line onto a
    // near-coincident boundary edge of the same face). Drop such cuts
    // before arranging.
    let coincidence_tolerance = arrangement_tolerance * 50.0;
    let point_segment_distance = |point: Vec2, a: Vec2, b: Vec2| -> f64 {
        let segment = b.sub(a);
        let length_squared = segment.dot(segment);
        if length_squared <= 1e-30 {
            return point.sub(a).length();
        }
        let parameter = (point.sub(a).dot(segment) / length_squared).clamp(0.0, 1.0);
        point.sub(a.add(segment.scale(parameter))).length()
    };
    let near_chain = |point: Vec2, chain: &Chain, tolerance: f64| {
        chain
            .segments
            .iter()
            .any(|(a, b)| point_segment_distance(point, *a, *b) <= tolerance)
    };
    // A cut coincides with a boundary only if its INTERIOR follows the same
    // path, not merely its endpoints. A single-segment straight cut whose two
    // endpoints happen to land on a CURVED boundary edge's endpoints (a
    // cap∩cap intersection chord spanning a curved rim arc — the missing
    // cone-cap split behind the curved-primitive open-edge booleans) shares
    // only its endpoints and cuts clean across the interior; dropping it as a
    // duplicate loses the region it carves. So also require the segment
    // MIDPOINTS to lie near the boundary. The midpoint test runs at a looser
    // threshold than the endpoint match: a genuinely-coincident curved cut's
    // polyline midpoints carry their own chord sag (order 1× tolerance), which
    // must still count as near, while a chord spanning a curved arc departs by
    // the arc's sagitta (orders of magnitude larger) and is correctly kept. On
    // the box path both edges are straight, so two shared endpoints force the
    // midpoint onto the boundary and the drop is unchanged.
    let midpoint_tolerance = coincidence_tolerance * 8.0;
    // CORNER-CHORD VETO. The endpoint match above admits a cut whose endpoint
    // sits up to `coincidence_tolerance` (50x arr_tol) from the boundary
    // chain's endpoint. When a section threads through a MODEL CORNER where two
    // boundary edges (legs) meet at a shared vertex, the section arm on the
    // sliver face between them is the HYPOTENUSE of a tiny right triangle whose
    // short leg can be well under that slack (t634: the torus crosses a 3-face
    // corner of 00000327; on the sliver face the arm's start is 31x arr_tol
    // from the matched leg's start, and the hypotenuse midpoint is ~15x arr_tol
    // off the leg — both under the 50x/400x tolerances). The old test dropped
    // that arm as a "duplicate" of one leg, so the tiny corner region was never
    // carved on the sliver face while the mate operand kept the arm -> the
    // shared section edge went one-use (invalid genus). A genuine corner chord
    // is distinguishable STRUCTURALLY, not by tolerance: its endpoint coincides
    // (at NODE scale = the arrangement's own find_node snap) with a real,
    // DISTINCT boundary vertex — proof it terminates at a 0-cell of its own,
    // spanning two legs, rather than retracing this one edge. A true retrace
    // (box duplicate, cap-rim chord) has endpoints AT the matched chain's ends
    // (gap ~0), so the veto never triggers for it. Hatch restores the old drop.
    profile.cuts += profile.lap(lap_start);
    let corner_veto_enabled = brep_geometry::env_read::var("BREP_DUP_DROP_CORNER_VETO")
        .map(|value| value != "0")
        .unwrap_or(true);
    let node_tolerance = arrangement_tolerance;
    let terminates_at_distinct_boundary_vertex = |cut_end: Vec2, matched_end: Vec2| -> bool {
        cut_end.sub(matched_end).length() > node_tolerance
            && chains.iter().any(|other| {
                matches!(other.source, ChainSource::Boundary { .. })
                    && (other.start.sub(cut_end).length() <= node_tolerance
                        || other.end.sub(cut_end).length() <= node_tolerance)
            })
    };
    let debug_drop = env_read!("BREP_DEBUG_FRAG")
        .map(|value| value == face.id.to_string())
        .unwrap_or(false);
    // MICRO-BOUNDARY SKIP (t316). A boundary chain SHORTER than the coincidence
    // tolerance cannot serve as a duplication reference: its two endpoints are
    // indistinguishable at this tolerance, so the orientation-agnostic endpoint
    // match collapses and a cut that merely touches ONE of its ends spuriously
    // "matches" BOTH. That wrongly drops a junction-bridge micro-cut spanning a
    // weld-scale vertex cluster (t316: cut p38, the ~0.004mm bridge from a
    // section terminus C to the plate-rim node C', gets dropped against e99 — a
    // ~0.008mm rim segment shorter than the 0.07mm coincidence tolerance —
    // stranding the whole b-poke bottom-cap sliver one-use). The genuine target
    // (the tangent-wall cap section, coincident with a full-length box edge ≫
    // tolerance) is untouched. Independent of the corner-chord veto below: this
    // guard disqualifies a sub-tolerance BOUNDARY as a reference, that one spares
    // a corner-spanning CUT. Hatch `BREP_DUP_CUT_MICRO_BOUNDARY=0` restores the
    // old, length-agnostic reference test.
    let micro_boundary_skip = brep_geometry::env_read::var("BREP_DUP_CUT_MICRO_BOUNDARY").as_deref() != Ok("0");
    let boundary_extent = |boundary: &Chain| -> f64 {
        boundary
            .segments
            .iter()
            .map(|(a, b)| b.sub(*a).length())
            .sum()
    };
    // POLE-COLLAPSED ENDS. A pole is a whole row of the chart at one 3D
    // point, so two chain ends on its degenerate boundary chain are one point
    // however far apart their u reads, and near the pole a chart distance says
    // nothing about the 3D one. The revolve_pole union's G2 end cap (a 93 deg
    // sector with its apex on the axis) is cut by the wedge's two side planes
    // along its own radius edges: the sections are those edges' sub-arcs to
    // 1e-15, ending 3.2e-6 short of the apex. Their pcurves follow u = 1 and
    // u = 0 and then swing to one u = 0.443 at the pole; evaluated on the cap
    // a chain stands 7.4e-4 off its radius at v = 0.99976. The endpoint test
    // read a gap of 0.557 and kept both cuts, and the arrangement carved two
    // slivers, each bounded by a radius edge and its own weld copy. One was
    // kept in the union and the coplanar merge refused its genus; the
    // intersection refused with one-use edges. So when a chain end and a
    // boundary end both lie on one degenerate boundary chain they coincide,
    // and the cut is held to the boundary in 3D, section curve against edge
    // curve, within the coincidence tolerance carried along the boundary by
    // its own stretch (3D length over chart length). Escape hatch
    // `BREP_DUP_DROP_POLE=0`.
    let pole_ends = brep_geometry::env_read::var("BREP_DUP_DROP_POLE").as_deref() != Ok("0");
    let degenerate_chains: Vec<usize> = chains
        .iter()
        .enumerate()
        .filter(|(_, chain)| match &chain.source {
            ChainSource::Boundary { coedge, .. } => solid
                .edges
                .iter()
                .any(|edge| edge.id == coedge.edge_id && edge.degenerate),
            ChainSource::Cut { .. } => false,
        })
        .map(|(index, _)| index)
        .collect();
    let on_one_pole = |a: Vec2, b: Vec2| -> bool {
        degenerate_chains.iter().any(|&pole| {
            near_chain(a, &chains[pole], coincidence_tolerance)
                && near_chain(b, &chains[pole], coincidence_tolerance)
        })
    };
    let coincident_in_space = |cut: &Chain, boundary: &Chain, weld_scale: bool| -> bool {
        let ChainSource::Boundary { curve, coedge } = &boundary.source else {
            return false;
        };
        let ChainSource::Cut { curve: section, piece_id, .. } = &cut.source else {
            return false;
        };
        let Ok([start, end]) = section.domain() else {
            return false;
        };
        let mut chart_length = 0.0;
        let mut space_length = 0.0;
        for (a, b) in &boundary.segments {
            let (Ok(pa), Ok(pb)) = (face.surface.evaluate(a.x, a.y), face.surface.evaluate(b.x, b.y)) else {
                return false;
            };
            chart_length += b.sub(*a).length();
            space_length += pb.sub(pa).length();
        }
        if chart_length <= 0.0 || space_length <= 0.0 {
            return false;
        }
        let copy_boundary = index.pieces_by_id.get(piece_id).is_some_and(|piece| {
            boundary_has_cosurface_partner(solid, face_key, coedge.edge_id, piece, index)
                || (cosurface_corner_copy_on()
                    && boundary_is_cosurface_corner(solid, face_key, coedge.edge_id, piece, index))
        });
        let bound = if weld_scale {
            if copy_boundary { crate::tolerance::WELD_FLOOR } else { 1e-7 }
        } else {
            coincidence_tolerance * space_length / chart_length
        };
        let stations = cut.segments.len().max(16);
        (0..=stations).all(|index| {
            section
                .evaluate(start + (end - start) * index as f64 / stations as f64)
                .ok()
                .and_then(|at| crate::project_point_to_curve(curve, at).ok())
                .is_some_and(|projection| projection.distance <= bound)
        })
    };
    // [`coincident_in_space`] at the weld band, and the reverse: every station
    // of the boundary's curve lies within the same band of the cut's, so the
    // two are one curve, not a cut that merely stays near part of the boundary.
    // Only where the boundary has the other operand's coincident copy beside it
    // (the weld band's own condition).
    let follows_copy_both_ways = |cut: &Chain, boundary: &Chain| -> bool {
        let (ChainSource::Boundary { curve, coedge }, ChainSource::Cut { curve: section, piece_id, .. }) = (&boundary.source, &cut.source) else {
            return false;
        };
        let copy = index.pieces_by_id.get(piece_id).is_some_and(|piece| {
            boundary_has_cosurface_partner(solid, face_key, coedge.edge_id, piece, index)
        });
        if !copy || !coincident_in_space(cut, boundary, true) {
            return false;
        }
        let Ok([start, end]) = curve.domain() else {
            return false;
        };
        let stations = boundary.segments.len().max(16);
        let mut distances = Vec::with_capacity(stations + 1);
        for station in 0..=stations {
            let Some(distance) = curve
                .evaluate(start + (end - start) * station as f64 / stations as f64)
                .ok()
                .and_then(|at| crate::project_point_to_curve(section, at).ok())
                .map(|projection| projection.distance)
            else {
                return false;
            };
            if distance > crate::tolerance::WELD_FLOOR {
                return false;
            }
            distances.push(distance);
        }
        // A copy offset to one side all along (two coaxial rims a weld floor
        // apart) bounds a real strip, however thin: it is a cut. The rim again
        // turned or moved by round-off crosses it, coming to it inside: there
        // the nearest station reads well under the farthest.
        let interior = &distances[stations / 20 + 1..stations - stations / 20];
        let (nearest, farthest) = interior
            .iter()
            .fold((f64::INFINITY, 0.0f64), |(low, high), &distance| (low.min(distance), high.max(distance)));
        farthest <= 1e-7 || nearest <= 0.1 * farthest
    };
    let mut dropped_chains = HashSet::default();
    for (index, chain) in chains.iter().enumerate() {
        if !matches!(chain.source, ChainSource::Cut { .. }) {
            continue;
        }
        let mut matched_boundary: Option<usize> = None;
        for (boundary_index, boundary) in chains.iter().enumerate() {
            if !matches!(boundary.source, ChainSource::Boundary { .. }) {
                continue;
            }
            // t316: a sub-tolerance micro-boundary cannot be a duplication
            // reference — its endpoints collapse at this tolerance, so a cut that
            // merely touches one end spuriously matches both. Skip it as a
            // candidate (never selectable as `matched_boundary`).
            if micro_boundary_skip && boundary_extent(boundary) <= coincidence_tolerance {
                continue;
            }
            let forward = boundary.start.sub(chain.start).length() <= coincidence_tolerance
                && boundary.end.sub(chain.end).length() <= coincidence_tolerance;
            let reversed = boundary.start.sub(chain.end).length() <= coincidence_tolerance
                && boundary.end.sub(chain.start).length() <= coincidence_tolerance;
            let same_end = |a: Vec2, b: Vec2| a.sub(b).length() <= coincidence_tolerance || on_one_pole(a, b);
            let (forward, reversed, at_pole) = if forward || reversed || !pole_ends || degenerate_chains.is_empty() {
                (forward, reversed, false)
            } else {
                let forward = same_end(boundary.start, chain.start) && same_end(boundary.end, chain.end);
                let reversed = same_end(boundary.start, chain.end) && same_end(boundary.end, chain.start);
                (forward, reversed, true)
            };
            if !(forward || reversed) {
                continue;
            }
            let interior_coincident = if at_pole {
                coincident_in_space(chain, boundary, false)
            } else {
                chain.segments.iter().all(|(a, b)| {
                    near_chain(*a, boundary, coincidence_tolerance)
                        && near_chain(*b, boundary, coincidence_tolerance)
                        && near_chain(a.add(*b).scale(0.5), boundary, midpoint_tolerance)
                })
            };
            // DUPLICATE CUT BY SPACE (`BREP_DUP_CUT_SPACE_NOMINATION`, default
            // on, `=0` restores): a cut whose ends match the boundary's and that follows it in
            // model space at every station ([`coincident_in_space`] at the weld
            // band, both ways: the boundary's stations lie on the cut too, and
            // only along a boundary with the other operand's coincident copy
            // beside it, and only a copy that comes to the boundary inside, not
            // one offset to one side all along) is nominated even where the
            // chart test above misses. That
            // test measures the cut's samples, on the true curve, against the
            // boundary's chords, whose sag can exceed its band, so it passed or
            // failed by where the cut happened to be sampled: spline-prisms
            // 5047's moved copy (b's rim 4.7e-6 off a's top rim, translated)
            // kept the rim as a cut and split the cap into slivers.
            let interior_coincident = interior_coincident
                || (dup_cut_space_nomination_enabled() && follows_copy_both_ways(chain, boundary));
            if !interior_coincident {
                continue;
            }
            // UV proximity only nominates a duplicate. A real cap lens can
            // be narrower than that chart-space search band while its two
            // arcs are distinct in 3D. Discard the cut only when the section
            // follows the boundary within model identity, not the repair band.
            // Endpoint anchoring can turn a very short cut and boundary into
            // the SAME chart segment even when their pre-anchor 3D curves
            // differ. Such identical constraints cannot enclose a region;
            // keeping both would corrupt arrangement cycle extraction.
            let identical_segment = chain.segments.len() == 1
                && boundary.segments.len() == 1
                && ((chain.start.sub(boundary.start).length() <= node_tolerance
                    && chain.end.sub(boundary.end).length() <= node_tolerance)
                    || (chain.start.sub(boundary.end).length() <= node_tolerance
                        && chain.end.sub(boundary.start).length() <= node_tolerance));
            if !identical_segment
                && brep_geometry::env_read::var("BREP_DUP_CUT_GEOMETRY").as_deref() != Ok("0")
                && !coincident_in_space(chain, boundary, true)
            {
                continue;
            }
            if corner_veto_enabled {
                // Pair each cut endpoint with the boundary endpoint it matched.
                let (bnd_for_start, bnd_for_end) = if forward {
                    (boundary.start, boundary.end)
                } else {
                    (boundary.end, boundary.start)
                };
                if terminates_at_distinct_boundary_vertex(chain.start, bnd_for_start)
                    || terminates_at_distinct_boundary_vertex(chain.end, bnd_for_end)
                {
                    continue;
                }
            }
            matched_boundary = Some(boundary_index);
            break;
        }
        if let Some(boundary_index) = matched_boundary {
            if debug_drop {
                let boundary = &chains[boundary_index];
                eprintln!(
                    "  drop cut chain {} as duplicate of boundary chain {} (endpoint gaps {:.3e}/{:.3e})",
                    index,
                    boundary_index,
                    boundary.start.sub(chain.start).length(),
                    boundary.end.sub(chain.end).length(),
                );
            }
            dropped_chains.insert(index);
        }
    }
    if !dropped_chains.is_empty() {
        segments.retain(|segment| {
            tag_chain(&segment.tag)
                .map(|chain| !dropped_chains.contains(&(chain as usize)))
                .unwrap_or(true)
        });
    }

    let debug = env_read!("BREP_DEBUG_FRAG")
        .map(|value| value == face.id.to_string())
        .unwrap_or(false);
    if debug {
        eprintln!(
            "fragment_face {}: domain u={:?} v={:?} arr_tol={:.3e} chains={} segments={}",
            face.id,
            u_domain,
            v_domain,
            arrangement_tolerance,
            chains.len(),
            segments.len()
        );
        for (index, chain) in chains.iter().enumerate() {
            let kind = match &chain.source {
                ChainSource::Boundary { coedge, .. } => format!("boundary e{}", coedge.edge_id),
                ChainSource::Cut { piece_id, .. } => format!("cut p{piece_id}"),
            };
            eprintln!(
                "  chain {index} {kind} count={} start=({:.9},{:.9}) end=({:.9},{:.9})",
                chain.count, chain.start.x, chain.start.y, chain.end.x, chain.end.y
            );
        }
    }
    // TRIPLE-POINT CUT-CHAIN BRIDGE (imported-geometry corner rescue).
    // Two SSI cut curves that meet at a triple point (two faces of one operand
    // both crossing a single face of the other) can be marched to endpoints that
    // DISAGREE by more than arr_tol when the operand's shared edge carries an
    // imported edge<->vertex gap — the imprint then mints TWO vertices for the
    // one corner, so the cut chain is BROKEN there. A broken cut cannot separate
    // the domain: the arrangement returns one region covering the whole face, the
    // face is classified by a single test point and wrongly dropped, and its
    // neighbours' shared SSI edges are stranded one-use (non-integral genus).
    // Reconnect a pair of cut-chain endpoints that BOTH dangle in the interior
    // (each neither on a domain boundary nor meeting any other chain endpoint)
    // and whose chains are EACH anchored at their other end, by snapping them to
    // their midpoint. Gated on the dangling-anchored-pair precondition, which
    // only a broken cut produces, so a face whose cuts already connect (every
    // currently-succeeding fragmentation) is never touched.
    if chains.iter().any(|c| matches!(c.source, ChainSource::Cut { .. })) {
        let endpoints: Vec<(usize, bool, Vec2)> = chains
            .iter()
            .enumerate()
            .flat_map(|(i, c)| [(i, false, c.start), (i, true, c.end)])
            .collect();
        let anchored = |chain: usize, point: Vec2| -> bool {
            boundary_side(point).is_some()
                || endpoints.iter().any(|(other_chain, _, other_point)| {
                    *other_chain != chain
                        && other_point.sub(point).length() <= junction_radius
                })
        };
        // Interior cut endpoints with an anchored far end are the loose ends of
        // an almost-through cut. Only these are bridge candidates.
        //
        // OVERSHOOT-STUB EXCLUSION (offset-shell triple junctions). A pairwise
        // section between offset carriers is clipped to the offset IMAGE of the
        // source trims, which can extend PAST the true junction with a third
        // carrier's section instead of stopping at it (O.S14: the plane×cylinder
        // line runs to the source cone∩cylinder circle image at y=100/13 while
        // the plane×cone section crosses it ~0.3 earlier at the real offset
        // junction). Such a chain is already CONNECTED into the cut graph:
        // arrange_segments splits both chains at the crossing node and its
        // degree-1 pruning drops the overshoot stub beyond it, and build_loop
        // emits the surviving partial runs as Derived sub-curves. The stub's
        // dangling endpoint is therefore NOT a broken-junction loose end —
        // bridging it would drag a chain end to a midpoint off the section
        // (a wrong patch) and the 3D gate would refuse a face the arrangement
        // handles exactly. Exclude an endpoint from bridge candidacy when its
        // chain intersects another CUT chain at a point interior to the chain
        // (beyond the junction radius of both its endpoints — an intersection
        // AT the far anchor is the ordinary shared-junction meeting and must
        // keep the endpoint eligible, which preserves the imported-geometry
        // broken-cut rescue: those chains stop SHORT of each other and have no
        // crossing at all).
        let cut_chain_has_interior_crossing = |i: usize| -> bool {
            let chain = &chains[i];
            chains.iter().enumerate().any(|(j, other)| {
                // A boundary-duplicate chain was dropped from the arrangement's
                // segment set; a crossing with it would not materialize a node.
                if j == i
                    || dropped_chains.contains(&j)
                    || !matches!(other.source, ChainSource::Cut { .. })
                {
                    return false;
                }
                chain.segments.iter().any(|&(a0, a1)| {
                    other.segments.iter().any(|&(b0, b1)| {
                        let Some([t, _]) = crate::arrangement::segment_intersection(
                            a0,
                            a1,
                            b0,
                            b1,
                            arrangement_tolerance,
                        ) else {
                            return false;
                        };
                        let crossing = a0.add(a1.sub(a0).scale(t));
                        crossing.sub(chain.start).length() > junction_radius
                            && crossing.sub(chain.end).length() > junction_radius
                    })
                })
            })
        };
        let boundary_anchor = bridge_boundary_t_junction_anchor_enabled();
        let lies_on_another_cut_run = |i: usize, point: Vec2| -> bool {
            bridge_t_junction_anchor_enabled()
                && chains.iter().enumerate().any(|(j, other)| {
                    j != i
                        && !dropped_chains.contains(&j)
                        && (boundary_anchor || matches!(other.source, ChainSource::Cut { .. }))
                        && other.segments.iter().any(|&(a, b)| {
                            let along = b.sub(a);
                            let span = along.dot(along);
                            let t = if span > 0.0 {
                                (point.sub(a).dot(along) / span).clamp(0.0, 1.0)
                            } else {
                                0.0
                            };
                            a.add(along.scale(t)).sub(point).length() <= arrangement_tolerance
                        })
                })
        };
        let mut loose: Vec<(usize, bool, Vec2)> = Vec::new();
        for (i, c) in chains.iter().enumerate() {
            if !matches!(c.source, ChainSource::Cut { .. }) {
                continue;
            }
            for (is_end, this, other) in [(false, c.start, c.end), (true, c.end, c.start)] {
                if !anchored(i, this) && anchored(i, other) {
                    if lies_on_another_cut_run(i, this) {
                        if debug {
                            eprintln!("  cut chain {i} end {} is a T-junction on another chain's run", if is_end { "end" } else { "start" });
                        }
                        continue;
                    }
                    if cut_chain_has_interior_crossing(i) {
                        if debug {
                            eprintln!(
                                "  cut chain {i} loose {} excluded from junction bridging — \
                                 the chain crosses another cut chain mid-run; arrangement \
                                 pruning owns the overshoot stub",
                                if is_end { "end" } else { "start" },
                            );
                        }
                        continue;
                    }
                    loose.push((i, is_end, this));
                }
            }
        }
        // A triple-point disagreement on imported geometry runs a few 1e-4 (the
        // edge<->vertex gap), well under a percent of the face diagonal; bound the
        // bridge span so two unrelated loose cuts across a face are never joined.
        let bridge_band = (diagonal * 0.02).max(junction_radius * 4.0);
        if debug && !loose.is_empty() {
            eprintln!("  junction_radius={junction_radius:.6} bridge_band={bridge_band:.6} loose={loose:?}");
        }
        let skip_crossing_pairs = bridge_skip_crossing_pairs_enabled();
        let chains_cross = |i: usize, j: usize| -> bool {
            chains[i].segments.iter().any(|&(a0, a1)| {
                chains[j].segments.iter().any(|&(b0, b1)| {
                    crate::arrangement::segment_intersection(a0, a1, b0, b1, arrangement_tolerance).is_some()
                })
            })
        };
        let mut pairs: Vec<(f64, usize, usize)> = Vec::new();
        for a in 0..loose.len() {
            for b in (a + 1)..loose.len() {
                if loose[a].0 == loose[b].0 {
                    continue; // never bridge a chain to itself
                }
                if skip_crossing_pairs && chains_cross(loose[a].0, loose[b].0) {
                    if debug {
                        eprintln!("  loose ends of chains {} and {} are not bridged: the chains cross", loose[a].0, loose[b].0);
                    }
                    continue;
                }
                let gap = loose[a].2.sub(loose[b].2).length();
                if gap <= bridge_band {
                    pairs.push((gap, a, b));
                }
            }
        }
        pairs.sort_by(|x, y| x.0.total_cmp(&y.0));
        // 3D-DISTANCE CORROBORATION (case 08:10-genus, secondary defect): the
        // 2% UV band is metric-blind — on a big-carrier face (full-sphere
        // domain [0,1]² spanning hundreds of mm) it silently bridged loose
        // ends 8-14 mm apart in 3D, manufacturing UV-closed but 3D-OPEN loops
        // ("loop open between coedges" at assembly). A legitimate bridge heals
        // a triple-point disagreement (imported edge<->vertex gap, a small
        // fraction of the face scale); an impossible one spans a real missing
        // piece. Corroborate every candidate pair in 3D: evaluate the surface
        // at both (wrapped-back) loose ends and REFUSE — loudly, as a
        // missing-piece error — when their 3D gap exceeds 1% of the face's 3D
        // diameter (estimated over a coarse full-domain grid; on a small trim
        // of a big carrier this overstates the diameter, i.e. errs LENIENT —
        // the safe direction). Any probe evaluation failure falls back to the
        // old silent bridging (a diagnostic must not fail the operation).
        // Escape hatch: BREP_BRIDGE_3D_GATE=0 restores unconditional bridging.
        let bridge_3d_gate = brep_geometry::env_read::var("BREP_BRIDGE_3D_GATE").as_deref() != Ok("0");
        let face_diameter3 = if bridge_3d_gate && !pairs.is_empty() {
            let mut samples: Vec<Vec3> = Vec::new();
            'grid: for i in 0..3 {
                for j in 0..3 {
                    let u = u_domain[0] + (u_domain[1] - u_domain[0]) * i as f64 / 2.0;
                    let v = v_domain[0] + (v_domain[1] - v_domain[0]) * j as f64 / 2.0;
                    match face.surface.evaluate(u, v) {
                        Ok(point) => samples.push(point),
                        Err(_) => {
                            samples.clear();
                            break 'grid;
                        }
                    }
                }
            }
            let mut diameter = 0.0f64;
            for (index, a) in samples.iter().enumerate() {
                for b in samples.iter().skip(index + 1) {
                    diameter = diameter.max(a.sub(*b).length());
                }
            }
            (diameter > 0.0).then_some(diameter)
        } else {
            None
        };
        let mut consumed = vec![false; loose.len()];
        let mut bridged = 0usize;
        for (gap, a, b) in pairs {
            if consumed[a] || consumed[b] {
                continue;
            }
            consumed[a] = true;
            consumed[b] = true;
            let (chain_a, _, point_a) = loose[a];
            let (chain_b, _, point_b) = loose[b];
            if let Some(diameter) = face_diameter3 {
                let wrapped_a = wrap_back(point_a);
                let wrapped_b = wrap_back(point_b);
                if let (Ok(position_a), Ok(position_b)) = (
                    face.surface.evaluate(wrapped_a.x, wrapped_a.y),
                    face.surface.evaluate(wrapped_b.x, wrapped_b.y),
                ) {
                    let gap3 = position_a.sub(position_b).length();
                    let limit = 0.01 * diameter;
                    if gap3 > limit {
                        return Err(KernelRefusal::internal(KernelStage::Fragment, "fragment.face_split", format!(
                            "fragment_face {}: cut junction bridge refused — 3D gap \
                             {gap3:.4} exceeds {limit:.4} (1% of face diameter \
                             {diameter:.4}) across uv gap {gap:.6}; a section piece \
                             is missing between chains {chain_a} and {chain_b}",
                            face.id
                        )));
                    }
                }
            }
            let midpoint = point_a.add(point_b).scale(0.5);
            if debug {
                eprintln!(
                    "  bridging chain {chain_a} at ({:.9},{:.9}) and chain {chain_b} at ({:.9},{:.9}), uv gap {gap:.6}",
                    point_a.x, point_a.y, point_b.x, point_b.y
                );
            }
            for (chain, old) in [(chain_a, point_a), (chain_b, point_b)] {
                if chains[chain].start.sub(old).length() <= 1e-15 {
                    chains[chain].start = midpoint;
                }
                if chains[chain].end.sub(old).length() <= 1e-15 {
                    chains[chain].end = midpoint;
                }
                for seg in &mut chains[chain].segments {
                    if seg.0.sub(old).length() <= 1e-15 {
                        seg.0 = midpoint;
                    }
                    if seg.1.sub(old).length() <= 1e-15 {
                        seg.1 = midpoint;
                    }
                }
                for segment in segments.iter_mut() {
                    if tag_chain(&segment.tag) != Some(chain as u64) {
                        continue;
                    }
                    if segment.a.sub(old).length() <= 1e-15 {
                        segment.a = midpoint;
                    }
                    if segment.b.sub(old).length() <= 1e-15 {
                        segment.b = midpoint;
                    }
                }
            }
            bridged += 1;
        }
        if debug && bridged > 0 {
            eprintln!("  bridged {bridged} broken cut junction(s)");
        }
    }
    // GRAZE-BAND COMMON-BLOCK — near-tangent hook absorption (member t548,
    // fixture 28). fragment_face runs on the ALREADY edge-split solid, so
    // every imprint-minted section×boundary crossing is already a chain endpoint
    // by construction. A near-tangent SSI section ending at a shared junction
    // vertex can HOOK in its last span: its sampled pcurve overshoots and crosses
    // the boundary edge a graze before reaching the shared endpoint (the crossing
    // add_edge_split already REFUSED as sub-weld, so the imprint minted only the
    // shared vertex). arrange_segments, seeing the linearised hook, re-invents that
    // crossing as a distinct INTERIOR point Q, splits the boundary there, and
    // spawns a sub-band micro-stub that strands one-use at assembly (t548's
    // A→B→C needle). Absorb it deterministically: when a Cut chain and a Boundary
    // chain SHARE an endpoint node P, and the cut's polyline crosses that boundary
    // at an interior point Q within a MEASURED band of P (3D via surface.evaluate;
    // ceiling = the residual-merge sep_cap family, never grown, never the poisoned
    // projector), CLIP the cut's hooked tail — drop the samples between the
    // crossing and P and run straight into P. The cut's SOURCE curve is untouched,
    // so the complete-run path in build_loop still emits the full section edge to
    // P; only the spurious arrangement self-crossing is removed. This is the
    // arrangement sibling of BREP_SAG_CROSSING_GUARD ("sag refinement may REMOVE a
    // crossing but never ADD one"): the arrangement may not invent a boundary
    // crossing the imprint did not mint. The structural gate (shared endpoint +
    // strictly-interior sub-band crossing) keeps it off legitimate transversals —
    // an interior crossing BEYOND the band bails the chain untouched. Generalising
    // that gate to Cut×Cut pairs over a measured junction blob was tried and
    // falsified as a structural no-op: a crossing in the junction-ADJACENT first
    // segment leaves keep_lo=1 reconnecting an identical polyline, and two arms
    // that DIVERGE from a shared junction cannot be uncrossed by clipping — this
    // absorbs a multi-segment overshoot-and-return hook only. Escape hatch
    // BREP_GRAZE_HOOK_CLIP=0.
    if brep_geometry::env_read::var("BREP_GRAZE_HOOK_CLIP").as_deref() != Ok("0") {
        let raw_extent = if solid.vertices.is_empty() {
            0.0
        } else {
            let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
            let mut hi = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
            for v in &solid.vertices {
                lo.x = lo.x.min(v.point.x);
                lo.y = lo.y.min(v.point.y);
                lo.z = lo.z.min(v.point.z);
                hi.x = hi.x.max(v.point.x);
                hi.y = hi.y.max(v.point.y);
                hi.z = hi.z.max(v.point.z);
            }
            hi.sub(lo).length()
        };
        // Mirror imprint::residual_merge_bands' sep_cap (the measured junction-radius
        // family, 1.5e-3·extent, floored by the achieved weld band) — the largest
        // near-tangent hook a shared-junction section can plausibly span.
        let band = 2.0 * 1e-5 * raw_extent.max(1.0);
        let sep_cap = (1.5e-3 * raw_extent).max(band);
        let graze_debug = debug || brep_geometry::env_read::var("BREP_DEBUG_GRAZE").as_deref() == Ok("1");

        let mut plans: Vec<(usize, Vec<(Vec2, Vec2)>, f64)> = Vec::new();
        for ci in 0..chains.len() {
            if !matches!(chains[ci].source, ChainSource::Cut { .. }) {
                continue;
            }
            // A chain already dropped as a boundary duplicate has had its flat
            // `segments` removed; never re-materialise it below.
            if dropped_chains.contains(&ci) {
                continue;
            }
            if chains[ci].segments.is_empty() {
                continue;
            }
            let mut lo_cut: Option<usize> = None; // clip a start hook after this seg
            let mut hi_cut: Option<usize> = None; // clip an end hook from this seg on
            let mut measured = 0.0f64;
            let mut bail = false;
            for &at_end in &[false, true] {
                let p = if at_end {
                    chains[ci].end
                } else {
                    chains[ci].start
                };
                let Ok(p3) = face.surface.evaluate(p.x, p.y) else {
                    continue;
                };
                for bi in 0..chains.len() {
                    if bi == ci || !matches!(chains[bi].source, ChainSource::Boundary { .. }) {
                        continue;
                    }
                    let shares = chains[bi].start.sub(p).length() <= node_tolerance
                        || chains[bi].end.sub(p).length() <= node_tolerance;
                    if !shares {
                        continue;
                    }
                    for si in 0..chains[ci].segments.len() {
                        let (sa, sb) = chains[ci].segments[si];
                        for &(ba, bb) in &chains[bi].segments {
                            let Some([t1, t2]) = crate::arrangement::segment_intersection(
                                sa,
                                sb,
                                ba,
                                bb,
                                arrangement_tolerance,
                            ) else {
                                continue;
                            };
                            // Strictly interior on BOTH segments: not the shared-node
                            // touch (t≈0/1) and not a boundary-endpoint (imprint-minted)
                            // crossing (t2≈0/1) — an arrangement-invented self-crossing.
                            if !(t1 > 1e-3 && t1 < 1.0 - 1e-3 && t2 > 1e-3 && t2 < 1.0 - 1e-3) {
                                continue;
                            }
                            let q = Vec2 {
                                x: sa.x + (sb.x - sa.x) * t1,
                                y: sa.y + (sb.y - sa.y) * t1,
                            };
                            let Ok(q3) = face.surface.evaluate(q.x, q.y) else {
                                continue;
                            };
                            let dist = q3.sub(p3).length();
                            if dist > sep_cap {
                                // A genuine transversal far from the shared vertex —
                                // preserve current behaviour, touch nothing.
                                bail = true;
                                break;
                            }
                            measured = measured.max(dist);
                            if at_end {
                                hi_cut = Some(hi_cut.map_or(si, |m| m.min(si)));
                            } else {
                                lo_cut = Some(lo_cut.map_or(si, |m| m.max(si)));
                            }
                        }
                        if bail {
                            break;
                        }
                    }
                    if bail {
                        break;
                    }
                }
                if bail {
                    break;
                }
            }
            if bail || (lo_cut.is_none() && hi_cut.is_none()) {
                continue;
            }
            let segs = &chains[ci].segments;
            let keep_lo = lo_cut.map(|m| m + 1).unwrap_or(0);
            let keep_hi = hi_cut.unwrap_or(segs.len());
            if keep_lo >= keep_hi {
                continue;
            }
            let mut points: Vec<Vec2> = Vec::with_capacity(keep_hi - keep_lo + 3);
            if lo_cut.is_some() {
                points.push(chains[ci].start);
            }
            points.push(segs[keep_lo].0);
            for si in keep_lo..keep_hi {
                points.push(segs[si].1);
            }
            if hi_cut.is_some() {
                points.push(chains[ci].end);
            }
            let new_segments: Vec<(Vec2, Vec2)> = points
                .windows(2)
                .filter(|w| w[0].sub(w[1]).length() > 0.0)
                .map(|w| (w[0], w[1]))
                .collect();
            if new_segments.is_empty() {
                continue;
            }
            if graze_debug {
                eprintln!(
                    "graze-hook-clip: face {} cut chain {} measured_band={:.3e} sep_cap={:.3e} \
                     segs {} -> {} (lo_cut={:?} hi_cut={:?})",
                    face.id,
                    ci,
                    measured,
                    sep_cap,
                    chains[ci].segments.len(),
                    new_segments.len(),
                    lo_cut,
                    hi_cut
                );
            }
            plans.push((ci, new_segments, measured));
        }
        for (ci, new_segments, _) in plans {
            chains[ci].count = new_segments.len();
            chains[ci].segments = new_segments.clone();
            segments.retain(|s| tag_chain(&s.tag) != Some(ci as u64));
            for (segment_index, (a, b)) in new_segments.into_iter().enumerate() {
                segments.push(Segment2 {
                    a,
                    b,
                    tag: segment_tag(ci, segment_index),
                });
            }
        }
    }
    profile.dedup_bridge += profile.lap(lap_start);
    profile.arranged_faces += 1;
    // LENS PAIRS APART (`BREP_LENS_PAIR_APART`, default on, `=0` restores;
    // `BREP_LENS_PAIR_APART_CHECK` reports the pairs and keeps the plain
    // arrangement): on a lens's face, two open chains sharing both ends and
    // parting on one side between them (a cap's rim and the other prism's
    // section a hair inside it, both sampled at one set of stations) are
    // arranged apart in the zone beside each end where their polylines run
    // within four tolerances of each other, meeting there only at the end. Near each end the two run
    // within the arrangement's tolerance, and the plain arrangement made a
    // node of two samples there, or of two chords crossing at a grazing
    // angle, a chord away from the true crossing: the runs ended there and
    // the loop's vertex stood 0.025 off its edge.
    let lens_apart_on = lens_face && crate::switch!("BREP_LENS_PAIR_APART", true);
    let lens_apart_check = lens_face && crate::switch!("BREP_LENS_PAIR_APART_CHECK", false);
    let lens_pairs: Vec<crate::LensPair> = if lens_apart_on || lens_apart_check {
        let shapes: Vec<(Vec2, Vec2, &[(Vec2, Vec2)])> = chains.iter().map(|chain| (chain.start, chain.end, chain.segments.as_slice())).collect();
        let pairs = lens_pairs(&shapes, arrangement_tolerance);
        if lens_apart_check && !pairs.is_empty() {
            let shown: Vec<(u64, u64, f64, f64)> = pairs.iter().map(|pair| (pair.first, pair.second, pair.ends[0].2, pair.ends[1].2)).collect();
            eprintln!("lens pairs apart: face {} pairs (first, second, start zone, end zone) {shown:?}", face.id);
        }
        pairs
    } else {
        Vec::new()
    };
    let regions = if lens_apart_on && !lens_pairs.is_empty() {
        let chain_of: Vec<u64> = segments.iter().map(|segment| tag_chain(&segment.tag).unwrap_or(u64::MAX)).collect();
        let apart = crate::LensApart { chain_of: &chain_of, pairs: &lens_pairs };
        crate::arrange_segments_lens_apart(&segments, arrangement_tolerance, &apart).or_refuse(KernelStage::Fragment, "arrange_segments")?
    } else {
        arrange_segments(&segments, arrangement_tolerance).or_refuse(KernelStage::Fragment, "arrange_segments")?
    };
    profile.arrange += profile.lap(lap_start);
    profile.region_faces += 1;
    // Orient every rebuilt loop the way the SOURCE face's own loops are
    // oriented, rather than assuming `same_sense` predicts it. The two agree on
    // every face whose chart is right-handed against its normal, so this is a
    // no-op there; it differs only on a face the old assumption got wrong, and
    // getting it wrong reverses that face's whole fragment. Falls back to the
    // old rule whenever the source winding cannot be read (see the helper).
    // Escape hatch for A/B against the old behaviour.
    let source_winding = if brep_geometry::env_read::var("BREP_FRAGMENT_SOURCE_WINDING").as_deref() == Ok("0") {
        None
    } else {
        source_loop_winding_negative(face)?
    };
    let reverse_loops = source_winding.unwrap_or(!face.same_sense);
    if debug && reverse_loops != !face.same_sense {
        eprintln!(
            "  face {}: source loop winds {} against same_sense={} — orienting fragments to the source",
            face.id,
            if reverse_loops { "CW" } else { "CCW" },
            face.same_sense
        );
    }
    // Section pieces the arrangement bounded no region with: a piece that ends
    // inside the face (the ruling along which a cylinder merely touches this
    // wall) splits nothing, and the region's points are found from the region's
    // boundary alone, so one can land on the piece itself, where the face
    // touches the other body and reads as lying ON it.
    let stray_pieces: Vec<Vec<Vec2>> = if stray_piece_clearance_enabled() {
        let used: HashSet<u64> = regions
            .iter()
            .flat_map(|region| region.outer.iter().chain(region.holes.iter().flatten()))
            .filter_map(|usage| tag_chain(&usage.piece.parent.tag))
            .collect();
        chains
            .iter()
            .enumerate()
            .filter(|(index, chain)| matches!(chain.source, ChainSource::Cut { .. }) && !chain.segments.is_empty() && !used.contains(&(*index as u64)))
            .map(|(_, chain)| {
                // There and back: a closed path of no area, read as a hole's boundary.
                let mut path: Vec<Vec2> = chain.segments.iter().map(|segment| segment.0).collect();
                path.push(chain.segments[chain.segments.len() - 1].1);
                let back: Vec<Vec2> = path[1..path.len() - 1].iter().rev().copied().collect();
                path.extend(back);
                path
            })
            .collect()
    } else {
        Vec::new()
    };
    let mut fragments = Vec::new();
    for mut region in regions {
        super::loops::detach_touched_closed_boundaries(&mut region, &chains, arrangement_tolerance)?;
        let order = FragmentOrder {
            area: region.outer_area,
            key: super::loops::region_topology_key(&region.outer, &region.holes),
        };
        let mut region_lap = profile.enabled.then(Instant::now);
        let arranged: Vec<Vec2> = if stray_pieces.is_empty() {
            interior_points(&region.outer, &region.holes, region.area, 3)
        } else {
            super::loops::interior_points_clear_of(&region.outer, &region.holes, &stray_pieces, region.area, 3)
        };
        let interior_ms = profile.lap(&mut region_lap).as_secs_f64() * 1000.0;
        let candidates: Vec<Vec2> = arranged.iter().copied().map(wrap_back).collect();
        let Some(&test_uv) = candidates.first() else {
            if debug {
                eprintln!("  region area={:.6e}: no interior point", region.area);
            }
            continue;
        };
        let mut containment = parameter_point_in_face(face, test_uv, 1e-9).or_refuse(KernelStage::Fragment, "parameter_point_in_face")?;
        // TRIM-FRAME CONTAINMENT. A face whose own pcurves run past its
        // carrier's domain (helmet Face_15: its trim spans u in
        // [-0.178, 0.298] on a carrier closed in u, drawn without a hop) is
        // arranged in that frame, and the region's point is on the face there.
        // Its wrapped image (u = 0.970 for -0.030) lies on no trim polygon,
        // and containment has no period image to try for a trim that never
        // hops the seam, so it reads Outside and the region was dropped: the
        // face's y >= 0 piece in `20_helmet_merge_stage` b - a, whose section
        // edges then stood one-use. With no band re-base the arrangement's
        // frame is the trim's own, so the region's point is asked there as
        // well. Escape hatch `BREP_REGION_TRIM_FRAME=0`.
        if containment != PolygonClass::Inside
            && band_rebase == [None, None]
            && (arranged[0].x != test_uv.x || arranged[0].y != test_uv.y)
            && brep_geometry::env_read::var("BREP_REGION_TRIM_FRAME").as_deref() != Ok("0")
        {
            containment = parameter_point_in_face(face, arranged[0], 1e-9).or_refuse(KernelStage::Fragment, "parameter_point_in_face")?;
            if debug {
                eprintln!(
                    "  region area={:.6e} test=({:.9},{:.9}) asked in the trim's frame at ({:.9},{:.9}): {:?}",
                    region.area, test_uv.x, test_uv.y, arranged[0].x, arranged[0].y,
                    containment == PolygonClass::Inside
                );
            }
        }
        if containment != PolygonClass::Inside {
            if debug {
                eprintln!(
                    "  region area={:.6e} test=({:.9},{:.9}): outside trimmed face",
                    region.area, test_uv.x, test_uv.y
                );
            }
            continue;
        }
        if debug {
            eprintln!(
                "  region area={:.6e} test=({:.9},{:.9}): KEPT",
                region.area, test_uv.x, test_uv.y
            );
        }
        let containment_ms = profile.lap(&mut region_lap).as_secs_f64() * 1000.0;
        let Some(outer_loop) = build_loop(
            &region.outer,
            reverse_loops,
            &chains,
            arrangement_tolerance,
            &face.surface,
        )?
        else {
            // Spurious zero-area antenna region (e.g. a seam-grazing fold on a
            // periodic band); it bounds no material, so drop it.
            if debug {
                eprintln!("  region area={:.6e}: dropped (degenerate antenna)", region.area);
            }
            continue;
        };
        let mut loops = vec![outer_loop];
        for hole in &region.holes {
            // Holes take the SAME flag as the outer loop: the arrangement
            // hands them back already wound against it, so reversing both
            // together keeps them opposite.
            if let Some(hole_loop) = build_loop(
                hole,
                reverse_loops,
                &chains,
                arrangement_tolerance,
                &face.surface,
            )? {
                loops.push(hole_loop);
            }
        }
        for loop_record in &mut loops {
            for coedge in &mut loop_record.coedges {
                if let FragmentEdgeSource::Boundary {
                    operand: source_operand,
                    ..
                } = &mut coedge.source
                {
                    *source_operand = operand;
                }
            }
        }
        let mut extra_test_points = Vec::new();
        for &candidate in candidates.iter().skip(1) {
            if parameter_point_in_face(face, candidate, 1e-9).or_refuse(KernelStage::Fragment, "parameter_point_in_face")? == PolygonClass::Inside {
                extra_test_points.push(face.surface.evaluate(candidate.x, candidate.y).or_refuse(KernelStage::Fragment, "evaluate")?);
            }
        }
        if profile.enabled {
            crate::imprint::profile_emit(format_args!("fragment.region face={} edges={} holes={} interior={interior_ms:.3} containment={containment_ms:.3} loops={:.3}",
                face.id, region.outer.len(), region.holes.len(), profile.lap(&mut region_lap).as_secs_f64() * 1000.0));
        }
        fragments.push(FaceFragmentRecord {
            operand,
            source_face_id: face.id,
            surface: face.surface.clone(),
            same_sense: face.same_sense,
            loops,
            test_point: face.surface.evaluate(test_uv.x, test_uv.y).or_refuse(KernelStage::Fragment, "evaluate")?,
            test_uv,
            extra_test_points,
            order: Some(order),
        });
    }

    // Rescue an UNCUT face the flat 2D arrangement failed to reconstruct.
    // A seam-closed multi-loop face (a band on a surface of revolution, whose
    // param-space loops only close across the u/v seam, or a holed face whose
    // domain centre lands in the hole so the fast path above declined it)
    // collapses to zero-area lines in the [0,1]^2 arrangement and yields NO
    // region -> the face is dropped entirely, stranding its neighbours' shared
    // edges as one-use and knocking the assembly's genus off an integer. Since
    // the face is uncut, its loops already describe the exact trimmed boundary,
    // so pass the unchanged face through — we only need a valid interior test
    // point, found by gridding the ACTUAL knot domain. Gated on
    // `fragments.is_empty()`, this never touches a face the arrangement handled.
    profile.regions += profile.lap(lap_start);
    if fragments.is_empty() && piece_ids.is_empty() {
        const GRID: usize = 12;
        let mut test_uv: Option<Vec2> = None;
        let mut extra_test_points: Vec<Vec3> = Vec::new();
        'search: for iu in 1..GRID {
            for iv in 1..GRID {
                let candidate = Vec2 {
                    x: u_domain[0] + (u_domain[1] - u_domain[0]) * iu as f64 / GRID as f64,
                    y: v_domain[0] + (v_domain[1] - v_domain[0]) * iv as f64 / GRID as f64,
                };
                if parameter_point_in_face(face, candidate, 1e-9).or_refuse(KernelStage::Fragment, "parameter_point_in_face")? == PolygonClass::Inside {
                    if test_uv.is_none() {
                        test_uv = Some(candidate);
                    } else {
                        extra_test_points.push(face.surface.evaluate(candidate.x, candidate.y).or_refuse(KernelStage::Fragment, "evaluate")?);
                        if extra_test_points.len() >= 2 {
                            break 'search;
                        }
                    }
                }
            }
        }
        // SEAM-STRADDLING BAND fallback (a SINGLY-periodic surface of
        // revolution whose trim loop closes only ACROSS the u/v seam — e.g. a
        // rounded imported cap grazed near-tangent, so it stays uncut). The
        // even-odd `parameter_point_in_face` reads Outside EVERYWHERE on such a
        // loop (the seam hop makes the [0,1]^2 polygon non-simple), so the knot
        // grid above finds nothing and the face would still drop. `seam_band_
        // point_in_face` only covers the DOUBLY-periodic (torus) case, so the
        // singly-periodic band has no seam-aware classifier. Unwrap the loop
        // onto the surface's covering plane (`loop_seam_offsets`, the same fold
        // the mass integrator and tessellator use), where it IS a simple
        // polygon, grid that unwrapped bbox with the plain even-odd test, and
        // map an interior hit back into the domain. Runs ONLY when the grid
        // already failed AND the offsets show the loop truly straddled a seam
        // (a full-wrap rim yields all-zero offsets and is left untouched), so it
        // never changes a face any earlier path handled.
        if test_uv.is_none() {
            let (closed_u, closed_v) = face.surface.closed_directions().or_refuse(KernelStage::Fragment, "closed_directions")?;
            if closed_u || closed_v {
                let u_period = u_domain[1] - u_domain[0];
                let v_period = v_domain[1] - v_domain[0];
                let mut loop_polygons: Vec<Vec<Vec2>> = Vec::new();
                let mut straddled = false;
                let (mut umin, mut umax, mut vmin, mut vmax) = (
                    f64::INFINITY,
                    f64::NEG_INFINITY,
                    f64::INFINITY,
                    f64::NEG_INFINITY,
                );
                for loop_record in &face.loops {
                    let offsets = crate::topology::loop_seam_offsets(
                        &loop_record.coedges,
                        closed_u,
                        closed_v,
                        u_period,
                        v_period,
                    ).or_refuse(KernelStage::Fragment, "csg.fragment.face_split")?;
                    if offsets.iter().any(|o| o[0] != 0.0 || o[1] != 0.0) {
                        straddled = true;
                    }
                    let mut polygon = Vec::new();
                    for (coedge_index, coedge) in loop_record.coedges.iter().enumerate() {
                        let [d0, d1] = coedge.pcurve.domain().or_refuse(KernelStage::Fragment, "domain")?;
                        let samples = 32usize;
                        for k in 0..samples {
                            let t = d0 + (d1 - d0) * k as f64 / samples as f64;
                            let p = coedge.pcurve.evaluate(t).or_refuse(KernelStage::Fragment, "evaluate")?;
                            let uv = Vec2 {
                                x: p.x + offsets[coedge_index][0],
                                y: p.y + offsets[coedge_index][1],
                            };
                            umin = umin.min(uv.x);
                            umax = umax.max(uv.x);
                            vmin = vmin.min(uv.y);
                            vmax = vmax.max(uv.y);
                            polygon.push(uv);
                        }
                    }
                    loop_polygons.push(polygon);
                }
                if straddled && umax > umin && vmax > vmin {
                    let wrap = |value: f64, lo: f64, span: f64| {
                        if span > 0.0 {
                            lo + (value - lo).rem_euclid(span)
                        } else {
                            value
                        }
                    };
                    'seam: for iu in 1..GRID {
                        for iv in 1..GRID {
                            let cu = umin + (umax - umin) * iu as f64 / GRID as f64;
                            let cv = vmin + (vmax - vmin) * iv as f64 / GRID as f64;
                            let candidate = Vec2 { x: cu, y: cv };
                            // Even-odd fill across ALL unwrapped loops: interior
                            // of the trimmed region is where the winding is odd
                            // (outer loop minus any hole loops), independent of
                            // which loop is the outer one.
                            let winding = loop_polygons
                                .iter()
                                .filter(|polygon| point_in_polygon(candidate, polygon))
                                .count();
                            if winding % 2 == 0 {
                                continue;
                            }
                            let mapped = Vec2 {
                                x: if closed_u {
                                    wrap(cu, u_domain[0], u_period)
                                } else {
                                    cu
                                },
                                y: if closed_v {
                                    wrap(cv, v_domain[0], v_period)
                                } else {
                                    cv
                                },
                            };
                            if test_uv.is_none() {
                                test_uv = Some(mapped);
                            } else {
                                extra_test_points
                                    .push(face.surface.evaluate(mapped.x, mapped.y).or_refuse(KernelStage::Fragment, "evaluate")?);
                                if extra_test_points.len() >= 2 {
                                    break 'seam;
                                }
                            }
                        }
                    }
                }
            }
        }
        if let Some(uv) = test_uv {
            fragments.push(FaceFragmentRecord {
                operand,
                source_face_id: face.id,
                surface: face.surface.clone(),
                same_sense: face.same_sense,
                loops: face
                    .loops
                    .iter()
                    .map(|loop_record| FragmentLoop {
                        coedges: loop_record
                            .coedges
                            .iter()
                            .map(|coedge| FragmentCoedge {
                                source: FragmentEdgeSource::Boundary {
                                    operand,
                                    edge_id: coedge.edge_id,
                                },
                                forward: coedge.forward,
                                pcurve: coedge.pcurve.clone(),
                            })
                            .collect(),
                    })
                    .collect(),
                test_point: face.surface.evaluate(uv.x, uv.y).or_refuse(KernelStage::Fragment, "evaluate")?,
                test_uv: uv,
                extra_test_points,
                order: None,
            });
        }
    }
    profile.rescue += profile.lap(lap_start);
    Ok(fragments)
}

pub fn fragment_solid(
    solid: &BrepSolid,
    operand: u8,
    imprint: &ImprintResultRecord,
) -> Result<Vec<FaceFragmentRecord>, KernelRefusal> {
    fragment_solid_against(solid, operand, imprint, None)
}

/// A positive rational carrier is enclosed by its control hull. Unknown or
/// non-finite weights/points cannot certify separation and keep the full path.
pub fn bounded_carriers(solid: &BrepSolid) -> bool {
    solid.shells.iter().flat_map(|s| &s.faces).all(|face| bounded_carrier(face))
}

fn bounded_carrier(face: &FaceRecord) -> bool {
    let (Ok(u), Ok(v)) = (face.surface.domain_u(), face.surface.domain_v()) else { return false };
    let positive_finite = |p: &crate::Vec4| {
        p.w > 0.0 && p.w.is_finite() && p.point().is_ok_and(|v|
            v.x.is_finite() && v.y.is_finite() && v.z.is_finite())
    };
    // Extended trims may live outside the carrier hull. Positive pcurve
    // controls within both knot domains certify the whole trim stays inside;
    // otherwise retain the existing extension/seam handling, without epsilon.
    // ROUNDING SLACK (`BREP_FRAGMENT_SCOPE_ULPS`, default on; `=0` restores the exact test): a trim that runs ALONG a domain
    // border carries controls a few ulps past it (a hole wall's seam at u = -7.8e-16 or
    // 1.0000000000000009, a bore's floor at 1.5200000000000002 of 1.52), and the exact test then
    // called every such carrier unbounded: on a part of countersunk seats and blind bores no face
    // was ever separated and each of 88 booleans arranged all ~500 faces to cut 6. A control within
    // `SCOPE_ULPS` ulps of the border moves the trim off the hull by that many ulps of the
    // carrier's size, orders below the separation band every caller adds.
    let slack = |d: [f64; 2]| if scope_ulps_on() { SCOPE_ULPS * f64::EPSILON * d[0].abs().max(d[1].abs()).max(d[1] - d[0]) } else { 0.0 };
    let (su, sv) = (slack(u), slack(v));
    face.surface.control_points.iter().flatten().all(positive_finite)
        && face.loops.iter().flat_map(|lp| &lp.coedges).all(|coedge| {
            coedge.pcurve.control_points.iter().all(|p| {
                positive_finite(p) && p.point().is_ok_and(|p|
                    p.x >= u[0] - su && p.x <= u[1] + su && p.y >= v[0] - sv && p.y <= v[1] + sv)
            })
        })
}

/// The rounding slack of `bounded_carrier`'s trim test, in ulps of the domain.
const SCOPE_ULPS: f64 = 64.0;

fn scope_ulps_on() -> bool {
    crate::switch!("BREP_FRAGMENT_SCOPE_ULPS", true)
}

/// Exact control-hull separation, including the extended-trim guard.
pub fn face_separated(face: &FaceRecord, bounds: crate::Aabb, band: f64) -> bool {
    bounded_carrier(face) && crate::Aabb::from_surface_controls(&face.surface)
        .is_ok_and(|own| !own.intersects(bounds, band))
}

/// A boundary witness suffices when the ENTIRE carrier is separated from the
/// other operand: every point of the face has the same Outside classification.
/// Keep the authored loops exactly; no interior-point search or arrangement
/// is needed to decide material against an operand outside this carrier box.
/// TRIM-SIDE PROBE for a face no section touches whose arrangement came back
/// EMPTY (hosted report 2026-11-02 "boolean fails", the shelf pin): the
/// bracket union's cylinder carried its cone on a 0.01-wide cap ring (the
/// cone's base rim 0.01 inside the cylinder's cap), no section on it. Its
/// domain centre is its hole, so it went to the arrangement for a test
/// point, which sampled a circle at 32 chords: the inner rim's chords sagged
/// 0.0115 into the hole, the only region's test point sat there, "outside
/// trimmed face", and the face was dropped without a word (open edges at
/// assembly, or a body that validated at the wrong volume). A face without
/// a cut that the arrangement does not split is one fragment, itself; all
/// it needs is a point of its own material, and that lies beside its trim: a
/// station on each loop's pcurve, stepped off along the pcurve's normal on
/// both sides over a ladder of distances, the first one the trim owns. The
/// arrangement's own answers stand where it gives any (a pinched loop it
/// splits in two). Escape hatch `BREP_FRAGMENT_TRIM_PROBE=0|off` leaves the
/// empty answer as it was.
fn trim_probe_enabled() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| !matches!(brep_geometry::env_read::var("BREP_FRAGMENT_TRIM_PROBE").as_deref(), Ok("0") | Ok("off")))
}

/// The face itself as its one fragment, with the test point `uv`.
fn untouched_fragment(
    face: &FaceRecord,
    operand: u8,
    uv: Vec2,
    extra_test_points: Vec<Vec3>,
) -> Result<FaceFragmentRecord, KernelRefusal> {
    Ok(FaceFragmentRecord {
        operand,
        source_face_id: face.id,
        surface: face.surface.clone(),
        same_sense: face.same_sense,
        loops: face
            .loops
            .iter()
            .map(|loop_record| FragmentLoop {
                coedges: loop_record
                    .coedges
                    .iter()
                    .map(|coedge| FragmentCoedge {
                        source: FragmentEdgeSource::Boundary {
                            operand,
                            edge_id: coedge.edge_id,
                        },
                        forward: coedge.forward,
                        pcurve: coedge.pcurve.clone(),
                    })
                    .collect(),
            })
            .collect(),
        test_point: face.surface.evaluate(uv.x, uv.y).or_refuse(KernelStage::Fragment, "evaluate")?,
        test_uv: uv,
        extra_test_points,
        order: None,
    })
}

/// A point of `face`'s material beside its trim, with up to two more as
/// extra test points, or `None` when no station of the ladder is owned.
/// Keep a region's test points clear of the section pieces that end inside it
/// (`BREP_FRAGMENT_STRAY_PIECE_CLEARANCE`, default on; `=0` reads the region's
/// boundary alone).
fn stray_piece_clearance_enabled() -> bool {
    switch!("BREP_FRAGMENT_STRAY_PIECE_CLEARANCE", true)
}

fn trim_interior_probe(
    face: &FaceRecord,
    u: [f64; 2],
    v: [f64; 2],
) -> Result<Option<(Vec2, Vec<Vec3>)>, KernelRefusal> {
    let diagonal = ((u[1] - u[0]).powi(2) + (v[1] - v[0]).powi(2)).sqrt();
    if !(diagonal > 0.0) {
        return Ok(None);
    }
    let mut found: Vec<Vec2> = Vec::new();
    'loops: for loop_record in &face.loops {
        for coedge in &loop_record.coedges {
            let [a, b] = coedge.pcurve.domain().or_refuse(KernelStage::Fragment, "domain")?;
            if !(b > a) {
                continue;
            }
            for fraction in [0.5, 0.25, 0.75] {
                let t = a + (b - a) * fraction;
                let derivatives = coedge.pcurve.derivatives(t, 1).or_refuse(KernelStage::Fragment, "derivatives")?;
                let (at, tangent) = (derivatives[0], derivatives[1]);
                let speed = (tangent.x * tangent.x + tangent.y * tangent.y).sqrt();
                if !(speed > 0.0) || !speed.is_finite() {
                    continue;
                }
                let normal = Vec2 { x: -tangent.y / speed, y: tangent.x / speed };
                for scale in [1e-2, 1e-3, 1e-4, 1e-5, 1e-6] {
                    let step = diagonal * scale;
                    for sign in [1.0, -1.0] {
                        let candidate = Vec2 { x: at.x + normal.x * step * sign, y: at.y + normal.y * step * sign };
                        if candidate.x < u[0] || candidate.x > u[1] || candidate.y < v[0] || candidate.y > v[1] {
                            continue;
                        }
                        if parameter_point_in_face(face, candidate, 1e-9).or_refuse(KernelStage::Fragment, "parameter_point_in_face")? == PolygonClass::Inside {
                            found.push(candidate);
                            if found.len() >= 3 {
                                break 'loops;
                            }
                            continue 'loops;
                        }
                    }
                }
            }
        }
    }
    let Some(uv) = found.first().copied() else {
        return Ok(None);
    };
    let mut extra_test_points = Vec::new();
    for candidate in found.iter().skip(1) {
        extra_test_points.push(face.surface.evaluate(candidate.x, candidate.y).or_refuse(KernelStage::Fragment, "evaluate")?);
    }
    Ok(Some((uv, extra_test_points)))
}

fn separated_fragment(face: &FaceRecord, operand: u8) -> Option<FaceFragmentRecord> {
    let coedge = face.loops.first()?.coedges.first()?;
    let [a, b] = coedge.pcurve.domain().ok()?;
    let point = coedge.pcurve.evaluate(a + (b - a) * 0.5).ok()?;
    let uv = Vec2 { x: point.x, y: point.y };
    let test_point = face.surface.evaluate(uv.x, uv.y).ok()?;
    Some(FaceFragmentRecord {
        operand, source_face_id: face.id, surface: face.surface.clone(),
        same_sense: face.same_sense,
        loops: face.loops.iter().map(|lp| FragmentLoop {
            coedges: lp.coedges.iter().map(|coedge| FragmentCoedge {
                source: FragmentEdgeSource::Boundary { operand, edge_id: coedge.edge_id },
                forward: coedge.forward, pcurve: coedge.pcurve.clone(),
            }).collect(),
        }).collect(),
        test_point, test_uv: uv, extra_test_points: Vec::new(), order: None,
    })
}

pub fn fragment_solid_against(
    solid: &BrepSolid,
    operand: u8,
    imprint: &ImprintResultRecord,
    other: Option<(crate::Aabb, f64)>,
) -> Result<Vec<FaceFragmentRecord>, KernelRefusal> {
    fragment_against(solid, operand, imprint, other, None)
}

pub(crate) fn fragment_boolean_operand(
    solid: &BrepSolid,
    operand: u8,
    imprint: &ImprintResultRecord,
    other: Option<(crate::Aabb, f64)>,
    opposite: &BrepSolid,
) -> Result<Vec<FaceFragmentRecord>, KernelRefusal> {
    fragment_against(solid, operand, imprint, other, Some(opposite))
}

fn fragment_against(
    solid: &BrepSolid,
    operand: u8,
    imprint: &ImprintResultRecord,
    other: Option<(crate::Aabb, f64)>,
    opposite: Option<&BrepSolid>,
) -> Result<Vec<FaceFragmentRecord>, KernelRefusal> {
    let mut index = FragmentIndex::build(imprint);
    if let Some(opposite) = opposite.filter(|_| crate::switch!("BREP_FRAGMENT_EXACT_CUT_IMAGE", true)) {
        index.opposite_cylinders = opposite.shells.iter().flat_map(|shell| &shell.faces)
            .filter(|face| matches!(face.surface.analytic(),
                Some(crate::AnalyticSurface::RuledRevolution { rho0, rho1, .. }) if *rho0 > 0.0 && rho0 == rho1))
            .map(|face| FaceKey { operand: 1 - operand, face_id: face.id })
            .collect();
    }
    let mut profile = FragmentProfile::new();
    if profile.enabled {
        crate::classification::containment_profile_begin();
    }
    let result = fragment_solid_indexed(solid, operand, &index, other, &mut profile);
    profile.report(operand);
    if profile.enabled {
        crate::classification::containment_profile_report("fragment");
    }
    result
}

pub fn fragment_solid_profiled(
    solid: &BrepSolid,
    operand: u8,
    imprint: &ImprintResultRecord,
    other: Option<(crate::Aabb, f64)>,
    profile: &mut FragmentProfile,
) -> Result<Vec<FaceFragmentRecord>, KernelRefusal> {
    let index = FragmentIndex::build(imprint);
    fragment_solid_indexed(solid, operand, &index, other, profile)
}

fn fragment_solid_indexed(
    solid: &BrepSolid,
    operand: u8,
    index: &FragmentIndex,
    other: Option<(crate::Aabb, f64)>,
    profile: &mut FragmentProfile,
) -> Result<Vec<FaceFragmentRecord>, KernelRefusal> {
    let mut fragments = Vec::new();
    for face in solid.shells.iter().flat_map(|shell| shell.faces.iter()) {
        let far = other.is_some_and(|(bounds, band)| face_separated(face, bounds, band));
        if !far { profile.box_candidates += 1; }
        let has_pieces = index.by_face.get(&(operand, face.id)).is_some_and(|ids| !ids.is_empty());
        let cosurface = index.cosurface_pairs.iter().any(|(key, _)| key.operand == operand && key.face_id == face.id);
        if far && !has_pieces && !cosurface && brep_geometry::env_read::var("BREP_FRAGMENT_SCOPE").as_deref() != Ok("0") {
            if let Some(fragment) = separated_fragment(face, operand) {
                profile.separated_faces += 1;
                profile.face_done(face.id, None);
                fragments.push(fragment);
                continue;
            }
        }
        let before = (profile.arranged_faces, profile.region_faces);
        fragments.extend(fragment_face_indexed(solid, operand, face, index, profile)?);
        if far {
            profile.far_arranged += profile.arranged_faces - before.0;
            profile.far_regions += profile.region_faces - before.1;
        }
    }
    Ok(fragments)
}


/// `BREP_RIM_BRIDGE` (default on, `=0` off): the fragment side of the imprint's rim
/// bridge (see RIM BRIDGE in `fragment_face_arranged`).
fn rim_bridge_enabled() -> bool {
    crate::switch!("BREP_RIM_BRIDGE", true)
}

/// The lens pairs among `chains` (start, end, segments) that an arrangement
/// at `tolerance` keeps apart in their end zones (`BREP_LENS_PAIR_APART`):
/// two open chains sharing both ends (within ten tolerances), every sample of
/// each farther than the tolerance from the other standing on one side of it,
/// and the samples within the tolerance only running unbroken from the two
/// ends. Each end's zone runs out to the first sample of either chain
/// standing farther than four tolerances from the other.
pub(crate) fn lens_pairs(chains: &[(Vec2, Vec2, &[(Vec2, Vec2)])], tolerance: f64) -> Vec<crate::LensPair> {
    let (meet, zone_band) = (10.0 * tolerance, 4.0 * tolerance);
    // The distance from `point` to a polyline, signed by the side of the
    // nearest segment it stands on.
    let signed_to = |point: Vec2, segments: &[(Vec2, Vec2)]| -> (f64, f64) {
        let mut best = (f64::INFINITY, 0.0);
        for (a, b) in segments {
            let span = b.sub(*a);
            let squared = span.dot(span);
            let t = if squared > 0.0 { (point.sub(*a).dot(span) / squared).clamp(0.0, 1.0) } else { 0.0 };
            let foot = Vec2 { x: a.x + span.x * t, y: a.y + span.y * t };
            let distance = point.sub(foot).length();
            if distance < best.0 {
                let side = span.x * (point.y - a.y) - span.y * (point.x - a.x);
                best = (distance, side.signum());
            }
        }
        best
    };
    let points_of = |segments: &[(Vec2, Vec2)]| -> Vec<Vec2> { segments.iter().map(|(a, _)| *a).chain(segments.last().map(|(_, b)| *b)).collect() };
    // How far from its first point a polyline (read from one end) runs until
    // a sample stands farther than the zone band from the other.
    let zone_from = |points: &[Vec2], other: &[(Vec2, Vec2)]| -> Option<f64> {
        let end = points[0];
        points.iter().skip(1).find(|point| signed_to(**point, other).0 > zone_band).map(|point| point.sub(end).length())
    };
    let one_side = |segments: &[(Vec2, Vec2)], other: &[(Vec2, Vec2)]| -> bool {
        let readings: Vec<(f64, f64)> = points_of(segments).iter().map(|point| signed_to(*point, other)).collect();
        let close = |reading: &(f64, f64)| reading.0 <= tolerance;
        let head = readings.iter().take_while(|reading| close(reading)).count();
        let tail = readings.iter().rev().take_while(|reading| close(reading)).count();
        if head + tail >= readings.len() {
            return false;
        }
        let middle = &readings[head..readings.len() - tail];
        let sign = middle[0].1;
        sign != 0.0 && middle.iter().all(|reading| !close(reading) && reading.1 == sign)
    };
    let mut pairs = Vec::new();
    for i in 0..chains.len() {
        for j in (i + 1)..chains.len() {
            let ((a_start, a_end, a), (b_start, b_end, b)) = (chains[i], chains[j]);
            if a.len() < 2 || b.len() < 2 {
                continue;
            }
            let open = |start: Vec2, end: Vec2| start.sub(end).length() > meet;
            let same = a_start.sub(b_start).length() <= meet && a_end.sub(b_end).length() <= meet;
            let reversed = a_start.sub(b_end).length() <= meet && a_end.sub(b_start).length() <= meet;
            if !(open(a_start, a_end) && open(b_start, b_end) && (same || reversed)) {
                continue;
            }
            // A side change anywhere is a crossing of the chains themselves
            // (two exact polylines 3e-7 apart crossing twice beside an end),
            // and a contact inside the tolerance away from the ends is one
            // the samples cannot tell from a crossing: either way the pair is
            // arranged plainly.
            if !(one_side(a, b) && one_side(b, a)) {
                continue;
            }
            let (a_points, b_points) = (points_of(a), points_of(b));
            let reversed_points = |points: &[Vec2]| -> Vec<Vec2> { points.iter().rev().copied().collect() };
            let (b_from_a_start, b_from_a_end) = if same { (b_points.clone(), reversed_points(&b_points)) } else { (reversed_points(&b_points), b_points.clone()) };
            let zone = |a_points: &[Vec2], b_points: &[Vec2]| -> Option<f64> { Some(zone_from(a_points, b)?.max(zone_from(b_points, a)?)) };
            let (Some(start_zone), Some(end_zone)) = (zone(&a_points, &b_from_a_start), zone(&reversed_points(&a_points), &b_from_a_end)) else { continue };
            pairs.push(crate::LensPair { first: i as u64, second: j as u64, ends: [(a_start, meet, start_zone), (a_end, meet, end_zone)] });
        }
    }
    pairs
}

