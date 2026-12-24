//! Whole-solid offset (D3).
//!
//! `offset_solid` runs the shell pipeline in its WHOLE-BODY mode
//! (`Body::Whole`): every face is retained, there is no opening and no wall,
//! the source's own faces are not assembled, and the body is the offset
//! carriers alone, closed at every sharp junction by the extend-and-intersect
//! the pipeline already does for a shell's retained faces. The join between two
//! offset faces is their carriers' section, the same section a shell builds.
//!
//! The sign is the natural one: a positive distance grows the body along its
//! outward normals, a negative one shrinks it. `offset_shell` takes the
//! opposite sign (positive = inward wall), so the pipeline is asked for
//! `-distance`.
//!
//! `OffsetCorners::Rounded` (D3) is the true parallel body, the Minkowski sum
//! with a ball of radius `|d|`: the sharp body with every convex edge image
//! (outward) or concave edge image (inward) rolled by the blend network at
//! radius `|d|`, which is what puts the exact cylinder or torus cap on each
//! straight or circular edge and the corner ball at each vertex. The blend's
//! constructions are reused through `fillet_edges`, never rebuilt here.
use super::debug_enabled;
use super::pipeline::{offset_body, Body};
use super::{OffsetFaceRole, OffsetShellFaceImageRecord, OffsetShellResultRecord};
use crate::classification::PolygonClass;
use crate::topology::{BrepSolid, EdgeRecord, FaceRecord};
use crate::{
    boolean_operation, fillet_edges, project_point_to_surface, BooleanOperation, BooleanOptions,
    KernelRefusal, KernelStage, OrRefuse, RefusalClass, Vec2, Vec3,
};
use rustc_hash::FxHashMap as HashMap;
use serde::{Deserialize, Serialize};

/// How the offset body closes the joins between offset faces.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum OffsetCorners {
    /// Extend and intersect: a sharp edge stays sharp, the body is
    /// bounded by the extended offset carriers alone.
    #[default]
    Sharp,
    /// The exact parallel body: convex joins (outward) or concave joins
    /// (inward) carry the rolling ball's cylinder, torus or sphere.
    Rounded,
}

/// Offset every face of `source` by `distance` (positive grows) and join the
/// offset faces into a closed body.
pub fn offset_solid(
    source: &BrepSolid,
    distance: f64,
    corners: OffsetCorners,
) -> Result<OffsetShellResultRecord, KernelRefusal> {
    // LOOPBACK preserves small bores that would otherwise disappear during
    // subtraction. Their closed mouths need the same growth proof.
    let resolution = if (crate::switch!("BREP_OFFSET_SUBRESOLUTION_DIMPLE", true)
        || brep_boolean::imprint::loopback_scale_enabled())
        && corners == OffsetCorners::Rounded && distance > 0.0
        && source.shells.iter().flat_map(|s| &s.faces).any(|f| f.loops.len() == 2)
    {
        brep_topology::Resolution::of(&[source])
    } else {
        None
    };
    offset_in_frame(source, distance, corners, resolution, 1.0)
}

fn offset_in_frame(
    source: &BrepSolid,
    distance: f64,
    corners: OffsetCorners,
    resolution: Option<brep_topology::Resolution>,
    factor: f64,
) -> Result<OffsetShellResultRecord, KernelRefusal> {
    if let Some(scaled) = crate::rescale::ScaledOffset::of(source, distance, "offset_solid")? {
        let mut record = offset_in_frame(&scaled.source, scaled.distance, corners, resolution, factor * scaled.factor)
            .map_err(|error| scaled.refusal(error))?;
        record.solid = scaled.back(&record.solid, "offset_solid")?;
        return Ok(record);
    }
    if corners == OffsetCorners::Rounded && distance > 0.0 {
        if let Some(resolution) = resolution {
            let r = resolution.in_working(factor);
            if let Some((solid, sag)) = super::bore_dimples::subresolution_dimple::grow(source, distance, r) {
                if super::rim_witness::rim_witness_refusal(source, &solid, distance).is_none() {
                    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                        eprintln!("offset dimple sag={sag:e} r={r:e} ratio={:e}", sag / r);
                    }
                    return Ok(piece_growth_record(solid));
                }
            }
        }
        if crate::switch!("BREP_OFFSET_ROLLED_POCKET", true)
            && brep_construction::revolve_topology::octant_exact_enabled()
        {
            if let Some(solid) = super::bore_dimples::rolled_pocket(source, distance) {
                if super::rim_witness::rim_witness_refusal(source, &solid, distance).is_none() {
                    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                        eprintln!("rolled pocket: retained the exact rim");
                    }
                    return Ok(piece_growth_record(solid));
                }
            }
        }
        if crate::switch!("BREP_OFFSET_RESOLVED_RIM", true) {
            if let Some(solid) = super::bore_dimples::grow_rounded_bore(source, distance) {
                if super::rim_witness::rim_witness_refusal(source, &solid, distance).is_none() {
                    os_debug!("blind bore: rounded support growth");
                    return Ok(piece_growth_record(solid));
                }
            }
        }
        if crate::switch!("BREP_OFFSET_BLIND_FLOOR", true) {
            if let Some(solid) = super::bore_dimples::grow_to_floor(source, distance) {
                if super::rim_witness::rim_witness_refusal(source, &solid, distance).is_none() {
                    os_debug!("blind bore: rolled to raised floor");
                    return Ok(piece_growth_record(solid));
                }
            }
        }
        if crate::switch!("BREP_OFFSET_BLIND_DIMPLE", true) {
            if let Some(solid) = super::bore_dimples::grow_blind_bore(source, distance) {
                if super::rim_witness::rim_witness_refusal(source, &solid, distance).is_none() {
                    os_debug!("blind bore: carved the convex growth");
                    return Ok(piece_growth_record(solid));
                }
            }
        }
        if let Some(grown) = super::layered_growth::try_build(source, distance) {
            if super::rim_witness::rim_witness_refusal(source, &grown.solid, distance).is_none() {
                return Ok(grown);
            }
        }
        if let Some(solid) = direct_growth(source, distance) {
            if super::rim_witness::rim_witness_refusal(source, &solid, distance).is_none() {
                return Ok(piece_growth_record(solid));
            }
        }
    }
    let built = offset_solid_unread(source, distance, corners)?;
    if corners == OffsetCorners::Rounded {
        if let Some(refusal) = super::rim_witness::rim_witness_refusal(source, &built.solid, distance) {
            return Err(refusal);
        }
    }
    Ok(built)
}

/// The rounded growth of a piece another lane assembles ([`super::corner_tubes`]):
/// [`offset_solid`]'s own route, unread.
pub(super) fn offset_solid_unread_for_pieces(source: &BrepSolid, distance: f64) -> Result<BrepSolid, KernelRefusal> {
    Ok(offset_solid_unread(source, distance, OffsetCorners::Rounded)?.solid)
}

/// [`offset_solid`] before its result is read back ([`super::rim_witness`]).
fn offset_solid_unread(
    source: &BrepSolid,
    distance: f64,
    corners: OffsetCorners,
) -> Result<OffsetShellResultRecord, KernelRefusal> {
    let grown = offset_solid_joined(source, distance, corners)?;
    if corners == OffsetCorners::Rounded && distance > 0.0 {
        if let Some(carved) = super::bore_dimples::carve_bore_dimples(source, &grown.solid, distance) {
            let operands = grown
                .solid
                .shells
                .iter()
                .flat_map(|shell| &shell.faces)
                .zip(&grown.face_images)
                .map(|(face, image)| (face, image.clone()))
                .collect::<Vec<_>>();
            let cap = OffsetShellFaceImageRecord { role: OffsetFaceRole::Offset, source_face_id: 0 };
            if let Ok(face_images) = provenance_by_surface(&carved, &operands, Some(&cap)) {
                return Ok(OffsetShellResultRecord { solid: carved, face_images });
            }
        }
    }
    Ok(grown)
}

/// [`offset_solid`] before the bore dimples ([`super::bore_dimples`]): the
/// sharp body, or its rounding, or a decomposition's.
fn offset_solid_joined(
    source: &BrepSolid,
    distance: f64,
    corners: OffsetCorners,
) -> Result<OffsetShellResultRecord, KernelRefusal> {
    // A torus grown exactly to its hole is the horn torus.
    if corners == OffsetCorners::Rounded {
        if let Some(grown) = super::convex_erosion::horn_torus_growth(source, distance) {
            return Ok(grown);
        }
    }
    // A right prism over a smooth convex profile grows by its parts, the
    // rims' tubes fitted about the profile.
    if corners == OffsetCorners::Rounded && distance > 0.0 {
        if let Some(grown) = super::prism_growth::prism_growth(source, distance) {
            return Ok(grown);
        }
    }
    // A solid of revolution grows by its half-section's growth revolved,
    // exact, ahead of the pipeline and the blend that rounds its rims.
    if corners == OffsetCorners::Rounded && distance > 0.0 {
        if let Some(grown) = super::revolved_parallel::revolved_parallel(source, distance) {
            return Ok(grown);
        }
    }
    // A convex body of planes, cylinders and spheres whose sharp edges are
    // closed loops grows exactly by its moved faces and the pipe about each
    // source edge (`pipe_parallel`), ahead of the pipeline whose blend marches
    // those same rounds.
    if corners == OffsetCorners::Rounded && distance > 0.0 {
        if let Some(grown) = super::pipe_parallel::pipe_parallel(source, distance) {
            return Ok(grown);
        }
    }
    offset_solid_joined_rest(source, distance, corners)
}

/// [`offset_solid_joined`] after the pipe-first lane.
fn offset_solid_joined_rest(
    source: &BrepSolid,
    distance: f64,
    corners: OffsetCorners,
) -> Result<OffsetShellResultRecord, KernelRefusal> {
    // A concave rounded corner the growth passes: the sharp-cornered body's
    // growth with the tubes about the corners' arcs.
    if corners == OffsetCorners::Rounded && distance > 0.0 {
        if let Some(grown) = super::corner_tubes::corner_tubes_growth(source, distance) {
            return Ok(grown);
        }
    }
    if corners == OffsetCorners::Rounded && distance > 0.0 {
        if let Some(grown) = grown_across_reflex_edges(source, distance) {
            return Ok(grown);
        }
    }
    // A right prism over a polygon whose shrink drops an edge or splits the
    // body: the planar erosion extruded, exact and without a boolean
    // A solid of revolution over a polygon
    // section likewise has its section eroded and revolved.
    if corners == OffsetCorners::Rounded && distance < 0.0 {
        if let Some(eroded) = super::revolved_curved_erosion::eroded_to_axis_points(source, -distance) {
            return Ok(eroded);
        }
        if crate::switch!("BREP_REVOLVED_TIP_EROSION", true) {
            if let Some(eroded) = super::revolved_parallel::tip_cavity(source, -distance) {
                if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                    eprintln!("revolved tip erosion: shrunk past the spherical cap");
                }
                return Ok(eroded);
            }
        }
        if let Some(eroded) = super::prism_erosion::prism_erosion(source, distance, true) {
            return Ok(eroded);
        }
        if let Some(eroded) = super::revolved_erosion::revolved_erosion(source, distance, true) {
            return Ok(eroded);
        }
    }
    if distance < 0.0 || corners == OffsetCorners::Sharp {
        let rounded = corners == OffsetCorners::Rounded;
        if let Some(section) = super::planar_shell::sections::try_build(source, &[], -distance, rounded) {
            // For a convex shrink no reflex join needs a rolling ball.
            if !rounded || super::rim_witness::rim_witness_refusal(source, &section.solid, distance).is_none() {
                return Ok(section);
            }
        }
    }
    let widened_before = super::outward_side_widen::widened_count();
    let sharp_body = || offset_body(source, &[], -distance, Body::Whole, "offset_solid");
    let sharp = if corners == OffsetCorners::Rounded && distance < 0.0 { super::pipeline::without_coincident_merge(sharp_body) } else { sharp_body() };
    let sharp = match sharp {
        // A rounded growth whose sharp body was assembled only because a
        // curved face's side was widened (`outward_side_widen`) used to be
        // refused there and built by the revolved-parallel lane, which is
        // exact; a solid of revolution keeps that lane, and any other body
        // (the lane declines it) rounds the sharp body.
        Ok(_) if corners == OffsetCorners::Rounded
            && distance > 0.0
            && super::outward_side_widen::widened_count() != widened_before
            && super::revolved_parallel::revolved_parallel(source, distance).is_some() =>
        {
            return Ok(super::revolved_parallel::revolved_parallel(source, distance).unwrap());
        }
        Ok(sharp) => sharp,
        Err(error) => {
            if corners == OffsetCorners::Rounded {
                if let Some(eroded) = super::prism_erosion::prism_erosion(source, distance, false) {
                    return Ok(eroded);
                }
                if distance < 0.0 {
                    if let Some(eroded) = super::revolved_erosion::revolved_erosion(source, distance, false) {
                        return Ok(eroded);
                    }
                    // Curved sides the polygon eroder does not read
                    //.
                    if let Some(eroded) = super::revolved_curved_erosion::revolved_curved_erosion(source, distance) {
                        return Ok(eroded);
                    }
                    // A convex body of planes and spheres: its faces' regions
                    // shrunk and met.
                    if let Some(eroded) = super::convex_erosion::convex_erosion(source, distance) {
                        return Ok(eroded);
                    }
                }
                if let Some(grown) = grown_by_pieces(source, distance)? {
                    return Ok(grown);
                }
                if let Some(grown) = super::revolved_parallel::revolved_parallel(source, distance) {
                    return Ok(grown);
                }
                if let Some(grown) = super::pipe_parallel::pipe_parallel(source, distance) {
                    return Ok(grown);
                }
            }
            // A right prism shrunk past its profile's curvature: the trimmed
            // inward offset extruded between the moved caps (sharp and rounded
            // joins agree on a convex prism's shrink).
            if distance < 0.0 {
                if let Some(shrunk) = super::prism_parallel::prism_parallel(source, distance)? {
                    return Ok(shrunk);
                }
            }
            if crate::switch!("BREP_OFFSET_THIN_SKIN_BAND", true) && corners == OffsetCorners::Sharp {
                if let Some(grown) = super::prism_erosion::outward_open_loop::sharp(source, distance, &error) {
                    return Ok(grown);
                }
            }
            return Err(error);
        }
    };
    match corners {
        OffsetCorners::Sharp => {
            if crate::switch!("BREP_OFFSET_SHARP_WITNESS", true) {
                if let Some(departure) = super::sharp_witness::departure(source, &sharp.solid, distance) {
                    return Err(KernelRefusal::unsupported(
                        KernelStage::Validate,
                        "offset_sharp_departure",
                        format!(
                            "offset_solid: the sharp offset by {distance} is bounded by the moved faces alone, and in the body \
                             built {departure}; refusing rather than returning it"
                        ),
                    ));
                }
            }
            Ok(sharp)
        }
        OffsetCorners::Rounded => match round_offset_joins(sharp, distance, JoinSource::Body(source)) {
            Ok(rounded) => Ok(rounded),
            // A shrink whose rounds the blend cannot build: the exact erosion
            // lanes the pipeline’s refusal is offered.
            Err(error) if distance < 0.0 => super::prism_erosion::prism_erosion(source, distance, false)
                .or_else(|| super::revolved_erosion::revolved_erosion(source, distance, false))
                .or_else(|| super::revolved_curved_erosion::revolved_curved_erosion(source, distance))
                .or_else(|| super::convex_erosion::convex_erosion(source, distance))
                .ok_or(error),
            // A mitred body cannot carry the ball over a vertex of degree four
            // or more; a convex polyhedron's parallel body is built directly.
            Err(error) => match crate::blend::convex_parallel::convex_polyhedron_parallel(source, distance) {
                Ok(Some((solid, images))) if solid.validate().is_empty() => {
                    let face_images = images
                        .into_iter()
                        .map(|image| OffsetShellFaceImageRecord { role: OffsetFaceRole::Offset, source_face_id: image.unwrap_or(0) })
                        .collect();
                    Ok(OffsetShellResultRecord { solid, face_images })
                }
                _ => super::revolved_parallel::revolved_parallel(source, distance)
                    .or_else(|| super::pipe_parallel::pipe_parallel(source, distance))
                    .ok_or(error),
            },
        },
    }
}



/// The ROUNDED growth of a body whose own offset body the pipeline could not
/// assemble, as the union of its pieces' growths: the parallel body of a
/// union is the union of the parallel bodies, `(A ∪ B) ⊕ D = (A ⊕ D) ∪
/// (B ⊕ D)`, for any pieces whose union is the body.
///
/// Cause (a drum with a groove 1.6 wide grown by 1, brep-bench
/// offset/grooved-drum-grown): the groove's walls offset across each other,
/// "a skin partly shadowed that way is not yet assembled", and even assembled
/// the sharp body would have no groove left to round, while the case's notch
/// is the two tori about the groove's outer rims. Cut at the planes of its
/// planar faces the drum is three cylinders; each grows by the pipeline's own
/// rounded offset, and their union carries the notch where the two rim tori
/// cross.
///
/// The cuts are chosen by [`thin_pair_planes`] (the planes parallel to a pair
/// of planar faces whose offsets cross), each kept only where it divides a
/// piece (`split_solid_by_plane`). A SHRINK runs the same construction on the
/// body's complement in a frame box ([`shrunk_by_pieces`]). Every piece must
/// grow and the union must validate; anything else declines and the
/// pipeline's own refusal stands. The faces are all `Offset` images with
/// `source_face_id` 0, as the rounded caps are: a face of the union may carry
/// the growth of several source faces' pieces.
///
/// A decline is `Ok(None)`; the one refusal that comes through is a shrink
/// whose grown complement covers the whole body, which is the answer itself.
fn grown_by_pieces(source: &BrepSolid, distance: f64) -> Result<Option<OffsetShellResultRecord>, KernelRefusal> {

    match grown_by_pieces_impl(source, distance) {
        Ok(result) => Ok(result),
        Err(error) if matches!(&error.class, crate::RefusalClass::IllPosed { what } if what == "offset_solid_shrinks_to_nothing") => Err(error),
        Err(error) => {
            os_debug!("grow by pieces declined: {error}");
            Ok(None)
        }
    }
}

fn grown_by_pieces_impl(source: &BrepSolid, distance: f64) -> Result<Option<OffsetShellResultRecord>, KernelRefusal> {
    if distance < 0.0 {
        return shrunk_by_pieces(source, -distance);
    }
    let Some(sets) = thin_pair_planes(source, distance, true)? else {
        return Ok(None);
    };
    let mut answer = None;
    for planes in &sets {
        match grown_union(source, planes, distance) {
            Ok(Some(solid)) => {
                answer = Some(solid);
                break;
            }
            Ok(None) => {}
            Err(error) => os_debug!("grow by pieces: {} plane(s) declined: {error}", planes.len()),
        }
    }
    let Some(solid) = answer else {
        return Ok(None);
    };
    let face_images = solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .map(|_| OffsetShellFaceImageRecord { role: OffsetFaceRole::Offset, source_face_id: 0 })
        .collect();
    Ok(Some(OffsetShellResultRecord { solid, face_images }))
}

#[path = "reflex_crease.rs"]
mod reflex_crease;

#[derive(Clone, Copy)]
enum JoinSource<'a> {
    Body(&'a BrepSolid),
    Piece,
    ComplementPiece,
}

/// Roll the sharp body's joins that the ball of radius `|distance|` rounds:
/// the convex edges of an outward offset, the concave edges of an inward one.
/// A body with no such edge is already the parallel body and is returned as
/// it is. Provenance: a face still on a sharp-body surface keeps that face's
/// image; a cap (a cylinder, torus or corner ball the blend built, which lies
/// on no offset face) is an `Offset` image with `source_face_id` 0, because it
/// rounds a JOIN between source faces and has no single source face.
///
/// Every join is rounded at `|distance|` exactly, or the body is refused: the
/// fillet's radius relief (a locally reduced radius where the ball folds) is
/// held off, since a relieved join is not the parallel body. The rims of
/// bores wider than the growth (`source` given) are left sharp and their
/// cusps carved instead ([`super::bore_dimples::carve_wide_rims`]): the
/// rim's ball there runs round a circle smaller than itself, which the
/// blend's march reads as a fold.
fn round_offset_joins(
    sharp: OffsetShellResultRecord,
    distance: f64,
    input: JoinSource<'_>,
) -> Result<OffsetShellResultRecord, KernelRefusal> {
    let source = match input {
        JoinSource::Body(body) => Some(body),
        JoinSource::Piece | JoinSource::ComplementPiece => None,
    };
    let wanted_convex = distance > 0.0;
    let rims = match source {
        Some(source) if wanted_convex => super::bore_dimples::wide_bore_rims(source, distance),
        _ => Vec::new(),
    };
    let scale = crate::solid_scale(&sharp.solid).max(1.0);
    let tolerance = 1e-7 * scale;
    // A shrink also grows pieces, but those pieces are cutters. Their
    // frame and cut edges need not survive subtraction. A reflex corner
    // there is insufficient evidence of a crease on the requested body.
    let mut corners = (wanted_convex && !matches!(input, JoinSource::ComplementPiece) && crate::switch!("BREP_OFFSET_REFLEX_CREASE", true))
        .then(|| reflex_crease::Corners::new(scale));
    let midpoints = sharp_join_midpoints(&sharp.solid, wanted_convex, corners.as_mut(), |point| {
        !rims.iter().any(|rim| rim.holds(point, distance, tolerance))
    })?;
    if let Some(vertex) = corners.as_ref().and_then(reflex_crease::Corners::at_risk) {
        if reflex_crease::needs_crease(source)? {
            return reflex_crease::recover(source, distance, vertex);
        }
    }
    if midpoints.is_empty() && rims.is_empty() {
        return Ok(sharp);
    }
    let rounded = if midpoints.is_empty() {
        Ok(sharp.solid.clone())
    } else {
        let _no_relief = crate::blend::relief::Relieving::enter();
        // The joins round as they did before the ridden rim was the fillet's
        // default: an offset is not a fillet the user chose a rim for.
        crate::fillet::with_clipped_rims(|| fillet_edges(&sharp.solid, &midpoints, None, distance.abs(), false, None))
    };
    let solid = rounded
        .and_then(|rounded| {
            if rims.is_empty() {
                return Ok(rounded);
            }
            super::bore_dimples::carve_wide_rims(&rounded, &rims, distance).map_err(|reason| {
                KernelRefusal::unsupported(KernelStage::Refine, "offset_wide_bore_rim", format!("offset_solid: a bore rim's cusp could not be carved: {reason}"))
            })
        })
        .map_err(|error| {
            error.with_message(|message| {
                format!(
                    "offset_solid: the rounded joins of the offset body could not be built \
                     ({} edge(s) at radius {:.6}): {message}",
                    midpoints.len(),
                    distance.abs()
                )
            })
        })?;
    let operands = sharp
        .solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .zip(&sharp.face_images)
        .map(|(face, image)| (face, image.clone()))
        .collect::<Vec<_>>();
    let cap = OffsetShellFaceImageRecord {
        role: OffsetFaceRole::Offset,
        source_face_id: 0,
    };
    let face_images = provenance_by_surface(&solid, &operands, Some(&cap))?;
    Ok(OffsetShellResultRecord { solid, face_images })
}

/// Per-face provenance of a body whose faces lie on its operands' surfaces (a
/// boolean result, a blend's untouched faces): each result face takes the
/// image of the FIRST operand face whose surface carries an interior point of
/// it and whose trim contains that point's foot. Operands are matched in the
/// order given, so a coincident pair (a held face and the opening it copies)
/// resolves to whichever is listed first. A face on no operand surface takes
/// `unmatched`, or refuses by name when there is none.
pub(super) fn provenance_by_surface(
    result: &BrepSolid,
    operands: &[(&FaceRecord, OffsetShellFaceImageRecord)],
    unmatched: Option<&OffsetShellFaceImageRecord>,
) -> Result<Vec<OffsetShellFaceImageRecord>, KernelRefusal> {
    provenance_or(result, operands, |_| unmatched.cloned())
}

fn provenance_or(
    result: &BrepSolid,
    operands: &[(&FaceRecord, OffsetShellFaceImageRecord)],
    unmatched: impl Fn(&FaceRecord) -> Option<OffsetShellFaceImageRecord>,
) -> Result<Vec<OffsetShellFaceImageRecord>, KernelRefusal> {
    let band = 1e-6 * crate::solid_scale(result).max(1.0);
    let mut images = Vec::new();
    for face in result.shells.iter().flat_map(|shell| &shell.faces) {
        let seeds = super::source_seeds(result, face.id)?;
        let seed = seeds[0];
        let point = face.surface.evaluate(seed.x, seed.y).or_refuse(KernelStage::Sew, "evaluate")?;
        let mut found = None;
        for (operand, image) in operands {
            let Ok(foot) = project_point_to_surface(&operand.surface, point) else { continue };
            if foot.distance > band {
                continue;
            }
            let inside = super::parameter_point_in_face(operand, Vec2 { x: foot.u, y: foot.v }, 1e-8)
                .is_ok_and(|class| class != PolygonClass::Outside);
            if inside {
                found = Some(image.clone());
                break;
            }
        }
        match found.or_else(|| unmatched(face)) {
            Some(image) => images.push(image),
            None => {
                return Err(KernelRefusal::internal(
                    KernelStage::Sew,
                    "offset_shell_provenance_lost",
                    format!(
                        "offset_shell: result face {} at ({:.4}, {:.4}, {:.4}) lies on no operand face",
                        face.id, point.x, point.y, point.z
                    ),
                ))
            }
        }
    }
    Ok(images)
}

/// Midpoints of the SHARP edges of `solid` whose convexity is `convex`: an
/// edge bordering two different faces whose outward normals differ there, read
/// at the edge midpoint. Tangent junctions (a blend face meeting its support)
/// and face-local seams are not joins and are skipped.
fn sharp_join_midpoints(
    solid: &BrepSolid,
    convex: bool,
    mut corners: Option<&mut reflex_crease::Corners>,
    selected: impl Fn(Vec3) -> bool,
) -> Result<Vec<Vec3>, KernelRefusal> {
    // Cosine of the dihedral angle above which two faces read as tangent.
    const TANGENT_COSINE: f64 = 1.0 - 1e-6;
    let faces = solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .collect::<Vec<_>>();
    let mut uses = HashMap::<u64, Vec<(&FaceRecord, bool)>>::default();
    for face in &faces {
        for coedge in face.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
            uses.entry(coedge.edge_id).or_default().push((face, coedge.forward));
        }
    }
    let mut midpoints = Vec::new();
    for edge in &solid.edges {
        if edge.degenerate {
            continue;
        }
        let Some(pair) = uses.get(&edge.id) else { continue };
        if pair.len() != 2 || pair[0].0.id == pair[1].0.id {
            continue;
        }
        let Some(is_convex) = edge_is_convex_join(edge, pair[0], pair[1].0, TANGENT_COSINE)? else { continue };
        if is_convex == convex {
            let point = edge.curve.evaluate(0.5 * (edge.t0 + edge.t1)).or_refuse(KernelStage::Classify, "evaluate")?;
            if selected(point) {
                midpoints.push(point);
                if let Some(corners) = corners.as_deref_mut() {
                    corners.round(edge);
                }
            }
        } else if let Some(corners) = corners.as_deref_mut() {
            corners.reflex(edge, pair[0].0, pair[1].0)?;
        }
    }
    Ok(midpoints)
}

/// `Some(true)` for a convex join, `Some(false)` for a concave one, `None` for
/// a tangent junction. With `t` the direction the first face's coedge runs
/// along the edge and `n_a` that face's outward normal, `n_a × t` points into
/// the first face; the join is convex when the second face's outward normal
/// points away from there.
pub(super) fn edge_is_convex_join(
    edge: &EdgeRecord,
    (first, first_forward): (&FaceRecord, bool),
    second: &FaceRecord,
    tangent_cosine: f64,
) -> Result<Option<bool>, KernelRefusal> {
    let t = 0.5 * (edge.t0 + edge.t1);
    let derivatives = edge.curve.derivatives(t, 1).or_refuse(KernelStage::Classify, "derivatives")?;
    let point = derivatives[0];
    let mut tangent = derivatives[1].normalized().or_refuse(KernelStage::Classify, "normalized")?;
    if !first_forward {
        tangent = tangent.scale(-1.0);
    }
    let normal_a = outward_normal_at(first, point)?;
    let normal_b = outward_normal_at(second, point)?;
    if normal_a.dot(normal_b) >= tangent_cosine {
        return Ok(None);
    }
    Ok(Some(normal_b.dot(normal_a.cross(tangent)) < 0.0))
}

fn outward_normal_at(face: &FaceRecord, point: Vec3) -> Result<Vec3, KernelRefusal> {
    let foot = project_point_to_surface(&face.surface, point).or_refuse(KernelStage::Classify, "project_point_to_surface")?;
    super::face_normal(face, foot.u, foot.v)
}

// ---------------------------------------------------------------------------
// Shell as a boolean
// ---------------------------------------------------------------------------

/// The textbook shell: the offset body with the opening faces HELD (copied at
/// distance zero, so they cancel in the difference), then `source − body` for
/// an inward shell and `body − source` for an outward one. The walls at the
/// openings come out of the boolean. `distance` carries `offset_shell`'s sign
/// (positive inward).
///
/// This is the lane `offset_shell` falls back to when its direct construction
/// refuses by one of its own names (`direct_refusal_takes_the_boolean_lane`);
/// it is public so the two can be compared on any fixture. The result's
/// `face_images` are read back from the operands by surface
/// (`provenance_by_surface`): `Offset` for a face of the body's skins,
/// `Wall` for a held opening face, `Source` for a face of the source.
pub fn offset_shell_by_boolean(
    source: &BrepSolid,
    opening_face_ids: &[u64],
    distance: f64,
) -> Result<OffsetShellResultRecord, KernelRefusal> {
    if let Some(scaled) = crate::rescale::ScaledOffset::of(source, distance, "offset_shell")? {
        let mut record = offset_shell_by_boolean(&scaled.source, opening_face_ids, scaled.distance)
            .map_err(|error| scaled.refusal(error))?;
        record.solid = scaled.back(&record.solid, "offset_shell")?;
        return Ok(record);
    }
    if opening_face_ids.is_empty() {
        return Err(KernelRefusal::input(
            KernelStage::Collect,
            "offset_shell_no_opening",
            "offset_shell: at least one opening face is required",
        ));
    }
    let body = offset_body(source, opening_face_ids, distance, Body::Whole, "offset_shell_by_boolean")
        .or_else(|error| {
            if !direct_refusal_takes_the_boolean_lane(&error) {
                return Err(error);
            }
            let result = super::joint_offset::build(source, opening_face_ids, distance);
            if let Err(reason) = &result {
                os_debug!("joint offset refused: {reason}");
            }
            result.map_err(|_| error)
        })?;
    let (kept, removed) = if distance > 0.0 { (source, &body.solid) } else { (&body.solid, source) };
    let solid = boolean_operation(kept, removed, BooleanOperation::Subtract, &BooleanOptions::default())
        .map_err(|error| {
            error.with_message(|message| {
                format!("offset_shell: the boolean lane's difference could not be built: {message}")
            })
        })?;
    // The body's faces first, so the ring on a held face's plane reads as
    // that face's `Wall` rather than as the coincident source opening.
    let mut operands = body
        .solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .zip(&body.face_images)
        .map(|(face, image)| (face, image.clone()))
        .collect::<Vec<_>>();
    operands.extend(source.shells.iter().flat_map(|shell| &shell.faces).map(|face| {
        (
            face,
            OffsetShellFaceImageRecord {
                role: OffsetFaceRole::Source,
                source_face_id: face.id,
            },
        )
    }));
    let face_images = if crate::switch!("BREP_SHELL_ANNULUS_OWNER", true)
        && distance < 0.0 && super::pipeline::trim_bore_seam_on()
    {
        provenance_or(&solid, &operands, |face| {
            annulus_owner::identify(&solid, face, source, opening_face_ids, &body, -distance)
        })?
    } else {
        provenance_by_surface(&solid, &operands, None)?
    };
    Ok(OffsetShellResultRecord { solid, face_images })
}

#[path = "annulus_owner.rs"]
mod annulus_owner;

#[path = "torus_band.rs"]
mod torus_band;

/// The CLOSED hollow, a shell with no openings (an
/// empty face list). The offset body, the whole source grown or shrunk
/// with sharp joins, against the source: `source − body` inward and
/// `body − source` outward, so the result is the outer shell and the inner
/// void's shell, with the walls of the band between them. `distance` carries
/// `offset_shell`'s sign (positive inward). `face_images` are read back from
/// the operands by surface as in [`offset_shell_by_boolean`]: `Offset` for the
/// body's faces, `Source` for the source's.
///
/// The construction checks itself: the result is exactly two shells and its
/// volume is the difference of the operands' volumes.
pub fn offset_shell_closed(source: &BrepSolid, distance: f64) -> Result<OffsetShellResultRecord, KernelRefusal> {
    if let Some(scaled) = crate::rescale::ScaledOffset::of(source, distance, "offset_shell_closed")? {
        let mut record = offset_shell_closed(&scaled.source, scaled.distance).map_err(|error| scaled.refusal(error))?;
        record.solid = scaled.back(&record.solid, "offset_shell_closed")?;
        return Ok(record);
    }
    if super::planar_shell::extended_inward() && distance > super::MINIMUM_DISTANCE {
        if let Some(record) = super::planar_shell::closed::try_build(source, distance) {
            if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                eprintln!("inward planar extension openings=0");
            }
            return Ok(record);
        }
    }
    if crate::switch!("BREP_SHELL_TORUS_BAND", true) {
        if let Some(record) = torus_band::try_build(source, distance) {
            if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                eprintln!("closed torus band built");
            }
            return Ok(record);
        }
    }
    if crate::switch!("BREP_REVOLVED_TIP_CAVITY", true) {
        let trial = super::revolved_parallel::tip_cavity(source, distance)
            .and_then(|inner| closed_band(source, distance, inner).ok())
            .filter(|record| record.solid.validate().is_empty());
        if let Some(record) = trial {
            if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                eprintln!("revolved tip cavity: hollowed beyond the spherical cap");
            }
            return Ok(record);
        }
    }
    if let Some(record) = super::revolved_curved_erosion::eroded_to_axis_points(source, distance)
        .and_then(|inner| closed_band(source, distance, inner).ok())
        .filter(|record| record.solid.validate().is_empty())
    {
        if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
            eprintln!("closed hollow ending in points on the axis");
        }
        return Ok(record);
    }
    let body = offset_body(source, &[], distance, Body::Whole, "offset_shell_closed")?;
    closed_band(source, distance, body)
}

fn closed_band(source: &BrepSolid, distance: f64, body: OffsetShellResultRecord) -> Result<OffsetShellResultRecord, KernelRefusal> {
    let (kept, removed) = if distance > 0.0 { (source, &body.solid) } else { (&body.solid, source) };
    let solid = boolean_operation(kept, removed, BooleanOperation::Subtract, &BooleanOptions::default())
        .map_err(|error| {
            error.with_message(|message| format!("offset_shell: the closed hollow's difference could not be built: {message}"))
        })?;
    check_closed_volume(kept, removed, &solid)?;
    let mut operands = body
        .solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .zip(&body.face_images)
        .map(|(face, image)| (face, image.clone()))
        .collect::<Vec<_>>();
    operands.extend(source.shells.iter().flat_map(|shell| &shell.faces).map(|face| {
        (face, OffsetShellFaceImageRecord { role: OffsetFaceRole::Source, source_face_id: face.id })
    }));
    let face_images = provenance_by_surface(&solid, &operands, None)?;
    Ok(OffsetShellResultRecord { solid, face_images })
}

pub(super) fn check_closed_volume(kept: &BrepSolid, removed: &BrepSolid, solid: &BrepSolid) -> Result<(), KernelRefusal> {
    let volume = |solid: &BrepSolid| {
        crate::solid_mass_properties(solid)
            .map(|properties| properties.volume)
            .or_refuse(KernelStage::Validate, "solid_mass_properties")
    };
    let expected = volume(kept)? - volume(removed)?;
    let measured = volume(solid)?;
    if solid.shells.len() != 2 || !(expected > 0.0) || !((measured - expected).abs() <= 1e-9 * expected) {
        return Err(KernelRefusal::internal(
            KernelStage::Validate,
            "offset_shell_closed_hollow",
            format!(
                "offset_shell: the closed hollow is not the band between its operands ({} shells, volume {measured} against {expected})",
                solid.shells.len()
            ),
        ));
    }
    Ok(())
}

/// Whether a refusal of the direct pipeline is one of its OWN named
/// inabilities, the ones the boolean recipe can answer differently: an
/// `offset_shell_*` unsupported-geometry or internal refusal, or the
/// assembler's typed non-integral-genus and degenerate-arrangement refusals
/// that `cause_in_front` carries a shell cause through. Input refusals
/// (distance, foreign opening, no retained face) and soundness refusals are
/// not: the first name a caller's mistake, the second a body that must not be
/// shipped by any route.
pub fn direct_refusal_takes_the_boolean_lane(refusal: &KernelRefusal) -> bool {
    match &refusal.class {
        RefusalClass::UnsupportedGeometry { what } | RefusalClass::Internal { what } => {
            what.starts_with("offset_shell_")
        }
        RefusalClass::NonIntegralGenus { .. } => {
            refusal.message.starts_with("offset_shell")
                || refusal.message.starts_with("boolean assembly:")
        }
        RefusalClass::DegenerateArrangement { .. } => refusal.message.starts_with("offset_shell"),
        _ => false,
    }
}

/// The cut planes: every planar face's plane parallel to a THIN PAIR, two
/// planar faces with opposite outward normals closer than `2·amount` that face
/// each other across void (`grow`) or across material (shrink) — the pair
/// whose offsets cross. Deduplicated. Two sets are offered in turn: every
/// planar face's plane parallel to a thin pair, then the thin pairs' own
/// planes alone (when fewer), because the boolean that unions the grown
/// pieces can fail on where one set's pieces meet and not the other's (the
/// dumbbell's complement cut at all four y planes left sliver edges where the
/// neck-mouth rounds of adjacent pieces cross). `None` when there is no thin
/// pair or every set has more than eight planes.
fn thin_pair_planes(solid: &BrepSolid, amount: f64, grow: bool) -> Result<Option<Vec<Vec<(Vec3, Vec3)>>>, KernelRefusal> {
    let band = 1e-9 * crate::solid_scale(solid).max(1.0);
    // Each planar face's plane, its OUTWARD normal.
    let mut faces: Vec<(Vec3, Vec3)> = Vec::new();
    for face in solid.shells.iter().flat_map(|shell| &shell.faces) {
        let Some((point, normal)) = super::rim_welds::planar_surface_frame(&face.surface, band)? else {
            continue;
        };
        let [u0, u1] = face.surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
        let [v0, v1] = face.surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
        let Ok(outward) = super::face_normal(face, 0.5 * (u0 + u1), 0.5 * (v0 + v1)) else {
            continue;
        };
        faces.push((point, if outward.dot(normal) < 0.0 { normal.scale(-1.0) } else { normal }));
    }
    let mut directions: Vec<Vec3> = Vec::new();
    let mut pairs: Vec<(usize, usize)> = Vec::new();
    for (index, (point, normal)) in faces.iter().enumerate() {
        for (offset, (other, other_normal)) in faces[index + 1..].iter().enumerate() {
            if normal.dot(*other_normal) > -1.0 + 1e-12 {
                continue;
            }
            // Signed gap from this face's plane to the other's, along this
            // face's outward normal: positive across void, negative across
            // material.
            let gap = other.sub(*point).dot(*normal);
            let thin = if grow { gap > band && gap < 2.0 * amount } else { gap < -band && -gap < 2.0 * amount };
            if thin {
                pairs.push((index, index + 1 + offset));
                if !directions.iter().any(|axis| axis.dot(*normal).abs() >= 1.0 - 1e-12) {
                    directions.push(*normal);
                }
            }
        }
    }
    if directions.is_empty() {
        return Ok(None);
    }
    let push = |planes: &mut Vec<(Vec3, Vec3)>, point: Vec3, normal: Vec3| {
        let seen = planes
            .iter()
            .any(|(other, axis)| axis.dot(normal).abs() >= 1.0 - 1e-12 && point.sub(*other).dot(*axis).abs() <= band);
        if !seen {
            planes.push((point, normal));
        }
    };
    let mut parallel: Vec<(Vec3, Vec3)> = Vec::new();
    for (point, normal) in &faces {
        if directions.iter().any(|axis| axis.dot(*normal).abs() >= 1.0 - 1e-12) {
            push(&mut parallel, *point, *normal);
        }
    }
    let mut paired: Vec<(Vec3, Vec3)> = Vec::new();
    for (first, second) in &pairs {
        push(&mut paired, faces[*first].0, faces[*first].1);
        push(&mut paired, faces[*second].0, faces[*second].1);
    }
    let mut sets = Vec::new();
    if parallel.len() <= 8 {
        sets.push(parallel.clone());
    }
    if paired.len() <= 8 && paired.len() < parallel.len() {
        sets.push(paired);
    }
    Ok((!sets.is_empty()).then_some(sets))
}

/// `solid` cut by every plane that divides a piece of it.
fn cut_by_planes(solid: &BrepSolid, planes: &[(Vec3, Vec3)]) -> Vec<BrepSolid> {
    let mut pieces = vec![solid.clone()];
    for (point, normal) in planes {
        let mut next = Vec::with_capacity(pieces.len() * 2);
        for piece in pieces {
            match crate::split_solid_by_plane(&piece, *point, *normal) {
                Ok((below, above)) => {
                    next.push(below);
                    next.push(above);
                }
                Err(_) => next.push(piece),
            }
        }
        pieces = next;
    }
    pieces
}

/// The SHRINK by `amount` through the complement: `S ⊖ D = S − ((F − S) ⊕ D)`
/// for a frame box `F` reaching past `S` by more than `amount`, where the
/// complement's growth is the union of its pieces' growths, the pieces cut at
/// the planes of `S`'s planar faces.
///
/// Cause (a drum with a flange 1.6 thick shrunk by 1, brep-bench
/// offset/flanged-drum-shrunk): the flange's two faces offset across each
/// other ("a skin partly shadowed that way is not yet assembled"), and the
/// low ridge the case reads is the two concave tori about the flange's inner
/// rims, which the complement's pieces carry as the rounds of their own
/// convex rims.
fn shrunk_by_pieces(source: &BrepSolid, amount: f64) -> Result<Option<OffsetShellResultRecord>, KernelRefusal> {
    let Some(sets) = thin_pair_planes(source, amount, false)? else {
        return Ok(None);
    };
    let mut low = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut high = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for face in source.shells.iter().flat_map(|shell| &shell.faces) {
        for control in face.surface.control_points.iter().flatten() {
            let Ok(point) = control.point() else { return Ok(None) };
            low = Vec3::new(low.x.min(point.x), low.y.min(point.y), low.z.min(point.z));
            high = Vec3::new(high.x.max(point.x), high.y.max(point.y), high.z.max(point.z));
        }
    }
    let margin = 3.0 * amount;
    let corner = low.sub(Vec3::new(margin, margin, margin));
    let size = high.sub(low).add(Vec3::new(2.0 * margin, 2.0 * margin, 2.0 * margin));
    let frame = crate::make_box_brep(corner, size.x, size.y, size.z).or_refuse(KernelStage::Refine, "make_box_brep")?;
    let options = BooleanOptions::default();
    let outside = boolean_operation(&frame, source, BooleanOperation::Subtract, &options)?;
    let mut answer = None;
    // Each plane set's grown pieces, kept for the subtraction below: growing
    // them is most of a set's cost (a cut, a sharp offset and a rounding per
    // piece), and the subtraction reads exactly the pieces the union did.
    let mut grown_sets: Vec<Result<Option<Vec<BrepSolid>>, KernelRefusal>> = Vec::with_capacity(sets.len());
    for planes in &sets {
        let grown = grown_pieces(&outside, planes, amount, JoinSource::ComplementPiece);
        let attempt = match &grown {
            Ok(Some(grown)) => union_of_grown(grown),
            Ok(None) => Ok(None),
            Err(error) => Err(error.clone()),
        }
        .and_then(|reach| match reach {
            Some(reach) => boolean_operation(source, &reach, BooleanOperation::Subtract, &options).map(Some),
            None => Ok(None),
        });
        grown_sets.push(grown);
        match attempt {
            Ok(Some(solid)) if solid.validate().is_empty() => {
                answer = Some(solid);
                break;
            }
            Ok(_) => {}
            Err(error) => os_debug!("shrink by pieces: {} plane(s) declined: {error}", planes.len()),
        }
    }
    if answer.is_none() {
        for (planes, grown) in sets.iter().zip(grown_sets) {
            match grown.and_then(|grown| subtracted_one_by_one(source, grown)) {
                Ok(Some(solid)) => {
                    answer = Some(solid);
                    break;
                }
                Ok(None) => {}
                Err(error) => os_debug!("shrink by subtraction: {} plane(s) declined: {error}", planes.len()),
            }
        }
    }
    let Some(solid) = answer else {
        return Ok(None);
    };
    // The grown complement covering the whole body is the shrink's answer
    // "nothing", and an empty solid validates: it is refused by name, never
    // returned as a body (the elliptic cylinder shrunk by 6 once read as a
    // solid of no faces).
    if solid.shells.iter().all(|shell| shell.faces.is_empty()) {
        return Err(KernelRefusal::ill_posed(KernelStage::Refine, "offset_solid_shrinks_to_nothing", format!(
            "offset_solid: the shrink by {amount:.6} leaves nothing: the complement grown by that much covers the whole body"
        )));
    }
    let face_images = solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .map(|_| OffsetShellFaceImageRecord { role: OffsetFaceRole::Offset, source_face_id: 0 })
        .collect();
    Ok(Some(OffsetShellResultRecord { solid, face_images }))
}

/// `solid` cut at `planes`, each piece grown by `amount` with rounded joins,
/// and the growths' union; `None` when the planes leave one piece or the
/// union does not validate.
fn grown_union(solid: &BrepSolid, planes: &[(Vec3, Vec3)], amount: f64) -> Result<Option<BrepSolid>, KernelRefusal> {
    let Some(grown) = grown_pieces(solid, planes, amount, JoinSource::Piece)? else {
        return Ok(None);
    };
    union_of_grown(&grown)
}

/// The union of grown pieces; `None` when it does not validate.
fn union_of_grown(grown: &[BrepSolid]) -> Result<Option<BrepSolid>, KernelRefusal> {
    let union = crate::boolean_operation_nary(grown, BooleanOperation::Union)?;
    Ok(union.validate().is_empty().then_some(union))
}

/// `solid` cut at `planes`, each piece grown by `amount` with rounded joins;
/// `None` when the planes leave one piece.
fn grown_pieces(
    solid: &BrepSolid,
    planes: &[(Vec3, Vec3)],
    amount: f64,
    input: JoinSource<'_>,
) -> Result<Option<Vec<BrepSolid>>, KernelRefusal> {
    let pieces = cut_by_planes(solid, planes);
    if pieces.len() < 2 {
        return Ok(None);
    }
    os_debug!("by pieces: {} plane(s) cut the body into {} piece(s)", planes.len(), pieces.len());
    let mut grown = Vec::with_capacity(pieces.len());
    for (index, piece) in pieces.iter().enumerate() {
        let sharp = offset_body(piece, &[], -amount, Body::Whole, "offset_solid_piece")
            .map_err(|error| error.with_message(|message| format!("piece {index}: {message}")))?;
        grown.push(round_offset_joins(sharp, amount, input)?.solid);
    }
    Ok(Some(grown))
}

/// `source` less each of the grown pieces `grown` in turn (`None` when there
/// are none, as [`grown_pieces`] gives none for a set leaving one piece, or
/// when the result does not validate).
fn subtracted_one_by_one(source: &BrepSolid, grown: Option<Vec<BrepSolid>>) -> Result<Option<BrepSolid>, KernelRefusal> {
    let Some(grown) = grown else {
        return Ok(None);
    };
    let options = BooleanOptions::default();
    let mut body = source.clone();
    for (index, piece) in grown.iter().enumerate() {
        body = boolean_operation(&body, piece, BooleanOperation::Subtract, &options)
            .map_err(|error| error.with_message(|message| format!("subtracting grown piece {index}: {message}")))?;
    }
    Ok(body.validate().is_empty().then_some(body))
}

/// The ROUNDED growth of a body with CONCAVE (reflex) edges between planar
/// faces, as the union of its pieces' growths, the pieces cut at those
/// faces' planes; `None` (and the ordinary sharp body + rounds) where the body
/// has none, or a piece or the union fails.
///
/// Cause (an L-shaped plate grown by 1, brep-bench offset/l-block-grown, read
/// volume +0.041 and area −0.061 against the closed form): the sharp body is
/// right, but where its reflex edge meets the top and bottom, the rounds of
/// the two convex edges beside it must meet in a sharp concave crease, and
/// `fillet_edges` blends that corner instead. Cut at x = 5 the plate is two
/// boxes; each grows to a rounded box exactly, and their union carries the
/// crease as the two rounds' own intersection.
fn grown_across_reflex_edges(source: &BrepSolid, distance: f64) -> Option<OffsetShellResultRecord> {
    match reflex_growth(source, distance, REFLEX_DEPTH) {
        Ok(Some(solid)) => Some(piece_growth_record(solid)),
        Ok(None) => None,
        Err(error) => {
            os_debug!("reflex by pieces declined: {error}");
            None
        }
    }
}

fn piece_growth_record(solid: BrepSolid) -> OffsetShellResultRecord {
    let face_images = solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .map(|_| OffsetShellFaceImageRecord { role: OffsetFaceRole::Offset, source_face_id: 0 })
        .collect();
    OffsetShellResultRecord { solid, face_images }
}

#[path = "overlapping_pieces.rs"]
mod overlapping_pieces;

/// Try the first decomposition of a polyhedron directly. Every leaf must
/// be convex and every union must validate. Keep the ordinary search and
/// its full budget available if any level or a subsequent corner join fails.
pub(super) fn direct_growth(source: &BrepSolid, distance: f64) -> Option<BrepSolid> {
    if crate::switch!("BREP_OFFSET_OVERLAPPING_PIECES", true) {
        if let Some(body) = overlapping_pieces::grow(source, distance) {
            return Some(body);
        }
    }
    if !crate::switch!("BREP_OFFSET_DIRECT_PIECES", true)
        || source.shells.len() != 1
        || !source.shells[0].faces.iter()
            .all(|f| matches!(f.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. })))
    {
        return None;
    }
    let planes = direct_cut_planes(source)?;
    let mut budget = REFLEX_BUDGET;
    let solid = reflex_growth_whole(source, &planes, distance, REFLEX_DEPTH, &mut budget, true).ok()??;
    // The unions can leave a cut across a flat cap. Do not trade a
    // simpler build for an extra face on the user's model.
    let solid = if split_plane(&solid)? {
        let merged = crate::merge_same_surface_faces(&solid, 1e-7).ok()?;
        if split_plane(&merged)? || !merged.validate().is_empty() {
            return None;
        }
        merged
    } else {
        solid
    };
    os_debug!("reflex by pieces: direct convex growth");
    Some(solid)
}

/// When the first cut extends two separate walls, the join between them
/// can leave a seam across both caps. Skip the speculative build in that
/// case. A repeated wall plane elsewhere need not participate in the cut.
pub(super) fn direct_cut_planes(source: &BrepSolid) -> Option<Vec<(Vec3, Vec3)>> {
    let planes = reflex_planes(source).ok()?;
    let &(point, normal) = planes.first()?;
    let band = 1e-9 * crate::solid_scale(source);
    let mut seen = false;
    for face in &source.shells.first()?.faces {
        let crate::AnalyticSurface::Plane { origin, u_dir, v_dir, .. } = face.surface.analytic()? else {
            return None;
        };
        if origin.sub(point).dot(normal).abs() <= band
            && u_dir.cross(*v_dir).normalized().ok()?.cross(normal).length() <= 1e-9
        {
            if seen {
                os_debug!("reflex by pieces: first cut extends multiple walls");
                return None;
            }
            seen = true;
        }
    }
    Some(planes)
}

/// A distinct pair of planar faces sharing an edge and a support plane.
/// Repeated use of a seam on a single face does not count.
fn split_plane(solid: &BrepSolid) -> Option<bool> {
    let mut uses = HashMap::default();
    let band = 1e-9 * crate::solid_scale(solid).max(1.0);
    for face in solid.shells.iter().flat_map(|shell| &shell.faces) {
        let Some(crate::AnalyticSurface::Plane { origin, u_dir, v_dir, .. }) = face.surface.analytic() else {
            continue;
        };
        let normal = u_dir.cross(*v_dir).normalized().ok()?;
        for coedge in face.loops.iter().flat_map(|ring| &ring.coedges) {
            if let Some((id, point, axis)) = uses.insert(coedge.edge_id, (face.id, *origin, normal)) {
                if id != face.id && normal.cross(axis).length() <= 1e-9 && origin.sub(point).dot(normal).abs() <= band {
                    return Some(true);
                }
            }
        }
    }
    Some(false)
}

/// How many times [`reflex_growth`] cuts a piece that still has reflex
/// edges again.
const REFLEX_DEPTH: usize = 6;

/// The planes of the planar faces beside each reflex (concave) edge of
/// `source`, each plane once.
fn reflex_planes(source: &BrepSolid) -> Result<Vec<(Vec3, Vec3)>, KernelRefusal> {
    let band = 1e-9 * crate::solid_scale(source).max(1.0);
    let faces = source.shells.iter().flat_map(|shell| &shell.faces).collect::<Vec<_>>();
    let mut uses = HashMap::<u64, Vec<(&FaceRecord, bool)>>::default();
    for face in &faces {
        for coedge in face.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
            uses.entry(coedge.edge_id).or_default().push((face, coedge.forward));
        }
    }
    let mut planes: Vec<(Vec3, Vec3)> = Vec::new();
    for edge in &source.edges {
        if edge.degenerate {
            continue;
        }
        let Some(pair) = uses.get(&edge.id) else { continue };
        if pair.len() != 2 || pair[0].0.id == pair[1].0.id {
            continue;
        }
        if edge_is_convex_join(edge, pair[0], pair[1].0, 1.0 - 1e-6)? != Some(false) {
            continue;
        }
        for (face, _) in pair {
            let Some((point, normal)) = super::rim_welds::planar_surface_frame(&face.surface, band)? else {
                continue;
            };
            let seen = planes
                .iter()
                .any(|(other, axis)| axis.dot(normal).abs() >= 1.0 - 1e-12 && point.sub(*other).dot(*axis).abs() <= band);
            if !seen {
                planes.push((point, normal));
            }
        }
    }
    Ok(planes)
}

/// The rounded growth of `source` as the union of its pieces' growths, cut at
/// the planes of [`reflex_planes`]; `None` when it has none or no set of them
/// builds. A piece that still has reflex
/// planes is grown the same way, at most [`REFLEX_DEPTH`] levels deep and
/// [`REFLEX_BUDGET`] plane sets in all. If recursion finds nothing, try single cuts.
fn reflex_growth(source: &BrepSolid, distance: f64, depth: usize) -> Result<Option<BrepSolid>, KernelRefusal> {
    let planes = reflex_planes(source)?;
    if planes.is_empty() {
        return Ok(None);
    }
    {
        let mut budget = REFLEX_BUDGET;
        if let Some(solid) = reflex_growth_whole(source, &planes, distance, depth, &mut budget, false)? {
            return Ok(Some(solid));
        }
        os_debug!("reflex by pieces: no set leaves every piece free of reflex edges ({} set(s) tried)", REFLEX_BUDGET - budget);
    }
    if planes.len() > 8 {
        return Ok(None);
    }
    for set in &plane_sets(&planes) {
        match grown_union(source, set, distance) {
            Ok(Some(solid)) => {
                os_debug!("reflex by pieces: {} plane(s)", set.len());
                return Ok(Some(solid));
            }
            Ok(None) => {}
            Err(error) => os_debug!("reflex by pieces: {} plane(s) declined: {error}", set.len()),
        }
    }
    Ok(None)
}

/// How many plane sets one [`reflex_growth`] tries at most, over all its
/// levels.
const REFLEX_BUDGET: usize = 24;

/// Each plane alone, then all of them when there are two to eight: one plane
/// per reflex edge is enough, and fewer pieces meet in fewer places.
fn plane_sets(planes: &[(Vec3, Vec3)]) -> Vec<Vec<(Vec3, Vec3)>> {
    let mut sets = planes.iter().map(|plane| vec![*plane]).collect::<Vec<_>>();
    if planes.len() > 1 && planes.len() <= 8 {
        sets.push(planes.to_vec());
    }
    sets
}

/// The first set of
/// `planes` whose every piece grows free of reflex planes (a piece with reflex
/// planes of its own grown again, `depth` more levels), or `None`; never a
/// piece rounded by the fillet across a reflex edge beside a planar face (one
/// between curved faces is rounded as before).
fn reflex_growth_whole(source: &BrepSolid, planes: &[(Vec3, Vec3)], distance: f64, depth: usize, budget: &mut usize, direct: bool) -> Result<Option<BrepSolid>, KernelRefusal> {
    for set in &plane_sets(planes) {
        if *budget == 0 {
            return Ok(None);
        }
        *budget -= 1;
        match reflex_union(source, set, distance, depth, budget, direct) {
            Ok(Some(solid)) => {
                os_debug!("reflex by pieces: {} plane(s), depth {depth}", set.len());
                return Ok(Some(solid));
            }
            _ if direct => return Ok(None),
            Ok(None) => {}
            Err(error) => os_debug!("reflex by pieces: {} plane(s) declined: {error}", set.len()),
        }
    }
    Ok(None)
}

/// [`grown_union`] for the recursive reflex lane: `source` cut at `planes`,
/// each disjoint lump of each piece grown on its own, a lump with reflex
/// planes by [`reflex_growth_whole`]; `None` when one of those finds nothing
/// or `depth` is spent.
fn reflex_union(source: &BrepSolid, planes: &[(Vec3, Vec3)], distance: f64, depth: usize, budget: &mut usize, direct: bool) -> Result<Option<BrepSolid>, KernelRefusal> {
    let pieces = cut_by_planes(source, planes);
    if pieces.len() < 2 {
        return Ok(None);
    }
    let lumps = pieces.iter().flat_map(solid_lumps).collect::<Vec<_>>();
    os_debug!("reflex by pieces: {} plane(s) cut the body into {} lump(s)", planes.len(), lumps.len());
    let inners = lumps.iter().map(reflex_planes).collect::<Result<Vec<_>, _>>()?;
    if depth == 0 && inners.iter().any(|inner| !inner.is_empty()) {
        return Ok(None);
    }
    let mut grown = Vec::with_capacity(lumps.len());
    for (index, (lump, inner)) in lumps.iter().zip(&inners).enumerate() {
        if !inner.is_empty() {
            match reflex_growth_whole(lump, inner, distance, depth - 1, budget, direct)? {
                Some(solid) => grown.push(solid),
                None => return Ok(None),
            }
            continue;
        }
        // On a convex polyhedron the moved planes, edge cylinders and
        // vertex spheres are known from the original vertices and normals.
        // Building them directly avoids a mitred offset and a fillet solve,
        // and gives the following unions exact rails at the tangent joins.
        if direct {
            let Some((solid, _)) = crate::blend::convex_parallel::convex_polyhedron_parallel(lump, distance)? else {
                return Ok(None);
            };
            if !solid.validate().is_empty() {
                return Ok(None);
            }
            grown.push(solid);
            continue;
        }
        // A lump free of reflex planes with a curved face grows by the whole
        // route, so a bore through it keeps its dimples (a recess's ring over
        // its floor); a lump of planes is rounded as the lane always did.
        let band = 1e-9 * crate::solid_scale(lump).max(1.0);
        let mut curved = false;
        for face in lump.shells.iter().flat_map(|shell| &shell.faces) {
            if super::rim_welds::planar_surface_frame(&face.surface, band)?.is_none() {
                curved = true;
                break;
            }
        }
        if curved {
            let lump_grown = offset_solid_unread(lump, distance, OffsetCorners::Rounded)
                .map_err(|error| error.with_message(|message| format!("lump {index}: {message}")))?;
            grown.push(lump_grown.solid);
            continue;
        }
        let sharp = offset_body(lump, &[], -distance, Body::Whole, "offset_solid_piece")
            .map_err(|error| error.with_message(|message| format!("lump {index}: {message}")))?;
        grown.push(round_offset_joins(sharp, distance, JoinSource::Piece)?.solid);
    }
    union_of_grown(&grown)
}

/// `solid` as one solid per shell when every shell bounds material of its
/// own (positive volume alone: no void shell), else `solid` whole.
fn solid_lumps(solid: &BrepSolid) -> Vec<BrepSolid> {
    if solid.shells.len() < 2 {
        return vec![solid.clone()];
    }
    let mut lumps = Vec::with_capacity(solid.shells.len());
    for shell in &solid.shells {
        let mut edge_ids = rustc_hash::FxHashSet::default();
        for coedge in shell.faces.iter().flat_map(|face| &face.loops).flat_map(|loop_record| &loop_record.coedges) {
            edge_ids.insert(coedge.edge_id);
        }
        let edges = solid.edges.iter().filter(|edge| edge_ids.contains(&edge.id)).cloned().collect::<Vec<_>>();
        let vertex_ids = edges.iter().flat_map(|edge| [edge.start_vertex_id, edge.end_vertex_id]).collect::<rustc_hash::FxHashSet<_>>();
        let mut lump = BrepSolid {
            mass_properties_cache: Default::default(),
            vertices: solid.vertices.iter().filter(|vertex| vertex_ids.contains(&vertex.id)).cloned().collect(),
            edges,
            shells: vec![shell.clone()],
            genus: 0,
            cells: Vec::new(),
            ..solid.clone()
        };
        // genus = S − χ/2, χ = V − E + F − H over the non-degenerate cells,
        // as `validate` reads it.
        let live = lump.edges.iter().filter(|edge| !edge.degenerate).flat_map(|edge| [edge.start_vertex_id, edge.end_vertex_id]).collect::<rustc_hash::FxHashSet<_>>();
        let chi = live.len() as i64 - lump.edges.iter().filter(|edge| !edge.degenerate).count() as i64 + shell.faces.len() as i64
            - lump.bounding_hole_count();
        lump.genus = 1 - chi / 2;
        let positive = crate::solid_mass_properties(&lump).is_ok_and(|m| m.volume > 0.0);
        if !positive || !lump.validate().is_empty() {
            return vec![solid.clone()];
        }
        lumps.push(lump);
    }
    lumps
}
