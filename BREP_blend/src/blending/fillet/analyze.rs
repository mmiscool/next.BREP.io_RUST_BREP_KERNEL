use super::*;
use crate::projection::SurfaceProjection;
use crate::{parameter_point_in_face, project_point_to_surface, PointClass, PolygonClass, SolidClassifier, Vec2};

pub fn edge_and_faces<'a>(
    solid: &'a BrepSolid,
    edge_id: u64,
) -> Result<(&'a EdgeRecord, Vec<&'a FaceRecord>), KernelRefusal> {
    let edge = solid
        .edges
        .iter()
        .find(|edge| edge.id == edge_id)
        .ok_or_else(|| {
            KernelRefusal::input(
                KernelStage::Collect,
                "edge_id",
                format!("fillet: edge {edge_id} not found"),
            )
        })?;
    let mut faces = Vec::new();
    for shell in &solid.shells {
        for face in &shell.faces {
            if face
                .loops
                .iter()
                .flat_map(|loop_record| &loop_record.coedges)
                .any(|coedge| coedge.edge_id == edge_id)
                && !faces.iter().any(|known: &&FaceRecord| known.id == face.id)
            {
                faces.push(face);
            }
        }
    }
    Ok((edge, faces))
}

pub fn face_plane_normal(
    face: &FaceRecord,
    near: Vec3,
) -> Result<(Vec3, Vec3), KernelRefusal> {
    let projection = crate::project_point_to_surface(&face.surface, near)
        .or_refuse(KernelStage::Classify, "face_projection")?;
    let normal = face
        .surface
        .normal(projection.u, projection.v)
        .or_refuse(KernelStage::Classify, "face_normal")?;
    let outward = if face.same_sense {
        normal
    } else {
        normal.scale(-1.0)
    };
    Ok((projection.point, outward))
}

/// The in-plane direction from the edge into the face's material at
/// `construct_point`.  The SIGN is resolved by trim-inside probing at
/// `probe_point` (for closed circular edges the edge start IS the seam
/// vertex, where the wall face's UV probe lands on the trim boundary —
/// the circle's midpoint is far from the seam, and rotational symmetry
/// transports the sign back to the start meridian).
pub fn into_face_direction(
    face: &FaceRecord,
    construct_point: Vec3,
    construct_tangent: Vec3,
    probe_point: Vec3,
    probe_tangent: Vec3,
    probe_step: f64,
) -> Result<Vec3, KernelRefusal> {
    let (_, probe_outward) = face_plane_normal(face, probe_point)?;
    let probe_candidate = probe_outward
        .cross(probe_tangent)
        .normalized()
        .or_refuse(KernelStage::Classify, "probe_candidate")?;
    let (_, construct_outward) = face_plane_normal(face, construct_point)?;
    let construct_candidate = construct_outward
        .cross(construct_tangent)
        .normalized()
        .or_refuse(KernelStage::Classify, "construct_candidate")?;
    // Both sides are probed. When both land inside the trim, the step jumped
    // a gap narrower than itself (a hole smaller than a quarter of the ball
    // beside a bore's rim) to the face beyond it, so the step is quartered
    // and both are probed again: only the side the material is on stays
    // inside at every step.
    let inside = |sign: f64, step: f64| -> Result<bool, KernelRefusal> {
        let probe = probe_point.add(probe_candidate.scale(sign * step));
        let projection = crate::project_point_to_surface(&face.surface, probe)
            .or_refuse(KernelStage::Classify, "probe_projection")?;
        // The in-plane probe leaves a CURVED carrier by the sagitta
        // (~step²·curvature); the trim classification below is what
        // actually decides the side, so the distance gate only rejects
        // far-away wrap-around projections.
        if projection.distance > step * 0.5 {
            return Ok(false);
        }
        let class = crate::parameter_point_in_face(
            face,
            crate::Vec2 {
                x: projection.u,
                y: projection.v,
            },
            1e-6,
        )
        .or_refuse(KernelStage::Classify, "probe_trim_class")?;
        Ok(class == crate::PolygonClass::Inside)
    };
    let mut step = probe_step;
    for _ in 0..8 {
        match (inside(1.0, step)?, inside(-1.0, step)?) {
            (true, false) => return Ok(construct_candidate),
            (false, true) => return Ok(construct_candidate.scale(-1.0)),
            // Out both ways: inside the ridden rim's build (`ridden_rim.rs`),
            // the face may be a strip narrower than the step (a ledge in front
            // of a wall, its rim nearer than the step), so it is probed closer.
            (false, false) if super::ridden_rim::narrow_probe() => step *= 0.25,
            (false, false) => break,
            (true, true) => step *= 0.25,
        }
    }
    if step < probe_step {
        // (inside both ways down to the floor: the face lies on both sides,
        // as at a seam; read as before)
        if inside(1.0, probe_step)? {
            return Ok(construct_candidate);
        }
    }
    Err(support_direction_refusal(face))
}

/// A skew corner between affine planes can leave a positive strip too narrow
/// for the ordinary probe. Square corners keep their existing rollover probe
/// and diagnostic paths.
fn skew_planar_probe_on(first: &FaceRecord, second: &FaceRecord) -> bool {
    if !switch!("BREP_FILLET_NARROW_PLANAR_PROBE", true) {
        return false;
    }
    let normal = |face: &FaceRecord| match face.surface.analytic() {
        Some(crate::AnalyticSurface::Plane { u_dir, v_dir, .. }) => u_dir.cross(*v_dir).normalized().ok(),
        _ => None,
    };
    let (Some(a), Some(b)) = (normal(first), normal(second)) else { return false };
    let cosine = a.dot(b).abs();
    (1e-6..1.0 - 1e-6).contains(&cosine)
}

/// Clearance from an interior station on one straight coedge to its endpoints
/// and to the other sides of a planar quadrilateral.
fn planar_coedge_probe_clearance(
    face: &FaceRecord,
    construct_point: Vec3,
    probe_point: Vec3,
    tangent: Vec3,
) -> Option<f64> {
    let crate::AnalyticSurface::Plane { origin, u_dir, v_dir, u_domain, v_domain } = face.surface.analytic()? else {
        return None;
    };
    let [boundary] = face.loops.as_slice() else { return None };
    if boundary.coedges.len() != 4 {
        return None;
    }

    let tolerance = 1e-7_f64.max(64.0 * f64::EPSILON * probe_point.length());
    let lift = |uv: Vec3| origin.add(u_dir.scale(uv.x - u_domain[0])).add(v_dir.scale(uv.y - v_domain[0]));
    let mut clearance = f64::INFINITY;
    let mut matched = false;
    for coedge in &boundary.coedges {
        let curve = &coedge.pcurve;
        if curve.degree != 1
            || curve.control_points.len() != 2
            || !curve.control_points.iter().all(|point| point.w.is_finite() && point.w > 0.0)
        {
            return None;
        }
        let [t0, t1] = curve.domain().ok()?;
        let a = lift(curve.evaluate(t0).ok()?);
        let b = lift(curve.evaluate(t1).ok()?);
        let span = b.sub(a);
        let length = span.length();
        if !length.is_finite() || length <= 2.0 * tolerance {
            return None;
        }
        let direction = span.scale(1.0 / length);
        let on_segment = |point: Vec3| {
            let along = point.sub(a).dot(direction);
            let gap = point.sub(a.add(direction.scale(along.clamp(0.0, length)))).length();
            (along, gap)
        };
        let (along, gap) = on_segment(probe_point);
        if !gap.is_finite() {
            return None;
        }
        if gap > tolerance {
            clearance = clearance.min(gap);
            continue;
        }
        let (_, construct_gap) = on_segment(construct_point);
        if matched
            || along <= tolerance
            || length - along <= tolerance
            || direction.dot(tangent).abs() < 1.0 - 1e-10
            || !construct_gap.is_finite()
            || construct_gap > tolerance
        {
            return None;
        }
        matched = true;
        clearance = clearance.min(along.min(length - along));
    }
    matched.then_some(clearance - tolerance)
}

fn closer_planar_direction(
    face: &FaceRecord,
    construct_point: Vec3,
    construct_tangent: Vec3,
    probe_point: Vec3,
    probe_tangent: Vec3,
    probe_step: f64,
) -> Option<Vec3> {
    if construct_tangent.dot(probe_tangent) < 1.0 - 1e-10 {
        return None;
    }
    let clearance = planar_coedge_probe_clearance(face, construct_point, probe_point, probe_tangent)?;
    let closer = 0.25 * probe_step.min(clearance);
    if closer < 1e-5 {
        return None;
    }
    // The normal is constant on the affine carrier.
    let (_, normal) = face_plane_normal(face, probe_point).ok()?;
    let across = normal.cross(probe_tangent).normalized().ok()?;
    let construct = normal.cross(construct_tangent).normalized().ok()?;
    let side = |sign: f64| {
        let point = probe_point.add(across.scale(sign * closer));
        let projection = project_point_to_surface(&face.surface, point).ok()?;
        if projection.distance > closer * 0.5 {
            // The probe is in the affine plane. Its foot on the bounded
            // carrier is clamped to the patch, so the probe is outside.
            return Some(PolygonClass::Outside);
        }
        parameter_point_in_face(face, Vec2 { x: projection.u, y: projection.v }, 1e-6).ok()
    };
    match (side(1.0)?, side(-1.0)?) {
        (PolygonClass::Inside, PolygonClass::Outside) => Some(construct),
        (PolygonClass::Outside, PolygonClass::Inside) => Some(construct.scale(-1.0)),
        _ => None,
    }
}

/// Neither in-plane probe landed inside the face's trim, so the side the
/// material is on could not be read: the geometry at this station does not
/// decide it, and the direction is refused rather than guessed.
fn support_direction_refusal(face: &FaceRecord) -> KernelRefusal {
    KernelRefusal::ill_posed(
        KernelStage::Classify,
        "support_direction",
        format!(
            "fillet: could not orient the support direction into face {}",
            face.id
        ),
    )
}

/// Probe stations, as edge fractions and in the order tried, for fixing a
/// face's into-material sign.  The midpoint leads — it is the one station a
/// closed edge's seam vertex is guaranteed not to sit on — and the rest walk
/// outward from it.
const SIGN_PROBE_FRACTIONS: [f64; 9] = [
    0.5, 0.25, 0.75, 0.375, 0.625, 0.125, 0.875, 0.0625, 0.9375,
];

/// [`into_face_direction`] with the probe station chosen rather than fixed:
/// `station(fraction)` yields the edge point and tangent at that fraction of
/// the edge, and the first station whose trim probe answers wins.
///
/// One station is not always enough.  Where the face PINCHES to zero width
/// against this edge — an inner loop TANGENT to the face's own outer boundary,
/// which is what a bore mouth touching a neighbouring fillet's contact line
/// makes — both in-plane probe signs land outside the trim and the orientation
/// reads as unknowable.  It is not: every other station on the same edge
/// answers, and the sign carries back along the edge, because the material
/// never swaps sides of a face mid-edge (`scan_dihedral` rests on the same
/// continuity, and `analyze_edge`'s paths transport it exactly — rotation about
/// the axis for a circular edge, translation for a straight one).  Probing more
/// stations is what keeps a tangency a geometric coincidence instead of a
/// refusal.
fn into_face_direction_probed(
    face: &FaceRecord,
    construct_point: Vec3,
    construct_tangent: Vec3,
    station: &dyn Fn(f64) -> Result<(Vec3, Vec3), KernelRefusal>,
    probe_step: f64,
    allow_closer_planar: bool,
) -> Result<Vec3, KernelRefusal> {
    let mut refusal = None;
    for fraction in SIGN_PROBE_FRACTIONS {
        let Ok((probe_point, probe_tangent)) = station(fraction) else {
            continue;
        };
        match into_face_direction(
            face,
            construct_point,
            construct_tangent,
            probe_point,
            probe_tangent,
            probe_step,
        ) {
            Ok(direction) => return Ok(direction),
            Err(error) => refusal = Some(error),
        }
    }
    if allow_closer_planar {
        for fraction in SIGN_PROBE_FRACTIONS {
            let Ok((probe_point, probe_tangent)) = station(fraction) else {
                continue;
            };
            if let Some(direction) = closer_planar_direction(
                face,
                construct_point,
                construct_tangent,
                probe_point,
                probe_tangent,
                probe_step,
            ) {
                crate::blend::record_count("count.selection.narrow_planar_probe", 1);
                return Ok(direction);
            }
        }
    }
    Err(refusal.unwrap_or_else(|| support_direction_refusal(face)))
}

pub(super) enum EdgePath {
    Straight {
        direction: Vec3,
        length: f64,
    },
    /// Circular edge: the blend is a revolve of the cross-section about
    /// the circle's axis.  The exact wedge requires both mating faces to be
    /// rotationally symmetric about that axis AND to have straight meridians
    /// (plane/cylinder/cone/degree-1 revolution).
    Circular {
        center: Vec3,
        axis: Vec3,
        sweep: f64,
    },
}

pub(super) struct EdgeCross {
    pub(super) start: Vec3,
    pub(super) path: EdgePath,
    pub(super) into_first: Vec3,
    pub(super) into_second: Vec3,
    pub(super) convex: bool,
}

pub(super) fn analyze_edge(
    solid: &BrepSolid,
    edge_id: u64,
    radius: f64,
) -> Result<EdgeCross, KernelRefusal> {
    if !(radius > 0.0) || !radius.is_finite() {
        return Err(KernelRefusal::input(
            KernelStage::Collect,
            "radius",
            "fillet: radius must be positive",
        ));
    }
    let (edge, faces) = edge_and_faces(solid, edge_id)?;
    if faces.len() != 2 {
        return Err(KernelRefusal::input(
            KernelStage::Collect,
            "edge_faces",
            format!(
                "fillet: edge {edge_id} borders {} faces (expected 2)",
                faces.len()
            ),
        ));
    }
    if faces.iter().all(|face| {
        matches!(
            face.surface.analytic(),
            Some(crate::AnalyticSurface::Sphere { .. })
        )
    }) {
        // The local tangent-line wedge used by the exact tool has conical
        // side walls, so it is not cosurface with a spherical meridian.  Send
        // this pair through the shared rolling-ball strip + direct trim path.
        return Err(KernelRefusal::unsupported(
            KernelStage::Classify,
            "spherical_meridians",
            "fillet: spherical meridians require the general blend surgery",
        ));
    }
    let evaluate = |t: f64| {
        edge.curve
            .evaluate(t)
            .or_refuse(KernelStage::Classify, "edge_evaluate")
    };
    let start = evaluate(edge.t0)?;
    let end = evaluate(edge.t1)?;
    let middle = evaluate((edge.t0 + edge.t1) * 0.5)?;
    let chord = end.sub(start);
    // Straightness is a GEOMETRIC property: every point lies on the chord
    // line, regardless of parameterization. Checking only the parameter-
    // midpoint against the geometric midpoint fails on boolean-reparameterized
    // straight edges (non-uniform knots shift the param-midpoint) — a curved
    // edge still fails because its samples leave the chord line.
    let straight = chord.length() > 1e-9 && {
        let dir = chord.scale(1.0 / chord.length());
        let tol = 1e-6 * (1.0 + chord.length());
        (0..=8).all(|i| {
            let t = edge.t0 + (edge.t1 - edge.t0) * i as f64 / 8.0;
            edge.curve
                .evaluate(t)
                .map(|p| {
                    let d = p.sub(start);
                    d.sub(dir.scale(d.dot(dir))).length() <= tol
                })
                .unwrap_or(false)
        })
    };
    let path = if straight {
        let length = chord.length();
        EdgePath::Straight {
            direction: chord.scale(1.0 / length),
            length,
        }
    } else {
        // Circular edge (full circle when start == end): fit the circle
        // through three samples and verify the rest lie on it.
        let quarter = evaluate(edge.t0 + (edge.t1 - edge.t0) * 0.25)?;
        let center = crate::analytic_surface::circumcenter(start, quarter, middle)
            .ok_or_else(|| {
                KernelRefusal::unsupported(
                    KernelStage::Classify,
                    "edge_path_fit",
                    "fillet: edge is neither straight nor circular",
                )
            })?;
        let radius = start.sub(center).length();
        let axis = quarter
            .sub(center)
            .cross(middle.sub(center))
            .normalized()
            .map_err(|_| {
                KernelRefusal::unsupported(
                    KernelStage::Classify,
                    "circular_axis",
                    "fillet: circular edge axis is degenerate",
                )
            })?;
        for index in 0..=16 {
            let point = evaluate(edge.t0 + (edge.t1 - edge.t0) * index as f64 / 16.0)?;
            let radial = point.sub(center);
            if (radial.length() - radius).abs() > 1e-6 * (1.0 + radius)
                || radial.dot(axis).abs() > 1e-6 * (1.0 + radius)
            {
                return Err(KernelRefusal::unsupported(
                    KernelStage::Classify,
                    "edge_path_samples",
                    "fillet: edge is neither straight nor circular",
                ));
            }
        }
        let closed = start.sub(end).length() <= 1e-6 * (1.0 + radius);
        let sweep = if closed {
            std::f64::consts::TAU
        } else {
            let from = start.sub(center);
            let to = end.sub(center);
            let mut angle = from.cross(to).dot(axis).atan2(from.dot(to));
            if angle <= 0.0 {
                angle += std::f64::consts::TAU;
            }
            angle
        };
        EdgePath::Circular {
            center,
            axis,
            sweep,
        }
    };
    for face in &faces {
        let analytic = face.surface.analytic();
        let supported = match (&path, analytic) {
            (EdgePath::Straight { .. }, Some(crate::AnalyticSurface::Plane { .. })) => true,
            (EdgePath::Circular { axis, .. }, Some(surface)) => {
                // Rotational symmetry about the edge axis transports the
                // cross-section around the rim; a straight carrier meridian
                // is additionally required below.
                match surface {
                    crate::AnalyticSurface::Plane { u_dir, v_dir, .. } => {
                        u_dir
                            .cross(*v_dir)
                            .normalized()
                            .map(|normal| normal.cross(*axis).length() <= 1e-6)
                            == Ok(true)
                    }
                    // Revolving the planar wedge cross-section is exact only
                    // when each mate has a STRAIGHT meridian.  A sphere or
                    // torus can share the edge's rotation axis, but its
                    // meridian is curved: `cross_section_profile` would use
                    // the tangent LINE as though it lay on that carrier and
                    // produce a visibly non-tangent blend.  Those carriers
                    // belong in the general rolling-ball march.
                    crate::AnalyticSurface::RuledRevolution { frame, .. } => {
                        frame.axis.cross(*axis).length() <= 1e-6
                    }
                    crate::AnalyticSurface::Revolution {
                        frame, generatrix, ..
                    } if generatrix.degree == 1 => frame.axis.cross(*axis).length() <= 1e-6,
                    _ => false,
                }
            }
            _ => false,
        };
        if !supported {
            return Err(KernelRefusal::unsupported(
                KernelStage::Classify,
                "exact_tool_carriers",
                "fillet: edge/face combination not supported by the exact tool (straight edges \
                 need planar faces; circular edges need straight-meridian faces rotationally \
                 symmetric about the edge axis)",
            ));
        }
    }
    let (_, first_outward) = face_plane_normal(faces[0], start)?;
    let (_, second_outward) = face_plane_normal(faces[1], start)?;
    if first_outward.cross(second_outward).length() <= 1e-6 {
        return Err(KernelRefusal::input(
            KernelStage::Classify,
            "tangent_faces",
            "fillet: faces are tangent along the edge",
        ));
    }
    let tangent_at = |point: Vec3| -> Result<Vec3, KernelRefusal> {
        match &path {
            EdgePath::Straight { direction, .. } => Ok(*direction),
            EdgePath::Circular { center, axis, .. } => axis
                .cross(point.sub(*center))
                .normalized()
                .or_refuse(KernelStage::Classify, "edge_tangent"),
        }
    };
    let scale = match &path {
        EdgePath::Straight { length, .. } => *length,
        EdgePath::Circular { center, .. } => start.sub(*center).length(),
    };
    let probe_step = (scale * 0.05).min(radius * 0.5).max(1e-6);
    let start_tangent = tangent_at(start)?;
    let station = |fraction: f64| -> Result<(Vec3, Vec3), KernelRefusal> {
        let point = evaluate(edge.t0 + (edge.t1 - edge.t0) * fraction)?;
        Ok((point, tangent_at(point)?))
    };
    let closer_planar = straight && skew_planar_probe_on(faces[0], faces[1]);
    let into_first =
        into_face_direction_probed(faces[0], start, start_tangent, &station, probe_step, closer_planar)?;
    let into_second =
        into_face_direction_probed(faces[1], start, start_tangent, &station, probe_step, closer_planar)?;
    // Convex edge: the material corner points along the inward bisector,
    // so a probe nudged along the OUTWARD bisector leaves the solid.
    // Convex edge: one face's into-material direction dives BELOW the
    // other face's plane (dot with its outward normal negative).  At a
    // concave seam (boss cove) the into-directions run along the other
    // face's outward side instead.  (An air-probe on the outward bisector
    // cannot tell these apart — it lands in air for both.)
    let convex = into_first.dot(second_outward) < -1e-9 || into_second.dot(first_outward) < -1e-9;
    Ok(EdgeCross {
        start,
        path,
        into_first,
        into_second,
        convex,
    })
}

/// The stations [`scan_dihedral`] reads along an edge; a profile whose
/// `samples` equals this read every one of them.
pub const DIHEDRAL_SCAN_STATIONS: usize = 32;

/// How an edge's dihedral behaves along its whole length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DihedralProfile {
    /// Smallest interior (material) angle over the scan, radians.
    pub min_angle: f64,
    /// Largest interior (material) angle over the scan, radians.
    pub max_angle: f64,
    /// A sample read strictly convex (interior angle < π − angular).
    pub any_convex: bool,
    /// A sample read strictly concave (interior angle > π + angular).
    pub any_concave: bool,
    /// Samples whose surface data could be evaluated.
    pub samples: usize,
    /// The edge fraction of the first sample whose sense differs from the
    /// first classified sample — where the flip happens, for the message.
    pub flip_fraction: Option<f64>,
}

impl DihedralProfile {
    /// **Mixed concavity**: convex along part of the edge and concave along the
    /// rest.  No single local blend rule serves such an edge — a rolling ball
    /// would have to move from inside the material to outside it partway along
    /// — which is why OCCT classifies it `ChFiDS_Mixed` and aborts the whole
    /// offset by name (`BRepOffset_Analyse.cxx:149-272`,
    /// `BRepOffset_MakeOffset.cxx:896-903`).
    pub fn is_mixed(&self) -> bool {
        self.any_convex && self.any_concave
    }
}

/// Scan an edge's dihedral along its length — our answer to OCCT's 23-sample
/// `CheckMixedContinuity`.
///
/// At each station the two faces' OUTWARD normals `n1, n2` and the edge tangent
/// `T` give each face's into-material direction as `d_i = ±(n_i × T)`; the sign
/// is fixed ONCE, at the edge midpoint, by the same trim probe the exact tool
/// already trusts (`into_face_direction`), and transported along the edge by
/// continuity — the material never swaps sides of a face mid-edge.  The
/// interior (material) angle then follows from `d1` and `d2`:
///
/// * `d1 · n2 < 0` — face 1's material dives BELOW face 2, so the wedge is the
///   one the two into-directions span: **convex**, interior angle
///   `angle(d1, d2) < π`.
/// * `d1 · n2 > 0` — the material runs along face 2's outward side:
///   **concave**, interior angle `2π − angle(d1, d2) > π`.
///
/// That is exactly the rule `analyze_edge` already applies at ONE point,
/// evaluated at every station instead — which is the whole difference between
/// having this class and not having it.
///
/// Unlike OCCT we do not copy their 23 samples or their 0.1 rad: the count is
/// this module's own march seed density and the angular band comes from
/// [`crate::KernelTolerances`] for the solid, so the test scales with the part
/// like every other tolerance here.
pub fn scan_dihedral(
    solid: &BrepSolid,
    edge_id: u64,
) -> Result<DihedralProfile, KernelRefusal> {
    scan_dihedral_with(solid, edge_id, true)
}

fn scan_dihedral_sampled(solid: &BrepSolid, edge_id: u64) -> Result<DihedralProfile, KernelRefusal> {
    scan_dihedral_with(solid, edge_id, false)
}

/// Is the dihedral angle along `curve` between `a` and `b` the same at every
/// point, by construction? Two affine planes (degree 1 × 1, a 2 × 2 net of
/// equal weights, no twist) along a straight edge; or an affine plane whose
/// normal is a cylinder's axis and the cylinder (the recogniser's full or
/// partial straight revolution), the edge rational quadratic spans of a
/// circle about that axis in the plane.
fn constant_dihedral(curve: &NurbsCurve, a: &FaceRecord, b: &FaceRecord) -> bool {
    let affine_normal = |surface: &crate::NurbsSurface| -> Option<Vec3> {
        if surface.degree_u != 1 || surface.degree_v != 1 || surface.control_points.len() != 2 || surface.control_points.iter().any(|row| row.len() != 2) {
            return None;
        }
        let w = surface.control_points[0][0].w;
        if !(w > 0.0) || surface.control_points.iter().flatten().any(|c| c.w != w) {
            return None;
        }
        let corner = |i: usize, j: usize| surface.control_points[i][j].point().ok();
        let (p00, p01, p10, p11) = (corner(0, 0)?, corner(0, 1)?, corner(1, 0)?, corner(1, 1)?);
        let defect = p11.sub(p10).sub(p01.sub(p00));
        if defect.x != 0.0 || defect.y != 0.0 || defect.z != 0.0 {
            return None;
        }
        p10.sub(p00).cross(p01.sub(p00)).normalized().ok()
    };
    let straight = curve.degree == 1 && curve.control_points.len() == 2 && curve.control_points[0].w == curve.control_points[1].w && curve.control_points[0].w > 0.0;
    let (na, nb) = (affine_normal(&a.surface), affine_normal(&b.surface));
    if straight && na.is_some() && nb.is_some() {
        return true;
    }
    let (plane, other) = match (na, nb) {
        (Some(n), None) => (n, b),
        (None, Some(n)) => (n, a),
        _ => return false,
    };
    let Some(analytic) = other.surface.analytic() else { return false };
    let Some(frame) = analytic.frame() else { return false };
    let cylinder = match analytic {
        crate::AnalyticSurface::RuledRevolution { rho0, rho1, .. } => (rho0 - rho1).abs() <= 1e-12 * rho0.abs().max(1.0),
        crate::AnalyticSurface::Revolution { generatrix, .. } => generatrix.straight_segment(1e-12).is_some_and(|(p, q)| q.sub(p).cross(frame.axis).length() <= 1e-12 * q.sub(p).length().max(1.0)),
        _ => false,
    };
    if !cylinder || plane.cross(frame.axis).length() > 1e-12 {
        return false;
    }
    let controls = &curve.control_points;
    if curve.degree != 2 || controls.len() < 3 || controls.len() % 2 == 0 {
        return false;
    }
    let cylindrical = |c: &crate::Vec4| c.point().ok().map(|p| { let d = p.sub(frame.origin); let h = d.dot(frame.axis); (d.sub(frame.axis.scale(h)).length(), h) });
    let Some((r0, h0)) = cylindrical(&controls[0]) else { return false };
    let tol = 1e-12 * r0.max(h0.abs()).max(1.0);
    (0..(controls.len() - 1) / 2).all(|span| {
        let (start, apex, end) = (controls[2 * span], controls[2 * span + 1], controls[2 * span + 2]);
        if !(start.w > 0.0 && apex.w > 0.0 && end.w > 0.0) {
            return false;
        }
        let w = apex.w / (start.w * end.w).sqrt();
        match (cylindrical(&start), cylindrical(&apex), cylindrical(&end)) {
            (Some((ra, ha)), Some((rm, hm)), Some((rb, hb))) => {
                w > 0.0 && w < 1.0 && (ra - r0).abs() <= tol && (rb - r0).abs() <= tol && (rm - r0 / w).abs() <= tol / w
                    && (ha - h0).abs() <= tol && (hb - h0).abs() <= tol && (hm - h0).abs() <= tol
            }
            _ => false,
        }
    })
}

fn scan_dihedral_with(
    solid: &BrepSolid,
    edge_id: u64,
    allow_constant: bool,
) -> Result<DihedralProfile, KernelRefusal> {
    let (edge, faces) = edge_and_faces(solid, edge_id)?;
    if faces.len() != 2 {
        return Err(KernelRefusal::input(
            KernelStage::Collect,
            "scan_edge_faces",
            format!(
                "dihedral scan: edge {edge_id} borders {} faces (expected 2)",
                faces.len()
            ),
        ));
    }
    let angular = crate::KernelTolerances::for_solid(solid, 1e-7).angular;
    let span = edge.t1 - edge.t0;
    // The edge's unit tangent, read as the one-sided limit where its
    // parameterization is stationary (`NurbsCurve::unit_tangent`); the extended
    // sibling keeps the extended read this scan always made.
    let tangent_at = |t: f64| -> Result<Vec3, KernelRefusal> {
        edge.curve
            .point_and_unit_tangent_extended(t, edge.t0, edge.t1)
            .map(|(_, tangent)| tangent)
            .map_err(|error| {
                KernelRefusal::internal(
                    KernelStage::Classify,
                    "scan_tangent",
                    format!("dihedral scan: edge {edge_id}: {error}"),
                )
            })
    };
    let evaluate = |t: f64| {
        edge.curve
            .evaluate(t)
            .or_refuse(KernelStage::Classify, "scan_evaluate")
    };
    // Fix each face's into-material sign ONCE, at the parameter midpoint, with
    // the trim probe.  `into_face_direction` wants a construct point and a
    // separate probe point; the midpoint serves as both here because a scan has
    // no seam convention to respect.
    let middle_t = edge.t0 + span * 0.5;
    let middle = evaluate(middle_t)?;
    let middle_tangent = tangent_at(middle_t)?;
    let scale = evaluate(edge.t0)?
        .sub(evaluate(edge.t1)?)
        .length()
        .max(1.0);
    let probe_step = (scale * 0.05).max(1e-6);
    let station = |fraction: f64| -> Result<(Vec3, Vec3), KernelRefusal> {
        let t = edge.t0 + span * fraction;
        Ok((evaluate(t)?, tangent_at(t)?))
    };
    let closer_planar = skew_planar_probe_on(faces[0], faces[1]);
    let mut signs = [1.0f64; 2];
    for (index, face) in faces.iter().enumerate() {
        let into =
            into_face_direction_probed(face, middle, middle_tangent, &station, probe_step, closer_planar)?;
        let (_, outward) = face_plane_normal(face, middle)?;
        let candidate = outward
            .cross(middle_tangent)
            .normalized()
            .or_refuse(KernelStage::Classify, "scan_candidate")?;
        signs[index] = if candidate.dot(into) >= 0.0 { 1.0 } else { -1.0 };
    }
    const SAMPLES: usize = DIHEDRAL_SCAN_STATIONS;
    let mut profile = DihedralProfile {
        min_angle: f64::INFINITY,
        max_angle: f64::NEG_INFINITY,
        any_convex: false,
        any_concave: false,
        samples: 0,
        flip_fraction: None,
    };
    let mut first_sense: Option<bool> = None;
    // Lane N (2026-10-28): where the angle is the same at every station — a
    // straight edge between two affine planes (constant normals, constant
    // tangent), or a plane normal to a coaxial cylinder's axis along that
    // cylinder's parallel circle (rotational symmetry) — one station reads
    // the whole edge; the profile is that station's, counted as every
    // station's. Anything else, or a station that will not read, scans.
    let constant_angle = allow_constant && constant_dihedral(&edge.curve, faces[0], faces[1]);
    let stations: Vec<usize> = if constant_angle { vec![SAMPLES / 2] } else { (0..SAMPLES).collect() };
    if constant_angle {
        crate::blend::record_count("count.scan_dihedral.constant", 1);
    }
    // Stations sit at the midpoints of `SAMPLES` equal sub-spans, strictly
    // inside the edge. The two end points are not stations on purpose: on a
    // closed rim whose wall face is creased along its own seam (an extruded
    // profile with a C0 corner at its closing point), the end station
    // projects onto the face at the corner itself, where the
    // surface has two one-sided normals and `face_plane_normal` returns the
    // seam's far-side one while the tangent is the near-side limit; that one
    // station read 270° on a rim that is 90° everywhere and named the edge
    // MIXED. The dihedral angle at a crease point is undefined, not mixed; the
    // scan reads the edge, not its ends.
    for &step in &stations {
        let fraction = (step as f64 + 0.5) / SAMPLES as f64;
        let t = edge.t0 + span * fraction;
        let Ok(point) = edge.curve.evaluate(t) else {
            continue;
        };
        let Ok(tangent) = tangent_at(t) else {
            continue;
        };
        let mut normals = [Vec3::default(); 2];
        let mut into = [Vec3::default(); 2];
        let mut usable = true;
        for (index, face) in faces.iter().enumerate() {
            let Ok((_, outward)) = face_plane_normal(face, point) else {
                usable = false;
                break;
            };
            let Ok(candidate) = outward.cross(tangent).normalized() else {
                usable = false;
                break;
            };
            normals[index] = outward;
            into[index] = candidate.scale(signs[index]);
        }
        if !usable {
            continue;
        }
        profile.samples += 1;
        let opening = into[0].dot(into[1]).clamp(-1.0, 1.0).acos();
        // Either face's verdict alone decides the sense; averaging the two
        // keeps a near-tangent station from flickering on one of them.
        let sense = into[0].dot(normals[1]) + into[1].dot(normals[0]);
        let interior = if sense < 0.0 {
            opening
        } else {
            std::f64::consts::TAU - opening
        };
        profile.min_angle = profile.min_angle.min(interior);
        profile.max_angle = profile.max_angle.max(interior);
        let flat = std::f64::consts::PI;
        let classified = if interior < flat - angular {
            profile.any_convex = true;
            Some(true)
        } else if interior > flat + angular {
            profile.any_concave = true;
            Some(false)
        } else {
            None
        };
        if let Some(current) = classified {
            match first_sense {
                None => first_sense = Some(current),
                Some(known) if known != current && profile.flip_fraction.is_none() => {
                    profile.flip_fraction = Some(fraction);
                }
                _ => {}
            }
        }
    }
    if constant_angle {
        if profile.samples == 1 {
            profile.samples = SAMPLES;
        } else {
            // The one station did not read: scan the edge as before.
            return scan_dihedral_sampled(solid, edge_id);
        }
    }
    // OCCT requires at least half its samples to have converged before it
    // trusts a `Mixed` verdict (`BRepOffset_Analyse.cxx:263-266`); the same
    // rule keeps a scan that mostly failed to evaluate from naming a class.
    if profile.samples * 2 < SAMPLES {
        return Err(KernelRefusal::internal(
            KernelStage::Classify,
            "scan_coverage",
            format!(
                "dihedral scan: only {} of {} stations on edge {edge_id} could be evaluated",
                profile.samples,
                SAMPLES
            ),
        ));
    }
    Ok(profile)
}

/// Refuse a MIXED-concavity edge by name, the way OCCT does.
///
/// Silent when the scan cannot run (an edge that does not border exactly two
/// faces is already refused elsewhere, with a better message) and when the edge
/// reads one sense along its whole length — which is every edge in the corpus.
pub(super) fn check_mixed_concavity(
    solid: &BrepSolid,
    edge_id: u64,
    entry: &str,
) -> Result<(), KernelRefusal> {
    if revolution_dihedral_certified(solid, edge_id) {
        crate::blend::record_count("count.selection.dihedral_revolution_certified", 1);
        return Ok(());
    }
    let Ok(profile) = scan_dihedral(solid, edge_id) else {
        return Ok(());
    };
    if !profile.is_mixed() {
        return Ok(());
    }
    Err(KernelRefusal::ill_posed(
        KernelStage::Classify,
        "mixed_concavity",
        format!(
            "{entry}: edge {edge_id} has MIXED concavity — its interior angle runs from {:.3}° to \
             {:.3}° and crosses flat{}, so it is convex along part of its length and concave along \
             the rest. A rolling ball would have to pass from inside the material to outside it \
             partway along, so no single blend serves this edge: split it where the faces become \
             tangent and blend the parts separately.",
            profile.min_angle.to_degrees(),
            profile.max_angle.to_degrees(),
            profile
                .flip_fraction
                .map(|fraction| format!(" at about {:.0}% along", fraction * 100.0))
                .unwrap_or_default(),
        ),
    ))
}

/// An edge whose two faces are analytic carriers rotationally symmetric about
/// ONE axis, with the interior angle clear of flat, cannot be MIXED, so
/// [`check_mixed_concavity`] need not scan it (lane R 2026-10-28, the
/// cylinder rims row: 0.13 ms of the two-rim fillet's 1.6 ms).
///
/// Why it is exact: the edge lies on both carriers, so it lies on their
/// intersection, which for two surfaces of revolution about one axis is a set
/// of parallels of that axis.  The whole configuration — both carriers, the
/// edge, each face's outward sense — is carried into itself by every
/// rotation about the axis, so the dihedral is the same number at every point
/// of the edge, and one number cannot be both convex and concave.  A plane
/// is symmetric about every axis along its normal; a sphere about every axis
/// through its centre; a cylinder, cone, torus or general revolution about
/// its own axis.  The axis and alignment bands are the exact revolution
/// lane's (`blend/stations.rs::closed_revolution_axis`, 1e-7).
///
/// The margin: the scan's verdict at a constant angle within its angular band
/// of flat is decided by floating noise, so the certificate stands down there
/// — it requires the two outward normals at the edge's midpoint to be clear
/// of parallel (|n₀ × n₁| > 1e-6, an angle 1e-6 rad from flat or from a knife
/// edge, far outside the angular band the scan classifies against).  Two
/// planes have no common axis of their own and are scanned as before.
pub fn revolution_dihedral_certified(solid: &BrepSolid, edge_id: u64) -> bool {
    use crate::AnalyticSurface;
    let Ok((edge, faces)) = edge_and_faces(solid, edge_id) else { return false };
    let [first, second] = faces[..] else { return false };
    let (Some(a), Some(b)) = (first.surface.analytic(), second.surface.analytic()) else { return false };
    // The axis: the first carrier that has one of its own and is not a
    // sphere; two spheres share the line through their centres.
    let framed = |surface: &AnalyticSurface| !matches!(surface, AnalyticSurface::Plane { .. } | AnalyticSurface::Sphere { .. });
    let axis = match (a, b) {
        (AnalyticSurface::Sphere { frame: f, .. }, AnalyticSurface::Sphere { frame: g, .. }) => {
            match g.origin.sub(f.origin).normalized() {
                Ok(direction) => Some((f.origin, direction)),
                // Concentric spheres: any axis through the centre.
                Err(_) => Some((f.origin, Vec3::new(0.0, 0.0, 1.0))),
            }
        }
        _ if framed(a) => a.frame().and_then(|frame| frame.axis.normalized().ok().map(|axis| (frame.origin, axis))),
        _ if framed(b) => b.frame().and_then(|frame| frame.axis.normalized().ok().map(|axis| (frame.origin, axis))),
        // A plane and a sphere: the line through the centre along the normal.
        (AnalyticSurface::Plane { u_dir, v_dir, .. }, AnalyticSurface::Sphere { frame, .. })
        | (AnalyticSurface::Sphere { frame, .. }, AnalyticSurface::Plane { u_dir, v_dir, .. }) => {
            u_dir.cross(*v_dir).normalized().ok().map(|normal| (frame.origin, normal))
        }
        _ => None,
    };
    let Some((origin, axis)) = axis else { return false };
    let symmetric = |surface: &AnalyticSurface| -> bool {
        match surface {
            AnalyticSurface::Plane { u_dir, v_dir, .. } => {
                u_dir.cross(*v_dir).normalized().is_ok_and(|normal| normal.cross(axis).length() <= 1e-7)
            }
            AnalyticSurface::Sphere { frame, .. } => {
                let offset = frame.origin.sub(origin);
                let scale = origin.length().max(frame.origin.length()).max(1.0);
                offset.sub(axis.scale(offset.dot(axis))).length() <= 1e-7 * scale
            }
            other => {
                let Some(frame) = other.frame() else { return false };
                let Ok(own) = frame.axis.normalized() else { return false };
                let offset = frame.origin.sub(origin);
                let scale = origin.length().max(frame.origin.length()).max(1.0);
                own.cross(axis).length() <= 1e-7 && offset.sub(axis.scale(offset.dot(axis))).length() <= 1e-7 * scale
            }
        }
    };
    if !symmetric(a) || !symmetric(b) {
        return false;
    }
    let Ok(middle) = edge.curve.evaluate(edge.t0 + 0.5 * (edge.t1 - edge.t0)) else { return false };
    let (Ok((_, n0)), Ok((_, n1))) = (face_plane_normal(first, middle), face_plane_normal(second, middle)) else { return false };
    n0.cross(n1).length() > 1e-6
}

/// Rodrigues rotation of `v` about the unit `axis` by `angle`.
fn rotate_about(v: Vec3, axis: Vec3, angle: f64) -> Vec3 {
    v.rotate_about(axis, angle)
}

/// The faces joined to `face` across a boundary edge they meet TANGENTIALLY —
/// outward normals parallel and same-sense along the whole shared edge, inside
/// the solid's own angular band.  A fillet's own blend face joins each of its
/// mates this way by construction, which is what makes a rim tangent to a
/// blend's contact line a smooth continuation of that face rather than a wall.
///
/// One pass over the shell: this face's boundary edges first, then every other
/// face tested against that set, so a large solid costs one face scan and not
/// one per boundary edge.  A neighbour sharing several edges qualifies on ANY
/// of them being tangent — the caller's reach is a BOUND, and this errs the
/// same way it does, toward not refusing.
fn tangent_neighbours<'a>(solid: &'a BrepSolid, face: &FaceRecord) -> Vec<&'a FaceRecord> {
    let angular = crate::KernelTolerances::for_solid(solid, 1e-7).angular;
    let borders: Vec<&EdgeRecord> = face
        .loops
        .iter()
        .flat_map(|loop_record| &loop_record.coedges)
        .filter_map(|coedge| solid.edges.iter().find(|edge| edge.id == coedge.edge_id))
        .collect();
    let mut found: Vec<&FaceRecord> = Vec::new();
    for other in solid.shells.iter().flat_map(|shell| &shell.faces) {
        if other.id == face.id {
            continue;
        }
        let shared: Vec<&&EdgeRecord> = borders
            .iter()
            .filter(|border| {
                other
                    .loops
                    .iter()
                    .flat_map(|lp| &lp.coedges)
                    .any(|coedge| coedge.edge_id == border.id)
            })
            .collect();
        let tangent = shared.iter().any(|border| {
            (0..=2).all(|step| {
                let t = border.t0 + (border.t1 - border.t0) * step as f64 / 2.0;
                let Ok(point) = border.curve.evaluate(t) else {
                    return false;
                };
                match (
                    face_plane_normal(face, point),
                    face_plane_normal(other, point),
                ) {
                    (Ok((_, here)), Ok((_, there))) => {
                        here.dot(there) > 0.0 && here.cross(there).length() <= angular
                    }
                    _ => false,
                }
            })
        });
        if tangent {
            found.push(other);
        }
    }
    found
}

/// Read whether the neighbour carries a ball on the material side given: `Some(true)` OUTSIDE (a concave blend's ball, in the air), `Some(false)`
/// INSIDE (a convex blend's). A ball fails to follow a surface only where the
/// surface curves AROUND it tighter than its radius — the centre of
/// curvature on the ball's side: a convex neighbour for a ball inside (the
/// blended through-hole's far mouth), a concave one for a ball outside. A
/// ball resting on a convex surface from outside, or on a concave one from
/// inside, fits at any radius: the census's boss on a box with an existing
/// round (lCount_407/408/409), whose concave base blend rolls onto a convex
/// r 1 round from above. The curvatures are read against the neighbour's
/// OUTWARD normal (convex negative, `principal_curvatures`' convention). With
/// `None`, the unsigned bound as before.
pub fn neighbour_carries_ball_sided(
    solid: &BrepSolid,
    face: &FaceRecord,
    neighbour: &FaceRecord,
    size: f64,
    ball_outside: Option<bool>,
) -> bool {
    let limit = size * (1.0 + 1e-6);
    let mut stations = 0usize;
    for coedge in face.loops.iter().flat_map(|lp| &lp.coedges) {
        let shared = neighbour
            .loops
            .iter()
            .flat_map(|lp| &lp.coedges)
            .any(|other| other.edge_id == coedge.edge_id);
        if !shared {
            continue;
        }
        let Some(border) = solid.edges.iter().find(|edge| edge.id == coedge.edge_id) else {
            continue;
        };
        for step in 0..=2 {
            let t = border.t0 + (border.t1 - border.t0) * step as f64 / 2.0;
            let Ok(point) = border.curve.evaluate(t) else {
                return false;
            };
            let Ok(projection) = crate::project_point_to_surface(&neighbour.surface, point) else {
                return false;
            };
            let Ok((kappa_min, kappa_max)) = neighbour
                .surface
                .principal_curvatures(projection.u, projection.v)
            else {
                return false;
            };
            let tightest = match ball_outside {
                None => kappa_min.abs().max(kappa_max.abs()),
                Some(outside) => {
                    // Against the outward normal; then the curvature that
                    // wraps the ball: concave (positive) for a ball outside,
                    // convex (negative) for one inside.
                    let sign = if neighbour.same_sense { 1.0 } else { -1.0 };
                    let wrap = if outside { 1.0 } else { -1.0 };
                    (sign * wrap * kappa_min).max(sign * wrap * kappa_max).max(0.0)
                }
            };
            if tightest > 0.0 && 1.0 / tightest <= limit {
                return false;
            }
            stations += 1;
        }
    }
    stations > 0
}

/// Upper bound on the boundary's projection along a support direction.
/// Positive-weight rational curves lie in their dehomogenized control hull.
/// Subdivide only hulls that straddle the required reach; a sampled maximum
/// is a lower bound and cannot justify refusing a curved support. Unresolved
/// hulls (including split failures) keep their upper bound and do not refuse.
fn boundary_extent_bound(
    curve: &NurbsCurve,
    station: Vec3,
    direction: Vec3,
    required: f64,
    depth: usize,
) -> f64 {
    let mut upper = f64::NEG_INFINITY;
    for p in &curve.control_points {
        let Ok(point) = p.point() else {
            return f64::INFINITY;
        };
        if p.w <= 0.0 {
            return f64::INFINITY;
        }
        upper = upper.max(point.sub(station).dot(direction));
    }
    if upper < required || depth == 20 {
        return upper;
    }
    let Ok([a, b]) = curve.domain() else {
        return upper;
    };
    let mid = (a + b) * 0.5;
    if [a, mid, b].iter().any(|&t| {
        curve
            .evaluate(t)
            .is_ok_and(|p| p.sub(station).dot(direction) >= required)
    }) {
        return upper;
    }
    let Ok((left, right)) = curve.split(mid) else {
        return upper;
    };
    boundary_extent_bound(&left, station, direction, required, depth + 1).max(
        boundary_extent_bound(&right, station, direction, required, depth + 1),
    )
}

/// **The rolling ball must actually TOUCH the faces it is supposed to be
/// tangent to.**
///
/// A ball of radius r tangent to both supports sits in the wedge spanned by the
/// two into-material directions, on its bisector, at distance `r/sin(φ/2)` from
/// the edge — φ being the angle between `into_first` and `into_second`, which
/// is the wedge the ball occupies for a convex edge (the material) and for a
/// concave one (the void) alike.  Its contact point on each support is the foot
/// of the perpendicular from that centre:
///
/// > **reach = r · cot(φ/2), measured from the edge ALONG that face's
/// > into-material direction. Both contact points must lie ON their support
/// > face.**
///
/// A chamfer's setback is the same length: §6.11 replaces the arc with its
/// chord between the SAME two tangency points.
///
/// When the contact point is off the support, the ball never touches it and
/// what gets built is tangent to nothing.  On a 20-cube at r = 25 both contacts
/// land 5 units off the solid and the exact tool still returns a *validating*
/// five-face solid — a corner CUT by a cylinder whose axis lies outside the
/// part — missing the quarter-round closed form by 0.63 % (pinned by
/// `oversized_radius_refuses_instead_of_cutting_tangent_to_nothing` in this
/// module's `tests.rs`).  The concave twin is worse, and volume cannot see it
/// at all: an L-block's pad matches the UNCLIPPED closed form to 1e-6 at every
/// radius, so past the wall length it simply overhangs the part — bounding box
/// 40 → 45 at r = 25, → 60 at r = 40.
///
/// **The frame is the solid the SELECTION was made on, never a partly blended
/// one.**  Two fillets meeting on a shared face legitimately push each other's
/// contact off the shrunken remainder, and the pinch they produce is exact:
/// two r = 12 rounds on a 20-wide face ridge at z = 8 + √(144−4) = 19.832,
/// which is what the kernel builds.  Checking against the evolving solid would
/// refuse that.
///
/// Silent on anything outside the exact tool's domain (`analyze_edge` errs) —
/// the general lanes carry their own gates — and on a contact point the trim
/// classifier cannot place, so a new refusal never rests on a "don't know".
pub(super) fn check_support_extent(
    solid: &BrepSolid,
    edge_id: u64,
    size: f64,
    entry: &str,
) -> Result<(), KernelRefusal> {
    match support_extent(solid, edge_id, size, entry)? {
        SupportExtent::Fits => Ok(()),
        SupportExtent::ConcaveClip { refusal, .. } => Err(refusal),
    }
}

/// [`check_support_extent`] for a selection of ONE edge, which also admits a
/// concave overrun the exact cutter clips (lane F row 5): the face outline
/// prism of [`concave_clip_face`]. A group keeps the refusal — its network
/// would build the pad unclipped.
pub(super) fn check_support_extent_clipping(
    solid: &BrepSolid,
    edge_id: u64,
    size: f64,
    entry: &str,
) -> Result<(), KernelRefusal> {
    support_extent(solid, edge_id, size, entry).map(|_| ())
}

/// The planar support face whose outline clips a concave edge's fill, when
/// the fill's contact runs past that face's outer boundary into air and
/// nowhere else (lane F row 5). `None` for every other edge, including one
/// that fits.
pub(super) fn concave_clip_face(solid: &BrepSolid, edge_id: u64, size: f64) -> Option<u64> {
    match support_extent(solid, edge_id, size, "") {
        Ok(SupportExtent::ConcaveClip { face, .. }) => Some(face),
        _ => None,
    }
}

enum SupportExtent {
    Fits,
    /// A concave edge overruns only `face`, a plane whose outline neighbours
    /// are all planes parallel to its normal meeting it at sharp convex
    /// edges: the fill clipped by that outline's prism is the blend, and
    /// `refusal` is what the strict check says.
    ConcaveClip { face: u64, refusal: KernelRefusal },
}

/// The slug of [`rollover_only_refusal`]'s refusal (`UnsupportedGeometry`).
pub const TANGENT_ROLLOVER_ONLY_WHAT: &str = "tangent_rollover_only";

/// Whether `refusal` is [`rollover_only_refusal`]'s.
pub fn is_rollover_only(refusal: &KernelRefusal) -> bool {
    matches!(&refusal.class, crate::RefusalClass::UnsupportedGeometry { what } if what == TANGENT_ROLLOVER_ONLY_WHAT)
}

// The edges whose reach was met only through a tangent neighbour the SIDED
// rule admits (`neighbour_carries_ball_sided`): a rollover lane can follow
// that neighbour, no lane on the mates' own carriers can. Cleared as each
// outermost blend operation starts (`BlendOperation::enter`); read by the
// cutter fallback (`rollover_only_refusal`). Before 2026-12-11 it was cleared
// only at a fillet's selection checks when that fillet was the outermost
// operation, which no public route is (each enters two), so records outlived
// their operation and a later fillet on another solid, whose selection held an
// edge with a recorded id, lost its cutter fallback.
thread_local! {
    static ROLLOVER_ONLY: std::cell::RefCell<Vec<(u64, KernelRefusal)>> = const { std::cell::RefCell::new(Vec::new()) };
}

pub(crate) fn clear_rollover_only() {
    ROLLOVER_ONLY.with(|cell| cell.borrow_mut().clear());
}

/// Run `action` with its own, empty rollover-only record, and give the
/// caller's back after: for a round asked afresh on a scratch body inside
/// another round (`consumed_edge_trim`), whose records name that body's edge
/// ids and must not reach the caller's checks, nor a later operation's.
pub(super) fn with_own_rollover_only<T>(action: impl FnOnce() -> T) -> T {
    let previous = ROLLOVER_ONLY.with(|cell| std::mem::take(&mut *cell.borrow_mut()));
    let result = action();
    ROLLOVER_ONLY.with(|cell| *cell.borrow_mut() = previous);
    result
}


/// The reach refusal of a selected edge that only a rollover can build, if
/// any of `edge_ids` is one: the lanes that ride the mates' own carriers
/// (the exact cutter's tool) would build the pad on the mate's extension
/// past the tangent edge, over air.
pub(super) fn rollover_only_refusal(edge_ids: &[u64]) -> Option<KernelRefusal> {
    ROLLOVER_ONLY.with(|cell| cell.borrow().iter().find(|(id, _)| edge_ids.contains(id)).map(|(_, refusal)| refusal.clone()))
}

// Lane N (2026-10-28): the support faces' sampled boundaries, per selection
// check (`SupportBoundaryScope`, opened around the fillet entry's loop over
// its selected edges on ONE solid; closed when it drops), keyed by face id,
// size bits and the ball's side. `None` outside a scope: nothing is kept.
thread_local! {
    static SUPPORT_BOUNDARIES: std::cell::RefCell<Option<rustc_hash::FxHashMap<(u64, u64, Option<bool>), (Vec<Vec3>, Vec<u64>)>>> = const { std::cell::RefCell::new(None) };
}

pub(super) struct SupportBoundaryScope(Option<rustc_hash::FxHashMap<(u64, u64, Option<bool>), (Vec<Vec3>, Vec<u64>)>>);

impl SupportBoundaryScope {
    pub(super) fn open() -> Self {
        SupportBoundaryScope(SUPPORT_BOUNDARIES.with(|cell| cell.replace(Some(Default::default()))))
    }
}

impl Drop for SupportBoundaryScope {
    fn drop(&mut self) {
        let previous = self.0.take();
        SUPPORT_BOUNDARIES.with(|cell| *cell.borrow_mut() = previous);
    }
}

fn support_extent(
    solid: &BrepSolid,
    edge_id: u64,
    size: f64,
    entry: &str,
) -> Result<SupportExtent, KernelRefusal> {
    // The unsigned pass first: what it admits, every lane may build. What
    // only the sided pass admits needs a rollover (lane N census row 5).
    match support_extent_pass(solid, edge_id, size, entry, false) {
        Ok(SupportExtent::Fits) => Ok(SupportExtent::Fits),
        unsigned => match support_extent_pass(solid, edge_id, size, entry, true) {
            Ok(SupportExtent::Fits) => {
                if let Err(refusal) = &unsigned {
                    let named = KernelRefusal::unsupported(
                        KernelStage::Classify,
                        TANGENT_ROLLOVER_ONLY_WHAT,
                        format!(
                            "{entry}: edge {edge_id}'s rolling ball reaches its supports only by rolling over a tangent \
                             neighbour that curves AWAY from it (a ball on the far side of a surface's curvature fits at \
                             any radius), and no lane that can follow it applies: the closed-rim rollover takes one \
                             closed edge, and every other lane rides the mates' own carriers past the tangent edge, where \
                             the blend would fill over air. On the mates alone: {}",
                            refusal.message
                        ),
                    );
                    ROLLOVER_ONLY.with(|cell| cell.borrow_mut().push((edge_id, named)));
                    crate::blend::record_count("count.support_extent.rollover_only", 1);
                }
                Ok(SupportExtent::Fits)
            }
            _ => unsigned,
        },
    }
}

fn support_extent_pass(
    solid: &BrepSolid,
    edge_id: u64,
    size: f64,
    entry: &str,
    sided: bool,
) -> Result<SupportExtent, KernelRefusal> {
    // Diagnostic (lane F, 2026-10-15).
    if brep_geometry::env_read::var_os("BREP_NO_SUPPORT_EXTENT").is_some() {
        return Ok(SupportExtent::Fits);
    }
    let Ok(cross) = analyze_edge(solid, edge_id, size) else {
        return Ok(SupportExtent::Fits);
    };
    let Ok((_, faces)) = edge_and_faces(solid, edge_id) else {
        return Ok(SupportExtent::Fits);
    };
    if faces.len() != 2 {
        return Ok(SupportExtent::Fits);
    }
    let phi = cross
        .into_first
        .dot(cross.into_second)
        .clamp(-1.0, 1.0)
        .acos();
    // Tangent supports are already refused by `analyze_edge`; a degenerate
    // wedge here would only make `reach` meaningless.
    if !(phi > 1e-9) || phi >= std::f64::consts::PI - 1e-9 {
        return Ok(SupportExtent::Fits);
    }
    let reach = size / (phi * 0.5).tan();
    if !reach.is_finite() || reach <= 0.0 {
        return Ok(SupportExtent::Fits);
    }
    let (center, axis, sweep) = match &cross.path {
        EdgePath::Circular {
            center,
            axis,
            sweep,
        } => (*center, *axis, *sweep),
        EdgePath::Straight { .. } => (Vec3::default(), Vec3::default(), 0.0),
    };
    let straight = matches!(cross.path, EdgePath::Straight { .. });
    const SAMPLES: usize = 8;
    // Every station is read before deciding (lane F row 2, 2026-10-15;
    // `BREP_SUPPORT_EXTENT_STRICT=1` restores the refusal at the first overrun
    // station, for comparison). A CONVEX edge whose ball runs off ONE support while
    // it still touches the other is admitted at that station when the overrun leaves
    // that support across a SHARP CONVEX edge — out of the part into air, so the
    // overrunning wall removes only material the solid does not have and the third
    // face it meets clips it. An overrun across a concave or tangent edge hands the
    // ball to a third face it would cut into (a bore's last wall ending at the far
    // mouth's blend) and still refuses; so does a station where the ball runs off
    // BOTH supports, tangent to nothing (the 20-cube at r = 25 below), and a concave
    // edge at any unsupported station, whose pad overhangs the part unclipped
    // (lCount_413 +1.0 % volume).
    let partial = brep_geometry::env_read::var_os("BREP_SUPPORT_EXTENT_STRICT").is_none();
    let mut overrun = [0u8; SAMPLES + 1];
    let angular = crate::KernelTolerances::for_solid(solid, 1e-7).angular;
    // The boundary edge the overrun leaves its support across: the one
    // nearest the segment from the station to the contact point.
    let exits_into_air = |edges: &[&EdgeRecord], station: Vec3, contact: Vec3| {
        let span = contact.sub(station);
        let to_segment = |point: Vec3| {
            let along = (point.sub(station).dot(span) / span.dot(span)).clamp(0.0, 1.0);
            point.sub(station.add(span.scale(along))).length()
        };
        let exit = edges
            .iter()
            .filter(|border| border.id != edge_id)
            .map(|border| {
                let nearest = (0..=64)
                    .filter_map(|step| {
                        let t = border.t0 + (border.t1 - border.t0) * step as f64 / 64.0;
                        border.curve.evaluate(t).ok().map(to_segment)
                    })
                    .fold(f64::INFINITY, f64::min);
                (border.id, nearest)
            })
            .min_by(|a, b| a.1.total_cmp(&b.1));
        exit.is_some_and(|(exit_id, _)| {
            scan_dihedral(solid, exit_id)
                .is_ok_and(|profile| profile.samples > 0 && profile.max_angle < std::f64::consts::PI - angular)
        })
    };
    // Which side of the material the ball is on, read once and only when a
    // tangent neighbour asks: a concave edge's ball is outside, a convex
    // edge's inside, a mixed or unread one unknown.
    let ball_side = std::cell::OnceCell::new();
    let ball_outside = || -> Option<bool> {
        if !sided {
            return None;
        }
        *ball_side.get_or_init(|| {
            let scanned = scan_dihedral(solid, edge_id).ok();
            let read = scanned.as_ref().and_then(|profile| match (profile.any_convex, profile.any_concave) {
                (false, true) => Some(true),
                (true, false) => Some(false),
                _ => None,
            });
            // `BREP_FILLET_ROLLOVER_BUILD`: a scan that read NO sample (its
            // sign probe jumped a support narrower than its step: a lip's
            // 0.25-wide underside strip, probed 0.5 out) takes the side from
            // the cross-section `analyze_edge` already read. A mixed reading
            // stays unknown; only this pass reads the fallback.
            match read {
                None if rollover_build_on() && scanned.as_ref().is_none_or(|profile| profile.samples == 0) => Some(!cross.convex),
                read => read,
            }
        })
    };
    let mut first_refusal: Option<KernelRefusal> = None;
    // Which support each overrun station ran off (bit 0 = first, 1 = second).
    let mut overrun_faces = [0u8; SAMPLES + 1];
    for (support, (face, into)) in
        [(faces[0], cross.into_first), (faces[1], cross.into_second)].into_iter().enumerate()
    {
        // The face's own boundary, in 3D.  The test below is a BOUND, not a
        // containment test, and deliberately so: `project_point_to_surface`
        // clamps to the carrier's parameter rectangle, so a contact point past
        // a box face's own patch comes back AT the boundary with a residual —
        // exactly the census case — and `parameter_point_in_face` then
        // classifies the clamped point Inside.  Measuring how far the face
        // itself reaches along the into-direction needs no inversion, and it
        // gives a face that reaches far enough somewhere the benefit of the
        // doubt even if it does not reach there at this station. Samples can
        // establish sufficient reach, but only a control-hull upper bound on
        // every trimmed boundary curve can establish insufficient reach.
        //
        // The reach is measured over this face's boundary AND over the
        // boundary of every face joined to it TANGENTIALLY.  A support that
        // runs off a face across a G1 join has not run out of support: the
        // neighbour continues the same smooth wall and the rolling ball rolls
        // straight onto it.  That is not a corner case here — it is the
        // reported one: a bore mouth whose rim is TANGENT to an adjacent
        // fillet's contact line pinches its own face to zero width at the
        // touch point, so the face's own reach there is exactly 0 and every
        // radius would be refused.  One hop is what a single G1 edge buys and
        // all this check needs; a SHARP neighbour is deliberately not
        // included, because running off one of those is the case this check
        // exists to refuse.  Nor is a tangent neighbour the ball cannot
        // actually roll onto — one curving as tightly as the ball or tighter
        // (`neighbour_carries_ball_sided`): the far mouth's own round on a blended
        // through-hole is G1 with the wall and still no wall to lie on.
        let mut boundary: Vec<Vec3> = Vec::new();
        let mut boundary_edges = Vec::new();
        // The face's sampled boundary and its admitted tangent neighbours'
        // depend on the face, the size and the ball's side only: read once
        // per selection check (`SupportBoundaryScope`) for every edge that
        // has this face for a support.
        let side = ball_outside();
        let key = (face.id, size.to_bits(), side);
        let cached = SUPPORT_BOUNDARIES.with(|cell| cell.borrow().as_ref().and_then(|map| map.get(&key).cloned()));
        if let Some((points, edge_ids)) = cached {
            boundary = points;
            boundary_edges = edge_ids.iter().filter_map(|id| solid.edges.iter().find(|e| e.id == *id)).collect();
        } else {
            let mut sample_face = |sampled: &FaceRecord, boundary: &mut Vec<Vec3>| {
                for loop_record in &sampled.loops {
                    for coedge in &loop_record.coedges {
                        let Some(border) = solid.edges.iter().find(|e| e.id == coedge.edge_id) else {
                            continue;
                        };
                        boundary_edges.push(border);
                        for step in 0..=SAMPLES {
                            let t = border.t0 + (border.t1 - border.t0) * step as f64 / SAMPLES as f64;
                            if let Ok(point) = border.curve.evaluate(t) {
                                boundary.push(point);
                            }
                        }
                    }
                }
            };
            sample_face(face, &mut boundary);
            for neighbour in tangent_neighbours(solid, face) {
                if !neighbour_carries_ball_sided(solid, face, neighbour, size, side) {
                    continue;
                }
                sample_face(neighbour, &mut boundary);
            }
            SUPPORT_BOUNDARIES.with(|cell| {
                if let Some(map) = cell.borrow_mut().as_mut() {
                    map.insert(key, (boundary.clone(), boundary_edges.iter().map(|e| e.id).collect()));
                }
            });
        }
        if boundary.is_empty() {
            continue;
        }
        let region = if contact_containment_on() { PlanarRegion::of(solid, face) } else { None };
        let classifier = std::cell::OnceCell::new();
        let class_of = |point: Vec3| {
            classifier
                .get_or_init(|| SolidClassifier::new(solid, crate::KernelTolerances::for_solid(solid, 1e-7).model).ok())
                .as_ref()
                .and_then(|classifier| classifier.classify(point).ok())
                .map(|reading| reading.class)
        };
        let strictly_inside = |point: Vec3| class_of(point) == Some(PointClass::In);
        // `BREP_FILLET_CONCAVE_FILL_OVER_AIR`: a CONCAVE edge's lanes ADD the
        // region between the ball and the edge, so its ball carried on this
        // face's extension over air builds a fill standing over air, where the
        // rolling ball rolls over onto a neighbour that falls away (an L
        // prism's inner corner rounded after the convex corner beside it on
        // the short step, a conformance case rounding onto an earlier round, 0.156 too
        // much volume). Only a convex edge's removal is harmless over air.
        // `BREP_DEBUG_CONCAVE_FILL_OVER_AIR=1` reports each such contact on
        // stderr, so a census can count where the overrun is read.
        let over_air_admitted = |point: Vec3| {
            let over_air = !cross.convex && concave_fill_over_air_on() && class_of(point) == Some(PointClass::Out);
            if over_air && brep_geometry::env_read::var_os("BREP_DEBUG_CONCAVE_FILL_OVER_AIR").is_some() {
                eprintln!(
                    "concave fill over air: {entry}: edge {edge_id} size {size} face {} contact ({:.6}, {:.6}, {:.6})",
                    face.id, point.x, point.y, point.z
                );
            }
            over_air
        };
        let tangent: Vec<&FaceRecord> = if region.is_some() { tangent_neighbours(solid, face) } else { Vec::new() };
        let admitted: Vec<u64> = tangent
            .iter()
            .filter(|neighbour| neighbour_carries_ball_sided(solid, face, neighbour, size, side))
            .map(|neighbour| neighbour.id)
            .collect();
        let tangent: Vec<u64> = tangent.iter().map(|neighbour| neighbour.id).collect();
        let station_at = |fraction: f64| match &cross.path {
            EdgePath::Straight { direction, length } if straight => {
                (cross.start.add(direction.scale(length * fraction)), into)
            }
            _ => {
                let angle = sweep * fraction;
                (
                    center.add(rotate_about(cross.start.sub(center), axis, angle)),
                    rotate_about(into, axis, angle),
                )
            }
        };
        for step in 0..=SAMPLES {
            let fraction = step as f64 / SAMPLES as f64;
            let (station, direction) = station_at(fraction);
            let extent = boundary
                .iter()
                .map(|point| point.sub(station).dot(direction))
                .fold(f64::NEG_INFINITY, f64::max);
            if !extent.is_finite() {
                continue;
            }
            // `BREP_FILLET_CONTACT_CONTAINMENT`: on a planar support the
            // contact itself is placed, not bounded. A face that reaches far
            // enough SOMEWHERE (a ring of underside strip, whose far side is
            // always far along the contact direction) passes the bound at a
            // station whose contact lies off it; read exactly, that contact
            // is an overrun unless it leaves across a tangent edge onto a
            // neighbour this pass admits.
            // Onto a neighbour on the SAME carrier (a face split along a
            // seam of one plane) the extension is the neighbour and every lane
            // builds it; onto a different carrier only a rollover does, so
            // the unsigned pass counts it an overrun and the sided pass
            // admits it (recorded rollover-only, `support_extent`).
            // Only an exit across a TANGENT edge is read: off a sharp edge, or
            // near an end where a corner takes the ball, the bound above keeps
            // its benefit of the doubt.
            // The end stations are the corners' (a vertex blend or the next
            // stripe takes the ball there), and the edge's other support is
            // never the neighbour rolled onto.
            let interior = step != 0 && step != SAMPLES;
            let other = faces[1 - support].id;
            let contact_off = interior && region.as_ref().is_some_and(|region| {
                let contact = station.add(direction.scale(reach));
                if region.contains(contact) {
                    return false;
                }
                let Some(across) = region.first_crossing(station, contact, edge_id).and_then(|edge| face_across_edge(solid, face, edge)) else {
                    return false;
                };
                if across == other {
                    return false;
                }
                // The lanes build the ball on this face's extension. That ball
                // is the rolling ball only while its contact there is ON the
                // body or over air (the neighbour continues the carrier, or
                // falls away under it); a contact strictly INSIDE the body
                // leaves the ball floating off the neighbour, which only a
                // rollover builds. The unsigned pass counts that an overrun,
                // the sided pass admits it (recorded rollover-only).
                tangent.contains(&across)
                    && !(admitted.contains(&across) && (side.is_some() || !(strictly_inside(contact) || over_air_admitted(contact))))
            });
            // Equality is the LIMIT case and it is exact: at r = the support's
            // own width the contact lands on the far boundary, the support is
            // consumed whole, and the network builds it to the closed form
            // (5F/9E/6V on a cube, 1e-11).  Refuse strictly beyond the band
            // the surgery SNAPS a rail across (`consumed_band`): a wider
            // slack admits a rail that runs off its face and is neither
            // snapped nor refused.
            if !contact_off && reach <= extent + crate::blend::consumed_band(solid) {
                continue;
            }
            let required = reach - crate::blend::consumed_band(solid);
            let extent = boundary_edges
                .iter()
                .map(|border| match crate::edge_subcurve::edge_subcurve(border) {
                    Ok(curve) => boundary_extent_bound(&curve, station, direction, required, 0),
                    Err(_) => f64::INFINITY,
                })
                .fold(f64::NEG_INFINITY, f64::max);
            if !contact_off && extent >= required {
                continue;
            }
            // `BREP_FILLET_SAME_CONVEXITY_CREASE`, read only where the station
            // would otherwise be an overrun: past a tangent edge onto a
            // neighbour that bends toward the ball's side (the earlier round of
            // a short side's other corner, of this edge's own convexity), the
            // ball riding this face's carrier on keeps its radius as if the face
            // ran on, and the result is trimmed against the neighbour along a
            // crease. Its carrier runs on only through what the blend leaves as
            // it is: over air for a convex edge, whose cutter removes, inside the
            // body for a concave one, whose fill adds. Read in the unsigned pass;
            // a neighbour bending the other way is a rollover, read as before.
            // At an end station the contact lies on the face's end edge; the
            // test reads it a hair inside the edge instead.
            let crease = side.is_none()
                && same_convexity_crease_on()
                && region.as_ref().is_some_and(|region| {
                    let (station, direction) = if interior { (station, direction) } else { station_at(fraction.clamp(1e-3, 1.0 - 1e-3)) };
                    let contact = station.add(direction.scale(reach));
                    if region.contains(contact) {
                        return false;
                    }
                    let Some(across) = region.first_crossing(station, contact, edge_id).and_then(|edge| face_across_edge(solid, face, edge)) else {
                        return false;
                    };
                    across != other
                        && tangent.contains(&across)
                        && class_of(contact) == Some(if cross.convex { PointClass::Out } else { PointClass::In })
                });
            if crease {
                // `BREP_DEBUG_SAME_CONVEXITY_CREASE=1` reports each such station.
                if brep_geometry::env_read::var_os("BREP_DEBUG_SAME_CONVEXITY_CREASE").is_some() {
                    eprintln!("same convexity crease: {entry}: edge {edge_id} size {size} face {} station {step}", face.id);
                }
                continue;
            }
            let reaches = if contact_off && extent >= required {
                "its contact there lies off that face, past an edge no lane can roll the ball across".to_string()
            } else {
                format!("that face only reaches {extent:.6} there")
            };
            let refusal = KernelRefusal::input(
                KernelStage::Classify,
                "support_extent",
                format!(
                    "{entry}: {size} is too large for the faces it must lie on — the blend would \
                     meet face {} at {reach:.6} from the edge (reach = size·cot(φ/2), φ = {:.3}°), \
                     but {reaches}. A rolling ball that cannot touch \
                     both supports is tangent to neither, so what would be built is not a blend of \
                     this edge: reduce the size, or select the neighbouring faces' edges too so the \
                     blend has somewhere to run.",
                    face.id,
                    phi.to_degrees(),
                ),
            );
            if !partial {
                return Err(refusal);
            }
            overrun_faces[step] |= 1 << support;
            let contact = station.add(direction.scale(reach));
            overrun[step] += if exits_into_air(&boundary_edges, station, contact) { 1 } else { 2 };
            first_refusal.get_or_insert(refusal);
        }
    }
    let Some(refusal) = first_refusal else {
        return Ok(SupportExtent::Fits);
    };
    // A support that narrows to a CUSP at an end of the edge runs out under
    // the ball near that end by construction, and the network tapers the
    // round to zero at the tip there (`blend/taper_runout.rs`;
    // the concave-sliver report's sliver, cusped at both ends of a concave arc). Every overrun
    // station on such a support, on that end's half of the edge, is the
    // taper's; any other overrun still answers as below. CONCAVE edges only:
    // a convex edge's overrun has its own admission below, and its cusped
    // ends keep the free end when no taper is planned (the network refuses a
    // concave one instead, `blend/network.rs`).
    if !cross.convex && crate::blend::taper_runout::taper_runout_switch() && crate::blend::relief::relief_switch() {
        if let Some(edge) = solid.edges.iter().find(|edge| edge.id == edge_id) {
            let tapered = (0..=SAMPLES).all(|step| {
                let bits = overrun_faces[step];
                if bits == 0 {
                    return true;
                }
                if 2 * step == SAMPLES {
                    return false;
                }
                let vertex = if 2 * step < SAMPLES { edge.start_vertex_id } else { edge.end_vertex_id };
                (0..2).filter(|support| bits & (1 << support) != 0).all(|support| {
                    crate::blend::taper_runout::cusped_at(solid, edge, faces[support], vertex)
                })
            });
            if tapered {
                return Ok(SupportExtent::Fits);
            }
        }
    }
    if cross.convex {
        return if overrun.contains(&2) { Err(refusal) } else { Ok(SupportExtent::Fits) };
    }
    // A concave edge: its pad is admitted only where one clip makes it exact.
    let ran_off = overrun_faces.iter().fold(0u8, |all, bits| all | bits);
    let support = match ran_off {
        0b01 => 0,
        0b10 => 1,
        _ => return Err(refusal),
    };
    match concave_clip_outline(solid, faces[support], edge_id, angular) {
        Some(_) => {
            // `BREP_DEBUG_CONCAVE_CLIP=1` reports each admitted clip and how many
            // stations ran off the support (all of them: the ball rides the
            // outline the whole way; some: it rides part of it).
            if brep_geometry::env_read::var_os("BREP_DEBUG_CONCAVE_CLIP").is_some() {
                let off = overrun_faces.iter().filter(|bits| **bits != 0).count();
                eprintln!("concave clip: {entry}: edge {edge_id} size {size} face {} stations off {off}/{} thread {:?}", faces[support].id, overrun_faces.len(), std::thread::current().name());
            }
            Ok(SupportExtent::ConcaveClip { face: faces[support].id, refusal })
        }
        None => Err(refusal),
    }
}

/// The outline of `face` that clips a concave edge's fill: every loop that
/// does not hold `edge_id`, when `face` is a plane and every edge of those
/// loops is a sharp convex edge to a wall parallel to `face`'s normal (a plane
/// containing it, or a cylinder about an axis along it), so the region's prism
/// along that normal IS the walls the fill runs into: the outer loop's side
/// planes and each hole's own wall (lane F). The loops' indices in
/// `face.loops`, the outer loop (the largest projected area) first, then the
/// holes.
pub(super) fn concave_clip_outline(
    solid: &BrepSolid,
    face: &FaceRecord,
    edge_id: u64,
    angular: f64,
) -> Option<Vec<usize>> {
    if !matches!(face.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. })) {
        return None;
    }
    let mut loops: Vec<usize> = (0..face.loops.len())
        .filter(|&index| face.loops[index].coedges.iter().all(|coedge| coedge.edge_id != edge_id))
        .collect();
    if loops.is_empty() || loops.len() + 1 != face.loops.len() {
        return None;
    }
    let anchor = solid.edges.iter().find(|edge| edge.id == edge_id)?.curve.evaluate(0.0).ok()?;
    let (_, normal) = face_plane_normal(face, anchor).ok()?;
    let mut areas = Vec::with_capacity(loops.len());
    for &index in &loops {
        let mut samples = Vec::new();
        for coedge in &face.loops[index].coedges {
            let (border, mates) = edge_and_faces(solid, coedge.edge_id).ok()?;
            let side = mates.iter().find(|mate| mate.id != face.id)?;
            let wall = match side.surface.analytic() {
                Some(crate::AnalyticSurface::Plane { .. }) => {
                    let (_, side_normal) = face_plane_normal(side, border.curve.evaluate(border.t0).ok()?).ok()?;
                    side_normal.dot(normal).abs() <= angular
                }
                Some(crate::AnalyticSurface::RuledRevolution { frame, rho0, rho1, .. }) => {
                    let scale = rho0.abs().max(rho1.abs()).max(1.0);
                    (rho0 - rho1).abs() <= 1e-9 * scale && frame.axis.cross(normal).length() <= angular
                }
                _ => false,
            };
            if !wall {
                return None;
            }
            let sharp = scan_dihedral(solid, border.id)
                .is_ok_and(|profile| profile.samples > 0 && profile.max_angle < std::f64::consts::PI - angular);
            if !sharp {
                return None;
            }
            let curve = crate::edge_subcurve::edge_subcurve(border).ok()?;
            let [t0, t1] = curve.domain().ok()?;
            for step in 0..16 {
                let fraction = if coedge.forward { step as f64 / 16.0 } else { 1.0 - step as f64 / 16.0 };
                samples.push(curve.evaluate(t0 + (t1 - t0) * fraction).ok()?);
            }
        }
        areas.push(crate::polygon::newell_normal(&samples).dot(normal).abs());
    }
    let outer = (0..loops.len()).max_by(|&a, &b| areas[a].total_cmp(&areas[b]))?;
    loops.swap(0, outer);
    Some(loops)
}

/// A grown face that is the FULL-TURN revolution of its own u = 0 row about
/// an axis: `(axis origin, unit axis, [ρmin, ρmax, zmin, zmax], a point of
/// the box's interior)`, where the box is the meridian (ρ, z) extent of the
/// generatrix's control hull — it holds the generatrix (positive weights) and
/// so, revolved, the whole carrier and every trimmed piece of it. Read from
/// the net alone: the axis from the first column's u circle, the net rebuilt
/// by `make_revolution` from that axis and row and compared to `1e-12` of its
/// size; the row in one meridian half-plane (ρ is then linear on its hull).
/// `None` for anything else, a partial turn included.
fn revolution_band(surface: &crate::NurbsSurface) -> Option<(Vec3, Vec3, [f64; 4], Vec3)> {
    const DELTA: f64 = 1e-12;
    let net = &surface.control_points;
    if surface.degree_u != 2 || net.len() != 9 || net.iter().any(|row| row.len() != net[0].len()) || net[0].len() < 2 {
        return None;
    }
    let at = |i: usize| net[i][0].point().ok();
    let (first, quarter, opposite) = (at(0)?, at(2)?, at(4)?);
    let origin = first.add(opposite).scale(0.5);
    let axis = first.sub(origin).cross(quarter.sub(origin)).normalized().ok()?;
    let generatrix = crate::NurbsCurve::new(surface.degree_v, surface.knots_v.clone(), net[0].clone()).ok()?;
    let rebuilt = crate::make_revolution(origin, axis, &generatrix, std::f64::consts::TAU).ok()?;
    let same_bits = |a: &[f64], b: &[f64]| a.len() == b.len() && a.iter().zip(b).all(|(x, y)| x.to_bits() == y.to_bits());
    if !same_bits(&surface.knots_u, &rebuilt.knots_u) || !same_bits(&surface.knots_v, &rebuilt.knots_v) || rebuilt.degree_u != 2 {
        return None;
    }
    let size = net.iter().flatten().filter_map(|c| c.point().ok()).fold(0f64, |m, q| m.max(q.x.abs()).max(q.y.abs()).max(q.z.abs()));
    if !(size > 0.) || rebuilt.control_points.len() != net.len() || rebuilt.control_points.iter().zip(net).any(|(a, b)| a.len() != b.len()) {
        return None;
    }
    let close = net.iter().flatten().zip(rebuilt.control_points.iter().flatten()).all(|(a, b)| {
        a.w > 0.
            && b.w > 0.
            && (a.w - b.w).abs() <= DELTA * a.w.abs().max(b.w.abs())
            && (a.x / a.w - b.x / b.w).abs() <= DELTA * size
            && (a.y / a.w - b.y / b.w).abs() <= DELTA * size
            && (a.z / a.w - b.z / b.w).abs() <= DELTA * size
    });
    if !close {
        return None;
    }
    // The meridian half-plane of the u = 0 row: through the axis and the
    // first column's radial direction.
    let radial_of = |q: Vec3| {
        let d = q.sub(origin);
        d.sub(axis.scale(d.dot(axis)))
    };
    let x_axis = radial_of(first).normalized().ok()?;
    let normal = axis.cross(x_axis);
    let mut bounds = [f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY];
    for control in &net[0] {
        let q = control.point().ok()?;
        let d = q.sub(origin);
        if d.dot(normal).abs() > DELTA * size {
            return None;
        }
        let (x, z) = (d.dot(x_axis), d.dot(axis));
        if !(x >= 0.) {
            return None;
        }
        bounds = [bounds[0].min(x), bounds[1].max(x), bounds[2].min(z), bounds[3].max(z)];
    }
    if !(bounds[1] > bounds[0] || bounds[3] > bounds[2]) {
        return None;
    }
    let interior = origin
        .add(x_axis.scale(0.5 * (bounds[0] + bounds[1])))
        .add(axis.scale(0.5 * (bounds[2] + bounds[3])));
    Some((origin, axis, bounds, interior))
}

/// Does no face of `original` reach into the open box `ρ ∈ (ρmin, ρmax),
/// z ∈ (zmin, zmax)` about `(origin, axis)`, past `tol`? Each face is cleared
/// EXACTLY, never by a sample: a plane perpendicular to the axis by its level,
/// a coaxial cylinder by its radius (the whole carriers), any other face by
/// the meridian extent of its control hull — z is linear on the hull, and ρ
/// convex, so the hull's largest ρ is a control point's.
fn revolution_box_clear(original: &BrepSolid, origin: Vec3, axis: Vec3, [rho0, rho1, z0, z1]: [f64; 4], tol: f64) -> bool {
    const PARALLEL: f64 = 1e-12;
    original.shells.iter().flat_map(|shell| &shell.faces).all(|face| {
        let surface = &face.surface;
        match surface.analytic() {
            Some(crate::AnalyticSurface::Plane { origin: at, u_dir, v_dir, .. }) => {
                if let Ok(normal) = u_dir.cross(*v_dir).normalized() {
                    if normal.cross(axis).length() <= PARALLEL {
                        let level = at.sub(origin).dot(axis);
                        if level >= z1 - tol || level <= z0 + tol {
                            return true;
                        }
                    }
                }
            }
            Some(crate::AnalyticSurface::RuledRevolution { frame, rho0: a, rho1: b, .. }) if a == b => {
                let offset = frame.origin.sub(origin);
                let off_axis = offset.sub(axis.scale(offset.dot(axis))).length();
                if frame.axis.cross(axis).length() <= PARALLEL && off_axis <= tol && (*a >= rho1 - tol || *a <= rho0 + tol) {
                    return true;
                }
            }
            _ => {}
        }
        let (mut low, mut high, mut far) = (f64::INFINITY, f64::NEG_INFINITY, 0f64);
        for control in surface.control_points.iter().flatten() {
            let Ok(q) = control.point() else { return false };
            if !(control.w > 0.) {
                return false;
            }
            let d = q.sub(origin);
            let z = d.dot(axis);
            low = low.min(z);
            high = high.max(z);
            far = far.max(d.sub(axis.scale(z)).length());
        }
        high <= z0 + tol || low >= z1 - tol || far <= rho0 + tol
    })
}

/// The interference verdict for a body whose every grown face is a full-turn
/// revolution band (`revolution_band`) about an axis no face of the original
/// enters inside the band's meridian box `A`: `int A` is connected and misses
/// the original's boundary, so every point of `A` that is not ON the boundary
/// shares the class of one interior point; the bands lie in their `A`, and
/// every fresh edge bounds a band. One classification per band then decides
/// what the edge and face samples would: `Some(true)` clear (no sample can be
/// on the forbidden side), `None` when any condition does not hold (the
/// samples run, as before). Never `Some(false)`: a forbidden interior point
/// is the samples' to report.
fn revolution_interference_certificate(
    original: &BrepSolid,
    result: &BrepSolid,
    grown: &[&FaceRecord],
    fresh_edges: &[u64],
    forbidden: PointClass,
    classifier: &SolidClassifier,
    tol: f64,
) -> Option<bool> {
    if grown.is_empty() {
        return None;
    }
    let mut banded: Vec<u64> = Vec::with_capacity(grown.len());
    for face in grown {
        let (origin, axis, bounds, interior) = revolution_band(&face.surface)?;
        if !revolution_box_clear(original, origin, axis, bounds, tol) {
            return None;
        }
        let class = classifier.classify(interior).ok()?.class;
        if class == forbidden || class == PointClass::On {
            return None;
        }
        banded.push(face.id);
    }
    // Every fresh edge bounds a band: its samples are points of the band.
    let on_band = |edge_id: u64| {
        result.shells.iter().flat_map(|shell| &shell.faces).filter(|face| banded.contains(&face.id)).any(|face| {
            face.loops.iter().flat_map(|l| &l.coedges).any(|coedge| coedge.edge_id == edge_id)
        })
    };
    fresh_edges.iter().all(|&edge_id| on_band(edge_id)).then_some(true)
}

/// Lane N row 1 (2026-10-28): the interference certificate for bands that are
/// not full-turn revolutions. `BREP_INTERFERENCE_BAND_CERT=1`/`on` turns it
/// on, `=0`/`off` off; ON by default since lane N's promotion (2026-10-28).
const BAND_CERT_DEFAULT: bool = true;

#[deprecated(since = "0.40.0", note = "always on; removed in 0.41.0")]
pub fn interference_band_cert_on() -> bool {
    interference_band_cert_switch()
}

pub(crate) fn interference_band_cert_switch() -> bool {
    switch!("BREP_INTERFERENCE_BAND_CERT", BAND_CERT_DEFAULT)
}


/// A convex region `A` a grown face lies in — a hull of points or a solid
/// sector, in the same `FaceExtent` terms an original face's extent is
/// read in — with a point of `int A`.
///
/// * A face on a FULL sphere carrier whose three non-degenerate edges meet
///   at three points `Tᵢ = C + r·nᵢ` with mutually orthogonal `nᵢ` — a corner
///   patch, fitted or the exact octant — lies in the cube spanned at `C` by
///   `r·n₁, r·n₂, r·n₃` (its points are `C + r·u` with `u` in that octant), and
///   the cube's centre is a point of its interior.
/// * Any other face lies in the convex hull of its control net (positive
///   weights), whose vertices are the net's points and whose interior holds
///   the net's centroid when the net spans three dimensions.
///
/// * A carrier linear in neither direction that is a partial revolution —
///   the network's exact torus rows — lies in its pie (`revolution_pie_region`).
///
/// `None` for a face no rule reads: a sphere patch that is not an
/// orthogonal corner, a weight that is not positive, a flat net.
fn band_region(face: &FaceRecord, result: &BrepSolid) -> Option<(FaceExtent, Vec3)> {
    let surface = &face.surface;
    if let Some(crate::AnalyticSurface::Sphere { frame, radius }) = surface.analytic() {
        let centre = frame.origin;
        let r = *radius;
        if !(r > 0.0) {
            return None;
        }
        let mut tangent_points: Vec<Vec3> = Vec::with_capacity(3);
        for coedge in face.loops.iter().flat_map(|l| &l.coedges) {
            let edge = result.edges.iter().find(|edge| edge.id == coedge.edge_id)?;
            if edge.degenerate {
                continue;
            }
            for t in [edge.t0, edge.t1] {
                let point = edge.curve.evaluate(t).ok()?;
                if !tangent_points.iter().any(|known| known.sub(point).length() <= 1e-9 * (1.0 + r)) {
                    tangent_points.push(point);
                }
            }
        }
        if tangent_points.len() != 3 {
            return None;
        }
        let mut normals = [Vec3::default(); 3];
        for (k, point) in tangent_points.iter().enumerate() {
            let radial = point.sub(centre);
            if (radial.length() - r).abs() > 1e-9 * (1.0 + r) {
                return None;
            }
            normals[k] = radial.scale(1.0 / r);
        }
        if (0..3).any(|i| ((i + 1)..3).any(|j| normals[i].dot(normals[j]).abs() > 1e-9)) {
            return None;
        }
        let mut vertices = Vec::with_capacity(8);
        for mask in 0..8u8 {
            let mut vertex = centre;
            for (k, normal) in normals.iter().enumerate() {
                if mask & (1 << k) != 0 {
                    vertex = vertex.add(normal.scale(r));
                }
            }
            vertices.push(vertex);
        }
        let interior = centre.add(normals[0].add(normals[1]).add(normals[2]).scale(0.5 * r));
        return Some((FaceExtent::Hull(vertices), interior));
    }
    // The face's own uv range, from its pcurves' nets (a pcurve lies in its
    // net's hull), clamped to the domain.
    let ([u0, u1], [v0, v1]) = (surface.domain_u().ok()?, surface.domain_v().ok()?);
    let (mut u_lo, mut u_hi, mut v_lo, mut v_hi) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
    for coedge in face.loops.iter().flat_map(|l| &l.coedges) {
        for control in &coedge.pcurve.control_points {
            if !(control.w > 0.0) {
                return None;
            }
            let (u, v) = (control.x / control.w, control.y / control.w);
            if !u.is_finite() || !v.is_finite() {
                return None;
            }
            u_lo = u_lo.min(u);
            u_hi = u_hi.max(u);
            v_lo = v_lo.min(v);
            v_hi = v_hi.max(v);
        }
    }
    if !(u_lo <= u_hi && v_lo <= v_hi) {
        return None;
    }
    let (u_lo, u_hi, v_lo, v_hi) = (u_lo.max(u0), u_hi.min(u1), v_lo.max(v0), v_hi.min(v1));
    // Along a direction the carrier is linear in (two rows, degree 1, the
    // standard knots) the net is restricted to the face's own range: the row
    // at fraction s is the homogeneous interpolation of the two, so the
    // restricted net's hull holds the restricted carrier and the carrier's
    // overshoot past the trims falls away (an exact extrusion band's rails
    // run on past the corner arcs). The other direction keeps its net.
    let mut net: Vec<Vec<crate::Vec4>> = surface.control_points.clone();
    let linear_u = surface.degree_u == 1 && net.len() == 2 && surface.knots_u == [u0, u0, u1, u1] && u1 > u0;
    let linear_v = surface.degree_v == 1 && net.first().is_some_and(|r| r.len() == 2) && surface.knots_v == [v0, v0, v1, v1] && v1 > v0;
    // A carrier linear in neither direction that is a partial revolution — the
    // network's exact torus rows — takes its pie; an extrusion band keeps its
    // restricted net's hull, which is tighter than any pie round its arc.
    if !linear_u && !linear_v {
        if let Some(pie) = revolution_pie_region(face) {
            return Some(pie);
        }
    }
    let lerp = |a: crate::Vec4, b: crate::Vec4, s: f64| crate::Vec4 { x: a.x + (b.x - a.x) * s, y: a.y + (b.y - a.y) * s, z: a.z + (b.z - a.z) * s, w: a.w + (b.w - a.w) * s };
    if linear_u {
        let (s_lo, s_hi) = ((u_lo - u0) / (u1 - u0), (u_hi - u0) / (u1 - u0));
        let (first, second) = (net[0].clone(), net[1].clone());
        net = vec![
            first.iter().zip(&second).map(|(a, b)| lerp(*a, *b, s_lo)).collect(),
            first.iter().zip(&second).map(|(a, b)| lerp(*a, *b, s_hi)).collect(),
        ];
    }
    if linear_v {
        let (s_lo, s_hi) = ((v_lo - v0) / (v1 - v0), (v_hi - v0) / (v1 - v0));
        for row in net.iter_mut() {
            let (a, b) = (row[0], row[1]);
            *row = vec![lerp(a, b, s_lo), lerp(a, b, s_hi)];
        }
    }
    let mut vertices: Vec<Vec3> = Vec::with_capacity(net.len() * 2);
    for control in net.iter().flatten() {
        if !(control.w > 0.0) {
            return None;
        }
        vertices.push(control.point().ok()?);
    }
    if vertices.len() < 4 {
        return None;
    }
    // A large net stands in by its bounding box (`capped_hull`), whose centre
    // is a point of its interior.
    let vertices = capped_hull(vertices);
    let centroid = vertices.iter().fold(Vec3::default(), |acc, v| acc.add(*v)).scale(1.0 / vertices.len() as f64);
    let size = vertices.iter().fold(0f64, |m, v| m.max(v.sub(centroid).length())).max(1e-12);
    // Three dimensions spanned: some vertex sits off the plane of three others.
    let a = vertices[0];
    let b = vertices.iter().copied().max_by(|p, q| p.sub(a).length().partial_cmp(&q.sub(a).length()).unwrap_or(std::cmp::Ordering::Equal))?;
    let ab = b.sub(a);
    if ab.length() <= 1e-9 * size {
        return None;
    }
    let c = vertices.iter().copied().max_by(|p, q| ab.cross(p.sub(a)).length().partial_cmp(&ab.cross(q.sub(a)).length()).unwrap_or(std::cmp::Ordering::Equal))?;
    let normal = ab.cross(c.sub(a));
    if normal.length() <= 1e-9 * size * size {
        return None;
    }
    let normal = normal.normalized().ok()?;
    if vertices.iter().all(|v| v.sub(a).dot(normal).abs() <= 1e-9 * size) {
        return None;
    }
    Some((FaceExtent::Hull(vertices), centroid))
}

/// The pie round a face whose carrier is a rational quadratic revolution
/// in u — `2k + 1` rows, the even rows on parallel circles about one axis and
/// the odd rows their spans' apexes — that the analytic recogniser does not
/// read (the network's exact torus rows keep their carrier's knots): the
/// pie `ρ ≤ ρ₁, z ∈ [z₀, z₁]` over the face's own angular range. The surface point at `(u, v)`
/// is the section at `v` turned by `u`'s angle, the section lies in the
/// meridian hull of the net's first row, so the face lies in the pie; the
/// 3D net's apex rows (at `ρ / cos` of a half span) are not asked. The face's
/// angular range is read off the surface at its pcurves' u extremes, as a
/// sector extent's is; a range past a half turn is not convex and declines.
/// The pie is the same solid sector an original cylinder face's extent is
/// (`FaceExtent::Sector`), read by the same support function. The interior
/// point sits at the pie's middle angle, radius and height.
fn revolution_pie_region(face: &FaceRecord) -> Option<(FaceExtent, Vec3)> {
    let surface = &face.surface;
    let rows = &surface.control_points;
    if surface.degree_u != 2 || rows.len() < 3 || rows.len() % 2 == 0 || rows.iter().any(|row| row.len() != rows[0].len()) || rows[0].len() < 2 {
        return None;
    }
    let columns = rows[0].len();
    let scale = rows.iter().flatten().filter_map(|c| c.point().ok()).fold(0f64, |m, q| m.max(q.x.abs()).max(q.y.abs()).max(q.z.abs())).max(1.0);
    let tol = 1e-9 * scale;
    // Every span of every column: the circle through its two end points with
    // its apex, by the apex weight (cos of the half span relative to the
    // ends'); all share one axis.
    let mut axis: Option<(Vec3, Vec3)> = None; // (a point on it, unit direction)
    for column in 0..columns {
        for span in 0..(rows.len() - 1) / 2 {
            let (a, apex, b) = (rows[2 * span][column], rows[2 * span + 1][column], rows[2 * span + 2][column]);
            if !(a.w > 0.0 && apex.w > 0.0 && b.w > 0.0) {
                return None;
            }
            // The span's weights may be projectively scaled (the exact torus
            // rows carry their carrier's); the arc is unchanged, and the
            // standard form's apex weight is the apex's over the ends' geometric
            // mean.
            let w = apex.w / (a.w * b.w).sqrt();
            if !(w > 0.0 && w < 1.0) {
                return None;
            }
            let (pa, pb, pm) = (a.point().ok()?, b.point().ok()?, apex.point().ok()?);
            let mid = pa.add(pb).scale(0.5);
            let centre = pm.add(mid.sub(pm).scale(1.0 / (1.0 - w * w)));
            let normal = pa.sub(centre).cross(pb.sub(centre)).normalized().ok()?;
            let radius = pa.sub(centre).length();
            if (pb.sub(centre).length() - radius).abs() > tol || (pm.sub(centre).length() - radius / w).abs() > tol {
                return None;
            }
            match axis {
                None => axis = Some((centre, normal)),
                Some((point, direction)) => {
                    let off = centre.sub(point);
                    if normal.cross(direction).length() > 1e-9 || off.sub(direction.scale(off.dot(direction))).length() > tol {
                        return None;
                    }
                }
            }
        }
    }
    let (origin, axis) = axis?;
    // The section: the first row's points in the meridian (ρ, z) plane.
    let (mut rho_lo, mut rho_hi, mut z_lo, mut z_hi) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
    for control in &rows[0] {
        let d = control.point().ok()?.sub(origin);
        let z = d.dot(axis);
        let rho = d.sub(axis.scale(z)).length();
        rho_lo = rho_lo.min(rho);
        rho_hi = rho_hi.max(rho);
        z_lo = z_lo.min(z);
        z_hi = z_hi.max(z);
    }
    if !(rho_hi > tol && z_hi >= z_lo) {
        return None;
    }
    let x_axis = {
        let d = rows[0][0].point().ok()?.sub(origin);
        d.sub(axis.scale(d.dot(axis))).normalized().ok()?
    };
    let y_axis = axis.cross(x_axis);
    // The face's angular range off the surface at its pcurves' u extremes.
    let ([u0, u1], [v0, v1]) = (surface.domain_u().ok()?, surface.domain_v().ok()?);
    let (mut u_lo, mut u_hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for coedge in face.loops.iter().flat_map(|l| &l.coedges) {
        for control in &coedge.pcurve.control_points {
            if !(control.w > 0.0) {
                return None;
            }
            let u = control.x / control.w;
            if !u.is_finite() {
                return None;
            }
            u_lo = u_lo.min(u);
            u_hi = u_hi.max(u);
        }
    }
    let (u_lo, u_hi) = (u_lo.max(u0), u_hi.min(u1));
    if !(u_hi > u_lo) {
        return None;
    }
    let azimuth = |u: f64| -> Option<f64> {
        let point = surface.evaluate(u, 0.5 * (v0 + v1)).ok()?;
        let d = point.sub(origin);
        let radial = d.sub(axis.scale(d.dot(axis)));
        if radial.length() <= tol {
            return None;
        }
        Some(radial.dot(y_axis).atan2(radial.dot(x_axis)))
    };
    let a = azimuth(u_lo)?;
    let mut turn = azimuth(u_hi)? - a;
    while turn <= 0.0 { turn += std::f64::consts::TAU; }
    if turn > std::f64::consts::PI + 1e-12 {
        return None;
    }
    let at = |angle: f64, rho: f64, z: f64| origin.add(x_axis.scale(rho * angle.cos())).add(y_axis.scale(rho * angle.sin())).add(axis.scale(z));
    let interior = at(a + 0.5 * turn, 0.5 * (rho_lo.max(0.0) + rho_hi), 0.5 * (z_lo + z_hi));
    Some((FaceExtent::Sector { origin, axis, x_axis, y_axis, radius: rho_hi, z: [z_lo, z_hi], theta: Some([a, a + turn]) }, interior))
}

/// A hull of more than `HULL_POINTS_CAP` points stands in for itself by its
/// axis-aligned bounding box's eight corners: a convex SUPERSET, so a plane
/// that clears the box clears the hull, and the separating-plane search stays
/// bounded (it asks every plane through three points of each set). A fitted
/// band's net holds hundreds of points (169 × 3 on C5's runout stripe).
const HULL_POINTS_CAP: usize = 32;

fn capped_hull(points: Vec<Vec3>) -> Vec<Vec3> {
    if points.len() <= HULL_POINTS_CAP {
        return points;
    }
    let (mut lo, mut hi) = (Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY), Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY));
    for p in &points {
        lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
        hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
    }
    (0..8u8).map(|mask| Vec3::new(if mask & 1 == 0 { lo.x } else { hi.x }, if mask & 2 == 0 { lo.y } else { hi.y }, if mask & 4 == 0 { lo.z } else { hi.z })).collect()
}

/// The extent of an ORIGINAL face the certificate separates a band's
/// polytope from: the whole plane of a planar face, the solid sector of a
/// trimmed cylinder (its carrier's radius, the axial and angular range its
/// loops' pcurve nets span — a pcurve lies in its net's hull — widened to the
/// full disc past a half turn, where a sector stops being convex), or the
/// control hull of anything else. Every reading is exact: nothing is sampled.
enum FaceExtent {
    Plane { normal: Vec3, offset: f64 },
    Sector { origin: Vec3, axis: Vec3, x_axis: Vec3, y_axis: Vec3, radius: f64, z: [f64; 2], theta: Option<[f64; 2]> },
    Hull(Vec<Vec3>),
}

fn face_extent(face: &FaceRecord) -> Option<FaceExtent> {
    match face.surface.analytic() {
        Some(crate::AnalyticSurface::Plane { origin, u_dir, v_dir, .. }) => {
            let normal = u_dir.cross(*v_dir).normalized().ok()?;
            Some(FaceExtent::Plane { normal, offset: origin.dot(normal) })
        }
        Some(crate::AnalyticSurface::RuledRevolution { frame, rho0, rho1, height, .. })
            if (rho0 - rho1).abs() <= 1e-9 * rho0.abs().max(rho1.abs()).max(1.0) =>
        {
            // The solid of the larger radius holds the face either way; v is
            // axial / height exactly.
            let radius = rho0.max(*rho1);
            if !(radius > 0.0) || !(*height > 0.0) {
                return None;
            }
            let height = *height;
            sector_extent(face, frame, radius, move |v| v * height, None)
        }
        Some(crate::AnalyticSurface::Revolution { frame, sweep, generatrix, .. }) => {
            // A straight generatrix parallel to the axis: a cylinder sector
            // (the stadium's semicylinder walls, extruded from a half-turn
            // arc). The carrier's sweep is u's whole range; v runs the
            // generatrix linearly over the surface's v domain.
            if generatrix.degree != 1 || generatrix.control_points.len() != 2 || !(*sweep > 0.0) {
                return None;
            }
            let ends = [generatrix.control_points[0], generatrix.control_points[1]];
            if ends.iter().any(|c| c.w != 1.0) {
                return None;
            }
            let (a, b) = (ends[0].point().ok()?, ends[1].point().ok()?);
            let (da, db) = (a.sub(frame.origin), b.sub(frame.origin));
            let (za, zb) = (da.dot(frame.axis), db.dot(frame.axis));
            let (ra, rb) = (da.sub(frame.axis.scale(za)).length(), db.sub(frame.axis.scale(zb)).length());
            if !(ra > 0.0) || (ra - rb).abs() > 1e-9 * ra.max(1.0) {
                return None;
            }
            let [v0, v1] = face.surface.domain_v().ok()?;
            if !(v1 > v0) {
                return None;
            }
            sector_extent(face, frame, ra.max(rb), move |v| za + (zb - za) * (v - v0) / (v1 - v0), Some(*sweep))
        }
        _ => {
            let mut hull = Vec::with_capacity(face.surface.control_points.len() * 2);
            for control in face.surface.control_points.iter().flatten() {
                if !(control.w > 0.0) {
                    return None;
                }
                hull.push(control.point().ok()?);
            }
            Some(FaceExtent::Hull(capped_hull(hull)))
        }
    }
}

/// The solid sector of a cylinder face: its carrier's radius, the axial and
/// angular range its loops' pcurve nets span (a pcurve lies in its net's
/// hull), the angle read off the surface at the range's ends (u runs the
/// right-hand way about the axis). `z_of` maps v to the axial coordinate;
/// `sweep` is the carrier's own angular range when it is not a full turn.
/// Past a half turn the sector stops being convex and the full disc stands
/// in for it.
fn sector_extent(face: &FaceRecord, frame: &crate::RevolutionFrame, radius: f64, z_of: impl Fn(f64) -> f64, sweep: Option<f64>) -> Option<FaceExtent> {
    let [u0, u1] = face.surface.domain_u().ok()?;
    let [v0, v1] = face.surface.domain_v().ok()?;
    let (mut u_lo, mut u_hi, mut v_lo, mut v_hi) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
    for coedge in face.loops.iter().flat_map(|l| &l.coedges) {
        for control in &coedge.pcurve.control_points {
            if !(control.w > 0.0) {
                return None;
            }
            let (u, v) = (control.x / control.w, control.y / control.w);
            if !u.is_finite() || !v.is_finite() {
                return None;
            }
            u_lo = u_lo.min(u);
            u_hi = u_hi.max(u);
            v_lo = v_lo.min(v);
            v_hi = v_hi.max(v);
        }
    }
    if !(u_lo <= u_hi && v_lo <= v_hi) {
        return None;
    }
    let (u_lo, u_hi) = (u_lo.max(u0), u_hi.min(u1));
    let (v_lo, v_hi) = (v_lo.max(v0), v_hi.min(v1));
    let z = [z_of(v_lo).min(z_of(v_hi)), z_of(v_lo).max(z_of(v_hi))];
    let whole = u_hi - u_lo >= (u1 - u0) * (1.0 - 1e-9);
    let theta = if whole && sweep.is_none() {
        None
    } else {
        let azimuth = |u: f64| -> Option<f64> {
            let point = face.surface.evaluate(u, 0.5 * (v0 + v1)).ok()?;
            let d = point.sub(frame.origin);
            let radial = d.sub(frame.axis.scale(d.dot(frame.axis)));
            if radial.length() <= 1e-12 * (1.0 + radius) {
                return None;
            }
            Some(radial.dot(frame.y_axis).atan2(radial.dot(frame.x_axis)))
        };
        let a = azimuth(u_lo)?;
        let b = azimuth(u_hi)?;
        // The turn is b − a brought into (0, 2π] — the carrier's own sweep
        // when the face spans its whole u range.
        let mut turn = b - a;
        while turn <= 0.0 { turn += std::f64::consts::TAU; }
        if whole { turn = sweep?; }
        if turn > std::f64::consts::PI { None } else { Some([a, a + turn]) }
    };
    Some(FaceExtent::Sector { origin: frame.origin, axis: frame.axis, x_axis: frame.x_axis, y_axis: frame.y_axis, radius, z, theta })
}

impl FaceExtent {
    /// `[inf, sup]` of `n · p` over the extent (`n` unit).
    fn support(&self, n: Vec3) -> [f64; 2] {
        match self {
            FaceExtent::Plane { normal, offset } => {
                // Finite only along the plane's own normal.
                let along = n.dot(*normal);
                if (along.abs() - 1.0).abs() <= 1e-12 {
                    [along * offset, along * offset]
                } else {
                    [f64::NEG_INFINITY, f64::INFINITY]
                }
            }
            FaceExtent::Sector { origin, axis, x_axis, y_axis, radius, z, theta } => {
                let base = n.dot(*origin);
                let n_z = n.dot(*axis);
                let axial = [(n_z * z[0]).min(n_z * z[1]), (n_z * z[0]).max(n_z * z[1])];
                let radial = n.sub(axis.scale(n_z));
                let m = radial.length();
                let (cos_min, cos_max) = match theta {
                    None => (-1.0, 1.0),
                    Some([a, b]) => {
                        if m <= 1e-15 {
                            (0.0, 0.0)
                        } else {
                            let phi = radial.dot(*y_axis).atan2(radial.dot(*x_axis));
                            let within = |angle: f64| {
                                let mut d = angle - a;
                                while d < 0.0 { d += std::f64::consts::TAU; }
                                d <= b - a
                            };
                            let ends = [(a - phi).cos(), (b - phi).cos()];
                            let max = if within(phi) { 1.0 } else { ends[0].max(ends[1]) };
                            let min = if within(phi + std::f64::consts::PI) { -1.0 } else { ends[0].min(ends[1]) };
                            (min, max)
                        }
                    }
                };
                // ρ runs over [0, R]: the solid sector.
                let sup = (radius * m * cos_max).max(0.0);
                let inf = (radius * m * cos_min).min(0.0);
                [base + axial[0] + inf, base + axial[1] + sup]
            }
            FaceExtent::Hull(points) => points.iter().fold([f64::INFINITY, f64::NEG_INFINITY], |acc, p| {
                let d = n.dot(*p);
                [acc[0].min(d), acc[1].max(d)]
            }),
        }
    }

    /// Unit directions a separating plane between this extent and a
    /// polytope could be normal to: the plane's normal; a sector's axis, its
    /// end half-planes' normals, and the tangent-plane normal facing each
    /// polytope vertex; nothing of a hull's own (the polytope's triples supply
    /// the rest).
    fn candidate_normals(&self, polytope: &[Vec3], into: &mut Vec<Vec3>) {
        match self {
            FaceExtent::Plane { normal, .. } => into.push(*normal),
            FaceExtent::Sector { origin, axis, x_axis, y_axis, theta, .. } => {
                into.push(*axis);
                if let Some([a, b]) = theta {
                    for angle in [*a, *b] {
                        let radial = x_axis.scale(angle.cos()).add(y_axis.scale(angle.sin()));
                        into.push(radial);
                        into.push(axis.cross(radial));
                    }
                }
                for vertex in polytope {
                    let d = vertex.sub(*origin);
                    let radial = d.sub(axis.scale(d.dot(*axis)));
                    if let Ok(unit) = radial.normalized() {
                        into.push(unit);
                    }
                }
            }
            FaceExtent::Hull(_) => {}
        }
    }
}

impl FaceExtent {
    /// The points a separating plane could pass through, for the other
    /// set's candidate normals: a hull's vertices, a sector's circumscribing
    /// polytope (its axis points, arc ends and one apex per quarter turn, at
    /// both heights), nothing of a plane's.
    fn vertices(&self) -> Vec<Vec3> {
        match self {
            FaceExtent::Plane { .. } => Vec::new(),
            FaceExtent::Hull(points) => points.clone(),
            FaceExtent::Sector { origin, axis, x_axis, y_axis, radius, z, theta } => {
                let at = |angle: f64, rho: f64, z: f64| origin.add(x_axis.scale(rho * angle.cos())).add(y_axis.scale(rho * angle.sin())).add(axis.scale(z));
                let (a, turn) = match theta { Some([a, b]) => (*a, b - a), None => (0.0, std::f64::consts::TAU) };
                let pieces = (turn / std::f64::consts::FRAC_PI_2).ceil().max(1.0) as usize;
                let mut vertices = Vec::with_capacity(2 * (pieces + 3));
                for z in *z {
                    vertices.push(origin.add(axis.scale(z)));
                    for piece in 0..pieces {
                        let (alpha, beta) = (a + turn * piece as f64 / pieces as f64, a + turn * (piece + 1) as f64 / pieces as f64);
                        vertices.push(at(alpha, *radius, z));
                        vertices.push(at(0.5 * (alpha + beta), radius / (0.5 * (beta - alpha)).cos(), z));
                    }
                    vertices.push(at(a + turn, *radius, z));
                }
                vertices
            }
        }
    }

    /// An upper bound on the radial distance from `(origin, axis)` over the
    /// set: a hull's farthest vertex, a coaxial sector's radius, any other
    /// sector's circumscribing polytope's farthest vertex; a plane's is not
    /// finite.
    fn radial_bound(&self, origin: Vec3, axis: Vec3) -> f64 {
        let radial = |p: Vec3| { let d = p.sub(origin); d.sub(axis.scale(d.dot(axis))).length() };
        match self {
            FaceExtent::Plane { .. } => f64::INFINITY,
            FaceExtent::Hull(points) => points.iter().fold(0f64, |m, p| m.max(radial(*p))),
            FaceExtent::Sector { origin: own, axis: own_axis, radius, .. } => {
                let coaxial = own_axis.cross(axis).length() <= 1e-12 && radial(*own) <= 1e-12 * (1.0 + radius);
                if coaxial { *radius } else { self.vertices().iter().fold(0f64, |m, p| m.max(radial(*p))) }
            }
        }
    }
}

impl FaceExtent {
    /// Is `point` in the closed set, within `tol`? A plane's set is the plane;
    /// a sector's by its cylindrical coordinates; a hull's by every plane
    /// through three of its points (its facets among them): a point on the
    /// inner side of all of them, both orientations taken where the hull's
    /// points straddle none, lies in the hull.
    fn contains(&self, point: Vec3, tol: f64) -> bool {
        match self {
            FaceExtent::Plane { normal, offset } => (point.dot(*normal) - offset).abs() <= tol,
            FaceExtent::Sector { origin, axis, x_axis, y_axis, radius, z, theta } => {
                let d = point.sub(*origin);
                let h = d.dot(*axis);
                let radial = d.sub(axis.scale(h));
                if h < z[0] - tol || h > z[1] + tol || radial.length() > radius + tol {
                    return false;
                }
                match theta {
                    None => true,
                    Some([a, b]) => {
                        if radial.length() <= tol {
                            return true;
                        }
                        let mut angle = radial.dot(*y_axis).atan2(radial.dot(*x_axis));
                        while angle < *a { angle += std::f64::consts::TAU; }
                        while angle > *a + std::f64::consts::TAU { angle -= std::f64::consts::TAU; }
                        // Inside the angular range, or within tol of one of its end half-planes.
                        if angle <= *b {
                            return true;
                        }
                        [*a, *b].iter().any(|&end| {
                            let n = axis.cross(x_axis.scale(end.cos()).add(y_axis.scale(end.sin())));
                            radial.dot(n).abs() <= tol && radial.dot(x_axis.scale(end.cos()).add(y_axis.scale(end.sin()))) >= -tol
                        })
                    }
                }
            }
            FaceExtent::Hull(points) => {
                let count = points.len();
                for i in 0..count {
                    for j in (i + 1)..count {
                        for k in (j + 1)..count {
                            let Ok(n) = points[j].sub(points[i]).cross(points[k].sub(points[i])).normalized() else { continue };
                            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
                            for q in points {
                                let d = n.dot(*q);
                                lo = lo.min(d);
                                hi = hi.max(d);
                            }
                            let d = n.dot(point);
                            if d < lo - tol || d > hi + tol {
                                return false;
                            }
                        }
                    }
                }
                true
            }
        }
    }
}

/// Does the original face's `extent` stay out of the band's open region
/// `int A`, past `tol`? Two exact readings, either one enough:
///
/// * a cylinder face lies ON its carrier at radius `R`, so a region whose
///   radial bound about that axis is at most `R + tol` has the face on its
///   boundary at most (the stadium's torus band hugs the semicylinder wall
///   it is tangent to along a rail);
/// * some plane separates the two closed convex sets, which a finite family
///   of normals is asked about: each set's own candidates, and the normals
///   of every plane through three of the other set's vertices (a hull's
///   facets are among them). Touching within `tol` is clear: the mates
///   touch every band along its rails.
fn extent_clear_of_region(extent: &FaceExtent, region: &FaceExtent, tol: f64) -> bool {
    if let FaceExtent::Sector { origin, axis, radius, .. } = extent {
        if region.radial_bound(*origin, *axis) <= radius + tol {
            return true;
        }
    }
    let (region_vertices, extent_vertices) = (region.vertices(), extent.vertices());
    let mut normals: Vec<Vec3> = Vec::new();
    extent.candidate_normals(&region_vertices, &mut normals);
    region.candidate_normals(&extent_vertices, &mut normals);
    for polytope in [&region_vertices, &extent_vertices] {
        let count = polytope.len();
        for i in 0..count {
            for j in (i + 1)..count {
                for k in (j + 1)..count {
                    let n = polytope[j].sub(polytope[i]).cross(polytope[k].sub(polytope[i]));
                    if let Ok(unit) = n.normalized() {
                        normals.push(unit);
                    }
                }
            }
        }
    }
    normals.iter().any(|&n| {
        let [lo, hi] = extent.support(n);
        let [a_lo, a_hi] = region.support(n);
        hi <= a_lo + tol || a_hi <= lo + tol
    })
}

/// Does `curve` lie in `region` (within `tol`)? Its control points do, for a
/// positive-weight curve lies in their hull and the region is convex; except
/// that a SECTOR's own circles are read by their span ends: rational
/// quadratic spans of a circle about the sector's axis (each span's ends at
/// one radius and height, its apex at that radius over its standard weight)
/// lie on that circle between their ends, the short way round, so ends inside
/// a convex sector put the span inside it. The apex controls of such a span
/// stand outside the circle and would decline every rail of a torus band.
fn edge_in_region(curve: &crate::NurbsCurve, region: &FaceExtent, tol: f64) -> bool {
    let Ok(controls) = curve.control_points.iter().map(|c| if c.w > 0.0 { c.point() } else { Err("weight".to_string()) }).collect::<Result<Vec<Vec3>, String>>() else {
        return false;
    };
    if let FaceExtent::Sector { origin, axis, .. } = region {
        let cylindrical = |p: Vec3| { let d = p.sub(*origin); let h = d.dot(*axis); (d.sub(axis.scale(h)).length(), h) };
        let circle_spans = curve.degree == 2 && controls.len() >= 3 && controls.len() % 2 == 1 && (0..(controls.len() - 1) / 2).all(|span| {
            let (a, m, b) = (curve.control_points[2 * span], curve.control_points[2 * span + 1], curve.control_points[2 * span + 2]);
            let w = m.w / (a.w * b.w).sqrt();
            if !(w > 0.0 && w < 1.0) {
                return false;
            }
            let ((ra, ha), (rb, hb), (rm, hm)) = (cylindrical(controls[2 * span]), cylindrical(controls[2 * span + 2]), cylindrical(controls[2 * span + 1]));
            (ra - rb).abs() <= tol && (ha - hb).abs() <= tol && (hm - ha).abs() <= tol && (rm - ra / w).abs() <= tol * (1.0 + 1.0 / w)
        });
        if circle_spans {
            return controls.iter().step_by(2).all(|point| region.contains(*point, tol));
        }
    }
    controls.iter().all(|point| region.contains(*point, tol))
}

/// The band certificate (lane N row 1, 2026-10-28), one region per grown
/// face: a full-turn revolution band's meridian box (`revolution_band`, as
/// before) or the band's region (`band_region`), whose interior must miss
/// every face of the original — each cleared EXACTLY against its extent
/// (`face_extent`), never by a sample. `int A` is connected and misses the
/// original's boundary, so every point of `A` off that boundary shares the
/// class of one interior point, and one classification per band decides
/// what its edge and face samples would. `Some(true)` clear; `None` when any
/// band has no region, any original face is not cleared, or an interior
/// point reads forbidden or `On` (the samples run, as before); never
/// `Some(false)`.
fn band_interference_certificate(
    original: &BrepSolid,
    result: &BrepSolid,
    grown: &[&FaceRecord],
    fresh_edges: &[u64],
    forbidden: PointClass,
    classifier: &SolidClassifier,
    tol: f64,
) -> Option<bool> {
    if grown.is_empty() {
        return None;
    }
    let extents: Vec<FaceExtent> = original.shells.iter().flat_map(|shell| &shell.faces).map(face_extent).collect::<Option<Vec<_>>>()?;
    let mut banded: Vec<(u64, FaceExtent)> = Vec::with_capacity(grown.len());
    for face in grown {
        let (interior, region) = match revolution_band(&face.surface) {
            Some((origin, axis, bounds, interior)) if revolution_box_clear(original, origin, axis, bounds, tol) => {
                // The meridian box as a full-turn sector, for the edges' containment below.
                let radial = face.surface.control_points[0][0].point().ok()?.sub(origin);
                let x_axis = radial.sub(axis.scale(radial.dot(axis))).normalized().ok()?;
                (interior, FaceExtent::Sector { origin, axis, x_axis, y_axis: axis.cross(x_axis), radius: bounds[1], z: [bounds[2], bounds[3]], theta: None })
            }
            _ => {
                let Some((region, interior)) = band_region(face, result) else {
                    if brep_geometry::env_read::var_os("BREP_DEBUG_NETWORK").is_some() {
                        eprintln!("interference band certificate: grown face {} has no region ({})", face.id, face.surface.analytic().map_or("no analytic carrier", |a| a.kind_label()));
                    }
                    return None;
                };
                if let Some(extent) = extents.iter().find(|extent| !extent_clear_of_region(extent, &region, tol)) {
                    crate::blend::record_count("count.interference.band_not_cleared", 1);
                    if brep_geometry::env_read::var_os("BREP_DEBUG_NETWORK").is_some() {
                        let kind = |e: &FaceExtent| match e { FaceExtent::Plane { .. } => "plane", FaceExtent::Sector { .. } => "sector", FaceExtent::Hull(_) => "hull" };
                        eprintln!("interference band certificate: grown face {} ({} region) not cleared of an original {} face", face.id, kind(&region), kind(extent));
                    }
                    return None;
                }
                (interior, region)
            }
        };
        let class = classifier.classify(interior).ok()?.class;
        if class == forbidden || class == PointClass::On {
            return None;
        }
        banded.push((face.id, region));
    }
    // Every fresh edge bounds a band AND lies in that band's region: its
    // control points in the convex region (positive weights put the curve in
    // their hull), so its samples are points the region's one classification
    // decides. An edge that does not lie in it (an inconsistent body) declines.
    let on_band = |edge_id: u64| {
        let Some(edge) = result.edges.iter().find(|edge| edge.id == edge_id) else { return false };
        result.shells.iter().flat_map(|shell| &shell.faces).filter_map(|face| banded.iter().find(|(id, _)| *id == face.id).map(|(_, region)| (face, region))).any(|(face, region)| {
            face.loops.iter().flat_map(|l| &l.coedges).any(|coedge| coedge.edge_id == edge_id)
                && edge_in_region(&edge.curve, region, tol.max(1e-9))
        })
    };
    fresh_edges.iter().all(|&edge_id| on_band(edge_id)).then_some(true)
}

/// **A blend is LOCAL: it may only remove material that is there, or add
/// material where there is none.**
///
/// The march + §6.9 surgery lanes construct the blend surface from the rolling
/// ball and re-trim *the edge's two mating faces* to the contact rails.  That
/// is the whole of their topology work, and it is complete only while the
/// swept volume — the sliver a convex blend removes, the pad a concave one adds
/// — touches nothing but those two mates.  Let a THIRD face cross that volume
/// (a through hole under the rail, a pocket, a neighbouring boss) and the
/// surgery has nothing to say about it: the blend wall is emitted whole and
/// runs straight through the other face, the mate keeps an inner loop that no
/// longer lies inside its own trimmed region, and the result is self-intersecting.
/// `validate` does not see it — every edge still has two uses and every pcurve
/// still lies on its carrier — so without this gate the wrong solid is returned.
///
/// The test needs no intersection: a convex blend's surface lies INSIDE the
/// material it was built on (it is tangent to the boundary along the two rails
/// and strictly interior between them), and a concave blend's surface lies
/// OUTSIDE it.  So classify samples of everything the surgery CREATED against
/// the ORIGINAL solid: a convex blend landing `Out` is geometry in a void, a
/// concave one landing `In` is a pad buried in material.  `On` never violates —
/// a blend that merely touches another face is trimmed correctly by the rails
/// alone.
///
/// Two passes, because they have different sensitivities:
///
/// * **The new EDGES**, sampled densely.  A contact rail is the sharpest probe
///   there is: it is supposed to lie ON its mate, so the moment it runs over a
///   hole in that mate it reads `Out` over a whole span.  This is what catches
///   a SHALLOW interference — a blend whose wall only clips the crown of a hole
///   sweeps a uv patch too thin for any affordable surface grid, but its rail
///   still crosses the opening over a finite length.
/// * **The new FACES**, on an interior uv grid.  This is what catches an
///   interference the rails miss entirely — a void wholly under the blend's
///   arc, touching neither mate.
///
/// Refusing here routes the selection to the boolean cutter
/// (`fillet_or_chamfer_exact`), which imprints and classifies and therefore
/// *does* split the crossing faces and drop the fragments in the void.
///
/// Neither pass classifies at `model`: rails and blend surfaces are FITS
/// through marched stations, so a point of one sits a fit-accuracy away from
/// the carrier it belongs to and the tight `model` band would read that drift
/// as a side.  Each pass takes the kernel's own named contract for its own
/// object — [`KernelTolerances::pcurve_consistency`] for an edge against the
/// carrier it is supposed to lie ON, the tighter
/// [`KernelTolerances::intersection_fit`] for a surface sample, which is not a
/// boundary point at all.  A real violation is a blend radius away from the
/// skin, orders above either band.
///
/// Silent — never a refusal resting on a "don't know" — when the original does
/// not validate (ray classification against a torn boundary is meaningless),
/// when any selected edge's dihedral cannot be scanned or reads mixed, when the
/// selection is neither uniformly convex nor uniformly concave, and when the
/// surgery created nothing new.  A single stray sample never refuses either:
/// two samples must land on the forbidden side.
pub(super) fn check_blend_interference(
    original: &BrepSolid,
    result: &BrepSolid,
    edge_ids: &[u64],
    entry: &str,
) -> Result<(), KernelRefusal> {
    let _timing = crate::blend::BlendTimer::start("timing.interference_ms");
    let key = interference_memo_key(original, result, edge_ids, entry);
    if key.is_some_and(|key| INTERFERENCE_MEMO.with(|memo| memo.borrow().contains(&key))) {
        INTERFERENCE_HITS.with(|hits| hits.set(hits.get() + 1));
        crate::blend::record_count("count.interference.memo_hits", 1);
        return Ok(());
    }
    if key.is_some() {
        INTERFERENCE_READS.with(|reads| reads.set(reads.get() + 1));
        crate::blend::record_count("count.interference.memo_reads", 1);
    }
    let mut complete = true;
    let verdict = check_blend_interference_uncached(original, result, edge_ids, entry, &mut complete);
    if verdict.is_ok() && complete {
        if let Some(key) = key {
            INTERFERENCE_MEMO.with(|memo| {
                let mut memo = memo.borrow_mut();
                if memo.len() >= 32 { memo.clear(); }
                memo.insert(key);
            });
        }
    }
    verdict
}

// Successful readings only, keyed on complete input content and selection.
// A changed original, fitted result, policy or selected edge cannot reuse it.
thread_local! {
    static INTERFERENCE_MEMO: std::cell::RefCell<rustc_hash::FxHashSet<[u64; 2]>> = std::cell::RefCell::new(rustc_hash::FxHashSet::default());
    static INTERFERENCE_HITS: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
    static INTERFERENCE_READS: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}

fn interference_memo_key(original: &BrepSolid, result: &BrepSolid, edges: &[u64], entry: &str) -> Option<[u64; 2]> {
    let policy = crate::soundness::network_acceptance_memo::policy()?;
    let (a, b) = original.validate_memo_key()?;
    let (c, d) = result.validate_memo_key()?;
    let mut hash = crate::mass_properties::TwoLane::new();
    for word in [a, b, c, d, policy[0], policy[1]] { hash.u64(word); }
    hash.usize(edges.len());
    for &edge in edges { hash.u64(edge); }
    hash.usize(entry.len());
    for byte in entry.bytes() { hash.u64(u64::from(byte)); }
    Some(hash.finish())
}


fn check_blend_interference_uncached(
    original: &BrepSolid,
    result: &BrepSolid,
    edge_ids: &[u64],
    entry: &str,
    complete: &mut bool,
) -> Result<(), KernelRefusal> {
    // The classifier's own counters (builds, band projections, rays) for the
    // scan, printed under `BREP_PROFILE` as `classify.profile blend.interference.*`.
    crate::classification::classify_profile_begin();

    if edge_ids.is_empty() {
        return Ok(());
    }
    let validate_timing = crate::blend::BlendTimer::start("timing.interference.validate_ms");
    let original_invalid = !original.validate_memoised().is_empty();
    validate_timing.stop();
    if original_invalid {
        *complete = false;
        return Ok(());
    }
    // Which side of the original boundary the new faces may NOT be on.
    let (mut any_convex, mut any_concave) = (false, false);
    for &edge_id in edge_ids {
        let Ok(profile) = scan_dihedral(original, edge_id) else {
            *complete = false;
            return Ok(());
        };
        if profile.is_mixed() {
            *complete = false;
            return Ok(());
        }
        any_convex |= profile.any_convex;
        any_concave |= profile.any_concave;
    }
    let forbidden = match (any_convex, any_concave) {
        (true, false) => PointClass::Out,
        (false, true) => PointClass::In,
        _ => return Ok(()),
    };

    let existing: Vec<u64> = original
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .map(|face| face.id)
        .collect();
    let grown: Vec<&FaceRecord> = result
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .filter(|face| !existing.contains(&face.id))
        .collect();
    if grown.is_empty() && result.edges.len() <= original.edges.len() {
        return Ok(());
    }

    let policy = crate::KernelTolerances::for_solid(original, 1e-7);
    let report = |label: String, violations: &[Vec3], sampled: usize, what: &str| -> KernelRefusal {
        let side = if forbidden == PointClass::Out {
            "outside the material it was cut from"
        } else {
            "inside material that was already there"
        };
        let sample = violations[0];
        // The trim that would answer this — splitting the crossing faces
        // and dropping the fragments in the void — is a construction the
        // surgery does not perform: a named deferral, read at `Validate`.
        KernelRefusal::unsupported(
            KernelStage::Validate,
            "blend_interference",
            format!(
                "{entry}: the blend is not trimmed where it meets the rest of the solid — {} of {} \
                 samples {what} {label} lie {side} (e.g. ({:.6}, {:.6}, {:.6})). The rolling-ball \
                 surgery re-trims only the blend's two MATING faces, so a third face crossing the \
                 swept volume leaves the blend running through it and the result self-intersecting. \
                 Those faces have to be split along their intersection and the fragments in the \
                 void discarded.",
                violations.len(),
                sampled,
                sample.x,
                sample.y,
                sample.z,
            ),
        )
    };

    // Pass 1 — the new EDGES, densely.  Endpoints are skipped: they are the
    // blend's own vertices, which sit ON the original boundary by construction.
    //
    // Edges get their OWN classifier, at the `pcurve_consistency` band rather
    // than `intersection_fit`.  A contact rail is SUPPOSED to lie on its mate,
    // so every rail sample is a boundary point and the only question is which
    // way its fit drifted — and `pcurve_consistency` is precisely the kernel's
    // named contract for how far a fitted edge may sit from the carrier it
    // belongs to.  Below that band a sample reads `On` and cannot refuse
    // anything; a rail that has actually run out over a hole is a whole blend
    // radius away from the skin, orders above it.
    const EDGE_SAMPLES: usize = 24;
    let edges_timing = crate::blend::BlendTimer::start("timing.interference.edges_ms");
    let inherited: Vec<u64> = original.edges.iter().map(|edge| edge.id).collect();
    // A degenerate edge (a runout's pole, t0 == t1) is a vertex: its 23
    // samples are one point ON the body's boundary, and every one went to a
    // ray (2026-10-17 face ring: 3 poles, 69 rays).
    let fresh: Vec<_> = result
        .edges
        .iter()
        .filter(|edge| !inherited.contains(&edge.id) && !edge.degenerate && edge.t1 != edge.t0)
        .collect();
    // Lane R1 row 5: bands that are full-turn revolutions in a box no face of
    // the original enters are decided by one classification each
    // (`revolution_interference_certificate`); anything else samples.
    {
        let cert_timing = crate::blend::BlendTimer::start("timing.interference.revolution_cert_ms");
        let band = policy.pcurve_consistency.min(policy.intersection_fit) / 10.0;
        let fresh_ids: Vec<u64> = fresh.iter().map(|edge| edge.id).collect();
        let certified = SolidClassifier::new(original, policy.pcurve_consistency / 10.0)
            .ok()
            .and_then(|classifier| revolution_interference_certificate(original, result, &grown, &fresh_ids, forbidden, &classifier, band));
        cert_timing.stop();
        if certified == Some(true) {
            crate::blend::record_count("count.interference.revolution_certified", 1);
            edges_timing.stop();
            crate::classification::classify_profile_report("blend.interference.edges");
            return Ok(());
        }
        crate::blend::record_count("count.interference.revolution_declined", 1);
    }
    // Lane N row 1: bands that are arc extrusions, partial revolutions or
    // corner patches, each in a convex region every original face is cleared
    // of exactly (`band_interference_certificate`); anything else samples.
    if interference_band_cert_switch() {
        let cert_timing = crate::blend::BlendTimer::start("timing.interference.band_cert_ms");
        let band = policy.pcurve_consistency.min(policy.intersection_fit) / 10.0;
        let fresh_ids: Vec<u64> = fresh.iter().map(|edge| edge.id).collect();
        let certified = SolidClassifier::new(original, policy.pcurve_consistency / 10.0)
            .ok()
            .and_then(|classifier| band_interference_certificate(original, result, &grown, &fresh_ids, forbidden, &classifier, band));
        cert_timing.stop();
        if certified == Some(true) {
            crate::blend::record_count("count.interference.band_certified", 1);
            edges_timing.stop();
            crate::classification::classify_profile_report("blend.interference.edges");
            return Ok(());
        }
        crate::blend::record_count("count.interference.band_declined", 1);
    }
    // Each sample's side is read off its nearest face where that read is
    // rigorous (`NearestFaceSide`), and cast as a ray otherwise: the same
    // verdict, without two agreeing rays per sample.
    let edge_build_timing = crate::blend::BlendTimer::start("timing.interference.edges.build_ms");
    let skin = match fresh.is_empty() {
        true => None,
        false => Some((
            SolidClassifier::new(original, policy.pcurve_consistency / 10.0)
                .or_refuse(KernelStage::Validate, "edge_classifier")?,
            NearestFaceSide::new(original, policy.pcurve_consistency / 10.0)
                .or_refuse(KernelStage::Validate, "edge_nearest_face")?,
        )),
    };
    edge_build_timing.stop();
    for edge in fresh {
        let Some((skin, nearest)) = skin.as_ref() else { break };
        let mut sampled = 0usize;
        let mut violations: Vec<Vec3> = Vec::new();
        crate::blend::record_count("count.interference.edges", 1);
        for step in 1..EDGE_SAMPLES {
            let t = edge.t0 + (edge.t1 - edge.t0) * step as f64 / EDGE_SAMPLES as f64;
            let Ok(point) = edge.curve.evaluate(t) else {
                *complete = false;
                continue;
            };
            sampled += 1;
            crate::blend::record_count("count.interference.edge_samples", 1);
            let class = match nearest.side(point) {
                Some(class) => class,
                None => {
                    let Ok(classification) = skin.classify(point) else {
                        // A classifier error at a sample counts as no violation
                        // (integrator finding 2026-10-17): counted so it is seen.
                        crate::blend::record_count("count.interference.classify_err", 1);
                        *complete = false;
                        continue;
                    };
                    classification.class
                }
            };
            if class == forbidden {
                violations.push(point);
            }
        }
        if violations.len() >= 2 {
            return Err(report(
                format!("edge {}", edge.id),
                &violations,
                sampled,
                "along the grown",
            ));
        }
    }

    edges_timing.stop();
    crate::classification::classify_profile_report("blend.interference.edges");
    // Pass 2 — the new FACES.  Interior grid nodes only: the boundary of a
    // blend face IS the rail, already covered above and already On.  This one
    // classifies at `intersection_fit`: a wall sample is not a boundary point,
    // so the band only has to absorb the fitted surface's own accuracy.
    if grown.is_empty() {
        return Ok(());
    }
    let faces_timing = crate::blend::BlendTimer::start("timing.interference.faces_ms");
    crate::classification::classify_profile_begin();
    crate::classification::containment_profile_begin();
    let face_build_timing = crate::blend::BlendTimer::start("timing.interference.faces.build_ms");
    let classifier = SolidClassifier::new(original, policy.intersection_fit)
        .or_refuse(KernelStage::Validate, "face_classifier")?;
    let nearest = NearestFaceSide::new(original, policy.intersection_fit)
        .or_refuse(KernelStage::Validate, "face_nearest_face")?;
    face_build_timing.stop();
    const GRID: usize = 9;
    for face in grown {
        crate::blend::record_count("count.interference.faces", 1);
        let mut sampled = 0usize;
        let mut violations: Vec<Vec3> = Vec::new();
        // The lattice's interior nodes, the far ones answered by one query
        // (`face_grid_classes`).
        let band_at = |uv: Vec2| Ok(face_sample_uv_band(face, uv.x, uv.y, policy.model));
        for (uv, class) in face_grid_classes(face, GRID, &band_at) {
            let Some(Ok(PolygonClass::Inside)) = class else {
                // None is the grid's proved-outside region, not an error.
                if matches!(class, Some(Err(_))) { *complete = false; }
                continue;
            };
            let Ok(point) = face.surface.evaluate(uv.x, uv.y) else {
                *complete = false;
                continue;
            };
            sampled += 1;
            crate::blend::record_count("count.interference.face_samples", 1);
            let class = match nearest.side(point) {
                Some(class) => class,
                None => {
                    let Ok(classification) = classifier.classify(point) else {
                        crate::blend::record_count("count.interference.classify_err", 1);
                        *complete = false;
                        continue;
                    };
                    classification.class
                }
            };
            if class == forbidden {
                violations.push(point);
            }
        }
        // Two independent interior points on the wrong side of the material is
        // a region, not sampling noise.
        if violations.len() < 2 {
            continue;
        }
        let label = face
            .name
            .clone()
            .unwrap_or_else(|| format!("face {}", face.id));
        return Err(report(label, &violations, sampled, "inside the grown face"));
    }
    faces_timing.stop();
    crate::classification::classify_profile_report("blend.interference.faces");
    crate::classification::containment_profile_report("blend.interference.faces");
    Ok(())
}

/// The interior nodes of a `grid × grid` lattice over a face's domain, each
/// with the face's own answer to whether it is inside the trims
/// (`parameter_point_in_face` at the uv band of a spatial `spatial` at that
/// node, [`face_sample_uv_band`]), in lattice order (u outer, v inner,
/// `1..grid` each). `None` is a node the kernel was NOT asked about because
/// it is FAR: outside the uv box of every loop's control points by more than
/// its own band. A pcurve lies in the hull of its control points (positive
/// weights), so far nodes are farther than their band from every trim
/// chord; the set of far nodes is kept inside ONE connected piece of the
/// domain minus that box (two pieces exist only when the box spans the
/// whole u or the whole v range, and then every far node must sit on the
/// same side), and a face's membership is constant on a connected set that
/// meets no trim. One far node, the farthest from the box, is asked for them
/// all: `Outside` stands for every far node; anything else, or any doubt
/// about the hull (a weight not positive, no far node, more than one piece),
/// asks about every node. On a corner patch (a spherical triangle bounded
/// by three arcs of 57 control points each) the sphere lane answers each
/// node in ~73 µs, 2 600 arcs walked six times, and 56 of 64 nodes are far;
/// on an extruded wall every node is ~2 µs and nothing is far.
pub fn face_grid_classes(
    face: &FaceRecord,
    grid: usize,
    band_at: &dyn Fn(Vec2) -> Result<f64, String>,
) -> Vec<(Vec2, Option<Result<PolygonClass, String>>)> {
    let (Ok([u0, u1]), Ok([v0, v1])) = (face.surface.domain_u(), face.surface.domain_v()) else {
        return Vec::new();
    };
    // A node whose band cannot be read carries that error as its answer.
    let nodes: Vec<(Vec2, Result<f64, String>)> = (1..grid)
        .flat_map(|iu| (1..grid).map(move |iv| (iu, iv)))
        .map(|(iu, iv)| {
            let uv = Vec2 {
                x: u0 + (u1 - u0) * iu as f64 / grid as f64,
                y: v0 + (v1 - v0) * iv as f64 / grid as f64,
            };
            (uv, band_at(uv))
        })
        .collect();
    let ask = |uv: Vec2, band: &Result<f64, String>| {
        crate::blend::record_count("count.grid.nodes_asked", 1);
        match band {
            Ok(band) => parameter_point_in_face(face, uv, *band),
            Err(error) => Err(error.clone()),
        }
    };
    let every = |nodes: &[(Vec2, Result<f64, String>)]| nodes.iter().map(|(uv, band)| (*uv, Some(ask(*uv, band)))).collect::<Vec<_>>();
    // The loops' uv box, from control points that are all positively weighted.
    let mut hull: Option<[f64; 4]> = None;
    for coedge in face.loops.iter().flat_map(|record| record.coedges.iter()) {
        for control in &coedge.pcurve.control_points {
            if !(control.w > 0.0) {
                return every(&nodes);
            }
            let (x, y) = (control.x / control.w, control.y / control.w);
            if !(x.is_finite() && y.is_finite()) {
                return every(&nodes);
            }
            hull = Some(match hull {
                None => [x, x, y, y],
                Some([a, b, c, d]) => [a.min(x), b.max(x), c.min(y), d.max(y)],
            });
        }
    }
    let Some([ua, ub, va, vb]) = hull else {
        return every(&nodes);
    };
    // How far a node stands outside the box, and on which side-strip it
    // lies when the box spans a whole range: (-1, 0, +1) in u and in v.
    let far = |uv: Vec2, band: &Result<f64, String>| -> Option<(f64, (i8, i8))> {
        let Ok(band) = band else { return None };
        let band = *band;
        let du = if uv.x < ua { ua - uv.x } else if uv.x > ub { uv.x - ub } else { 0.0 };
        let dv = if uv.y < va { va - uv.y } else if uv.y > vb { uv.y - vb } else { 0.0 };
        let distance = du.max(dv);
        if !(distance > band) {
            return None;
        }
        let side_u = if uv.x < ua { -1 } else if uv.x > ub { 1 } else { 0 };
        let side_v = if uv.y < va { -1 } else if uv.y > vb { 1 } else { 0 };
        Some((distance, (side_u, side_v)))
    };
    let spans_u = ua <= u0 && ub >= u1;
    let spans_v = va <= v0 && vb >= v1;
    let far_nodes: Vec<(usize, f64, (i8, i8))> = nodes
        .iter()
        .enumerate()
        .filter_map(|(index, (uv, band))| far(*uv, band).map(|(distance, sides)| (index, distance, sides)))
        .collect();
    crate::blend::record_count("count.grid.nodes_far", far_nodes.len() as u64);
    if far_nodes.is_empty() {
        return every(&nodes);
    }
    // One connected piece: with the box spanning the whole u range the
    // far nodes must all be below or all above it in v (and likewise for v).
    let one_piece = (!spans_u || far_nodes.iter().all(|(_, _, sides)| sides.1 == far_nodes[0].2 .1))
        && (!spans_v || far_nodes.iter().all(|(_, _, sides)| sides.0 == far_nodes[0].2 .0));
    if !one_piece {
        crate::blend::record_count("count.grid.far_split", 1);
        return every(&nodes);
    }
    let &(farthest, _, _) = far_nodes
        .iter()
        .max_by(|a, b| a.1.total_cmp(&b.1))
        .expect("a far node");
    let representative = ask(nodes[farthest].0, &nodes[farthest].1);
    if !matches!(representative, Ok(PolygonClass::Outside)) {
        crate::blend::record_count("count.grid.far_not_outside", 1);
        return every(&nodes);
    }
    let is_far: std::collections::HashSet<usize> = far_nodes.iter().map(|(index, _, _)| *index).collect();
    nodes
        .iter()
        .enumerate()
        .map(|(index, (uv, band))| {
            if index == farthest {
                (*uv, Some(Ok(PolygonClass::Outside)))
            } else if is_far.contains(&index) {
                (*uv, None)
            } else {
                (*uv, Some(ask(*uv, band)))
            }
        })
        .collect()
}

/// `BREP_NEAREST_FACE_ANALYTIC_ONLY=1`: the road until 2026-10-17, on which
/// a general (NURBS) face within reach of the point hands it back to the ray.
fn nearest_face_analytic_only() -> bool {
    switch!("BREP_NEAREST_FACE_ANALYTIC_ONLY", false)
}

/// `curve` cut to `[low, high]`: no cut at an end that is the domain's own
/// (within the knot identity `split` itself uses), the curve itself when both
/// are; `None` when a cut fails or the range is not inside the domain.
pub fn edge_piece(curve: &NurbsCurve, low: f64, high: f64) -> Option<NurbsCurve> {
    let [start, end] = curve.domain().ok()?;
    let slack = 1e-12 * (end - start).abs().max(1.0);
    if !(low >= start - slack && high <= end + slack && high > low) {
        return None;
    }
    let tail = if low <= start + slack { curve.clone() } else { curve.split(low).ok()?.1 };
    if high >= end - slack {
        return Some(tail);
    }
    tail.split(high).ok().map(|(piece, _)| piece)
}

/// The side of a solid's boundary a point is on, read from the point's
/// NEAREST boundary point instead of a ray: a cheap answer the ray
/// classifier ([`SolidClassifier::classify`]) would also give, or `None`
/// when the read is not rigorous, in which case the caller casts the ray.
///
/// For a closed solid the open segment from a point `P` to its nearest
/// boundary point `Q` meets no boundary (a point of the boundary on it
/// would be nearer), so `P` lies on the side of `Q`'s own face: inside when
/// `(P − Q)` runs against the face's outward normal. The read is rigorous
/// when `Q` is known to be a nearest boundary point: it is the foot of `P`
/// on a face's carrier, that foot lies INSIDE the face's trims (so it is on
/// the face, and no point of that face is nearer), every face whose box
/// comes nearer than `Q` has been projected, and every face whose foot is
/// NOT inside its trims (whose nearest point is then somewhere on its
/// boundary, no nearer than its carrier) has a carrier no nearer than `Q`.
/// A `P` within the classifier's On band of `Q` is the classifier's to
/// read (it answers `On` with a normal); so is a `P` whose offset from `Q`
/// does not run along the normal (a foot that is not a foot). Carriers are
/// projected with the kernel's own projector: the closed form on a plane,
/// a cylinder, a cone, a sphere or a torus, and on a general surface the
/// seed-grid Newton followed by the global stage that certifies the foot
/// against every lattice cell of the net (`project_point_to_surface_general`
/// states the one step it does not certify) — the same query every other
/// nearest-point read in the kernel rests on.
///
/// Built for the blend acceptance's interference scan and the restriction's
/// convexity vote, whose probes sit between the mates of a blend: a wall
/// sample's nearest boundary point is on a mate, and the ray classifier
/// spent 18–36 µs per sample confirming it with two agreeing rays.
pub struct NearestFaceSide<'a> {
    solid: &'a BrepSolid,
    faces: Vec<&'a FaceRecord>,
    /// Each face's trim-test record, taken on its first test
    /// (`parameter_point_in_face_prepared`).
    prepared: Vec<std::cell::OnceCell<std::rc::Rc<crate::classification::PreparedFace>>>,
    boxes: Vec<crate::Aabb>,
    bounds: crate::Aabb,
    on_band: f64,
}

impl<'a> NearestFaceSide<'a> {
    /// `tolerance` is the ray classifier's: its On band is ten times it.
    pub fn new(solid: &'a BrepSolid, tolerance: f64) -> Result<Self, String> {
        let faces: Vec<&FaceRecord> = solid.shells.iter().flat_map(|shell| &shell.faces).collect();
        let boxes = faces.iter().map(|face| crate::Aabb::from_surface_controls(&face.surface)).collect::<Result<Vec<_>, _>>()?;
        let mut bounds = crate::Aabb::empty();
        for face_box in &boxes {
            bounds.include(*face_box);
        }
        let prepared = faces.iter().map(|_| std::cell::OnceCell::new()).collect();
        Ok(Self { solid, faces, prepared, boxes, bounds, on_band: tolerance * 10.0 })
    }

    /// Distance from `point` to a box (zero inside it).
    fn box_distance(face_box: &crate::Aabb, point: Vec3) -> f64 {
        let axis = |value: f64, low: f64, high: f64| if value < low { low - value } else if value > high { value - high } else { 0.0 };
        let dx = axis(point.x, face_box.minimum.x, face_box.maximum.x);
        let dy = axis(point.y, face_box.minimum.y, face_box.maximum.y);
        let dz = axis(point.z, face_box.minimum.z, face_box.maximum.z);
        (dx * dx + dy * dy + dz * dz).sqrt()
    }

    /// `Some(In)` or `Some(Out)` when the nearest-face read is rigorous
    /// (above), `None` otherwise.
    pub fn side(&self, point: Vec3) -> Option<PointClass> {
        match self.side_or_reason(point) {
            Ok(class) => Some(class),
            Err(reason) => {
                // Why a sample went to the ray, under `BREP_DEBUG_NEAREST_SIDE`
                // (2026-10-17 face-ring timing: every wall-interior sample of
                // the interference scan was cast as two rays).
                if brep_geometry::env_read::var_os("BREP_DEBUG_NEAREST_SIDE").is_some() {
                    eprintln!("nearest-face side: ray for ({:.6}, {:.6}, {:.6}): {reason}", point.x, point.y, point.z);
                }
                crate::blend::record_count(reason_counter(reason), 1);
                None
            }
        }
    }

    /// [`Self::side`], naming the condition that hands the point to the ray.
    fn side_or_reason(&self, point: Vec3) -> Result<PointClass, &'static str> {
        if !self.bounds.expanded(self.on_band).contains(point) {
            // The classifier's own first answer (Out), left to it.
            return Err("outside the body's box");
        }
        let mut order: Vec<(f64, usize)> = self.boxes.iter().enumerate().map(|(index, face_box)| (Self::box_distance(face_box, point), index)).collect();
        order.sort_by(|a, b| a.0.total_cmp(&b.0));
        // The nearest interior foot, and the nearest carrier among faces
        // whose foot was not inside their trims.
        let mut nearest: Option<(f64, usize, SurfaceProjection)> = None;
        // Faces whose foot fell outside their trims, with their carrier distance:
        // their nearest point is on their boundary, no nearer than the carrier.
        let mut exterior: Vec<(f64, usize)> = Vec::new();
        for &(lower_bound, index) in &order {
            if nearest.as_ref().is_some_and(|(distance, _, _)| lower_bound >= *distance) {
                break;
            }
            let face = self.faces[index];
            if nearest_face_analytic_only() && face.surface.analytic().is_none() {
                return Err("a general carrier within reach (analytic-only switch)");
            }
            // The kernel's own nearest-point query: the closed form on an
            // analytic carrier, the certified global stage on a general
            // surface (`projection.rs::project_point_to_surface_general`,
            // which says what it guarantees). Until 2026-10-17 a general
            // face within reach handed the point back to the ray instead,
            // and on a body whose blends are fitted surfaces that was
            // every point: the 2026-10-17 shelled-box report's F9 cast
            // 216 rays for its 108 wall samples at 6.4 ms a sample — each
            // ray clipped to ten faces' boxes and seeded 32 Newtons on
            // each — where this read answers from two or three feet at
            // 30–300 µs each.
            let projection = project_point_to_surface(&face.surface, point).map_err(|_| "a carrier projection failed")?;
            if !projection.distance.is_finite() {
                return Err("a carrier projection read a non-finite distance");
            }
            let band = crate::classification::surface_uv_band(&face.surface, projection.u, projection.v, self.on_band);
            let prepared = self.prepared[index].get_or_init(|| crate::classification::prepared_face(face));
            let inside = crate::classification::parameter_point_in_face_prepared(face, prepared, Vec2 { x: projection.u, y: projection.v }, band)
                .map_err(|_| "a trim test failed")?;
            if inside == PolygonClass::Inside {
                if nearest.as_ref().map_or(true, |(distance, _, _)| projection.distance < *distance) {
                    nearest = Some((projection.distance, index, projection));
                }
            } else {
                exterior.push((projection.distance, index));
            }
        }
        let (distance, index, projection) = nearest.ok_or("no foot inside a face's trims")?;
        if !(distance > self.on_band) {
            // The classifier's own On band is this band (`SolidClassifier::classify`
            // reads On at any face within `tolerance * 10` whose foot is inside its
            // trims), so its answer here is On too; said directly, the rail
            // samples of the interference scan — every one ON a mate by
            // construction — no longer cast a ray each (2026-10-17 face ring:
            // 531 of its 861 rays).
            return Ok(PointClass::On);
        }
        for &(carrier_distance, exterior_index) in &exterior {
            if carrier_distance >= distance {
                continue;
            }
            // That face's nearest point is on its boundary: no nearer than the
            // point's distance to its boundary edges' curves (the whole curve, a
            // bound no larger than the edge's own). Nearer than `Q`, and the
            // read is not rigorous; otherwise `Q` stays the nearest.
            let face = self.faces[exterior_index];
            let mut boundary = f64::INFINITY;
            // Whether `boundary` is the distance to the edges THEMSELVES (each
            // cut to its range) or only a lower bound from an uncut whole curve:
            // a bound may decline (below), never answer On.
            let mut boundary_exact = true;
            for loop_record in &face.loops {
                for coedge in &loop_record.coedges {
                    let Some(edge) = self.solid.edges.iter().find(|edge| edge.id == coedge.edge_id) else {
                        return Err("a boundary edge is missing");
                    };
                    // The edge's own range of its curve where it can be cut out
                    // (`split` at both ends); the whole curve, a bound no larger
                    // than the edge's, where it cannot.
                    let (low, high) = (edge.t0.min(edge.t1), edge.t0.max(edge.t1));
                    // `split` refuses a parameter at either end of the
                    // domain: an end the edge shares with its curve needs
                    // no cut.
                    let piece = match edge_piece(&edge.curve, low, high) {
                        Some(piece) => piece,
                        None => {
                            boundary_exact = false;
                            edge.curve.clone()
                        }
                    };
                    let projection = crate::project_point_to_curve(&piece, point).map_err(|_| "a boundary curve projection failed")?;
                    if !projection.distance.is_finite() {
                        return Err("a boundary curve projection read a non-finite distance");
                    }
                    boundary = boundary.min(projection.distance);
                }
            }
            if !(boundary > self.on_band) {
                if !boundary_exact {
                    // Only a whole curve's distance: the edge itself may be far.
                    return Err("an exterior face's boundary edge could not be cut to its range");
                }
                // The point is within the On band of that face's boundary, so of
                // the face: the classifier reads On there.
                return Ok(PointClass::On);
            }
            if !(boundary > distance) {
                if brep_geometry::env_read::var_os("BREP_DEBUG_NEAREST_SIDE").is_some() {
                    eprintln!(
                        "nearest-face side: exterior face {} ({}) carrier {:.3e} boundary {:.3e} vs nearest face {} ({}) at {:.3e}",
                        face.id, face.name.as_deref().unwrap_or("-"), carrier_distance, boundary,
                        self.faces[index].id, self.faces[index].name.as_deref().unwrap_or("-"), distance
                    );
                }
                return Err("an exterior foot's carrier is nearer than the nearest face point");
            }
        }
        let face = self.faces[index];
        let normal = face.surface.normal(projection.u, projection.v).map_err(|_| "the normal failed")?;
        let normal = if face.same_sense { normal } else { normal.scale(-1.0) };
        let along = point.sub(projection.point).dot(normal);
        if !(along.abs() >= 0.5 * distance) {
            return Err("the offset does not run along the normal");
        }
        Ok(if along > 0.0 { PointClass::Out } else { PointClass::In })
    }
}

/// The ledger counter for a [`NearestFaceSide::side`] fall-through reason.
fn reason_counter(reason: &'static str) -> &'static str {
    match reason {
        "outside the body's box" => "count.nearest_side.ray.outside_box",
        "no foot inside a face's trims" => "count.nearest_side.ray.no_interior_foot",
        "within the On band" => "count.nearest_side.ray.on_band",
        "an exterior foot's carrier is nearer than the nearest face point" => "count.nearest_side.ray.exterior_nearer",
        "the offset does not run along the normal" => "count.nearest_side.ray.off_normal",
        _ => "count.nearest_side.ray.failed_query",
    }
}

/// UV band equivalent to a spatial band of `spatial` at (u, v), capped to a
/// fraction of the smaller domain span so a pole cannot widen it into the whole
/// face — the same derivation `SolidClassifier` uses for its own trim probes.
pub fn face_sample_uv_band(face: &FaceRecord, u: f64, v: f64, spatial: f64) -> f64 {
    let Ok(derivatives) = face.surface.derivatives_small(u, v, 1) else {
        return spatial;
    };
    let band = crate::tolerance::surface_uv_tolerance(
        spatial,
        derivatives[1][0].length(),
        derivatives[0][1].length(),
    );
    let cap = match (face.surface.domain_u(), face.surface.domain_v()) {
        (Ok([a0, a1]), Ok([b0, b1])) => ((a1 - a0).min(b1 - b0) * 0.05).max(1e-12),
        _ => f64::INFINITY,
    };
    band.min(cap)
}

thread_local! {
    /// Faces whose loops [`crate::loop_self_crossings`] read CLEAN (no
    /// crossing, nothing unreadable), keyed by the face's serialised record
    /// and the bits of the solid scale its vertex band is derived from.
    pub static CLEAN_LOOP_FACES: std::cell::RefCell<std::collections::HashSet<Vec<u8>>> =
        std::cell::RefCell::new(std::collections::HashSet::new());
}

/// Bound on [`CLEAN_LOOP_FACES`]; the set is emptied when it would pass it.
const CLEAN_LOOP_FACES_CAP: usize = 8192;

/// [`crate::loop_self_crossings`] of `result`, every face it already read clean
/// on an earlier call skipped. The scan reads each face on its own -- its
/// surface, its loops' pcurves and edge ids, its id and name -- and one
/// solid-wide band, `assembler_weld` of the model scale of the solid's
/// VERTICES. So a copy holding every vertex but only the faces not yet read
/// reports, face for face and in the same order, what the whole scan reports
/// for those faces, and a face whose serialised record and scale are those of
/// a face read clean before reads clean again. The acceptance reads only the
/// crossings (the first and the count), which are therefore the whole scan's.
/// A composition re-scanned the whole evolving body at every component: 13
/// scans, 8.4 s of the sprocket report's 68.5 s `F9` (2026-10-14).
/// `BREP_BLEND_BOWTIE_FACE_MEMO=0` scans every face every time, as before.
pub fn loop_self_crossings_reusing_clean_faces(result: &BrepSolid) -> crate::LoopCrossingReport {
    if brep_geometry::env_read::var("BREP_BLEND_BOWTIE_FACE_MEMO").as_deref() == Ok("0") {
        return crate::loop_self_crossings(result);
    }
    let scale = crate::solid_tolerance::solid_scale(result).to_bits().to_le_bytes();
    let key = |face: &crate::topology::FaceRecord| -> Option<Vec<u8>> {
        let mut bytes = serde_json::to_vec(face).ok()?;
        bytes.extend_from_slice(&scale);
        Some(bytes)
    };
    let mut reduced = result.clone();
    let mut pending: Vec<(u64, Option<Vec<u8>>)> = Vec::new();
    let mut skipped = 0u64;
    CLEAN_LOOP_FACES.with(|clean| {
        let clean = clean.borrow();
        for shell in &mut reduced.shells {
            shell.faces.retain(|face| {
                let key = key(face);
                if key.as_ref().is_some_and(|key| clean.contains(key)) {
                    skipped += 1;
                    return false;
                }
                pending.push((face.id, key));
                true
            });
        }
    });
    crate::blend::record_count("count.bowtie.faces_reused", skipped);
    crate::blend::record_count("count.bowtie.faces_scanned", pending.len() as u64);
    let report = crate::loop_self_crossings(&reduced);
    if report.unreadable.is_empty() {
        CLEAN_LOOP_FACES.with(|clean| {
            let mut clean = clean.borrow_mut();
            for (id, key) in pending {
                let Some(key) = key else { continue };
                if report.crossings.iter().any(|crossing| crossing.face == id) {
                    continue;
                }
                if clean.len() >= CLEAN_LOOP_FACES_CAP {
                    clean.clear();
                }
                clean.insert(key);
            }
        });
    }
    report
}


/// **Does any face of the result have a trim loop that crosses ITSELF?**
///
/// The acceptance's other three questions — the heal, `validate()` and
/// [`check_blend_interference`] — all pass a bowtie. A face whose outer loop
/// crosses itself is perfectly incident (every coedge chains, every edge is
/// used twice with opposite senses), it is connected, its Euler parity is
/// unchanged, and it crosses no OTHER face, so the face-versus-face scan has
/// no pair to confirm. The 2026-09-13 rib-spine partition composed exactly
/// that: both rib side faces came back with a loop crossing itself twice, and
/// every detector in the kernel passed the solid.
///
/// What it means geometrically is that a blend wall's contact rail ran off the
/// end of its own face and the surgery spliced the whole rail into the loop
/// instead of clipping it to where the face stops. The overhang comes back as
/// an inverted lobe: the enclosed VOLUME still comes out right (an inverted
/// lobe's flux equals a correctly oriented one's), and the face's AREA is
/// short by exactly the overhang — which is why nothing that measures volume
/// notices.
///
/// So this is a refusal, not a repair: the shape asked for is a trim this lane
/// does not construct, and returning the bowtie reports success for a
/// different result. The message names the face and the two edges, because the
/// question a caller then has is WHICH wall ran off WHICH face.
pub(super) fn check_loop_self_crossings(
    result: &BrepSolid,
    entry: &str,
) -> Result<(), KernelRefusal> {
    let _timing = crate::blend::BlendTimer::start("timing.bowtie_ms");
    let report = loop_self_crossings_reusing_clean_faces(result);
    let Some(crossing) = report.crossings.first() else {
        return Ok(());
    };
    // The runout trim that would clip the rail to its face is a construction
    // this lane does not perform (see the header): a named deferral.
    Err(KernelRefusal::unsupported(
        KernelStage::Validate,
        "loop_self_crossing",
        format!(
            "{entry}: the result's face {}{} has a loop that CROSSES ITSELF at \
             ({:.6}, {:.6}, {:.6}) — its edges {} and {} cross in the face's own parameter \
             domain{}. A blend wall whose contact rail runs off the end of its own face is not \
             trimmed to it, and the face that comes back is wrong in AREA where its volume is \
             not; `validate()` cannot see it. Blend the edges that need the runout separately.",
            crossing.face,
            crossing
                .face_name
                .as_ref()
                .map(|name| format!(" '{name}'"))
                .unwrap_or_default(),
            crossing.point.x,
            crossing.point.y,
            crossing.point.z,
            crossing.edge_a,
            crossing.edge_b,
            if report.crossings.len() > 1 {
                format!(" ({} crossings in all)", report.crossings.len())
            } else {
                String::new()
            },
        ),
    ))
}

/// `BREP_BLEND_LOOP_NESTING_CHECK` (default on; =0 skips): the loops of every
/// face the blend re-trimmed still bound a face together.
///
/// A contact rail that runs past a HOLE in its support (or past any loop of
/// the support the selection does not touch) is spliced in as it was marched,
/// and the support comes back with its new loop inside, or across, the other
/// one (`crate::soundness::loop_nesting_faults`). The elbow's bore ledge, 1
/// wide around a 5 mm outlet, rounded at radius 1: a valid body 61.4 mm3 over
/// its input where 10.4 is the round (2026-12-04). The shape asked for needs
/// the round carried over the hole's edge, which no lane builds; this is the
/// refusal. A face whose loops read wrong on the INPUT already is not judged.
pub fn check_loop_nesting(result: &BrepSolid, input: &BrepSolid, entry: &str) -> Result<(), KernelRefusal> {
    if !switch!("BREP_BLEND_LOOP_NESTING_CHECK", true) {
        return Ok(());
    }
    let _timing = crate::blend::BlendTimer::start("timing.loop_nesting_ms");
    let edges_of = |face: &FaceRecord| -> Vec<Vec<u64>> {
        face.loops.iter().map(|lp| lp.coedges.iter().map(|coedge| coedge.edge_id).collect()).collect()
    };
    let before: rustc_hash::FxHashMap<u64, &FaceRecord> = input.shells.iter().flat_map(|shell| &shell.faces).map(|face| (face.id, face)).collect();
    let changed: Vec<u64> = result
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .filter(|face| face.loops.len() >= 2)
        .filter(|face| before.get(&face.id).is_some_and(|twin| edges_of(twin) != edges_of(face)))
        .map(|face| face.id)
        .collect();
    if changed.is_empty() {
        return Ok(());
    }
    let faults = crate::soundness::loop_nesting_faults(result, &changed);
    if faults.is_empty() {
        return Ok(());
    }
    let already = crate::soundness::loop_nesting_faults(input, &changed);
    let Some(fault) = faults.iter().find(|fault| !already.iter().any(|old| old.face == fault.face)) else {
        return Ok(());
    };
    Err(KernelRefusal::unsupported(
        KernelStage::Validate,
        "loop_nesting",
        format!(
            "{entry}: the result's face {}{} has two boundary loops that do not bound a face together ({}: the loop of edge {} \
             against the loop of edge {}, near ({:.6}, {:.6}, {:.6})). The round's contact rail runs past another boundary of \
             its support (a hole, or the far side of a ledge narrower than the round reaches); the round would have to be \
             carried over that boundary, which is not built. Use a smaller radius.",
            fault.face,
            fault.face_name.as_ref().map(|name| format!(" '{name}'")).unwrap_or_default(),
            fault.kind,
            fault.edge_a,
            fault.edge_b,
            fault.point.x,
            fault.point.y,
            fault.point.z,
        ),
    ))
}

/// Samples along an iso-line and the window the reversal test reads across.
const WALL_LOOP_SAMPLES: usize = 512;
const WALL_LOOP_LINES: usize = 9;
const WALL_LOOP_WINDOW: usize = 8;

thread_local! {
    /// Faces whose iso-lines read free of a loop, keyed by the face's content
    /// digest (`hash_face`) and the scale bits the bar is derived from.
    static LOOP_FREE_FACES: std::cell::RefCell<rustc_hash::FxHashSet<[u64; 2]>> =
        std::cell::RefCell::new(rustc_hash::FxHashSet::default());
}

/// Bound on [`LOOP_FREE_FACES`]; the set is emptied when it would pass it.
const LOOP_FREE_FACES_CAP: usize = 8192;

/// `BREP_BLEND_CLOSURE_CHECK` (default on; =0 skips): a body the composite or
/// the cutter road built closes on itself.
///
/// The trims of a closed shell enclose no vector area ([`crate::shell_vector_areas`]).
/// Media-found item I, 2026-12-02 (nist-ctc-02's drafted tub, r 25): the four
/// uprights and the bottom loop in one call, through its two reflex corners,
/// came back with stepped blocks for corners (45 planes, residual 2.1e-3
/// against a bar of 1.3e-3), and the uprights after the bottom loop with a
/// residual of 3.8; validate, the loop scan and the crossing scan passed both
/// and both were returned as good. A body whose input was already over its
/// bar is not judged by it.
pub fn check_closure(result: &BrepSolid, input: &BrepSolid, entry: &str) -> Result<(), KernelRefusal> {
    if !switch!("BREP_BLEND_CLOSURE_CHECK", true) {
        return Ok(());
    }
    let _timing = crate::blend::BlendTimer::start("timing.closure_check_ms");
    let report = crate::shell_vector_areas(result);
    let Some(shell) = report.shells.iter().find(|shell| shell.is_over_bar()) else { return Ok(()) };
    if crate::shell_vector_areas(input).is_flagged() {
        return Ok(());
    }
    let worst = shell.worst_faces(1).first().map(|face| format!(
        "; face {}{} carries {:.3e} of it",
        face.face,
        face.face_name.as_ref().map(|name| format!(" '{name}'")).unwrap_or_default(),
        face.residual(),
    )).unwrap_or_default();
    Err(KernelRefusal::internal(
        KernelStage::Sew,
        "shell_not_closed",
        format!(
            "{entry}: the result does not close on itself: its faces' trims enclose a vector area of {:.3e} where a \
             closed shell encloses none{worst}. Its faces do not meet along their edges, so it is not the blended body.",
            shell.residual(),
        ),
    ))
}

/// A face the blend left with no area: a round that ends where the body is
/// already rounded flush at the same radius. The step between the sharp edge
/// and the earlier round is a face bounded by two legs and that round's
/// section; the new round replaces the two legs by its own section, which is
/// the same arc, so the face's loop is two edges on one curve between the
/// same two vertices (nist-ctc-02's tub, 2026-12-03: a chained round ending
/// at a prism-cut round, the arcs 2.5e-7 apart, kept as a face no reader of
/// the STEP could measure). The face goes, and the two edges become one: the
/// round ends on the earlier round's edge with nothing between them.
///
/// Taken only where the two edges are one curve at matching parameters
/// within the coincidence floor, the face was in `input` and one of the
/// edges was not (this blend made the loop what it is).
/// `BREP_BLEND_FLUSH_END_FACE` (default on; `0` keeps the face).
pub fn drop_flush_end_faces(result: &mut BrepSolid, input: &BrepSolid) -> usize {
    if !switch!("BREP_BLEND_FLUSH_END_FACE", true) {
        return 0;
    }
    let bar = crate::tolerance::COINCIDENCE_DISTANCE_FLOOR;
    let old_faces: std::collections::HashSet<u64> = input.shells.iter().flat_map(|shell| &shell.faces).map(|face| face.id).collect();
    let old_edges: std::collections::HashSet<u64> = input.edges.iter().map(|edge| edge.id).collect();
    // (face, kept edge, dropped edge, the dropped edge runs against the kept one)
    let mut found: Vec<(u64, u64, u64, bool)> = Vec::new();
    for face in result.shells.iter().flat_map(|shell| &shell.faces) {
        let [ring] = face.loops.as_slice() else { continue };
        let [first, second] = ring.coedges.as_slice() else { continue };
        if !old_faces.contains(&face.id) || first.edge_id == second.edge_id {
            continue;
        }
        let edge = |id: u64| result.edges.iter().find(|edge| edge.id == id);
        let (Some(a), Some(b)) = (edge(first.edge_id), edge(second.edge_id)) else { continue };
        if a.degenerate || b.degenerate || a.start_vertex_id == a.end_vertex_id || old_edges.contains(&a.id) == old_edges.contains(&b.id) {
            continue;
        }
        let against = if (a.start_vertex_id, a.end_vertex_id) == (b.start_vertex_id, b.end_vertex_id) {
            false
        } else if (a.start_vertex_id, a.end_vertex_id) == (b.end_vertex_id, b.start_vertex_id) {
            true
        } else {
            continue;
        };
        const SAMPLES: usize = 16;
        let one_curve = (0..=SAMPLES).all(|k| {
            let f = k as f64 / SAMPLES as f64;
            let g = if against { 1.0 - f } else { f };
            match (a.curve.evaluate(a.t0 + (a.t1 - a.t0) * f), b.curve.evaluate(b.t0 + (b.t1 - b.t0) * g)) {
                (Ok(p), Ok(q)) => p.sub(q).length() <= bar,
                _ => false,
            }
        });
        // a coedge's pcurve keeps its own parameters, so the two edges must share theirs
        let same_span = (a.t0 - b.t0).abs() <= 1e-12 * (1.0 + a.t0.abs()) && (a.t1 - b.t1).abs() <= 1e-12 * (1.0 + a.t1.abs());
        if !one_curve || !same_span {
            continue;
        }
        let (keep, drop) = if old_edges.contains(&a.id) { (a.id, b.id) } else { (b.id, a.id) };
        found.push((face.id, keep, drop, against));
    }
    for &(face_id, keep, drop, against) in &found {
        for shell in &mut result.shells {
            shell.faces.retain(|face| face.id != face_id);
            for coedge in shell.faces.iter_mut().flat_map(|face| &mut face.loops).flat_map(|ring| &mut ring.coedges) {
                if coedge.edge_id == drop {
                    coedge.edge_id = keep;
                    coedge.forward ^= against;
                }
            }
        }
        result.edges.retain(|edge| edge.id != drop);
        crate::blend::record_count("count.flush_end_face.dropped", 1);
    }
    found.len()
}

/// `BREP_BLEND_FACE_SENSE_CHECK` (default on; =0 skips): no face the blend
/// built is inside out.
///
/// A face's loops wind counter-clockwise in its surface's parameters when the
/// surface normal is the face's outward normal, clockwise when it is not: the
/// signed parameter area the loops enclose is positive exactly when
/// `same_sense`. The volume takes the sense as given, so a face whose sense
/// disagrees with its own loops is counted backwards. Nothing else reads it:
/// the closure check reads the boundaries alone, validate's winding warning
/// leaves a pole row out of the wire and stops at "wire is open in parameter
/// space", and the loop and crossing scans do not ask. Media-found item I,
/// 2026-12-02: a still ball's corner whose sense was read at its pole came
/// out inside out on one corner in four, 8366 mm³ of volume gone on a drafted
/// tub, returned as good.
///
/// Read on the non-planar faces `input` does not have (the faces this blend
/// built). A
/// pole row is walked like any other trim (it has length in the parameters),
/// in the loop or left out of it.
/// A loop that does not close in the parameters (it rounds a period) and a
/// face whose loops enclose next to nothing are not judged.
pub fn check_face_senses(result: &BrepSolid, input: &BrepSolid, entry: &str) -> Result<(), KernelRefusal> {
    if !switch!("BREP_BLEND_FACE_SENSE_CHECK", true) {
        return Ok(());
    }
    let _timing = crate::blend::BlendTimer::start("timing.face_senses_ms");
    let old: std::collections::HashSet<u64> = input.shells.iter().flat_map(|shell| &shell.faces).map(|face| face.id).collect();
    'faces: for face in result.shells.iter().flat_map(|shell| &shell.faces) {
        // A plane's volume and area are read from its loops alone
        // (`face_volume_contribution`), so its sense cannot turn the body's
        // volume; and one landed plane disagrees with its loops today (the
        // open mixed corner's cliff, `corner/mixed_open.rs`: sense true, loops
        // clockwise), which is a finding of its own and not this check's.
        if old.contains(&face.id) || face.surface.is_affine().unwrap_or(true) {
            continue;
        }
        let (Ok([u0, u1]), Ok([v0, v1])) = (face.surface.domain_u(), face.surface.domain_v()) else { continue };
        let (u_span, v_span) = (u1 - u0, v1 - v0);
        const SAMPLES: usize = 16;
        let mut enclosed = 0.0;
        for record in &face.loops {
            let mut points: Vec<Vec2> = Vec::with_capacity(record.coedges.len() * SAMPLES + 1);
            for coedge in &record.coedges {
                let Ok([q0, q1]) = coedge.pcurve.domain() else { continue 'faces };
                for k in 0..=SAMPLES {
                    let Ok(uv) = coedge.pcurve.evaluate(q0 + (q1 - q0) * k as f64 / SAMPLES as f64) else { continue 'faces };
                    points.push(Vec2 { x: uv.x, y: uv.y });
                }
            }
            if points.len() < 3 {
                continue 'faces;
            }
            // One coedge ends where the next begins, and the last where the
            // first began. A jump between them is a POLE ROW the loop leaves
            // out (a collapsed rail has no edge: the whole chord, its middle
            // included, is one point of space), which the enclosed area's own
            // closing chord walks; or a period rounded (the chord's middle is
            // half the surface away), which this does not read.
            let jump = |a: &Vec2, b: &Vec2| (a.x - b.x).abs() > 0.25 * u_span || (a.y - b.y).abs() > 0.25 * v_span;
            let pole_bar = 1e-6 * (1.0 + crate::solid_scale(result));
            for k in 0..points.len() {
                let (a, b) = (points[k], points[(k + 1) % points.len()]);
                if !jump(&a, &b) {
                    continue;
                }
                let at = |uv: Vec2| face.surface.evaluate(uv.x, uv.y).ok();
                let (Some(pa), Some(pb), Some(pm)) = (at(a), at(b), at(Vec2 { x: 0.5 * (a.x + b.x), y: 0.5 * (a.y + b.y) })) else { continue 'faces };
                if !(pa.sub(pb).length() <= pole_bar && pa.sub(pm).length() <= pole_bar) {
                    continue 'faces;
                }
            }
            enclosed += 0.5 * (0..points.len()).map(|k| {
                let (a, b) = (points[k], points[(k + 1) % points.len()]);
                a.x * b.y - b.x * a.y
            }).sum::<f64>();
        }
        crate::blend::record_count("count.face_senses.faces_read", 1);
        if !(enclosed.abs() > 1e-6 * u_span * v_span) {
            continue;
        }
        if (enclosed > 0.0) != face.same_sense {
            return Err(KernelRefusal::internal(
                KernelStage::Sew,
                "face_inside_out",
                format!(
                    "{entry}: the result's face {}{} is inside out: its loops enclose {:.6} of its parameter domain \
                     ({}) and its sense says the surface normal points {}. The body's volume would count this face \
                     backwards.",
                    face.id,
                    face.name.as_ref().map(|name| format!(" '{name}'")).unwrap_or_default(),
                    enclosed / (u_span * v_span),
                    if enclosed > 0.0 { "counter-clockwise" } else { "clockwise" },
                    if face.same_sense { "outward" } else { "inward" },
                ),
            ));
        }
    }
    Ok(())
}

/// Does any fitted face of `result` pass back through itself along an
/// iso-line? (2026-10-17, `fillet-mouth-over-wall-bore-5p5-r2p2`: the F2
/// wall's row at v = 0.156 runs x = 10.000 → 9.974 → 10.000 → 10.026 →
/// 10.000 across the rim's midpoint, a 2.6e-2-wide loop the soundness
/// scan's fold half — two of the face's own mesh triangles crossing — never
/// saw under the 512-sample rim mesh and convicted under a 40-sample one.
/// The verdict must not depend on a mesh.)
///
/// Each general (non-analytic) face is read along [`WALL_LOOP_LINES`]
/// iso-lines in each direction at [`WALL_LOOP_SAMPLES`] points: a step
/// between consecutive samples that runs AGAINST the line's own direction
/// over the [`WALL_LOOP_WINDOW`] samples either side of it is the line
/// doubling back — a loop at least a window wide, which at these counts is
/// 3 % of the domain, two station intervals of a 64-station march, and far
/// below any bend a wall can legitimately turn through in that span. Steps
/// and windows shorter than the bar (`1e-7 (1 + scale)`, the fit's own
/// residual three decades down) are not read, so a pole or a collapsed
/// section flags nothing. A face read clean is not read again
/// (`LOOP_FREE_FACES`, keyed on its content). The refusal is the wall-fold
/// class (`blend::wall_loop_refusal`), terminal as the march's own fold
/// verdicts are. `BREP_BLEND_WALL_LOOP_CHECK=0` is the hatch.
pub fn check_blend_wall_loops(result: &BrepSolid, entry: &str) -> Result<(), KernelRefusal> {
    static ENABLED: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    if !*ENABLED.get_or_init(|| brep_geometry::env_read::var("BREP_BLEND_WALL_LOOP_CHECK").as_deref() != Ok("0")) {
        return Ok(());
    }
    let _timing = crate::blend::BlendTimer::start("timing.wall_loops_ms");
    let scale = crate::solid_scale(result);
    let bar = 1.0e-7 * (1.0 + scale);
    for face in result.shells.iter().flat_map(|shell| shell.faces.iter()) {
        if face.surface.analytic().is_some() {
            continue;
        }
        let key = {
            let mut lane = crate::mass_properties::TwoLane::new();
            crate::mass_properties::hash_face(&mut lane, face);
            lane.f64(scale);
            lane.finish()
        };
        if LOOP_FREE_FACES.with(|set| set.borrow().contains(&key)) {
            continue;
        }
        crate::blend::record_count("count.wall_loops.faces_read", 1);
        let Ok([u0, u1]) = face.surface.domain_u() else { continue };
        let Ok([v0, v1]) = face.surface.domain_v() else { continue };
        for (along_u, lines_from, lines_to, from, to) in [(true, v0, v1, u0, u1), (false, u0, u1, v0, v1)] {
            for l in 0..WALL_LOOP_LINES {
                let line = lines_from + (lines_to - lines_from) * (l as f64 + 0.5) / WALL_LOOP_LINES as f64;
                let mut points = Vec::with_capacity(WALL_LOOP_SAMPLES + 1);
                for k in 0..=WALL_LOOP_SAMPLES {
                    let t = from + (to - from) * k as f64 / WALL_LOOP_SAMPLES as f64;
                    let point = if along_u { face.surface.evaluate(t, line) } else { face.surface.evaluate(line, t) };
                    let Ok(point) = point else { break };
                    points.push((t, point));
                }
                if points.len() != WALL_LOOP_SAMPLES + 1 {
                    continue;
                }
                for k in WALL_LOOP_WINDOW..WALL_LOOP_SAMPLES - WALL_LOOP_WINDOW {
                    let step = points[k + 1].1.sub(points[k].1);
                    let window = points[k + WALL_LOOP_WINDOW].1.sub(points[k - WALL_LOOP_WINDOW].1);
                    let (step_length, window_length) = (step.length(), window.length());
                    if step_length <= bar || window_length <= bar {
                        continue;
                    }
                    if step.dot(window) < -bar * window_length {
                        // Only MATERIAL can fold: a reversal whose samples lie
                        // outside the face's trim is the untrimmed carrier
                        // doubling back where the face does not reach — the
                        // lens a carved wall cut away (the closed-edge lane's
                        // carve leaves the crease as a zero-width slit, and
                        // the surface inside it still loops: 2026-10-17,
                        // `fillet-mouth-over-wall-bore-5p5-r2p2`). Both
                        // samples of the step must be strictly inside the
                        // trim; a sample on the trim boundary is the slit's.
                        let uv_band = crate::tolerance::surface_uv_tolerance(bar, 1.0, 1.0).max(1e-9);
                        let uv_of = |t: f64| if along_u { Vec2 { x: t, y: line } } else { Vec2 { x: line, y: t } };
                        let material = [points[k].0, points[k + 1].0].iter().all(|&t| {
                            matches!(parameter_point_in_face(face, uv_of(t), uv_band), Ok(PolygonClass::Inside))
                        });
                        if !material {
                            continue;
                        }
                        let (which, other) = if along_u { ("row (u)", "v") } else { ("column (v)", "u") };
                        return Err(crate::blend::wall_loop_refusal(
                            face.id,
                            format!(
                                "{} {entry}: the result's face {}{} passes back through itself along its {which} \
                                 line at {other} = {line:.6}: between parameters {:.6} and {:.6} the line moves \
                                 {step_length:.3e} against its own direction over the surrounding window \
                                 ({:.6}..{:.6}), so the wall carries two parameters on one point there. A \
                                 fitted wall that loops is wrong in shape, not in area; nothing downstream can \
                                 trim it right.",
                                crate::blend::WALL_FOLDS,
                                face.id,
                                face.name.as_ref().map(|name| format!(" '{name}'")).unwrap_or_default(),
                                points[k].0,
                                points[k + 1].0,
                                points[k - WALL_LOOP_WINDOW].0,
                                points[k + WALL_LOOP_WINDOW].0,
                            ),
                        ));
                    }
                }
            }
        }
        LOOP_FREE_FACES.with(|set| {
            let mut set = set.borrow_mut();
            if set.len() >= LOOP_FREE_FACES_CAP {
                set.clear();
            }
            set.insert(key);
        });
    }
    Ok(())
}






/// `BREP_FILLET_CONTACT_CONTAINMENT` (default on; `=0` restores the bound
/// alone): `support_extent` places
/// each station's contact on a planar support exactly (see the station loop).
/// `BREP_FILLET_SAME_CONVEXITY_CREASE` (default on; `0` restores the refusal): a contact carried past
/// a tangent edge onto a neighbour of the edge's own convexity, over air for a
/// convex edge or inside the body for a concave one, is not an overrun: the
/// blend keeps its radius as if its face ran on and is trimmed against the
/// neighbour along a crease (`support_extent_pass`).
fn same_convexity_crease_on() -> bool {
    switch!("BREP_FILLET_SAME_CONVEXITY_CREASE", true)
}

/// `BREP_FILLET_CONCAVE_FILL_OVER_AIR` (default on): a concave edge's
/// contact carried past a tangent edge over air is an overrun of its support
/// (`support_extent_pass`); `0` admits it as before.
fn concave_fill_over_air_on() -> bool {
    switch!("BREP_FILLET_CONCAVE_FILL_OVER_AIR", true)
}

fn contact_containment_on() -> bool {
    switch!("BREP_FILLET_CONTACT_CONTAINMENT", true)
}

/// The face other than `face` that uses `edge_id`.
fn face_across_edge(solid: &BrepSolid, face: &FaceRecord, edge_id: u64) -> Option<u64> {
    solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .find(|other| other.id != face.id && other.loops.iter().flat_map(|l| &l.coedges).any(|c| c.edge_id == edge_id))
        .map(|other| other.id)
}

/// A planar face's region in its plane: every loop as a polygon of boundary
/// samples, each segment tagged with its edge, and the samples' chord error.
pub(super) struct PlanarRegion {
    origin: Vec3,
    u: Vec3,
    w: Vec3,
    segments: Vec<((f64, f64), (f64, f64), u64)>,
    margin: f64,
}

impl PlanarRegion {
    const SAMPLES: usize = 64;

    pub(super) fn of(solid: &BrepSolid, face: &FaceRecord) -> Option<Self> {
        if !matches!(face.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. })) {
            return None;
        }
        let first = face.loops.first()?.coedges.first()?.edge_id;
        let seed = solid.edges.iter().find(|edge| edge.id == first)?;
        let origin = seed.curve.evaluate(seed.t0).ok()?;
        let (_, normal) = face_plane_normal(face, origin).ok()?;
        let along = seed.curve.evaluate(seed.t1).ok()?.sub(origin);
        let along = if along.length() > 1e-12 { along } else { seed.curve.evaluate(0.5 * (seed.t0 + seed.t1)).ok()?.sub(origin) };
        let u = along.sub(normal.scale(along.dot(normal))).normalized().ok()?;
        let w = normal.cross(u);
        let flat = |p: Vec3| (p.sub(origin).dot(u), p.sub(origin).dot(w));
        let mut segments = Vec::new();
        let mut sag = 0f64;
        for coedge in face.loops.iter().flat_map(|l| &l.coedges) {
            let border = solid.edges.iter().find(|edge| edge.id == coedge.edge_id)?;
            let at = |k: f64| border.curve.evaluate(border.t0 + (border.t1 - border.t0) * k / Self::SAMPLES as f64).ok();
            for step in 0..Self::SAMPLES {
                let (a, b, middle) = (at(step as f64)?, at(step as f64 + 1.0)?, at(step as f64 + 0.5)?);
                sag = sag.max(middle.sub(a.add(b).scale(0.5)).length());
                segments.push((flat(a), flat(b), border.id));
            }
        }
        let model = crate::KernelTolerances::for_solid(solid, 1e-7).model;
        Some(PlanarRegion { origin, u, w, segments, margin: 2.0 * sag + 4.0 * model })
    }

    fn flat(&self, point: Vec3) -> (f64, f64) {
        (point.sub(self.origin).dot(self.u), point.sub(self.origin).dot(self.w))
    }

    fn distance(segment: &((f64, f64), (f64, f64), u64), (x, y): (f64, f64)) -> f64 {
        let ((ax, ay), (bx, by), _) = *segment;
        let (dx, dy) = (bx - ax, by - ay);
        let along = (((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy).max(f64::MIN_POSITIVE)).clamp(0.0, 1.0);
        (x - ax - along * dx).hypot(y - ay - along * dy)
    }

    /// Inside the region (even-odd over every loop), or within the
    /// samples' error of its boundary.
    fn contains(&self, point: Vec3) -> bool {
        let (x, y) = self.flat(point);
        let mut inside = false;
        for &((ax, ay), (bx, by), _) in &self.segments {
            if (ay > y) != (by > y) && x < ax + (y - ay) * (bx - ax) / (by - ay) {
                inside = !inside;
            }
        }
        inside || self.segments.iter().any(|segment| Self::distance(segment, (x, y)) <= self.margin)
    }

    /// The first boundary edge other than `except` that the segment
    /// `from → to` crosses, nearest `from`: where a contact run from the
    /// blended edge leaves the face.
    ///
    /// A segment through a shared sample point between two of the polygon's
    /// segments can round to just past the end of each. With
    /// [`crossing_at_sample_on`] a crossing within a hair of either end of a
    /// segment counts.
    pub(super) fn first_crossing(&self, from: Vec3, to: Vec3, except: u64) -> Option<u64> {
        let (a, b) = (self.flat(from), self.flat(to));
        let r = (b.0 - a.0, b.1 - a.1);
        let slack = if crossing_at_sample_on() { 1e-9 } else { 0.0 };
        let found = self.crossing_within(a, r, except, slack);
        if slack > 0.0 && brep_geometry::env_read::var_os("BREP_DEBUG_CROSSING_AT_SAMPLE").is_some() {
            let strict = self.crossing_within(a, r, except, 0.0);
            if strict != found {
                // `BREP_DEBUG_CROSSING_AT_SAMPLE=1` reports each crossing the slack alone finds.
                eprintln!("crossing at sample: from {from:?} to {to:?}: {strict:?} -> {found:?}");
            }
        }
        found
    }

    fn crossing_within(&self, a: (f64, f64), r: (f64, f64), except: u64, slack: f64) -> Option<u64> {
        self.segments
            .iter()
            .filter(|segment| segment.2 != except)
            .filter_map(|&((cx, cy), (dx, dy), edge)| {
                let s = (dx - cx, dy - cy);
                let denominator = r.0 * s.1 - r.1 * s.0;
                if denominator.abs() <= 1e-18 {
                    return None;
                }
                let (ex, ey) = (cx - a.0, cy - a.1);
                let lambda = (ex * s.1 - ey * s.0) / denominator;
                let mu = (ex * r.1 - ey * r.0) / denominator;
                ((0.0..=1.0).contains(&lambda) && (-slack..=1.0 + slack).contains(&mu)).then_some((lambda, edge))
            })
            .min_by(|x, y| x.0.total_cmp(&y.0))
            .map(|(_, edge)| edge)
    }
}

/// `BREP_FILLET_CROSSING_AT_SAMPLE` (default on): [`PlanarRegion::first_crossing`]
/// counts a crossing within a hair of a segment's end, so a run through a
/// shared sample point of the boundary polygon (a station half way round a
/// turned rim) still finds the edge it leaves the face across.
pub(super) fn crossing_at_sample_on() -> bool {
    switch!("BREP_FILLET_CROSSING_AT_SAMPLE", true)
}

/// `BREP_FILLET_ROLLOVER_BUILD`: the rollover row's second
/// piece. A ball that rolls off a narrow support onto the tangent round beside
/// it is built by the existing rollover lanes where they reach it: the
/// crossing is read as tangent at its foot on the crossed edge
/// (`blend/rollover.rs`), and a crossed mate whose rim is its OUTER loop is
/// re-traced round its one remaining boundary (`blend/rollover_surgery.rs`).
/// A planar strip narrower than the reach, whose far edge is one closed edge
/// with a tangent round beyond it, is consumed whole: the ball rides the
/// wall and that round (`blend/edge/closed_consumed.rs`).
pub(crate) fn rollover_build_on() -> bool {
    switch!("BREP_FILLET_ROLLOVER_BUILD", true)
}
