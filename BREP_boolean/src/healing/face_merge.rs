use crate::analytic_surface::circumcenter;
pub use crate::mass_properties::{face_area, face_volume_contribution, parameter_space_area};
pub use crate::topology::{BrepSolid, CoedgeRecord, EdgeRecord, FaceRecord, LoopRecord};
pub use crate::{
    build_pcurve_on_surface, make_line, make_plane, make_revolution, KnotVector, NurbsCurve,
    NurbsSurface, Vec3, Vec4,
};
use crate::{KernelRefusal, KernelStage, OrRefuse, RefusalClass};
use std::collections::BTreeSet;
pub use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};

fn controls_match(first: Vec4, second: Vec4, tolerance: f64) -> bool {
    (first.x - second.x).abs() <= tolerance
        && (first.y - second.y).abs() <= tolerance
        && (first.z - second.z).abs() <= tolerance
        && (first.w - second.w).abs() <= tolerance
}

/// Whether two faces ride the SAME carrier patch — identical degrees, knots
/// and control points inside `tolerance`. `pub` because the direct-edit
/// cap lane asks the same question for the same reason this module does: when
/// two faces share one carrier their coedges' pcurves are interchangeable, so
/// loops can move between them with nothing refit.
pub fn same_surface(first: &NurbsSurface, second: &NurbsSurface, tolerance: f64) -> bool {
    first.degree_u == second.degree_u
        && first.degree_v == second.degree_v
        && first.knots_u.len() == second.knots_u.len()
        && first.knots_v.len() == second.knots_v.len()
        && first.control_points.len() == second.control_points.len()
        && first
            .control_points
            .iter()
            .zip(&second.control_points)
            .all(|(a, b)| {
                a.len() == b.len()
                    && a.iter()
                        .zip(b)
                        .all(|(a, b)| controls_match(*a, *b, tolerance))
            })
        && first
            .knots_u
            .iter()
            .zip(&second.knots_u)
            .all(|(a, b)| (a - b).abs() <= tolerance)
        && first
            .knots_v
            .iter()
            .zip(&second.knots_v)
            .all(|(a, b)| (a - b).abs() <= tolerance)
}

fn surface_domains(surface: &NurbsSurface) -> Result<([f64; 2], [f64; 2]), KernelRefusal> {
    Ok((
        KnotVector::new(surface.knots_u.clone(), surface.degree_u)
            .or_refuse(KernelStage::Sew, "new")?
            .domain(),
        KnotVector::new(surface.knots_v.clone(), surface.degree_v)
            .or_refuse(KernelStage::Sew, "new")?
            .domain(),
    ))
}

pub fn outward_normal(face: &FaceRecord) -> Result<Vec3, KernelRefusal> {
    let (u, v) = surface_domains(&face.surface)?;
    let normal = face
        .surface
        .normal((u[0] + u[1]) / 2.0, (v[0] + v[1]) / 2.0)
        .or_refuse(KernelStage::Sew, "healing.face_merge")?;
    Ok(if face.same_sense {
        normal
    } else {
        normal.scale(-1.0)
    })
}

fn planar_support(
    face: &FaceRecord,
    tolerance: f64,
) -> Result<Option<(Vec3, Vec3)>, KernelRefusal> {
    let (u, v) = surface_domains(&face.surface)?;
    let midpoint_u = (u[0] + u[1]) / 2.0;
    let midpoint_v = (v[0] + v[1]) / 2.0;
    let origin = face
        .surface
        .evaluate(midpoint_u, midpoint_v)
        .or_refuse(KernelStage::Sew, "evaluate")?;
    // No normal at the domain centre (a cusp, pinch or fold line through the
    // carrier): no plane (`BREP_SINGULAR_CENTRE_NOT_PLANAR`, default off).
    let normal = match face.surface.normal(midpoint_u, midpoint_v) {
        Ok(normal) => normal,
        Err(error) => {
            if crate::imprint::support::singular_centre_not_planar(|| format!("face_merge: face {}", face.id), &error) {
                return Ok(None);
            }
            return Err(error).or_refuse(KernelStage::Sew, "normal");
        }
    };
    let controls = face
        .surface
        .control_points
        .iter()
        .flatten()
        .map(|control| control.point())
        .collect::<Result<Vec<_>, _>>()
        .or_refuse(KernelStage::Sew, "healing.face_merge")?;
    let scale = controls
        .iter()
        .map(|point| point.sub(origin).length())
        .fold(1.0f64, f64::max);
    let plane_tolerance = (tolerance * 100.0).max(1e-7) * scale;
    if controls
        .iter()
        .all(|point| point.sub(origin).dot(normal).abs() <= plane_tolerance)
    {
        Ok(Some((origin, normal)))
    } else {
        Ok(None)
    }
}

fn coplanar_with_same_outward_normal(
    first: &FaceRecord,
    second: &FaceRecord,
    tolerance: f64,
) -> Result<bool, KernelRefusal> {
    let Some((first_origin, first_geometric_normal)) = planar_support(first, tolerance)? else {
        return Ok(false);
    };
    let Some((_, second_geometric_normal)) = planar_support(second, tolerance)? else {
        return Ok(false);
    };
    if first_geometric_normal.dot(second_geometric_normal).abs() < 1.0 - 1e-7 {
        return Ok(false);
    }
    let first_normal = outward_normal(first)?;
    let second_normal = outward_normal(second)?;
    if first_normal.dot(second_normal) < 1.0 - 1e-7 {
        return Ok(false);
    }
    let (second_u, second_v) = surface_domains(&second.surface)?;
    // The merged face is emitted carrying `first`'s plane, so every point of
    // `second` has to lie ON that plane, not merely near it.  The band is the
    // caller's coplanarity tolerance, floored where a caller asks for less
    // than its own fitting noise and CAPPED at the assembler weld: past that
    // the assembler holds a point and this plane apart, so the merged face is
    // one nothing exact downstream can consume — the STEP importer's phase
    // 1.75 ear-clips precisely such a face back into planar triangles.
    //
    // The cap replaces a `* (1.0 + first_origin.length())` factor that
    // charged the band by how far the plane's origin sits from the WORLD
    // origin — where the part happens to have been modelled, not a property
    // of its geometry.  On a 190-unit part 50 units out it opened a 1.9e-7
    // request to a 9.7e-4 band, wide enough to merge adjacent facets of a
    // tessellated curve into one "plane" whose own corners sat 5.4e-4 off it.
    let plane_tolerance = (tolerance * 100.0)
        .max(1e-6)
        .min(crate::tolerance::assembler_weld(tolerance));
    for u in second_u {
        for v in second_v {
            if second
                .surface
                .evaluate(u, v)
                .or_refuse(KernelStage::Sew, "evaluate")?
                .sub(first_origin)
                .dot(first_normal)
                .abs()
                > plane_tolerance
            {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// Circular-arc support of a curve, detected by sampling: circumcenter of
/// three spread samples, validated against all samples for constant radius
/// and planarity. Returns (center, unit plane normal, radius).
fn arc_circle_support(
    curve: &NurbsCurve,
    tolerance: f64,
) -> Result<Option<(Vec3, Vec3, f64)>, KernelRefusal> {
    let [t0, t1] = curve.domain().or_refuse(KernelStage::Sew, "domain")?;
    let samples = (0..=8)
        .map(|index| curve.evaluate(t0 + (t1 - t0) * index as f64 / 8.0))
        .collect::<Result<Vec<_>, _>>()
        .or_refuse(KernelStage::Sew, "healing.face_merge")?;
    // A full-circle carrier evaluates identical endpoints, so the sample
    // triple must avoid (start, end); fall back across spreads until one is
    // non-degenerate.
    let Some(center) = circumcenter(samples[0], samples[2], samples[5])
        .or_else(|| circumcenter(samples[0], samples[4], samples[8]))
        .or_else(|| circumcenter(samples[1], samples[4], samples[7]))
    else {
        return Ok(None);
    };
    let radius = samples[0].sub(center).length();
    if radius <= tolerance {
        return Ok(None);
    }
    let normal = match samples[2]
        .sub(samples[0])
        .cross(samples[5].sub(samples[0]))
        .normalized()
        .or_else(|_| {
            samples[4]
                .sub(samples[0])
                .cross(samples[8].sub(samples[0]))
                .normalized()
        }) {
        Ok(normal) => normal,
        Err(_) => return Ok(None),
    };
    let band = tolerance.max(1e-9 * radius);
    for sample in &samples {
        let delta = sample.sub(center);
        if (delta.length() - radius).abs() > band || delta.dot(normal).abs() > band {
            if brep_geometry::env_read::var("BREP_DEBUG_MERGE").is_ok() {
                eprintln!(
                    "    arc reject: radius={radius} dr={} dplane={} band={band}",
                    (delta.length() - radius).abs(),
                    delta.dot(normal).abs()
                );
            }
            return Ok(None);
        }
    }
    Ok(Some((center, normal, radius)))
}

/// Merge lanes a caller opts into beyond what the solid-wide merge does.
///
/// The solid-wide merge runs after every boolean and keeps every face it does
/// not have to join: the default (all off) is exactly its behaviour. A caller
/// joining faces the USER selected together (Push Face on the halves of an
/// imported bore) asks for more: those faces are one region of one carrier by
/// the user's own reading, and a face the merge leaves split is a face the
/// edit cannot move.
#[derive(Clone, Copy, Debug, Default)]
pub struct MergeLanes<'a> {
    /// Admit a CONE (a ruled revolution whose two boundary circles differ in
    /// radius) wherever the cylinder lanes run. Only the full-turn lane builds
    /// its carrier from the radius at each end; the partial-turn lane stays
    /// cylinder-only.
    pub cones: bool,
    /// Let the full-turn lane seam a ring closed by two half-turn patches on
    /// a SHARED axial edge (the halves of a bore written as two faces). The
    /// solid-wide merge keeps such pairs apart (see `merge_cylinder_full_turn`).
    pub shared_seam_ring: bool,
    /// Among equally ranked seam candidates, prefer an axial edge ending at one
    /// of these vertices: the seam a coaxial neighbour of the same selection
    /// already kept, so the rim the two faces share meets both seams at ONE
    /// vertex and closes into one circle.
    pub seam_vertices: Option<&'a HashSet<u64>>,
    /// The re-seam lane ([`rejoin_seam_split_pairs`]): join only two pieces
    /// of ONE cylinder or frustum carrier whose only shared edges are the
    /// carrier's own seam, on a carrier seamed in their union's angular gap,
    /// and decline every other pair.
    pub reseam: bool,
}

pub struct CylinderSupport {
    origin: Vec3,
    axis: Vec3,
    /// The radius at `origin`.
    radius: f64,
    /// dρ per unit of axial travel along `axis`: zero for a cylinder, the
    /// cone's slope for a cone (admitted only under `MergeLanes::cones`).
    slope: f64,
    /// +1 when the face's outward normal points radially away from the
    /// axis, -1 when it points inward.
    outward_radial_sign: f64,
}

impl CylinderSupport {
    /// The carrier's radius `axial` along `axis` from `origin`.
    fn radius_at(&self, axial: f64) -> f64 {
        self.radius + self.slope * axial
    }
}

/// Detect a ruled cylinder patch: quadratic circular arc in one parameter
/// direction, linear in the other, both boundary arcs sharing an axis and
/// radius. Covers extruded arcs, revolved axis-parallel lines, and
/// primitive cylinder walls regardless of parameterization. With
/// `allow_cone`, two coaxial boundary arcs of DIFFERENT radii are a cone
/// patch, admitted when the patch's midpoint lies on the cone they span.
pub fn ruled_cylinder_support(
    face: &FaceRecord,
    tolerance: f64,
    allow_cone: bool,
    allow_apex: bool,
) -> Result<Option<CylinderSupport>, KernelRefusal> {
    let surface = &face.surface;
    let debug = brep_geometry::env_read::var("BREP_DEBUG_MERGE").is_ok();
    let (arc_first, columns) = match (surface.degree_u, surface.degree_v) {
        (2, 1) => (true, surface.control_points[0].len()),
        (1, 2) => (false, surface.control_points.len()),
        _ => {
            if debug {
                eprintln!(
                    "  support face {}: degrees ({},{}) not ruled-arc",
                    face.id, surface.degree_u, surface.degree_v
                );
            }
            return Ok(None);
        }
    };
    // Boolean splits can insert linear-direction knots, so a ruled carrier
    // may hold more than two columns; the outermost columns still bound the
    // patch and interior straightness is enforced by the final area check.
    let last = columns - 1;
    let iso_curve = |side: usize| -> Result<NurbsCurve, KernelRefusal> {
        let controls = if arc_first {
            surface
                .control_points
                .iter()
                .map(|row| row[side])
                .collect::<Vec<_>>()
        } else {
            surface.control_points[side].clone()
        };
        let knots = if arc_first {
            surface.knots_u.clone()
        } else {
            surface.knots_v.clone()
        };
        NurbsCurve::new(2, knots, controls).or_refuse(KernelStage::Sew, "NurbsCurve::new")
    };
    let scale = surface
        .control_points
        .iter()
        .flatten()
        .map(|point| point.point().map(|p| p.length()).unwrap_or(0.0))
        .fold(1.0f64, f64::max);
    let circle_tolerance = (tolerance * 100.0).max(1e-7 * scale);
    // An apex iso is one point: a circle of radius zero about it. Its plane is
    // the far circle's, so the checks below read that normal against the axis.
    let apex_of = |curve: &NurbsCurve| -> Result<Option<Vec3>, KernelRefusal> {
        if !allow_apex {
            return Ok(None);
        }
        let [t0, t1] = curve.domain().or_refuse(KernelStage::Sew, "domain")?;
        let first = curve.evaluate(t0).or_refuse(KernelStage::Sew, "evaluate")?;
        for index in 1..=8 {
            let point = curve.evaluate(t0 + (t1 - t0) * index as f64 / 8.0).or_refuse(KernelStage::Sew, "evaluate")?;
            if point.sub(first).length() > circle_tolerance {
                return Ok(None);
            }
        }
        Ok(Some(first))
    };
    let (iso0, iso1) = (iso_curve(0)?, iso_curve(last)?);
    let (apex0, apex1) = (apex_of(&iso0)?, apex_of(&iso1)?);
    let far_circle = match (apex0, apex1) {
        (Some(_), None) => arc_circle_support(&iso1, circle_tolerance)?,
        (None, Some(_)) => arc_circle_support(&iso0, circle_tolerance)?,
        _ => None,
    };
    let apex_circle = |apex: Vec3| far_circle.map(|(_, normal, _)| (apex, normal, 0.0));
    let circle0 = match apex0 {
        Some(apex) => apex_circle(apex),
        None => arc_circle_support(&iso0, circle_tolerance)?,
    };
    let circle1 = match apex1 {
        Some(apex) => apex_circle(apex),
        None => arc_circle_support(&iso1, circle_tolerance)?,
    };
    let Some((center0, normal0, radius0)) = circle0
    else {
        if debug {
            eprintln!("  support face {}: first iso not circular", face.id);
        }
        return Ok(None);
    };
    let Some((center1, normal1, radius1)) = circle1
    else {
        if debug {
            eprintln!("  support face {}: last iso not circular", face.id);
        }
        return Ok(None);
    };
    let is_cone = (radius0 - radius1).abs() > circle_tolerance;
    if is_cone && !allow_cone {
        if debug {
            eprintln!(
                "  support face {}: radii differ {} vs {}",
                face.id, radius0, radius1
            );
        }
        return Ok(None);
    }
    let axial = center1.sub(center0);
    if axial.length() <= circle_tolerance {
        if debug {
            eprintln!("  support face {}: zero axial extent", face.id);
        }
        return Ok(None);
    }
    let axis = axial
        .normalized()
        .or_refuse(KernelStage::Sew, "normalized")?;
    if axis.dot(normal0).abs() < 1.0 - 1e-7 || axis.dot(normal1).abs() < 1.0 - 1e-7 {
        if debug {
            eprintln!(
                "  support face {}: arc planes not perpendicular to axis",
                face.id
            );
        }
        return Ok(None);
    }
    let outward = outward_normal(face)?;
    let (u, v) = surface_domains(surface)?;
    let midpoint = surface
        .evaluate((u[0] + u[1]) / 2.0, (v[0] + v[1]) / 2.0)
        .or_refuse(KernelStage::Sew, "healing.face_merge")?;
    let foot = center0.add(axis.scale(midpoint.sub(center0).dot(axis)));
    let radial = match midpoint.sub(foot).normalized() {
        Ok(radial) => radial,
        Err(_) => return Ok(None),
    };
    let slope = if is_cone {
        (radius1 - radius0) / axial.length()
    } else {
        0.0
    };
    if is_cone {
        // A twisted ruling between the two circles is a hyperboloid, not a
        // cone: the patch's own midpoint must sit on the cone they span.
        let axial_mid = midpoint.sub(center0).dot(axis);
        let off = (midpoint.sub(foot).length() - (radius0 + slope * axial_mid)).abs();
        if off > circle_tolerance {
            if debug {
                eprintln!("  support face {}: midpoint {off:.3e} off the spanned cone", face.id);
            }
            return Ok(None);
        }
    }
    let alignment = outward.dot(radial);
    // A cone's normal leans off the radial by its half-angle.
    if alignment.abs() < 0.9 / (1.0 + slope * slope).sqrt() {
        if debug {
            eprintln!(
                "  support face {}: outward not radial ({alignment})",
                face.id
            );
        }
        return Ok(None);
    }
    Ok(Some(CylinderSupport {
        origin: center0,
        axis,
        radius: radius0,
        slope,
        outward_radial_sign: alignment.signum(),
    }))
}

fn cosurface_cylinder_pair(
    first: &FaceRecord,
    second: &FaceRecord,
    tolerance: f64,
    lanes: MergeLanes<'_>,
) -> Result<Option<CylinderSupport>, KernelRefusal> {
    let debug = brep_geometry::env_read::var("BREP_DEBUG_MERGE").is_ok();
    let Some(support_a) = ruled_cylinder_support(first, tolerance, lanes.cones, false)? else {
        if debug {
            eprintln!(
                "merge {}x{}: first not a ruled cylinder",
                first.id, second.id
            );
        }
        return Ok(None);
    };
    let Some(support_b) = ruled_cylinder_support(second, tolerance, lanes.cones, false)? else {
        if debug {
            eprintln!(
                "merge {}x{}: second not a ruled cylinder",
                first.id, second.id
            );
        }
        return Ok(None);
    };
    let scale = 1.0f64
        .max(support_a.origin.length())
        .max(support_b.origin.length())
        .max(support_a.radius);
    let band = (tolerance * 100.0).max(1e-7 * scale);
    // Both radii read at A's origin and one radius-length further along A's
    // axis: equal for two cylinders of one radius, and for two patches of
    // one cone (whose slopes agree once B's axis is turned to A's).
    let radius_mismatch = {
        let station = support_a.radius.max(1.0);
        let b_axial = |axial_on_a: f64| {
            support_a
                .origin
                .add(support_a.axis.scale(axial_on_a))
                .sub(support_b.origin)
                .dot(support_b.axis)
        };
        (support_a.radius - support_b.radius_at(b_axial(0.0)))
            .abs()
            .max((support_a.radius_at(station) - support_b.radius_at(b_axial(station))).abs())
    };
    if support_a.axis.dot(support_b.axis).abs() < 1.0 - 1e-7
        || radius_mismatch > band
        || support_a.outward_radial_sign != support_b.outward_radial_sign
    {
        if debug {
            eprintln!(
                "merge {}x{}: axis/radius/sign mismatch dot={} dr={} signs=({},{})",
                first.id,
                second.id,
                support_a.axis.dot(support_b.axis),
                radius_mismatch,
                support_a.outward_radial_sign,
                support_b.outward_radial_sign
            );
        }
        return Ok(None);
    }
    let offset = support_b.origin.sub(support_a.origin);
    let perpendicular = offset.sub(support_a.axis.scale(offset.dot(support_a.axis)));
    if perpendicular.length() > band {
        if debug {
            eprintln!(
                "merge {}x{}: axes offset {}",
                first.id,
                second.id,
                perpendicular.length()
            );
        }
        return Ok(None);
    }
    if debug {
        eprintln!(
            "merge {}x{}: MATCH r={} axis=({:.4},{:.4},{:.4})",
            first.id,
            second.id,
            support_a.radius,
            support_a.axis.x,
            support_a.axis.y,
            support_a.axis.z
        );
    }
    Ok(Some(support_a))
}

struct ExtrusionSupport {
    /// Profile iso curve at the sweep start, in its actual 3D position.
    base: NurbsCurve,
    /// Unit sweep direction (from column 0 toward the last column).
    direction: Vec3,
    /// Axial interval the patch occupies along `direction`.
    interval: [f64; 2],
}

/// Detect a linear sweep of an arbitrary profile curve: one parameter
/// direction is degree 1 with every profile control translated by the SAME
/// vector (weights unchanged), and the profile lies in a plane perpendicular
/// to the sweep. This is exact at the control-point level, so it also merges
/// swept faces whose profile is only approximately circular.
fn ruled_extrusion_support(
    face: &FaceRecord,
    tolerance: f64,
) -> Result<Option<ExtrusionSupport>, KernelRefusal> {
    let surface = &face.surface;
    // Planar faces are the coplanar path's business; a plane recognized as
    // an "extrusion of a line" here could merge across a knife edge.
    if planar_support(face, tolerance)?.is_some() {
        return Ok(None);
    }
    let profile_first = if surface.degree_v == 1 && surface.degree_u >= 1 {
        true
    } else if surface.degree_u == 1 && surface.degree_v >= 1 {
        false
    } else {
        return Ok(None);
    };
    let (profile_count, linear_count) = if profile_first {
        (
            surface.control_points.len(),
            surface.control_points[0].len(),
        )
    } else {
        (
            surface.control_points[0].len(),
            surface.control_points.len(),
        )
    };
    if linear_count < 2 {
        return Ok(None);
    }
    let control = |profile_index: usize, linear_index: usize| -> Vec4 {
        if profile_first {
            surface.control_points[profile_index][linear_index]
        } else {
            surface.control_points[linear_index][profile_index]
        }
    };
    let scale = surface
        .control_points
        .iter()
        .flatten()
        .map(|point| point.point().map(|p| p.length()).unwrap_or(0.0))
        .fold(1.0f64, f64::max);
    let band = (tolerance * 100.0).max(1e-7 * scale);
    let mut translation: Option<Vec3> = None;
    for profile_index in 0..profile_count {
        let first = control(profile_index, 0);
        let last = control(profile_index, linear_count - 1);
        if (first.w - last.w).abs() > 1e-9 * first.w.abs().max(1.0) {
            return Ok(None);
        }
        let step = last
            .point()
            .or_refuse(KernelStage::Sew, "point")?
            .sub(first.point().or_refuse(KernelStage::Sew, "point")?);
        if let Some(reference) = translation {
            if step.sub(reference).length() > band {
                return Ok(None);
            }
        } else {
            translation = Some(step);
        }
        let start = first.point().or_refuse(KernelStage::Sew, "point")?;
        for linear_index in 1..linear_count - 1 {
            let middle = control(profile_index, linear_index);
            if (middle.w - first.w).abs() > 1e-9 * first.w.abs().max(1.0) {
                return Ok(None);
            }
            let offset = middle
                .point()
                .or_refuse(KernelStage::Sew, "point")?
                .sub(start);
            let along = offset.dot(step) / step.dot(step).max(1e-30);
            if offset.sub(step.scale(along)).length() > band
                || !(-1e-9..=1.0 + 1e-9).contains(&along)
            {
                return Ok(None);
            }
        }
    }
    let translation = translation.ok_or_else(|| {
        KernelRefusal::internal(
            KernelStage::Sew,
            "face_merge",
            "extrusion support: empty net",
        )
    })?;
    if translation.length() <= band {
        return Ok(None);
    }
    let direction = translation
        .normalized()
        .or_refuse(KernelStage::Sew, "normalized")?;
    let base_controls = (0..profile_count).map(|index| control(index, 0)).collect();
    let base_knots = if profile_first {
        surface.knots_u.clone()
    } else {
        surface.knots_v.clone()
    };
    let base_degree = if profile_first {
        surface.degree_u
    } else {
        surface.degree_v
    };
    let base = NurbsCurve::new(base_degree, base_knots, base_controls)
        .or_refuse(KernelStage::Sew, "new")?;
    let [t0, t1] = base.domain().or_refuse(KernelStage::Sew, "domain")?;
    let mut axial = [f64::INFINITY, f64::NEG_INFINITY];
    for index in 0..=8 {
        let z = base
            .evaluate(t0 + (t1 - t0) * index as f64 / 8.0)
            .or_refuse(KernelStage::Sew, "evaluate")?
            .dot(direction);
        axial[0] = axial[0].min(z);
        axial[1] = axial[1].max(z);
    }
    if axial[1] - axial[0] > band {
        // Slanted profiles sweep skewed slabs whose axial union is not an
        // interval; keep the merge to perpendicular profiles.
        return Ok(None);
    }
    let start = (axial[0] + axial[1]) / 2.0;
    Ok(Some(ExtrusionSupport {
        base,
        direction,
        interval: [start, start + translation.length()],
    }))
}

fn perpendicular_profile(curve: &NurbsCurve, direction: Vec3) -> Result<NurbsCurve, KernelRefusal> {
    let controls = curve
        .control_points
        .iter()
        .map(|control| {
            let point = control.point().or_refuse(KernelStage::Sew, "point")?;
            Ok(Vec4::from_point(
                point.sub(direction.scale(point.dot(direction))),
                control.w,
            ))
        })
        .collect::<Result<Vec<_>, KernelRefusal>>()?;
    NurbsCurve::new(curve.degree, curve.knots.clone(), controls)
        .or_refuse(KernelStage::Sew, "NurbsCurve::new")
}

fn curves_coincide(
    first: &NurbsCurve,
    second: &NurbsCurve,
    band: f64,
) -> Result<bool, KernelRefusal> {
    for (from, to) in [(first, second), (second, first)] {
        let [t0, t1] = from.domain().or_refuse(KernelStage::Sew, "domain")?;
        for index in 0..=8 {
            let point = from
                .evaluate(t0 + (t1 - t0) * index as f64 / 8.0)
                .or_refuse(KernelStage::Sew, "evaluate")?;
            let projection = match crate::project_point_to_curve(to, point) {
                Ok(projection) => projection,
                Err(_) => return Ok(false),
            };
            if projection.distance > band {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// Matching linear sweeps: parallel directions, identical perpendicular
/// profile, adjacent (or touching) axial intervals.
fn coextrusion_pair(
    older: &FaceRecord,
    newer: &FaceRecord,
    tolerance: f64,
) -> Result<Option<(ExtrusionSupport, [f64; 2])>, KernelRefusal> {
    let debug = brep_geometry::env_read::var("BREP_DEBUG_MERGE").is_ok();
    let Some(support_a) = ruled_extrusion_support(older, tolerance)? else {
        return Ok(None);
    };
    let Some(support_b) = ruled_extrusion_support(newer, tolerance)? else {
        return Ok(None);
    };
    let alignment = support_a.direction.dot(support_b.direction);
    if alignment.abs() < 1.0 - 1e-9 {
        if debug {
            eprintln!(
                "coextrusion {}x{}: directions differ (dot {alignment})",
                older.id, newer.id
            );
        }
        return Ok(None);
    }
    let scale = 1.0f64
        .max(support_a.interval[1].abs())
        .max(support_b.interval[1].abs());
    let band = (tolerance * 100.0).max(1e-7 * scale);
    let profile_a = perpendicular_profile(&support_a.base, support_a.direction)?;
    let profile_b = perpendicular_profile(&support_b.base, support_a.direction)?;
    if !curves_coincide(&profile_a, &profile_b, band)? {
        if debug {
            eprintln!("coextrusion {}x{}: profiles differ", older.id, newer.id);
        }
        return Ok(None);
    }
    // Express B's interval along A's direction regardless of B's own sweep
    // orientation: anti-parallel sweeps negate the axial coordinate.
    let interval_b = if alignment < 0.0 {
        [-support_b.interval[1], -support_b.interval[0]]
    } else {
        support_b.interval
    };
    if interval_b[0] > support_a.interval[1] + band || support_a.interval[0] > interval_b[1] + band
    {
        if debug {
            eprintln!(
                "coextrusion {}x{}: axial gap {:?} vs {:?}",
                older.id, newer.id, support_a.interval, interval_b
            );
        }
        return Ok(None);
    }
    let certified_on = crate::switch!("BREP_COEXTRUSION_CERTIFIED_APART", true);
    let certified_check = crate::switch!("BREP_COEXTRUSION_CERTIFIED_APART_CHECK", false);
    if (certified_on || certified_check) && profile_a.degree > 1 && profile_b.degree > 1 {
        // A finite complete profile-crossing cover excludes a shared arc.
        // The sampling band can call two shallowly crossing profiles equal;
        // merging them would replace distinct wall patches by one carrier.
        let crossings = match (older.surface.linear_extrusion(), newer.surface.linear_extrusion()) {
            (Some(a), Some(b)) => crate::analytic_surface::certified_parallel_extrusion_sections(a, b, tolerance),
            _ => None,
        };
        if let Some(crossings) = crossings {
            if certified_check {
                eprintln!("COEXTRUSION_CERTIFIED_APART faces={}x{} crossings={} applied={certified_on}",
                    older.id, newer.id, crossings.len());
            }
            if certified_on { return Ok(None); }
        }
    }
    let union = [
        support_a.interval[0].min(interval_b[0]),
        support_a.interval[1].max(interval_b[1]),
    ];
    Ok(Some((support_a, union)))
}

fn trimmed_curve(curve: &NurbsCurve, t0: f64, t1: f64) -> Result<NurbsCurve, KernelRefusal> {
    crate::curve_helpers::trimmed_curve(curve, t0, t1, "face_merge trimmed")
}

/// The axial extent of `curve` about `support`'s axis, read off its control
/// polygon: the axial coordinate is an affine functional of position and
/// the weights are positive, so the curve's own extent lies inside its
/// control points'. Nine samples per edge missed a sphere-cut rim's peak by
/// 0.14 (BadBoolean, master's gate of 2026-10-13); the carrier built that
/// short had the projector fold the rim onto its top boundary, and the body
/// read 0.14 low in volume with the validator none the wiser.
fn axial_hull(curve: &NurbsCurve, support: &CylinderSupport) -> [f64; 2] {
    let origin_axial = support.origin.dot(support.axis);
    let mut range = [f64::INFINITY, f64::NEG_INFINITY];
    for point in &curve.control_points {
        let axial = Vec3::new(point.x / point.w, point.y / point.w, point.z / point.w)
            .dot(support.axis)
            - origin_axial;
        range[0] = range[0].min(axial);
        range[1] = range[1].max(axial);
    }
    range
}

/// An affine plane chart, proven from its complete bilinear control net.
/// Rational or warped charts need the general projection path instead.
struct AffinePlaneChart {
    origin: Vec3,
    du: Vec3,
    dv: Vec3,
    u0: f64,
    v0: f64,
}

fn affine_plane_chart(surface: &NurbsSurface) -> Option<AffinePlaneChart> {
    if surface.degree_u != 1 || surface.degree_v != 1
        || surface.control_points.len() != 2
        || surface.control_points.iter().any(|row| row.len() != 2)
        || surface.knots_u.len() != 4 || surface.knots_v.len() != 4
    { return None; }
    let ku = &surface.knots_u;
    let kv = &surface.knots_v;
    if ku[0] != ku[1] || ku[2] != ku[3] || kv[0] != kv[1] || kv[2] != kv[3]
        || ku[2] <= ku[1] || kv[2] <= kv[1]
    { return None; }
    let weight = surface.control_points[0][0].w;
    if !weight.is_finite() || weight.abs() <= 1e-300
        || surface.control_points.iter().flatten().any(|point| point.w != weight)
    { return None; }
    let p00 = surface.control_points[0][0].point().ok()?;
    let p10 = surface.control_points[1][0].point().ok()?;
    let p01 = surface.control_points[0][1].point().ok()?;
    let p11 = surface.control_points[1][1].point().ok()?;
    let u = p10.sub(p00);
    let v = p01.sub(p00);
    let scale = u.length().max(v.length()).max(1.0);
    if p11.sub(p10).sub(v).length() > 1e-12 * scale { return None; }
    let du = u.scale(1.0 / (ku[2] - ku[1]));
    let dv = v.scale(1.0 / (kv[2] - kv[1]));
    let determinant = du.dot(du) * dv.dot(dv) - du.dot(dv).powi(2);
    if !determinant.is_finite() || determinant <= 1e-12 * du.dot(du) * dv.dot(dv) {
        return None;
    }
    Some(AffinePlaneChart { origin: p00, du, dv, u0: ku[1], v0: kv[1] })
}

/// Transfer the existing trimmed locus, rather than replacing it with the
/// shared edge's potentially displaced fitted curve. Affine reparameterization
/// preserves every rational weight, knot and degree, including controls outside
/// the surface's finite patch.
pub fn transfer_affine_planar_pcurve(
    source: &NurbsSurface,
    target: &NurbsSurface,
    curve: &NurbsCurve,
    tolerance: f64,
) -> Option<NurbsCurve> {
    let source = affine_plane_chart(source)?;
    let target = affine_plane_chart(target)?;
    let uu = target.du.dot(target.du);
    let uv = target.du.dot(target.dv);
    let vv = target.dv.dot(target.dv);
    let determinant = uu * vv - uv * uv;
    let mut transferred = curve.clone();
    for control in &mut transferred.control_points {
        if !control.w.is_finite() || control.w.abs() <= 1e-300 { return None; }
        let point = source.origin
            .add(source.du.scale(control.x / control.w - source.u0))
            .add(source.dv.scale(control.y / control.w - source.v0));
        let relative = point.sub(target.origin);
        let a = relative.dot(target.du);
        let b = relative.dot(target.dv);
        let u = (a * vv - b * uv) / determinant;
        let v = (b * uu - a * uv) / determinant;
        let reconstructed = target.origin.add(target.du.scale(u)).add(target.dv.scale(v));
        if !u.is_finite() || !v.is_finite()
            || reconstructed.sub(point).length() > tolerance.max(1e-12)
        { return None; }
        control.x = (target.u0 + u) * control.w;
        control.y = (target.v0 + v) * control.w;
        control.z = 0.0;
    }
    Some(transferred)
}

fn transfer_planar_loops(
    target: &NurbsSurface,
    loops: &[LoopRecord],
    older: &FaceRecord,
    newer: &FaceRecord,
    tolerance: f64,
) -> Option<Vec<LoopRecord>> {
    let mut transferred = loops.to_vec();
    for loop_record in &mut transferred {
        for coedge in &mut loop_record.coedges {
            let source = [older, newer].into_iter().find(|face| {
                face.loops.iter().flat_map(|lp| &lp.coedges)
                    .any(|original| original.id == coedge.id && original.edge_id == coedge.edge_id)
            })?;
            coedge.pcurve = transfer_affine_planar_pcurve(
                &source.surface, target, &coedge.pcurve, tolerance,
            )?;
        }
    }
    Some(transferred)
}

fn reproject_loops(
    surface: &NurbsSurface,
    loops: Vec<LoopRecord>,
    edges: &HashMap<u64, &EdgeRecord>,
) -> Result<Vec<LoopRecord>, KernelRefusal> {
    let mut projected_loops = Vec::new();
    for loop_record in loops {
        // The loop keeps its id: the body's ids are already unique, and a
        // fresh `index + 1` repeats another face's loop (a recarried cone
        // apex face took loop id 1, which the topology arena refuses).
        let id = loop_record.id;
        let mut projected = Vec::new();
        for mut coedge in loop_record.coedges {
            let edge = edges[&coedge.edge_id];
            let mut curve = trimmed_curve(&edge.curve, edge.t0, edge.t1)?;
            if !coedge.forward {
                curve = curve.reversed().or_refuse(KernelStage::Sew, "reversed")?;
            }
            coedge.pcurve = build_pcurve_on_surface(surface, &curve)
                .or_refuse(KernelStage::Sew, "build_pcurve_on_surface")?;
            projected.push(coedge);
        }
        projected_loops.push(LoopRecord { id, coedges: projected });
    }
    Ok(projected_loops)
}

/// Put the one degenerate `apex` coedge back into the loop that passes through
/// its vertex: a parameter line at the pole from the arriving trim's longitude
/// to the leaving trim's. Each trim's pole end takes the longitude of its next
/// control point, since projection cannot read a longitude at the pole. False
/// when no single loop passes through the apex.
fn stitch_cone_apex(
    surface: &NurbsSurface,
    loops: &mut [LoopRecord],
    apex: &CoedgeRecord,
    edges: &HashMap<u64, &EdgeRecord>,
) -> Result<bool, KernelRefusal> {
    let vertex = edges[&apex.edge_id].start_vertex_id;
    let mut sites = Vec::new();
    for (loop_index, loop_record) in loops.iter().enumerate() {
        for (index, coedge) in loop_record.coedges.iter().enumerate() {
            let next = &loop_record.coedges[(index + 1) % loop_record.coedges.len()];
            if traversal_vertices(edges[&coedge.edge_id], coedge).1 == vertex
                && traversal_vertices(edges[&next.edge_id], next).0 == vertex
            {
                sites.push((loop_index, index));
            }
        }
    }
    let [(loop_index, index)] = sites[..] else {
        return Ok(false);
    };
    let coedges = &mut loops[loop_index].coedges;
    let next_index = (index + 1) % coedges.len();
    let (u_domain, _) = surface_domains(surface)?;
    let [_, t1] = coedges[index].pcurve.domain().or_refuse(KernelStage::Sew, "domain")?;
    let pole = coedges[index].pcurve.evaluate(t1).or_refuse(KernelStage::Sew, "evaluate")?;
    let apex_point = surface.evaluate(pole.x, pole.y).or_refuse(KernelStage::Sew, "evaluate")?;
    let across = surface
        .evaluate((u_domain[0] + u_domain[1]) / 2.0, pole.y)
        .or_refuse(KernelStage::Sew, "evaluate")?;
    let angle_is_u = across.sub(apex_point).length() <= 1e-7 * (1.0 + apex_point.length());
    let snapped = |pcurve: &mut NurbsCurve, at_end: bool| -> Result<Vec3, KernelRefusal> {
        let count = pcurve.control_points.len();
        if count < 2 {
            return Err(KernelRefusal::internal(KernelStage::Sew, "face_merge", "cone apex: trim has one control point"));
        }
        let (slot, inner) = if at_end { (count - 1, count - 2) } else { (0, 1) };
        let from = pcurve.control_points[inner].point().or_refuse(KernelStage::Sew, "point")?;
        let weight = pcurve.control_points[slot].w;
        let mut point = pcurve.control_points[slot].point().or_refuse(KernelStage::Sew, "point")?;
        if angle_is_u {
            point.x = from.x;
        } else {
            point.y = from.y;
        }
        pcurve.control_points[slot] = Vec4::from_point(point, weight);
        Ok(point)
    };
    let arriving = snapped(&mut coedges[index].pcurve, true)?;
    let leaving = snapped(&mut coedges[next_index].pcurve, false)?;
    let mut bridge = apex.clone();
    bridge.pcurve = make_line(arriving, leaving).or_refuse(KernelStage::Sew, "healing.face_merge")?;
    coedges.insert(index + 1, bridge);
    Ok(true)
}

fn traversal_vertices(edge: &EdgeRecord, coedge: &CoedgeRecord) -> (u64, u64) {
    if coedge.forward {
        (edge.start_vertex_id, edge.end_vertex_id)
    } else {
        (edge.end_vertex_id, edge.start_vertex_id)
    }
}

/// The parameter space every leftover coedge's pcurve lives in, when the merged
/// faces share ONE carrier. Only then can a merge read a loop's parameter-space
/// continuity; a reprojecting lane walks before its pcurves share a space.
pub struct SharedParameterSpace<'a> {
    pub surface: &'a NurbsSurface,
    /// The radius that made two fitted endpoints one vertex.
    pub weld: f64,
}

impl SharedParameterSpace<'_> {
    fn coincide(&self, first: Vec3, second: Vec3) -> bool {
        let band = crate::classification::surface_uv_band(self.surface, first.x, first.y, self.weld);
        (first.x - second.x).abs() <= band && (first.y - second.y).abs() <= band
    }
}

pub fn shared_trim_certificate_enabled() -> bool {
    switch!(live "BREP_FACE_MERGE_TRIM_CERT", true)
}

/// `BREP_FACE_MERGE_RESEAM` (default on, `0` off): after a feature's boolean,
/// two pieces of ONE cylinder or frustum carrier whose only shared edge is
/// the carrier's own seam (their union is a partial turn that straddles the
/// seam, so in the carrier's chart it is two regions a period apart) are
/// joined on a revolution carrier seamed in the union's angular gap
/// ([`rejoin_seam_split_pairs`]). The boolean keeps its body as it was when a
/// later feature names something the join would change (see the boolean's
/// `seam_rejoin_later_references`). A cone with an apex, a sphere and a
/// torus are not read here. Off by default: a later offset shell of a joined
/// wall under a rim fillet closes on fewer turns of the cylinder than it
/// does on the split wall (the offset shell's own sensitivity to where the
/// rim blend's carrier starts; it already fails some turns of the split one).
pub fn seam_reseam_enabled() -> bool {
    switch!(live "BREP_FACE_MERGE_RESEAM", true)
}

/// Prove closure of the complete boundary isocurves. Clamping makes these
/// the first/last control rows; their common positive rational basis bounds
/// the entire difference by the largest paired control-point displacement.
fn closed_control_boundary(surface: &NurbsSurface, along_u: bool, weld: f64) -> bool {
    let (degree, knots, lo, hi) = if along_u {
        let Ok([lo,hi]) = surface.domain_u() else { return false; };
        (surface.degree_u, &surface.knots_u, lo, hi)
    } else {
        let Ok([lo,hi]) = surface.domain_v() else { return false; };
        (surface.degree_v, &surface.knots_v, lo, hi)
    };
    if knots.len() < 2*(degree+1)
        || !knots[..=degree].iter().all(|k| *k == lo)
        || !knots[knots.len()-degree-1..].iter().all(|k| *k == hi)
    { return false; }
    let agree = |a: Vec4, b: Vec4| {
        if a.w <= 0.0 || !a.w.is_finite() || a.w != b.w { return false; }
        let (Ok(a), Ok(b)) = (a.point(), b.point()) else { return false; };
        a.sub(b).length() <= weld
    };
    if along_u {
        let (Some(first), Some(last)) = (surface.control_points.first(), surface.control_points.last()) else { return false; };
        first.len() == last.len() && first.iter().zip(last).all(|(a,b)| agree(*a,*b))
    } else {
        surface.control_points.iter().all(|row| match (row.first(), row.last()) {
            (Some(a), Some(b)) => agree(*a,*b),
            _ => false,
        })
    }
}

/// Linear pcurves on affine boundary isocurves compose to polylines.
/// Matched positive-weight polygon controls therefore bound the COMPLETE
/// paired images by their largest 3D displacement, even when the other UV
/// coordinate differs by roundoff. No UV band or station sample is used.
fn affine_boundary_trim_pair(
    surface: &NurbsSurface,
    along_u: bool,
    first_at_low: bool,
    first: &NurbsCurve,
    reverse: &NurbsCurve,
    weld: f64,
) -> bool {
    let (degree, knots, bounds) = if along_u {
        (surface.degree_v, &surface.knots_v, surface.domain_v())
    } else {
        (surface.degree_u, &surface.knots_u, surface.domain_u())
    };
    let Ok([lo,hi]) = bounds else { return false; };
    if degree != 1 || knots.as_slice() != [lo,lo,hi,hi] || hi <= lo { return false; }
    let ends = if along_u {
        let (Some(a),Some(b)) = (surface.control_points.first(),surface.control_points.last()) else { return false; };
        if a.len()!=2 || b.len()!=2 { return false; }
        [a[0],a[1],b[0],b[1]]
    } else {
        if surface.control_points.len()!=2 { return false; }
        let (a,b) = (&surface.control_points[0],&surface.control_points[1]);
        let (Some(a0),Some(a1),Some(b0),Some(b1)) = (a.first(),a.last(),b.first(),b.last()) else { return false; };
        [*a0,*b0,*a1,*b1]
    };
    if ends[0].w<=0.0 || ends[0].w!=ends[1].w || ends[2].w<=0.0 || ends[2].w!=ends[3].w {
        return false;
    }
    let (Ok(a0),Ok(a1),Ok(b0),Ok(b1)) = (ends[0].point(),ends[1].point(),ends[2].point(),ends[3].point()) else { return false; };
    let (a0,a1,b0,b1) = if first_at_low { (a0,a1,b0,b1) } else { (b0,b1,a0,a1) };
    let image = |p: &Vec4, a: Vec3, b: Vec3| {
        let t = if along_u { p.y/p.w } else { p.x/p.w };
        a.add(b.sub(a).scale((t-lo)/(hi-lo)))
    };
    first.control_points.iter().zip(&reverse.control_points).all(|(a,b)| {
        let distance = image(a,a0,a1).sub(image(b,b0,b1)).length();
        distance.is_finite() && distance <= weld
    })
}

/// Prove that a retained shared pair is a periodic seam over its whole
/// trim. Positive common rational bases match the other parameter, or
/// affine boundary images bound matched linear polygons. Every periodic
/// coordinate control lies on opposite closed domain sides.
/// This qualifies retention after the existing coincidence check fails. It
/// does not change cancellation policy or widen a UV band. Work is linear
/// in the existing control arrays, with no sampling or refinement search.
pub fn periodic_shared_trim(
    space: &SharedParameterSpace,
    first: &CoedgeRecord,
    second: &CoedgeRecord,
) -> bool {
    if first.forward == second.forward { return false; }
    let Ok(reverse) = second.pcurve.reversed() else { return false; };
    let curve = &first.pcurve;
    if curve.degree != reverse.degree || curve.control_points.len() != reverse.control_points.len()
        || curve.control_points.is_empty()
    { return false; }
    let polygon = |c: &NurbsCurve| {
        c.degree == 1 && c.knots.len() == c.control_points.len()+2
            && c.knots[0] == c.knots[1]
            && c.knots[c.knots.len()-1] == c.knots[c.knots.len()-2]
            && c.knots[1..c.knots.len()-1].windows(2).all(|k| k[1] > k[0])
    };
    let polygon = polygon(curve) && polygon(&reverse);
    if (!polygon && curve.knots != reverse.knots)
        || !curve.control_points.iter().zip(&reverse.control_points).all(|(a,b)| {
            [a,b].iter().all(|p| p.w > 0.0 && p.w.is_finite()
                && (p.x/p.w).is_finite() && (p.y/p.w).is_finite())
                && (polygon || a.w == b.w)
        })
    { return false; }
    let coordinate = |p: &Vec4, u: bool| if u { p.x/p.w } else { p.y/p.w };
    let same_coordinate = |u: bool| curve.control_points.iter().zip(&reverse.control_points)
        .all(|(a,b)| if polygon { coordinate(a,u) == coordinate(b,u) }
            else if u { a.x == b.x } else { a.y == b.y });
    for u in [true,false] {
        let bounds = if u { space.surface.domain_u() } else { space.surface.domain_v() };
        let Ok([lo,hi]) = bounds else { continue; };
        let other_bounds = if u { space.surface.domain_v() } else { space.surface.domain_u() };
        let Ok([other_lo,other_hi]) = other_bounds else { continue; };
        // The closed-boundary control bound applies on its active domain.
        // Positive pcurve hulls must stay inside it; extrapolated traces
        // need a different proof and keep their existing face partition.
        if !curve.control_points.iter().chain(&reverse.control_points)
            .all(|p| coordinate(p,!u) >= other_lo && coordinate(p,!u) <= other_hi)
        { continue; }
        let opposite = [(lo,hi),(hi,lo)].iter().any(|(a,b)|
            curve.control_points.iter().all(|p| coordinate(p,u) == *a)
                && reverse.control_points.iter().all(|p| coordinate(p,u) == *b));
        if opposite && closed_control_boundary(space.surface, u, space.weld)
            && (same_coordinate(!u) || (polygon && affine_boundary_trim_pair(
                space.surface, u, coordinate(&curve.control_points[0],u)==lo,
                curve, &reverse, space.weld)))
        {
            return true;
        }
    }
    false
}

/// A coedge's pcurve at its start, middle and end. The pcurve runs in the
/// coedge's own direction, so its domain start is where the traversal starts.
fn pcurve_stations(coedge: &CoedgeRecord) -> Option<[Vec3; 3]> {
    let [t0, t1] = coedge.pcurve.domain().ok()?;
    Some([
        coedge.pcurve.evaluate(t0).ok()?,
        coedge.pcurve.evaluate((t0 + t1) / 2.0).ok()?,
        coedge.pcurve.evaluate(t1).ok()?,
    ])
}

/// SLIT DISSOLUTION. An edge whose two leftover uses run along the SAME
/// parameter-space segment, one each way, separates nothing: its ring on the
/// other side was the shared edge the merge just cancelled (a flanged hole's
/// annulus, slit to the ring it bridged to). Kept, the walk can only return
/// along it and close a loop of zero area. Two uses a PERIOD apart are a seam
/// the region wraps across, and stay.
fn dissolve_slits(
    remaining: &mut Vec<CoedgeRecord>,
    edges: &HashMap<u64, &EdgeRecord>,
    space: &SharedParameterSpace,
) {
    let mut uses = HashMap::<u64, Vec<usize>>::default();
    for (index, coedge) in remaining.iter().enumerate() {
        uses.entry(coedge.edge_id).or_default().push(index);
    }
    let slits = uses
        .iter()
        .filter(|(edge_id, indices)| {
            if indices.len() != 2 || edges[*edge_id].degenerate {
                return false;
            }
            let (first, second) = (&remaining[indices[0]], &remaining[indices[1]]);
            if first.forward == second.forward {
                return false;
            }
            let (Some(first), Some(second)) = (pcurve_stations(first), pcurve_stations(second)) else {
                return false;
            };
            space.coincide(first[0], second[2])
                && space.coincide(first[1], second[1])
                && space.coincide(first[2], second[0])
        })
        .map(|(edge_id, _)| *edge_id)
        .collect::<HashSet<_>>();
    remaining.retain(|coedge| !slits.contains(&coedge.edge_id));
}

/// Stitch a merged face's leftover coedges into loops, or `None` when the
/// stitching is not determined.
///
/// A loop can pass one VERTEX twice — a bridge's foot on the ring it joins —
/// so reaching the start vertex does not by itself close the loop, and a vertex
/// with several unused coedges leaving it does not name the next one. There the
/// walk follows the loop's PARAMETER-SPACE continuity when the coedges share a
/// carrier (`space`): the successor starts where the current pcurve ends, and a
/// seam's two images of one vertex a period apart are two different places.
/// Without a shared space, or with no single successor, the merge is refused
/// and the faces stay as they were assembled.
fn walk_cycles(
    mut remaining: Vec<CoedgeRecord>,
    edges: &HashMap<u64, &EdgeRecord>,
    space: Option<&SharedParameterSpace>,
) -> Option<Vec<LoopRecord>> {
    let maximum_cycle_length = remaining.len();
    let mut loops = Vec::new();
    while !remaining.is_empty() {
        let first = remaining.remove(0);
        let (start, mut end) = traversal_vertices(edges[&first.edge_id], &first);
        let mut cycle = vec![first];
        loop {
            let leaving = remaining
                .iter()
                .enumerate()
                .filter_map(|(index, coedge)| {
                    (traversal_vertices(edges[&coedge.edge_id], coedge).0 == end).then_some(index)
                })
                .collect::<Vec<_>>();
            let closes = end == start;
            let successor = match (leaving.as_slice(), closes) {
                ([], true) => None,
                ([only], false) => Some(*only),
                ([], false) => return None,
                _ => {
                    let space = space?;
                    let here = pcurve_stations(cycle.last()?)?[2];
                    let closing = closes && space.coincide(here, pcurve_stations(&cycle[0])?[0]);
                    let mut continuing = Vec::new();
                    for index in leaving {
                        if space.coincide(here, pcurve_stations(&remaining[index])?[0]) {
                            continuing.push(index);
                        }
                    }
                    match (continuing.as_slice(), closing) {
                        ([], true) => None,
                        ([only], false) => Some(*only),
                        _ => return None,
                    }
                }
            };
            let Some(index) = successor else {
                break;
            };
            let next = remaining.remove(index);
            end = traversal_vertices(edges[&next.edge_id], &next).1;
            cycle.push(next);
            if cycle.len() > maximum_cycle_length {
                return None;
            }
        }
        // A cycle that traverses every one of its edges both ways encloses
        // nothing, however its parameter-space image reads.
        let mut counts = HashMap::<u64, usize>::default();
        for coedge in &cycle {
            *counts.entry(coedge.edge_id).or_default() += 1;
        }
        if counts.values().all(|count| *count == 2) {
            return None;
        }
        loops.push(LoopRecord {
            id: loops.len() as u64 + 1,
            coedges: cycle,
        });
    }
    Some(loops)
}

/// Whether two faces ride ONE carrier — the same geometric surface, oriented
/// the same way out of the material — by any of the four readings this module
/// merges on: bit-identical patches, coplanar planes with the same outward
/// normal, cosurface cylinder patches, and coextruded profiles.
///
/// `pub` because the direct-edit rejoin asks the same question for the
/// same reason: a survivor face on the far side of a deleted band can only
/// take the near side's loops when the two are one carrier. It asks GEOMETRIC
/// cosurface rather than [`same_surface`] alone, because a mirrored twin is
/// the same surface reparametrized — reflected control points, flipped
/// `same_sense` — and bit-identity reads that as two.
pub fn faces_are_cosurface(
    first: &FaceRecord,
    second: &FaceRecord,
    tolerance: f64,
) -> Result<bool, KernelRefusal> {
    if first.same_sense == second.same_sense
        && same_surface(&first.surface, &second.surface, tolerance)
    {
        return Ok(true);
    }
    if coplanar_with_same_outward_normal(first, second, tolerance)? {
        return Ok(true);
    }
    if cosurface_cylinder_pair(first, second, tolerance, MergeLanes::default())?.is_some() {
        return Ok(true);
    }
    Ok(coextrusion_pair(first, second, tolerance)?.is_some())
}

/// Degree-one clamped trims follow their control polygon regardless of knot
/// spacing. For higher degrees, equal positive rational bases make the
/// difference of the two affine images a convex combination of control-point
/// differences. Bound the whole
/// shared trim, rather than relying on cancellation of its area integral.
fn opposed_planar_trims_agree(
    older: &FaceRecord,
    first: &CoedgeRecord,
    newer: &FaceRecord,
    second: &CoedgeRecord,
    tolerance: f64,
) -> bool {
    let Ok(reverse) = second.pcurve.reversed() else {
        return false;
    };
    let curve = &first.pcurve;
    if curve.degree != reverse.degree || curve.control_points.len() != reverse.control_points.len()
    {
        return false;
    }
    let linear_polygon = |c: &NurbsCurve| {
        c.degree == 1
            && c.knots.len() == c.control_points.len() + 2
            && c.knots[0] == c.knots[1]
            && c.knots[c.knots.len() - 1] == c.knots[c.knots.len() - 2]
            && c.knots[1..c.knots.len() - 1]
                .windows(2)
                .all(|k| k[1] > k[0])
    };
    let polygon = linear_polygon(curve) && linear_polygon(&reverse);
    if !polygon && curve.knots != reverse.knots {
        return false;
    }
    curve
        .control_points
        .iter()
        .zip(&reverse.control_points)
        .all(|(a, b)| {
            if !a.w.is_finite()
                || !b.w.is_finite()
                || a.w <= 0.0
                || b.w <= 0.0
                || (!polygon && a.w != b.w)
            {
                return false;
            }
            let (Ok(a), Ok(b)) = (a.point(), b.point()) else {
                return false;
            };
            let (Ok(a), Ok(b)) = (
                older.surface.evaluate_extended(a.x, a.y),
                newer.surface.evaluate_extended(b.x, b.y),
            ) else {
                return false;
            };
            a.sub(b).length() <= tolerance
        })
}

/// Like [`decline!`], but leaves a labelled lane instead of the whole pair
/// merge, so a later lane can read the same pair again.
macro_rules! fall_through {
    ($older:expr, $newer:expr, $label:lifetime) => {{
        if brep_geometry::env_read::var("BREP_DEBUG_MERGE").is_ok() {
            eprintln!(
                "merge {}x{}: lane left at face_merge.rs:{}",
                $older.id,
                $newer.id,
                line!()
            );
        }
        break $label;
    }};
}

/// Trace a declined pair merge under `BREP_DEBUG_MERGE` with the source line
/// that declined it, then return `Ok(None)`. A pair whose carriers MATCH can
/// still be declined a dozen lines later (shared-edge census, cycle walk,
/// area check); without the line the trace reads "MATCH" and then nothing,
/// which is how the E13 cosurface report (2026-10-13) hid its cause.
macro_rules! decline {
    ($older:expr, $newer:expr) => {{
        if brep_geometry::env_read::var("BREP_DEBUG_MERGE").is_ok() {
            eprintln!(
                "merge {}x{}: declined at face_merge.rs:{}",
                $older.id,
                $newer.id,
                line!()
            );
        }
        return Ok(None);
    }};
}

pub fn try_merge_pair(
    older: &FaceRecord,
    newer: &FaceRecord,
    edges: &HashMap<u64, &EdgeRecord>,
    tolerance: f64,
    same_carrier_area_tolerance_ratio: f64,
) -> Result<Option<FaceRecord>, KernelRefusal> {
    try_merge_pair_lanes(
        older,
        newer,
        edges,
        tolerance,
        same_carrier_area_tolerance_ratio,
        MergeLanes::default(),
    )
}

/// [`try_merge_pair`] with the opt-in [`MergeLanes`].
pub fn try_merge_pair_lanes(
    older: &FaceRecord,
    newer: &FaceRecord,
    edges: &HashMap<u64, &EdgeRecord>,
    tolerance: f64,
    same_carrier_area_tolerance_ratio: f64,
    lanes: MergeLanes<'_>,
) -> Result<Option<FaceRecord>, KernelRefusal> {
    let mut same_carrier = older.same_sense == newer.same_sense
        && same_surface(&older.surface, &newer.surface, tolerance);
    // Oppositely oriented planar patches can form a folded, zero-thickness
    // overlap along a multi-edge seam. Cancelling that seam preserves the
    // signed region, not the sum of the two unsigned face areas.
    let cancel_planar_fold = older.same_sense != newer.same_sense
        && older.loops.len() == 1
        && newer.loops.len() == 1
        && same_surface(&older.surface, &newer.surface, tolerance)
        && older
            .surface
            .is_affine()
            .or_refuse(KernelStage::Sew, "is_affine")?
        && newer
            .surface
            .is_affine()
            .or_refuse(KernelStage::Sew, "is_affine")?;
    let coplanar_planar =
        !same_carrier && coplanar_with_same_outward_normal(older, newer, tolerance)?;
    let mut cosurface_cylinder = if !same_carrier && !coplanar_planar {
        cosurface_cylinder_pair(older, newer, tolerance, lanes)?
    } else {
        None
    };
    let cosurface_extrusion = if !same_carrier && !coplanar_planar && cosurface_cylinder.is_none() {
        coextrusion_pair(older, newer, tolerance)?
    } else {
        None
    };
    let older_coedges = older
        .loops
        .iter()
        .flat_map(|loop_record| &loop_record.coedges)
        .collect::<Vec<_>>();
    let newer_coedges = newer
        .loops
        .iter()
        .flat_map(|loop_record| &loop_record.coedges)
        .collect::<Vec<_>>();
    let mut space = (same_carrier || cancel_planar_fold).then(|| SharedParameterSpace {
        surface: &older.surface,
        weld: crate::tolerance::assembler_weld(tolerance),
    });
    let mut shared_older = HashSet::default();
    let mut shared_newer = HashSet::default();
    let mut shared_edges = HashSet::default();
    // Same-carrier pairs a period apart that `periodic_shared_trim` proves
    // are the carrier's seam (older coedge, newer coedge, edge), and whether
    // any noncoincident pair went unproved: the re-seam route reads them.
    let mut seam_pairs: Vec<(u64, u64, u64)> = Vec::new();
    let mut unproved_seam = false;
    // Shared edges the merged face keeps, both ways: on ONE carrier, a pair
    // whose two images lie a period apart is the carrier's seam (the
    // dissolve_slits doctrine), and the union wraps across it. Cancelling it
    // tore the seam out of a shelled cylinder's wall against its own strip
    // (the E13 report, 2026-10-13) and the area check declined the pair. A
    // pair that touches ONLY across the seam still declines below: its union
    // is two regions a period apart in this carrier's chart, one face record
    // holding two discs (the slab-corner mirror union read V−E+F = 1 so).
    for first in &older_coedges {
        if edges[&first.edge_id].degenerate {
            continue;
        }
        for second in &newer_coedges {
            if first.edge_id != second.edge_id {
                continue;
            }
            if first.forward == second.forward {
                decline!(older, newer);
            }
            if cancel_planar_fold
                && !opposed_planar_trims_agree(older, first, newer, second, tolerance)
            {
                decline!(older, newer);
            }
            if same_carrier && !cancel_planar_fold {
                if let (Some(space), Some(here), Some(there)) =
                    (&space, pcurve_stations(first), pcurve_stations(second))
                {
                    let retraced = space.coincide(here[0], there[2])
                        && space.coincide(here[1], there[1])
                        && space.coincide(here[2], there[0]);
                    if !retraced {
                        // A noncoincident pair may be retained only as a
                        // proved periodic seam. An interior partition stays
                        // between faces; retaining it here creates a slit.
                        let proved = periodic_shared_trim(space, first, second);
                        if shared_trim_certificate_enabled() && !proved
                        { decline!(older, newer); }
                        if proved {
                            seam_pairs.push((first.id, second.id, first.edge_id));
                        } else {
                            unproved_seam = true;
                        }
                        continue;
                    }
                } else if shared_trim_certificate_enabled() {
                    decline!(older, newer);
                }
            }
            shared_older.insert(first.id);
            shared_newer.insert(second.id);
            shared_edges.insert(first.edge_id);
        }
    }
    // The pieces touch ONLY across the carrier's seam: their union is one
    // region of the cylinder (or cone) that this chart cuts in two. Read the
    // pair as a cosurface cylinder pair instead, the seam uses cancelled as
    // shared edges, so the partial-turn lane seams a new carrier in the
    // union's angular gap. A union that wraps the whole turn finds no gap
    // there and declines as before.
    let mut reseamed = false;
    if shared_older.is_empty()
        && !seam_pairs.is_empty()
        && !unproved_seam
        && same_carrier
        && !cancel_planar_fold
        && lanes.reseam
    {
        let reseam_lanes = MergeLanes { cones: true, ..lanes };
        if let Some(support) = cosurface_cylinder_pair(older, newer, tolerance, reseam_lanes)? {
            for (first, second, edge) in &seam_pairs {
                shared_older.insert(*first);
                shared_newer.insert(*second);
                shared_edges.insert(*edge);
            }
            same_carrier = false;
            space = None;
            cosurface_cylinder = Some(support);
            reseamed = true;
        }
    }
    if lanes.reseam && !reseamed {
        decline!(older, newer);
    }
    if shared_older.is_empty() || shared_older.len() != shared_newer.len() {
        decline!(older, newer);
    }
    if cancel_planar_fold && shared_older.len() < 2 {
        decline!(older, newer);
    }
    if !same_carrier
        && !cancel_planar_fold
        && !coplanar_planar
        && cosurface_cylinder.is_none()
        && cosurface_extrusion.is_none()
    {
        decline!(older, newer);
    }
    let mut remaining = older_coedges
        .into_iter()
        .filter(|coedge| {
            !shared_older.contains(&coedge.id)
                && !(coplanar_planar && edges[&coedge.edge_id].degenerate)
        })
        .chain(newer_coedges.into_iter().filter(|coedge| {
            !shared_newer.contains(&coedge.id)
                && !(coplanar_planar && edges[&coedge.edge_id].degenerate)
        }))
        .cloned()
        .collect::<Vec<_>>();
    if cancel_planar_fold {
        // The opposite fold shares this affine chart too. A retraced slit
        // contributes no signed boundary, but three coincident samples do
        // not prove that: opposite bows can match there and enclose slivers.
        // Use the whole-curve control bound before discarding either use.
        let mut uses = HashMap::<u64, Vec<&CoedgeRecord>>::default();
        for coedge in &remaining {
            uses.entry(coedge.edge_id).or_default().push(coedge);
        }
        let mut slits = HashSet::default();
        for (id, uses) in uses {
            if uses.len() == 2
                && !edges[&id].degenerate
                && uses[0].forward != uses[1].forward
                && opposed_planar_trims_agree(older, uses[0], older, uses[1], tolerance)
            {
                slits.insert(id);
            }
        }
        remaining.retain(|coedge| !slits.contains(&coedge.edge_id));
    } else if let Some(space) = &space {
        dissolve_slits(&mut remaining, edges, space);
    }
    let Some(mut loops) = walk_cycles(remaining, edges, space.as_ref()) else {
        // Cancelling the shared edges of a cosurface cylinder pair whose
        // union wraps the full turn can strand one face's seam strip at a
        // fork the 3D walk cannot resolve (the E13 report, 2026-10-13); the
        // full-turn lane walks in the merged carrier's own parameter space.
        if let Some(support) = &cosurface_cylinder {
            if let Some(merged) =
                merge_cylinder_full_turn(older, newer, edges, tolerance, support, &shared_edges, lanes)?
            {
                return Ok(Some(merged));
            }
        }
        decline!(older, newer);
    };
    if loops.iter().any(|loop_record| {
        loop_record
            .coedges
            .iter()
            .all(|coedge| edges[&coedge.edge_id].degenerate)
    }) {
        decline!(older, newer);
    }
    if loops.is_empty() {
        decline!(older, newer);
    }
    loops.sort_by(|first, second| {
        let area = |loop_record: &LoopRecord| {
            parameter_space_area(&FaceRecord {
                id: older.id,
                surface: older.surface.clone(),
                same_sense: older.same_sense,
                loops: vec![loop_record.clone()],
                name: None,
            })
            .map(f64::abs)
        };
        match (area(first), area(second)) {
            (Ok(a), Ok(b)) => b.total_cmp(&a),
            _ => std::cmp::Ordering::Equal,
        }
    });
    if same_carrier || cancel_planar_fold {
        if cancel_planar_fold && loops.len() != 1 {
            decline!(older, newer);
        }
        let expected = parameter_space_area(older)
            .or_refuse(KernelStage::Sew, "parameter_space_area")?
            + parameter_space_area(newer).or_refuse(KernelStage::Sew, "parameter_space_area")?;
        if cancel_planar_fold && expected.abs() <= tolerance * tolerance {
            decline!(older, newer);
        }
        let merged = FaceRecord {
            id: older.id,
            surface: older.surface.clone(),
            same_sense: if cancel_planar_fold {
                expected > 0.0
            } else {
                older.same_sense
            },
            loops,
            name: older.name.clone(),
        };

        let actual =
            parameter_space_area(&merged).or_refuse(KernelStage::Sew, "parameter_space_area")?;
        let area_ratio = if cancel_planar_fold {
            same_carrier_area_tolerance_ratio.min(1e-7)
        } else {
            same_carrier_area_tolerance_ratio
        };
        let area_tolerance = 1e-9f64.max(expected.abs() * area_ratio);
        if (actual - expected).abs() > area_tolerance
            || (actual.abs() > 1e-12 && actual.is_sign_positive() != merged.same_sense)
        {
            decline!(older, newer);
        }
        return Ok(Some(merged));
    }

    if reseamed {
        // The re-seam route keeps the pieces' own carrier, turned whole spans
        // to start inside their union's gap, and every trim's own pcurve
        // shifted with it: the joined face is exactly the face a primitive
        // whose seam lay in that gap would have given, which every later
        // feature reads as it reads the primitive's. It reads the full-turn
        // lane's bars, never the partial-turn lane's 5e-3 area share (one
        // piece of a seam-split pair can be a sliver that share would lose).
        let support = cosurface_cylinder.as_ref().expect("the re-seam route reads a cylinder support");
        let weld = crate::tolerance::assembler_weld(tolerance);
        let Some((surface, loops)) = turn_carrier_into_gap(&older.surface, loops, weld) else {
            decline!(older, newer);
        };
        let merged = FaceRecord { id: older.id, surface, same_sense: older.same_sense, loops, name: older.name.clone() };
        if reseam_accepts(older, newer, &merged, edges, tolerance, support)? {
            return Ok(Some(merged));
        }
        decline!(older, newer);
    }

    if let Some(support) = &cosurface_cylinder {
        // The partial-turn lane first: a union that leaves an angular gap
        // takes a carrier seamed in that gap and never crosses the seam.
        // Whatever it declines (a sampled gap that is not one, a region that
        // wraps the full turn) the full-turn lane reads again on a closed
        // carrier seamed along an existing axial edge.
        'partial_turn: {
            // The partial-turn carrier is built at one radius: a cone goes
            // straight to the full-turn lane, which reads it per end.
            if support.slope != 0.0 {
                fall_through!(older, newer, 'partial_turn);
            }
            // Build one revolution carrier covering both patches: seam at the
            // largest angular gap so the merged region never crosses it, then
            // reproject every loop onto the shared cylinder.
            let x_reference = {
                let seed = loops
                    .iter()
                    .flat_map(|loop_record| &loop_record.coedges)
                    .find_map(|coedge| {
                        let edge = edges[&coedge.edge_id];
                        edge.curve.evaluate(edge.t0).ok()
                    })
                    .ok_or_else(|| {
                        KernelRefusal::internal(
                            KernelStage::Sew,
                            "face_merge",
                            "cylinder merge: no boundary sample",
                        )
                    })?;
                let delta = seed.sub(support.origin);
                let radial = delta.sub(support.axis.scale(delta.dot(support.axis)));
                match radial.normalized() {
                    Ok(radial) => radial,
                    Err(_) => fall_through!(older, newer, 'partial_turn),
                }
            };
            let y_reference = support.axis.cross(x_reference);
            let mut angles = Vec::new();
            // The angular sweep between consecutive samples of ONE edge: the
            // edge itself covers it, so no gap can open inside it.
            let mut swept: Vec<(f64, f64)> = Vec::new();
            let mut axial_range = [f64::INFINITY, f64::NEG_INFINITY];
            for coedge in loops.iter().flat_map(|loop_record| &loop_record.coedges) {
                let edge = edges[&coedge.edge_id];
                let curve = trimmed_curve(&edge.curve, edge.t0, edge.t1)?;
                let [c0, c1] = curve.domain().or_refuse(KernelStage::Sew, "domain")?;
                let hull = axial_hull(&curve, support);
                axial_range[0] = axial_range[0].min(hull[0]);
                axial_range[1] = axial_range[1].max(hull[1]);
                let mut previous: Option<f64> = None;
                for index in 0..=8 {
                    let point = curve
                        .evaluate(c0 + (c1 - c0) * index as f64 / 8.0)
                        .or_refuse(KernelStage::Sew, "evaluate")?;
                    let delta = point.sub(support.origin);
                    let axial = delta.dot(support.axis);
                    let radial = delta.sub(support.axis.scale(axial));
                    if radial.length() <= support.radius * 1e-6 {
                        continue;
                    }
                    let mut angle = radial.dot(y_reference).atan2(radial.dot(x_reference));
                    if angle < 0.0 {
                        angle += std::f64::consts::TAU;
                    }
                    if let Some(previous) = previous {
                        swept.push((previous, angle_difference(previous, angle)));
                    }
                    previous = Some(angle);
                    angles.push(angle);
                }
            }
            if angles.len() < 3 || axial_range[1] - axial_range[0] <= tolerance {
                fall_through!(older, newer, 'partial_turn);
            }
            // The boundary sweeps the whole turn (two half-turn walls closing a
            // ring between them): the largest gap between SAMPLES below would
            // be one sample step inside an arc, not a gap in the region, and
            // the carrier seamed there only fails the area check after a full
            // reprojection. Leave for the full-turn lane at once.
            if largest_uncovered_turn(&swept) <= 1e-6 {
                fall_through!(older, newer, 'partial_turn);
            }
            angles.sort_by(f64::total_cmp);
            let mut gap_start = angles.len() - 1;
            let mut largest_gap = angles[0] + std::f64::consts::TAU - angles[angles.len() - 1];
            for index in 0..angles.len() - 1 {
                let gap = angles[index + 1] - angles[index];
                if gap > largest_gap {
                    largest_gap = gap;
                    gap_start = index;
                }
            }
            let span = std::f64::consts::TAU - largest_gap;
            if span <= tolerance || span >= std::f64::consts::TAU - 1e-6 {
                fall_through!(older, newer, 'partial_turn);
            }
            let start_angle = angles[(gap_start + 1) % angles.len()];
            let start_direction = x_reference
                .scale(start_angle.cos())
                .add(y_reference.scale(start_angle.sin()));
            let generatrix = make_line(
                support
                    .origin
                    .add(support.axis.scale(axial_range[0]))
                    .add(start_direction.scale(support.radius)),
                support
                    .origin
                    .add(support.axis.scale(axial_range[1]))
                    .add(start_direction.scale(support.radius)),
            )
            .or_refuse(KernelStage::Sew, "healing.face_merge")?;
            let surface = make_revolution(support.origin, support.axis, &generatrix, span)
                .or_refuse(KernelStage::Sew, "make_revolution")?;
            let (u_domain, v_domain) = surface_domains(&surface)?;
            let sample = surface
                .evaluate(
                    (u_domain[0] + u_domain[1]) / 2.0,
                    (v_domain[0] + v_domain[1]) / 2.0,
                )
                .or_refuse(KernelStage::Sew, "healing.face_merge")?;
            let geometric_normal = surface
                .normal(
                    (u_domain[0] + u_domain[1]) / 2.0,
                    (v_domain[0] + v_domain[1]) / 2.0,
                )
                .or_refuse(KernelStage::Sew, "healing.face_merge")?;
            let delta = sample.sub(support.origin);
            let radial = delta.sub(support.axis.scale(delta.dot(support.axis)));
            let radial = match radial.normalized() {
                Ok(radial) => radial,
                Err(_) => fall_through!(older, newer, 'partial_turn),
            };
            let same_sense = geometric_normal.dot(radial).signum() == support.outward_radial_sign;
            let mut projected_loops = reproject_loops(&surface, loops, edges)?;
            projected_loops.sort_by(|first, second| {
                let area = |loop_record: &LoopRecord| {
                    parameter_space_area(&FaceRecord {
                        id: older.id,
                        surface: surface.clone(),
                        same_sense,
                        loops: vec![loop_record.clone()],
                        name: None,
                    })
                    .map(f64::abs)
                };
                match (area(first), area(second)) {
                    (Ok(a), Ok(b)) => b.total_cmp(&a),
                    _ => std::cmp::Ordering::Equal,
                }
            });
            let merged = FaceRecord {
                id: older.id,
                surface,
                same_sense,
                loops: projected_loops,
                name: older.name.clone(),
            };
            let area =
                parameter_space_area(&merged).or_refuse(KernelStage::Sew, "parameter_space_area")?;
            if area.abs() <= tolerance * tolerance || area.is_sign_positive() != merged.same_sense {
                fall_through!(older, newer, 'partial_turn);
            }
            // The reprojected trims must reproduce the pieces' combined 3D
            // area; a projection or seam mistake shows up here immediately.
            if boundary_areas_agree(older, newer, &merged) {
                return Ok(Some(merged));
            }
            let expected = face_area(older).or_refuse(KernelStage::Sew, "face_area")?
                + face_area(newer).or_refuse(KernelStage::Sew, "face_area")?;
            let actual = face_area(&merged).or_refuse(KernelStage::Sew, "face_area")?;
            if (actual - expected).abs() > expected.abs().max(1e-9) * 5e-3 {
                fall_through!(older, newer, 'partial_turn);
            }
            return Ok(Some(merged));
        }
        if let Some(merged) =
            merge_cylinder_full_turn(older, newer, edges, tolerance, support, &shared_edges, lanes)?
        {
            return Ok(Some(merged));
        }
        decline!(older, newer);
    }

    if let Some((support, union)) = cosurface_extrusion {
        // Shared linear-sweep carrier: the older profile translated to the
        // union's start plane, extruded across the union interval.
        let shift = support.direction.scale(union[0] - support.interval[0]);
        let step = support.direction.scale(union[1] - union[0]);
        let rows = support
            .base
            .control_points
            .iter()
            .map(|control| -> Result<Vec<Vec4>, KernelRefusal> {
                let point = control
                    .point()
                    .or_refuse(KernelStage::Sew, "point")?
                    .add(shift);
                Ok(vec![
                    Vec4::from_point(point, control.w),
                    Vec4::from_point(point.add(step), control.w),
                ])
            })
            .collect::<Result<Vec<_>, _>>()?;
        let surface = NurbsSurface::new(
            support.base.degree,
            1,
            support.base.knots.clone(),
            vec![0.0, 0.0, 1.0, 1.0],
            rows,
        )
        .or_refuse(KernelStage::Sew, "healing.face_merge")?;
        let (older_u, older_v) = surface_domains(&older.surface)?;
        let older_mid = older
            .surface
            .evaluate(
                (older_u[0] + older_u[1]) / 2.0,
                (older_v[0] + older_v[1]) / 2.0,
            )
            .or_refuse(KernelStage::Sew, "healing.face_merge")?;
        let projection = crate::project_point_to_surface(&surface, older_mid)
            .or_refuse(KernelStage::Sew, "project_point_to_surface")?;
        let carrier_normal = surface
            .normal(projection.u, projection.v)
            .or_refuse(KernelStage::Sew, "normal")?;
        let same_sense = carrier_normal.dot(outward_normal(older)?) > 0.0;
        let mut projected_loops = reproject_loops(&surface, loops, edges)?;
        projected_loops.sort_by(|first, second| {
            let area = |loop_record: &LoopRecord| {
                parameter_space_area(&FaceRecord {
                    id: older.id,
                    surface: surface.clone(),
                    same_sense,
                    loops: vec![loop_record.clone()],
                    name: None,
                })
                .map(f64::abs)
            };
            match (area(first), area(second)) {
                (Ok(a), Ok(b)) => b.total_cmp(&a),
                _ => std::cmp::Ordering::Equal,
            }
        });
        let merged = FaceRecord {
            id: older.id,
            surface,
            same_sense,
            loops: projected_loops,
            name: older.name.clone(),
        };
        let area =
            parameter_space_area(&merged).or_refuse(KernelStage::Sew, "parameter_space_area")?;
        if area.abs() <= tolerance * tolerance || area.is_sign_positive() != merged.same_sense {
            decline!(older, newer);
        }
        let expected = face_area(older).or_refuse(KernelStage::Sew, "face_area")?
            + face_area(newer).or_refuse(KernelStage::Sew, "face_area")?;
        let actual = face_area(&merged).or_refuse(KernelStage::Sew, "face_area")?;
        if (actual - expected).abs() > expected.abs().max(1e-9) * 5e-3 {
            if brep_geometry::env_read::var("BREP_DEBUG_MERGE").is_ok() {
                eprintln!(
                    "coextrusion {}x{}: area mismatch {actual} vs {expected}",
                    older.id, newer.id
                );
            }
            decline!(older, newer);
        }
        return Ok(Some(merged));
    }

    let (u_domain, v_domain) = surface_domains(&older.surface)?;
    let origin = older
        .surface
        .evaluate(u_domain[0], v_domain[0])
        .or_refuse(KernelStage::Sew, "evaluate")?;
    let derivatives = older
        .surface
        .derivatives(
            (u_domain[0] + u_domain[1]) / 2.0,
            (v_domain[0] + v_domain[1]) / 2.0,
            1,
        )
        .or_refuse(KernelStage::Sew, "healing.face_merge")?;
    let u_axis = derivatives[1][0]
        .normalized()
        .or_refuse(KernelStage::Sew, "normalized")?;
    let geometric_normal = derivatives[1][0]
        .cross(derivatives[0][1])
        .normalized()
        .or_refuse(KernelStage::Sew, "normalized")?;
    let v_axis = geometric_normal
        .cross(u_axis)
        .normalized()
        .or_refuse(KernelStage::Sew, "normalized")?;
    let mut bounds_u = [f64::INFINITY, f64::NEG_INFINITY];
    let mut bounds_v = [f64::INFINITY, f64::NEG_INFINITY];
    for coedge in loops.iter().flat_map(|loop_record| &loop_record.coedges) {
        let edge = edges[&coedge.edge_id];
        let curve = trimmed_curve(&edge.curve, edge.t0, edge.t1)?;
        for control in &curve.control_points {
            let relative = control
                .point()
                .or_refuse(KernelStage::Sew, "point")?
                .sub(origin);
            let u = relative.dot(u_axis);
            let v = relative.dot(v_axis);
            bounds_u[0] = bounds_u[0].min(u);
            bounds_u[1] = bounds_u[1].max(u);
            bounds_v[0] = bounds_v[0].min(v);
            bounds_v[1] = bounds_v[1].max(v);
        }
    }
    let extent_u = bounds_u[1] - bounds_u[0];
    let extent_v = bounds_v[1] - bounds_v[0];
    if extent_u <= tolerance || extent_v <= tolerance {
        decline!(older, newer);
    }
    let surface_origin = origin
        .add(u_axis.scale(bounds_u[0]))
        .add(v_axis.scale(bounds_v[0]));
    let surface = make_plane(surface_origin, u_axis, v_axis, extent_u, extent_v)
        .or_refuse(KernelStage::Sew, "make_plane")?;
    let mut projected_loops = match transfer_planar_loops(&surface, &loops, older, newer, tolerance)
    {
        Some(transferred) => transferred,
        None => reproject_loops(&surface, loops, edges)?,
    };
    projected_loops.sort_by(|first, second| {
        let area = |loop_record: &LoopRecord| {
            parameter_space_area(&FaceRecord {
                id: older.id,
                surface: surface.clone(),
                same_sense: older.same_sense,
                loops: vec![loop_record.clone()],
                name: None,
            })
            .map(f64::abs)
        };
        match (area(first), area(second)) {
            (Ok(a), Ok(b)) => b.total_cmp(&a),
            _ => std::cmp::Ordering::Equal,
        }
    });
    let merged = FaceRecord {
        id: older.id,
        surface,
        same_sense: older.same_sense,
        loops: projected_loops,
        name: older.name.clone(),
    };
    let area = parameter_space_area(&merged).or_refuse(KernelStage::Sew, "parameter_space_area")?;
    if area.abs() <= tolerance * tolerance || area.is_sign_positive() != merged.same_sense {
        decline!(older, newer);
    }
    Ok(Some(merged))
}

/// Angle of `point` about `support`'s axis in the (`x_reference`,
/// `y_reference`) frame, in `[0, TAU)`; `None` on the axis.
fn cylinder_angle(
    support: &CylinderSupport,
    x_reference: Vec3,
    y_reference: Vec3,
    point: Vec3,
) -> Option<f64> {
    let delta = point.sub(support.origin);
    let radial = delta.sub(support.axis.scale(delta.dot(support.axis)));
    if radial.length() <= support.radius * 1e-6 {
        return None;
    }
    let mut angle = radial.dot(y_reference).atan2(radial.dot(x_reference));
    if angle < 0.0 {
        angle += std::f64::consts::TAU;
    }
    // An atan2 a few ulp below zero rounds to TAU itself after the shift; the
    // range is half-open, so that reading is the seam angle 0.
    if angle >= std::f64::consts::TAU {
        angle = 0.0;
    }
    Some(angle)
}


/// The widest angle, in radians, that no `(start, signed sweep)` arc of
/// `swept` covers; `TAU` for no arcs. Arcs are read the short way round, as
/// [`angle_difference`] reports a sweep between two nearby samples.
pub fn largest_uncovered_turn(swept: &[(f64, f64)]) -> f64 {
    let tau = std::f64::consts::TAU;
    let mut arcs: Vec<(f64, f64)> = Vec::with_capacity(swept.len() + 1);
    for &(start, sweep) in swept {
        let (low, length) = if sweep < 0.0 { (start + sweep, -sweep) } else { (start, sweep) };
        let low = low.rem_euclid(tau);
        if low + length > tau {
            arcs.push((low, tau));
            arcs.push((0.0, low + length - tau));
        } else {
            arcs.push((low, low + length));
        }
    }
    if arcs.is_empty() {
        return tau;
    }
    arcs.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut largest = 0.0f64;
    let mut reach = arcs[0].1;
    for arc in &arcs[1..] {
        largest = largest.max(arc.0 - reach);
        reach = reach.max(arc.1);
    }
    // The wrap from the last reach round to the first arc's start.
    largest.max(arcs[0].0 + tau - reach)
}

/// Signed angular distance from `from` to `to`, in `(-PI, PI]`.
fn angle_difference(from: f64, to: f64) -> f64 {
    let turn = (to - from).rem_euclid(std::f64::consts::TAU);
    if turn > std::f64::consts::PI {
        turn - std::f64::consts::TAU
    } else {
        turn
    }
}

/// `carrier` (closed in u) turned whole spans to start at a full-multiplicity
/// knot inside the widest u interval no trim of `loops` sweeps across (the
/// knot inserted at the interval's middle when it holds none), with every
/// trim's pcurve shifted in u to the turned chart: exact, since turning a
/// closed net at a knot of multiplicity `degree` moves no basis function and
/// each trim lies on one side of the new seam. `None` when the carrier is not
/// closed in u or no such interval exists (the trims sweep the whole turn).
fn turn_carrier_into_gap(
    carrier: &NurbsSurface,
    loops: Vec<LoopRecord>,
    weld: f64,
) -> Option<(NurbsSurface, Vec<LoopRecord>)> {
    let degree = carrier.degree_u;
    if degree == 0 || !closed_control_boundary(carrier, true, weld) {
        return None;
    }
    let (u_domain, _) = surface_domains(carrier).ok()?;
    // Each trim's u samples and the u intervals it sweeps between them.
    let mut samples: Vec<f64> = Vec::new();
    let mut swept: Vec<(f64, f64)> = Vec::new();
    for coedge in loops.iter().flat_map(|loop_record| &loop_record.coedges) {
        let [t0, t1] = coedge.pcurve.domain().ok()?;
        let mut previous: Option<f64> = None;
        for index in 0..=16 {
            let u = coedge.pcurve.evaluate(t0 + (t1 - t0) * index as f64 / 16.0).ok()?.x;
            if !u.is_finite() {
                return None;
            }
            samples.push(u);
            if let Some(previous) = previous {
                swept.push((previous.min(u), previous.max(u)));
            }
            previous = Some(u);
        }
    }
    samples.sort_by(f64::total_cmp);
    let (first, last) = (*samples.first()?, *samples.last()?);
    if first < u_domain[0] - weld || last > u_domain[1] + weld {
        return None;
    }
    // The widest interval between consecutive samples that no sweep covers
    // (the trims meet across the old seam, so the wrap-around interval is
    // covered by construction and never read).
    let mut gap: Option<(f64, f64)> = None;
    for pair in samples.windows(2) {
        let (low, high) = (pair[0], pair[1]);
        let middle = (low + high) / 2.0;
        if high - low <= weld || swept.iter().any(|&(a, b)| a < middle && middle < b) {
            continue;
        }
        if gap.is_none_or(|(a, b)| high - low > b - a) {
            gap = Some((low, high));
        }
    }
    let (low, high) = gap?;
    let middle = (low + high) / 2.0;
    let existing = crate::boolean::reseat::full_knots(&carrier.knots_u, degree)
        .into_iter()
        .map(|(knot, _)| knot)
        .filter(|&knot| knot > low && knot < high)
        .min_by(|a, b| (a - middle).abs().total_cmp(&(b - middle).abs()));
    let (refined, seam) = match existing {
        Some(knot) => (carrier.clone(), knot),
        None => {
            let present = carrier.knots_u.iter().filter(|&&knot| knot == middle).count();
            let refined = carrier
                .insert_knot(crate::KnotDirection::U, middle, degree.saturating_sub(present))
                .ok()?;
            (refined, middle)
        }
    };
    let (knots_u, rows) =
        crate::boolean::reseat::rotate_closed(&refined.knots_u, degree, &refined.control_points, seam)?;
    let surface = NurbsSurface::new(refined.degree_u, refined.degree_v, knots_u, refined.knots_v.clone(), rows).ok()?;
    // u at or past the seam moves down by (seam - u0); u before it moves up
    // by (u1 - seam), the rest of the turn.
    let mut turned = Vec::with_capacity(loops.len());
    for mut loop_record in loops {
        for coedge in &mut loop_record.coedges {
            let [t0, t1] = coedge.pcurve.domain().ok()?;
            let mid = coedge.pcurve.evaluate((t0 + t1) / 2.0).ok()?.x;
            let shift = if mid >= seam { u_domain[0] - seam } else { u_domain[1] - seam };
            for point in &mut coedge.pcurve.control_points {
                point.x += shift * point.w;
            }
        }
        turned.push(loop_record);
    }
    Some((surface, turned))
}

/// The re-seamed face built from a seam-split pair (`seam_reseam_enabled`)
/// stands in for both pieces: every trim on its edge within the validator's
/// own pcurve acceptance on the pair's extent, and the pieces' combined 3D
/// area and volume term about the origin reproduced within what trims
/// admitted `band` off their edges can move along the whole boundary (the
/// full-turn lane's bars).
fn reseam_accepts(
    older: &FaceRecord,
    newer: &FaceRecord,
    merged: &FaceRecord,
    edges: &HashMap<u64, &EdgeRecord>,
    tolerance: f64,
    support: &CylinderSupport,
) -> Result<bool, KernelRefusal> {
    let debug = brep_geometry::env_read::var("BREP_DEBUG_MERGE").is_ok();
    let mut perimeter = 0.0f64;
    let mut bbox_lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut bbox_hi = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for coedge in [older, newer]
        .iter()
        .flat_map(|face| face.loops.iter().flat_map(|loop_record| &loop_record.coedges))
    {
        let edge = edges[&coedge.edge_id];
        if edge.degenerate {
            continue;
        }
        perimeter += crate::mass_properties::edge_arc_length(edge).unwrap_or(0.0);
        let curve = trimmed_curve(&edge.curve, edge.t0, edge.t1)?;
        let [c0, c1] = curve.domain().or_refuse(KernelStage::Sew, "domain")?;
        for index in 0..=8 {
            let point = curve
                .evaluate(c0 + (c1 - c0) * index as f64 / 8.0)
                .or_refuse(KernelStage::Sew, "evaluate")?;
            bbox_lo = Vec3::new(bbox_lo.x.min(point.x), bbox_lo.y.min(point.y), bbox_lo.z.min(point.z));
            bbox_hi = Vec3::new(bbox_hi.x.max(point.x), bbox_hi.y.max(point.y), bbox_hi.z.max(point.z));
        }
    }
    // The bars read the pair's own size, never its distance from the world
    // origin: far from the origin an origin-scaled band would admit a
    // carrier a visible distance off the pieces' own.
    let diagonal = bbox_hi.sub(bbox_lo).length();
    let scale = 1.0f64.max(diagonal).max(support.radius);
    let band = (tolerance * 100.0).max(1e-7 * scale);
    // The support stands for the pieces' carrier itself: every station of
    // that carrier lies on it within `band`. The support's detection admits
    // a slight taper as a cylinder; a carrier rebuilt from such a support
    // would move the wall, so the pair stays split.
    let carrier = &older.surface;
    let (u_domain, v_domain) = surface_domains(carrier)?;
    let mut worst_off = 0.0f64;
    for i in 0..=8 {
        for j in 0..=4 {
            let point = carrier
                .evaluate(
                    u_domain[0] + (u_domain[1] - u_domain[0]) * i as f64 / 8.0,
                    v_domain[0] + (v_domain[1] - v_domain[0]) * j as f64 / 4.0,
                )
                .or_refuse(KernelStage::Sew, "evaluate")?;
            let delta = point.sub(support.origin);
            let axial = delta.dot(support.axis);
            let radial = delta.sub(support.axis.scale(axial)).length();
            worst_off = worst_off.max((radial - support.radius_at(axial)).abs());
        }
    }
    let pcurve_limit = crate::KernelTolerances::for_scale(scale, 1e-7).pcurve_acceptance(diagonal);
    let mut worst_trim = 0.0f64;
    for coedge in merged.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
        let edge = edges[&coedge.edge_id];
        let error = crate::topology::coedge_error_floored(
            &merged.surface,
            &coedge.pcurve,
            &edge.curve,
            edge,
            coedge.forward,
            pcurve_limit,
        )
        .unwrap_or(f64::INFINITY);
        worst_trim = worst_trim.max(error);
    }
    let expected_area = face_area(older).or_refuse(KernelStage::Sew, "face_area")?
        + face_area(newer).or_refuse(KernelStage::Sew, "face_area")?;
    let expected_term = face_volume_contribution(older)
        .or_refuse(KernelStage::Sew, "face_volume_contribution")?
        + face_volume_contribution(newer).or_refuse(KernelStage::Sew, "face_volume_contribution")?;
    let actual = face_area(merged).or_refuse(KernelStage::Sew, "face_area")?;
    let actual_term =
        face_volume_contribution(merged).or_refuse(KernelStage::Sew, "face_volume_contribution")?;
    let area_bar = band * perimeter + 1e-9 * expected_area.abs();
    let reach = bbox_lo.length().max(bbox_hi.length());
    let term_bar = band * perimeter * reach / 3.0 + 1e-9 * expected_term.abs().max(expected_area.abs());
    let accepted = worst_off <= band
        && worst_trim <= pcurve_limit
        && (actual - expected_area).abs() <= area_bar
        && (actual_term - expected_term).abs() <= term_bar;
    if debug {
        eprintln!(
            "merge {}x{}: re-seam {}: carrier off its support {worst_off:.3e} (band {band:.3e}), trim {worst_trim:.3e} (limit {pcurve_limit:.3e}), area {actual:.9} vs {expected_area:.9} (bar {area_bar:.3e}), volume term {actual_term:.9} vs {expected_term:.9} (bar {term_bar:.3e})",
            older.id,
            newer.id,
            if accepted { "MERGE" } else { "declined" }
        );
    }
    Ok(accepted)
}

/// Merge two cosurface cylinder patches whose union wraps the FULL turn.
///
/// The partial-turn lane seams its carrier in the union's largest angular
/// gap; a union with no gap (the shelled cylinder's full outer wall against
/// the half-walls of a coaxial extrude, the E13 report of 2026-10-13) has no
/// such seam, and cancelling every shared edge there strands the full face's
/// seam strip at a fork the 3D walk cannot resolve. This lane builds a closed
/// revolution carrier seamed along an existing AXIAL edge that both faces
/// already traverse twice — one face's own seam pair, or a shared pair — keeps
/// the shared edges on that line as seam pairs instead of cancelling them,
/// places every seam-line trim on the side of the seam its traversal puts the
/// material on, and walks the leftover uses in the carrier's own parameter
/// space. Only a seam one of the faces ALREADY has is a candidate: a face
/// that wraps the turn by itself carries its own seam pair, and the merged
/// face keeps that seam. Two half-turn patches closing a ring between them
/// have no such seam; they were two faces before any boolean touched them
/// (a sketch circle's two arcs, a tube piece's two halves, a plate hole's
/// two bore segments whose names a flange picks) and they stay two faces
/// here — master's battery of 2026-10-13 read four regressions from merging
/// them. Each candidate is tried in turn, and the merged face must close
/// every loop in parameter space, keep every trim on its edge within the
/// validator's own pcurve acceptance, and reproduce the pieces'
/// parameter-space sign and their combined 3D area, or the candidate is
/// dropped; with no candidate left the pair stays as assembled.
///
/// What this lane does NOT do: two full rings seamed at different angles
/// (a shelled cylinder's bore wall and a coaxial extrude's hole wall whose
/// profile circle happened to start opposite) have no axial edge spanning
/// both, and merging them means re-seaming one through its far rim and the
/// cap on it — a solid-wide edit the face merge does not make. Such a pair
/// declines here with its loops open in parameter space and keeps its
/// circular joint.
fn merge_cylinder_full_turn(
    older: &FaceRecord,
    newer: &FaceRecord,
    edges: &HashMap<u64, &EdgeRecord>,
    tolerance: f64,
    support: &CylinderSupport,
    shared_edges: &HashSet<u64>,
    lanes: MergeLanes<'_>,
) -> Result<Option<FaceRecord>, KernelRefusal> {
    let debug = brep_geometry::env_read::var("BREP_DEBUG_MERGE").is_ok();
    // `BREP_FULL_TURN_MERGE=0` hatches the lane off, for attribution only.
    if brep_geometry::env_read::var("BREP_FULL_TURN_MERGE").as_deref() == Ok("0") {
        return Ok(None);
    }
    // Every non-degenerate use of either face, tagged with which face it came
    // from (0 older, 1 newer) so an edge used twice by ONE face reads as its
    // own seam.
    let uses = [older, newer]
        .iter()
        .enumerate()
        .flat_map(|(side, face)| {
            face.loops
                .iter()
                .flat_map(|loop_record| &loop_record.coedges)
                .filter(|coedge| !edges[&coedge.edge_id].degenerate)
                .map(move |coedge| (side, coedge.clone()))
        })
        .collect::<Vec<_>>();
    let Some(x_reference) = uses.iter().find_map(|(_, coedge)| {
        let edge = edges[&coedge.edge_id];
        let seed = edge.curve.evaluate(edge.t0).ok()?;
        let delta = seed.sub(support.origin);
        let radial = delta.sub(support.axis.scale(delta.dot(support.axis)));
        radial.normalized().ok()
    }) else {
        return Ok(None);
    };
    let y_reference = support.axis.cross(x_reference);
    let scale = 1.0f64.max(support.origin.length()).max(support.radius);
    let band = (tolerance * 100.0).max(1e-7 * scale);
    // The smallest radius the patches reach bounds the angle `band` subtends
    // (a cylinder's one radius; a cone's radius at its narrow end, read once
    // the axial range is known below and checked positive there).
    let mut angular_band = band / support.radius;

    // Each use's stations: axial coordinate and angle at nine samples, plus
    // the station of its start and end in traversal order.
    struct Station {
        angle: Option<f64>,
    }
    let station = |point: Vec3| Station {
        angle: cylinder_angle(support, x_reference, y_reference, point),
    };
    let mut axial_range = [f64::INFINITY, f64::NEG_INFINITY];
    let mut samples = Vec::with_capacity(uses.len());
    let mut bbox_lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut bbox_hi = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    // The boundary length of both faces together: the most area a set of
    // trims admitted `band` off their edges can move, per unit of `band`.
    let mut perimeter = 0.0f64;
    for (_, coedge) in &uses {
        let edge = edges[&coedge.edge_id];
        let curve = trimmed_curve(&edge.curve, edge.t0, edge.t1)?;
        let [c0, c1] = curve.domain().or_refuse(KernelStage::Sew, "domain")?;
        let hull = axial_hull(&curve, support);
        axial_range[0] = axial_range[0].min(hull[0]);
        axial_range[1] = axial_range[1].max(hull[1]);
        perimeter += crate::mass_properties::edge_arc_length(edge).unwrap_or(0.0);
        let mut stations = Vec::with_capacity(9);
        for index in 0..=8 {
            let point = curve
                .evaluate(c0 + (c1 - c0) * index as f64 / 8.0)
                .or_refuse(KernelStage::Sew, "evaluate")?;
            bbox_lo = Vec3::new(bbox_lo.x.min(point.x), bbox_lo.y.min(point.y), bbox_lo.z.min(point.z));
            bbox_hi = Vec3::new(bbox_hi.x.max(point.x), bbox_hi.y.max(point.y), bbox_hi.z.max(point.z));
            stations.push(station(point));
        }
        samples.push(stations);
    }
    if axial_range[1] - axial_range[0] <= tolerance {
        return Ok(None);
    }
    if support.slope != 0.0 {
        let narrow = support
            .radius_at(axial_range[0])
            .min(support.radius_at(axial_range[1]));
        if narrow <= band {
            return Ok(None);
        }
        angular_band = band / narrow;
    }
    // An edge is an axial line at angle `theta` when every sample reads that
    // angle: a straight generatrix of the shared cylinder.
    let axial_angle = |stations: &[Station]| -> Option<f64> {
        let first = stations.first()?.angle?;
        stations
            .iter()
            .all(|station| {
                station
                    .angle
                    .is_some_and(|angle| angle_difference(first, angle).abs() <= angular_band)
            })
            .then_some(first)
    };
    let mut use_count = HashMap::<u64, usize>::default();
    for (_, coedge) in &uses {
        *use_count.entry(coedge.edge_id).or_default() += 1;
    }
    // Candidate seam angles, ranked: a face's own seam pair (both uses from
    // one face) before a shared pair; a line used once bounds the region on
    // one side only and cannot seam a wrap by itself.
    let mut candidates: Vec<(u8, f64)> = Vec::new();
    // Candidate angles whose edge ends at a vertex `lanes.seam_vertices` names.
    let mut preferred: Vec<f64> = Vec::new();
    for (index, (side, coedge)) in uses.iter().enumerate() {
        if use_count.get(&coedge.edge_id).copied() != Some(2) {
            continue;
        }
        let Some(theta) = axial_angle(&samples[index]) else {
            continue;
        };
        let own_seam = uses
            .iter()
            .any(|(other_side, other)| {
                other.edge_id == coedge.edge_id
                    && other.id != coedge.id
                    && other_side == side
                    && other.forward != coedge.forward
            });
        let rank = if own_seam { 0 } else { 1 };
        if let Some(vertices) = lanes.seam_vertices {
            let edge = edges[&coedge.edge_id];
            if vertices.contains(&edge.start_vertex_id) || vertices.contains(&edge.end_vertex_id) {
                preferred.push(theta);
            }
        }
        if !candidates
            .iter()
            .any(|(_, known)| angle_difference(*known, theta).abs() <= angular_band)
        {
            candidates.push((rank, theta));
        } else if let Some(known) = candidates
            .iter_mut()
            .find(|(_, known)| angle_difference(*known, theta).abs() <= angular_band)
        {
            known.0 = known.0.min(rank);
        }
    }
    let is_preferred = |theta: f64| {
        preferred
            .iter()
            .any(|known| angle_difference(*known, theta).abs() <= angular_band)
    };
    // `false` sorts first: a preferred seam leads its rank. With no
    // preference every key is `true` and the order is the plain one.
    candidates.sort_by(|a, b| {
        a.0.cmp(&b.0)
            .then(is_preferred(b.1).cmp(&is_preferred(a.1)))
            .then(a.1.total_cmp(&b.1))
    });
    if debug {
        eprintln!(
            "merge {}x{}: full-turn lane, {} seam candidate(s) {:?}",
            older.id,
            newer.id,
            candidates.len(),
            candidates
        );
    }
    // A shared pair alone (rank 1) is two half patches closing a ring between
    // them: neither face wraps, and the merged face would carry a seam no
    // input face had. Those pairs stay as assembled (see the doc comment).
    // A caller that opted into `shared_seam_ring` is joining faces the user
    // named as one region; there the shared pair seams the ring.
    if !lanes.shared_seam_ring {
        candidates.retain(|(rank, _)| *rank == 0);
    }
    if candidates.is_empty() {
        if debug {
            eprintln!(
                "merge {}x{}: full-turn lane: no face wraps the turn by itself, the halves stay apart",
                older.id, newer.id
            );
        }
        return Ok(None);
    }
    let weld = crate::tolerance::assembler_weld(tolerance);
    // The validator's own edge/pcurve acceptance on this pair's extent (its
    // size-coupled ceiling floors at `pcurve_consistency`); the pair's
    // diagonal is at most the solid's, so nothing admitted here is refused
    // by the closing validation on that count.
    let pcurve_limit = crate::KernelTolerances::for_scale(scale, 1e-7)
        .pcurve_acceptance(bbox_hi.sub(bbox_lo).length());
    let expected_area = face_area(older).or_refuse(KernelStage::Sew, "face_area")?
        + face_area(newer).or_refuse(KernelStage::Sew, "face_area")?;
    let expected_term = face_volume_contribution(older)
        .or_refuse(KernelStage::Sew, "face_volume_contribution")?
        + face_volume_contribution(newer).or_refuse(KernelStage::Sew, "face_volume_contribution")?;

    'candidate: for (_, theta) in candidates {
        let on_seam = |index: usize| {
            axial_angle(&samples[index])
                .is_some_and(|angle| angle_difference(theta, angle).abs() <= angular_band)
        };
        // Closed carrier seamed at `theta`, spanning both patches axially.
        let start_direction = x_reference
            .scale(theta.cos())
            .add(y_reference.scale(theta.sin()));
        let generatrix = make_line(
            support
                .origin
                .add(support.axis.scale(axial_range[0]))
                .add(start_direction.scale(support.radius_at(axial_range[0]))),
            support
                .origin
                .add(support.axis.scale(axial_range[1]))
                .add(start_direction.scale(support.radius_at(axial_range[1]))),
        )
        .or_refuse(KernelStage::Sew, "healing.face_merge")?;
        let surface = make_revolution(
            support.origin,
            support.axis,
            &generatrix,
            std::f64::consts::TAU,
        )
        .or_refuse(KernelStage::Sew, "make_revolution")?;
        let (u_domain, v_domain) = surface_domains(&surface)?;
        let (u_mid, v_mid) = (
            (u_domain[0] + u_domain[1]) / 2.0,
            (v_domain[0] + v_domain[1]) / 2.0,
        );
        let sample = surface
            .evaluate(u_mid, v_mid)
            .or_refuse(KernelStage::Sew, "healing.face_merge")?;
        let geometric_normal = surface
            .normal(u_mid, v_mid)
            .or_refuse(KernelStage::Sew, "healing.face_merge")?;
        let delta = sample.sub(support.origin);
        let radial = delta.sub(support.axis.scale(delta.dot(support.axis)));
        let Ok(radial) = radial.normalized() else {
            continue;
        };
        let same_sense = geometric_normal.dot(radial).signum() == support.outward_radial_sign;
        let v_of = |axial: f64| {
            v_domain[0]
                + (axial - axial_range[0]) / (axial_range[1] - axial_range[0])
                    * (v_domain[1] - v_domain[0])
        };

        // Leftover uses: a shared edge off the seam line is cancelled; one on
        // it stays, both ways, as the merged face's seam.
        let mut remaining = Vec::new();
        for (index, (_, coedge)) in uses.iter().enumerate() {
            let seam_line = on_seam(index);
            if shared_edges.contains(&coedge.edge_id) && !seam_line {
                continue;
            }
            let edge = edges[&coedge.edge_id];
            let mut coedge = coedge.clone();
            let mut curve = trimmed_curve(&edge.curve, edge.t0, edge.t1)?;
            if !coedge.forward {
                curve = curve.reversed().or_refuse(KernelStage::Sew, "reversed")?;
            }
            if seam_line {
                // The material lies to the LEFT of a same-sense loop's
                // traversal in uv (parameter-space area positive) and to the
                // right of an opposite-sense one. A seam-line trim running
                // +v with material on its left is the domain's far side
                // (u = u1); running -v, its near side (u = u0).
                let [c0, c1] = curve.domain().or_refuse(KernelStage::Sew, "domain")?;
                let start = curve.evaluate(c0).or_refuse(KernelStage::Sew, "evaluate")?;
                let end = curve.evaluate(c1).or_refuse(KernelStage::Sew, "evaluate")?;
                let rising = end.sub(start).dot(support.axis) > 0.0;
                let far_side = rising == same_sense;
                let u = if far_side { u_domain[1] } else { u_domain[0] };
                // The trim carries the edge's OWN parameterisation: the
                // axial coordinate is an affine functional of position, so
                // mapping each control point (dehomogenised) and keeping the
                // degree, knots and weights reproduces v(t) exactly. A
                // two-point line assumed the edge ran its axis at constant
                // speed, which a spline tube's straight Hermite piece does
                // not (max deviation 0.5 at the validator, 2026-10-13).
                let origin_axial = support.origin.dot(support.axis);
                let control_points = curve
                    .control_points
                    .iter()
                    .map(|point| {
                        let w = point.w;
                        let axial = Vec3::new(point.x / w, point.y / w, point.z / w)
                            .dot(support.axis)
                            - origin_axial;
                        Vec4 { x: u * w, y: v_of(axial) * w, z: 0.0, w }
                    })
                    .collect();
                coedge.pcurve = NurbsCurve::new(curve.degree, curve.knots.clone(), control_points)
                    .or_refuse(KernelStage::Sew, "NurbsCurve::new")?;
            } else {
                // The kernel's fit, with its report read: a station standing
                // off the carrier (`off_surface`) is an edge this carrier
                // does not hold — the projector folds such a station onto
                // the carrier's boundary and the face becomes the wrong
                // region on a body `validate()` passes — and a residual over
                // the band is a trim that misses its edge between stations.
                let fit = match crate::fit_pcurve_on_surface(&surface, &curve) {
                    Ok(fit) => fit,
                    Err(_) => continue 'candidate,
                };
                if fit.report.off_surface > band || fit.report.residual > band {
                    if debug {
                        eprintln!(
                            "merge {}x{}: full-turn seam {theta:.4}: edge {} stands {:.3e} off the carrier, fit residual {:.3e} (band {band:.3e})",
                            older.id, newer.id, coedge.edge_id, fit.report.off_surface, fit.report.residual
                        );
                    }
                    continue 'candidate;
                }
                coedge.pcurve = fit.curve;
            }
            remaining.push(coedge);
        }
        let space = SharedParameterSpace { surface: &surface, weld };
        dissolve_slits(&mut remaining, edges, &space);
        if debug {
            for coedge in &remaining {
                let stations = pcurve_stations(coedge)
                    .map(|[a, m, b]| format!("({:.4},{:.4})->({:.4},{:.4})->({:.4},{:.4})", a.x, a.y, m.x, m.y, b.x, b.y))
                    .unwrap_or_default();
                eprintln!(
                    "  seam {theta:.4} use coedge {} edge {} fwd={} shared={} same_sense={same_sense} uv {stations}",
                    coedge.id,
                    coedge.edge_id,
                    coedge.forward,
                    shared_edges.contains(&coedge.edge_id)
                );
            }
        }
        let Some(mut loops) = walk_cycles(remaining, edges, Some(&space)) else {
            if debug {
                eprintln!(
                    "merge {}x{}: full-turn seam {theta:.4}: walk undetermined",
                    older.id, newer.id
                );
            }
            continue;
        };
        if loops.is_empty() {
            continue;
        }
        // Every loop must CLOSE in the carrier's parameter space: the walk
        // closes a cycle on vertex identity when nothing else leaves its
        // end, which on a seamed carrier accepts a full circle running one
        // period from its own vertex, or a ring whose own seam pair (off the
        // chosen seam) just dissolved as a slit. The area oracles below
        // integrate per pcurve and cannot see the grouping.
        let closed = loops.iter().all(|loop_record| {
            let count = loop_record.coedges.len();
            (0..count).all(|index| {
                let next = &loop_record.coedges[(index + 1) % count];
                match (
                    pcurve_stations(&loop_record.coedges[index]),
                    pcurve_stations(next),
                ) {
                    (Some(here), Some(there)) => space.coincide(here[2], there[0]),
                    _ => false,
                }
            })
        });
        if !closed {
            if debug {
                eprintln!(
                    "merge {}x{}: full-turn seam {theta:.4}: a loop is open in parameter space",
                    older.id, newer.id
                );
            }
            continue;
        }
        if debug {
            for loop_record in &loops {
                eprintln!(
                    "  seam {theta:.4} loop {:?}",
                    loop_record.coedges.iter().map(|c| (c.edge_id, c.forward)).collect::<Vec<_>>()
                );
            }
        }
        loops.sort_by(|first, second| {
            let area = |loop_record: &LoopRecord| {
                parameter_space_area(&FaceRecord {
                    id: older.id,
                    surface: surface.clone(),
                    same_sense,
                    loops: vec![loop_record.clone()],
                    name: None,
                })
                .map(f64::abs)
            };
            match (area(first), area(second)) {
                (Ok(a), Ok(b)) => b.total_cmp(&a),
                _ => std::cmp::Ordering::Equal,
            }
        });
        let merged = FaceRecord {
            id: older.id,
            surface,
            same_sense,
            loops,
            name: older.name.clone(),
        };
        // Every trim must lie on its edge by the validator's own reading;
        // a candidate that fails here falls through and the pair stays,
        // instead of the refusal surfacing from the closing validation as a
        // feature failure (the spline tube, 2026-10-13).
        let mut worst_trim = 0.0f64;
        for coedge in merged.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
            let edge = edges[&coedge.edge_id];
            let error = crate::topology::coedge_error_floored(
                &merged.surface,
                &coedge.pcurve,
                &edge.curve,
                edge,
                coedge.forward,
                pcurve_limit,
            )
            .unwrap_or(f64::INFINITY);
            worst_trim = worst_trim.max(error);
        }
        if worst_trim > pcurve_limit {
            if debug {
                eprintln!(
                    "merge {}x{}: full-turn seam {theta:.4}: a trim is {worst_trim:.6} off its edge (limit {pcurve_limit:.6})",
                    older.id, newer.id
                );
            }
            continue;
        }
        let area =
            parameter_space_area(&merged).or_refuse(KernelStage::Sew, "parameter_space_area")?;
        if area.abs() <= tolerance * tolerance || area.is_sign_positive() != merged.same_sense {
            if debug {
                eprintln!(
                    "merge {}x{}: full-turn seam {theta:.4}: parameter area {area:.3e} vs same_sense {same_sense}",
                    older.id, newer.id
                );
            }
            continue;
        }
        // The merged face must reproduce the pieces' combined 3D area and
        // their combined volume term about the origin. The bar is what the
        // admitted trims can move: `band` off their edges along the whole
        // boundary (and that much times the farthest point for the volume
        // term), plus the quadrature's drift. A 5e-3 share of the area let
        // a 0.24 sliver through (BadBoolean, 2026-10-13); the volume term
        // sees a region of the right area in the wrong place, which the
        // area cannot.
        let actual = face_area(&merged).or_refuse(KernelStage::Sew, "face_area")?;
        let area_bar = band * perimeter + 1e-9 * expected_area.abs();
        if (actual - expected_area).abs() > area_bar {
            if debug {
                eprintln!(
                    "merge {}x{}: full-turn seam {theta:.4}: area {actual:.9} vs expected {expected_area:.9} (bar {area_bar:.3e})",
                    older.id, newer.id
                );
            }
            continue;
        }
        let actual_term =
            face_volume_contribution(&merged).or_refuse(KernelStage::Sew, "face_volume_contribution")?;
        let reach = bbox_lo.length().max(bbox_hi.length());
        let term_bar = band * perimeter * reach / 3.0 + 1e-9 * expected_term.abs().max(expected_area.abs());
        if (actual_term - expected_term).abs() > term_bar {
            if debug {
                eprintln!(
                    "merge {}x{}: full-turn seam {theta:.4}: volume term {actual_term:.9} vs expected {expected_term:.9} (bar {term_bar:.3e})",
                    older.id, newer.id
                );
            }
            continue;
        }
        if debug {
            eprintln!(
                "merge {}x{}: full-turn MERGE at seam {theta:.4}, {} loop(s); area {actual:.9} vs {expected_area:.9} (bar {area_bar:.3e}), volume term {actual_term:.9} vs {expected_term:.9} (bar {term_bar:.3e})",
                older.id,
                newer.id,
                merged.loops.len()
            );
        }
        return Ok(Some(merged));
    }
    Ok(None)
}


pub fn try_merge_connected_group(
    faces: &[FaceRecord],
    edges: &HashMap<u64, &EdgeRecord>,
    tolerance: f64,
    same_carrier_area_tolerance_ratio: f64,
    keep_unmerged: &[String],
) -> Result<Option<(Vec<usize>, FaceRecord)>, KernelRefusal> {
    for seed in 0..faces.len() {
        // A pinned face never seeds or joins a merge group.
        if face_is_pinned(&faces[seed], keep_unmerged) {
            continue;
        }
        let mut component = [seed].into_iter().collect::<HashSet<_>>();
        loop {
            let mut changed = false;
            for candidate in 0..faces.len() {
                if component.contains(&candidate)
                    || face_is_pinned(&faces[candidate], keep_unmerged)
                    || faces[candidate].same_sense != faces[seed].same_sense
                    || !same_surface(&faces[candidate].surface, &faces[seed].surface, 1e-7)
                {
                    continue;
                }
                let candidate_uses = faces[candidate]
                    .loops
                    .iter()
                    .flat_map(|loop_record| &loop_record.coedges);
                let adjacent = candidate_uses.into_iter().any(|candidate_use| {
                    !edges[&candidate_use.edge_id].degenerate
                        && component.iter().any(|member| {
                            faces[*member]
                                .loops
                                .iter()
                                .flat_map(|loop_record| &loop_record.coedges)
                                .any(|member_use| {
                                    member_use.edge_id == candidate_use.edge_id
                                        && member_use.forward != candidate_use.forward
                                })
                        })
                });
                if adjacent {
                    component.insert(candidate);
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }
        if component.len() < 2 {
            continue;
        }

        let mut uses_by_edge = HashMap::<u64, Vec<CoedgeRecord>>::default();
        for index in &component {
            for coedge in faces[*index]
                .loops
                .iter()
                .flat_map(|loop_record| &loop_record.coedges)
            {
                uses_by_edge
                    .entry(coedge.edge_id)
                    .or_default()
                    .push(coedge.clone());
            }
        }
        if uses_by_edge.values().any(|uses| uses.len() > 2) {
            continue;
        }
        let internal = uses_by_edge
            .iter()
            .filter_map(|(edge_id, uses)| {
                (uses.len() == 2
                    && !edges[edge_id].degenerate
                    && uses[0].forward != uses[1].forward)
                    .then_some(*edge_id)
            })
            .collect::<HashSet<_>>();
        let remaining = uses_by_edge
            .into_iter()
            .filter(|(edge_id, _)| !internal.contains(edge_id))
            .flat_map(|(_, uses)| uses)
            .collect::<Vec<_>>();
        let space = SharedParameterSpace {
            surface: &faces[seed].surface,
            weld: crate::tolerance::assembler_weld(tolerance),
        };
        let Some(mut loops) = walk_cycles(remaining, edges, Some(&space)) else {
            continue;
        };
        if loops.is_empty() {
            continue;
        }
        loops.sort_by(|first, second| {
            let area = |loop_record: &LoopRecord| {
                parameter_space_area(&FaceRecord {
                    id: faces[seed].id,
                    surface: faces[seed].surface.clone(),
                    same_sense: faces[seed].same_sense,
                    loops: vec![loop_record.clone()],
                    name: None,
                })
                .map(f64::abs)
            };
            match (area(first), area(second)) {
                (Ok(a), Ok(b)) => b.total_cmp(&a),
                _ => std::cmp::Ordering::Equal,
            }
        });
        let merged = FaceRecord {
            id: faces[seed].id,
            surface: faces[seed].surface.clone(),
            same_sense: faces[seed].same_sense,
            loops,
            name: faces[seed].name.clone(),
        };
        let expected = component
            .iter()
            .map(|index| parameter_space_area(&faces[*index]))
            .collect::<Result<Vec<_>, _>>()
            .or_refuse(KernelStage::Sew, "healing.face_merge")?
            .into_iter()
            .sum::<f64>();
        let actual =
            parameter_space_area(&merged).or_refuse(KernelStage::Sew, "parameter_space_area")?;
        let area_tolerance = 1e-9f64.max(expected.abs() * same_carrier_area_tolerance_ratio);
        if (actual - expected).abs() > area_tolerance
            || (actual.abs() > 1e-12 && actual.is_sign_positive() != merged.same_sense)
        {
            continue;
        }
        let mut indices = component.into_iter().collect::<Vec<_>>();
        indices.sort_unstable();
        return Ok(Some((indices, merged)));
    }
    Ok(None)
}

/// A face is PINNED out of the merge when its `name` contains any substring in
/// `keep_unmerged`: it never coalesces with a neighbour (in any merge lane) and
/// is emitted unchanged. An empty `keep_unmerged` pins nothing — the historical
/// behavior.
fn face_is_pinned(face: &FaceRecord, keep_unmerged: &[String]) -> bool {
    match &face.name {
        Some(name) => keep_unmerged
            .iter()
            .any(|needle| name.contains(needle.as_str())),
        None => false,
    }
}

// Pairwise merge driver for one shell.
//
// `try_merge_pair` returns `None` for any two faces that share no
// non-degenerate edge, so the only candidates are edge-adjacent pairs; they
// are kept in a set ordered by the faces' original positions and evaluated
// smallest first. Faces stay in their original slots (a merged face keeps
// the lower slot, the absorbed face's slot is emptied), so that order never
// shifts. A rejected pair is dropped for good: `try_merge_pair` is a pure
// function of the two face records and the constant edge map, and a pair is
// re-queued only when one of its faces changes. Hence each accepted merge is
// the lexicographically first accepting pair over all faces — the same pair
// the former full rescan found — and the result is the same face set, in
// the same order, reached without re-examining every pair per merge.
thread_local! {
    /// Pairs [`try_merge_pair`] declined, by [`pair_identity`]: everything the
    /// pair test reads. A boolean hands the face merge every edge-adjacent
    /// pair of its result, and all but the pairs it touched are the pairs the
    /// boolean before it declined (a bore's two half-turn walls reach the
    /// full-turn lane and stay apart, each time).
    static DECLINED_PAIRS: std::cell::RefCell<HashSet<[u64; 2]>> = std::cell::RefCell::new(HashSet::default());
    static DECLINES_SERVED: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

thread_local! {
    /// Partial-turn area checks the boundary reading decided, and those it
    /// handed to the surface integration, since the thread started.
    static BOUNDARY_AREA_CHECKS: std::cell::Cell<(usize, usize)> = const { std::cell::Cell::new((0, 0)) };
}

/// `(decided, handed on)` by [`boundary_areas_agree`] since the thread started.
pub fn boundary_area_checks() -> (usize, usize) {
    BOUNDARY_AREA_CHECKS.with(|counts| counts.get())
}

/// `BREP_MERGE_AREA_BOUNDARY` (default on; `=0` restores the surface integration): the partial-turn lane's area
/// check reads the three areas as boundary integrals first
/// ([`translational_boundary_area`]) and integrates over the surfaces only
/// when that reading cannot admit the merge.
fn boundary_area_check_on() -> bool {
    switch!("BREP_MERGE_AREA_BOUNDARY", true)
}

/// How far below the area check's 5e-3 the boundary reading must find the
/// merged face's area from the two parts' before it admits the merge unread
/// by the surface integration: a tenth of the bar. The boundary reading is
/// itself held to [`BOUNDARY_AREA_SETTLED`], four orders tighter.
const BOUNDARY_AREA_ADMIT: f64 = 5e-4;

/// The relative agreement between the boundary reading's two resolutions
/// below which it is taken as settled.
const BOUNDARY_AREA_SETTLED: f64 = 1e-7;

/// Whether the boundary reading admits `merged` as the two parts' combined
/// area: all three faces read, and the merged area within
/// [`BOUNDARY_AREA_ADMIT`] of the sum. `false` decides nothing; the caller
/// then integrates as it always did, so a merge is never declined here.
fn boundary_areas_agree(older: &FaceRecord, newer: &FaceRecord, merged: &FaceRecord) -> bool {
    if !boundary_area_check_on() {
        return false;
    }
    let agreed = (|| {
        let expected = translational_boundary_area(older)? + translational_boundary_area(newer)?;
        let actual = translational_boundary_area(merged)?;
        Some((actual - expected).abs() <= expected.abs().max(1e-9) * BOUNDARY_AREA_ADMIT)
    })()
    .unwrap_or(false);
    BOUNDARY_AREA_CHECKS.with(|counts| {
        let (decided, handed_on) = counts.get();
        counts.set(if agreed { (decided + 1, handed_on) } else { (decided, handed_on + 1) });
    });
    agreed
}

/// The widest ratio between a carrier's u weights the boundary reading
/// accepts.
const BOUNDARY_CARRIER_WEIGHT_RATIO: f64 = 4.0;

const BOUNDARY_GAUSS_X: [f64; 4] = [0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363];
const BOUNDARY_GAUSS_W: [f64; 4] = [0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];

/// The area of a face on a TRANSLATIONAL carrier, `S(u, v) = C(u) + s(v) D`
/// with `s` linear (a cylinder patch, a linear sweep), read on its trim
/// boundary alone. The area element there is `g(u) du dv` with
/// `g(u) = |C'(u) x D| s'`, a function of `u` only, so by Green's theorem
/// the area inside the loops is `-∮ v g(u) du`: one carrier derivative per
/// boundary station and no cell of the surface. `v` is read from the
/// domain's start, so the sum does not cancel against an offset of the
/// parameterization. Each joint that misses is closed by its straight
/// chord, as the trim polygons close it.
///
/// `None` (the caller integrates over the surface) unless every condition
/// the identity needs holds: the carrier is degree 1 across two control
/// columns that differ by one vector with equal weights, its u weights
/// within [`BOUNDARY_CARRIER_WEIGHT_RATIO`] of one another; it is closed in
/// neither direction, so no loop steps a seam; every pcurve is polynomial
/// (equal weights); every boundary station lies inside the carrier's domain; and the reading at eight stations per
/// pcurve span (cut where it crosses a knot line of the carrier, across
/// which `g` has a kink) agrees with the reading at sixteen to
/// [`BOUNDARY_AREA_SETTLED`].
fn translational_boundary_area(face: &FaceRecord) -> Option<f64> {
    let surface = &face.surface;
    if surface.degree_v != 1 || surface.control_points.len() < 2 || surface.knots_v.len() != 4 {
        return None;
    }
    let closed = surface.closed_directions().ok()?;
    if closed != (false, false) && !(boundary_area_closed_on() && loops_close_in_the_chart(face)?) {
        return None;
    }
    // One sweep vector, equal weights across each row, and along u weights
    // no further apart than a circular arc's (a span of 120 degrees weighs
    // its middle control 1/2): a carrier re-weighted beyond that can gather
    // g next to a knot, where no fixed rule finds it.
    let mut sweep: Option<Vec3> = None;
    let mut scale = 0.0f64;
    let (mut lightest, mut heaviest) = (f64::INFINITY, 0.0f64);
    for row in &surface.control_points {
        let [low, high] = row.as_slice() else { return None };
        if !(low.w > 0.0) || low.w != high.w {
            return None;
        }
        lightest = lightest.min(low.w);
        heaviest = heaviest.max(low.w);
        let (low, high) = (low.point().ok()?, high.point().ok()?);
        scale = scale.max(low.length()).max(high.length());
        let step = high.sub(low);
        match sweep {
            None => sweep = Some(step),
            Some(first) if step.sub(first).length() <= 1e-12 * scale.max(first.length()) => {}
            Some(_) => return None,
        }
    }
    let sweep = sweep?;
    if !(sweep.length() > 0.0) || heaviest > lightest * BOUNDARY_CARRIER_WEIGHT_RATIO {
        return None;
    }
    let [u0, u1] = surface.domain_u().ok()?;
    let [v0, v1] = surface.domain_v().ok()?;
    let (slack_u, slack_v) = ((u1 - u0) * 1e-9, (v1 - v0) * 1e-9);
    // The carrier's u knot lines: g has a kink across each, so a pcurve span
    // is cut where it crosses one.
    let mut levels = vec![u0];
    levels.extend(crate::curve::interior_knots(&surface.knots_u, surface.degree_u));
    levels.push(u1);
    // g(u): the carrier's u derivative on the first column crossed with the
    // sweep, per unit v.
    let density = |u: f64| -> Option<f64> {
        let (_, along, _) = surface.deriv1(u, v0).ok()?;
        Some(along.cross(sweep).length() / (v1 - v0))
    };
    // -∫ v g(u) du along one parameter-plane path, at `panels` eight-point
    // panels; `path(t)` returns `(u, v, du/dt)` on [a, b].
    let path_integral = |path: &dyn Fn(f64) -> Option<(f64, f64, f64)>, a: f64, b: f64, panels: usize| -> Option<f64> {
        let mut total = 0.0;
        let width = (b - a) / panels as f64;
        for panel in 0..panels {
            let middle = a + width * (panel as f64 + 0.5);
            let half = width * 0.5;
            for (x, w) in BOUNDARY_GAUSS_X.iter().zip(&BOUNDARY_GAUSS_W) {
                for side in [-1.0, 1.0] {
                    let (u, v, du) = path(middle + side * half * x)?;
                    if u < u0 - slack_u || u > u1 + slack_u || v < v0 - slack_v || v > v1 + slack_v {
                        return None;
                    }
                    total -= w * half * (v - v0) * density(u.clamp(u0, u1))? * du;
                }
            }
        }
        Some(total)
    };
    let read = |panels: usize| -> Option<f64> {
        let mut area = 0.0;
        for loop_record in &face.loops {
            let count = loop_record.coedges.len();
            for (index, coedge) in loop_record.coedges.iter().enumerate() {
                let pcurve = &coedge.pcurve;
                // A rational pcurve can gather its whole sweep next to one
                // end, where no fixed rule finds it: only polynomial trims
                // are read.
                let weight = pcurve.control_points.first()?.w;
                if pcurve.control_points.iter().any(|control| control.w != weight) {
                    return None;
                }
                let [start, end] = pcurve.domain().ok()?;
                let mut breaks = vec![start];
                breaks.extend(crate::curve::interior_knots(&pcurve.knots, pcurve.degree));
                breaks.push(end);
                let breaks = crate::mass_properties::split_at_surface_breaks(pcurve, breaks, &levels, u1 - u0, true, false).ok()?;
                let along = |t: f64| -> Option<(f64, f64, f64)> {
                    let (point, tangent) = pcurve.deriv1(t).ok()?;
                    Some((point.x, point.y, tangent.x))
                };
                for pair in breaks.windows(2) {
                    area += path_integral(&along, pair[0], pair[1], panels)?;
                }
                // The joint to the next coedge, closed by its chord.
                let next = &loop_record.coedges[(index + 1) % count].pcurve;
                let here = pcurve.evaluate(end).ok()?;
                let there = next.evaluate(next.domain().ok()?[0]).ok()?;
                if here.x != there.x || here.y != there.y {
                    let chord = |t: f64| -> Option<(f64, f64, f64)> {
                        Some((here.x + (there.x - here.x) * t, here.y + (there.y - here.y) * t, there.x - here.x))
                    };
                    let mut cuts = vec![0.0];
                    if there.x != here.x {
                        let mut crossings: Vec<f64> = levels.iter().map(|level| (level - here.x) / (there.x - here.x)).filter(|t| *t > 0.0 && *t < 1.0).collect();
                        crossings.sort_by(f64::total_cmp);
                        cuts.extend(crossings);
                    }
                    cuts.push(1.0);
                    for pair in cuts.windows(2) {
                        area += path_integral(&chord, pair[0], pair[1], panels)?;
                    }
                }
            }
        }
        Some(area.abs())
    };
    let (coarse, fine) = (read(1)?, read(2)?);
    ((fine - coarse).abs() <= fine.abs() * BOUNDARY_AREA_SETTLED && fine.is_finite()).then_some(fine)
}

/// `BREP_MERGE_AREA_BOUNDARY_CLOSED` (default on since 2026-11-19; `=0` leaves
/// every closed carrier to the surface integration): [`translational_boundary_area`]
/// also reads a face on a carrier closed in u (a full cylinder) when every
/// one of its loops closes in the carrier's own chart
/// ([`loops_close_in_the_chart`]).
fn boundary_area_closed_on() -> bool {
    switch!("BREP_MERGE_AREA_BOUNDARY_CLOSED", true)
}

/// Whether every loop of `face` closes in its carrier's parameter chart:
/// each coedge's pcurve ends within a billionth of the chart's width of
/// where the next one starts, in both parameters.
///
/// On a closed carrier that is what lets Green's theorem read the face on
/// its boundary as on an open one. A loop that winds around the closed
/// direction (a full-turn rim, whose end lies a period from its start) or
/// hops the carrier's implicit seam (one pcurve ends on one side of the
/// chart, the next starts on the other) has a joint a period wide; the chord
/// that closes a joint would cross the whole chart, and the surface
/// integral reads such faces on routes of their own (winding bands, caps,
/// walls, the unwrapped covering plane). Those are left to it: `Some(false)`.
/// A loop of plain joints bounds the region it encloses in the chart, which
/// the integral reads on its in-domain path.
fn loops_close_in_the_chart(face: &FaceRecord) -> Option<bool> {
    let [u0, u1] = face.surface.domain_u().ok()?;
    let [v0, v1] = face.surface.domain_v().ok()?;
    let (gap_u, gap_v) = ((u1 - u0) * 1e-9, (v1 - v0) * 1e-9);
    for loop_record in &face.loops {
        let count = loop_record.coedges.len();
        if count == 0 {
            return Some(false);
        }
        for (index, coedge) in loop_record.coedges.iter().enumerate() {
            let next = &loop_record.coedges[(index + 1) % count].pcurve;
            let here = coedge.pcurve.evaluate(coedge.pcurve.domain().ok()?[1]).ok()?;
            let there = next.evaluate(next.domain().ok()?[0]).ok()?;
            if !((here.x - there.x).abs() <= gap_u && (here.y - there.y).abs() <= gap_v) {
                return Some(false);
            }
        }
    }
    Some(true)
}

/// `BREP_MERGE_DECLINE_MEMO` (default on, `0` off): a pair whose content was declined
/// before is declined unread. Off under the reading memo's hatch
/// (`BREP_READING_MEMO=0`) and the merge's own trace (`BREP_DEBUG_MERGE`).
/// The most coedges a pair may hold, both faces together, for the decline
/// memo to read its identity.
const DECLINE_MEMO_COEDGES: usize = 32;

fn decline_memo_on() -> bool {
    switch!("BREP_MERGE_DECLINE_MEMO", true)
        && crate::reading_memo::memo_on()
        && brep_geometry::env_read::var_os("BREP_DEBUG_MERGE").is_none()
}

/// Drop every memoised decline (`reading_memo::clear`).
pub fn clear_decline_memo() {
    DECLINED_PAIRS.with(|memo| memo.borrow_mut().clear());
}

/// Declines served from the memo since the thread started.
pub fn declines_served() -> usize {
    DECLINES_SERVED.with(|served| served.get())
}

/// One face's content as the pair test reads it, ids apart: the carrier and
/// sense, and per loop each coedge's sense, pcurve and edge (curve, domain,
/// degenerate flag) in order.
fn face_merge_content(face: &FaceRecord, edges: &HashMap<u64, &EdgeRecord>) -> [u64; 2] {
    let mut lane = crate::mass_properties::TwoLane::new();
    crate::mass_properties::hash_surface(&mut lane, &face.surface);
    lane.bool(face.same_sense);
    lane.usize(face.loops.len());
    for loop_record in &face.loops {
        lane.usize(loop_record.coedges.len());
        for coedge in &loop_record.coedges {
            let edge = edges[&coedge.edge_id];
            lane.bool(coedge.forward);
            crate::mass_properties::hash_curve(&mut lane, &coedge.pcurve);
            crate::mass_properties::hash_curve(&mut lane, &edge.curve);
            lane.f64(edge.t0);
            lane.f64(edge.t1);
            lane.bool(edge.degenerate);
        }
    }
    lane.finish()
}

/// The identity of one ordered pair for the pair test: the two contents, the
/// two tolerances, and every coedge, edge and vertex id of the pair replaced
/// by its rank among the pair's ids of that kind (which uses share an edge or
/// a vertex, and every order between ids, without the ids themselves, which
/// an assembly mints anew).
fn pair_identity(
    contents: [[u64; 2]; 2],
    faces: [&FaceRecord; 2],
    edges: &HashMap<u64, &EdgeRecord>,
    tolerance: f64,
    same_carrier_area_tolerance_ratio: f64,
) -> [u64; 2] {
    let uses = || faces.into_iter().flat_map(|face| face.loops.iter().flat_map(|loop_record| &loop_record.coedges));
    let ranked = |mut ids: Vec<u64>| {
        ids.sort_unstable();
        ids.dedup();
        ids
    };
    let coedge_ids = ranked(uses().map(|coedge| coedge.id).collect());
    let edge_ids = ranked(uses().map(|coedge| coedge.edge_id).collect());
    let vertex_ids = ranked(
        uses()
            .flat_map(|coedge| {
                let edge = edges[&coedge.edge_id];
                [edge.start_vertex_id, edge.end_vertex_id]
            })
            .collect(),
    );
    let rank = |ids: &[u64], id: u64| ids.binary_search(&id).unwrap_or(usize::MAX);
    let mut lane = crate::mass_properties::TwoLane::new();
    for content in contents {
        lane.u64(content[0]);
        lane.u64(content[1]);
    }
    lane.f64(tolerance);
    lane.f64(same_carrier_area_tolerance_ratio);
    // The two process switches the pair test reads: a decline stored under
    // one setting is not the reading under the other.
    lane.bool(shared_trim_certificate_enabled());
    lane.bool(brep_geometry::env_read::var("BREP_FULL_TURN_MERGE").as_deref() == Ok("0"));
    lane.bool(boundary_area_check_on());
    for coedge in uses() {
        let edge = edges[&coedge.edge_id];
        lane.usize(rank(&coedge_ids, coedge.id));
        lane.usize(rank(&edge_ids, coedge.edge_id));
        lane.usize(rank(&vertex_ids, edge.start_vertex_id));
        lane.usize(rank(&vertex_ids, edge.end_vertex_id));
    }
    lane.finish()
}

struct PairMerger<'a> {
    /// Each slot's [`face_merge_content`], read on first use and dropped when
    /// a merge rebuilds the slot.
    contents: Vec<Option<[u64; 2]>>,
    slots: Vec<Option<FaceRecord>>,
    pinned: Vec<bool>,
    /// Each slot's operand faces (`(operand, face id)`), under
    /// [`keep_operand_splits_on`] or its trace: a merge of two slots holding
    /// different faces of one operand is a split the operand had and the
    /// boolean did not make. Empty when the caller cannot say.
    sources: Vec<Vec<(u8, u64)>>,
    edges: &'a HashMap<u64, &'a EdgeRecord>,
    /// Non-degenerate edge id → slots of the faces using it.
    uses: HashMap<u64, Vec<usize>>,
    /// Edge-adjacent pairs `(lower slot, higher slot)` not yet rejected.
    candidates: std::collections::BTreeSet<(usize, usize)>,
    /// Ids of the faces this merger built (the surviving id of each pair).
    merged_ids: Vec<u64>,
}

impl<'a> PairMerger<'a> {
    fn new(
        faces: Vec<FaceRecord>,
        edges: &'a HashMap<u64, &'a EdgeRecord>,
        keep_unmerged: &[String],
        sources: Option<&HashMap<u64, (u8, u64)>>,
    ) -> Self {
        let pinned = faces
            .iter()
            .map(|face| face_is_pinned(face, keep_unmerged))
            .collect::<Vec<_>>();
        let sources = faces
            .iter()
            .map(|face| sources.and_then(|sources| sources.get(&face.id)).map(|source| vec![*source]).unwrap_or_default())
            .collect();
        let mut merger = Self {
            sources,
            contents: vec![None; faces.len()],
            slots: faces.into_iter().map(Some).collect(),
            pinned,
            edges,
            uses: HashMap::default(),
            candidates: std::collections::BTreeSet::new(),
            merged_ids: Vec::new(),
        };
        for slot in 0..merger.slots.len() {
            merger.index_slot(slot);
        }
        merger
    }

    fn slot_edge_ids(&self, slot: usize) -> Vec<u64> {
        let Some(face) = &self.slots[slot] else {
            return Vec::new();
        };
        let mut ids = face
            .loops
            .iter()
            .flat_map(|loop_record| &loop_record.coedges)
            .map(|coedge| coedge.edge_id)
            .filter(|edge_id| !self.edges[edge_id].degenerate)
            .collect::<Vec<_>>();
        ids.sort_unstable();
        ids.dedup();
        ids
    }

    /// Register `slot`'s edges and queue it against every face already
    /// using one of them.
    fn index_slot(&mut self, slot: usize) {
        for edge_id in self.slot_edge_ids(slot) {
            let users = self.uses.entry(edge_id).or_default();
            for &other in users.iter() {
                if other != slot && !self.pinned[other] && !self.pinned[slot] {
                    self.candidates.insert((other.min(slot), other.max(slot)));
                }
            }
            users.push(slot);
        }
    }

    fn unindex_slot(&mut self, slot: usize) {
        for edge_id in self.slot_edge_ids(slot) {
            if let Some(users) = self.uses.get_mut(&edge_id) {
                users.retain(|user| *user != slot);
            }
        }
        self.candidates
            .retain(|(lower, higher)| *lower != slot && *higher != slot);
    }

    /// Perform up to `budget` merges; returns how many were made.
    fn run(
        &mut self,
        budget: usize,
        tolerance: f64,
        same_carrier_area_tolerance_ratio: f64,
    ) -> Result<usize, KernelRefusal> {
        let mut merged_count = 0;
        while merged_count < budget {
            let Some(&(lower, higher)) = self.candidates.iter().next() else {
                break;
            };
            self.candidates.remove(&(lower, higher));
            let (Some(older), Some(newer)) = (&self.slots[lower], &self.slots[higher]) else {
                continue;
            };
            // The identity walks every coedge of both faces, so it is read
            // only for a small pair: a face with a long boundary (a plate
            // around many holes) meets each neighbour in a pair the test
            // declines at once, more cheaply than the identity is hashed.
            let small = [older, newer].iter().map(|face| face.loops.iter().map(|loop_record| loop_record.coedges.len()).sum::<usize>()).sum::<usize>()
                <= DECLINE_MEMO_COEDGES;
            let identity = (small && decline_memo_on()).then(|| {
                let contents = [(lower, older), (higher, newer)]
                    .map(|(slot, face)| *self.contents[slot].get_or_insert_with(|| face_merge_content(face, self.edges)));
                pair_identity(contents, [older, newer], self.edges, tolerance, same_carrier_area_tolerance_ratio)
            });
            if identity.is_some_and(|identity| DECLINED_PAIRS.with(|memo| memo.borrow().contains(&identity))) {
                DECLINES_SERVED.with(|served| served.set(served.get() + 1));
                crate::reading_memo::note(true);
                continue;
            }
            let Some(merged) = try_merge_pair(
                older,
                newer,
                self.edges,
                tolerance,
                same_carrier_area_tolerance_ratio,
            )?
            else {
                if let Some(identity) = identity {
                    crate::reading_memo::note(false);
                    DECLINED_PAIRS.with(|memo| {
                        let mut memo = memo.borrow_mut();
                        if memo.len() >= crate::reading_memo::capacity() {
                            memo.clear();
                        }
                        memo.insert(identity);
                    });
                }
                continue;
            };
            if self.operand_split(lower, higher) && split_piece_names(older.name.as_deref(), newer.name.as_deref()) {
                KEPT_OPERAND_SPLITS.with(|kept| kept.set(kept.get() + 1));
                if keep_operand_splits_trace() {
                    eprintln!(
                        "BREP_BOOLEAN_KEEP_OPERAND_SPLITS {} {:?} / {:?}",
                        if keep_operand_splits_on() { "kept apart" } else { "would keep apart" },
                        older.name,
                        newer.name
                    );
                }
                if keep_operand_splits_on() {
                    continue;
                }
            }
            self.contents[lower] = None;
            self.contents[higher] = None;
            self.unindex_slot(higher);
            self.unindex_slot(lower);
            self.slots[higher] = None;
            let absorbed = std::mem::take(&mut self.sources[higher]);
            for source in absorbed {
                if !self.sources[lower].contains(&source) {
                    self.sources[lower].push(source);
                }
            }
            self.merged_ids.push(merged.id);
            self.slots[lower] = Some(merged);
            self.index_slot(lower);
            merged_count += 1;
        }
        Ok(merged_count)
    }

    fn into_faces(self) -> Vec<FaceRecord> {
        self.slots.into_iter().flatten().collect()
    }

    /// Whether `lower` and `higher` hold different faces of one operand.
    fn operand_split(&self, lower: usize, higher: usize) -> bool {
        self.sources[lower].iter().any(|&(operand, face)| {
            self.sources[higher].iter().any(|&(other_operand, other_face)| operand == other_operand && face != other_face)
        })
    }
}

/// Whether two faces' names say they are pieces a split made, which
/// [`keep_operand_splits_on`] keeps apart: one is `P:F:x` for a producer `F`
/// of this run's [`KeptProducersScope`] (a Split Face or Emboss feature saved
/// with its `keepPieces` marker) and the other is `P` (the rest of the face) or
/// `P:F:y` (another piece of it), fragment suffixes (`_1`) aside. Pieces of an
/// unmarked producer, pieces any other feature names that way, unnamed faces
/// and every other pair merge as before: the reach census of 2026-12-11 found a
/// same-operand rule alone firing on unnamed faces, gear teeth and hole
/// fragments, where the merge is the healing a later boolean is meant to do.
fn split_piece_names(older: Option<&str>, newer: Option<&str>) -> bool {
    KEPT_PRODUCERS.with(|producers| pieces_of_a_kept_producer(&producers.borrow(), older, newer))
}

fn pieces_of_a_kept_producer(producers: &BTreeSet<String>, older: Option<&str>, newer: Option<&str>) -> bool {
    let (Some(older), Some(newer)) = (older, newer) else {
        return false;
    };
    if producers.is_empty() {
        return false;
    }
    let (older, newer) = (without_fragment_suffix(older), without_fragment_suffix(newer));
    older != newer && (piece_beside(producers, older, newer) || piece_beside(producers, newer, older))
}

/// Whether `piece` is `P:F:x` for a producer `F` in `producers` and `other` is
/// `P` or `P:F:y`.
fn piece_beside(producers: &BTreeSet<String>, piece: &str, other: &str) -> bool {
    piece.match_indices(':').any(|(at, _)| {
        let (parent, rest) = (&piece[..at], &piece[at + 1..]);
        let Some((producer, tokens)) = rest.split_once(':') else {
            return false;
        };
        !tokens.is_empty()
            && producers.contains(producer)
            && (other == parent
                || other
                    .strip_prefix(parent)
                    .and_then(|tail| tail.strip_prefix(':'))
                    .and_then(|tail| tail.strip_prefix(producer))
                    .is_some_and(|tail| tail.len() > 1 && tail.starts_with(':')))
    })
}

/// `name` without its trailing fragment suffixes (`X_1_1` → `X`).
fn without_fragment_suffix(name: &str) -> &str {
    let mut name = name;
    while let Some((head, tail)) = name.rsplit_once('_') {
        if tail.is_empty() || !tail.bytes().all(|byte| byte.is_ascii_digit()) {
            break;
        }
        name = head;
    }
    name
}

thread_local! {
    static KEPT_PRODUCERS: std::cell::RefCell<BTreeSet<String>> = const { std::cell::RefCell::new(BTreeSet::new()) };
}

/// The ids of the features whose pieces [`keep_operand_splits_on`] keeps
/// apart, for the booleans run on this thread while the scope lives (a
/// history run sets it from its marked Split Face and Emboss features); the
/// previous set comes back when it drops, so a nested run restores its caller's.
pub struct KeptProducersScope {
    previous: BTreeSet<String>,
}

impl KeptProducersScope {
    pub fn enter(producers: BTreeSet<String>) -> Self {
        Self { previous: KEPT_PRODUCERS.with(|kept| kept.replace(producers)) }
    }
}

impl Drop for KeptProducersScope {
    fn drop(&mut self) {
        let previous = std::mem::take(&mut self.previous);
        KEPT_PRODUCERS.with(|kept| *kept.borrow_mut() = previous);
    }
}

/// `BREP_BOOLEAN_KEEP_OPERAND_SPLITS` (2026-12-10; default on
/// since 2026-12-11, kept as the kill switch): a boolean's face merge leaves
/// apart two faces that were different faces of ONE operand and pieces of one
/// face a marked Split Face or Emboss feature split ([`split_piece_names`]),
/// so those pieces keep their names and their split through a later boolean
/// that does not cut them. Fragments of one operand face (`X`, `X_1`),
/// same-surface faces of different operands, and the pieces of a Split Face or
/// Emboss saved before the marker existed merge as before. Read only where the
/// caller passes the fragments' sources (the boolean's merge).
pub fn keep_operand_splits_on() -> bool {
    crate::switch!(live "BREP_BOOLEAN_KEEP_OPERAND_SPLITS", true)
}

/// `BREP_BOOLEAN_KEEP_OPERAND_SPLITS_TRACE`: one stderr line per pair the
/// rule keeps apart, or would with the switch off (its reach census).
pub fn keep_operand_splits_trace() -> bool {
    crate::debug_flag!(live "BREP_BOOLEAN_KEEP_OPERAND_SPLITS_TRACE")
}

/// Whether the face merge should read the fragments' sources at all: only
/// while a [`KeptProducersScope`] names a producer, so a run without a marked
/// Split Face or Emboss feature pays nothing.
pub fn keep_operand_splits_read() -> bool {
    (keep_operand_splits_on() || keep_operand_splits_trace()) && KEPT_PRODUCERS.with(|producers| !producers.borrow().is_empty())
}

thread_local! {
    static KEPT_OPERAND_SPLITS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// Pairs [`keep_operand_splits_on`] kept apart (or would have) on this thread.
pub fn kept_operand_splits() -> usize {
    KEPT_OPERAND_SPLITS.with(std::cell::Cell::get)
}

/// Merge adjacent fragments that retain the exact same carrier surface.
///
/// Every shared edge is cancelled in opposite directions and the remaining
/// coedges are stitched into outer/hole cycles without refitting geometry.
fn merge_same_surface_faces_impl(
    solid: &BrepSolid,
    tolerance: f64,
    validate: bool,
    same_carrier_area_tolerance_ratio: f64,
    keep_unmerged: &[String],
    validation_scope: Option<&HashSet<u64>>,
    sources: Option<&HashMap<u64, (u8, u64)>>,
) -> Result<BrepSolid, KernelRefusal> {
    let mut result = solid.clone();
    let mut merged_ids: Vec<u64> = Vec::new();
    // `result.edges` is not touched until the retain below, so the id map is
    // built once; every candidate pair sees the same edge records.
    let edges = result
        .edges
        .iter()
        .map(|edge| (edge.id, edge))
        .collect::<HashMap<_, _>>();
    for shell in &mut result.shells {
        loop {
            if !validate {
                if let Some((indices, merged)) = try_merge_connected_group(
                    &shell.faces,
                    &edges,
                    tolerance,
                    same_carrier_area_tolerance_ratio,
                    keep_unmerged,
                )? {
                    let first = indices[0];
                    shell.faces[first] = merged;
                    for index in indices.into_iter().skip(1).rev() {
                        shell.faces.remove(index);
                    }
                    continue;
                }
            }
            // The validating lane has no group phase, so it drains every pair
            // merge in one pass; the open lane merges one pair, then offers
            // the changed shell to the group phase again, exactly as before.
            let budget = if validate { usize::MAX } else { 1 };
            let mut merger = PairMerger::new(
                std::mem::take(&mut shell.faces),
                &edges,
                keep_unmerged,
                sources,
            );
            let merged = merger.run(budget, tolerance, same_carrier_area_tolerance_ratio);
            merged_ids.extend(merger.merged_ids.iter().copied());
            shell.faces = merger.into_faces();
            if merged? == 0 || validate {
                break;
            }
        }
    }
    // The validation reads the geometry of the caller's scope and of every
    // face this merge built; a face outside both left this pass as it came.
    let validation_scope = validation_scope.map(|scope| {
        let mut scope = scope.clone();
        scope.extend(merged_ids);
        scope
    });
    finish_merge(solid, result, validate, validation_scope.as_ref())
}

/// Merge each face in `absorbed` into an edge-adjacent face outside `absorbed`
/// that rides the same carrier — the pair [`merge_same_surface_faces`] would
/// merge, at the same `tolerance` — and nothing else.
///
/// The absorbing face keeps its id, its name and its slot in the shell, and
/// its carrier is the frame the merged face is built on; a face in `absorbed`
/// that shares a carrier with no such neighbour is left as it was. Two faces
/// outside `absorbed` are never merged with each other, however cosurface: the
/// caller is naming whose material a face is, not normalizing the solid, so a
/// coplanar pair the document kept apart stays apart. The result passes the
/// validating merge's Euler and `validate()` checks or the call refuses.
pub fn absorb_faces_into_carriers(
    solid: &BrepSolid,
    tolerance: f64,
    absorbed: &HashSet<u64>,
) -> Result<BrepSolid, KernelRefusal> {
    let mut result = solid.clone();
    let edges = result
        .edges
        .iter()
        .map(|edge| (edge.id, edge))
        .collect::<HashMap<_, _>>();
    let edge_ids = |face: &FaceRecord| -> HashSet<u64> {
        face.loops
            .iter()
            .flat_map(|loop_record| &loop_record.coedges)
            .map(|coedge| coedge.edge_id)
            .filter(|edge_id| !edges[edge_id].degenerate)
            .collect()
    };
    for shell in &mut result.shells {
        'merge: loop {
            for inner in 0..shell.faces.len() {
                if !absorbed.contains(&shell.faces[inner].id) {
                    continue;
                }
                let inner_edges = edge_ids(&shell.faces[inner]);
                for outer in 0..shell.faces.len() {
                    if outer == inner
                        || absorbed.contains(&shell.faces[outer].id)
                        || edge_ids(&shell.faces[outer]).is_disjoint(&inner_edges)
                    {
                        continue;
                    }
                    let Some(merged) =
                        try_merge_pair(&shell.faces[outer], &shell.faces[inner], &edges, tolerance, 1e-7)?
                    else {
                        continue;
                    };
                    shell.faces[outer] = merged;
                    shell.faces.remove(inner);
                    continue 'merge;
                }
            }
            break;
        }
    }
    finish_merge(solid, result, true, None)
}

/// Rebuild the cone face `id` on one carrier holding all its trims, every trim
/// re-read from its 3D edge, with its apex pole stitched back. A blend end grows
/// such a face past its old chart. False when it is not a ruled cone patch or the
/// rebuilt face does not close.
pub fn recarry_cone_apex_face(solid: &mut BrepSolid, id: u64, tolerance: f64) -> Result<bool, KernelRefusal> {
    let Some(face) = solid.shells.iter().flat_map(|shell| &shell.faces).find(|face| face.id == id).cloned() else {
        return Ok(false);
    };
    let Some(support) = ruled_cylinder_support(&face, tolerance, true, true)? else {
        return Ok(false);
    };
    let edges = solid.edges.iter().map(|edge| (edge.id, edge)).collect::<HashMap<_, _>>();
    let mut apex = None;
    let mut loops = face.loops.clone();
    for loop_record in &mut loops {
        loop_record.coedges.retain(|coedge| {
            let pole = edges[&coedge.edge_id].degenerate;
            if pole && apex.is_none() {
                apex = Some(coedge.clone());
            }
            !pole
        });
    }
    let seed = {
        let Some(point) = loops.iter().flat_map(|l| &l.coedges).find_map(|coedge| {
            let edge = edges[&coedge.edge_id];
            let [a, b] = [edge.curve.evaluate(edge.t0).ok()?, edge.curve.evaluate(edge.t1).ok()?];
            let radial = |p: Vec3| { let d = p.sub(support.origin); d.sub(support.axis.scale(d.dot(support.axis))) };
            if radial(a).length() > radial(b).length() { Some(radial(a)) } else { Some(radial(b)) }
        }) else {
            return Ok(false);
        };
        point.normalized().or_refuse(KernelStage::Sew, "normalized")?
    };
    let y_reference = support.axis.cross(seed);
    let mut angles = Vec::new();
    let mut axial_range = [f64::INFINITY, f64::NEG_INFINITY];
    for coedge in loops.iter().flat_map(|l| &l.coedges) {
        let edge = edges[&coedge.edge_id];
        let curve = trimmed_curve(&edge.curve, edge.t0, edge.t1)?;
        let [c0, c1] = curve.domain().or_refuse(KernelStage::Sew, "domain")?;
        let hull = axial_hull(&curve, &support);
        axial_range[0] = axial_range[0].min(hull[0]);
        axial_range[1] = axial_range[1].max(hull[1]);
        for index in 0..=32 {
            let delta = curve.evaluate(c0 + (c1 - c0) * index as f64 / 32.0).or_refuse(KernelStage::Sew, "evaluate")?.sub(support.origin);
            let radial = delta.sub(support.axis.scale(delta.dot(support.axis)));
            if radial.length() > (support.radius * 1e-6).max(tolerance) {
                angles.push(radial.dot(y_reference).atan2(radial.dot(seed)).rem_euclid(std::f64::consts::TAU));
            }
        }
    }
    if angles.len() < 3 {
        return Ok(false);
    }
    angles.sort_by(f64::total_cmp);
    let (mut gap_start, mut largest) = (angles.len() - 1, angles[0] + std::f64::consts::TAU - angles[angles.len() - 1]);
    for index in 0..angles.len() - 1 {
        if angles[index + 1] - angles[index] > largest {
            largest = angles[index + 1] - angles[index];
            gap_start = index;
        }
    }
    let span = std::f64::consts::TAU - largest;
    if span <= tolerance || span >= std::f64::consts::TAU - 1e-6 {
        return Ok(false);
    }
    let start = angles[(gap_start + 1) % angles.len()];
    let direction = seed.scale(start.cos()).add(y_reference.scale(start.sin()));
    let end_radius = |axial: f64| { let radius = support.radius_at(axial); if radius.abs() <= tolerance { 0.0 } else { radius } };
    let at = |axial: f64| support.origin.add(support.axis.scale(axial)).add(direction.scale(end_radius(axial)));
    let generatrix = make_line(at(axial_range[0]), at(axial_range[1])).or_refuse(KernelStage::Sew, "healing.face_merge")?;
    let surface = make_revolution(support.origin, support.axis, &generatrix, span).or_refuse(KernelStage::Sew, "make_revolution")?;
    let (u_domain, v_domain) = surface_domains(&surface)?;
    let (mid_u, mid_v) = ((u_domain[0] + u_domain[1]) / 2.0, (v_domain[0] + v_domain[1]) / 2.0);
    let delta = surface.evaluate(mid_u, mid_v).or_refuse(KernelStage::Sew, "evaluate")?.sub(support.origin);
    let radial = delta.sub(support.axis.scale(delta.dot(support.axis))).normalized().or_refuse(KernelStage::Sew, "normalized")?;
    let same_sense = surface.normal(mid_u, mid_v).or_refuse(KernelStage::Sew, "normal")?.dot(radial).signum() == support.outward_radial_sign;
    let mut projected = reproject_loops(&surface, loops, &edges)?;
    if let Some(apex) = &apex {
        if !stitch_cone_apex(&surface, &mut projected, apex, &edges)? {
            return Ok(false);
        }
    }
    let rebuilt = FaceRecord { id, surface, same_sense, loops: projected, name: face.name.clone() };
    let area = parameter_space_area(&rebuilt).or_refuse(KernelStage::Sew, "parameter_space_area")?;
    if area.abs() <= tolerance * tolerance || area.is_sign_positive() != rebuilt.same_sense {
        return Ok(false);
    }
    drop(edges);
    for shell in &mut solid.shells {
        if let Some(slot) = shell.faces.iter_mut().find(|face| face.id == id) {
            *slot = rebuilt;
            return Ok(true);
        }
    }
    Ok(false)
}

/// Merge edge-adjacent faces of `group` that ride the same carrier — the
/// pairs [`merge_same_surface_faces`] would merge, at the same `tolerance`,
/// plus two lanes only a user's selection opts into: cone patches, and two
/// half-turn patches closing a ring on a shared axial edge (see
/// `MergeLanes`) — and nothing else: a face outside `group` is never touched,
/// however cosurface with a neighbour.
///
/// Cancelling a shared edge leaves its end vertices between two pieces of one
/// rim (the two half circles a split bore's halves each bounded); those
/// pieces are joined into one edge where they continue each other exactly
/// (`merge_curve_continuation_edges_at`, at those vertices only), so the merged
/// face carries the closed rims a face built whole carries.
///
/// The surviving face of each merged pair is the one in the lower shell slot;
/// it keeps its id and name. Returns the merged solid and, for every face id
/// of `group` (sorted, deduplicated), the pair `(face, carrier)` naming the
/// face that now carries it (itself when it did not merge). The result passes
/// the validating merge's Euler and `validate()` checks, scoped to the merged
/// faces, or the call refuses.
///
/// Push Face uses it to treat the halves of a split carrier the user selected
/// together (an imported bore written as two half cylinders) as the one face
/// the push moves: a half pushed alone can never meet its unmoved sibling.
pub fn merge_faces_within(
    solid: &BrepSolid,
    tolerance: f64,
    group: &[u64],
) -> Result<(BrepSolid, Vec<(u64, u64)>), KernelRefusal> {
    let group: HashSet<u64> = group.iter().copied().collect();
    let mut carried_by: Vec<(u64, u64)> = group.iter().map(|id| (*id, *id)).collect();
    carried_by.sort_unstable();
    let mut result = solid.clone();
    let edges = result
        .edges
        .iter()
        .map(|edge| (edge.id, edge))
        .collect::<HashMap<_, _>>();
    let edge_ids = |face: &FaceRecord| -> HashSet<u64> {
        face.loops
            .iter()
            .flat_map(|loop_record| &loop_record.coedges)
            .map(|coedge| coedge.edge_id)
            .filter(|edge_id| !edges[edge_id].degenerate)
            .collect()
    };
    let mut merged_ids: HashSet<u64> = HashSet::default();
    let mut cancelled_edges: HashSet<u64> = HashSet::default();
    // End vertices of the shared edges merged faces kept as their seams.
    let mut seam_vertices: HashSet<u64> = HashSet::default();
    for shell in &mut result.shells {
        'merge: loop {
            // Only the group's own slots are read: a 1 200-face import pays
            // for its four selected faces, not for every pair of the shell.
            let slots: Vec<usize> = (0..shell.faces.len())
                .filter(|slot| group.contains(&shell.faces[*slot].id))
                .collect();
            for (index, &lower) in slots.iter().enumerate() {
                let lower_edges = edge_ids(&shell.faces[lower]);
                for &higher in &slots[index + 1..] {
                    let higher_edges = edge_ids(&shell.faces[higher]);
                    if higher_edges.is_disjoint(&lower_edges) {
                        continue;
                    }
                    let lanes = MergeLanes {
                        cones: true,
                        shared_seam_ring: true,
                        seam_vertices: Some(&seam_vertices),
                        reseam: false,
                    };
                    let Some(mut merged) = try_merge_pair_lanes(
                        &shell.faces[lower],
                        &shell.faces[higher],
                        &edges,
                        tolerance,
                        1e-7,
                        lanes,
                    )?
                    else {
                        continue;
                    };
                    let survivor = shell.faces[lower].id;
                    let absorbed = shell.faces[higher].id;
                    merged.id = survivor;
                    merged.name = shell.faces[lower].name.clone();
                    let kept = edge_ids(&merged);
                    for edge_id in lower_edges.intersection(&higher_edges) {
                        if kept.contains(edge_id) {
                            let edge = edges[edge_id];
                            seam_vertices.insert(edge.start_vertex_id);
                            seam_vertices.insert(edge.end_vertex_id);
                        } else {
                            cancelled_edges.insert(*edge_id);
                        }
                    }
                    for (_, carrier) in carried_by.iter_mut() {
                        if *carrier == absorbed {
                            *carrier = survivor;
                        }
                    }
                    merged_ids.insert(survivor);
                    shell.faces[lower] = merged;
                    shell.faces.remove(higher);
                    continue 'merge;
                }
            }
            break;
        }
    }
    if merged_ids.is_empty() {
        return Ok((result, carried_by));
    }
    let joints: HashSet<u64> = cancelled_edges
        .iter()
        .flat_map(|edge_id| {
            let edge = edges[edge_id];
            [edge.start_vertex_id, edge.end_vertex_id]
        })
        .collect();
    let result = finish_merge(solid, result, true, Some(&merged_ids))?;
    if joints.is_empty() {
        return Ok((result, carried_by));
    }
    let result = crate::coalesce::merge_curve_continuation_edges_at(&result, tolerance, &joints)?;
    Ok((result, carried_by))
}

/// The tail every merge shares: drop the edges and vertices no face uses any
/// more and, on the validating lane, recount the genus and validate.
fn finish_merge(
    solid: &BrepSolid,
    mut result: BrepSolid,
    validate: bool,
    validation_scope: Option<&HashSet<u64>>,
) -> Result<BrepSolid, KernelRefusal> {
    // A merged face numbers its loops from 1 (`reproject_loops`,
    // `walk_cycles`), so two merged faces can share a loop id, which the
    // topology arena refuses ("duplicate loop wire id"): give repeats fresh ids.
    result.renumber_repeated_wire_ids();
    let used_edges = result
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .flat_map(|face| &face.loops)
        .flat_map(|loop_record| &loop_record.coedges)
        .map(|coedge| coedge.edge_id)
        .collect::<HashSet<_>>();
    result.edges.retain(|edge| used_edges.contains(&edge.id));
    let used_vertices = result
        .edges
        .iter()
        .flat_map(|edge| [edge.start_vertex_id, edge.end_vertex_id])
        .collect::<HashSet<_>>();
    result
        .vertices
        .retain(|vertex| used_vertices.contains(&vertex.id));
    if !validate {
        return Ok(result);
    }
    if brep_geometry::env_read::var("BREP_DEBUG_MERGE").is_ok() {
        let entry_faces: i64 = solid.shells.iter().map(|s| s.faces.len() as i64).sum();
        let entry_holes: i64 = solid
            .shells
            .iter()
            .flat_map(|s| &s.faces)
            .map(|f| f.loops.len().saturating_sub(1) as i64)
            .sum();
        let entry_edges = solid.edges.iter().filter(|e| !e.degenerate).count() as i64;
        let entry_used: std::collections::HashSet<u64> = solid
            .shells
            .iter()
            .flat_map(|s| &s.faces)
            .flat_map(|f| &f.loops)
            .flat_map(|l| &l.coedges)
            .map(|c| c.edge_id)
            .collect();
        eprintln!(
            "merge entry census: V={} E={entry_edges} (coedge-referenced {}) F={entry_faces} H={entry_holes} S={} stored_genus={}",
            solid.vertices.len(),
            entry_used.len(),
            solid.shells.len(),
            solid.genus
        );
    }
    let face_count = result
        .shells
        .iter()
        .map(|shell| shell.faces.len() as i64)
        .sum::<i64>();
    let hole_count = result.bounding_hole_count();
    let edge_count = result.edges.iter().filter(|edge| !edge.degenerate).count() as i64;
    // Count only LIVE vertices (referenced by a non-degenerate edge): the
    // merge removes edges and faces, orphaning vertices that then must not
    // participate in the Euler census — mirroring refresh_derived_genus
    // (boolean.rs). Counting stale vertices inflated V and rejected valid
    // merges as "non-integral genus" (the helmet report's final layer).
    let live_vertices: std::collections::HashSet<u64> = result
        .edges
        .iter()
        .filter(|edge| !edge.degenerate)
        .flat_map(|edge| [edge.start_vertex_id, edge.end_vertex_id])
        .collect();
    let vertex_count = result
        .vertices
        .iter()
        .filter(|vertex| live_vertices.contains(&vertex.id))
        .count() as i64;
    let euler = vertex_count - edge_count + face_count - hole_count;
    let numerator = result.shells.len() as i64 * 2 - euler;
    // Mirror validate()'s convention (topology.rs): the reduced V−E+F−H
    // formula does not model parameter-space POLE COLLAPSES reliably, so on a
    // complex carrying degenerate edges the parity check must not reject —
    // the helmet result holds 17 legitimate degenerate (pole) edges and its
    // odd numerator here is a formula artifact, not a defect; validate()
    // below performs the real integrity checks either way. With no
    // degenerate edges the strict behavior is unchanged.
    let has_degenerate = result.edges.iter().any(|edge| edge.degenerate);
    if numerator < 0 || numerator % 2 != 0 {
        if brep_geometry::env_read::var("BREP_DEBUG_MERGE").is_ok() {
            eprintln!(
                "merge euler reject: V={vertex_count} E={edge_count} F={face_count} H={hole_count} S={} euler={euler} numerator={numerator} degenerate={has_degenerate}",
                result.shells.len()
            );
        }
        if !has_degenerate
            || brep_geometry::env_read::var("BREP_MERGE_DEGENERATE_EULER_STRICT").as_deref() == Ok("1")
        {
            return Err(KernelRefusal::new(
                RefusalClass::NonIntegralGenus {
                    shells: result.shells.len() as u32,
                    euler: euler as i64,
                },
                KernelStage::Validate,
                "merge_same_surface_faces produced non-integral genus",
            ));
        }
    } else {
        result.genus = numerator / 2;
    }
    let issues = match validation_scope {
        Some(scope) => result.validate_scoped(scope),
        None => result.validate(),
    };
    if !issues.is_empty() {
        return Err(KernelRefusal::new(
            RefusalClass::DegenerateArrangement {
                open_edges: 0,
                issues: issues.len() as u32,
            },
            KernelStage::Validate,
            format!("merge_same_surface_faces produced invalid topology: {issues:?}"),
        ));
    }
    Ok(result)
}

/// Join every pair of faces the re-seam lane admits ([`MergeLanes::reseam`])
/// and nothing else, pair by pair: `(the body, (surviving face id, absorbed
/// face id) per join)`, or `None` when no pair joins or the joined body fails
/// the merge's closing Euler and `validate()` checks.
pub fn rejoin_seam_split_pairs(
    solid: &BrepSolid,
    tolerance: f64,
    keep_unmerged: &[String],
) -> Result<Option<(BrepSolid, Vec<(u64, u64)>)>, KernelRefusal> {
    let mut result = solid.clone();
    let edges = solid.edges.iter().map(|edge| (edge.id, edge)).collect::<HashMap<_, _>>();
    let lanes = MergeLanes { reseam: true, ..MergeLanes::default() };
    let mut joins = Vec::new();
    let edge_ids = |face: &FaceRecord| {
        face.loops
            .iter()
            .flat_map(|loop_record| &loop_record.coedges)
            .filter(|coedge| !edges[&coedge.edge_id].degenerate)
            .map(|coedge| coedge.edge_id)
            .collect::<HashSet<u64>>()
    };
    for shell in &mut result.shells {
        'restart: loop {
            for lower in 0..shell.faces.len() {
                let lower_edges = edge_ids(&shell.faces[lower]);
                for higher in lower + 1..shell.faces.len() {
                    let (older, newer) = (&shell.faces[lower], &shell.faces[higher]);
                    if older.same_sense != newer.same_sense
                        || face_is_pinned(older, keep_unmerged)
                        || face_is_pinned(newer, keep_unmerged)
                        || edge_ids(newer).is_disjoint(&lower_edges)
                        || !same_surface(&older.surface, &newer.surface, tolerance)
                    {
                        continue;
                    }
                    if let Some(merged) = try_merge_pair_lanes(older, newer, &edges, tolerance, 1e-7, lanes)? {
                        joins.push((older.id, newer.id));
                        shell.faces[lower] = merged;
                        shell.faces.remove(higher);
                        continue 'restart;
                    }
                }
            }
            break;
        }
    }
    if joins.is_empty() {
        return Ok(None);
    }
    match finish_merge(solid, result, true, None) {
        Ok(result) => Ok(Some((result, joins))),
        Err(_) => Ok(None),
    }
}

pub fn merge_same_surface_faces(
    solid: &BrepSolid,
    tolerance: f64,
) -> Result<BrepSolid, KernelRefusal> {
    merge_same_surface_faces_impl(solid, tolerance, true, 1e-7, &[], None, None)
}

/// [`merge_same_surface_faces_excluding`] whose closing validation reads
/// the geometry of the faces in `scope` and of the faces the merge built;
/// every pair still merges exactly as the plain call merges it (an operand's
/// own coplanar neighbours included: the 2026-10-10 census found a mesh
/// import whose five such pairs the boolean fuses). A boolean passes the
/// faces its operation touched and their neighbours
/// (`BooleanOptions::untouched_passthrough`); the rest were validated by the
/// assembler and left this pass as they came.
pub fn merge_same_surface_faces_scoped(
    solid: &BrepSolid,
    tolerance: f64,
    keep_unmerged: &[String],
    scope: &HashSet<u64>,
) -> Result<BrepSolid, KernelRefusal> {
    merge_same_surface_faces_impl(solid, tolerance, true, 1e-7, keep_unmerged, Some(scope), None)
}

/// Like [`merge_same_surface_faces`], but any face whose `name` CONTAINS one of
/// `keep_unmerged` is pinned: it never merges with a coplanar/cosurface
/// neighbour and is emitted unchanged, while every other face merges exactly as
/// [`merge_same_surface_faces`] would. An empty `keep_unmerged` is identical to
/// the plain call.
pub fn merge_same_surface_faces_excluding(
    solid: &BrepSolid,
    tolerance: f64,
    keep_unmerged: &[String],
) -> Result<BrepSolid, KernelRefusal> {
    merge_same_surface_faces_impl(solid, tolerance, true, 1e-7, keep_unmerged, None, None)
}

/// The boolean's face merge ([`merge_same_surface_faces_scoped`] with
/// `scope`, else [`merge_same_surface_faces_excluding`]) told which operand
/// face each face's fragment came from (`sources`, face id → `(operand,
/// face id)`), for [`keep_operand_splits_on`].
pub fn merge_same_surface_faces_with_sources(
    solid: &BrepSolid,
    tolerance: f64,
    keep_unmerged: &[String],
    scope: Option<&HashSet<u64>>,
    sources: &HashMap<u64, (u8, u64)>,
) -> Result<BrepSolid, KernelRefusal> {
    merge_same_surface_faces_impl(solid, tolerance, true, 1e-7, keep_unmerged, scope, Some(sources))
}

pub fn merge_same_surface_faces_open(
    solid: &BrepSolid,
    tolerance: f64,
) -> Result<BrepSolid, KernelRefusal> {
    merge_same_surface_faces_impl(solid, tolerance, false, 5e-3, &[], None, None)
}




