//! An extrude that ends on several faces of another solid.
use super::facing::{facing, Facing};
use super::{input, refuse, standing_piece, Standing};
use crate::topology::FaceRecord;
use crate::{extrude_profile_brep_per_curve, parameter_point_in_face, project_point_to_surface, BrepSolid, KernelRefusal, KernelStage, NurbsCurve, OrRefuse, PolygonClass, Vec2, Vec3};

/// Points read across each way of an end face's parameters; those inside its trims are tested.
const GRID: usize = 9;

/// The prism on `profile` (a closed loop of curves in a plane, or one closed curve) slid along
/// `direction` until it meets `target`, where it ends on the faces `face_ids`: a post under a
/// gabled ceiling, with both slopes chosen, ends on both.
///
/// Everything the prism meets head on must be a chosen face, read within that face's own edges: on
/// any other face of the target, one that lies on a chosen face's surface included, or past the
/// target altogether, the operation refuses. So it does where the prism would flow round a part of
/// the target and close again behind it, whichever faces are chosen. A face of the target that runs along the direction (the
/// riser between two chosen levels of a step) needs no choosing: the prism slides along it. A
/// chosen face the prism does not reach is no error.
///
/// The profile must lie clear of the target's material where it starts (on its boundary is clear).
/// Each of its curves gives one wall, unnamed; the ends keep the names of the faces they lie on.
pub fn extrude_profile_up_to_faces(profile: &[NurbsCurve], direction: Vec3, target: &BrepSolid, face_ids: &[u64]) -> Result<BrepSolid, KernelRefusal> {
    if face_ids.is_empty() {
        return Err(input("faces", "no face is chosen to end on".into()));
    }
    let chosen: Vec<&FaceRecord> = face_ids
        .iter()
        .map(|id| {
            let mut faces = target.shells.iter().flat_map(|shell| &shell.faces);
            faces.find(|face| face.id == *id).ok_or_else(|| input("face", format!("the target has no face {id}")))
        })
        .collect::<Result<_, _>>()?;
    let standing = standing_piece(extrude_profile_brep_per_curve, profile, direction, target, false)?;
    let Standing { piece, start, along, tolerance, far_end } = &standing;
    let other = || refuse("other_face", "the prism meets another face of the target, one that is not chosen".into());
    if piece.vertices.iter().any(|vertex| (vertex.point.sub(*start).dot(*along) - far_end).abs() <= *tolerance) {
        return Err(refuse("misses", "part of the prism passes the target without meeting a chosen face".into()));
    }
    for end in piece.shells.iter().flat_map(|shell| &shell.faces) {
        // The piece is all of the prism before the target, and no more, where no end looks back.
        if facing(end, &standing)? == Facing::Ahead && !ends_on(&inner_points(end)?, &chosen, *tolerance)? {
            return Err(other());
        }
    }
    for vertex in &piece.vertices {
        let height = vertex.point.sub(*start).dot(*along);
        if height.abs() <= *tolerance {
            continue;
        }
        let mut met = false;
        for face in &chosen {
            met |= foot(face, vertex.point)?.0 <= *tolerance;
        }
        if !met {
            return Err(other());
        }
    }
    Ok(standing.piece)
}

fn foot(face: &FaceRecord, point: Vec3) -> Result<(f64, Vec2), KernelRefusal> {
    let foot = project_point_to_surface(&face.surface, point).or_refuse(KernelStage::Select, "extrudeUpToFace.project")?;
    Ok((foot.distance, Vec2 { x: foot.u, y: foot.v }))
}

/// Whether `points`, all of one end face, lie on the surface of one chosen face, each within the
/// edges of a chosen face on that surface.
fn ends_on(points: &[Vec3], chosen: &[&FaceRecord], tolerance: f64) -> Result<bool, KernelRefusal> {
    let mut held = vec![false; points.len()];
    for face in chosen {
        let feet = points.iter().map(|point| foot(face, *point)).collect::<Result<Vec<_>, _>>()?;
        if feet.iter().any(|(distance, _)| *distance > tolerance) {
            continue;
        }
        for (held, (_, at)) in held.iter_mut().zip(&feet) {
            *held |= parameter_point_in_face(face, *at, 1e-9).or_refuse(KernelStage::Select, "extrudeUpToFace.trims")? != PolygonClass::Outside;
        }
    }
    Ok(held.iter().all(|held| *held))
}

/// Points of `face` inside its trims, on finer and finer grids until one meets it. An end face is a
/// piece of one face of the target, so where one point of it lies all of it does.
fn inner_points(face: &FaceRecord) -> Result<Vec<Vec3>, KernelRefusal> {
    let what = "extrudeUpToFace.inside";
    let ([u0, u1], [v0, v1]) = (face.surface.domain_u().or_refuse(KernelStage::Select, what)?, face.surface.domain_v().or_refuse(KernelStage::Select, what)?);
    for grid in [GRID, 5 * GRID, 25 * GRID] {
        let mut points = Vec::new();
        for i in 0..grid {
            for j in 0..grid {
                let at = Vec2 { x: u0 + (u1 - u0) * (i as f64 + 0.5) / grid as f64, y: v0 + (v1 - v0) * (j as f64 + 0.5) / grid as f64 };
                if parameter_point_in_face(face, at, 1e-9).or_refuse(KernelStage::Select, what)? == PolygonClass::Inside {
                    points.push(face.surface.evaluate(at.x, at.y).or_refuse(KernelStage::Select, what)?);
                }
            }
        }
        if !points.is_empty() {
            return Ok(points);
        }
    }
    Err(refuse("sliver", "an end of the prism is too thin to read which face it lies on".into()))
}

