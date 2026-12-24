//! A closed convex hollow. Every support moves inward. The lattice
//! check bounds all cavity vertices by the moved planes, so convexity
//! separates the entire cavity from the outer skin by the wall thickness
//! (up to the plane membership tolerance). No section curves are needed.
use super::*;

pub(in crate::offset_shell) fn try_build(
    source: &BrepSolid,
    distance: f64,
) -> Option<OffsetShellResultRecord> {
    if source.genus != 0 || !source.cells.is_empty() || !source.kind.is_solid() {
        return None;
    }
    let polyhedron = Polyhedron::read(source, &[], distance).ok()?;
    if !source.validate().is_empty() {
        return None;
    }
    let mut faces = Vec::with_capacity(polyhedron.faces.len());
    polyhedron.append_grown_faces(&mut faces);
    let cavity = polyhedron.build_faces(faces).ok()?;
    let mut void = cavity.solid.clone();
    crate::offset_shell::flip_all_faces(&mut void).ok()?;
    let band = crate::boolean::concatenate_disjoint_solids(source, &void);
    let solid = crate::accept_sound(band, "offsetShell").ok()?;
    if !solid.validate().is_empty()
        || solid
            .shells
            .iter()
            .map(|s| s.faces.len())
            .ne([polyhedron.faces.len(); 2])
    {
        return None;
    }
    super::super::solid::check_closed_volume(source, &cavity.solid, &solid).ok()?;

    // Concatenation remints ids but preserves face order within each shell.
    let mut face_images = source.shells[0]
        .faces
        .iter()
        .map(|face| OffsetShellFaceImageRecord {
            role: OffsetFaceRole::Source,
            source_face_id: face.id,
        })
        .collect::<Vec<_>>();
    face_images.extend(cavity.face_images);
    Some(OffsetShellResultRecord { solid, face_images })
}
