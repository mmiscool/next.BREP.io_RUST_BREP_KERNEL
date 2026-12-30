//! Which faces of a finished mesh do not have the face's area: their triangles' area against the computed one.
//!
//! The faces' meshers check themselves where they can, and a check that fails may still leave a right picture (it also
//! fails on triangles without area). This reads the result instead: a hole drawn closed, a patch drawn round its whole
//! wall or triangles folded back all change the area of the face. It never changes the mesh.
//!
//! The limit is a heuristic, not a bound on what chords can do: a face that is told may be drawn as well as its chord
//! allows, a wrong face may have the right area, and a wrong computed area looks the same as a wrong mesh.

use super::*;
use crate::mass_properties::{face_area, measures::face_boundary_length};

/// A face whose triangles do not have its area.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceDrawnOff {
    /// The face's place in shell/face order, the mesh's `face_ids` value.
    pub face: usize,
    pub drawn: f64,
    pub computed: f64,
}

/// The share of a face's area that its curved inside may be off without being told.
const CHORD_SHARE: f64 = 0.1;

/// The faces of `solid` whose triangles in `mesh`, drawn at `chord`, are off the computed area by more than a tenth of it
/// and a strip as wide as `chord` along the whole boundary, which is there for a small face whose arcs are drawn as one
/// chord. A face without any triangle is told if it is wider than `chord` on average (its area against half its
/// boundary): a thinner one may close to nothing between its edges. A face whose area or boundary length cannot be
/// computed is not told. None if the mesh does not name its points and faces rightly: nothing was measured.
pub fn faces_drawn_off(solid: &BrepSolid, mesh: &Mesh, chord: f64) -> Option<Vec<FaceDrawnOff>> {
    let faces: Vec<&FaceRecord> = solid.shells.iter().flat_map(|shell| &shell.faces).collect();
    if mesh.indices.len() != 3 * mesh.face_ids.len() {
        return None;
    }
    let points = mesh.positions.chunks_exact(3);
    if !points.remainder().is_empty() {
        return None;
    }
    // By whole points: three times an index does not fit a 32-bit `usize`.
    let point = |index: u32| points.clone().nth(index as usize).map(|p| Vec3::new(p[0], p[1], p[2]));
    // Area and count of each face's triangles.
    let mut drawn = vec![(0.0f64, 0usize); faces.len()];
    for (triangle, &face) in mesh.indices.chunks_exact(3).zip(&mesh.face_ids) {
        let [a, b, c] = [point(triangle[0])?, point(triangle[1])?, point(triangle[2])?];
        let (area, count) = drawn.get_mut(face as usize)?;
        *area += b.sub(a).cross(c.sub(a)).length() / 2.0;
        *count += 1;
    }
    if drawn.iter().any(|(area, _)| !area.is_finite()) {
        return None;
    }
    let off = faces.iter().zip(drawn).enumerate().filter_map(|(at, (face, (drawn, count)))| {
        let computed = face_area(face).ok()?.abs();
        let beyond = (drawn - computed).abs() - CHORD_SHARE * computed;
        // The boundary is measured for the few faces that need it.
        if !(beyond > 0.0) {
            return None;
        }
        let strip = chord * face_boundary_length(solid, face).ok()?;
        let told = if count == 0 { computed > strip / 2.0 } else { beyond > strip };
        told.then_some(FaceDrawnOff { face: at, drawn, computed })
    });
    Some(off.collect())
}

