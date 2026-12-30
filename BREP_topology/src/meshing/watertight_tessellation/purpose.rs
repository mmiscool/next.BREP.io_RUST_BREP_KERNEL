//! What a mesh is wanted for, said by whoever asks for it.
//!
//! The kernel reads meshes of its own: the self-crossing check that accepts or refuses a result, the winding that chooses
//! the pieces of a repair, a tool path, a clearance. Those are questions, and a cure for a wrong picture must not change
//! their answer. So the cures here (`BREP_PINCHED_HOLES`, `BREP_SEAM_PATCH_ONE_POINT`) act on a picture only, and
//! every entry that does not say so asks a question. The purpose is handed down as an argument; nothing guesses it.

use super::*;
use super::chord_audit::ExportChordCapture;
use super::spline_chord_audit::CapturedUvs;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MeshPurpose {
    /// A mesh the kernel or a calculation reads: no cure is tried.
    Question,
    /// A finished body drawn on a screen, on a sheet or into a file.
    Picture,
}

/// Whether any cure is switched on: without one a picture is the question's mesh.
pub(super) fn any_cure() -> bool {
    triangulate::pinched_holes_enabled(MeshPurpose::Picture)
        || periodic::seam_patch_one_point_enabled(MeshPurpose::Picture)
}

/// The numbers a mesh is written with: an OBJ file has them whole, the scene and every other mesh file as `f32`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Numbers {
    Single,
    Double,
}

/// What is there of a mesh once it is written.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Written {
    /// Triangles that have an area.
    pub left: usize,
    /// Triangles without a proven one: two corners on one point, or all three on a line.
    pub flat: usize,
    /// Different points.
    pub points: usize,
}

impl Written {
    /// None for a mesh that is no valid one, or whose numbers do not fit.
    pub fn of(mesh: &Mesh, numbers: Numbers) -> Option<Self> {
        mesh.validate().ok()?;
        // Adding zero makes one number of both zeros.
        let points: Vec<[f64; 3]> = mesh.positions.as_chunks::<3>().0.iter().map(|p| p.map(|x| match numbers {
            Numbers::Single => f64::from(x as f32) + 0.0,
            Numbers::Double => x + 0.0,
        })).collect();
        if points.iter().flatten().any(|x| !x.is_finite()) {
            return None;
        }
        let left = mesh.indices.chunks_exact(3).filter(|t| has_area([0, 1, 2].map(|k| points[t[k] as usize]))).count();
        let different: rustc_hash::FxHashSet<[u64; 3]> = points.iter().map(|p| p.map(f64::to_bits)).collect();
        Some(Self { left, flat: mesh.indices.len() / 3 - left, points: different.len() })
    }
}

/// Whether the triangle is proven to have an area: seen along some axis, twice its area is more than the rounding of its
/// two products and four differences can make of nothing (Shewchuk's bound for the sign of a 2x2 orientation
/// determinant; the last term is for products too small for full precision). The triangulation's own exact test is private.
fn has_area([a, b, c]: [[f64; 3]; 3]) -> bool {
    const ROUNDING: f64 = (3.0 + 8.0 * f64::EPSILON) * f64::EPSILON / 2.0;
    [(1, 2), (2, 0), (0, 1)].into_iter().any(|(i, j)| {
        let (one, other) = ((b[i] - a[i]) * (c[j] - a[j]), (b[j] - a[j]) * (c[i] - a[i]));
        (one - other).abs() > ROUNDING * (one.abs() + other.abs()) + f64::MIN_POSITIVE
    })
}

/// How many different points a mesh has before it is written.
pub fn distinct_points(mesh: &Mesh) -> usize {
    Written::of(mesh, Numbers::Double).map_or(0, |whole| whole.points)
}

/// Whether `picture`, written with `numbers`, may be shown for the body whose uncorrected mesh is `today`: it is valid,
/// every side has its mate, triangles with an area are left, and it has no more flat triangles and loses no more points
/// than `today` does. `before`: the points of the two before they were first narrowed, for meshes that were since.
pub fn picture_holds(picture: &Mesh, today: &Mesh, numbers: Numbers, before: Option<[usize; 2]>) -> bool {
    let Some(own) = Written::of(picture, numbers) else { return false };
    let [had, today_had] = before.unwrap_or_else(|| [picture, today].map(distinct_points));
    let (flat, lost) = Written::of(today, numbers)
        .map_or((0, 0), |today| (today.flat, today_had.saturating_sub(today.points)));
    own.left > 0 && own.flat <= flat && had.saturating_sub(own.points) <= lost && every_side_has_its_mate(picture)
}

/// Every side of a triangle is walked as often one way as the other, sides told apart by their points in space.
fn every_side_has_its_mate(mesh: &Mesh) -> bool {
    let key = |index: u32| {
        let at = 3 * index as usize;
        [0, 1, 2].map(|k| (mesh.positions[at + k] + 0.0).to_bits())
    };
    let mut sides: FxHashMap<([u64; 3], [u64; 3]), i64> = FxHashMap::default();
    for triangle in mesh.indices.chunks_exact(3) {
        for k in 0..3 {
            let (a, b) = (key(triangle[k]), key(triangle[(k + 1) % 3]));
            match a.cmp(&b) {
                std::cmp::Ordering::Less => *sides.entry((a, b)).or_default() += 1,
                std::cmp::Ordering::Greater => *sides.entry((b, a)).or_default() -= 1,
                std::cmp::Ordering::Equal => {}
            }
        }
    }
    sides.values().all(|&walks| walks == 0)
}

pub(super) fn same_mesh(a: &Mesh, b: &Mesh) -> bool {
    let same = |a: &[f64], b: &[f64]| a.len() == b.len() && a.iter().zip(b).all(|(x, y)| x.to_bits() == y.to_bits());
    a.indices == b.indices && a.face_ids == b.face_ids && same(&a.positions, &b.positions) && same(&a.normals, &b.normals)
}

/// A body's mesh for a file. `picture_refused`: the cures changed the mesh, but it did not hold, so this is the mesh
/// without them.
pub struct ExportPicture {
    pub mesh: Mesh,
    pub capture: Option<ExportChordCapture>,
    pub picture_refused: bool,
}

/// [`tessellate_brep_for_export`] for a file someone makes something of: with the cures, where the mesh then holds.
/// `numbers`: how that file writes them. `audited` keeps what [`ExportChordCapture::audit`] reads.
pub fn tessellate_brep_picture_for_export(
    solid: &BrepSolid,
    chord_tolerance: f64,
    angle: f64,
    numbers: Numbers,
    audited: bool,
) -> Result<ExportPicture, String> {
    let draw = |purpose| {
        let mut captured = audited.then(CapturedUvs::new);
        orient::tessellate_brep_for_export_with_uv(solid, chord_tolerance, angle, purpose, captured.as_mut())
            .map(|mesh| (mesh, captured.map(ExportChordCapture::of)))
    };
    let picture = any_cure().then(|| draw(MeshPurpose::Picture));
    let today = draw(MeshPurpose::Question);
    Ok(match (picture, today) {
        (Some(Ok((mesh, capture))), Ok((today, _))) if picture_holds(&mesh, &today, numbers, None) => {
            ExportPicture { mesh, capture, picture_refused: false }
        }
        (picture, today) => {
            let (mesh, capture) = today?;
            let picture_refused = picture.is_some_and(|drawn| !drawn.is_ok_and(|(drawn, _)| same_mesh(&drawn, &mesh)));
            ExportPicture { mesh, capture, picture_refused }
        }
    })
}

