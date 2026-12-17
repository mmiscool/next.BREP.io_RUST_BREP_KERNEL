//! A strict chord trial on the generic display mesh.

use super::{
    BoundedCarrier, FaceRecord, FaceVertex, Mesh, refine_certified_interior, scan_mesh,
    torus_band::Band, rational_trim, trimmed_torus,
};
use crate::env_read::Mode;
use rustc_hash::FxHashSet;

enum Certificate {
    Torus(Band),
    Spline(scan_mesh::SplineBound),
}

impl Certificate {
    fn for_display(face: &FaceRecord, periodic: bool) -> Option<(Self, Mode)> {
        if scan_mesh::active() {
            return None;
        }
        let mode = trimmed_torus::mode();
        if mode != Mode::Off {
            if let Some(band) = Band::recognize(face) {
                return Some((Self::Torus(band), mode));
            }
        }
        let mode = rational_trim::mode();
        if mode == Mode::Off || !periodic || !rational_trim::eligible(face) {
            return None;
        }
        rational_trim::recognize(&face.surface)
            .map(|bound| (Self::Spline(bound), mode))
    }

    fn carrier(&self) -> BoundedCarrier<'_> {
        match self {
            Self::Torus(band) => BoundedCarrier::Torus(band),
            Self::Spline(bound) => BoundedCarrier::Spline(bound),
        }
    }

    fn label(&self) -> &'static str {
        match self {
            Self::Torus(_) => "TESS_CERTIFIED_TRIMMED_TORUS",
            Self::Spline(_) => "TESS_CERTIFIED_PERIODIC_RATIONAL_TRIM",
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn try_mesh(
    face: &FaceRecord,
    vertices: &[FaceVertex],
    triangles: &[[usize; 3]],
    boundary_pairs: &FxHashSet<(usize, usize)>,
    paired_cut: Option<[[usize; 2]; 2]>,
    chord: f64,
    scale: [f64; 2],
    periodic: bool,
    emit: impl FnOnce(&[FaceVertex], &[[usize; 3]]) -> Result<Mesh, String>,
) -> Option<Mesh> {
    let (certificate, mode) = Certificate::for_display(face, periodic)?;
    let legacy = bounds(&certificate, face, vertices, triangles, chord);
    if mode == Mode::Check {
        report(certificate.label(), face.id, "legacy", triangles.len(), legacy);
    }
    if legacy.0 == 0 {
        if mode == Mode::Check {
            report(certificate.label(), face.id, "candidate_reused", triangles.len(), legacy);
        }
        return None;
    }

    let mut candidate_vertices = vertices.to_vec();
    let mut candidate_triangles = triangles.to_vec();
    let mut candidate_boundary = boundary_pairs.clone();
    let cut_certified = match (&certificate, paired_cut) {
        (Certificate::Spline(bound), Some(paired_cut)) => rational_trim::refine_cut(
            bound, face, paired_cut, &mut candidate_vertices, &mut candidate_triangles,
            &mut candidate_boundary, chord,
        ),
        _ => true,
    };
    let certified = cut_certified && refine_certified_interior(
        certificate.carrier(),
        face,
        &mut candidate_vertices,
        &mut candidate_triangles,
        &candidate_boundary,
        chord,
        scale,
        periodic,
    ) == Ok(true);
    let candidate = certified.then(|| emit(&candidate_vertices, &candidate_triangles).ok()).flatten();
    if mode == Mode::Check {
        let label = if candidate.is_some() { "candidate" } else { "declined" };
        let stats = bounds(&certificate, face, &candidate_vertices, &candidate_triangles, chord);
        report(certificate.label(), face.id, label, candidate_triangles.len(), stats);
        return None;
    }
    candidate
}

fn bounds(
    certificate: &Certificate, face: &FaceRecord, vertices: &[FaceVertex],
    triangles: &[[usize; 3]], chord: f64,
) -> (usize, f64, f64) {
    let mut over = 0;
    let mut max = 0.0f64;
    let mut sum = 0.0;
    let mut residuals = Vec::new();
    for triangle in triangles {
        let bound = match certificate {
            Certificate::Torus(band) => band.chord_bound(triangle.map(|index| vertices[index].position), chord),
            Certificate::Spline(bound) => scan_mesh::spline_triangle_bound(
                bound, face, vertices, *triangle, &mut residuals, Some(chord),
            ).unwrap_or(f64::INFINITY),
        };
        let bound = if bound.is_finite() { bound } else { f64::INFINITY };
        over += usize::from(bound > chord);
        max = max.max(bound);
        sum += bound;
    }
    (over, max, sum / triangles.len().max(1) as f64)
}

fn report(surface: &str, id: u64, label: &str, triangles: usize, (over, max, mean): (usize, f64, f64)) {
    eprintln!(
        "{surface} id={id} {label} triangles={triangles} over={over} max_bound={max:.9e} mean_bound={mean:.9e}"
    );
}
