//! Construct sharp sections only when the incidence of the moved planes
//! is proved. The existing convex builder also accepts a whole inward offset
//! without openings. An orthogonal section can additionally have reflex
//! corners, for which a convex half-space intersection would be wrong.
use super::*;

pub(super) struct Proof {
    pub(super) gap: f64,
    rounded: bool,
}

pub(in crate::offset_shell) fn try_build(
    source: &BrepSolid,
    openings: &[u64],
    distance: f64,
    rounded: bool,
) -> Option<OffsetShellResultRecord> {
    // With several openings the original wall IDs depend on fragments
    // discarded on earlier walls. Keep that assembly for stable selections.
    if !crate::switch!("BREP_OFFSET_PLANAR_SECTIONS", true)
        || source.genus != 0
        || !source.cells.is_empty()
        || !source.kind.is_solid()
        || source.shells.len() != 1
        || source.shells[0].faces.iter().any(|f| {
            f.loops.len() != 1 || (f.surface.degree_u, f.surface.degree_v) != (1, 1)
        })
        || openings.len() > 1
        || (!openings.is_empty() && distance <= 0.0)
    {
        return None;
    }
    // Rule C. Leave the grey zone and all changes of lattice to imprint.
    let gap = 10.0 * crate::Resolution::of(&[source])?.r;
    if !(gap > 0.0 && distance.abs() > gap) || !source.validate().is_empty() {
        return None;
    }
    let body = Polyhedron::read_planes(source, openings, distance, Some(Proof { gap, rounded })).ok()?;
    let result = if openings.is_empty() {
        let mut faces = Vec::with_capacity(body.faces.len());
        body.append_grown_faces(&mut faces);
        body.build_faces(faces).ok()?
    } else {
        body.build_faces(body.shell_faces().ok()?).ok()?
    };
    if result.solid.shells.len() != 1 || !result.solid.validate().is_empty() {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("planar sections faces={} openings={} distance={distance}", body.faces.len(), openings.len());
    }
    Some(result)
}

impl Proof {
    /// Each of the three coordinate axes supplies a strictly increasing,
    /// piecewise linear map between the original and moved plane levels.
    /// Their product is a homeomorphism. It maps each edge to a whole segment,
    /// each face to the same simple polygon with its corners moved, and keeps
    /// nonincident faces apart throughout the move. A held plane must support
    /// the entire body so the material on that opening is the difference of
    /// the two sections. Coincident levels must have exactly the same motion.
    pub(super) fn ordered_images(&self, points: &[Vec3], faces: &[PlanarFace]) -> Option<Vec<Vec3>> {
        // A rolled reflex join can require prism erosion, whose arcs are
        // interleaved with the walls. Changing that route would rename faces.
        // Rounded shrink must pass the convex half-space proof instead.
        if self.rounded {
            return None;
        }
        let gap = self.gap;
        let mut images = vec![[None; 3]; points.len()];
        let mut levels: [Vec<(f64, f64)>; 3] = Default::default();
        for face in faces {
            let n = face.normal;
            let (axis, sign) = match (n.x, n.y, n.z) {
                (x, 0.0, 0.0) => (0, x.signum()),
                (0.0, y, 0.0) => (1, y.signum()),
                (0.0, 0.0, z) => (2, z.signum()),
                _ => return None,
            };
            let coord = |p: Vec3| [p.x, p.y, p.z][axis];
            let level = coord(points[face.cycle[0]]);
            let moved = level + sign * face.shift;
            if !level.is_finite() || !moved.is_finite()
                || face.normal.dot(points[face.cycle[0]]) != face.offset
                || (face.opening && points.iter().any(|&p| sign * (coord(p) - level) > 0.0))
            {
                return None;
            }
            for &v in &face.cycle {
                if coord(points[v]) != level || images[v][axis].replace(moved).is_some() {
                    return None;
                }
            }
            levels[axis].push((level, moved));
        }
        for axis in &mut levels {
            axis.sort_by(|a, b| a.0.total_cmp(&b.0));
            for pair in axis.windows(2) {
                let [(a, u), (b, v)] = pair else { return None };
                if pair[0] != pair[1] && !(b - a > gap && v - u > gap) {
                    return None;
                }
            }
        }
        images.into_iter().map(|[x, y, z]| Some(Vec3::new(x?, y?, z?))).collect()
    }
}
