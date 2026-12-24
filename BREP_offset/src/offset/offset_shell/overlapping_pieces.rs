//! Grow a polyhedron covered by two crossing convex slabs. A ball offset
//! distributes over a union, including an overlapping one. This avoids
//! introducing tangent joins and cap splits where an arm meets a bar.

use super::{reflex_planes, split_plane, union_of_grown, BrepSolid, Vec3};

type Plane = (Vec3, Vec3);

struct Slab {
    start: Vec3,
    direction: Vec3,
    width: f64,
}

impl Slab {
    fn between((start, normal): Plane, (end, other): Plane, band: f64) -> Option<Self> {
        let gap = end.sub(start).dot(normal);
        if normal.cross(other).length() > 1e-12 || gap.abs() <= band {
            return None;
        }
        Some(Self {
            start,
            direction: normal.scale(gap.signum()),
            width: gap.abs(),
        })
    }

    fn cut(&self, solid: &BrepSolid) -> Option<[BrepSolid; 3]> {
        let (low, rest) = crate::split_solid_by_plane(solid, self.start, self.direction).ok()?;
        let end = self.start.add(self.direction.scale(self.width));
        let (middle, high) = crate::split_solid_by_plane(&rest, end, self.direction).ok()?;
        Some([low, middle, high])
    }

    // On a polyhedron a linear coordinate takes its extrema at vertices.
    fn contains(&self, solid: &BrepSolid, band: f64) -> bool {
        !solid.vertices.is_empty()
            && solid.vertices.iter().all(|v| {
                let along = v.point.sub(self.start).dot(self.direction);
                along >= -band && along <= self.width + band
            })
    }
}

pub(super) fn grow(source: &BrepSolid, distance: f64) -> Option<BrepSolid> {
    let [shell] = source.shells.as_slice() else {
        return None;
    };
    if !shell.faces.iter().all(|f| {
        matches!(
            f.surface.analytic(),
            Some(crate::AnalyticSurface::Plane { .. })
        )
    }) {
        return None;
    }
    let planes = reflex_planes(source).ok()?;
    let &[a, b, c, d] = planes.as_slice() else {
        return None;
    };
    let band = 1e-12 * crate::solid_scale(source);
    let (first, second) =
        [(b, c, d), (c, b, d), (d, b, c)]
            .into_iter()
            .find_map(|(mate, x, y)| {
                Some((Slab::between(a, mate, band)?, Slab::between(x, y, band)?))
            })?;
    if first.direction.cross(second.direction).length() <= 1e-9
        || !source
            .edges
            .iter()
            .all(|e| e.curve.straight_segment(band).is_some())
    {
        return None;
    }
    // Look for continuations of separate walls, excluding e.g. the
    // four single walls of a through-hole before doing any cuts.
    for (point, normal) in planes {
        let mut count = 0;
        for face in &shell.faces {
            let crate::AnalyticSurface::Plane {
                origin,
                u_dir,
                v_dir,
                ..
            } = face.surface.analytic()?
            else {
                return None;
            };
            if origin.sub(point).dot(normal).abs() <= band
                && u_dir
                    .cross(*v_dir)
                    .normalized()
                    .ok()?
                    .cross(normal)
                    .length()
                    <= 1e-12
            {
                count += 1;
            }
        }
        if count < 2 {
            return None;
        }
    }

    // The two middles are subsets of the source. Coverage follows if
    // everything outside the first slab is inside the second.
    let [low, one, high] = first.cut(source)?;
    if !second.contains(&low, band) || !second.contains(&high, band) {
        return None;
    }
    let [_, two, _] = second.cut(source)?;
    let grow = |piece: &BrepSolid| {
        let (body, _) =
            crate::blend::convex_parallel::convex_polyhedron_parallel(piece, distance).ok()??;
        body.validate().is_empty().then_some(body)
    };
    let result = union_of_grown(&[grow(&one)?, grow(&two)?]).ok()??;
    if result.shells.len() != 1 || split_plane(&result)? {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("offset overlapping pieces: two convex slabs");
    }
    Some(result)
}
