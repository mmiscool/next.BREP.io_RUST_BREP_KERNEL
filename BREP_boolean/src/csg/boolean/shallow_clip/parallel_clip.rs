//! Parallel convex supports with a thin tip. Keep each entire difference
//! when its outside pieces are connected to a resolved thickness. Never
//! round a support offset to r: that can remove a substantial wedge.
use super::{side, BTreeSet, BooleanOperation, Facet, Plane, Vec3};

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_BOOLEAN_PARALLEL_CLIP", true)
        && super::enabled()
        && brep_topology::affine_relative_singular_enabled()
}

#[derive(Clone, Copy)]
pub(super) struct Shared {
    faces: [u64; 2],
    plane: Plane,
}

impl Shared {
    pub(super) fn owns(self, f: &Facet<'_>) -> bool {
        f.source.id == self.faces[f.operand as usize]
    }

    // Both operands split a rim on the shared support. Only reuse the
    // unique new intersection from the other rim, never a source vertex.
    pub(super) fn crossing(
        self,
        p: Vec3,
        operand: u8,
        points: &[Vec3],
        first: usize,
        middle: usize,
        eps: f64,
    ) -> Option<Option<usize>> {
        if operand == 0 || side(self.plane, p).abs() > eps {
            return Some(None);
        }
        let mut hits = (first..middle).filter(|&i| points[i].sub(p).length() <= eps);
        let id = hits.next()?;
        hits.next().is_none().then_some(Some(id))
    }
}

#[derive(Clone, Copy)]
pub(super) enum Proof {
    Isolated(f64),
    Connected { gap: f64, shared: Option<Shared> },
}

fn parallel(a: Plane, b: Plane) -> bool {
    a.1.dot(b.1) > 0. && a.1.cross(b.1).length() <= 64. * f64::EPSILON
}

pub(super) fn prove(
    a: &[Facet<'_>],
    b: &[Facet<'_>],
    op: BooleanOperation,
    points: &[Vec3],
    r: f64,
    eps: f64,
) -> Option<Proof> {
    let mut used = BTreeSet::new();
    let mut shared = None;
    let mut thin = false;
    for f in a {
        let mut mates = b.iter().filter(|g| parallel(f.plane, g.plane));
        let g = mates.next()?;
        if mates.next().is_some() || !used.insert(g.source.id) {
            return None;
        }
        let d = side(f.plane, g.plane.0);
        let offsets = f
            .original
            .iter()
            .map(|&i| -side(g.plane, points[i]))
            .chain(g.original.iter().map(|&i| side(f.plane, points[i])));
        if d == 0.0 {
            // A shared support has one owner on the common footprint.
            // Even a small nonzero offset is not a shared support.
            if shared.is_some() || offsets.into_iter().any(|x| x != 0.) {
                return None;
            }
            shared = Some(Shared {
                faces: [f.source.id, g.source.id],
                plane: f.plane,
            });
        } else {
            if d.abs() <= 16. * eps || offsets.into_iter().any(|x| (x - d).abs() > eps) {
                return None;
            }
            thin |= d.abs() < r;
        }
    }
    if !thin || used.len() != b.len() {
        return None;
    }
    if matches!(op, BooleanOperation::Subtract) && shared.is_none() {
        if let Some(width) = isolated(a, b, points, r, eps) {
            return Some(Proof::Isolated(width));
        }
    }
    let ab = connected(a, b, points, r, eps)?;
    let ba = connected(b, a, points, r, eps)?;
    Some(Proof::Connected {
        gap: ab.max(ba),
        shared,
    })
}

/// A minus B is the union of A intersected with each exterior open
/// half-space of B. Each part is convex. A vertex strictly outside two
/// supports proves those parts meet. A connected graph suffices, though
/// it need not detect all intersections. A normal segment from a face
/// centre to the interior of its mate proves a real thickness of at least r.
fn connected(a: &[Facet<'_>], b: &[Facet<'_>], p: &[Vec3], r: f64, eps: f64) -> Option<f64> {
    let mut parts = Vec::new();
    let mut depth: f64 = 0.;
    for f in a {
        let g = b.iter().find(|g| parallel(f.plane, g.plane))?;
        let width = side(g.plane, f.plane.0);
        if width <= eps {
            continue;
        }
        parts.push(g.plane);
        if width <= r + eps {
            continue;
        }
        let centre = f
            .original
            .iter()
            .fold(Vec3::default(), |s, &i| s.add(p[i]))
            .scale(1. / f.original.len() as f64);
        let distance = side(g.plane, centre);
        let foot = centre.sub(g.plane.1.scale(distance));
        if distance > r + eps
            && a.iter().all(|other| side(other.plane, foot) < -eps)
            && b.iter()
                .all(|other| other.source.id == g.source.id || side(other.plane, foot) < -eps)
        {
            depth = depth.max(distance);
        }
    }
    if depth == 0. {
        return None;
    }
    let mut reached = vec![parts.pop()?];
    while !parts.is_empty() {
        let j = parts.iter().position(|&plane| {
            a.iter()
                .flat_map(|f| &f.original)
                .any(|&i| side(plane, p[i]) > eps && reached.iter().any(|&s| side(s, p[i]) > eps))
        })?;
        reached.push(parts.swap_remove(j));
    }
    Some(depth)
}

/// Rule C. A lone outside slab may disappear only if its maximum width
/// is below r. All other cutter walls must contain A with room to spare.
/// The near layer contains just the cap, with no second layer of A's
/// vertices, so this does not identify two distinct input features.
fn isolated(a: &[Facet<'_>], b: &[Facet<'_>], p: &[Vec3], r: f64, eps: f64) -> Option<f64> {
    let mut width = None;
    for wall in b {
        let gap = a
            .iter()
            .flat_map(|f| &f.original)
            .map(|&i| side(wall.plane, p[i]))
            .fold(f64::NEG_INFINITY, f64::max);
        if gap < -2. * r {
            continue;
        }
        if !(gap > eps && gap + eps < r) || width.is_some() {
            return None;
        }
        let cap = a.iter().find(|f| parallel(f.plane, wall.plane))?;
        for f in a {
            for &i in &f.original {
                if !cap.original.contains(&i) && side(wall.plane, p[i]) >= -2. * r {
                    return None;
                }
            }
            for &i in &cap.original {
                if !f.original.contains(&i) && side(f.plane, p[i]) >= -2. * r {
                    return None;
                }
            }
        }
        width = Some(gap);
    }
    width
}

