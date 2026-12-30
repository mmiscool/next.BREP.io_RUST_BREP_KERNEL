//! The Minkowski sum of one flat solid that is not convex with convex flat
//! ones, and with balls. The sum of a union is the union of the sums, so the
//! solid is cut into convex pieces, by the plane of a face with corners on both
//! sides, again and again until every piece is convex ([`convex_pieces`]); each
//! piece is summed with the convex rest as a hull of corner sums, moved by the
//! balls' centres and grown by their radii, and the sums are joined. Any doubt
//! (a curved face, more than [`MOST_PIECES`], a cut or a hull or the join
//! refused, a result that does not validate or whose volume is not between the
//! largest sum's and all of them together, a sum with a corner or its middle
//! outside the join) gives `None`, and the feature refuses the operand by name as before.

use super::{common, hull, minkowski};
use crate::{BrepSolid, Vec3};

/// The most convex pieces one operand is cut into.
pub(crate) const MOST_PIECES: usize = 64;

/// The sum where exactly one operand is flat and not convex and every other
/// is convex and flat or a ball; `None` on any doubt.
pub(crate) fn pieces_sum(resolved: &[(String, u32)]) -> Option<BrepSolid> {
    let mut rest = vec![Vec3::new(0.0, 0.0, 0.0)];
    let (mut radius, mut odd) = (0.0f64, None);
    for (operand, handle) in resolved {
        if let Some((centre, r)) = hull::ball(*handle) {
            rest = rest.iter().map(|p| p.add(centre)).collect();
            radius += r;
            continue;
        }
        match minkowski::convex_corners(*handle, operand) {
            Ok(corners) => rest = minkowski::summed(&rest, &corners),
            Err(_) if odd.is_none() => odd = Some(*handle),
            Err(_) => return None,
        }
    }
    let pieces = crate::with_registered_solid_str(odd?, |solid| Ok(convex_pieces(solid))).ok()??;
    let sum = |piece: &Vec<Vec3>| {
        let corners = minkowski::summed(piece, &rest);
        if radius > 0.0 { crate::grown_convex_brep(&corners, radius) } else { crate::convex_hull_brep(&corners) }
    };
    let sums: Vec<BrepSolid> = pieces.iter().map(|piece| sum(piece).ok()).collect::<Option<_>>()?;
    let volume = |solid: &BrepSolid| crate::solid_mass_properties(solid).ok().map(|m| m.volume.abs());
    let parts: Vec<f64> = sums.iter().map(volume).collect::<Option<_>>()?;
    let solid = common::union_solids_keeping(sums.clone(), &[]).ok()?;
    // A join that dropped or doubled a part can validate all the same: its
    // volume is no less than the largest sum's and no more than all of them,
    // and it holds each sum.
    let (whole, all) = (volume(&solid)?, parts.iter().sum::<f64>());
    let most = parts.iter().copied().fold(0.0, f64::max);
    let slack = 1e-9 * all;
    (whole >= most - slack && whole <= all + slack && solid.validate().is_empty() && holds(&solid, &sums)).then_some(solid)
}

/// Whether every corner of every part, and the middle of its corners, lies in
/// `solid` or on it, within the solid's resolution. The middle is asked for a
/// part whose corners all lie in its neighbours. A point that cannot be read
/// counts as outside.
fn holds(solid: &BrepSolid, parts: &[BrepSolid]) -> bool {
    let Some(r) = brep_topology::Resolution::of(&[solid]).map(|resolution| resolution.r) else { return false };
    let Ok(classifier) = crate::SolidClassifier::new(solid, r) else { return false };
    let within = |p: Vec3| classifier.classify(p).is_ok_and(|c| c.class != crate::PointClass::Out);
    parts.iter().all(|part| {
        let corners = &part.vertices;
        let middle = corners.iter().fold(Vec3::new(0.0, 0.0, 0.0), |sum, v| sum.add(v.point)).scale(1.0 / corners.len().max(1) as f64);
        !corners.is_empty() && within(middle) && corners.iter().all(|v| within(v.point))
    })
}

/// The corners of convex pieces that make up `solid`, cut by the planes of
/// its own faces; `None` if a face is curved, a cut is refused, or it takes
/// more than [`MOST_PIECES`].
pub(crate) fn convex_pieces(solid: &BrepSolid) -> Option<Vec<Vec<Vec3>>> {
    let mut todo = vec![solid.clone()];
    let mut done = Vec::new();
    while let Some(piece) = todo.pop() {
        let (corners, planes) = hull::flat_parts(&piece)?;
        match minkowski::separating(&corners, &planes) {
            None => done.push(corners),
            Some((origin, normal)) => {
                let (below, above) = crate::split_solid_by_plane(&piece, origin, normal).ok()?;
                todo.push(below);
                todo.push(above);
            }
        }
        if done.len() + todo.len() > MOST_PIECES {
            return None;
        }
    }
    Some(done)
}

