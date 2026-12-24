//! Exact boundary of two convex, linear operands in a shallow crossing.
//! At those angles the ordinary march can reject every seed as tangent.
//! Instead intersect each original edge with the opposite planes once.
//! Its two incident faces and the cutting plane share that one vertex ID.
mod parallel_clip;

use super::{
    closed_single_shell, convex_pair_measures, face_count, face_polygons, planar_sliver,
    vector_area, BooleanOperation, BooleanOptions, BrepSolid, Vec3, SLIVER_ANSWER_FACES,
};
use crate::{imprint::loopback, FaceRecord};
use std::collections::{BTreeMap, BTreeSet};

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_BOOLEAN_SHALLOW_CLIP", true) && loopback::enabled()
}

/// Rule C. The volume divided by the whole surface area is only an average.
/// A single supporting plane with a resolved overhang rules out inclusion.
pub(super) fn resolved_width(width: f64) -> bool {
    let Some(r) = loopback::working_resolution() else {
        return false;
    };
    let keep = width >= r;
    if keep && crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("shallow width out={width:e} r={r:e}");
    }
    keep
}

type Ring = Vec<usize>;
type Plane = (Vec3, Vec3);
fn side((o, n): Plane, p: Vec3) -> f64 {
    p.sub(o).dot(n)
}

struct Facet<'a> {
    operand: u8,
    source: &'a FaceRecord,
    plane: Plane,
    original: Ring,
    rim: Ring,
    inside: Ring,
}

fn read<'a>(
    solid: &'a BrepSolid,
    operand: u8,
    scale: f64,
    eps: f64,
    points: &mut Vec<Vec3>,
) -> Option<Vec<Facet<'a>>> {
    let shell = &solid.shells[0];
    let polygons = face_polygons(solid, scale)?;
    if polygons.len() != shell.faces.len() {
        return None;
    }
    let base = points.len();
    points.extend(solid.vertices.iter().map(|v| v.point));
    shell
        .faces
        .iter()
        .zip(polygons)
        .map(|(face, polygon)| {
            let plane = planar_sliver::support_plane(face, &polygon, eps)?;
            // Strictly convex trim, and every vertex inside each oriented face.
            if points[base..].iter().any(|&p| side(plane, p) > eps) {
                return None;
            }
            for (i, &a) in polygon.iter().enumerate() {
                let j = (i + 1) % polygon.len();
                let inward = plane.1.cross(polygon[j].sub(a)).normalized().ok()?;
                if polygon
                    .iter()
                    .enumerate()
                    .any(|(k, &p)| k != i && k != j && p.sub(a).dot(inward) <= eps)
                {
                    return None;
                }
            }
            // face_polygons returns exact copies of the input vertices. No
            // geometric weld is used to identify two originals (rule A.3).
            let original = polygon
                .iter()
                .map(|p| {
                    points[base..]
                        .iter()
                        .position(|q| q.x == p.x && q.y == p.y && q.z == p.z)
                        .map(|id| id + base)
                })
                .collect::<Option<_>>()?;
            Some(Facet {
                operand,
                source: face,
                plane,
                original,
                rim: vec![],
                inside: vec![],
            })
        })
        .collect()
}

fn crosses(f: &Facet<'_>, other: Plane, points: &[Vec3], eps: f64) -> Option<f64> {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for &id in &f.original {
        let d = side(other, points[id]);
        lo = lo.min(d);
        hi = hi.max(d);
    }
    (lo < -eps && hi > eps).then_some(hi.max(-lo))
}

/// Require a bijection. A shallow face with two possible partners does not
/// justify changing the whole operation. At least one actual trim must
/// stand clear of source resolution, independent of the carrier extent.
fn partners(a: &[Facet<'_>], b: &[Facet<'_>], points: &[Vec3], eps: f64) -> Option<f64> {
    let floor = crate::imprint::support::plane_section_floor(false);
    let mut used = BTreeSet::new();
    let mut gap = 0.0_f64;
    for first in a {
        let mut mates = b.iter().enumerate().filter(|(_, second)| {
            let (n, m) = (first.plane.1, second.plane.1);
            n.dot(m) > 0. && n.cross(m).length() <= floor
        });
        let (index, second) = mates.next()?;
        if mates.next().is_some() || !used.insert(index) {
            return None;
        }
        gap = gap
            .max(crosses(first, second.plane, points, eps)?)
            .max(crosses(second, first.plane, points, eps)?);
    }
    (used.len() == b.len()).then_some(gap)
}

/// Split each directed rim in parameter order, sharing the reversed list
/// on the adjacent face. Leave edge-edge or vertex-plane ties to imprint.
fn split(
    faces: &mut [Facet<'_>],
    points: &mut Vec<Vec3>,
    eps: f64,
    parallel: bool,
    shared: Option<parallel_clip::Shared>,
) -> Option<()> {
    let original = points.len();
    let mut middle = original;
    let mut splits = BTreeMap::<(usize, usize), Ring>::new();
    for i in 0..faces.len() {
        let face = &faces[i];
        if face.operand == 1 && faces[i - 1].operand == 0 {
            middle = points.len();
        }
        let mut rim = vec![];
        for (&u, &v) in face
            .original
            .iter()
            .zip(face.original.iter().cycle().skip(1))
        {
            rim.push(u);
            if let Some(previous) = splits.remove(&(v, u)) {
                rim.extend(previous.into_iter().rev());
                continue;
            }
            let mut hits = vec![];
            let others = || faces.iter().filter(|f| f.operand != face.operand);
            for cut in others() {
                let lo = side(cut.plane, points[u]);
                let hi = side(cut.plane, points[v]);
                if shared.is_some_and(|q| q.owns(cut)) {
                    continue;
                }
                if lo.abs() <= eps || hi.abs() <= eps {
                    return None;
                }
                if lo.signum() == hi.signum() {
                    continue;
                }
                let t = lo / (lo - hi);
                let p = points[u].add(points[v].sub(points[u]).scale(t));
                if others().any(|other| side(other.plane, p) > eps) {
                    continue;
                }
                if others().any(|other| {
                    other.source.id != cut.source.id
                        && side(other.plane, p).abs() <= eps
                        && !shared.is_some_and(|q| q.owns(other))
                }) {
                    return None;
                }
                if let Some(q) = shared {
                    if let Some(id) = q.crossing(p, face.operand, points, original, middle, eps)? {
                        hits.push((t, id));
                        continue;
                    }
                }
                hits.push((t, points.len()));
                points.push(p);
            }
            hits.sort_by(|l, r| l.0.total_cmp(&r.0));
            let cut: Ring = hits.into_iter().map(|(_, k)| k).collect();
            rim.extend_from_slice(&cut);
            if splits.insert((u, v), cut).is_some() {
                return None;
            }
        }
        faces[i].rim = rim;
    }
    if !splits.is_empty() {
        return None;
    }
    // Every vertex of the common convex body is now an original or a
    // crossing. Sort the common footprint about its interior centroid.
    for (id, &p) in points.iter().enumerate() {
        if faces.iter().any(|f| side(f.plane, p) > eps) {
            continue;
        }
        for f in faces.iter_mut() {
            if side(f.plane, p).abs() <= eps {
                f.inside.push(id)
            }
        }
    }
    for f in faces {
        let ids = &mut f.inside;
        if parallel && ids.is_empty() {
            continue;
        }
        if ids.len() < 3 {
            return None;
        }
        let centre = ids
            .iter()
            .fold(Vec3::default(), |sum, &j| sum.add(points[j]))
            .scale(1. / ids.len() as f64);
        let x = points[ids[0]].sub(centre);
        let y = f.plane.1.cross(x);
        let arg = |j: usize| {
            let v = points[j].sub(centre);
            v.dot(y).atan2(v.dot(x))
        };
        ids.sort_by(|&j, &k| arg(j).total_cmp(&arg(k)));
    }
    Some(())
}

/// Subtract the footprint from this outer ring by cancelling opposite
/// uses. The remainder can contain several separate polygons on one face.
fn outside(rim: &[usize], inside: &[usize]) -> Option<Vec<Ring>> {
    let mut links = BTreeSet::new();
    for cycle in [rim.to_vec(), inside.iter().copied().rev().collect()] {
        for (&j, &k) in cycle.iter().zip(cycle.iter().cycle().skip(1)) {
            if !links.remove(&(k, j)) && !links.insert((j, k)) {
                return None;
            }
        }
    }
    let count = links.len();
    let mut next: BTreeMap<usize, usize> = links.into_iter().collect();
    if next.len() != count {
        return None;
    }
    let mut result = vec![];
    while let Some((start, mut current)) = next.pop_first() {
        let mut chain = vec![start];
        while current != start {
            chain.push(current);
            current = next.remove(&current)?;
        }
        if chain.len() < 3 {
            return None;
        }
        result.push(chain);
    }
    Some(result)
}

fn canonical(mut ring: Ring) -> Ring {
    if let Some((i, _)) = ring.iter().enumerate().min_by_key(|(_, id)| **id) {
        ring.rotate_left(i);
    }
    ring
}

/// Check the assembled topology against the directed cycles, not just the
/// Euler characteristic. A face revisiting a vertex can create an extra
/// handle without a measurable change in volume.
fn agrees(body: &BrepSolid, points: &[Vec3], rings: &[Ring], eps: f64) -> Option<()> {
    let mut expected = BTreeSet::new();
    let mut ids = BTreeSet::new();
    let mut directed = BTreeSet::new();
    for ring in rings {
        if !expected.insert(canonical(ring.clone())) {
            return None;
        }
        for (&a, &b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
            if !directed.insert((a, b)) {
                return None;
            }
            ids.insert(a);
        }
    }
    if directed.iter().any(|&(a, b)| !directed.contains(&(b, a)))
        || body.edges.len() * 2 != directed.len()
        || ids.len() != body.vertices.len()
        || !body.validate().is_empty()
    {
        return None;
    }
    let mut vertices = BTreeMap::new();
    for v in &body.vertices {
        let mut candidates = ids
            .iter()
            .copied()
            .filter(|&id| points[id].sub(v.point).length() <= eps);
        let id = candidates.next()?;
        if candidates.next().is_some() || vertices.insert(v.id, id).is_some() {
            return None;
        }
    }
    if vertices.values().copied().collect::<BTreeSet<_>>() != ids {
        return None;
    }
    let mut edges = BTreeMap::new();
    for edge in &body.edges {
        let s = *vertices.get(&edge.start_vertex_id)?;
        let t = *vertices.get(&edge.end_vertex_id)?;
        if edge.degenerate
            || !planar_sliver::straight(&edge.curve)
            || edge.curve.evaluate(edge.t0).ok()?.sub(points[s]).length() > eps
            || edge.curve.evaluate(edge.t1).ok()?.sub(points[t]).length() > eps
            || edges.insert(edge.id, (s, t)).is_some()
        {
            return None;
        }
    }
    for shell in &body.shells {
        let mut uses = BTreeSet::new();
        if shell.faces.is_empty() {
            return None;
        }
        for f in &shell.faces {
            if f.loops.len() != 1 || !f.surface.is_affine().ok()? {
                return None;
            }
            let mut cycle = vec![];
            for c in &f.loops[0].coedges {
                let &(s, t) = edges.get(&c.edge_id)?;
                let (a, b) = if c.forward { (s, t) } else { (t, s) };
                if !uses.insert((c.edge_id, c.forward))
                    || !directed.remove(&(a, b))
                    || !planar_sliver::straight(&c.pcurve)
                {
                    return None;
                }
                cycle.push(a);
                for (p, id) in c.pcurve.control_points.iter().zip([a, b]) {
                    let uv = p.point().ok()?;
                    let lift = f.surface.evaluate(uv.x, uv.y).ok()?;
                    if lift.sub(points[id]).length() > eps {
                        return None;
                    }
                }
            }
            if !expected.remove(&canonical(cycle)) {
                return None;
            }
        }
        if uses
            .iter()
            .any(|&(edge, sign)| !uses.contains(&(edge, !sign)))
        {
            return None;
        }
    }
    (expected.is_empty() && directed.is_empty()).then_some(())
}

pub(super) fn try_exact(
    a: &BrepSolid,
    b: &BrepSolid,
    op: BooleanOperation,
    options: &BooleanOptions,
) -> Option<BrepSolid> {
    let r = loopback::working_resolution()?;
    if options.keep_cells
        || !options.keep_unmerged_name_substrs.is_empty()
        || !options.tolerance.is_finite()
        || options.tolerance <= 0.
        || face_count(a) != face_count(b)
        || face_count(a) > SLIVER_ANSWER_FACES
        || [a, b].iter().any(|s| {
            s.shells.len() != 1
                || s.shells[0]
                    .faces
                    .iter()
                    .any(|f| f.loops.len() != 1 || !f.surface.is_affine().unwrap_or(false))
                || s.edges.iter().any(|e| !planar_sliver::straight(&e.curve))
                || !closed_single_shell(s)
        })
    {
        return None;
    }
    let scale = crate::solid_tolerance::solid_scale(a).max(crate::solid_tolerance::solid_scale(b));
    let mag = a
        .vertices
        .iter()
        .chain(&b.vertices)
        .map(|v| v.point.length())
        .fold(scale, f64::max);
    let eps = 128. * f64::EPSILON * mag;
    if !(eps > 0. && eps < r / 16.) {
        return None;
    }
    let mut points = vec![];
    let mut faces = read(a, 0, scale, eps, &mut points)?;
    let others = read(b, 1, scale, eps, &mut points)?;
    let proof = if parallel_clip::enabled() {
        parallel_clip::prove(&faces, &others, op, &points, r, eps)
    } else {
        None
    };
    let tilted = if proof.is_none() {
        let gap = partners(&faces, &others, &points, eps)?;
        if gap < r + eps {
            return None;
        }
        Some(gap)
    } else {
        None
    };
    // The proposed partners are rare. Before clipping, certify that both
    // originals really trace these cycles on straight edges and linear
    // trims. In particular a repeated coordinate cannot alias two IDs.
    for (solid, facets) in [(a, &faces), (b, &others)] {
        let rings = facets
            .iter()
            .map(|f| f.original.clone())
            .collect::<Vec<_>>();
        agrees(solid, &points, &rings, eps * 8.)?;
    }
    let (gap, shared) = match proof {
        Some(parallel_clip::Proof::Isolated(width)) => {
            if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                eprintln!("parallel clip isolated width={width:e} r={r:e}");
            }
            return Some(super::empty_solid());
        }
        Some(parallel_clip::Proof::Connected { gap, shared }) => (gap, shared),
        None => (tilted?, None),
    };
    faces.extend(others);
    split(&mut faces, &mut points, eps, proof.is_some(), shared)?;
    let mut overlap = None;
    let mut signed_volume = 0.;
    let mut surface_area = 0.;
    let mut polys = vec![];
    let mut rings = vec![];
    for facet in faces {
        let cut = matches!(op, BooleanOperation::Subtract) && facet.operand == 1;
        let same = shared.is_some_and(|q| q.owns(&facet));
        if same && facet.operand == 0 {
            let poly = facet
                .inside
                .iter()
                .map(|&id| points[id])
                .collect::<Vec<_>>();
            let va = vector_area(&poly, *poly.first()?);
            overlap = Some((va.dot(poly[0]) / 3., va.length()));
        }
        let parts = if same && facet.operand == 0 && matches!(op, BooleanOperation::Union) {
            vec![facet.rim]
        } else if cut || matches!(op, BooleanOperation::Intersect) {
            if facet.inside.is_empty() || (same && facet.operand == 1) {
                continue;
            }
            vec![facet.inside]
        } else {
            outside(&facet.rim, &facet.inside)?
        };
        for mut ring in parts {
            let mut polygon = ring.iter().map(|&id| points[id]).collect::<Vec<_>>();
            // A hole, a zero-area trim or a repeated corner is ambiguous.
            if vector_area(&polygon, polygon[0]).dot(facet.plane.1) <= eps * eps
                || ring.iter().collect::<BTreeSet<_>>().len() != ring.len()
            {
                return None;
            }
            if cut {
                ring.reverse();
                polygon.reverse()
            }
            let area_vector = vector_area(&polygon, polygon[0]);
            signed_volume += area_vector.dot(polygon[0].sub(points[0])) / 3.;
            surface_area += area_vector.length();
            rings.push(ring);
            polys.push((facet.source, polygon, facet.operand));
        }
    }
    let (mut v, mut area) = convex_pair_measures(a, b, op)?;
    if let Some((cone, patch)) = overlap {
        // The independent convex clip counts a coincident footprint twice
        // in the common part. The emitted sheets own it exactly once.
        match op {
            BooleanOperation::Union => {
                v += cone;
                area += patch;
            }
            BooleanOperation::Intersect => {
                v -= cone;
                area -= patch;
            }
            BooleanOperation::Subtract => {
                v += cone;
                area -= patch;
            }
        }
    }
    let body = planar_sliver::assemble_rings(
        a,
        b,
        points[0],
        eps * 8.,
        polys.iter().map(|(f, p, w)| (*f, p.as_slice(), *w)),
    )?;
    agrees(&body, &points, &rings, eps * 8.)?;
    // The independent convex clip sums signed volumes on the scale of
    // the original operands, even when their difference is microscopic.
    let mass = crate::solid_mass_properties(&body).ok()?;
    // Check the actual output against the emitted rings as well. This
    // avoids subtracting the masses of two nearly equal full solids.
    let area_roundoff = 128. * eps * scale;
    if !(mass.volume > 0.
        && mass.surface_area > 0.
        && signed_volume > 0.
        && (mass.volume - signed_volume).abs() <= area_roundoff * scale
        && (mass.surface_area - surface_area).abs() <= area_roundoff
        && (mass.volume - v).abs() <= 1e-9 * scale.powi(3)
        && (mass.surface_area - area).abs() <= 1e-9 * scale.powi(2))
    {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        if proof.is_some() {
            eprintln!(
                "parallel clip {op:?} gap={gap:e} r={r:e} shared={}",
                shared.is_some()
            );
        }
        eprintln!("shallow clip {op:?} gap={gap:e} r={r:e} faces={} edges={} vertices={} volume={:e} area={:e}",face_count(&body),body.edges.len(),body.vertices.len(),mass.volume,mass.surface_area);
    }
    Some(body)
}

