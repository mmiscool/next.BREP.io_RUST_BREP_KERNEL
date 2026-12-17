//! Exact circumferential joining for the opt-in, open loft and sweep entries.
use super::{parameter_line, BrepSolid, CoedgeRecord, FaceRecord, NurbsSurface, Vec3, Vec4};
use crate::env_read::Mode;
use brep_geometry::curve::bezier_decompose_raw;
use brep_topology::{solid_self_intersections, SelfIntersectionOptions};
use rustc_hash::FxHashSet;

/// Bounds on coefficient identities in a translated, scaled frame. The
/// physical tolerance of the solid is much larger than this roundoff budget.
const JOIN_ROUNDOFF: f64 = 2e-12;

pub(crate) fn mode() -> Mode {
    crate::mode_switch!("BREP_LOFT_SWEEP_SMOOTH_SIDE", true)
}

pub(crate) fn apply(body: BrepSolid, mode: Mode) -> BrepSolid {
    if mode == Mode::Off {
        return body;
    }
    let Some(candidate) = joined_body(&body) else {
        return body;
    };
    let issues = candidate.validate();
    if !issues.is_empty() {
        if mode == Mode::Check {
            eprintln!("loft_sweep.smooth_side fallback=validation {issues:?}");
        }
        return body;
    }
    let scan = solid_self_intersections(&candidate, SelfIntersectionOptions::for_solid(&candidate));
    let clean = scan.as_ref().is_ok_and(|report| {
        !report.is_flagged()
            && !report.truncated
            && report.undecided == 0
            && report.fold_undecided == 0
    });
    if !clean {
        if mode == Mode::Check {
            eprintln!(
                "loft_sweep.smooth_side fallback=soundness {:?}",
                scan.map(|report| report.summary())
            );
        }
        return body;
    }
    if mode == Mode::On {
        return candidate;
    }
    let before = crate::solid_mass_properties(&body).ok();
    let after = crate::solid_mass_properties(&candidate).ok();
    let equivalent = |a: f64, b: f64| (a - b).abs() <= 1e-8 * a.abs().max(1.0);
    let agrees = before.as_ref().zip(after.as_ref()).is_some_and(|(a, b)| {
        equivalent(a.volume, b.volume) && equivalent(a.surface_area, b.surface_area)
    });
    eprintln!(
        "loft_sweep.smooth_side {} faces={}->{} edges={}->{} volume_area={:?}->{:?}",
        if agrees { "AGREES" } else { "DISAGREES" },
        body.shells[0].faces.len(),
        candidate.shells[0].faces.len(),
        body.edges.len(),
        candidate.edges.len(),
        before.map(|p| (p.volume, p.surface_area)),
        after.map(|p| (p.volume, p.surface_area)),
    );
    body
}

fn wall_coedges(face: &FaceRecord) -> Option<&[CoedgeRecord; 4]> {
    let [wire] = face.loops.as_slice() else {
        return None;
    };
    let uses: &[CoedgeRecord; 4] = wire.coedges.as_slice().try_into().ok()?;
    let [u0, u1] = face.surface.domain_u().ok()?;
    let [v0, v1] = face.surface.domain_v().ok()?;
    let corners = [[u0, v0], [u1, v0], [u1, v1], [u0, v1]];
    for (i, edge) in uses.iter().enumerate() {
        let pcurve = &edge.pcurve;
        if edge.forward != (i < 2) || pcurve.degree != 1 || pcurve.control_points.len() != 2 {
            return None;
        }
        for (pole, [u, v]) in pcurve
            .control_points
            .iter()
            .zip([corners[i], corners[(i + 1) % 4]])
        {
            let point = pole.point().ok()?;
            if point.x != u || point.y != v || point.z != 0.0 {
                return None;
            }
        }
    }
    Some(uses)
}

fn joined_body(body: &BrepSolid) -> Option<BrepSolid> {
    let [shell] = body.shells.as_slice() else {
        return None;
    };
    if shell.faces.len() < 4 || body.genus != 0 || !body.cells.is_empty() {
        return None;
    }
    let side_count = shell.faces.len() - 2;
    if body.edges.len() != 3 * side_count || body.vertices.len() != 2 * side_count {
        return None;
    }
    let (sides, caps) = shell.faces.split_at(side_count);
    let mut walls: Vec<_> = sides
        .iter()
        .map(|face| Some((face, wall_coedges(face)?)))
        .collect::<Option<_>>()?;
    // The loft restores the authored face order after a winding reversal.
    // Find which traversal places the right rail before the next left rail.
    if walls[0].1[1].edge_id != walls[1].1[3].edge_id {
        walls.reverse();
    }
    for (index, (face, edges)) in walls.iter().enumerate() {
        if face.name.is_some()
            || face.same_sense != sides[0].same_sense
            || edges[1].edge_id != walls[(index + 1) % side_count].1[3].edge_id
        {
            return None;
        }
    }
    let skins: Vec<_> = walls.iter().map(|(face, _)| &face.surface).collect();
    let (surface, intervals) = join_skins(&skins)?;
    let [lo, hi] = surface.domain_v().ok()?;

    let remap = |edge: &CoedgeRecord, a: (f64, f64), b: (f64, f64)| {
        let mut edge = edge.clone();
        edge.pcurve = parameter_line(a.0, a.1, b.0, b.1).ok()?;
        Some(edge)
    };
    let mut coedges = Vec::with_capacity(2 * side_count + 2);
    for ((_, edges), &[a, b]) in walls.iter().zip(&intervals) {
        coedges.push(remap(&edges[0], (a, lo), (b, lo))?);
    }
    let seam_end = intervals.last()?[1];
    coedges.push(remap(&walls.last()?.1[1], (seam_end, lo), (seam_end, hi))?);
    for ((_, edges), &[a, b]) in walls.iter().zip(&intervals).rev() {
        coedges.push(remap(&edges[2], (b, hi), (a, hi))?);
    }
    let seam_start = intervals[0][0];
    coedges.push(remap(&walls[0].1[3], (seam_start, hi), (seam_start, lo))?);
    let removed_rails: FxHashSet<_> = walls
        .iter()
        .skip(1)
        .map(|(_, edges)| edges[3].edge_id)
        .collect();
    // Each removed rail has precisely the neighboring side uses. Any other
    // incidence means the accepted body was not the ordinary capped loft.
    if removed_rails.len() != side_count - 1
        || removed_rails.contains(&walls[0].1[3].edge_id)
        || caps
            .iter()
            .flat_map(|face| &face.loops)
            .flat_map(|wire| &wire.coedges)
            .chain(coedges.iter())
            .any(|edge| removed_rails.contains(&edge.edge_id))
    {
        return None;
    }
    let mut wall = sides[0].clone();
    wall.surface = surface;
    wall.loops[0].coedges = coedges;
    let mut result = body.clone();
    result.shells[0].faces = std::iter::once(wall).chain(caps.iter().cloned()).collect();
    result
        .edges
        .retain(|edge| !removed_rails.contains(&edge.id));
    result.mass_properties_cache = Default::default();
    Some(result)
}

/// V is the unchanged loft or sweep direction. In the accepted class each
/// row's weights are constant along V, so its U jets on a rail are ordinary
/// vector splines in the same V basis as the rail itself.
struct Rail {
    point: Vec<Vec3>,
    first: Vec<Vec3>,
    second: Vec<Vec3>,
}

fn rail(surface: &NurbsSurface, at_end: bool, origin: Vec3, scale: f64) -> Option<Rail> {
    let degree = surface.degree_u;
    let knots = &surface.knots_u;
    let poles = &surface.control_points;
    let knot = |i: usize| {
        if at_end {
            -knots[knots.len() - 1 - i]
        } else {
            knots[i]
        }
    };
    let row = |i: usize| {
        if at_end {
            &poles[poles.len() - 1 - i]
        } else {
            &poles[i]
        }
    };
    let (a, b, c) = (row(0), row(1), row(2));
    let weight_a = a[0].w;
    let step0 = degree as f64 / (knot(degree + 1) - knot(1));
    let step1 = degree as f64 / (knot(degree + 2) - knot(2));
    let step2 = (degree - 1) as f64 / (knot(degree + 1) - knot(2));
    let sign = if at_end { -1.0 } else { 1.0 };
    let mut result = Rail {
        point: Vec::with_capacity(a.len()),
        first: Vec::with_capacity(a.len()),
        second: Vec::with_capacity(a.len()),
    };
    for ((p, q), r) in a.iter().zip(b).zip(c) {
        let p0 = p.point().ok()?;
        let q1 = q.point().ok()?.sub(p0).scale(q.w / (weight_a * scale));
        let r1 = r.point().ok()?.sub(p0).scale(r.w / (weight_a * scale));
        let first = q1.scale(step0);
        let weight_derivative = ((q.w - weight_a) / weight_a) * step0;
        let second = r1
            .sub(q1)
            .scale(step1)
            .sub(first)
            .scale(step2)
            .sub(first.scale(2.0 * weight_derivative));
        result.point.push(p0.sub(origin).scale(1.0 / scale));
        result.first.push(first.scale(sign));
        result.second.push(second);
    }
    Some(result)
}

/// G2 follows if R' = a L' and R'' = a² L'' + b L' in the shared V basis.
/// The extra acceleration is tangential, as under an orientation-preserving
/// reparameterization across the rail. The identities hold along all of V.
fn curvature_continuous(left: &Rail, right: &Rail) -> bool {
    if !left
        .point
        .iter()
        .zip(&right.point)
        .all(|(a, b)| a.sub(*b).length() <= JOIN_ROUNDOFF)
    {
        return false;
    }
    let energy: f64 = left.first.iter().map(|p| p.dot(*p)).sum();
    let dot_left =
        |vectors: &[Vec3]| -> f64 { left.first.iter().zip(vectors).map(|(a, b)| a.dot(*b)).sum() };
    let pace = dot_left(&right.first) / energy;
    if !(pace > 0.0 && pace.is_finite())
        || !left.first.iter().zip(&right.first).all(|(a, b)| {
            let a = a.scale(pace);
            a.sub(*b).length() <= JOIN_ROUNDOFF * a.length().max(b.length())
        })
    {
        return false;
    }
    let difference: Vec<_> = right
        .second
        .iter()
        .zip(&left.second)
        .map(|(b, a)| b.sub(a.scale(pace * pace)))
        .collect();
    let acceleration = dot_left(&difference) / energy;
    let scale = left
        .second
        .iter()
        .map(|p| p.length() * pace * pace)
        .chain(right.second.iter().map(|p| p.length()))
        .fold(0.0, f64::max);
    difference
        .iter()
        .zip(&left.first)
        .all(|(a, b)| a.sub(b.scale(acceleration)).length() <= JOIN_ROUNDOFF * scale)
}

fn binomial(n: usize, k: usize) -> f64 {
    (0..k).fold(1.0, |v, i| v * (n - i) as f64 / (i + 1) as f64)
}

/// Bound the normal away from zero on each V span. A Bernstein polynomial
/// lies in its coefficient hull. Same-signed dot products with a fixed
/// direction over the entire hull certify a regular tangent plane.
fn regular_rail(rail: &Rail, surface: &NurbsSurface) -> Option<()> {
    let p = surface.degree_v;
    let decompose = |points| {
        bezier_decompose_raw(&surface.knots_v, points, p, Vec3::default(), |a, b, t| {
            a.scale(1.0 - t).add(b.scale(t))
        })
    };
    for (points, transverse) in decompose(&rail.point)?
        .into_iter()
        .zip(decompose(&rail.first)?)
    {
        let tangent: Vec<_> = points.windows(2).map(|pair| pair[1].sub(pair[0])).collect();
        let mut normal = vec![Vec3::default(); 2 * p];
        let mut product_scale: f64 = 0.0;
        for (i, a) in transverse.iter().enumerate() {
            for (j, b) in tangent.iter().enumerate() {
                let factor = binomial(p, i) * binomial(p - 1, j) / binomial(2 * p - 1, i + j);
                normal[i + j] = normal[i + j].add(a.cross(*b).scale(factor));
                product_scale = product_scale.max(a.length() * b.length());
            }
        }
        let direction = normal.iter().fold(Vec3::default(), |sum, v| sum.add(*v));
        let length = direction.length();
        if !(length > 0.0 && length.is_finite())
            || !normal
                .iter()
                .all(|v| v.dot(direction.scale(1.0 / length)) > JOIN_ROUNDOFF * product_scale)
        {
            return None;
        }
    }
    Some(())
}

fn join_skins(skins: &[&NurbsSurface]) -> Option<(NurbsSurface, Vec<[f64; 2]>)> {
    let first = skins[0];
    let degree = first.degree_u;
    let [v0, v1] = first.domain_v().ok()?;
    if degree < 2 || !(1..=3).contains(&first.degree_v) {
        return None;
    }
    let origin = first.control_points[0][0].point().ok()?;
    let mut scale: f64 = 0.0;
    for skin in skins {
        let [a, b] = skin.domain_u().ok()?;
        if skin.degree_u != degree
            || skin.degree_v != first.degree_v
            || skin.knots_v != first.knots_v
            || skin.knots_u[..=degree].iter().any(|&k| k != a)
            || skin.knots_u[skin.knots_u.len() - degree - 1..]
                .iter()
                .any(|&k| k != b)
        {
            return None;
        }
        for row in &skin.control_points {
            for control in row {
                if !(control.w > 0.0 && control.w == row[0].w && control.w.is_finite()) {
                    return None;
                }
                let distance = control.point().ok()?.sub(origin).length();
                if !distance.is_finite() {
                    return None;
                }
                scale = scale.max(distance);
            }
        }
    }
    // Full-multiplicity V knots belong to the broken-station path.
    if !(scale > 0.0 && v1 > v0)
        || first
            .knots_v
            .windows(first.degree_v + 1)
            .any(|w| w[0] > v0 && w[0] < v1 && w[0] == w[w.len() - 1])
    {
        return None;
    }
    let rails: Vec<_> = skins
        .iter()
        .map(|s| {
            Some((
                rail(s, false, origin, scale)?,
                rail(s, true, origin, scale)?,
            ))
        })
        .collect::<Option<_>>()?;
    for (i, (start, end)) in rails.iter().enumerate() {
        let next = &rails[(i + 1) % rails.len()].0;
        if !curvature_continuous(end, next) {
            return None;
        }
        regular_rail(start, skins[i])?;
        regular_rail(end, skins[i])?;
    }

    // Retain every interior U knot, with a translation of each parameter
    // interval. The joint keeps degree multiplicity and its shared pole row.
    let mut poles: Vec<Vec<Vec4>> = Vec::new();
    let mut knots = vec![0.0; degree + 1];
    let mut intervals = Vec::with_capacity(skins.len());
    let mut last = 0.0;
    for skin in skins {
        let [a, b] = skin.domain_u().ok()?;
        let shared = !poles.is_empty();
        let gauge = poles
            .last()
            .map_or(1.0, |row| row[0].w / skin.control_points[0][0].w);
        if !(gauge > 0.0 && gauge.is_finite()) {
            return None;
        }
        poles.extend(
            skin.control_points
                .iter()
                .skip(usize::from(shared))
                .map(|row| row.iter().map(|p| p.scale(gauge)).collect()),
        );
        let translated = |k: f64| last + (k - a);
        let source = &skin.knots_u[degree..skin.knots_u.len() - degree];
        if source.windows(2).any(|pair| {
            let original = pair[1] - pair[0];
            let shifted = translated(pair[1]) - translated(pair[0]);
            (shifted - original).abs() > JOIN_ROUNDOFF * original
        }) {
            return None;
        }
        knots.extend(source[1..source.len() - 1].iter().map(|&k| translated(k)));
        let end = last + (b - a);
        if !(end > last && end.is_finite()) {
            return None;
        }
        intervals.push([last, end]);
        last = end;
        knots.extend(std::iter::repeat_n(last, degree));
    }
    knots.push(last);
    let surface =
        NurbsSurface::new(degree, first.degree_v, knots, first.knots_v.clone(), poles).ok()?;
    Some((surface, intervals))
}
