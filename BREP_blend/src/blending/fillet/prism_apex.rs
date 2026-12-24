//! At the limiting equal setback, offsetting the lines of a rounded
//! polygon gives the core polygon. Each circular arc shrinks to its
//! centre. A smooth fit across those sharp joins can reverse locally.
//! Retry only that refused selection, keeping each generator exact.
use super::{read, rim, same_net, Piece};
use super::super::{edges, full_round};
use crate::{BrepSolid, FaceRecord, NurbsCurve, NurbsSurface, Resolution, Vec3};

pub(in super::super) fn enabled() -> bool {
    crate::switch!("BREP_CHAMFER_PRISM_APEX", true)
}

fn translated_match(a: &NurbsCurve, b: &NurbsCurve, shift: Vec3, band: f64) -> bool {
    same_net(a, b, shift, band) || b.reversed().is_ok_and(|c| same_net(a, &c, shift, band))
}

// The wall must sweep this very curve over the whole prism height.
fn wall_matches(wall: &FaceRecord, curve: &NurbsCurve, down: Vec3, band: f64) -> bool {
    let Some(sweep) = wall.surface.linear_extrusion() else { return false };
    let delta = sweep.direction.scale(sweep.sweep_domain[1] - sweep.sweep_domain[0]);
    let zero = Vec3::new(0.0, 0.0, 0.0);
    (delta.add(down).length() <= band && translated_match(curve, &sweep.profile, down, band))
        || (delta.sub(down).length() <= band && translated_match(curve, &sweep.profile, zero, band))
}

fn sheet(surface: &NurbsSurface, name: Option<String>) -> Option<BrepSolid> {
    let mut part = crate::face_from_surface(surface).ok()?;
    part.shells.first_mut()?.faces.first_mut()?.name = name;
    Some(part)
}

pub(in super::super) fn build(
    solid: &BrepSolid, points: &[Vec3], names: Option<&[String]>, d: f64, name: Option<&str>,
) -> Option<BrepSolid> {
    let count = points.len();
    if count < 6 || count % 2 != 0 || solid.shells.len() != 1 || solid.edges.len() != 3 * count
        || solid.vertices.len() != 2 * count || solid.edges.iter().any(|e| e.degenerate) {
        return None;
    }
    let faces = &solid.shells[0].faces;
    if faces.len() != count + 2 || faces.iter().any(|f| f.loops.len() != 1) { return None; }
    let selected = points.iter().map(|p| edges::resolve_edge_by_point(solid, *p).ok()).collect::<Option<Vec<_>>>()?;
    let cap = faces.iter().find(|f| {
        let coedges = &f.loops[0].coedges;
        coedges.len() == count && coedges.iter().all(|c| selected.contains(&c.edge_id))
    })?;
    let base = faces.iter().find(|f| f.id != cap.id && f.loops[0].coedges.len() == count)?;
    let (n, p) = full_round::plane_of(cap)?;
    let (m, q) = full_round::plane_of(base)?;
    let h = p.sub(q).dot(n);
    // Only numerical equality to the corner radius qualifies.
    // Require every surviving feature to be large compared with r.
    let res = Resolution::of(&[solid])?;
    let r = res.r;
    let band = (256.0 * f64::EPSILON * (res.diagonal + res.magnitude)).min(r / 64.0);
    if !(d > 10.0 * r && h - d > 10.0 * r && n.add(m).length() * res.diagonal <= band) { return None; }
    let down = n.scale(-h);
    let curves = rim(solid, cap)?;
    let bottom = rim(solid, base)?;
    let angular = band / d;
    let pieces = curves.iter().map(|c| read(c, n, band, angular)).collect::<Option<Vec<_>>>()?;
    let mut sheets = Vec::new();
    let mut top = Vec::new();
    let mut turn = 0.0;
    for (i, curve) in curves.iter().enumerate() {
        let id = cap.loops[0].coedges[i].edge_id;
        let pick = selected.iter().position(|x| *x == id)?;
        let wall = faces.iter().find(|f| f.id != cap.id && f.loops[0].coedges.iter().any(|c| c.edge_id == id))?;
        if wall.loops[0].coedges.len() != 4 || !wall_matches(wall, curve, down, band)
            || !bottom.iter().any(|other| translated_match(curve, other, down, band)) {
            return None;
        }
        let mut lower = curve.clone();
        for cp in &mut lower.control_points {
            if cp.point().ok()?.sub(p).dot(n).abs() > band { return None; }
            cp.x -= n.x * d * cp.w;
            cp.y -= n.y * d * cp.w;
            cp.z -= n.z * d * cp.w;
        }
        let side = crate::make_extrusion(&lower, n.scale(d - h)).ok()?;
        sheets.push(sheet(&side, wall.name.clone())?);
        let next = &pieces[(i + 1) % count];
        if pieces[i].tangents(n)?.1.sub(next.tangents(n)?.0).length() > angular { return None; }
        let bevel = match (&pieces[i], next) {
            (Piece::Line { a, b }, Piece::Arc { centre, .. }) => {
                let Piece::Arc { centre: prev, .. } = pieces[(i + count - 1) % count] else { return None; };
                let inward = n.cross(b.sub(*a).normalized().ok()?).scale(d);
                if b.sub(*a).length() <= 10.0 * r || a.add(inward).sub(prev).length() > 4.0 * band
                    || b.add(inward).sub(*centre).length() > 4.0 * band {
                    return None;
                }
                top.push(crate::make_line(prev, *centre).ok()?);
                crate::make_extrusion(&lower, n.scale(d).add(inward)).ok()?
            }
            (Piece::Arc { centre, radial, radius, angle }, Piece::Line { .. }) => {
                if (*radius - d).abs() > band || *angle >= std::f64::consts::PI - angular
                    || 2.0 * d * (0.5 * angle).sin() <= 10.0 * r {
                    return None;
                }
                turn += angle;
                // Revolving a generator ending on the axis gives a true
                // pole. Its point edge closes the cone's UV rectangle.
                let start = centre.add(radial.scale(*radius)).sub(n.scale(d));
                let generator = crate::make_line(start, *centre).ok()?;
                crate::make_revolution(*centre, n, &generator, *angle).ok()?
            }
            _ => return None,
        };
        sheets.push(sheet(&bevel, edges::per_edge_name(names, name, pick).map(str::to_owned))?);
    }
    // One turn with supporting lines bounding a strictly convex core.
    if (turn - std::f64::consts::TAU).abs() > count as f64 * angular { return None; }
    for (j, line) in top.iter().enumerate() {
        let start = line.control_points[0].point().ok()?;
        let inward = n.cross(line.control_points[1].point().ok()?.sub(start).normalized().ok()?);
        for (i, other) in top.iter().enumerate() {
            if i != j && i != (j + 1) % top.len()
                && other.control_points[0].point().ok()?.sub(start).dot(inward) <= 10.0 * r {
                return None;
            }
        }
    }
    for (face, boundary) in [(cap, top), (base, bottom)] {
        let mut part = crate::face_from_surface_trimmed(&face.surface, &[boundary]).ok()?;
        part.shells.first_mut()?.faces.first_mut()?.name = face.name.clone();
        sheets.push(part);
    }
    // Per line/arc pair: four base and bevel-start vertices, one
    // apex, nine regular edges and the cone's one point edge.
    let body = crate::solid_from_sheets(&sheets, r).ok()?;
    (body.shells.len() == 1 && body.shells[0].faces.len() == 2 * count + 2
        && body.vertices.len() == 5 * count / 2 && body.edges.len() == 5 * count
        && body.edges.iter().filter(|e| e.degenerate).count() == count / 2).then_some(body)
}
