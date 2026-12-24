//! The volume of a level section carried up a straight screw, read off the
//! walls' control points (`BREP_CONSTRUCTION_SCREW_VOLUME`, default off).
//!
//! Every level of such a body is one linear map of the section, the same for
//! all its walls, so its area is the section's times the map's determinant and
//! the volume is the section's area times ∫ det dz. The map is read from two
//! wall columns, and every other column is checked against it: a wall that
//! does not follow the common map, or a section whose area the quadrature does
//! not integrate exactly, is left to the ordinary volume.
use crate::mass_properties::{GAUSS_W, GAUSS_X};
use crate::{BrepSolid, NurbsCurve, Vec3, Vec4};

pub(crate) fn enabled() -> bool {
    crate::switch!("BREP_CONSTRUCTION_SCREW_VOLUME", true)
}

/// How far, against the section's reach, a column may stand off the common map.
const FOLLOWS: f64 = 1e-13;

/// The volume (unsigned) of `body`, a screw of `profile` about the line through
/// `origin` along the unit vector `axis`, `profile` lying square to it there.
pub(crate) fn of_level_screw(body: &BrepSolid, profile: &[NurbsCurve], origin: Vec3, axis: Vec3) -> Option<f64> {
    let [shell] = body.shells.as_slice() else { return None };
    if shell.faces.len() != profile.len() + 2 {
        return None;
    }
    let area = section_area(profile, origin, axis)?;
    let walls = shell.faces.iter().map(|face| &face.surface).filter(|s| s.control_points[0].len() > 2).collect::<Vec<_>>();
    let first = *walls.first()?;
    let (degree, knots) = (first.degree_v, &first.knots_v);
    if walls.len() != profile.len() || walls.iter().any(|w| w.degree_v != degree || w.knots_v != *knots) {
        return None;
    }
    // Every column as heights along the axis and arms square to it.
    let columns = walls.iter().flat_map(|wall| &wall.control_points).map(|column| arms(column, origin, axis)).collect::<Option<Vec<_>>>()?;
    let reach = columns.iter().flatten().map(|(_, arm)| arm.length()).fold(0.0, f64::max);
    let height = columns[0].last()?.0.abs();
    // Each wall starts as a section curve, each curve taken once.
    let mut taken = vec![false; profile.len()];
    for wall in &walls {
        let foot = wall.control_points.iter().map(|column| column[0].point().ok()).collect::<Option<Vec<_>>>()?;
        let k = (0..profile.len()).find(|&k| !taken[k] && starts_as(&foot, &profile[k], 1e-12 * reach))?;
        taken[k] = true;
    }
    // The two arms that fix the map best.
    let p = columns.iter().max_by(|a, b| a[0].1.length().total_cmp(&b[0].1.length()))?;
    let across = |column: &[(f64, Vec3)]| p[0].1.cross(column[0].1).dot(axis);
    let q = columns.iter().max_by(|a, b| across(a).abs().total_cmp(&across(b).abs()))?;
    let base = across(q);
    if !(base.abs() > 1e-6 * p[0].1.length() * p[0].1.length()) {
        return None;
    }
    for column in &columns {
        let (along_p, along_q) = (column[0].1.cross(q[0].1).dot(axis) / base, across(column) / base);
        let slack = FOLLOWS * reach * (1.0 + along_p.abs() + along_q.abs());
        for ((level, arm), (from_p, from_q)) in column.iter().zip(p.iter().zip(q)) {
            if (level - from_p.0).abs() > 1e-13 * height.max(reach) || arm.sub(from_p.1.scale(along_p)).sub(from_q.1.scale(along_q)).length() > slack {
                return None;
            }
        }
    }
    let curve = |pick: &dyn Fn(usize) -> Vec3| {
        NurbsCurve::new(degree, knots.clone(), (0..p.len()).map(|j| Vec4::from_point(pick(j), 1.0)).collect()).ok()
    };
    let (rise, arm_p, arm_q) = (curve(&|j| Vec3::new(p[j].0, 0.0, 0.0))?, curve(&|j| p[j].1)?, curve(&|j| q[j].1)?);
    let mut sum = 0.0;
    for pair in knots.windows(2).filter(|pair| pair[1] > pair[0]) {
        // Two pieces to a span: the spans turn too little for the rule to
        // miss anything above rounding.
        let quarter = 0.25 * (pair[1] - pair[0]);
        for middle in [pair[0] + quarter, pair[1] - quarter] {
            for (x, w) in GAUSS_X.iter().zip(&GAUSS_W) {
                let v = middle + quarter * x;
                let turned = arm_p.evaluate(v).ok()?.cross(arm_q.evaluate(v).ok()?).dot(axis);
                sum += w * quarter * turned * rise.derivatives_small(v, 1).ok()?[1].x;
            }
        }
    }
    let volume = (area * sum / base).abs();
    volume.is_finite().then_some(volume)
}

/// A column's points as (height, arm); none if its weight changes on the way up.
fn arms(column: &[Vec4], origin: Vec3, axis: Vec3) -> Option<Vec<(f64, Vec3)>> {
    column
        .iter()
        .map(|c| {
            let from = (c.w == column[0].w).then(|| c.point().ok())??.sub(origin);
            let level = from.dot(axis);
            Some((level, from.sub(axis.scale(level))))
        })
        .collect()
}

/// Whether `foot` is `curve`'s control polygon, either way round.
fn starts_as(foot: &[Vec3], curve: &NurbsCurve, tolerance: f64) -> bool {
    let near = |a: &Vec3, b: &Vec4| b.point().is_ok_and(|b| a.sub(b).length() <= tolerance);
    let points = &curve.control_points;
    foot.len() == points.len() && (foot.iter().zip(points).all(|(a, b)| near(a, b)) || foot.iter().rev().zip(points).all(|(a, b)| near(a, b)))
}

/// The section's area where the quadrature is exact: polynomial curves.
fn section_area(profile: &[NurbsCurve], origin: Vec3, axis: Vec3) -> Option<f64> {
    let mut area = 0.0;
    for curve in profile {
        if 2 * curve.degree > 2 * GAUSS_X.len() || curve.control_points.iter().any(|c| c.w != 1.0) {
            return None;
        }
        for pair in curve.knots.windows(2).filter(|pair| pair[1] > pair[0]) {
            let half = 0.5 * (pair[1] - pair[0]);
            for (x, w) in GAUSS_X.iter().zip(&GAUSS_W) {
                let at = curve.derivatives_small(pair[0] + half * (1.0 + x), 1).ok()?;
                area += 0.5 * w * half * at[0].sub(origin).cross(at[1]).dot(axis);
            }
        }
    }
    Some(area)
}

