//! A turned rim can advance farther than a chord in a single angular
//! step. Starting Newton at the last contact can converge to the other
//! root. Re-seed from the rim at the new angle and verify that both
//! contacts are rigid rotations of the first pair.
use super::*;

pub(super) fn recover(
    marcher: &Marcher,
    from: f64,
    span: f64,
    count: usize,
    ordinary: Option<&[Station]>,
) -> Option<Vec<Station>> {
    let [first, second] = marcher.mates;
    let (origin, axis) = crate::blend::stations::closed_revolution_axis(first, second)?;
    let axis = axis.normalized().ok()?;
    let start = marcher.station(from, None).ok()?;
    let radial = |p: Vec3| {
        let rel = p.sub(origin);
        rel.sub(axis.scale(rel.dot(axis))).normalized().ok()
    };
    let u = radial(start.center)?;
    let v = axis.cross(u);
    let holds = |s: &Station| -> Option<bool> {
        let x = radial(s.center)?;
        let rotate = |p: Vec3| {
            let rel = p.sub(origin);
            origin.add(axis.scale(rel.dot(axis))).add(x.scale(rel.dot(u))).add(axis.cross(x).scale(rel.dot(v)))
        };
        Some([start.center, start.p1, start.p2].into_iter().zip([s.center, s.p1, s.p2])
            .all(|(p, q)| rotate(p).sub(q).length() <= 32. * marcher.tolerance))
    };
    if ordinary.is_some_and(|rows| rows.iter().all(|s| holds(s) == Some(true))) {
        return None;
    }
    let mut result = vec![start];
    for i in 1..=count {
        let t = from + span * i as f64 / count as f64;
        let mut s = marcher.station(t, None).ok()?;
        if !holds(&s)? {
            return None;
        }
        let previous = result.last()?;
        s.uv1 = nearest_image(&first.face.surface, s.uv1, previous.uv1);
        s.uv2 = nearest_image(&second.face.surface, s.uv2, previous.uv2);
        result.push(s);
    }
    Some(result)
}
