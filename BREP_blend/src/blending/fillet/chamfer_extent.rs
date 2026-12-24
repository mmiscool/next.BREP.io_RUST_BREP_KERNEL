//! A chamfer too large for its faces: its setback on a planar face runs past
//! that face's far boundary. A chamfer plane cut beyond the face reaches into
//! the next wall, so what would be built is no chamfer of the edge; it is
//! refused as an input error, as a fillet too large for its faces is
//! (`support_extent`). Unlike the fillet's reading, a chamfer overrunning one
//! face into air is not admitted: its plane keeps cutting there.
use super::analyze::{edge_and_faces, into_face_direction};
use crate::topology::{BrepSolid, EdgeRecord, FaceRecord};
use crate::{KernelRefusal, KernelStage, Vec3};

fn is_plane(face: &FaceRecord) -> bool {
    let s = &face.surface;
    if !(s.degree_u == 1 && s.degree_v == 1 && s.control_points.len() == 2 && s.control_points[0].len() == 2) {
        return false;
    }
    // A bilinear patch is a plane only untwisted: its fourth corner in the
    // plane of the other three.
    let Some(c) = [s.control_points[0][0], s.control_points[0][1], s.control_points[1][0], s.control_points[1][1]]
        .iter()
        .map(|p| p.point().ok())
        .collect::<Option<Vec<_>>>()
    else {
        return false;
    };
    let (a, b) = (c[1].sub(c[0]), c[2].sub(c[0]));
    let Ok(n) = a.cross(b).normalized() else { return false };
    let size = a.length().max(b.length()).max(c[3].sub(c[0]).length());
    n.dot(c[3].sub(c[0])).abs() <= 1e-12 * size.max(1e-300)
}

/// Refuse when the setback `distances[k]` along the edge's face `k` (in
/// [`edge_and_faces`] order, as the asymmetric chamfer reads them) leaves that
/// face at any of the edge's stations, past the band the surgery snaps
/// across. Planar faces only; anything this cannot read is admitted (no
/// refusal rests on a guess).
///
/// A chamfer on an edge where the solid touches itself is refused first
/// ([`super::self_touch`]).
pub(super) fn check_chamfer_extent(solid: &BrepSolid, edge_id: u64, distances: [f64; 2], entry: &str) -> Result<(), KernelRefusal> {
    super::self_touch::check_not_self_touching(solid, edge_id, entry)?;
    let trimmed = crate::switch!("BREP_CHAMFER_TRIMMED_BY_WALLS", true);
    check_extent_by_station(solid, edge_id, &|k, _| distances[k], trimmed, entry)?;
    if !crate::switch!("BREP_CHAMFER_PLANAR_FOLD", true) {
        return Ok(());
    }
    let Ok((edge, faces)) = edge_and_faces(solid, edge_id) else { return Ok(()) };
    if edge.curve.degree != 2 || faces.len() != 2 {
        return Ok(());
    }
    for (face, d) in faces.iter().zip(distances) {
        if !is_plane(face) || !d.is_finite() || d <= 0.0 {
            continue;
        }
        if let Some(radius) = folded_setback(edge, face, d) {
            return Err(KernelRefusal::input(
                KernelStage::Classify,
                "support_extent",
                format!("{entry}: setback {d} on face {} passes the centre of curvature of edge {edge_id} (radius {radius}) and folds the bevel", face.id),
            ));
        }
    }
    Ok(())
}

/// On a plane the rail has signed speed 1 - d κ relative to the edge.
/// Orient κ into the face so an outward offset around a hole cannot fold
/// at a convex bend of the hole. Equality allows the rail to collapse.
fn folded_setback(edge: &EdgeRecord, face: &FaceRecord, d: f64) -> Option<f64> {
    let curve = &edge.curve;
    let mid = 0.5 * (edge.t0 + edge.t1);
    let p = curve.evaluate(mid).ok()?;
    let tangent = curve.unit_tangent(mid, edge.t0, edge.t1).ok()?;
    let into = into_face_direction(face, p, tangent, p, tangent, 1e-3 * d.min(1.0)).ok()?;
    let normal = tangent.cross(into);
    let curvature = |t| {
        let jet = curve.derivatives(t, 2).ok()?;
        let speed = jet[1].length();
        let k = normal.dot(jet[1].cross(jet[2])) / speed.powi(3);
        k.is_finite().then_some(k)
    };
    for span in curve.knots.windows(2) {
        let mut lo = span[0].max(edge.t0);
        let mut hi = span[1].min(edge.t1);
        if hi <= lo {
            continue;
        }
        // Check each conic span from inside at both ends, then search
        // for a tighter turn between them. Only a measured fold counts.
        let step = (hi - lo) * 1e-10;
        let mut k = curvature(lo + step)?.max(curvature(hi - step)?);
        for _ in 0..32 {
            let third = (hi - lo) / 3.0;
            let a = curvature(lo + third)?;
            let b = curvature(hi - third)?;
            k = k.max(a).max(b);
            if k * d > 1.0 + 1e-9 {
                return Some(k.recip());
            }
            if a < b {
                lo += third;
            } else {
                hi -= third;
            }
        }
    }
    None
}

/// The ends of a straight edge.
fn straight(edge: &EdgeRecord) -> Option<(Vec3, Vec3)> {
    let (first, last) = (edge.curve.evaluate(edge.t0).ok()?, edge.curve.evaluate(edge.t1).ok()?);
    let (a, b) = edge.curve.straight_segment(1e-9 * (1.0 + last.sub(first).length()))?;
    (b.sub(a).length() > 0.0 && last.sub(first).length() > 0.0).then_some((first, last))
}

/// The two straight boundary edges of a planar face next to a straight edge of
/// it, as the segments leaving the edge's ends into the face.
struct Walls {
    length: f64,
    /// Along the edge (away from its end) and into the face, per unit length.
    slope: [[f64; 2]; 2],
    segments: [[Vec3; 2]; 2],
    /// The least contact line that counts as one: the body's resolution.
    least: f64,
}

impl Walls {
    fn beside(solid: &BrepSolid, edge: &EdgeRecord, face: &FaceRecord) -> Option<Self> {
        let (first, last) = straight(edge)?;
        let length = last.sub(first).length();
        let tangent = last.sub(first).normalized().ok()?;
        let middle = first.add(last).scale(0.5);
        let into = into_face_direction(face, middle, tangent, middle, tangent, 1e-3 * length.min(1.0)).ok()?;
        let coedges = &face.loops.iter().find(|lp| lp.coedges.iter().any(|coedge| coedge.edge_id == edge.id))?.coedges;
        let at = coedges.iter().position(|coedge| coedge.edge_id == edge.id)?;
        let beside = [coedges[(at + coedges.len() - 1) % coedges.len()].edge_id, coedges[(at + 1) % coedges.len()].edge_id];
        let from = |end: Vec3, along: Vec3| {
            beside.iter().find_map(|id| {
                let (a, b) = straight(solid.edges.iter().find(|other| other.id == *id && other.id != edge.id)?)?;
                let [near, far] = if a.sub(end).length() <= b.sub(end).length() { [a, b] } else { [b, a] };
                let out = far.sub(near).normalized().ok()?;
                (near.sub(end).length() <= 1e-9 * (1.0 + length)).then(|| ([out.dot(along), out.dot(into)], [near, far]))
            })
        };
        let least = crate::Resolution::of(&[solid])?.r;
        let (start, end) = (from(first, tangent)?, from(last, tangent.scale(-1.0))?);
        Some(Self { length, slope: [start.0, end.0], segments: [start.1, end.1], least })
    }

    /// Whether the setback line that leaves the face at `exit` is cut there by
    /// one of the walls, and the contact line at `d` keeps some length
    /// between them.
    fn trim(&self, exit: Vec3, d: f64, band: f64) -> bool {
        let on_wall = self.segments.iter().any(|[near, far]| {
            let run = far.sub(*near);
            let t = (exit.sub(*near).dot(run) / run.dot(run)).clamp(0.0, 1.0);
            near.add(run.scale(t)).sub(exit).length() <= band
        });
        let cut: f64 = self.slope.iter().map(|[along, into]| if *into > 1e-9 { d * along / into } else { 0.0 }).sum();
        on_wall && self.length - cut > self.least
    }
}

/// [`check_chamfer_extent`] with the setback on face `k` at the station
/// `fraction` of the edge's parameter (0 at its start) given by `setback`.
/// With `trimmed`, a station that leaves the face through the wall next to an
/// end of the edge does not count: there the chamfer is cut by that wall
/// ([`Walls`]).
fn check_extent_by_station(solid: &BrepSolid, edge_id: u64, setback: &dyn Fn(usize, f64) -> f64, trimmed: bool, entry: &str) -> Result<(), KernelRefusal> {
    let Ok((edge, faces)) = edge_and_faces(solid, edge_id) else { return Ok(()) };
    if faces.len() != 2 || faces[0].id == faces[1].id {
        return Ok(());
    }
    let band = crate::blend::consumed_band(solid);
    const STATIONS: usize = 8;
    for (k, face) in faces.iter().enumerate() {
        if !is_plane(face) {
            continue;
        }
        let walls = if trimmed { Walls::beside(solid, edge, face) } else { None };
        let mut worst: Option<(f64, f64, f64)> = None; // (how far past, how far the face reaches, the setback)
        for step in 0..=STATIONS {
            // Stations inside the edge (its ends sit on the neighbouring faces' boundaries).
            let f = (step as f64 + 0.5) / (STATIONS + 1) as f64;
            let t = edge.t0 + (edge.t1 - edge.t0) * f;
            let d = setback(k, f);
            if !(d > 0.0) {
                continue;
            }
            let (Ok(point), Ok(tangent)) = (edge.curve.evaluate(t), edge.curve.unit_tangent(t, edge.t0, edge.t1)) else { continue };
            let Ok(into) = into_face_direction(face, point, tangent, point, tangent, 1e-3 * d.min(1.0)) else { continue };
            // On the face: on its carrier (a point past a planar patch
            // projects onto the patch's boundary, some way off) and inside
            // its trim.
            let on_face = |at: f64| -> Option<bool> {
                let probe = point.add(into.scale(at));
                let q = crate::project_point_to_surface(&face.surface, probe).ok()?;
                if q.distance > band {
                    return Some(false);
                }
                let class = crate::parameter_point_in_face(face, crate::Vec2 { x: q.u, y: q.v }, 1e-9).ok()?;
                Some(class != crate::PolygonClass::Outside)
            };
            let Some(fits) = on_face(d) else { continue };
            if !fits {
                // How far the face reaches along that line: back off until inside.
                let (mut lo, mut hi) = (0.0, d);
                for _ in 0..48 {
                    let m = 0.5 * (lo + hi);
                    if on_face(m).unwrap_or(false) { lo = m } else { hi = m }
                }
                if walls.as_ref().is_some_and(|walls| walls.trim(point.add(into.scale(lo)), d, band)) {
                    continue;
                }
                let past = d - lo;
                if past > band && worst.is_none_or(|(w, _, _)| past > w) {
                    worst = Some((past, lo, d));
                }
            }
        }
        if let Some((_, reaches, d)) = worst {
            return Err(KernelRefusal::input(
                KernelStage::Classify,
                "support_extent",
                format!(
                    "{entry}: a setback of {d} is too large for the faces it must lie on — the chamfer would meet face {} \
                     {d:.6} from edge {edge_id}, but that face only reaches {reaches:.6} there; a chamfer plane cut past the \
                     face runs into the next wall, so what would be built is not a chamfer of this edge: reduce the distance",
                    face.id
                ),
            ));
        }
    }
    Ok(())
}

/// [`check_chamfer_extent`] for a rolling ball whose radius at the station
/// `fraction` is `radius(fraction)`: its contact on each planar face lies
/// `radius · cot(φ/2)` from the edge, φ the angle inside the material between
/// the faces (read at the edge's middle). Strict, as a chamfer's: a contact
/// past either face is no blend of the edge.
pub(super) fn check_ball_extent(solid: &BrepSolid, edge_id: u64, radius: &dyn Fn(f64) -> f64, entry: &str) -> Result<(), KernelRefusal> {
    let Ok((edge, faces)) = edge_and_faces(solid, edge_id) else { return Ok(()) };
    if faces.len() != 2 || !faces.iter().all(|f| is_plane(f)) {
        return Ok(());
    }
    let t = 0.5 * (edge.t0 + edge.t1);
    let Ok(point) = edge.curve.evaluate(t) else { return Ok(()) };
    let (Ok((_, n0)), Ok((_, n1))) = (super::analyze::face_plane_normal(faces[0], point), super::analyze::face_plane_normal(faces[1], point)) else { return Ok(()) };
    let inside = std::f64::consts::PI - n0.dot(n1).clamp(-1.0, 1.0).acos();
    if !(inside > 1e-9 && inside < std::f64::consts::PI - 1e-9) {
        return Ok(());
    }
    let cot = 1.0 / (0.5 * inside).tan();
    check_extent_by_station(solid, edge_id, &|_, f| radius(f) * cot, false, entry)
}

#[path = "chamfer_section.rs"]
pub(super) mod chamfer_section;
