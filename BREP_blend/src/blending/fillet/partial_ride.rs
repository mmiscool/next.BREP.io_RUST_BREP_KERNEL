//! The partial ride (`BREP_FILLET_PARTIAL_RIDE`, default on; `=0` turns it off): a round whose
//! rolling ball loses one support over PART of the edge and finds it again,
//! the contact on that support falling into a hole through it (or onto the
//! root of a rod standing out of it) and back out. The suite's contract
//! (fillets/rides-a-hole-rim, fillets/rides-a-rod-root) is that the ball
//! rides the hole's rim there: its centre stays `r` off the other support
//! and `r` from the rim's nearest point, and away from the hole it is the
//! plain ball. The lanes before this one march the plain ball through the
//! hole and fill (or take) the section over air.
//!
//! The site: the plain march of a lone open edge whose contact on one
//! support leaves that face's trim at an interior station and comes back
//! inside before the edge ends. The build: the plain ball up to where its
//! contact meets the rim (bisected), the riding ball between (Newton on the
//! kept contact, the rim's nearest point read by projection), one blend face
//! fitted through both with its rows broken at the two crossings, and a tool
//! of that face, its legs on the supports and the end sections, added to a
//! concave edge or taken from a convex one. `BREP_DEBUG_PARTIAL_RIDE=1`
//! reports each site and build, and why a build declined.
//! `BREP_FILLET_PARTIAL_RIDE_RING=1` (default off) builds a closed edge with a
//! ride at more than one rim (a turned wall's foot) rather than declining it.
//! `BREP_FILLET_PARTIAL_RIDE_REFUSE=1` (default off) refuses a declined site
//! whose plain round is known wrong (`partial_ride_unbuilt`) rather than
//! going on to it.
use super::*;
use crate::blend::stations::Station;
use crate::PolygonClass;

/// `BREP_FILLET_PARTIAL_RIDE` (default on), or the test override.
pub(super) fn switch_on() -> bool {
    crate::switch!("BREP_FILLET_PARTIAL_RIDE", true)
}

/// `BREP_FILLET_PARTIAL_RIDE_REFUSE` (default on), or the test override: a site whose plain
/// round is known wrong and that the ride does not build ([`plain_is_wrong`]) is refused
/// (`partial_ride_unbuilt`) instead of going on to the plain round.
pub(super) fn refuse_on() -> bool {
    crate::switch!("BREP_FILLET_PARTIAL_RIDE_REFUSE", true)
}

/// `BREP_FILLET_PARTIAL_RIDE_RING` (default on), or the test override: a closed edge with a
/// ride at more than one rim is built, its windows' legs on a carrier of revolution laid on that
/// carrier turned about its axis (see [`sheets_of`]), instead of declined.
pub(super) fn ring_on() -> bool {
    crate::switch!("BREP_FILLET_PARTIAL_RIDE_RING", true)
}

/// A closed edge with a ride at more than one rim (a turned wall's foot): its windows' ring is
/// declined unless [`ring_on`] (see [`build`]), and the plain round there is wrong. Elsewhere a
/// declined site may still be rounded rightly by the plain round (a hole straddling the rail,
/// trimmed away).
pub(super) fn plain_is_wrong(found: &Site) -> bool {
    found.closed && found.rims.len() > 1
}

/// The refusal of a site the ride found and could not build.
pub(super) fn unbuilt(found: &Site, radius: f64) -> KernelRefusal {
    KernelRefusal::unsupported(
        KernelStage::Classify,
        "partial_ride_unbuilt",
        format!("fillet: at radius {radius} the ball leaves face {} at {} rims round the closed edge and its ride along them does not build; the plain round would not touch that face", found.face, found.rims.len()),
    )
}

/// Where the plain ball's contact leaves one support and comes back: that
/// support (0: the edge's first mate, 1: its second), its face, and the
/// first and last station (indices into the plain march) whose contact lies
/// off the face.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Site {
    pub side: usize,
    pub face: u64,
    pub off: [usize; 2],
    pub stations: usize,
    /// The edge's sense (by the ball's centre against the first support), and
    /// each run's rim edge's by its dihedral scan (`None` mixed or unread).
    pub convex: bool,
    pub rims: Vec<(u64, Option<bool>)>,
    /// The edge is closed (a turned wall's foot all round).
    pub closed: bool,
}

/// A parameter wrapped into a closed carrier's domain, so a periodic face
/// classifies the point it holds.
fn wrapped(face: &FaceRecord, uv: [f64; 2]) -> [f64; 2] {
    wrapped_on(&face.surface, uv)
}

/// A parameter wrapped into a closed surface's domain.
fn wrapped_on(surface: &crate::NurbsSurface, mut uv: [f64; 2]) -> [f64; 2] {
    if let Ok((closed_u, closed_v)) = surface.closed_directions() {
        if closed_u {
            if let Ok([low, high]) = surface.domain_u() {
                uv[0] = low + (uv[0] - low).rem_euclid(high - low);
            }
        }
        if closed_v {
            if let Ok([low, high]) = surface.domain_v() {
                uv[1] = low + (uv[1] - low).rem_euclid(high - low);
            }
        }
    }
    uv
}

/// Strictly off the face's trim; a point the classifier cannot place, or one
/// on the boundary, is not.
fn off_face(face: &FaceRecord, uv: [f64; 2]) -> bool {
    let uv = wrapped(face, uv);
    matches!(crate::parameter_point_in_face(face, crate::Vec2 { x: uv[0], y: uv[1] }, 1e-6), Ok(PolygonClass::Outside))
}

/// The plain march of the edge: its stations with their edge parameters, in
/// order, the two mates, and the period of a closed edge.
struct Plain<'a> {
    edge: &'a EdgeRecord,
    mates: [crate::blend::stations::BlendMate<'a>; 2],
    stations: Vec<(f64, Station)>,
    period: Option<f64>,
}

impl Plain<'_> {
    /// The plain stations from the first on `side`'s face, once round a
    /// closed edge (back to that station, a period on), with their
    /// parameters unwrapped; `None` when no station is on the face.
    fn from_on(&self, side: usize) -> Option<Vec<(f64, Station, bool)>> {
        let faces = [self.mates[0].face, self.mates[1].face];
        let off: Vec<bool> = self.stations.iter().map(|(_, s)| off_face(faces[side], if side == 0 { s.uv1 } else { s.uv2 })).collect();
        let n = self.stations.len();
        match self.period {
            None => Some(self.stations.iter().zip(&off).map(|((t, s), &o)| (*t, s.clone(), o)).collect()),
            Some(period) => {
                let start = off.iter().position(|&o| !o)?;
                Some((start..=start + n).map(|k| {
                    let (t, s) = &self.stations[k % n];
                    (*t + period * (k / n) as f64, s.clone(), off[k % n])
                }).collect())
            }
        }
    }
}

/// The plain march of `edge_id` at `radius`: an open edge's from the
/// network's mates, a closed edge's once round from the closed lane's.
fn plain_march<'a>(solid: &'a BrepSolid, edge_id: u64, radius: f64) -> Option<Plain<'a>> {
    let edge = solid.edges.iter().find(|e| e.id == edge_id)?;
    let (t0, t1) = (edge.t0, edge.t1);
    if edge.start_vertex_id != edge.end_vertex_id {
        let mates = crate::blend::network::stripe_mates(solid, &[edge_id], radius).ok()?;
        let (edge, first, second) = mates.into_iter().next()?;
        let (stations, [low, high]) = crate::blend::edge::march_open_stations(edge, &first, &second, &|_| radius, 0.0).ok()?;
        if high <= low + 2 {
            return None;
        }
        let stations = (low..=high).map(|i| (t0 + (t1 - t0) * (i - low) as f64 / (high - low) as f64, stations[i].clone())).collect();
        return Some(Plain { edge, mates: [first, second], stations, period: None });
    }
    use crate::blend::stations::{locate_mate, signed_radii, BlendMate};
    let (face_a, loop_a, coedge_a) = locate_mate(solid, edge_id, None).ok()?;
    let (face_b, loop_b, coedge_b) = locate_mate(solid, edge_id, Some((face_a.id, loop_a))).ok()?;
    if face_a.id == face_b.id {
        return None;
    }
    let (rho_a, rho_b) = signed_radii(edge, face_a, coedge_a, face_b, coedge_b, radius).ok()?;
    let first = BlendMate { face: face_a, coedge: coedge_a, loop_index: loop_a, rho: rho_a };
    let second = BlendMate { face: face_b, coedge: coedge_b, loop_index: loop_b, rho: rho_b };
    let marched = crate::blend::stations::march_stations(edge, &first, &second, &|_| radius, None, crate::blend::chain::FoldPolicy::Refuse, crate::blend::stations::MAX_REFINEMENT_DEPTH).ok()?;
    let period = t1 - t0;
    let mut stations: Vec<(f64, Station)> = Vec::new();
    for station in marched {
        let foot = crate::project_point_to_curve(&edge.curve, station.center).ok()?;
        stations.push((t0 + (foot.u - t0).rem_euclid(period), station));
    }
    stations.sort_by(|a, b| a.0.total_cmp(&b.0));
    stations.dedup_by(|b, a| (b.0 - a.0).abs() <= 1e-12 * period.max(1.0));
    if stations.len() > 1 && (stations[0].0 + period - stations[stations.len() - 1].0).abs() <= 1e-12 * period.max(1.0) {
        stations.pop();
    }
    if stations.len() < 8 {
        return None;
    }
    Some(Plain { edge, mates: [first, second], stations, period: Some(period) })
}

/// The runs of `flags` that are off, as index ranges, between stations on.
fn off_runs(flags: &[(f64, Station, bool)]) -> Vec<[usize; 2]> {
    let mut runs = Vec::new();
    let mut k = 0;
    while k < flags.len() {
        if flags[k].2 {
            let start = k;
            while k + 1 < flags.len() && flags[k + 1].2 {
                k += 1;
            }
            runs.push([start, k]);
        }
        k += 1;
    }
    runs
}

/// The partial-ride site of the lone edge `edge_id` at `radius`, read on the
/// plain march; `None` when there is none or the march does not run.
pub(super) fn site(solid: &BrepSolid, edge_id: u64, radius: f64) -> Option<Site> {
    // Every site's rims lie on a loop of a support face other than the
    // edge's, beside the edge (below): without one the march is not run.
    let beside = solid.shells.iter().flat_map(|shell| &shell.faces).any(|face| {
        face.loops.iter().any(|l| l.coedges.iter().any(|c| c.edge_id == edge_id))
            && face.loops.iter().any(|l| !l.coedges.iter().any(|c| c.edge_id == edge_id) && loop_beside_edge(face, l, edge_id))
    });
    if !beside {
        crate::blend::record_count("count.partial_ride.no_loop_beside", 1);
        return None;
    }
    let plain = plain_march(solid, edge_id, radius)?;
    for side in 0..2 {
        let Some(flags) = plain.from_on(side) else { continue };
        // Both ends on the face, some station between them off it.
        if flags[0].2 || flags[flags.len() - 1].2 {
            continue;
        }
        let runs = off_runs(&flags);
        let Some(run) = runs.first() else { continue };
        // Each run's contact leaves the face across a rim of its own: an edge
        // on another loop of the face than the edge's (a hole through it or a
        // rod's root). A contact leaving across the face's own boundary is a
        // third face the blend eats, which the plain round builds.
        // The rim's loop must also lie beside the edge, not around it: a
        // boss's base rim whose contact runs past the face's outer boundary
        // is the concave rim overrun, which the clip builds or refuses by
        // name; ridden over the box's edge it builds a different solid from
        // the clipped fill the reference kernels agree on.
        let face = plain.mates[side].face;
        let own = |rim: &EdgeRecord| {
            face.loops.iter().any(|l| {
                l.coedges.iter().any(|c| c.edge_id == rim.id)
                    && !l.coedges.iter().any(|c| c.edge_id == edge_id)
                    && loop_beside_edge(face, l, edge_id)
            })
        };
        let rims_of_their_own = runs.iter().all(|run| {
            let middle = &flags[(run[0] + run[1]) / 2].1;
            rim_edge(solid, face, edge_id, if side == 0 { middle.p1 } else { middle.p2 }).is_some_and(own)
        });
        if !rims_of_their_own {
            continue;
        }
        let rims: Vec<(u64, Option<bool>)> = runs
            .iter()
            .filter_map(|run| {
                let middle = &flags[(run[0] + run[1]) / 2].1;
                let rim = rim_edge(solid, face, edge_id, if side == 0 { middle.p1 } else { middle.p2 })?;
                let profile = super::analyze::scan_dihedral(solid, rim.id).ok();
                Some((rim.id, profile.and_then(|p| match (p.any_convex, p.any_concave) {
                    (true, false) => Some(true),
                    (false, true) => Some(false),
                    _ => None,
                })))
            })
            .collect();
        let probe = &flags[0].1;
        let first = plain.mates[0].face;
        let outward = crate::blend::stations::raw_normal(&first.surface, probe.uv1[0], probe.uv1[1]).ok()?.scale(if first.same_sense { 1.0 } else { -1.0 });
        let convex = probe.center.sub(probe.p1).dot(outward) < 0.0;
        // The rim turns the other way from the edge: a hole's convex mouth in
        // a concave round's wall, a rod's concave root in a convex one's. A rim
        // turning with the edge (a bore mouth under a convex round, a pocket's
        // corner) is a third face the blend eats, built exact by the plain
        // round (seam_rim and third-face lib tests).
        if !rims.iter().all(|(_, rim)| *rim == Some(!convex)) {
            continue;
        }
        return Some(Site { side, face: plain.mates[side].face.id, off: *run, stations: flags.len(), convex, rims, closed: plain.period.is_some() });
    }
    None
}

/// Count (and with `BREP_DEBUG_PARTIAL_RIDE=1` report) the site of a lone
/// open edge, when the switch is on.
pub(super) fn note(solid: &BrepSolid, edge_id: u64, radius: f64) -> Option<Site> {
    if !switch_on() {
        return None;
    }
    let found = site(solid, edge_id, radius)?;
    crate::blend::record_count("count.partial_ride.site", 1);
    if brep_geometry::env_read::var_os("BREP_DEBUG_PARTIAL_RIDE").is_some() {
        eprintln!("partial ride site: edge {edge_id} radius {radius} face {} side {} off stations {:?} of {} convex {} rims {:?}", found.face, found.side, found.off, found.stations, found.convex, found.rims);
    }
    Some(found)
}

/// Stations in the ride, and the fewest in each plain piece of the edge beside it.
const PLAIN_STATIONS: usize = 25;
const RIDE_STATIONS: usize = 97;

/// The station of the section arc from `p1` to `p2` about `center` (radius
/// `radius`): the rational quadratic's middle weight `cos(φ/2)` and pole.
fn arc_station(uv1: [f64; 2], uv2: [f64; 2], p1: Vec3, p2: Vec3, center: Vec3, radius: f64) -> Option<Station> {
    let (a, b) = (p1.sub(center).normalized().ok()?, p2.sub(center).normalized().ok()?);
    let half = 0.5 * a.dot(b).clamp(-1.0, 1.0).acos();
    let weight = half.cos();
    if weight <= 1e-6 {
        return None;
    }
    let apex = center.add(a.add(b).normalized().ok()?.scale(radius / weight));
    Some(Station { uv1, uv2, p1, p2, center, weight, apex })
}

/// The ride's frame: the edge, its two supports' carriers and signed radii,
/// which of them the ball leaves (`side`) and the rim it rides there.
struct Ride<'a> {
    edge: &'a EdgeRecord,
    surfaces: [&'a crate::NurbsSurface; 2],
    rho: [f64; 2],
    side: usize,
    radius: f64,
    scale: f64,
    period: Option<f64>,
}

impl Ride<'_> {
    /// The edge's point and unit tangent at `t`, wrapped round a closed edge.
    fn section(&self, t: f64) -> Option<(Vec3, Vec3)> {
        let t = match self.period {
            Some(period) => self.edge.t0 + (t - self.edge.t0).rem_euclid(period),
            None => t,
        };
        self.edge.curve.point_and_unit_tangent_extended(t, self.edge.t0, self.edge.t1).ok()
    }

    /// The plain ball's station at `t`, seeded by `seed` (uv1 then uv2).
    fn plain(&self, t: f64, seed: [f64; 4]) -> Option<Station> {
        let (point, tangent) = self.section(t)?;
        let (mut uv, center) = crate::blend::stations::solve_station_centered(self.surfaces[0], self.surfaces[1], self.rho, seed, point, tangent, self.scale).ok()?;
        // With the ring switch: a contact solved past a closed carrier's seam
        // (seeded from the other side of it, near a closed edge's end) is read
        // at its place in the chart, not at the chart's clamped edge.
        if self.period.is_some() && ring_on() {
            let (a, b) = (wrapped_on(self.surfaces[0], [uv[0], uv[1]]), wrapped_on(self.surfaces[1], [uv[2], uv[3]]));
            uv = [a[0], a[1], b[0], b[1]];
        }
        let p1 = self.surfaces[0].evaluate(uv[0], uv[1]).ok()?;
        let p2 = self.surfaces[1].evaluate(uv[2], uv[3]).ok()?;
        arc_station([uv[0], uv[1]], [uv[2], uv[3]], p1, p2, center, self.radius)
    }

    /// The riding ball's station at `t`: its centre `rho` off the kept
    /// support (`1 − side`) and `radius` from the rim's nearest point, in the
    /// section at `t`. Newton on the kept contact's uv from `seed`.
    fn riding(&self, t: f64, seed: [f64; 2], rim: &crate::NurbsCurve) -> Option<Station> {
        let kept = 1 - self.side;
        let (point, tangent) = self.section(t)?;
        let surface = self.surfaces[kept];
        let centre = |u: f64, v: f64| -> Option<(Vec3, Vec3)> {
            let p = surface.evaluate(u, v).ok()?;
            let n = crate::blend::stations::raw_normal(surface, u, v).ok()?.normalized().ok()?;
            Some((p, p.add(n.scale(self.rho[kept]))))
        };
        // The rim's point nearest the centre is the contact, so the ball's
        // distance to it is the one condition besides the section.
        let residual = |x: [f64; 2]| -> Option<([f64; 2], crate::CurveProjection)> {
            let (_, c) = centre(x[0], x[1])?;
            let foot = crate::project_point_to_curve(rim, c).ok()?;
            Some(([c.sub(point).dot(tangent), foot.distance - self.radius], foot))
        };
        let mut x = seed;
        let tolerance = 1e-13 * (1.0 + self.scale);
        let mut last = [f64::NAN; 2];
        for _ in 0..60 {
            let (f, foot) = residual(x)?;
            last = f;
            if f.iter().all(|value| value.abs() <= tolerance) {
                let (p, c) = centre(x[0], x[1])?;
                let q = foot.point;
                let other = crate::project_point_to_surface(self.surfaces[self.side], q).ok()?;
                let (uv_kept, uv_rim) = ([x[0], x[1]], [other.u, other.v]);
                let station = if kept == 0 {
                    arc_station(uv_kept, uv_rim, p, q, c, self.radius)?
                } else {
                    arc_station(uv_rim, uv_kept, q, p, c, self.radius)?
                };
                return Some(station);
            }
            let step = 1e-7 * (1.0 + self.scale);
            let mut jacobian = [[0.0f64; 2]; 2];
            for column in 0..2 {
                let mut probe = x;
                probe[column] += step;
                let (g, _) = residual(probe)?;
                for row in 0..2 {
                    jacobian[row][column] = (g[row] - f[row]) / step;
                }
            }
            let delta = crate::fit::solve_small::<2>(jacobian, f, 2).ok()?;
            for (value, correction) in x.iter_mut().zip(delta) {
                *value -= correction;
            }
        }
        why(None::<()>, &format!("riding Newton at t {t}: residual {last:?}"));
        None
    }
}


/// `value`, reporting `what` on stderr under `BREP_DEBUG_PARTIAL_RIDE=1` when it is `None`.
fn why<T>(value: Option<T>, what: &str) -> Option<T> {
    if value.is_none() && brep_geometry::env_read::var_os("BREP_DEBUG_PARTIAL_RIDE").is_some() {
        eprintln!("partial ride declined: {what}");
    }
    value
}

/// Whether the loop `rim_loop` of `face` lies beside the edge `edge_id` rather
/// than around it, read in the face's parameter plane: a ray from the edge's
/// middle crosses the loop's parameter curves an even number of times. Parity,
/// not winding, so it does not hang on which way each parameter curve runs (a
/// verbatim import's run against its coedge's sense). The ray leaves at an
/// oblique angle: along a parameter axis it ran through the joint of a hole's
/// two half circles in a model symmetric about the edge's middle, where the
/// two ends differ by a rounding and the joint counted once. False when a
/// parameter curve does not evaluate.
fn loop_beside_edge(face: &FaceRecord, rim_loop: &crate::topology::LoopRecord, edge_id: u64) -> bool {
    const SAMPLES: usize = 32;
    let middle = face.loops.iter().flat_map(|l| &l.coedges).find(|c| c.edge_id == edge_id).and_then(|c| {
        let [p0, p1] = c.pcurve.domain().ok()?;
        c.pcurve.evaluate(0.5 * (p0 + p1)).ok()
    });
    let Some(middle) = middle else { return false };
    // The ray's frame: x along the ray, y across it.
    const RAY: f64 = 0.6180339887498949;
    let (cos, sin) = (RAY.cos(), RAY.sin());
    let frame = |p: Vec3| ((p.x - middle.x) * cos + (p.y - middle.y) * sin, (p.y - middle.y) * cos - (p.x - middle.x) * sin);
    let mut crossings = 0usize;
    for c in &rim_loop.coedges {
        let Ok([p0, p1]) = c.pcurve.domain() else { return false };
        let mut previous: Option<Vec3> = None;
        for k in 0..=SAMPLES {
            let Ok(uv) = c.pcurve.evaluate(p0 + (p1 - p0) * k as f64 / SAMPLES as f64) else { return false };
            if let Some(a) = previous {
                let ((ax, ay), (bx, by)) = (frame(a), frame(uv));
                if (ay > 0.0) != (by > 0.0) && ax - ay / (by - ay) * (bx - ax) > 0.0 {
                    crossings += 1;
                }
            }
            previous = Some(uv);
        }
    }
    crossings % 2 == 0
}

/// The rim the ball rides: the boundary edge of the left support nearest the
/// plain contact at the middle of the run off it.
fn rim_edge<'a>(solid: &'a BrepSolid, face: &FaceRecord, edge_id: u64, near: Vec3) -> Option<&'a EdgeRecord> {
    face.loops
        .iter()
        .flat_map(|l| &l.coedges)
        .filter(|c| c.edge_id != edge_id)
        .filter_map(|c| solid.edges.iter().find(|e| e.id == c.edge_id))
        .filter_map(|e| crate::project_point_to_curve(&e.curve, near).ok().map(|p| (e, p.distance)))
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(e, _)| e)
}

/// The partial ride of the lone edge `edge_id`: the plain ball where its
/// contact is on both supports, the ball riding the rim where it is not. The
/// edge is cut into windows, one ride in each (an open edge with one ride is
/// one window, end to end; a closed edge's windows meet halfway between its
/// rides); each window's blend face is fitted through its stations with its
/// rows broken where the ride starts and ends, and sewn into one tool with the
/// others (the blend faces, their legs on the supports, and an open edge's end
/// sections), added to a concave edge or taken from a convex one. `None` when
/// it is not such an edge, or anything along the way declines.
pub(super) fn build(solid: &BrepSolid, edge_id: u64, radius: f64, found: &Site) -> Option<BrepSolid> {
    // A closed edge with a ride at more than one rim: without the ring switch
    // its windows' legs on the turned wall are laid on the wall's own chart,
    // where the window that ends at the chart's seam takes its leg reversed and
    // the tool's boolean fails, so it is declined before the two tries, each a
    // whole failing boolean.
    if plain_is_wrong(found) && !ring_on() {
        crate::blend::record_count("count.partial_ride.closed_rides", 1);
        return why(None, &format!("{} rides on a closed edge", found.rims.len()));
    }
    // The boolean that applies the tool reads the blend face's tangent contact
    // with the supports, and whether it assembles depends on the fit: the
    // plain pieces at the ride's spacing first, then at PLAIN_STATIONS each
    // (bowed walls of the suite: each builds some the other declines).
    build_at(solid, edge_id, radius, true).or_else(|| build_at(solid, edge_id, radius, false))
}

fn build_at(solid: &BrepSolid, edge_id: u64, radius: f64, dense: bool) -> Option<BrepSolid> {
    let found = site(solid, edge_id, radius)?;
    let plain = plain_march(solid, edge_id, radius)?;
    let side = found.side;
    let flags = plain.from_on(side)?;
    let runs = off_runs(&flags);
    let edge = plain.edge;
    let faces = [plain.mates[0].face, plain.mates[1].face];
    // Convex when the ball's centre lies inside the material: behind the
    // first support's outward normal at its contact.
    let probe = &flags[0].1;
    let outward = crate::blend::stations::raw_normal(&faces[0].surface, probe.uv1[0], probe.uv1[1]).ok()?.scale(if faces[0].same_sense { 1.0 } else { -1.0 });
    let convex = probe.center.sub(probe.p1).dot(outward) < 0.0;
    let scale = crate::blend::stations::march_model_scale(&edge.curve, edge.t0, edge.t1, radius).ok()?;
    let ride = Ride { edge, surfaces: [&faces[0].surface, &faces[1].surface], rho: [plain.mates[0].rho, plain.mates[1].rho], side, radius, scale, period: plain.period };
    let seed_of = |s: &Station| [s.uv1[0], s.uv1[1], s.uv2[0], s.uv2[1]];
    let on = |s: &Station| !off_face(faces[side], if side == 0 { s.uv1 } else { s.uv2 });
    // The plain station nearest `t`, for a seed.
    let nearest = |t: f64| -> [f64; 4] {
        let index = flags.iter().enumerate().min_by(|a, b| (a.1 .0 - t).abs().total_cmp(&(b.1 .0 - t).abs())).map_or(0, |(i, _)| i);
        seed_of(&flags[index].1)
    };
    // Where the plain contact meets the rim, bracketed by a station on the
    // face and one off it, by bisection on the plain ball.
    let crossing = |inside: usize, outside: usize| -> Option<(f64, Station)> {
        let (mut a, mut b) = (flags[inside].0, flags[outside].0);
        let mut seed = seed_of(&flags[inside].1);
        let mut kept = flags[inside].1.clone();
        for _ in 0..60 {
            let m = 0.5 * (a + b);
            let station = ride.plain(m, seed)?;
            if on(&station) {
                a = m;
                seed = seed_of(&station);
                kept = station;
            } else {
                b = m;
            }
        }
        Some((a, kept))
    };
    let mut rides = Vec::new();
    for run in &runs {
        let (ta, start) = why(crossing(run[0] - 1, run[0]), "first crossing")?;
        let (tb, finish) = why(crossing(run[1] + 1, run[1]), "second crossing")?;
        let middle = &flags[(run[0] + run[1]) / 2].1;
        let rim = why(rim_edge(solid, faces[side], edge_id, if side == 0 { middle.p1 } else { middle.p2 }), "rim edge")?;
        rides.push((ta, start, tb, finish, rim));
    }
    // The windows: the edge's ends (or once round from the first station on
    // the face), cut halfway between consecutive rides.
    let (w_first, w_last) = (flags[0].0, flags[flags.len() - 1].0);
    let mut bounds = vec![w_first];
    for pair in rides.windows(2) {
        bounds.push(0.5 * (pair[0].2 + pair[1].0));
    }
    bounds.push(w_last);
    if plain.period.is_none() && rides.len() != 1 {
        return why(None, &format!("{} rides on an open edge", rides.len()));
    }
    let kept = 1 - side;
    let kept_uv = |s: &Station| if kept == 0 { s.uv1 } else { s.uv2 };
    let mut sheets = Vec::new();
    for (index, (ta, start, tb, finish, rim)) in rides.iter().enumerate() {
        let (w0, w1) = (bounds[index], bounds[index + 1]);
        if !(w0 < *ta && ta < tb && *tb < w1) {
            return why(None, "window");
        }
        let mut stations: Vec<Station> = Vec::new();
        let mut parameters: Vec<f64> = Vec::new();
        // The plain pieces at the ride's spacing in the parameter (at least
        // PLAIN_STATIONS each): a plain piece along a curved edge is fitted, not
        // extruded, and its fit must hold the supports' tangency as the ride's does.
        let spacing = (tb - ta) / RIDE_STATIONS as f64;
        let count = |length: f64| if dense { ((length / spacing).ceil() as usize).clamp(PLAIN_STATIONS, 8 * RIDE_STATIONS) } else { PLAIN_STATIONS };
        let (before, after) = (count(ta - w0), count(w1 - tb));
        for k in 0..before {
            let t = w0 + (ta - w0) * k as f64 / before as f64;
            stations.push(why(ride.plain(t, nearest(t)), "plain piece before")?);
            parameters.push(t);
        }
        let break_a = stations.len();
        stations.push(start.clone());
        parameters.push(*ta);
        let mut seed = kept_uv(start);
        for k in 1..RIDE_STATIONS {
            let t = ta + (tb - ta) * k as f64 / RIDE_STATIONS as f64;
            let station = why(ride.riding(t, seed, &rim.curve), &format!("riding station {k} t {t}"))?;
            seed = kept_uv(&station);
            stations.push(station);
            parameters.push(t);
        }
        let break_b = stations.len();
        stations.push(finish.clone());
        parameters.push(*tb);
        for k in 1..=after {
            let t = tb + (w1 - tb) * k as f64 / after as f64;
            stations.push(why(ride.plain(t, nearest(t)), "plain piece after")?);
            parameters.push(t);
        }
        if brep_geometry::env_read::var_os("BREP_DEBUG_PARTIAL_RIDE").is_some() {
            eprintln!("partial ride build: edge {edge_id} window [{w0}, {w1}] ride [{ta}, {tb}] rim {}, {} stations, breaks {break_a} {break_b}", rim.id, stations.len());
        }
        let rows = match crate::blend::edge::fit_rows_breaking(&stations, &parameters, &[break_a, break_b]) {
            Ok(rows) => rows,
            Err(e) => return why(None, &format!("fit: {e}")),
        };
        let corner = why(corner_pieces(edge, plain.period, w0, w1), "corner pieces")?;
        let ends = [ride.section(w0)?.0, ride.section(w1)?.0];
        sheets.extend(why(sheets_of(&corner, ends, &rows, &stations, faces, plain.period.is_none(), plain.period.is_some() && ring_on()), "sheets")?);
    }
    // One tool of every window's sheets, joined where they meet.
    let tool = match crate::solid_from_sheets(&sheets, 1e-6 * (1.0 + scale)) {
        Ok(tool) => tool,
        Err(e) => return why(None, &format!("tool: {e}")),
    };
    let built = match super::tool::apply_tool(solid, &tool, convex) {
        Ok(b) => b,
        Err(e) => return why(None, &format!("apply: {e}")),
    };
    let problems = built.validate();
    why(problems.is_empty().then_some(()), &format!("validate: {:?}", problems.iter().take(3).collect::<Vec<_>>()))?;
    Some(built)
}

/// The edge from `w0` to `w1`, in one piece or, round a closed edge's seam, two.
fn corner_pieces(edge: &EdgeRecord, period: Option<f64>, w0: f64, w1: f64) -> Option<Vec<crate::NurbsCurve>> {
    let piece = |a: f64, b: f64| -> Option<crate::NurbsCurve> {
        if (a - edge.t0).abs() <= 1e-12 && (b - edge.t1).abs() <= 1e-12 {
            Some(edge.curve.clone())
        } else {
            super::analyze::edge_piece(&edge.curve, a, b)
        }
    };
    let Some(period) = period else {
        return Some(vec![piece(w0, w1)?]);
    };
    let shift = ((w0 - edge.t0) / period).floor() * period;
    let (a, b) = (w0 - shift, w1 - shift);
    let slack = 1e-12 * period.max(1.0);
    if b <= edge.t1 + slack {
        Some(vec![piece(a, b.min(edge.t1))?])
    } else {
        Some(vec![piece(a, edge.t1)?, piece(edge.t0, b - period)?])
    }
}

/// The sheets of a window's tool: the blend face, its legs on the two
/// supports back to the edge (`corner`, from `ends[0]` to `ends[1]`), and,
/// when `capped`, the end sections.
fn sheets_of(corner: &[crate::NurbsCurve], ends: [Vec3; 2], rows: &crate::blend::stations::FittedRows, stations: &[Station], faces: [&FaceRecord; 2], capped: bool, turn: bool) -> Option<Vec<BrepSolid>> {
    let (first, last) = (stations.first()?, stations.last()?);
    let [u0, u1] = rows.u_domain;
    let [corner0, corner1] = ends;
    let line = |a: Vec3, b: Vec3| crate::make_line(a, b).ok();
    let arc0 = rows.surface.iso_curve_u(u0).ok()?;
    let arc1 = rows.surface.iso_curve_u(u1).ok()?;
    let sheet = |built: Result<BrepSolid, KernelRefusal>, what: &str| match built {
        Ok(sheet) => Some(sheet),
        Err(error) => why(None, &format!("{what}: {error}")),
    };
    let leg = |row: &crate::NurbsCurve, p0: Vec3, p1: Vec3| -> Option<Vec<crate::NurbsCurve>> {
        let mut curves = corner.to_vec();
        curves.push(line(corner1, p1)?);
        curves.push(row.reversed().ok()?);
        curves.push(line(p0, corner0)?);
        Some(curves)
    };
    // With `turn`, a leg on a full carrier of revolution is laid on that carrier
    // turned about its own axis until its seam lies opposite the window's
    // middle: the same surface, its trim inside one period of the chart. On the
    // carrier's own chart a window ending at the seam reads its end there at
    // the wrong end of the period and the leg comes out reversed.
    let carrier = |face: &FaceRecord| -> Option<crate::NurbsSurface> {
        let full = matches!(face.surface.analytic(), Some(crate::AnalyticSurface::RuledRevolution { .. } | crate::AnalyticSurface::Sphere { .. } | crate::AnalyticSurface::Torus { .. }));
        let frame = face.surface.analytic().and_then(|a| a.frame()).filter(|_| turn && full);
        let Some(frame) = frame else { return Some(face.surface.clone()) };
        let piece = &corner[corner.len() / 2];
        let middle = piece.evaluate(0.5 * (piece.knots[0] + piece.knots[piece.knots.len() - 1])).ok()?.sub(frame.origin);
        let angle = middle.dot(frame.y_axis).atan2(middle.dot(frame.x_axis)) + std::f64::consts::PI;
        let turned = |q: &crate::Vec4| -> Option<crate::Vec4> {
            let point = q.point().ok()?.sub(frame.origin).rotate_about(frame.axis, angle);
            Some(crate::Vec4::from_point(frame.origin.add(point), q.w))
        };
        let net = face.surface.control_points.iter().map(|row| row.iter().map(turned).collect::<Option<Vec<_>>>()).collect::<Option<Vec<_>>>()?;
        crate::NurbsSurface::new(face.surface.degree_u, face.surface.degree_v, face.surface.knots_u.clone(), face.surface.knots_v.clone(), net).ok()
    };
    let carriers = [carrier(faces[0])?, carrier(faces[1])?];
    let mut sheets = Vec::new();
    // The blend face: rows cr (first support) and cs (second), the end arcs.
    sheets.push(sheet(crate::face_from_surface_trimmed(&rows.surface, &[vec![rows.cr.clone(), arc1.clone(), rows.cs.reversed().ok()?, arc0.reversed().ok()?]]), "blend sheet")?);
    // The legs: each support's carrier from the edge out to its row.
    sheets.push(sheet(crate::face_from_surface_trimmed(&carriers[0], &[leg(&rows.cr, first.p1, last.p1)?]), "first leg")?);
    sheets.push(sheet(crate::face_from_surface_trimmed(&carriers[1], &[leg(&rows.cs, first.p2, last.p2)?]), "second leg")?);
    // The end sections, each on the plane of its corner and arc; none where
    // two windows of a closed edge meet.
    for (point, station, arc) in [(corner0, first, &arc0), (corner1, last, &arc1)].into_iter().filter(|_| capped) {
        let a = station.p1.sub(point);
        let b = station.p2.sub(point);
        let span = a.length().max(b.length()) * 4.0;
        let x = a.normalized().ok()?;
        let y = a.cross(b).cross(a).normalized().ok()?;
        let origin = point.sub(x.scale(span)).sub(y.scale(span));
        let plane = crate::make_plane(origin, x, y, 2.0 * span, 2.0 * span).ok()?;
        sheets.push(sheet(crate::face_from_surface_trimmed(&plane, &[vec![line(point, station.p1)?, arc.clone(), line(station.p2, point)?]]), "end section")?);
    }
    Some(sheets)
}
