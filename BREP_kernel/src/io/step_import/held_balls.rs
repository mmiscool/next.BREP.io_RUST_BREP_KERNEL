//! Ball faces whose trims reach a pole of their carrier.
//!
//! At a pole of a ball the longitude says nothing, and a trim that ends there is
//! fitted through whatever longitude the projection happened to give. That can
//! put the wrong side of the rim into the face right beside the pole. Such a
//! trim can instead be held to the longitude it reaches the pole at
//! ([`crate::pcurve::HeldPoleEnds`]).
//!
//! Which faces are held is CHOSEN once, when the import is made
//! ([`choose_ball_holds`]), and kept with the feature by STEP entity
//! ([`BallHolds`]); every later run reads the file the same way. A face is held
//! only if it is right afterwards, judged by the file's own rim ([`judge`]), and
//! only if the body is otherwise the same to the bit. A face that stays wrong
//! keeps its first reading and is warned of.

use super::bodies::{build_step_body, flat_step_bodies, step_body_claimed_shells, body_scale, RepresentationUnits, StepBody};
use super::builder::readings::BodyReadings;
use super::parse::{derive_length_scale_mm, parse_data_section, Resolver};
use super::*;
use crate::{parameter_point_in_face, PolygonClass};
use std::f64::consts::PI;

/// The input of an IMPORT3D feature its [`BallHolds`] are kept in.
pub const BALL_HOLDS_PARAM: &str = "stepBallHolds";
/// The way the faces are chosen and held; a list made another way is not replayed.
const READING: u64 = 1;
/// The code of the warning for ball faces that cover the wrong side of their rim.
pub(crate) const BALL_SIDE: &str = "import.ball_side";
/// The code of the warning for a list that was not replayed.
pub(crate) const NOT_REPLAYED: &str = "import.ball_holds_not_replayed";

/// What was chosen for the ball faces of one STEP file.
#[derive(Clone, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct BallHolds {
    reading: u64,
    /// Length and FNV-1a of the text it was chosen for.
    file: String,
    /// `ADVANCED_FACE`s whose trims are held at the poles.
    held: Vec<usize>,
    /// Those that cover the wrong side of their rim beside a pole, as read.
    wrong: Vec<usize>,
}

impl BallHolds {
    /// Whether this was chosen for `text`.
    fn is_for(&self, text: &str) -> bool {
        self.file == print_of(text)
    }

    pub(super) fn of_faces(held: &[usize]) -> Self {
        Self { held: held.to_vec(), ..Default::default() }
    }

    pub(super) fn holds(&self, face: usize) -> bool {
        self.held.contains(&face)
    }

    /// Whether each face held is one of `built`, the faces of the file the bodies
    /// were built from, and no more than one.
    pub(super) fn all_in(&self, built: &[usize]) -> bool {
        self.held.iter().all(|face| built.iter().filter(|one| *one == face).count() == 1)
    }

    /// The warning a body with these faces carries, if any is known to be wrong.
    pub(super) fn warning(&self, readings: &BodyReadings) -> Option<crate::Approximation> {
        let count = readings.face_refs.values().filter(|(face, _)| self.wrong.contains(face)).count();
        let faces = if count == 1 { "a ball-shaped face covers".to_string() } else { format!("{count} ball-shaped faces cover") };
        (count > 0).then(|| warning(BALL_SIDE, count as f64, format!(
            "{faces} the wrong side of the edge next to a pole of the ball. Check the body there: cuts through that face, and what is inside or outside it, may be wrong."
        )))
    }

    /// The list stored with a feature, if it is one for `text`; else why not.
    pub(super) fn stored(value: &serde_json::Value, text: &str) -> Result<Self, &'static str> {
        let holds: Self = serde_json::from_value(value.clone()).map_err(|_| "it cannot be read")?;
        if holds.reading != READING {
            return Err("it was made by another version");
        }
        if !holds.is_for(text) {
            return Err("the file was replaced");
        }
        Ok(holds)
    }
}

pub(super) fn not_replayed(why: &str) -> crate::Approximation {
    warning(NOT_REPLAYED, 1.0, format!(
        "the repair of ball-shaped faces kept with this import was not used: {why}. The file was read without it. Import the file again to have it chosen anew."
    ))
}

fn warning(code: &str, measured: f64, message: String) -> crate::Approximation {
    crate::Approximation {
        code: code.to_string(),
        body: String::new(),
        measured,
        bar: 0.0,
        volume_bound: None,
        edges: Vec::new(),
        budget: None,
        fit_tolerance: None,
        part: None,
        message,
    }
}

fn print_of(text: &str) -> String {
    format!("{}-{:016x}", text.len(), crate::snapshot::fnv1a(text.as_bytes()))
}

/// Whether [`choose_ball_holds`] has anything to look at in `text`: whether an
/// import of it is to be sent to the background for the choice.
pub fn may_choose_ball_holds(text: &str) -> bool {
    crate::switch!("BREP_STEP_HOLD_BALL_POLES", false) && text.contains("SPHERICAL_SURFACE")
}

/// Choose the ball faces of a STEP file being imported now; `None` where there
/// is nothing to hold and nothing to warn of. Builds every body with a ball face
/// that has an edge at a pole once more, and up to twice again where one is held.
/// A file with an assembly structure is not asked.
pub fn choose_ball_holds(text: &str) -> Result<Option<BallHolds>, String> {
    if !may_choose_ball_holds(text) {
        return Ok(None);
    }
    args::boundary(|| choose(text))
}

fn choose(text: &str) -> Result<Option<BallHolds>, String> {
    let started = web_time::Instant::now();
    let entities = parse_data_section(text)?;
    let read = started.elapsed().as_secs_f64();
    let resolver = Resolver::new(&entities, derive_length_scale_mm(&entities)).without_trim_readings();
    if !super::bodies::structure_edges(&entities, &resolver).is_empty() {
        return Ok(None);
    }
    let units = RepresentationUnits::new(&entities);
    let units = units.differs_from(resolver.length_scale).then_some(units);
    let mut found = BallHolds { reading: READING, file: print_of(text), ..Default::default() };
    let screened = std::sync::atomic::AtomicU64::new(0);
    let prepared = started.elapsed().as_secs_f64();
    let chosen = side_by_side(flat_step_bodies(&resolver, &entities), |body| {
        let scaled = resolver.with_length_scale(units.as_ref().map_or(resolver.length_scale, |units| body_scale(units, body, &[], resolver.length_scale)));
        let screening = web_time::Instant::now();
        let suspects = faces_at_a_pole(&scaled, body);
        screened.fetch_add(screening.elapsed().as_micros() as u64, std::sync::atomic::Ordering::Relaxed);
        if suspects.is_empty() { Default::default() } else { choose_in(&scaled, body, &suspects) }
    });
    if crate::profile::profile_enabled() {
        let screened = screened.into_inner() as f64 * 1e-6;
        profile_line!("step_import.ball_choice bodies={} seconds: read={read:.3} prepared={prepared:.3} screened={screened:.3} (all bodies) whole={:.3}", chosen.len(), started.elapsed().as_secs_f64());
    }
    for (held, wrong) in chosen {
        found.held.extend(held);
        found.wrong.extend(wrong);
    }
    for list in [&mut found.held, &mut found.wrong] {
        list.sort_unstable();
        list.dedup();
    }
    Ok((!found.held.is_empty() || !found.wrong.is_empty()).then_some(found))
}

/// `ask` of each of `items`, on the import's pool where there is one.
fn side_by_side<K: Send, T: Send>(items: Vec<K>, ask: impl Fn(K) -> T + Sync + Send) -> Vec<T> {
    #[cfg(feature = "parallel")]
    return super::bodies::map_on_pool(items, ask);
    #[cfg(not(feature = "parallel"))]
    items.into_iter().map(ask).collect()
}

/// The ball faces of `body` with an edge through or at a pole, read from the
/// file's entities alone. What cannot be read is left out.
fn faces_at_a_pole(resolver: &Resolver, body: StepBody) -> Vec<usize> {
    let shells = step_body_claimed_shells(resolver, body).unwrap_or_default();
    shells.into_iter().filter_map(|shell| super::bodies::shell_face_refs_pub(resolver, shell)).flatten().filter(|&face| touches_a_pole(resolver, face).unwrap_or(false)).collect()
}

fn touches_a_pole(resolver: &Resolver, face: usize) -> Result<bool, String> {
    let entity = resolver.get(face)?;
    let face = entity.find("ADVANCED_FACE").or_else(|| entity.find("FACE_SURFACE")).ok_or("no face")?;
    let carrier = resolver.get(arg(face, 2, "face")?.as_ref_id()?)?;
    let Some(ball) = carrier.find("SPHERICAL_SURFACE") else { return Ok(false) };
    let frame = resolver.placement(arg(ball, 1, "SPHERICAL_SURFACE")?.as_ref_id()?)?;
    let radius = resolver.length(arg(ball, 2, "SPHERICAL_SURFACE")?.as_real()?);
    let poles = [1.0, -1.0].map(|way| frame.origin.add(frame.z.scale(way * radius)));
    for bound in arg(face, 1, "face")?.as_list()? {
        let bound = resolver.get(bound.as_ref_id()?)?;
        let Some(bound) = bound.find("FACE_OUTER_BOUND").or_else(|| bound.find("FACE_BOUND")) else { continue };
        let Some(walk) = resolver.get(arg(bound, 1, "FACE_BOUND")?.as_ref_id()?)?.find("EDGE_LOOP") else { continue };
        for oriented in arg(walk, 1, "EDGE_LOOP")?.as_list()? {
            let oriented = resolver.get(oriented.as_ref_id()?)?.find("ORIENTED_EDGE").ok_or("no edge")?;
            let edge = resolver.get(arg(oriented, 3, "ORIENTED_EDGE")?.as_ref_id()?)?.find("EDGE_CURVE").ok_or("no edge")?;
            let ends = [arg(edge, 1, "EDGE_CURVE")?.as_ref_id()?, arg(edge, 2, "EDGE_CURVE")?.as_ref_id()?];
            let [from, to] = [resolver.step_vertex_point(ends[0])?, resolver.step_vertex_point(ends[1])?];
            let curve = resolver.resolve_edge_curve(arg(edge, 3, "EDGE_CURVE")?.as_ref_id()?, from, to, !arg(edge, 4, "EDGE_CURVE")?.enum_is("F"), ends[0] == ends[1])?;
            for pole in poles {
                // The curve lies in the box of its control points.
                if box_room(&curve, pole) > NEAR_POLE * radius {
                    continue;
                }
                if crate::project_point_to_curve(&curve, pole)?.distance <= NEAR_POLE * radius {
                    return Ok(true);
                }
            }
        }
    }
    Ok(false)
}

/// How far `point` is from the box round the control points of `curve`; none
/// where a weight is not positive.
fn box_room(curve: &NurbsCurve, point: Vec3) -> f64 {
    let (mut low, mut high) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for p in &curve.control_points {
        if !(p.w > 0.0) {
            return 0.0;
        }
        for (k, x) in [p.x / p.w, p.y / p.w, p.z / p.w].into_iter().enumerate() {
            (low[k], high[k]) = (low[k].min(x), high[k].max(x));
        }
    }
    let off = [point.x, point.y, point.z].into_iter().enumerate().map(|(k, x)| (low[k] - x).max(x - high[k]).max(0.0));
    off.map(|x| x * x).sum::<f64>().sqrt()
}

/// An edge this near a pole may be cut there by the import, of the radius.
const NEAR_POLE: f64 = 1e-3;

/// The faces of one body to hold, and those that stay wrong.
fn choose_in(resolver: &Resolver, body: StepBody, suspects: &[usize]) -> (Vec<usize>, Vec<usize>) {
    let started = web_time::Instant::now();
    let mut laps = Vec::new();
    let mut lap = |name: &'static str| laps.push((name, started.elapsed().as_secs_f64()));
    let Ok(first) = build_step_body(resolver, body) else { return Default::default() };
    lap("built");
    let today: Vec<(usize, Verdict)> = suspects.iter().filter_map(|&face| Some((face, judge(&first, face)?))).collect();
    lap("judged");
    if crate::profile::profile_enabled() {
        for (face, v) in &today {
            profile_line!("step_import.ball_face #{face} wrong={} miss={:.2e} floor={:.2e} right_out={} right_in={} edge_at_pole={}", v.wrong, v.miss, v.floor, v.right[0], v.right[1], v.edge_at_pole);
        }
    }
    let mut wrong: Vec<usize> = today.iter().filter(|(_, verdict)| verdict.wrong > 0 && verdict.miss >= verdict.floor).map(|(face, _)| *face).collect();
    // An edge wholly at a pole keeps no longitude to be held to.
    let mut held: Vec<usize> = today.iter().filter(|(_, verdict)| verdict.wrong > 0 && !verdict.edge_at_pole).map(|(face, _)| *face).collect();
    for last in [false, true] {
        if held.is_empty() {
            break;
        }
        let Ok(second) = build_step_body(&resolver.holding(&held), body) else {
            held.clear();
            break;
        };
        lap("built held");
        let before = held.len();
        held.retain(|&face| {
            let first = today.iter().find(|(one, _)| *one == face).map(|(_, verdict)| verdict);
            let second = judge(&second, face);
            let refused = match first.zip(second.as_ref()) {
                Some((first, second)) => second.fails_to_mend(first),
                None => Some("its edges do not tell".to_string()),
            };
            if let Some(why) = refused.as_ref().filter(|_| crate::profile::profile_enabled()) {
                profile_line!("step_import.ball_not_held #{face} {why}");
            }
            refused.is_none()
        });
        lap("judged held");
        if held.len() == before {
            let same = same_but_for_trims(&first, &second, &held);
            lap("compared");
            if !same || !closes_no_worse(&first.0, &second.0) {
                held.clear();
            }
            lap("closed");
            break;
        }
        // Some fell out: the body with the rest is another, and is asked itself.
        if last {
            held.clear();
        }
    }
    wrong.retain(|face| !held.contains(face));
    if crate::profile::profile_enabled() {
        profile_line!("step_import.ball_holds faces={} asked={} judged={} held={} wrong={} seconds={laps:.2?}", first.1.face_refs.len(), suspects.len(), today.len(), held.len(), wrong.len());
    }
    (held, wrong)
}

type Built = (BrepSolid, BodyReadings);

/// The one built face `face` of the file is, and its ball.
fn ball_of(built: &Built, face: usize) -> Option<(&FaceRecord, Vec3, f64)> {
    let mut all = built.0.shells.iter().flat_map(|shell| &shell.faces).filter(|record| built.1.face_refs.get(&record.id).is_some_and(|(of, _)| *of == face));
    let record = all.next().filter(|_| all.next().is_none())?;
    let (centre, radius) = record.surface.analytic()?.sphere_geometry()?;
    Some((record, centre, radius))
}

/// Whether the two bodies differ in nothing but the trims of the faces `held`.
fn same_but_for_trims(first: &Built, second: &Built, held: &[usize]) -> bool {
    let mut undone = second.0.clone();
    if first.0.shells.len() != undone.shells.len() || first.1.face_refs != second.1.face_refs {
        return false;
    }
    for (old, new) in first.0.shells.iter().zip(&mut undone.shells) {
        for (old, new) in old.faces.iter().zip(&mut new.faces) {
            if !first.1.face_refs.get(&old.id).is_some_and(|(face, _)| held.contains(face)) {
                continue;
            }
            for (old, new) in old.loops.iter().zip(&mut new.loops) {
                for (old, new) in old.coedges.iter().zip(&mut new.coedges) {
                    new.pcurve = old.pcurve.clone();
                }
            }
        }
    }
    matches!((serde_json::to_string(&first.0), serde_json::to_string(&undone)), (Ok(a), Ok(b)) if a == b)
}

/// The spans the closure of either reading may take.
const CLOSURE_SPANS: usize = 10_000_000;
/// The rise, both quadrature errors charged, that is none, in bars.
const NO_RISE: f64 = 1e-3;

/// Whether every shell of `second` is shown to close no worse than that of
/// `first`, by the first one's bar.
fn closes_no_worse(first: &BrepSolid, second: &BrepSolid) -> bool {
    use brep_topology::soundness::{shell_vector_areas_with_budget, ClosureReading};
    let read = |solid: &BrepSolid| -> Option<Vec<[f64; 3]>> {
        let report = shell_vector_areas_with_budget(solid, CLOSURE_SPANS);
        if !report.unreadable.is_empty() || report.shells.len() != solid.shells.len() {
            return None;
        }
        report.shells.iter().map(|area| {
            let ClosureReading::Measured { residual, bar, .. } = area.reading() else { return None };
            let read = [residual, bar, area.quadrature_error];
            (area.closed && read.iter().all(|x| x.is_finite())).then_some(read)
        }).collect()
    };
    let (Some(a), Some(b)) = (read(first), read(second)) else { return false };
    a.len() == b.len() && a.iter().zip(&b).all(|(a, b)| (b[0] - a[0]) + a[2] + b[2] <= NO_RISE * a[1] && (a[0] > a[1] || b[0] <= a[1]))
}

/// The least directions answered rightly on either side of a changed trim, next
/// to the pole it ends at.
const SIDED: usize = 8;

/// A miss from here on is told to the user, of the ball's radius: wherever the
/// body stands, the same ball is spoken of alike.
const TOLD: f64 = 1e-4;

/// Where a ball face has a set of directions, against where the file's rim puts them.
struct Verdict {
    /// What the rim says of each; `None` where it does not tell.
    told: Vec<Option<bool>>,
    /// What the face answers to each: rightly or not; `None` where it is not
    /// told, or lies on the face's own edge.
    answers: Vec<Option<bool>>,
    /// Those the face has on the other side, or cannot place.
    wrong: usize,
    /// The farthest of those from the rim, in radii of the ball.
    miss: f64,
    /// How many were answered rightly, in the face and out of it.
    right: [usize; 2],
    /// The least miss a user is told of, in radii.
    floor: f64,
    /// By coedge: the trim, whether it ends at a pole, and how many directions
    /// beside it close to a pole are placed rightly, in the face and out of it.
    trims: Vec<(NurbsCurve, bool, [usize; 2])>,
    /// An edge of the file lies wholly at a pole.
    edge_at_pole: bool,
}

impl Verdict {
    /// The next direction: where the rim puts it, what the face answers, and
    /// how far from the rim it is.
    fn note(&mut self, told: Option<bool>, answer: Option<bool>, off: f64) {
        self.told.push(told);
        self.answers.push(answer);
        match (told, answer) {
            (Some(within), Some(true)) => self.right[usize::from(within)] += 1,
            (_, Some(false)) => {
                self.wrong += 1;
                self.miss = self.miss.max(off);
            }
            _ => {}
        }
    }

    /// Why this reading is not one that is right where `first` was not, shown
    /// to be so beside every trim that changed; `None` where it is.
    fn fails_to_mend(&self, first: &Self) -> Option<String> {
        if first.wrong == 0 {
            return Some("right as first read".into());
        }
        if self.wrong > 0 {
            return Some(format!("still wrong={} miss={:.2e} (was {} {:.2e})", self.wrong, self.miss, first.wrong, first.miss));
        }
        if self.told != first.told || self.trims.len() != first.trims.len() {
            return Some("its edges changed".into());
        }
        // On the new edge a face does not answer, and that mends nothing.
        let open = first.answers.iter().zip(&self.answers).filter(|(was, now)| **was == Some(false) && **now != Some(true)).count();
        if open > 0 {
            return Some(format!("{open} of {} wrong places lie on its new edge", first.wrong));
        }
        self.trims.iter().zip(&first.trims).find_map(|((new, at_pole, beside), (old, ..))| {
            let same = matches!((serde_json::to_string(new), serde_json::to_string(old)), (Ok(a), Ok(b)) if a == b);
            if same || (*at_pole && beside.iter().all(|&right| right >= SIDED)) {
                None
            } else if !*at_pole {
                Some("a trim that ends at no pole changed".into())
            } else {
                Some(format!("shown right beside its changed trim only out={} in={}", beside[0], beside[1]))
            }
        })
    }
}

/// Ask of the ball face `face` where it has some directions, and of the file's
/// edges where they are. The directions hang on the edges and the carrier's
/// poles alone, so another reading of the file is asked the same ones. `None`
/// where the edges do not tell.
fn judge(built: &Built, face: usize) -> Option<Verdict> {
    let (record, centre, radius) = ball_of(built, face)?;
    let edges = built.0.edges.iter().map(|edge| (edge.id, edge)).collect();
    asked(record, &edges, centre, radius).ok().flatten()
}

fn asked(face: &FaceRecord, edges: &HashMap<u64, &EdgeRecord>, centre: Vec3, radius: f64) -> Result<Option<Verdict>, String> {
    let rim = Rim::read(face, edges, centre, radius, 512)?;
    if !rim.sided {
        return Ok(None);
    }
    let [u0, u1] = face.surface.domain_u()?;
    let poles = face.surface.domain_v()?.map(|v| face.surface.evaluate(0.5 * (u0 + u1), v)?.sub(centre).normalized());
    let [low, high] = poles;
    let poles = [low?, high?];
    let place = |d: Vec3| -> Option<PolygonClass> {
        let read = || -> Result<PolygonClass, String> {
            let at = crate::project_point_to_surface(&face.surface, centre.add(d.scale(radius)))?;
            let band = brep_topology::classification::surface_uv_band(&face.surface, at.u, at.v, 1e-12 * radius);
            parameter_point_in_face(face, crate::Vec2 { x: at.u, y: at.v }, band)
        };
        read().ok()
    };
    // On its own edge a face says nothing; an error is no right answer.
    let right = |d: Vec3, within: bool| match place(d) {
        Some(PolygonClass::Boundary) => None,
        Some(PolygonClass::Inside) => Some(within),
        Some(PolygonClass::Outside) => Some(!within),
        None => Some(false),
    };
    // Nearer the rim than this the import's own bar for a trim leaves the side open.
    let bar = 4.0 * (brep_geometry::PCURVE_REFINEMENT_TOLERANCE + rim.off) / radius;
    let mut verdict = Verdict { told: Vec::new(), answers: Vec::new(), wrong: 0, miss: 0.0, right: [0; 2], floor: bar.max(TOLD), trims: Vec::new(), edge_at_pole: false };

    // All over the ball, closer about its poles, and on both sides of the rim there.
    let clear = bar.max(1e-4);
    let turn = PI * (3.0 - 5.0_f64.sqrt());
    let mut directions: Vec<Vec3> = (0..800).map(|i| {
        let height = 1.0 - (2 * i + 1) as f64 / 800.0;
        let (sin, cos) = (i as f64 * turn).sin_cos();
        let across = (1.0 - height * height).sqrt();
        Vec3::new(across * cos, across * sin, height)
    }).collect();
    for pole in poles {
        let x = pole.perpendicular()?;
        let y = pole.cross(x);
        directions.push(pole);
        directions.extend((0..400).map(|i| {
            let off = 0.05 * ((i as f64 + 0.5) / 400.0).powi(2);
            let (sin, cos) = (i as f64 * turn).sin_cos();
            pole.scale(off.cos()).add(x.scale(off.sin() * cos)).add(y.scale(off.sin() * sin))
        }));
    }
    for (a, b) in rim.chords() {
        let on = a.add(b).scale(0.5);
        if a.sub(b).length() > 1e-12 && poles.iter().any(|pole| pole.sub(on).length() < 0.2) {
            let side = on.cross(b.sub(a)).normalized()?;
            for step in [-4.0, -1.5, 1.5, 4.0] {
                directions.push(on.add(side.scale(step * clear)).normalized()?);
            }
        }
    }
    for d in directions {
        let room = rim.room(d);
        let told = if room < clear { None } else { rim.holds(d)? };
        verdict.note(told, told.and_then(|within| right(d, within)), room);
    }

    // Closer still where an edge comes near a pole: on either side of the file's
    // own curve, by its tangent there, clear of every other edge of the face.
    let mut walks = Vec::new();
    for coedge in face.loops.iter().flat_map(|lp| &lp.coedges) {
        let edge = *edges.get(&coedge.edge_id).ok_or("step_import: a coedge without its edge")?;
        if edge.degenerate {
            continue;
        }
        let line = (0..=512).map(|k| on_edge(edge, centre, k as f64 / 512.0)).collect::<Result<Vec<_>, _>>()?;
        walks.push((edge, coedge, line));
    }
    for (index, (edge, coedge, line)) in walks.iter().enumerate() {
        let (mut at_pole, mut beside) = (false, [0; 2]);
        for pole in poles {
            let at = centre.add(pole.scale(radius));
            verdict.edge_at_pole |= pole_local(edge, at);
            at_pole |= [line[0], line[512]].iter().any(|end| end.sub(pole).length() * radius <= brep_geometry::tolerance::DEFAULT_MODEL);
            let foot = crate::project_point_to_curve(&edge.curve, at)?;
            let middle = ((foot.u - edge.t0) / (edge.t1 - edge.t0)).clamp(0.0, 1.0);
            if on_edge(edge, centre, middle)?.sub(pole).length() > 1e-2 {
                continue;
            }
            for k in (-60_i32..=60).filter(|k| *k != 0) {
                let share = middle + 0.3 * (k as f64 / 60.0).powi(5);
                if !(1e-9..=1.0 - 1e-9).contains(&share) {
                    continue;
                }
                let here = on_edge(edge, centre, share)?;
                let way = on_edge(edge, centre, (share + 1e-7).min(1.0))?.sub(on_edge(edge, centre, (share - 1e-7).max(0.0))?);
                if way.length() < 1e-13 {
                    continue;
                }
                let left = rim.left(here, way.normalized()?.scale(if coedge.forward { 1.0 } else { -1.0 }))?;
                let others = walks.iter().enumerate().filter(|(other, _)| *other != index).flat_map(|(_, (.., line))| line.windows(2));
                let least = others.fold(f64::INFINITY, |least, pair| least.min(off_chord(here, pair[0], pair[1])));
                for step in [bar, 4.0 * bar].into_iter().filter(|step| least >= 10.0 * step) {
                    for within in [true, false] {
                        let d = here.add(left.scale(if within { step } else { -step })).normalized()?;
                        let answer = right(d, within);
                        beside[usize::from(within)] += usize::from(answer == Some(true));
                        verdict.note(Some(within), answer, step);
                    }
                }
            }
        }
        verdict.trims.push((coedge.pcurve.clone(), at_pole, beside));
    }
    Ok(Some(verdict))
}

/// The direction from `centre` to the point at `share` of `edge`'s range.
fn on_edge(edge: &EdgeRecord, centre: Vec3, share: f64) -> Result<Vec3, String> {
    edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * share)?.sub(centre).normalized()
}

fn off_chord(d: Vec3, a: Vec3, b: Vec3) -> f64 {
    let way = b.sub(a);
    let t = (d.sub(a).dot(way) / way.dot(way).max(1e-300)).clamp(0.0, 1.0);
    d.sub(a.add(way.scale(t))).length()
}

/// Whether the whole of `edge` lies within the linear tolerance of `pole`: the
/// hull of its control points between its ends holds it.
fn pole_local(edge: &EdgeRecord, pole: Vec3) -> bool {
    let within = || -> Result<bool, String> {
        let [from, to] = edge.curve.domain()?;
        let mut curve = edge.curve.clone();
        if edge.t0 > from {
            curve = curve.split(edge.t0)?.1;
        }
        if edge.t1 < to {
            curve = curve.split(edge.t1)?.0;
        }
        Ok(curve.control_points.iter().all(|p| p.w > 0.0 && Vec3::new(p.x / p.w, p.y / p.w, p.z / p.w).sub(pole).length() <= brep_geometry::tolerance::DEFAULT_MODEL))
    };
    within().unwrap_or(false)
}

/// The rim of a ball face as its edges' own curves draw it, in directions from
/// the ball's centre. Seen from outside the body, the face lies to its left.
struct Rim {
    /// Farthest the edges stand off the ball.
    off: f64,
    /// Closed, the last point before the first.
    loops: Vec<Vec<Vec3>>,
    /// Points on it, the way along it there and the size of the edge, for
    /// the edges the face has on one side only.
    beside: Vec<(Vec3, Vec3, f64)>,
    /// 1 where the body's outside is the ball's, -1 where it is the ball's inside.
    outward: f64,
    /// Where the loops are drawn from, far from all of them.
    from: Vec3,
    /// The turns of the loops round a direction in the face.
    inside: i64,
    /// Every place asked along the rim, clear of its corners, says the same of
    /// where the face is.
    sided: bool,
}

impl Rim {
    fn read(face: &FaceRecord, edges: &HashMap<u64, &EdgeRecord>, centre: Vec3, radius: f64, stations: usize) -> Result<Self, String> {
        let mut uses: HashMap<u64, usize> = HashMap::default();
        for coedge in face.loops.iter().flat_map(|lp| &lp.coedges) {
            *uses.entry(coedge.edge_id).or_insert(0) += 1;
        }
        let mut rim = Rim { off: 0.0, loops: Vec::new(), beside: Vec::new(), outward: 1.0, from: Vec3::new(0.0, 0.0, 1.0), inside: 0, sided: false };
        for lp in &face.loops {
            let mut points: Vec<Vec3> = Vec::new();
            for coedge in &lp.coedges {
                let edge = *edges.get(&coedge.edge_id).ok_or("step_import: a coedge without its edge")?;
                if edge.degenerate {
                    continue;
                }
                let direction = |t: f64| edge.curve.evaluate(t)?.sub(centre).normalized();
                // A station between every two, for the area at half the step.
                let mut at = edge_stations(edge, stations / 2);
                at = at.windows(2).flat_map(|pair| [pair[0], 0.5 * (pair[0] + pair[1])]).chain(at.last().copied()).collect();
                if !coedge.forward {
                    at.reverse();
                }
                for &t in &at {
                    rim.off = rim.off.max((edge.curve.evaluate(t)?.sub(centre).length() - radius).abs());
                }
                let mut along = at.iter().map(|&t| direction(t)).collect::<Result<Vec<_>, _>>()?;
                if uses[&coedge.edge_id] == 1 {
                    let steps: Vec<f64> = along.windows(2).map(|pair| pair[1].sub(pair[0]).length()).collect();
                    let whole: f64 = steps.iter().sum();
                    for share in [0.02, 0.2, 0.5, 0.8, 0.98] {
                        let mut left = share * whole;
                        let index = steps.iter().position(|step| {
                            left -= step;
                            left <= 0.0
                        });
                        let index = index.unwrap_or(steps.len() - 1);
                        let into = (1.0 + left / steps[index].max(1e-300)).clamp(0.0, 1.0);
                        let on = direction(at[index] + (at[index + 1] - at[index]) * into)?;
                        rim.beside.push((on, along[index + 1].sub(along[index]).normalized()?, whole.min(1.0)));
                    }
                }
                along.pop(); // the next edge's first
                points.append(&mut along);
            }
            if points.len() > 2 {
                rim.loops.push(points);
            }
        }
        let Some(&(on, ..)) = rim.beside.get(2) else { return Ok(rim) };
        let at = crate::project_point_to_surface(&face.surface, centre.add(on.scale(radius)))?;
        rim.outward = if (face.surface.normal(at.u, at.v)?.dot(on) > 0.0) == face.same_sense { 1.0 } else { -1.0 };
        let mut most = 0.0;
        for d in far_directions()? {
            let room = rim.room(d);
            if room > most {
                (most, rim.from) = (room, d);
            }
        }
        let (mut votes, mut clear) = (Vec::new(), Vec::new());
        for &(on, way, size) in &rim.beside {
            // Nearer the edge too: a step may pass over a face narrower than
            // it, at every edge alike, and then the outside is taken for the
            // face with one voice.
            for (index, step) in [1e-2, 3e-3, 1e-3, 3e-4].map(|share| share * size).into_iter().enumerate() {
                let d = on.add(rim.left(on, way)?.scale(step)).normalized()?;
                let turns = rim.turns(d)?;
                if index == 0 {
                    votes.push(turns);
                }
                if rim.room(d) >= 0.5 * step {
                    clear.push(turns);
                }
            }
        }
        votes.sort_unstable();
        rim.inside = votes[votes.len() / 2];
        rim.sided = clear.len() > 1 && clear.iter().all(|turns| *turns == rim.inside);
        Ok(rim)
    }

    /// The way from the rim into the face.
    fn left(&self, on: Vec3, way: Vec3) -> Result<Vec3, String> {
        Ok(on.cross(way).normalized()?.scale(self.outward))
    }

    fn chords(&self) -> impl Iterator<Item = (Vec3, Vec3)> + '_ {
        self.loops.iter().flat_map(|points| (0..points.len()).map(|index| (points[index], points[(index + 1) % points.len()])))
    }

    /// How far `d` is from the rim.
    fn room(&self, d: Vec3) -> f64 {
        self.chords().fold(f64::INFINITY, |least, (a, b)| least.min(off_chord(d, a, b)))
    }

    /// Turns of the loops round `d`, drawn on a plane from `from`: those of a
    /// direction in the face and of one out of it differ by one.
    fn turns(&self, d: Vec3) -> Result<i64, String> {
        let c = self.from;
        if d.dot(c) > 1.0 - 1e-9 {
            return Ok(0);
        }
        let x = c.cross(if c.x.abs() < 0.8 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) }).normalized()?;
        let y = c.cross(x);
        let draw = |v: Vec3| (v.dot(x) / (1.0 - v.dot(c)), v.dot(y) / (1.0 - v.dot(c)));
        let at = draw(d);
        let turn = self.chords().fold(0.0, |turn, (a, b)| {
            let (a, b) = (draw(a), draw(b));
            let (a, b) = ((a.0 - at.0, a.1 - at.1), (b.0 - at.0, b.1 - at.1));
            turn + (a.0 * b.1 - a.1 * b.0).atan2(a.0 * b.0 + a.1 * b.1)
        });
        Ok((turn / TAU).round() as i64)
    }

    /// Whether the edges put the direction `d` in the face; `None` where they
    /// contradict each other.
    fn holds(&self, d: Vec3) -> Result<Option<bool>, String> {
        Ok(match 1 - self.outward as i64 * (self.turns(d)? - self.inside) {
            1 => Some(true),
            0 => Some(false),
            _ => None,
        })
    }
}

/// Directions all round the ball, each with its opposite, a little off the
/// axes, where a carrier's pole is likely to be.
fn far_directions() -> Result<Vec<Vec3>, String> {
    let mut far = Vec::new();
    for d in [Vec3::new(1.0, 0.03, 0.02), Vec3::new(0.02, 1.0, 0.03), Vec3::new(0.03, 0.02, 1.0), Vec3::new(0.6, 0.5, 0.62), Vec3::new(-0.5, 0.64, 0.58)] {
        let d = d.normalized()?;
        far.extend([d, d.scale(-1.0)]);
    }
    Ok(far)
}

/// Parameters along `edge`, ends among them, ascending: 8 or more in every knot
/// span of its range and `least` or more in all.
fn edge_stations(edge: &EdgeRecord, least: usize) -> Vec<f64> {
    let [lo_t, hi_t] = [edge.t0.min(edge.t1), edge.t0.max(edge.t1)];
    let mut breaks = vec![lo_t];
    for &knot in &edge.curve.knots {
        if knot > breaks[breaks.len() - 1] && knot < hi_t {
            breaks.push(knot);
        }
    }
    breaks.push(hi_t);
    let each = least.div_ceil(breaks.len() - 1).max(8);
    let mut stations = vec![lo_t];
    for span in breaks.windows(2) {
        stations.extend((1..=each).map(|index| span[0] + (span[1] - span[0]) * index as f64 / each as f64));
    }
    stations
}

