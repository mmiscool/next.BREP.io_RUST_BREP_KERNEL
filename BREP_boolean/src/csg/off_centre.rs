//! Two round walls of two bodies that are nearly one: side by side, on nearly the same centre line, of nearly the same radius.
//!
//! Between the resolution and some way above it the Boolean can take the two for one surface or for two, and what it builds can be wrong
//! without any check of the finished body seeing it. So the operands are asked, not the result: it can be right all the same, and that no
//! note was made says nothing about a result. Walls nowhere farther than the resolution from each other are one wall to the Boolean; they are
//! not told.
use super::inside_trims;
use super::round_wall::RoundWall;
use crate::tolerance::COMMIT_WELD_FLOOR;
use crate::topology::{BrepSolid, FaceRecord};
use crate::{NurbsCurve, Vec3};
use std::f64::consts::TAU;

/// A Boolean that shipped a body says which round faces of its operands are nearly one. On by default; `BREP_BOOLEAN_OFF_CENTRE_NOTE=0` turns it off.
pub fn enabled() -> bool {
    crate::switch!("BREP_BOOLEAN_OFF_CENTRE_NOTE", true)
}

/// By how much two walls miss being one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gap {
    /// The distance of the two centre lines; where they lean, the most it can be where the walls lie side by side.
    pub offset: f64,
    /// The centre lines lean to each other, so that the distance is not the same all along.
    pub leaning: bool,
    /// The difference of the two radii.
    pub step: f64,
}

/// Two walls nearly one, by the names of their faces.
#[derive(Clone, Debug, PartialEq)]
pub struct OffCentre {
    pub faces: [Option<String>; 2],
    pub gap: Gap,
    /// The length below which the operands' own points are not told apart.
    pub resolution: f64,
}

/// What a set of operands was asked and found, so that nothing found can be told from nothing asked.
#[derive(Clone, Debug, Default)]
pub struct Reading {
    /// Pairs of round walls of two operands.
    pub pairs: usize,
    /// Of these the pairs that may be nearly one, and no place was found that both faces surely have, or a wall is not proven round.
    pub unjudged: usize,
    /// Of the pairs nearly one, by how many of the two walls are less than a full turn: none, one, both.
    pub part_round: [usize; 3],
    pub found: Vec<OffCentre>,
}

/// A stretch, of a centre line or of a turn about it.
type Span = [f64; 2];

/// What a face takes of its wall: along the centre line, and of the turn about it.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Patch {
    along: Span,
    turn: Span,
}

/// A round wall, and the most its face takes of it.
struct Wall<'a> {
    face: &'a FaceRecord,
    round: RoundWall,
    most: Patch,
}

const ANYWHERE: Patch = Patch { along: [f64::NEG_INFINITY, f64::INFINITY], turn: [0.0, TAU] };

/// What `curve` cannot pass in the chart's direction `line`: its poles.
fn reach(curve: &NurbsCurve, line: usize) -> Option<Span> {
    let mut span = [f64::INFINITY, f64::NEG_INFINITY];
    for pole in &curve.control_points {
        let at = [pole.x, pole.y][line] / pole.w;
        if !(pole.w > 0.0 && pole.w.is_finite() && at.is_finite()) {
            return None;
        }
        span = [span[0].min(at), span[1].max(at)];
    }
    Some(span)
}

/// The most `face` takes of `round`, its own wall.
fn patch(face: &FaceRecord, round: &RoundWall) -> Option<Patch> {
    let mut chart = [[f64::INFINITY, f64::NEG_INFINITY]; 2];
    for coedge in face.loops.iter().flat_map(|ring| &ring.coedges) {
        for (line, span) in chart.iter_mut().enumerate() {
            let by = reach(&coedge.pcurve, line)?;
            *span = [span[0].min(by[0]), span[1].max(by[1])];
        }
    }
    // A trim beyond the chart's edge goes on where the ring began: not read.
    let domains = [face.surface.domain_u().ok()?, face.surface.domain_v().ok()?];
    for (domain, span) in domains.iter().zip(&chart) {
        let slack = 1e-9 * (domain[1] - domain[0]);
        if span[0] < domain[0] - slack || span[1] > domain[1] + slack {
            return None;
        }
    }
    let along = chart[round.line].map(|at| round.along(at));
    let [from, to] = chart[1 - round.line];
    let turn = [round.turn(&face.surface, from)?, round.turn(&face.surface, to)?];
    (from < to && along[0] != along[1]).then(|| Patch { along: [along[0].min(along[1]), along[0].max(along[1])], turn })
}

/// How two walls stand to each other.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Stand {
    Apart,
    Nearly(Gap),
    Unjudged,
}

impl<'a> Wall<'a> {
    fn of(face: &'a FaceRecord) -> Option<Self> {
        let round = RoundWall::of(&face.surface)?;
        // One whose trims cannot be read may reach anywhere, and one not proven round goes round nobody knows how far.
        let most = patch(face, &round).map_or(ANYWHERE, |most| if round.proven { most } else { Patch { turn: ANYWHERE.turn, ..most } });
        Some(Self { face, round, most })
    }

    /// Whether the face goes less than all the way round its wall.
    fn is_part_round(&self) -> bool {
        self.most.turn[1] - self.most.turn[0] < TAU - 1e-9
    }

    /// Where this wall and `other` may lie side by side: the stretch of this wall's centre line, and the arcs of its turn. None if that is
    /// nowhere by more than `resolution` along it and about it.
    fn beside(&self, other: &Self, resolution: f64) -> Option<(Span, Vec<Span>)> {
        let foot = other.round.origin.sub(self.round.origin).dot(self.round.axis);
        // An end of the other wall is a circle, and leaning it reaches farther along than its middle.
        let c = other.round.axis.dot(self.round.axis);
        let aslant = other.round.radius * (1.0 - c * c).max(0.0).sqrt();
        let [one, two] = other.most.along.map(|at| foot + at * c);
        let span = [self.most.along[0].max(one.min(two) - aslant), self.most.along[1].min(one.max(two) + aslant)];
        let [from, to] = self.round.turn_across(&other.round, other.most.turn);
        let slack = self.round.turn_slack(&other.round);
        let shared = |round: f64| [self.most.turn[0].max(from + round - slack), self.most.turn[1].min(to + round + slack)];
        let arcs: Vec<Span> = [-TAU, 0.0, TAU].into_iter().map(shared).filter(|arc| (arc[1] - arc[0]) * self.round.radius > resolution).collect();
        (!arcs.is_empty() && span[1] - span[0] > resolution).then_some((span, arcs))
    }

    /// A place both faces have, by `margin` to every side in each: how far along this wall's centre line it is. It is tested on
    /// each face's own trims. Asked for at some places of what the two may share, the one with the greatest `off` first.
    /// The same place is as far along and in the same direction out, each wall's from its own centre line.
    fn shared_place(&self, other: &Self, (span, arcs): &(Span, Vec<Span>), off: impl Fn(f64) -> f64, margin: f64) -> Option<f64> {
        let inside = |[from, to]: Span, inset: f64| {
            let mut places: Vec<f64> = [4.0, 2.0, 6.0, 1.0, 3.0, 5.0, 7.0].iter().map(|share| from + (to - from) * share / 8.0).collect();
            places.extend([from + inset, to - inset].iter().filter(|at| **at > from && **at < to));
            places
        };
        let mut along = inside(*span, 2.0 * margin);
        along.sort_by(|one, two| off(*two).total_cmp(&off(*one)));
        let turns: Vec<f64> = arcs.iter().flat_map(|arc| inside(*arc, 2.0 * margin / self.round.radius)).collect();
        let has = |wall: &Self, place: [f64; 2]| {
            let chart = wall.round.chart_box(&wall.face.surface, place, margin);
            chart.and_then(|chart| inside_trims::holds(wall.face, chart)) == Some(true)
        };
        along.into_iter().find(|at| {
            turns.iter().any(|turn| {
                let point = self.round.point(*at, *turn);
                let outward = self.round.outward(*turn);
                has(self, self.round.place(point, outward)) && has(other, other.round.place(point, outward))
            })
        })
    }

    /// `resolution` is that of the operands.
    fn stands_to(&self, other: &Self, resolution: f64) -> Stand {
        let (ours, theirs) = (&self.round, &other.round);
        let step = (ours.radius - theirs.radius).abs();
        // How far off each other two short arcs' centres and radii may be said to be by rounding alone.
        let unsure = ours.unsure + theirs.unsure;
        // Radii that differ by more, or lines that lean wide, need no trims read.
        if step > reach_of_doubt(resolution) + unsure || ours.axis.dot(theirs.axis).abs() < 0.9 {
            return Stand::Apart;
        }
        let Some(may) = self.beside(other, resolution) else { return Stand::Apart };
        let span = may.0;
        // Where the two centre lines are from each other, `at` along this one: a straight line in `at`, so its length is greatest at an end.
        let start = ours.origin.sub(theirs.origin);
        let square = |to: Vec3| to.sub(theirs.axis.scale(to.dot(theirs.axis)));
        let (start, lean) = (square(start), square(ours.axis));
        let leans = lean.dot(lean) > 0.0;
        let off = |at: f64| match leans {
            true if at.is_finite() => start.add(lean.scale(at)).length(),
            true => f64::INFINITY,
            false => start.length(),
        };
        let bound = upper(ours.radius.max(theirs.radius), resolution);
        let nearest = off(if leans { (-start.dot(lean) / lean.dot(lean)).clamp(span[0], span[1]) } else { 0.0 });
        let last = off(span[0]).max(off(span[1]));
        if nearest - unsure > bound || last + step + unsure <= resolution {
            return Stand::Apart;
        }
        if !(ours.proven && theirs.proven && span[0].is_finite() && span[1].is_finite()) {
            return Stand::Unjudged;
        }
        // The same way out from two lines that lean ends a little apart on the two walls.
        let margin = resolution + unsure + lean.length() * (last + step);
        match self.shared_place(other, &may, off, margin).map(off) {
            Some(offset) if offset - unsure > bound => Stand::Apart,
            Some(offset) if offset + step - unsure > resolution && last + unsure <= bound => {
                let leaning = lean.length() * (span[1] - span[0]) > resolution;
                Stand::Nearly(Gap { offset: if leaning { last } else { offset }, leaning, step })
            }
            _ => Stand::Unjudged,
        }
    }
}

/// How near two walls must be for the Boolean to take them for one here and for two there. Wrong results were met with radii 7.8 times the
/// resolution apart, and in small models with radii 1e-4 mm apart.
fn reach_of_doubt(resolution: f64) -> f64 {
    (10.0 * resolution).max(COMMIT_WELD_FLOOR)
}

/// The offset of two centre lines from which on no wrong result was met, for walls of `radius`: there the stretch on which two such circles
/// lie that near each other is no longer than the offset itself.
fn upper(radius: f64, resolution: f64) -> f64 {
    (radius * reach_of_doubt(resolution)).sqrt()
}

/// Every two walls of different `operands` that are nearly one. A wall that a chain of cuts left in many faces is told once, by its names.
pub fn read(operands: &[&BrepSolid]) -> Reading {
    let mut reading = Reading::default();
    let walls: Vec<Vec<Wall>> = operands.iter().map(|solid| solid.shells.iter().flat_map(|shell| &shell.faces).filter_map(Wall::of).collect()).collect();
    if walls.iter().filter(|walls| !walls.is_empty()).count() < 2 {
        return reading;
    }
    let Some(resolution) = brep_topology::Resolution::of(operands).map(|resolution| resolution.r) else { return reading };
    for (at, ours) in walls.iter().enumerate() {
        for (one, two) in ours.iter().flat_map(|one| walls[at + 1..].iter().flatten().map(move |two| (one, two))) {
            reading.pairs += 1;
            let gap = match one.stands_to(two, resolution) {
                Stand::Apart => continue,
                Stand::Unjudged => {
                    reading.unjudged += 1;
                    continue;
                }
                Stand::Nearly(gap) => gap,
            };
            reading.part_round[[one, two].iter().filter(|wall| wall.is_part_round()).count()] += 1;
            let faces = [one, two].map(|wall| wall.face.name.clone());
            match reading.found.iter_mut().find(|found| found.faces == faces) {
                Some(found) => {
                    let was = found.gap;
                    found.gap = Gap { offset: was.offset.max(gap.offset), leaning: was.leaning || gap.leaning, step: was.step.max(gap.step) };
                }
                None => reading.found.push(OffCentre { faces, gap, resolution }),
            }
        }
    }
    reading
}

/// A length with two digits that count.
fn told(length: f64) -> String {
    let digits = (1.0 - length.abs().log10().floor()).clamp(0.0, 17.0) as usize;
    let text = format!("{length:.digits$}");
    if text.contains('.') { text.trim_end_matches('0').trim_end_matches('.').to_string() } else { text }
}

/// What the user reads. `open` is the area by which the finished body is known not to close. In millimetres: the model has no other unit, and
/// what a user gives in inches is turned into them when it is read. `OffCentre` keeps the numbers themselves.
fn text(found: &OffCentre, open: Option<f64>) -> String {
    let faces = match &found.faces {
        [Some(one), Some(two)] => ["Round", "round"].map(|round| format!("{round} faces {one} and {two}")),
        _ => ["Two", "two"].map(|two| format!("{two} round faces of the bodies put together")),
    };
    let [subject, inner] = faces;
    let Gap { offset, leaning, step } = found.gap;
    // Each above the resolution is told, and the larger one if only the two together are.
    let [far, wide] = [(offset, step), (step, offset)].map(|(one, two)| one > found.resolution || (one >= two && two <= found.resolution));
    let lines = if leaning {
        format!("The centre lines of {inner} are up to {} mm apart where the faces lie side by side", told(offset))
    } else {
        format!("{subject} are {} mm off centre", told(offset))
    };
    let (gap, cure) = match (far, wide) {
        (true, false) => (lines, "put both on the same centre"),
        (false, _) => (format!("{subject} differ in radius by {} mm", told(step)), "use the same radius"),
        (true, true) if leaning => (format!("{lines}, and the radii differ by {} mm", told(step)), "put both on the same centre and use the same radius"),
        (true, true) => (format!("{lines} and differ in radius by {} mm", told(step)), "put both on the same centre and use the same radius"),
    };
    let result = match open {
        Some(area) => format!("The body is not closed by {} mm².", told(area)),
        None => "The app cannot confirm the result here.".to_string(),
    };
    format!("{gap}. {result} If the faces are meant to match, {cure}. Otherwise check the result's volume and surface area.")
}

/// What the shells of a body say of its closing.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Closing {
    Closed,
    /// Every edge is used twice, and still the faces lack this area.
    Lacks(f64),
    /// An edge is used once, or more than twice: no area says how much is missing.
    Open,
    Unknown,
}

fn closing(solid: &BrepSolid) -> Closing {
    use crate::soundness::{shell_vector_areas, ClosureReading};
    let report = shell_vector_areas(solid);
    if !report.unreadable.is_empty() || report.shells.is_empty() {
        return Closing::Unknown;
    }
    let mut lacks = 0.0f64;
    let mut open = false;
    for shell in &report.shells {
        match shell.reading() {
            ClosureReading::Measured { residual, bar, .. } if residual <= bar => {}
            ClosureReading::Measured { residual, .. } if residual.is_finite() => lacks = lacks.max(residual),
            ClosureReading::Open { .. } => open = true,
            _ => return Closing::Unknown,
        }
    }
    if open { Closing::Open } else if lacks > 0.0 { Closing::Lacks(lacks) } else { Closing::Closed }
}

/// The area the finished body lacks to be closed, where that is known to be the Boolean's own doing: every operand is known to close. One that
/// does not hands its own gap on, and that is told where the operand was made.
fn lacks(operands: &[&BrepSolid], result: &BrepSolid) -> Result<Option<f64>, &'static str> {
    let area = match closing(result) {
        Closing::Closed => return Ok(None),
        Closing::Lacks(area) => area,
        Closing::Open => return Err("the body is open"),
        Closing::Unknown => return Err("the body cannot be measured"),
    };
    if operands.iter().all(|operand| closing(operand) == Closing::Closed) { Ok(Some(area)) } else { Err("not every operand is known to close") }
}

thread_local! {
    /// The notes of the feature being built on this thread; none while nobody asks for them.
    static NOTES: std::cell::RefCell<Option<Vec<String>>> = const { std::cell::RefCell::new(None) };
}

/// Whoever wants the notes of what it builds holds one meanwhile. Without one nothing is asked and nothing kept, and one held within another
/// (a part built inside an assembly) has its own notes.
pub struct OffCentreNotes {
    outer: Option<Vec<String>>,
}

impl OffCentreNotes {
    pub fn listen() -> Self {
        Self { outer: NOTES.with(|notes| notes.replace(Some(Vec::new()))) }
    }

    /// What was noted since.
    pub fn take(self) -> Vec<String> {
        NOTES.with(|notes| notes.borrow_mut().as_mut().map(std::mem::take)).unwrap_or_default()
    }
}

impl Drop for OffCentreNotes {
    fn drop(&mut self) {
        let outer = self.outer.take();
        NOTES.with(|notes| *notes.borrow_mut() = outer);
    }
}

/// Notes what is to be said of the `operands` of a Boolean that shipped `result`. Asked once, on the operands as they were given.
pub fn note<'a>(operands: impl IntoIterator<Item = &'a BrepSolid>, result: &BrepSolid) {
    if !enabled() || NOTES.with(|notes| notes.borrow().is_none()) {
        return;
    }
    let operands: Vec<&BrepSolid> = operands.into_iter().collect();
    // The body is built and stays, whatever becomes of the asking.
    if std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| ask(&operands, result))).is_err() && crate::debug_flag!("BREP_DEBUG_OFF_CENTRE") {
        eprintln!("off-centre: the bodies could not be read");
    }
}

fn ask(operands: &[&BrepSolid], result: &BrepSolid) {
    let reading = read(operands);
    let debug = crate::debug_flag!("BREP_DEBUG_OFF_CENTRE");
    if debug {
        eprintln!("off-centre: {} pairs of round walls, {} nearly one, {} not judged; of the nearly one part round: neither {}, one {}, both {}", reading.pairs, reading.part_round.iter().sum::<usize>(), reading.unjudged, reading.part_round[0], reading.part_round[1], reading.part_round[2]);
    }
    if reading.found.is_empty() {
        return;
    }
    let area = lacks(operands, result).unwrap_or_else(|why| {
        if debug {
            eprintln!("off-centre: no area is told: {why}");
        }
        None
    });
    NOTES.with(|notes| {
        let mut notes = notes.borrow_mut();
        let Some(notes) = notes.as_mut() else { return };
        for told in reading.found.iter().map(|found| text(found, area)) {
            if !notes.contains(&told) {
                notes.push(told);
            }
        }
    });
}

