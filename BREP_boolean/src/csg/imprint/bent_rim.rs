//! A straight round wall and the same tube bent back into it from a common
//! rim: where their cut leaves that rim, in closed form.
//!
//! All along the rim the two walls share their tangent planes, so a marched
//! cut loses its way close to it and stops a few 1e-4 short, at a place the
//! rounding decides. The end then went to the nearest trim edge, which may be
//! a seam instead of the rim: refused, or a body that does not close.
//!
//! Put the origin in the rim's centre `F`, `x` towards the axis of the bend,
//! `y` along that axis, `h` along the tube, `r` the tube's and `R` the bend's
//! radius. The walls are `x² + y² = r²` and
//! `(√((R−x)² + h²) − R)² + y² = r²`; their difference leaves
//! `√((R−x)² + h²) = R ± x`: the rim itself (`h = 0`), and
//!
//! ```text
//!     h² = 4 R x .
//! ```
//!
//! That is the whole cut, not its beginning alone. It meets the rim at
//! `x = 0`, the two points `F ± r·y`, and nowhere else. They stand opposite
//! each other: of a bend in two halves each half has one of them.
//!
//! NOT cured: a joint in which a seam of either body goes through one of the
//! two places, or passes it by a few 1e-4 degrees. The search finds the seam
//! crossing the other wall up to some 1e-5 mm from the place, and that is not
//! told from a second crossing. In doubt the whole boolean is made without
//! the rule, so such a joint gets the answer of the switch off, right, wrong
//! or refused.
//!
//! Where the rule acts, true corners nearer than about 1e-5 mm across the
//! seam are one corner to it, and up to 0.019 mm along it.
use super::*;
use crate::KernelRefusal;
use brep_geometry::analytic_surface::recognize;
use brep_geometry::{recognize_partial_cone_torus, AnalyticSurface, PartialConeTorusKind};

/// Off by default: `BREP_BENT_RIM_CUT=1`. It asks for the whole of it: the
/// refusal held back ([`holds_back`]), the ends put on the rim ([`land`]) and,
/// at an end put there, no pierce from an edge that only runs along the other
/// wall (`imprint/ridden_edge.rs`). None is right without the others.
///
/// It acts only inside a boolean that can be made again without it
/// ([`guarded`], `boolean/bent_rim_first.rs`). The imprint memo's key carries
/// that, so an imprint it acted in is replayed only where it acts.
pub(crate) fn enabled() -> bool {
    switched_on() && RULE.get() == Rule::Guarded
}

fn switched_on() -> bool {
    crate::switch!("BREP_BENT_RIM_CUT", false)
}

#[derive(Clone, Copy, PartialEq)]
enum Rule {
    Outside,
    Guarded,
    Without,
}

/// What the rule did in a run.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Noted {
    /// It put an end on a rim.
    pub(crate) acted: bool,
    /// It could not tell a hit from the place of such an end ([`BentRim::unresolved`]).
    pub(crate) in_doubt: bool,
    /// An attempt in which it put an end refused ([`attempted`]), whatever became of it.
    pub(crate) refused: bool,
}

thread_local! {
    static RULE: std::cell::Cell<Rule> = const { std::cell::Cell::new(Rule::Outside) };
    static NOTED: std::cell::Cell<Noted> = const { std::cell::Cell::new(Noted { acted: false, in_doubt: false, refused: false }) };
}

struct Restore(Rule);
impl Drop for Restore {
    fn drop(&mut self) {
        RULE.set(self.0);
    }
}

/// Notes what the rule did, in an imprint built or replayed from the memo.
pub(crate) fn note(what: Noted) {
    let had = NOTED.get();
    NOTED.set(Noted { acted: had.acted || what.acted, in_doubt: had.in_doubt || what.in_doubt, refused: had.refused || what.refused });
}

/// Runs `build` and says what the rule did in it, leaving that noted for the run around it.
pub(super) fn noting<T>(build: impl FnOnce() -> T) -> (T, Noted) {
    let before = NOTED.replace(Noted::default());
    let built = build();
    let here = NOTED.get();
    note(before);
    (built, here)
}

/// Runs `attempt`, a boolean or one way to it, and notes if it refuses after the rule put an end in
/// it: another way may still build a body, but the refusal can have turned the boolean from the way
/// it takes without the rule. A refusal in which the rule did nothing is not its own.
pub(crate) fn attempted<T, E>(attempt: impl FnOnce() -> Result<T, E>) -> Result<T, E> {
    if !enabled() {
        return attempt();
    }
    let (answer, here) = noting(attempt);
    if here.acted && answer.is_err() {
        note(Noted { refused: true, ..Default::default() });
    }
    answer
}

/// Runs `attempt` without the rule.
pub(crate) fn without<T>(attempt: impl FnOnce() -> T) -> T {
    let _restore = Restore(RULE.replace(Rule::Without));
    attempt()
}

/// Is the switch on, and no boolean around this one that runs with the rule or without it?
pub(crate) fn outermost() -> bool {
    switched_on() && RULE.get() == Rule::Outside
}

/// Runs `attempt`, the [`outermost`], with the rule and says what it did.
pub(crate) fn guarded<T>(attempt: impl FnOnce() -> T) -> (T, Noted) {
    let _restore = Restore(RULE.replace(Rule::Guarded));
    noting(attempt)
}

/// Refusals of a contact on such a rim, by the pair of faces, each until
/// EVERY end of the cut that the pair has ([`BentRim::absent`]) stands on it
/// in a finished piece ([`BentRim::reached`]). A hole that takes one of them
/// away, or a body without a rim there, leaves the refusal as it was made.
#[derive(Default)]
pub(super) struct Held(std::collections::BTreeMap<(usize, usize), (KernelRefusal, [bool; 2])>);

impl Held {
    pub(super) fn hold(&mut self, pair: (usize, usize), refusal: KernelRefusal, absent: [bool; 2]) {
        self.0.insert(pair, (refusal, absent));
    }

    pub(super) fn landed(&mut self, pair: (usize, usize), ends: [bool; 2]) {
        if let Some((_, stand)) = self.0.get_mut(&pair) {
            *stand = [stand[0] || ends[0], stand[1] || ends[1]];
            if *stand == [true; 2] {
                self.0.remove(&pair);
            }
        }
    }

    /// The first refusal still held: the one the pairs in turn came to first.
    pub(super) fn owed(mut self) -> Option<KernelRefusal> {
        self.0.pop_first().map(|(_, (refusal, _))| refusal)
    }
}

/// Is the contact the walls' touch along their common rim, whose refusal waits
/// for the cut? There is a rim to ask only where the rule is [`enabled`].
pub(super) fn holds_back(rim: Option<&BentRim>, contact: Option<Vec3>, tolerance: f64) -> bool {
    matches!((rim, contact), (Some(rim), Some(at)) if rim.touches(at, tolerance))
}

/// The two walls' common rim and the law of their cut.
#[derive(Clone, Copy, Debug)]
pub(super) struct BentRim {
    centre: Vec3,
    /// Towards the axis of the bend.
    x: Vec3,
    /// Along the axis of the bend.
    y: Vec3,
    along: Vec3,
    tube: f64,
    bend: f64,
    /// Which of [`Self::ends`] the bent wall reaches: both, or one if it is a half.
    has: [bool; 2],
}

impl BentRim {
    /// `None` unless one wall is a whole straight cylinder and the other a
    /// bend of the same tube, or a part of it along the tube, whose first or
    /// last circle is square to it and goes through a place of the cut.
    pub(super) fn of(first: &NurbsSurface, second: &NurbsSurface, tolerance: f64) -> Option<Self> {
        Self::ordered(first, second, tolerance).or_else(|| Self::ordered(second, first, tolerance))
    }

    fn ordered(straight: &NurbsSurface, bent: &NurbsSurface, tolerance: f64) -> Option<Self> {
        let AnalyticSurface::RuledRevolution { frame, rho0, rho1, .. } = recognize(straight)? else { return None };
        let torus = recognize_partial_cone_torus(bent)?;
        let PartialConeTorusKind::Torus { major, minor, .. } = torus.kind else { return None };
        // Exact walls agree to rounding; a tenth of the tolerance is already a different body.
        let same = 0.1 * tolerance;
        if (rho0 - rho1).abs() > same || (rho0 - minor).abs() > same {
            return None;
        }
        let to = torus.frame.origin.sub(frame.origin);
        let centre = frame.origin.add(frame.axis.scale(to.dot(frame.axis)));
        let out = torus.frame.origin.sub(centre);
        let reach = major + minor;
        if (out.length() - major).abs() > same
            || out.dot(torus.frame.axis).abs() > same
            || frame.axis.dot(torus.frame.axis).abs() * reach > same
        {
            return None;
        }
        let mut rim = Self { centre, x: out.normalized().ok()?, y: torus.frame.axis, along: frame.axis, tube: minor, bend: major, has: [true; 2] };
        // Of the wall itself, not of its trims: a hole there leaves the place asked for.
        let places = rim.ends();
        for (has, place) in rim.has.iter_mut().zip(places) {
            *has = project_point_to_surface(bent, place).ok()?.point.sub(place).length() <= tolerance;
        }
        rim.has.contains(&true).then_some(rim)
    }

    /// The two places where the cut leaves the rim.
    fn ends(&self) -> [Vec3; 2] {
        [1.0, -1.0].map(|side| self.centre.add(self.y.scale(side * self.tube)))
    }

    /// The places that are not this wall's: no end is asked for there.
    pub(super) fn absent(&self) -> [bool; 2] {
        self.has.map(|has| !has)
    }

    /// Of the ends put on the rim, those that `part` of the run still has;
    /// `None` if it has none of them.
    pub(super) fn still_ends(self, landed: [bool; 2], part: &[Vec3], tolerance: f64) -> Option<(Self, [bool; 2])> {
        let (first, last) = (part.first()?, part.last()?);
        let mut still = landed;
        for (still, place) in still.iter_mut().zip(self.ends()) {
            *still &= [first, last].into_iter().any(|end| end.sub(place).length() <= tolerance);
        }
        still.contains(&true).then_some((self, still))
    }

    /// A hit on an edge that goes through a landed place, off it and nearer to
    /// it than the two walls can be told apart. It may be the place read a
    /// little deeper, or a second true crossing: one last digit of a radius of
    /// 6 moves the crossing on a bend of 12.5 by 1.6e-3, or takes it away. So
    /// nothing is said here, and the boolean is made as without this rule.
    pub(super) fn unresolved(&self, edge: &EdgeRecord, hit: Vec3, landed: [bool; 2], tolerance: f64) -> bool {
        self.ends().into_iter().zip(landed).any(|(place, landed)| {
            let apart = place.sub(hit).length();
            landed && apart > tolerance && apart <= self.blind(tolerance)
                && project_point_to_curve(&edge.curve, place)
                    .map(|foot| foot.u.clamp(edge.t0.min(edge.t1), edge.t0.max(edge.t1)))
                    .and_then(|t| edge.curve.evaluate(t))
                    // An edge that cannot be read is in doubt too.
                    .map_or(true, |at| at.sub(place).length() <= tolerance)
        })
    }

    /// The ends at which a finished piece has its corner. Corners nearer than
    /// a hundred tolerances may have become one.
    pub(super) fn reached(&self, landed: [bool; 2], pieces: &[ImprintPieceRecord], corners: &[ImprintVertex], tolerance: f64) -> [bool; 2] {
        let stands = |piece: &ImprintPieceRecord, place: Vec3| {
            [(piece.t0, piece.start_vertex_id), (piece.t1, piece.end_vertex_id)].into_iter().any(|(t, id)| {
                piece.curve.evaluate(t).is_ok_and(|at| at.sub(place).length() <= tolerance)
                    && corners.iter().any(|corner| corner.id == id && corner.point.sub(place).length() <= 100.0 * tolerance)
            })
        };
        let places = self.ends();
        [0, 1].map(|k| landed[k] && pieces.iter().any(|piece| stands(piece, places[k])))
    }

    /// Is the end of `section` that a hit would take, the one nearest to it,
    /// already on its true place? Only where the section is PROVEN to be the
    /// cut all along. The rim joins the same two places and lies in both walls
    /// too, but the walls meet in those two lines alone, and it is far off the
    /// law of the cut; but not right beside the place, so the section must also
    /// go deeper than [`Self::blind`]. The other end may be anywhere: a seam
    /// parts the cut.
    pub(super) fn has_its_end(&self, section: &NurbsCurve, hit: Vec3, landed: [bool; 2], tolerance: f64) -> bool {
        let Ok([from, to]) = section.domain() else { return false };
        let (Ok(start), Ok(end)) = (section.evaluate(from), section.evaluate(to)) else { return false };
        let end = if start.sub(hit).length() <= end.sub(hit).length() { start } else { end };
        let law = super::ridden_edge::Wall::Cut { origin: self.centre, x: self.x, along: self.along, bend: self.bend };
        let deep = |share: f64| section.evaluate(from + (to - from) * share).is_ok_and(|at| self.read(at).0.abs() > self.blind(tolerance));
        self.ends().iter().zip(landed).any(|(place, landed)| landed && place.sub(end).length() <= tolerance)
            && [0.0, 0.25, 0.5, 0.75, 1.0].into_iter().any(deep)
            && law.holds(section, assembler_weld(tolerance))
    }

    /// How far below the rim a place stands, and how far beside the cut.
    fn read(&self, point: Vec3) -> (f64, f64) {
        let d = point.sub(self.centre);
        let h = d.dot(self.along);
        (h, d.dot(self.x) - h * h / (4.0 * self.bend))
    }

    /// On the rim itself, as near as a contact there can be told: nothing
    /// holds it along the tube closer than [`Self::blind`].
    fn touches(&self, point: Vec3, tolerance: f64) -> bool {
        let d = point.sub(self.centre);
        let h = d.dot(self.along);
        h.abs() <= self.blind(tolerance) && (d.sub(self.along.scale(h)).length() - self.tube).abs() <= 10.0 * tolerance
    }

    /// Does the edge run along the rim?
    fn carries(&self, edge: &EdgeRecord, tolerance: f64) -> bool {
        [0.25, 0.5, 0.75].iter().all(|share| {
            let at = edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * share);
            at.is_ok_and(|at| {
                let d = at.sub(self.centre);
                let h = d.dot(self.along);
                h.abs() <= tolerance && (d.sub(self.along.scale(h)).length() - self.tube).abs() <= tolerance
            })
        })
    }

    /// Below this depth a marched station does not tell the cut from the rim:
    /// there the walls stand no more than some hundred tolerances apart.
    fn blind(&self, tolerance: f64) -> f64 {
        (200.0 * tolerance * self.bend).sqrt()
    }

    /// The run with each end that stops short of the rim put where the law
    /// says, or `None`: no such end, or a station that does not obey the law.
    /// Beside it, which of [`Self::ends`] it now has.
    fn land(&self, run: &[Vec3], tolerance: f64) -> Option<(Vec<Vec3>, [bool; 2])> {
        let blind = self.blind(tolerance);
        // The straight last piece must be short against the tube.
        if run.len() < 4 || blind > 0.05 * self.tube {
            return None;
        }
        let mut kept = run.to_vec();
        let ends = self.ends();
        let mut landed = [false; 2];
        for _ in 0..2 {
            kept.reverse();
            let end = *kept.last()?;
            let (h, _) = self.read(end);
            let Some(which) = (0..2).find(|k| self.has[*k] && ends[*k].sub(end).length() <= blind) else {
                // An end on the rim that is at neither place is no end this law knows.
                if h.abs() <= blind && end.sub(self.centre).length() <= self.tube * 1.01 {
                    return None;
                }
                continue;
            };
            let place = ends[which];
            if landed[which] {
                return None;
            }
            while kept.last().is_some_and(|one| self.read(*one).0.abs() <= blind) {
                kept.pop();
            }
            // What stays must be the cut: the stations next to the end, all of them on one side of the rim.
            let side = self.read(*kept.last()?).0.signum();
            for one in kept.iter().rev().take_while(|one| self.read(**one).0.abs() <= 4.0 * blind) {
                let (h, beside) = self.read(*one);
                if h.signum() != side || beside.abs() > 10.0 * tolerance {
                    return None;
                }
            }
            if kept.len() < 2 || kept.last()?.sub(place).length() > 0.1 * self.tube {
                return None;
            }
            kept.push(place);
            landed[which] = true;
        }
        landed.contains(&true).then_some((kept, landed))
    }
}

/// Puts the ends of `run` on the common rim and names the trim edges to split
/// there, with the ends that now stand on it. `None` leaves the run and
/// everything after it as it was. A run cut short beside the place by some
/// other edge of the two faces ends there.
pub(super) fn land(
    rim: &BentRim,
    run: &mut Vec<Vec3>,
    faces: [TaggedFace<'_>; 2],
    lists: &HashMap<FaceKey, Vec<&EdgeRecord>>,
    tolerance: f64,
) -> Option<(Vec<(u8, u64, f64)>, [bool; 2])> {
    let stood = [*run.first()?, *run.last()?];
    let (kept, landed) = rim.land(run, tolerance)?;
    let mut splits = Vec::new();
    for (place, _) in rim.ends().into_iter().zip(landed).filter(|(_, stands)| *stands) {
        for face in faces {
            let mut on_rim = false;
            for edge in lists.get(&face.key())?.iter().filter(|edge| !edge.degenerate) {
                let t = project_point_to_curve(&edge.curve, place).ok()?.u.clamp(edge.t0.min(edge.t1), edge.t0.max(edge.t1));
                if edge.curve.evaluate(t).ok()?.sub(place).length() <= tolerance {
                    splits.push((face.operand, edge.id, t));
                    on_rim |= rim.carries(edge, tolerance);
                } else if !rim.carries(edge, tolerance) {
                    // An end on an edge that misses the place is where that edge cuts the section, however near.
                    for end in stood.iter().filter(|end| end.sub(place).length() <= rim.blind(tolerance)) {
                        let foot = project_point_to_curve(&edge.curve, *end).ok()?;
                        if foot.point.sub(*end).length() <= tolerance && foot.u >= edge.t0.min(edge.t1) && foot.u <= edge.t0.max(edge.t1) {
                            return None;
                        }
                    }
                }
            }
            // Both walls must really end there, on the rim: a face that goes on past it may still have a seam through the place.
            if !on_rim {
                return None;
            }
        }
    }
    *run = kept;
    Some((splits, landed))
}

