//! `BREP_RESIDUAL_MERGE_WHOLE_WAY` (default off): the residual coincident-vertex merge joins junctions
//! only when the WHOLE way between them lies on their surfaces, and only as complete groups.
//!
//! Without it, two junctions are one when both ends and the middle between them lie within the band on
//! all their surfaces. On a thread cut by a plane, crossings two turns apart pass that (the middle is
//! one turn on), and a bolt's cut lost its crossings 2.54 mm apart to it. And a junction b that passes
//! with a and with c joined all three, although a and c do not pass.
//!
//! With it, everything is decided on one unchanged imprint and applied afterwards:
//! * a pair needs today's guards and proof, a bound over the whole way ([`way_on_surface`]) and, when
//!   both lie on one operand edge, the same for that edge's own way ([`Reading::along_edge`]);
//! * passing pairs form connected groups; a group is joined only if every pair in it passes on the
//!   surfaces of the whole group. One failed pair and none of it is joined;
//! * junctions enclosed by a joined group come in together, by the same test, or not at all;
//! * the group's place is chosen by geometry, never by an id, and must lie on all its surfaces.
//!
//! A projection that fails or a used-up budget is a "no", never an error. A way inside the band is
//! necessary for one point, not enough: two real corners closer than the band still pass.
//!
//! NUMERIC REGIME. The bounds hold in floating point where the guard for rounding, counted from the
//! operations ([`Carrier`], [`Hull`]), is at most [`GUARD_SHARE`] of the band: weights within
//! [`WEIGHTS`], knots and coordinates up to [`LARGEST`], degrees up to [`MAX_DEGREE`], knots equal or
//! farther apart than twice the knot tolerance, and count x unit x size that small. In those limits
//! nothing overflows, and what underflows stays below [`UNDERFLOW`]. Outside it the answer is no. This is not interval arithmetic.
use super::*;
use std::cell::RefCell;

/// Surface feet spent on one surface for one pair, and curve pieces on one edge way.
const WORK_BUDGET: usize = 1024;
/// Splits one after the other that a control hull may have been through.
const MAX_SPLITS: usize = 64;
/// The most of the band that the guard for rounding may take.
const GUARD_SHARE: f64 = 1.0 / 64.0;
/// Half a unit in the last place: the relative error of one rounded operation.
const UNIT: f64 = f64::EPSILON / 2.0;
/// Largest knot and coordinate, and the weights, of the numeric regime.
const LARGEST: f64 = 1e9;
const WEIGHTS: std::ops::RangeInclusive<f64> = 1e-6..=1e6;
const MAX_DEGREE: usize = 9;
/// More than underflow can add up to. A lost amount is under 1e-323; a degree of the recurrence divides
/// by a gap over 2e-9 and multiplies by a range under 2e9, so nine of them enlarge it by at most 1e162;
/// the largest homogeneous control over the smallest weight is 1e21: 1e-140 in all.
const UNDERFLOW: f64 = 1e-120;
/// Rounds an upper bound up past the at most eight operations it is summed from.
const UP: f64 = 1.0 + 16.0 * UNIT;

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_RESIDUAL_MERGE_WHOLE_WAY", false)
}

/// Why a pair is not one point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum No {
    Radius,
    /// Joined by a piece of the section: the ends of real geometry.
    Piece,
    /// One of today's guards for distinct crossings.
    Guard,
    /// Fewer than three surfaces, or distinct carriers.
    Carriers,
    /// An end or the middle is off a surface: today's proof.
    ThreePoints,
    /// The way is off a surface elsewhere.
    Way,
    /// The operand edge that holds both leaves the surfaces between them.
    EdgeWay,
    /// No recorded split holds the junction on the edge, and its place there is not unique.
    Unheld,
    Budget,
    /// Outside the numeric regime of the bounds.
    Regime,
    /// A projection or an evaluation failed.
    Unread,
}

/// What the decision reads; nothing in it changes while it is made.
pub(super) struct Reading<'a> {
    pub result: &'a ImprintResultRecord,
    pub face_map: &'a HashMap<FaceKey, &'a FaceRecord>,
    pub incident_faces: &'a HashMap<u64, HashSet<FaceKey>>,
    pub edge_curves: &'a HashMap<(u8, u64), &'a EdgeRecord>,
    pub operand_vertices: &'a [(u8, Vec3)],
    pub evidence: &'a JunctionEvidence,
    pub cosurface: Option<&'a HashMap<FaceKey, FaceKey>>,
    pub feature_scale: &'a crate::feature_scale::FeatureScale,
    pub piece_connected: &'a HashSet<(u64, u64)>,
    /// Today's guards for two distinct crossings.
    pub apart: &'a dyn Fn(u64, Vec3, u64, Vec3) -> bool,
    /// The operand edges a junction lies on.
    pub on_edges: &'a dyn Fn(u64, Vec3) -> Vec<(u8, u64)>,
    pub band: f64,
    pub sep_cap: f64,
    pub tolerance: f64,
}

type Junction = (u64, Vec3);

/// One group to join: its members, the place, and the operand-edge splits its members leave behind.
pub(super) struct Group {
    pub members: Vec<Junction>,
    pub place: Vec3,
    pub retract: Vec<((u8, u64), Vec3, f64)>,
}

fn by_value(a: &Vec3, b: &Vec3) -> std::cmp::Ordering {
    a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)).then(a.z.total_cmp(&b.z))
}

/// The mean, summed in order of value: the same bits whatever order the points come in.
fn mean(mut points: Vec<Vec3>) -> Vec3 {
    points.sort_by(by_value);
    let count = points.len() as f64;
    points.into_iter().fold(Vec3::default(), Vec3::add).scale(1.0 / count)
}

/// Largest control point (its distance from the origin) and weight ratio; `None` outside the regime.
fn control_size<'c>(controls: impl Iterator<Item = &'c crate::Vec4>) -> Option<(f64, f64)> {
    let (mut size, mut low, mut high) = (0.0f64, f64::INFINITY, 0.0f64);
    for control in controls {
        if !WEIGHTS.contains(&control.w) {
            return None;
        }
        let reach = control.point().ok()?.length();
        if !(reach <= LARGEST) {
            return None;
        }
        (size, low, high) = (size.max(reach), low.min(control.w), high.max(control.w));
    }
    (low <= high).then(|| (size, high / low))
}

fn knots_in_regime(knots: &[f64], degree: usize) -> bool {
    degree <= MAX_DEGREE
        && knots.iter().all(|knot| knot.abs() <= LARGEST)
        && knots.windows(2).all(|pair| pair[1] == pair[0] || pair[1] - pair[0] > 2.0 * crate::KNOT_IDENTITY_TOL)
}

/// A surface with what the rounding of its evaluator is counted from.
///
/// The basis recurrence adds, multiplies and divides non-negative numbers only: 6 roundings a degree.
/// With p, q the degrees and N = (p + 1)(q + 1) summed terms, numerator and denominator each carry
/// 6p + 6q + 2 + N of them, the division one more. Positive weights make the sum an average, so each
/// coordinate is off by at most that many units of the largest control point, the point by twice that.
/// Placing a sample (3 a coordinate, both ends) and measuring a distance (4, of at most two sizes) are
/// under 32 more.
#[derive(Clone, Copy)]
pub(super) struct Carrier<'a> {
    surface: &'a NurbsSurface,
    size: f64,
    roundings: f64,
}

impl<'a> Carrier<'a> {
    pub(super) fn new(surface: &'a NurbsSurface) -> Result<Self, No> {
        let (size, _) = control_size(surface.control_points.iter().flatten()).ok_or(No::Regime)?;
        if !(knots_in_regime(&surface.knots_u, surface.degree_u) && knots_in_regime(&surface.knots_v, surface.degree_v)) {
            return Err(No::Regime);
        }
        let (p, q) = (surface.degree_u, surface.degree_v);
        let sum = 6 * p + 6 * q + 2 + (p + 1) * (q + 1);
        Ok(Carrier { surface, size, roundings: (2 * (2 * sum + 1) + 32) as f64 })
    }

    fn guard(&self, size: f64) -> f64 {
        self.roundings * UNIT * self.size.max(size) + UNDERFLOW
    }

    fn in_regime(&self, size: f64, band: f64) -> Result<(), No> {
        if self.guard(size) <= GUARD_SHARE * band { Ok(()) } else { Err(No::Regime) }
    }

    /// An upper bound of the distance from `point` to the surface: to a point evaluated on it, the
    /// nearest or not. `size` covers the coordinates `point` was made from.
    fn above(&self, point: Vec3, size: f64) -> Result<f64, No> {
        let foot = project_point_to_surface(self.surface, point).map_err(|_| No::Unread)?;
        let on = self.surface.evaluate(foot.u, foot.v).map_err(|_| No::Unread)?;
        let distance = (on.sub(point).length() + self.guard(size.max(point.length()))) * UP;
        if distance.is_finite() { Ok(distance) } else { Err(No::Unread) }
    }
}

/// Whether the straight way from `a` to `b` lies within `band` of the surface. The distance to a surface
/// changes by at most the distance moved, so between two samples L apart it is at most (d0 + d1 + L) / 2.
pub(super) fn way_on_surface(carrier: &Carrier<'_>, a: Vec3, b: Vec3, band: f64) -> Result<(), No> {
    let size = a.length().max(b.length());
    carrier.in_regime(size, band)?;
    let at = |share: f64| a.add(b.sub(a).scale(share));
    let read = |share: f64, no: No| {
        let distance = carrier.above(at(share), size)?;
        if distance <= band { Ok(distance) } else { Err(no) }
    };
    let (first, middle, last) = (read(0.0, No::ThreePoints)?, read(0.5, No::ThreePoints)?, read(1.0, No::ThreePoints)?);
    // Cheap no: no whole number of turns hits the middle and the golden share.
    read(0.25, No::Way)?;
    read(0.618_033_988_749_894_9, No::Way)?;
    let length = b.sub(a).length();
    let mut left = WORK_BUDGET;
    // Every share below is a sum of halvings: exact.
    let mut open = vec![(0.0, first, 0.5, middle), (0.5, middle, 1.0, last)];
    while let Some((from, d0, to, d1)) = open.pop() {
        if 0.5 * (d0 + d1 + (to - from) * length) * UP <= band {
            continue;
        }
        left = left.checked_sub(1).ok_or(No::Budget)?;
        let half = 0.5 * (from + to);
        let distance = read(half, No::Way)?;
        open.push((from, d0, half, distance));
        open.push((half, distance, to, d1));
    }
    Ok(())
}

/// The control hulls of an operand edge's pieces.
///
/// A curve with positive weights lies in the hull of its control points. A split inserts a knot in at
/// most `degree` levels; a level is an average with 10 roundings of the largest homogeneous control,
/// which is at most 32 units of the largest control point times the weight ratio once divided. Averages
/// do not enlarge an error, so [`MAX_SPLITS`] splits add up. 32 more for the distances taken from them.
struct Hull<'c> {
    curve: &'c NurbsCurve,
    size: f64,
    guard: f64,
}

/// One piece of an edge: the curve, and the splits it has been through.
type Piece = (NurbsCurve, usize);

impl<'c> Hull<'c> {
    fn new(curve: &'c NurbsCurve) -> Result<Self, No> {
        let (size, ratio) = control_size(curve.control_points.iter()).ok_or(No::Regime)?;
        if !knots_in_regime(&curve.knots, curve.degree) {
            return Err(No::Regime);
        }
        let guard = ((32 * curve.degree * MAX_SPLITS + 32) as f64) * UNIT * size * ratio + UNDERFLOW;
        Ok(Hull { curve, size, guard })
    }

    /// The curve between two parameters and at least the knot tolerance more at either end, since a
    /// split may move by that much onto a knot: a stretch is never read shorter than it is.
    fn stretch(&self, from: f64, to: f64) -> Result<Piece, No> {
        let [start, end] = self.curve.domain().map_err(|_| No::Unread)?;
        let margin = 2.0 * crate::KNOT_IDENTITY_TOL;
        let (from, to) = (from - margin, to + margin);
        let mut piece = self.curve.clone();
        if from > start + crate::KNOT_IDENTITY_TOL {
            piece = piece.split(from).map_err(|_| No::Unread)?.1;
        }
        if to < end - crate::KNOT_IDENTITY_TOL {
            piece = piece.split(to).map_err(|_| No::Unread)?.0;
        }
        Ok((piece, 2))
    }

    /// A point beside the piece, and a bound of the distance from it to any point of the piece.
    fn reach(&self, piece: &NurbsCurve) -> Result<(Vec3, f64), No> {
        let [start, end] = piece.domain().map_err(|_| No::Unread)?;
        let sample = piece.evaluate(0.5 * (start + end)).map_err(|_| No::Unread)?;
        let mut reach = 0.0f64;
        for control in &piece.control_points {
            reach = reach.max(control.point().map_err(|_| No::Unread)?.sub(sample).length());
        }
        let reach = (reach + self.guard) * UP;
        if reach.is_finite() { Ok((sample, reach)) } else { Err(No::Unread) }
    }

    /// The two halves of a piece, pushed so that the lower one comes next.
    fn halve(&self, (piece, splits): Piece, open: &mut Vec<Piece>) -> Result<(), No> {
        if splits >= MAX_SPLITS {
            return Err(No::Budget);
        }
        let [start, end] = piece.domain().map_err(|_| No::Unread)?;
        let (low, high) = piece.split(0.5 * (start + end)).map_err(|_| No::Unread)?;
        open.push((high, splits + 1));
        open.push((low, splits + 1));
        Ok(())
    }

    /// Whether every point between two parameters lies within `band` of every surface.
    fn on_surfaces(&self, from: f64, to: f64, carriers: &[Carrier<'_>], band: f64) -> Result<(), No> {
        if self.guard > GUARD_SHARE * band {
            return Err(No::Regime);
        }
        carriers.iter().try_for_each(|carrier| carrier.in_regime(self.size, band))?;
        let mut left = WORK_BUDGET;
        let mut open = vec![self.stretch(from, to)?];
        while let Some(piece) = open.pop() {
            left = left.checked_sub(1).ok_or(No::Budget)?;
            let (sample, reach) = self.reach(&piece.0)?;
            let mut worst = 0.0f64;
            for carrier in carriers {
                worst = worst.max(carrier.above(sample, self.size)?);
            }
            if worst > band {
                return Err(No::EdgeWay);
            }
            if (worst + reach) * UP > band {
                self.halve(piece, &mut open)?;
            }
        }
        Ok(())
    }

    /// The one stretch between two parameters that comes within `radius` of `point`. Two stretches (the
    /// next lap of a thread, a bend, a closed edge's own start and end), none, or no proof that it is one:
    /// the place is not known. The stretch is read a little longer than it is, so that it is there at all
    /// needs a point of the edge between the two parameters themselves.
    fn only_stretch_near(&self, from: f64, to: f64, point: Vec3, radius: f64) -> Result<[f64; 2], No> {
        if !self.enters(from, to, point, radius)? {
            return Err(No::Unheld);
        }
        let mut left = WORK_BUDGET;
        let mut open = vec![self.stretch(from, to)?];
        let mut near: Vec<NurbsCurve> = Vec::new();
        let mut held: Option<[f64; 2]> = None;
        while let Some(piece) = open.pop() {
            left = left.checked_sub(1).ok_or(No::Budget)?;
            let (sample, reach) = self.reach(&piece.0)?;
            let gap = sample.sub(point).length();
            if gap > (radius + reach + 32.0 * UNIT * self.size.max(point.length())) * UP {
                continue;
            }
            if reach > radius.max(4.0 * self.guard) {
                self.halve(piece, &mut open)?;
                continue;
            }
            let [start, end] = piece.0.domain().map_err(|_| No::Unread)?;
            held = match held {
                None => Some([start, end]),
                Some([first, last]) if last == start => Some([first, end]),
                Some(_) => return Err(No::Unheld),
            };
            near.push(piece.0);
        }
        let held = held.ok_or(No::Unheld)?;
        if self.near_once(&near, point, radius)? { Ok(held) } else { Err(No::Unheld) }
    }

    /// Whether a point of the curve between the two parameters, no wider, lies within `radius` of `point`:
    /// the foot of `point`, or the end of the range it lies beyond.
    fn enters(&self, from: f64, to: f64, point: Vec3, radius: f64) -> Result<bool, No> {
        let foot = project_point_to_curve(self.curve, point).map_err(|_| No::Unread)?;
        let on = self.curve.evaluate(foot.u.clamp(from, to)).map_err(|_| No::Unread)?;
        Ok((on.sub(point).length() + self.guard + 32.0 * UNIT * self.size.max(point.length())) * UP <= radius)
    }

    /// Whether the points of these joined pieces within `radius` of `point` are ONE stretch.
    ///
    /// Take a direction d in which every leg of the control polygons advances. A plane meets a curve with
    /// positive weights at most as often as its polygon, so the curve advances along d too, and leaves
    /// that direction by no steeper a slope m than the steepest leg. With x along d from `point` and y
    /// across it, |y| <= Y, half the change of the squared distance along the way is x + y.y', which has
    /// the sign of x wherever |x| > m Y. Where |x| <= m Y the distance is at most Y sqrt(1 + m^2). When that
    /// is within the radius, the near points are that part and what joins it on either side: one stretch.
    fn near_once(&self, pieces: &[NurbsCurve], point: Vec3, radius: f64) -> Result<bool, No> {
        let mut polygons = Vec::with_capacity(pieces.len());
        for piece in pieces {
            let controls: Result<Vec<Vec3>, String> = piece.control_points.iter().map(|control| control.point()).collect();
            polygons.push(controls.map_err(|_| No::Unread)?);
        }
        let (Some(first), Some(last)) = (polygons.first().and_then(|p| p.first()), polygons.last().and_then(|p| p.last())) else {
            return Ok(false);
        };
        let Ok(along) = last.sub(*first).normalized() else { return Ok(false) };
        // A control point is off by the hull's guard, a leg by twice that.
        let loose = self.guard + 32.0 * UNIT * self.size.max(point.length());
        let across = |step: Vec3| step.sub(along.scale(step.dot(along))).length();
        let (mut slope, mut aside) = (0.0f64, 0.0f64);
        for polygon in &polygons {
            for leg in polygon.windows(2) {
                let leg = leg[1].sub(leg[0]);
                let advance = leg.dot(along) - 2.0 * loose;
                if !(advance > 0.0) {
                    return Ok(false);
                }
                slope = slope.max((across(leg) + 2.0 * loose) / advance * UP);
            }
            for control in polygon {
                aside = aside.max(across(control.sub(point)) + loose);
            }
        }
        Ok(aside * (1.0 + slope * slope).sqrt() * UP <= radius)
    }
}

/// The verdict's inputs beside the two fixed points: the surfaces and the band read at the pair.
type VerdictKey = (u64, u64, Vec<FaceKey>, u64);

struct Decider<'a, 'r> {
    reading: &'r Reading<'a>,
    /// Splits of each edge as recorded, with their points.
    splits: HashMap<(u8, u64), Vec<(f64, Vec3)>>,
    carriers: RefCell<HashMap<FaceKey, Result<Carrier<'a>, No>>>,
    kept: RefCell<HashMap<VerdictKey, Result<(), No>>>,
    debug: bool,
}

fn pair_of(a: u64, b: u64) -> (u64, u64) {
    (a.min(b), a.max(b))
}

impl<'a> Reading<'a> {
    fn radius(&self, id: u64) -> f64 {
        self.evidence.radii.get(&id).copied().unwrap_or(0.0).max(assembler_weld(self.tolerance))
    }

    /// The faces of `members`, in a fixed order.
    fn keys(&self, members: &[Junction]) -> Vec<FaceKey> {
        let mut keys: Vec<FaceKey> = members
            .iter()
            .filter_map(|(id, _)| self.incident_faces.get(id))
            .flatten()
            .copied()
            .filter(|key| self.face_map.contains_key(key))
            .collect();
        keys.sort_by_key(|key| (key.operand, key.face_id));
        keys.dedup();
        keys
    }

    /// The band at a place: beside a sliver it is capped by it.
    fn band_at(&self, point: Vec3) -> f64 {
        if self.feature_scale.is_empty() { self.band } else { self.feature_scale.cap_by_slabs(point, self.band) }
    }

    /// Two junctions on two distinct vertices of one operand.
    fn on_two_operand_vertices(&self, a: Junction, b: Junction) -> bool {
        let nearest = |(id, point): Junction| {
            self.operand_vertices
                .iter()
                .filter(|(_, vertex)| vertex.sub(point).length() <= self.radius(id))
                .min_by(|p, q| p.1.sub(point).length().total_cmp(&q.1.sub(point).length()))
        };
        matches!((nearest(a), nearest(b)), (Some(p), Some(q)) if p.0 == q.0 && p.1.sub(q.1).length() > assembler_weld(self.tolerance))
    }
}

impl<'a> Decider<'a, '_> {
    fn carriers(&self, keys: &[FaceKey]) -> Result<Vec<Carrier<'a>>, No> {
        let read = |key: &FaceKey| {
            *self.carriers.borrow_mut().entry(*key).or_insert_with(|| Carrier::new(&self.reading.face_map.get(key).ok_or(No::Unread)?.surface))
        };
        keys.iter().map(read).collect()
    }

    /// The stretch of `edge` that holds the junction: its recorded splits within the junction's evidence
    /// radius, all of them, else the only stretch of the trimmed edge within that radius.
    fn held_at(&self, key: (u8, u64), edge: &EdgeRecord, hull: &Hull<'_>, (id, point): Junction) -> Result<[f64; 2], No> {
        let radius = self.reading.radius(id);
        let recorded = self.splits.get(&key).into_iter().flatten().filter(|(_, split)| split.sub(point).length() <= radius).map(|split| split.0);
        let [low, high] = recorded.fold([f64::INFINITY, f64::NEG_INFINITY], |[low, high], t| [low.min(t), high.max(t)]);
        if low <= high {
            return Ok([low, high]);
        }
        hull.only_stretch_near(edge.t0.min(edge.t1), edge.t0.max(edge.t1), point, radius)
    }

    /// Whether the edge's own way between two junctions it holds lies on the surfaces, the stretches that
    /// hold them included. On a closed edge either way round may pass.
    fn along_edge(&self, key: (u8, u64), a: Junction, b: Junction, carriers: &[Carrier<'_>], band: f64) -> Result<(), No> {
        let edge = self.reading.edge_curves.get(&key).copied().ok_or(No::Unread)?;
        let hull = Hull::new(&edge.curve)?;
        let (held_a, held_b) = (self.held_at(key, edge, &hull, a)?, self.held_at(key, edge, &hull, b)?);
        let between = hull.on_surfaces(held_a[0].min(held_b[0]), held_a[1].max(held_b[1]), carriers, band);
        let (lower, upper) = if held_a[0] <= held_b[0] { (held_a, held_b) } else { (held_b, held_a) };
        if between.is_ok() || edge.start_vertex_id != edge.end_vertex_id || lower[1] >= upper[0] {
            return between;
        }
        hull.on_surfaces(edge.t0.min(edge.t1), lower[1], carriers, band)?;
        hull.on_surfaces(upper[0], edge.t0.max(edge.t1), carriers, band)
    }

    /// Today's proof and the whole way, on `keys`. The way is read from the end that comes first by
    /// coordinates: its samples are not symmetric, and the caller's order must not choose them.
    fn proven(&self, a: Junction, b: Junction, keys: &[FaceKey]) -> Result<(), No> {
        let (a, b) = if by_value(&a.1, &b.1).is_gt() { (b, a) } else { (a, b) };
        let band = self.reading.band_at(a.1.add(b.1).scale(0.5));
        let (low, high) = pair_of(a.0, b.0);
        let key = (low, high, keys.to_vec(), band.to_bits());
        if let Some(verdict) = self.kept.borrow().get(&key) {
            return *verdict;
        }
        let verdict = self.carriers(keys).and_then(|carriers| {
            carriers.iter().try_for_each(|carrier| way_on_surface(carrier, a.1, b.1, band))?;
            let on_b = (self.reading.on_edges)(b.0, b.1);
            let mut shared: Vec<(u8, u64)> = (self.reading.on_edges)(a.0, a.1).into_iter().filter(|edge| on_b.contains(edge)).collect();
            shared.sort_unstable();
            shared.into_iter().try_for_each(|edge| self.along_edge(edge, a, b, &carriers, band))
        });
        self.kept.borrow_mut().insert(key, verdict);
        verdict
    }

    /// Whether two junctions are one point on the surfaces `keys`. `enclosed`: a piece between them is
    /// what makes one of them a candidate, so it does not keep them apart.
    fn pair(&self, a: Junction, b: Junction, keys: &[FaceKey], enclosed: bool) -> Result<(), No> {
        let reading = self.reading;
        if !(a.1.sub(b.1).length() <= reading.sep_cap) {
            return Err(No::Radius);
        }
        if !enclosed && reading.piece_connected.contains(&pair_of(a.0, b.0)) {
            return Err(No::Piece);
        }
        if reading.on_two_operand_vertices(a, b)
            || (reading.apart)(a.0, a.1, b.0, b.1)
            || (crate::imprint::loopback::enabled() && crate::imprint::loopback::separate_rings(&reading.result.pieces, &[a], &[b]))
        {
            return Err(No::Guard);
        }
        self.proven(a, b, keys)
    }

    fn enough_carriers(&self, keys: &[FaceKey]) -> bool {
        keys.len() >= 3
            && self.reading.cosurface.is_none_or(|classes| {
                keys.iter().map(|key| classes.get(key).copied().unwrap_or(*key)).collect::<HashSet<FaceKey>>().len() >= 3
            })
    }

    /// The pairs of a group that fail on the surfaces of the whole group.
    fn failures(&self, members: &[Junction], enclosed: &HashSet<(u64, u64)>) -> Vec<(u64, u64, No)> {
        let keys = self.reading.keys(members);
        if !self.enough_carriers(&keys) {
            return vec![(members[0].0, members[0].0, No::Carriers)];
        }
        let mut failed = Vec::new();
        for (index, &a) in members.iter().enumerate() {
            for &b in &members[index + 1..] {
                if let Err(no) = self.pair(a, b, &keys, enclosed.contains(&pair_of(a.0, b.0))) {
                    failed.push((a.0, b.0, no));
                }
            }
        }
        failed
    }

    /// The connected groups of passing pairs, each judged on its own two junctions' surfaces.
    fn linked(&self, verts: &[Junction]) -> Vec<Vec<Junction>> {
        let mut group: Vec<usize> = (0..verts.len()).collect();
        for a in 0..verts.len() {
            for b in a + 1..verts.len() {
                let apart = verts[a].1.sub(verts[b].1).length();
                if apart < 1e-12 || apart > self.reading.sep_cap {
                    continue;
                }
                let keys = self.reading.keys(&[verts[a], verts[b]]);
                if !self.enough_carriers(&keys) || self.pair(verts[a], verts[b], &keys, false).is_err() {
                    continue;
                }
                let (keep, drop) = (group[a].min(group[b]), group[a].max(group[b]));
                for entry in group.iter_mut().filter(|entry| **entry == drop) {
                    *entry = keep;
                }
            }
        }
        let mut linked: Vec<Vec<Junction>> = vec![Vec::new(); verts.len()];
        for (index, &root) in group.iter().enumerate() {
            linked[root].push(verts[index]);
        }
        linked.retain(|members| members.len() > 1);
        linked
    }

    /// The group every piece of junction `id` leads into (two pieces or more), as the groups stand.
    fn enclosing(&self, id: u64, group_of: &HashMap<u64, usize>) -> Option<usize> {
        let mut found = None;
        let mut pieces = 0usize;
        for piece in &self.reading.result.pieces {
            let other = if piece.start_vertex_id == id {
                piece.end_vertex_id
            } else if piece.end_vertex_id == id {
                piece.start_vertex_id
            } else {
                continue;
            };
            let group = *group_of.get(&other)?;
            if found.is_some_and(|found| found != group) {
                return None;
            }
            found = Some(group);
            pieces += 1;
        }
        found.filter(|_| pieces >= 2)
    }

    /// Take in the junctions the groups enclose, round by round: all of a round's candidates for one
    /// group together, or none of them. A piece between two candidates is not exempt.
    fn absorb(&self, verts: &[Junction], groups: &mut [(Vec<Junction>, HashSet<(u64, u64)>)]) {
        let mut settled = vec![false; groups.len()];
        loop {
            let group_of: HashMap<u64, usize> =
                groups.iter().enumerate().flat_map(|(index, (members, _))| members.iter().map(move |member| (member.0, index))).collect();
            let mut candidates: Vec<Vec<Junction>> = vec![Vec::new(); groups.len()];
            for &junction in verts.iter().filter(|junction| !group_of.contains_key(&junction.0)) {
                let Some(index) = self.enclosing(junction.0, &group_of).filter(|index| !settled[*index]) else {
                    continue;
                };
                // Today's condition: one member within the radius with a proven way to it.
                let near = groups[index].0.iter().any(|&member| {
                    member.1.sub(junction.1).length() <= self.reading.sep_cap
                        && self.proven(junction, member, &self.reading.keys(&[junction, member])).is_ok()
                });
                if near {
                    candidates[index].push(junction);
                }
            }
            let mut grown = false;
            for (index, added) in candidates.into_iter().enumerate().filter(|(_, added)| !added.is_empty()) {
                let (members, enclosed) = &groups[index];
                let mut enclosed = enclosed.clone();
                enclosed.extend(added.iter().flat_map(|a| members.iter().map(move |member| pair_of(a.0, member.0))));
                let mut larger = members.clone();
                larger.extend(&added);
                let failed = self.failures(&larger, &enclosed);
                self.report("enclosed", &larger, &failed);
                if failed.is_empty() {
                    groups[index] = (larger, enclosed);
                    grown = true;
                } else {
                    settled[index] = true;
                }
            }
            if !grown {
                return;
            }
        }
    }

    fn report(&self, what: &str, members: &[Junction], failed: &[(u64, u64, No)]) {
        if !self.debug {
            return;
        }
        let mut ids: Vec<u64> = members.iter().map(|member| member.0).collect();
        ids.sort_unstable();
        let verdict = if failed.is_empty() { "complete" } else { "MIXED, not joined" };
        eprintln!("[whole-way] {what} group {ids:?}: {verdict} {failed:?}");
    }

    /// Where the group goes, and the splits it leaves behind; `None` when no place lies on all its
    /// surfaces. An operand vertex holds the group, else the member that splits the most operand
    /// edges, else the joint point of the surfaces. Members of equal rank are told apart by how well
    /// they lie on the surfaces, then on their own splits, then by coordinates: never by id. The last
    /// follows the frame: a turned body may take the other of two equally good places.
    fn place(&self, members: Vec<Junction>, chains: &SplitChains, split_points: &[((u8, u64), Vec3)], own_splits: &[((u8, u64), Vec3)]) -> Option<Group> {
        let reading = self.reading;
        let weld = assembler_weld(reading.tolerance);
        let carriers = self.carriers(&reading.keys(&members)).ok()?;
        let residual = |point: Vec3| carriers.iter().try_fold(0.0f64, |worst, carrier| Some(worst.max(carrier.above(point, 0.0).ok()?)));
        let joint = self.joint(&members, &carriers, &residual)?;
        // Two readings closer than their rounding are the same.
        let same = 2.0 * carriers.iter().map(|carrier| carrier.guard(joint.length())).fold(0.0, f64::max);

        let mut pins: Vec<Vec3> = Vec::new();
        for &(id, point) in &members {
            pins.extend(reading.operand_vertices.iter().map(|(_, vertex)| *vertex).filter(|vertex| vertex.sub(point).length() <= reading.radius(id)));
        }
        pins.sort_by(by_value);
        let several = pins.iter().any(|a| pins.iter().any(|b| a.sub(*b).length() > weld));
        let held_by_vertex = pins.first().copied().filter(|&vertex| {
            !several
                && members.iter().all(|&(id, point)| {
                    point.sub(vertex).length() <= reading.band.max(reading.radius(id))
                        || split_edges_of(split_points, point, reading.radius(id)).is_empty()
                })
        });
        let (source, place, radius) = if several {
            ("two operand vertices, joint point", joint, None)
        } else if let Some(vertex) = held_by_vertex {
            let nearest = members.iter().map(|&(id, point)| (point.sub(vertex).length(), reading.radius(id)));
            let radius = nearest.min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)))?.1;
            ("operand vertex", vertex, Some(radius))
        } else {
            let rank = |&(id, point): &Junction| split_edges_of(split_points, point, reading.radius(id)).len();
            let best = members.iter().map(rank).max()?;
            if best == 0 {
                ("joint point", joint, None)
            } else {
                let mut equal: Vec<Junction> = members.iter().copied().filter(|member| rank(member) == best).collect();
                let mut source = "operand edges";
                if equal.len() > 1 {
                    source = "tie by surfaces";
                    keep_smallest(&mut equal, same, |&(_, point)| residual(point).unwrap_or(f64::INFINITY));
                }
                if equal.len() > 1 {
                    source = "tie by splits";
                    keep_smallest(&mut equal, same, |&(id, point)| {
                        let near = split_points.iter().map(|(_, split)| split.sub(point).length()).filter(|gap| *gap <= reading.radius(id));
                        near.fold(0.0, f64::max)
                    });
                }
                if equal.len() > 1 {
                    source = "tie by coordinates";
                    equal.sort_by(|a, b| by_value(&a.1, &b.1).then(reading.radius(a.0).total_cmp(&reading.radius(b.0))));
                }
                (source, equal[0].1, Some(reading.radius(equal[0].0)))
            }
        };
        let off = residual(place)?;
        if self.debug {
            let mut ids: Vec<u64> = members.iter().map(|member| member.0).collect();
            ids.sort_unstable();
            eprintln!(
                "[whole-way] group {ids:?} place ({:.9},{:.9},{:.9}) by {source}, {off:.3e} off its surfaces, {:.3e} from the joint point",
                place.x, place.y, place.z, joint.sub(place).length()
            );
        }
        if off > reading.band_at(place) {
            return None;
        }
        let mut retract = Vec::new();
        if let Some(radius) = radius {
            let holder_edges = split_edges_of(split_points, place, radius);
            for &(id, point) in &members {
                let radius = reading.radius(id);
                if point.sub(place).length() <= radius {
                    continue;
                }
                let left = split_edges_of(own_splits, point, radius).into_iter().filter(|key| holder_edges.contains(&chains.chain(*key)));
                retract.extend(left.map(|key| (key, point, radius)));
            }
        }
        Some(Group { members, place, retract })
    }

    /// The joint point of the surfaces: averaged feet from the members' mean, the best step kept.
    fn joint(&self, members: &[Junction], carriers: &[Carrier<'_>], residual: &dyn Fn(Vec3) -> Option<f64>) -> Option<Vec3> {
        let reading = self.reading;
        let mut current = mean(members.iter().map(|member| member.1).collect());
        let (mut best, mut best_off) = (current, residual(current)?);
        for _ in 0..60 {
            let feet: Option<Vec<Vec3>> = carriers.iter().map(|carrier| project_point_to_surface(carrier.surface, current).ok().map(|foot| foot.point)).collect();
            let next = mean(feet?);
            let off = residual(next)?;
            if off < best_off {
                (best, best_off) = (next, off);
            }
            if next.sub(current).length() <= reading.tolerance.max(1e-12) {
                break;
            }
            current = next;
        }
        (best_off <= reading.band_at(best) && members.iter().all(|member| member.1.sub(best).length() <= reading.sep_cap)).then_some(best)
    }
}

/// Keep the members whose value is the smallest, or the `same` as it.
fn keep_smallest(members: &mut Vec<Junction>, same: f64, value: impl Fn(&Junction) -> f64) {
    let smallest = members.iter().map(&value).fold(f64::INFINITY, f64::min);
    members.retain(|member| value(member) <= smallest + same);
}

/// The groups to join. Reads only; an unreadable imprint joins nothing.
pub(super) fn plan(reading: &Reading<'_>) -> Vec<Group> {
    let Ok((chains, split_points, own_splits)) = recorded_splits(reading.result, reading.edge_curves) else {
        return Vec::new();
    };
    let mut splits: HashMap<(u8, u64), Vec<(f64, Vec3)>> = HashMap::default();
    for record in &reading.result.edge_splits {
        let Some(edge) = reading.edge_curves.get(&(record.operand, record.edge_id)) else { continue };
        let entry = splits.entry((record.operand, record.edge_id)).or_default();
        entry.extend(record.parameters.iter().filter_map(|&t| edge.curve.evaluate(t).ok().map(|point| (t, point))));
    }
    let decider = Decider { reading, splits, carriers: RefCell::default(), kept: RefCell::default(), debug: brep_geometry::env_read::var("BREP_DEBUG_JUNCTION").is_ok() };
    let verts: Vec<Junction> = reading.result.vertices.iter().map(|vertex| (vertex.id, vertex.point)).collect();
    let mut groups: Vec<(Vec<Junction>, HashSet<(u64, u64)>)> = Vec::new();
    for members in decider.linked(&verts) {
        let failed = decider.failures(&members, &HashSet::default());
        decider.report("linked", &members, &failed);
        if failed.is_empty() {
            groups.push((members, HashSet::default()));
        }
    }
    decider.absorb(&verts, &mut groups);
    groups.into_iter().filter_map(|(members, _)| decider.place(members, &chains, &split_points, &own_splits)).collect()
}

