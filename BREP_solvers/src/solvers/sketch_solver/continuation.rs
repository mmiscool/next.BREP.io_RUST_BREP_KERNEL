//! CONTINUATION (`BREP_SKETCH_CONTINUATION`, default on, `0` restores choosing
//! between the relaxed and the caller-start polish alone): a solve that has to
//! move the sketch walks there from the caller's own coordinates.
//!
//! A sketch has many configurations that meet its rows: an arc's centre on
//! either side of its tangent line, a triangle's apex above or below its base, a
//! line leaving an arc end along the arc's tangent or back over the arc. The
//! user drew one of them, and a dimension edit should give the SAME one at the
//! new value. Relaxation re-decides every such branch on every pass from wherever
//! its passes have drifted, and a polish started from the edited sketch can
//! still land across a fold. So the residuals are frozen at the caller's
//! coordinates `x0` (their side constants included), and the system
//! `r(x) = (1 - t) r(x0)`, which `x0` solves at `t = 0`, is followed to `t = 1`
//! in steps (homotopy continuation, Lamure and Michelucci 1996). A step is
//! halved when it does not converge, when it flips an orientation that no
//! continuous motion can flip while the rows hold (which side of a tangent line
//! a centre is on, whether a tangent line leaves its arc forwards or backwards,
//! outside or inside contact of two circles, a parallel pair's sense), or when
//! it flips any other orientation on a long step (an arc becoming the major one,
//! a corner's turn): those can cross continuously, and a crossing is accepted
//! only once the step is short enough to show it is one. The chirality rule is
//! the root-selection heuristic of the constructive solvers (Bouma, Fudos,
//! Hoffmann, Cai and Paige 1995).

use super::dof_polish::{
    eval_residuals, finite_diff_jacobian, DofResidual, POLISH_LAMBDA_DOWN, POLISH_LAMBDA_UP, POLISH_MAX_DAMPING,
    POLISH_MAX_FREE_COORDS, POLISH_MAX_ITER, POLISH_STEP_REL_TOL, POLISH_TIGHT_TOL,
};
use crate::solver_linear_algebra::solve_spd;
use super::*;

/// The shortest step accepted, as a fraction of the whole edit.
const MIN_STEP: f64 = 1.0 / 4096.0;
/// The most steps a walk takes. Each step lands next to the last, so the walk
/// tracks one branch; in an under-constrained sketch it also takes the least
/// motion step by step, so the walk comes back when the value is set back, and
/// ends where nudging the value there would. Measured on the stability battery
/// (444 edits): 32 steps left 24 edits not coming back or ending elsewhere than
/// the nudged edit, 128 left 11, 512 left 5 (6 with the budget below); with steps of the whole edit a
/// point of a user's sketch came back 2.9 from where it
/// started. A dimension edit is one solve, not a frame: 512 steps cost a
/// keyhole sketch about 20 ms.
const MAX_STEPS: usize = 512;
/// The fewest steps.
const MIN_STEPS: usize = 4;
/// Each step is a dense polish, `n³` in the free coordinates: a walk takes
/// fewer steps when `n³` times its steps passes this: the keyhole (24 free
/// coordinates) takes all 512, a chain of 40 lines (80) takes 32, about 20 ms,
/// and a sketch of 150 points takes 4.
const WALK_WORK: f64 = 3.2e7;
/// Above this many free coordinates the walk is not tried at all.
const WALK_MAX_FREE: usize = 600;

/// How many steps the walk of a sketch with `n` free coordinates takes at most.
/// How many steps the walk takes, and whether along the tangent: a step along
/// the tangent costs about three polishes (two tangents and the correction),
/// so it takes three times its share of the budget. Every size walks along the
/// tangent: above 138 free coordinates (about 70 points) projected steps left
/// an 80-point chain 0.2 away after three of its edits (`intent-large-equal-chain`
/// in the battery); the tangent leaves none, and costs up to 2.5 times the old
/// solve on such chains (`tests/walk_timing.sh`; the integrator's decision,
/// 2026-12-05, open to the owner's review).
fn walk_plan(n: usize) -> (usize, bool) {
    let work = |steps: usize, cost: f64| cost * steps as f64 * (n as f64).powi(3);
    let tangent = walk_tangent();
    let (mut steps, cost) = if tangent { (TANGENT_MAX_STEPS, 3.0) } else { (MAX_STEPS, 1.0) };
    while steps > MIN_STEPS && work(steps, cost) > WALK_WORK {
        steps /= 2;
    }
    (steps, tangent)
}
/// `BREP_SKETCH_WALK_TANGENT` (default on; `0` restores steps projected back
/// onto the rows from where the last one ended): each step of the walk first
/// moves along the path's own tangent (a second-order Runge-Kutta step of the
/// minimum-norm tangent, see [`tangent`]), then corrects onto the rows. The
/// error left along the free directions falls from the order of the step to
/// its square: on the stability battery 512 projected steps left 6 edits not
/// coming back or ending elsewhere than the stepped edit (worst 0.36
/// on a user's sketch); 64 tangent steps leave none, and a keyhole
/// sketch's edit takes 3.8 ms, not 19.
fn walk_tangent() -> bool {
    brep_geometry::switch!("BREP_SKETCH_WALK_TANGENT", true)
}
/// The most work a walk spends, per free coordinate, counted as dense solves
/// weighted by their size cubed (`spent` in [`Engine::continuation_solve`]).
/// Past it the walk gives up and the sketch is solved the old way, as with
/// `BREP_SKETCH_CONTINUATION=0`. The old solve's time grows about linearly
/// with the coordinates, and so does this budget, so a walk that gives up
/// adds at most about twice the old solve's time. Measured on zigzag chains of
/// 40, 80 and 150 points whose lengths all shrink to half (the walk's worst
/// case): 475, 853 and 2460 ms where the old solve takes 161, 359 and 1665 ms;
/// with no budget the walk took 498 ms, 4.8 s and 66 s. The 444 edits of the
/// stability battery all finish within it.
const WALK_SPEND_PER_COORD: f64 = 6e6;
/// A step of the walk (its last excepted) that has not met the rows in this
/// many polish iterations is refused, and a walk gives up once it has refused
/// this many steps: a step this short that is going to converge does so in a
/// few iterations, and a walk that keeps refusing steps is in a sketch that
/// must change shape a lot, where the budget alone let it spend twice to three
/// times the old solve before giving up. Zigzag chains whose lengths all halve
/// (40 / 80 / 150 points): 255 / 583 / 2559 ms where the old solve takes
/// 159 / 357 / 1650 ms (budget alone: 475 / 853 / 2460). 8 iterations slowed
/// fully constrained chains (150 points, an angle edit: 1818 ms, not 378);
/// 20 gained nothing on the halved chains. The stability battery is
/// unchanged. Rerun the timings with `tests/walk_timing.sh`.
const WALK_STEP_ITER: usize = 12;
const WALK_MAX_REJECTED: usize = 8;
/// A predicted step moves no coordinate further than this part of the sketch.
const PREDICT_MAX_MOVE: f64 = 0.1;
/// The most steps of a walk along the tangent.
const TANGENT_MAX_STEPS: usize = 64;
/// A step at most this long may cross a soft orientation.
const SOFT_CROSSING_STEP: f64 = 1.0 / 32.0;
/// Steps tried, accepted or not, before the walk gives up, beyond twice its
/// step count.
const SPARE_TRIES: usize = 96;

/// One orientation of the sketch, read from coordinates; `rigid` when no
/// continuous motion that keeps the rows met can change its sign.
#[derive(Clone, Copy, Debug)]
enum Probe {
    /// Side of the line `a`→`b` the point `o` is on (a tangent circle's centre).
    Side { a: usize, b: usize, o: usize, rigid: bool },
    /// Whether the line from `joint` to `far` leaves forwards along the circle
    /// about `centre` turning `turn` (+1 counter-clockwise) or backwards.
    Leave { centre: usize, joint: usize, far: usize, turn: f64, rigid: bool },
    /// Whether the arc `c`, `a`→`b` (counter-clockwise) is the major one.
    Major { c: usize, a: usize, b: usize },
    /// Turn at the corner `j` of two lines to `u` and `v`.
    Turn { j: usize, u: usize, v: usize },
    /// Outside (+) or inside (−) contact of two circles.
    Contact { c1: usize, p1: usize, c2: usize, p2: usize },
    /// Same (+) or opposite (−) sense of two directions.
    Sense { a: usize, b: usize, c: usize, d: usize },
}

impl Probe {
    fn rigid(&self) -> bool {
        match *self {
            Probe::Side { rigid, .. } | Probe::Leave { rigid, .. } => rigid,
            Probe::Major { .. } | Probe::Turn { .. } => false,
            Probe::Contact { .. } | Probe::Sense { .. } => true,
        }
    }

    /// The sign at `x` (interleaved point coordinates), or 0 when the
    /// orientation is too close to its boundary to have one.
    fn sign(&self, x: &[f64], scale: f64) -> i8 {
        let p = |i: usize| (x[2 * i], x[2 * i + 1]);
        let sub = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0, a.1 - b.1);
        let cross = |a: (f64, f64), b: (f64, f64)| a.0 * b.1 - a.1 * b.0;
        let dot = |a: (f64, f64), b: (f64, f64)| a.0 * b.0 + a.1 * b.1;
        let len = |a: (f64, f64)| a.0.hypot(a.1);
        let tiny = 1e-9 * scale;
        let (v, margin) = match *self {
            Probe::Side { a, b, o, .. } => {
                let d = sub(p(b), p(a));
                if len(d) <= tiny {
                    return 0;
                }
                (cross(d, sub(p(o), p(a))) / len(d), tiny)
            }
            Probe::Leave { centre, joint, far, turn, .. } => {
                let r = sub(p(joint), p(centre));
                let d = sub(p(far), p(joint));
                if len(r) <= tiny || len(d) <= tiny {
                    return 0;
                }
                (turn * cross(r, d) / (len(r) * len(d)), 1e-9)
            }
            Probe::Major { c, a, b } => {
                let (u, w) = (sub(p(a), p(c)), sub(p(b), p(c)));
                if len(u) <= tiny || len(w) <= tiny {
                    return 0;
                }
                let t = cross(u, w).atan2(dot(u, w));
                let sweep = if t <= 0.0 { t + std::f64::consts::TAU } else { t };
                (sweep - std::f64::consts::PI, 1e-9)
            }
            Probe::Turn { j, u, v } => {
                let (du, dv) = (sub(p(u), p(j)), sub(p(v), p(j)));
                if len(du) <= tiny || len(dv) <= tiny {
                    return 0;
                }
                (cross(du, dv) / (len(du) * len(dv)), 1e-9)
            }
            Probe::Contact { c1, p1, c2, p2 } => {
                let (r1, r2) = (len(sub(p(p1), p(c1))), len(sub(p(p2), p(c2))));
                let d = len(sub(p(c2), p(c1)));
                // outside contact: d = r1 + r2; inside: d = |r1 - r2|
                ((d - (r1 - r2).abs()) - (r1 + r2 - d), tiny)
            }
            Probe::Sense { a, b, c, d } => {
                let (u, w) = (sub(p(b), p(a)), sub(p(d), p(c)));
                if len(u) <= tiny || len(w) <= tiny {
                    return 0;
                }
                (dot(u, w) / (len(u) * len(w)), 1e-9)
            }
        };
        if !v.is_finite() || v.abs() <= margin {
            0
        } else if v > 0.0 {
            1
        } else {
            -1
        }
    }
}

impl Engine {
    /// The indices of a geometry's points, when every one resolves.
    fn geometry_points(&self, geometry: &Value) -> Option<(String, Vec<usize>)> {
        let obj = geometry.as_object()?;
        let kind = obj.get("type").and_then(Value::as_str)?.to_string();
        let ids = obj.get("points").and_then(Value::as_array)?;
        let idx: Option<Vec<usize>> = ids.iter().map(|id| self.point_index.get(&point_key(id)).copied()).collect();
        Some((kind, idx?))
    }

    /// Every orientation the sketch states (see [`Probe`]).
    fn orientation_probes(&self) -> Vec<Probe> {
        let mut lines: Vec<(usize, usize)> = Vec::new();
        let mut arcs: Vec<(usize, usize, usize)> = Vec::new();
        for geometry in &self.geometries {
            match self.geometry_points(geometry) {
                Some((kind, idx)) if kind == "line" && idx.len() == 2 && idx[0] != idx[1] => lines.push((idx[0], idx[1])),
                Some((kind, idx)) if kind == "arc" && idx.len() == 3 && idx[0] != idx[1] && idx[0] != idx[2] && idx[1] != idx[2] => {
                    arcs.push((idx[0], idx[1], idx[2]))
                }
                _ => {}
            }
        }
        // Points held together by `≡` count as one where a joint is looked for.
        let mut class: Vec<usize> = (0..self.points.len()).collect();
        fn root(class: &mut [usize], mut i: usize) -> usize {
            while class[i] != i {
                class[i] = class[class[i]];
                i = class[i];
            }
            i
        }
        let mut tangents: Vec<[usize; 4]> = Vec::new();
        for c in &self.constraints {
            let idx: Vec<usize> = c.point_idx.iter().filter_map(|i| *i).collect();
            if idx.len() != c.point_idx.len() {
                continue;
            }
            match c.ctype {
                CType::Coincident => {
                    for w in idx.windows(2) {
                        let (a, b) = (root(&mut class, w[0]), root(&mut class, w[1]));
                        if a != b {
                            class[a] = b;
                        }
                    }
                }
                CType::Tangent if idx.len() == 4 => tangents.push([idx[0], idx[1], idx[2], idx[3]]),
                _ => {}
            }
        }
        let is_line = |a: usize, b: usize| lines.iter().any(|&(p, q)| (p == a && q == b) || (p == b && q == a));
        let mut probes = Vec::new();
        let mut tangent_pairs: Vec<((usize, usize), usize)> = Vec::new(); // (line, circle centre)
        for &[a, b, c, d] in &tangents {
            if is_line(a, b) && !is_line(c, d) {
                probes.push(Probe::Side { a, b, o: c, rigid: true });
                tangent_pairs.push(((a.min(b), a.max(b)), c));
            } else if !is_line(a, b) && !is_line(c, d) && a != c {
                probes.push(Probe::Contact { c1: a, p1: b, c2: c, p2: d });
            }
        }
        for c in &self.constraints {
            if c.ctype == CType::Parallel && c.point_idx.len() == 4 {
                if let [Some(a), Some(b), Some(cc), Some(d)] = c.point_idx[..] {
                    probes.push(Probe::Sense { a, b, c: cc, d });
                }
            }
        }
        for &(c, s, e) in &arcs {
            probes.push(Probe::Major { c, a: s, b: e });
            // A line leaving the arc at its end goes on counter-clockwise; at its
            // start, clockwise.
            for (end, turn) in [(e, 1.0), (s, -1.0)] {
                let end_class = root(&mut class, end);
                for &(l0, l1) in &lines {
                    let far = if root(&mut class, l0) == end_class {
                        l1
                    } else if root(&mut class, l1) == end_class {
                        l0
                    } else {
                        continue;
                    };
                    let rigid = tangent_pairs.iter().any(|&(l, centre)| l == (l0.min(l1), l0.max(l1)) && centre == c);
                    probes.push(Probe::Leave { centre: c, joint: end, far, turn, rigid });
                }
            }
        }
        for (i, &(a0, a1)) in lines.iter().enumerate() {
            for &(b0, b1) in &lines[i + 1..] {
                for (ja, fa) in [(a0, a1), (a1, a0)] {
                    for (jb, fb) in [(b0, b1), (b1, b0)] {
                        if root(&mut class, ja) == root(&mut class, jb) && fa != fb {
                            probes.push(Probe::Turn { j: ja, u: fa, v: fb });
                        }
                    }
                }
            }
        }
        probes
    }

    /// Whether `stored` (the caller's coordinates) is a solved sketch whose
    /// dimension values were edited: every row it leaves unmet belongs to a
    /// distance, angle or point-line value. A row of any other kind unmet means a
    /// constraint was just added (or the sketch was never solved), and there the
    /// relaxation's way of meeting it (a circle made tangent moves whole, keeping
    /// its radius) is the one users expect.
    ///
    /// A dimension relaxation would normalise first (an angle with a negative
    /// value has its points swapped, one with no value is seeded from the
    /// sketch) makes it not one: relaxation writes that back.
    pub(super) fn is_a_dimension_edit(&self, stored: &[(f64, f64)]) -> bool {
        let needs_normalising = self.constraints.iter().any(|c| {
            matches!(c.ctype, CType::Distance | CType::Angle | CType::PointLine)
                && (c.value_nullish || !c.value_parsed.is_finite() || (c.ctype == CType::Angle && c.value_parsed < 0.0))
        });
        if needs_normalising {
            return false;
        }
        let (point_cols, _free, current, scale) = self.build_free_layout(true);
        let mut x = current;
        for (i, &(sx, sy)) in stored.iter().enumerate() {
            if sx.is_finite() && sy.is_finite() && 2 * i + 1 < x.len() {
                x[2 * i] = sx;
                x[2 * i + 1] = sy;
            }
        }
        let (atoms, owners) = self.build_dof_residuals_owned(&x, &point_cols, true);
        let unmet = 1e-6 * scale.max(1.0);
        let mut any = false;
        // Atom by atom: an atom can give more than one residual (a coincidence
        // gives its x and its y).
        for (atom, &owner) in atoms.iter().zip(&owners) {
            if eval_residuals(std::slice::from_ref(atom), &x).iter().all(|v| v.is_finite() && v.abs() <= unmet) {
                continue;
            }
            let c = &self.constraints[owner];
            if c.temporary || !matches!(c.ctype, CType::Distance | CType::Angle | CType::PointLine) {
                return false;
            }
            any = true;
        }
        any
    }

    /// Whether two configurations (`a`, `b`: per-point coordinates) have every
    /// orientation that is defined in both the same way.
    pub(super) fn same_orientations(&self, a: &[(f64, f64)], b: &[(f64, f64)]) -> bool {
        self.same_orientations_of(a, b, false)
    }

    /// [`Engine::same_orientations`], over the rigid orientations alone when
    /// `rigid_only`.
    pub(super) fn same_orientations_of(&self, a: &[(f64, f64)], b: &[(f64, f64)], rigid_only: bool) -> bool {
        let flat = |c: &[(f64, f64)]| -> Vec<f64> { c.iter().flat_map(|&(x, y)| [x, y]).collect() };
        let (fa, fb) = (flat(a), flat(b));
        let scale = fa.iter().chain(&fb).filter(|v| v.is_finite()).fold(1.0f64, |m, v| m.max(v.abs()));
        self.orientation_probes().iter().filter(|p| !rigid_only || p.rigid()).all(|p| {
            let (sa, sb) = (p.sign(&fa, scale), p.sign(&fb, scale));
            sa == 0 || sb == 0 || sa == sb
        })
    }

    /// The solve's first try at a dimension edit (see the solve): every point at
    /// its stored coordinates (grounded ones too, not on the relaxation's grid),
    /// then the walk. Returns whether the walk met every row without closing an
    /// arc; on `false` the coordinates are as they were.
    pub(super) fn walk_from(&mut self, stored: &[(f64, f64)]) -> bool {
        let before: Vec<(f64, f64)> = self.points.iter().map(|p| (p.x, p.y)).collect();
        for (point, &(x, y)) in self.points.iter_mut().zip(stored) {
            if x.is_finite() && y.is_finite() {
                point.x = x;
                point.y = y;
            }
        }
        if self.continuation_solve(stored) && self.every_row_met() && !self.collapses_an_open_arc(stored) {
            return true;
        }
        for (point, &(x, y)) in self.points.iter_mut().zip(&before) {
            point.x = x;
            point.y = y;
        }
        false
    }

    /// Walk from `stored` (the caller's coordinates) to a configuration that
    /// meets every row, by continuation (see the module). Returns `true` with the
    /// free points moved there, or `false` with them as they were.
    pub(super) fn continuation_solve(&mut self, stored: &[(f64, f64)]) -> bool {
        let before: Vec<(f64, f64)> = self.points.iter().map(|p| (p.x, p.y)).collect();
        for (point, &(x, y)) in self.points.iter_mut().zip(stored) {
            if !point.fixed && x.is_finite() && y.is_finite() {
                point.x = x;
                point.y = y;
            }
        }
        let restore = |engine: &mut Engine| {
            for (point, &(x, y)) in engine.points.iter_mut().zip(&before) {
                point.x = x;
                point.y = y;
            }
            false
        };
        let (point_cols, free_global, x0, scale) = self.build_free_layout(true);
        let n = free_global.len();
        if n == 0 || n > POLISH_MAX_FREE_COORDS.min(WALK_MAX_FREE) || x0.iter().any(|v| !v.is_finite()) {
            return restore(self);
        }
        // Every constant (a dimension's target excepted) frozen at the caller's
        // configuration, so a tangent keeps the side the user drew it on.
        let residuals = self.build_dof_residuals(&x0, &point_cols, true);
        if residuals.is_empty() {
            return true;
        }
        let r0 = eval_residuals(&residuals, &x0);
        if r0.iter().any(|v| !v.is_finite()) {
            return restore(self);
        }
        let tight = POLISH_TIGHT_TOL * scale.max(1.0);
        if r0.iter().all(|v| v.abs() <= tight) {
            return true; // The caller's sketch already meets every row.
        }
        let probes = self.orientation_probes();
        let signs = |x: &[f64]| -> Vec<i8> { probes.iter().map(|p| p.sign(x, scale.max(1.0))).collect() };
        let arcs_open = |x: &[f64]| -> Vec<bool> {
            probes
                .iter()
                .filter_map(|p| match *p {
                    Probe::Major { c, a, b } => {
                        let q = |i: usize| (x[2 * i], x[2 * i + 1]);
                        let tiny = 1e-6 * scale.max(1.0);
                        let (pa, pb, pc) = (q(a), q(b), q(c));
                        Some((pa.0 - pb.0).hypot(pa.1 - pb.1) > tiny && (pa.0 - pc.0).hypot(pa.1 - pc.1) > tiny)
                    }
                    _ => None,
                })
                .collect()
        };
        let open0 = arcs_open(&x0);

        // The work the walk has spent, in dense solves of its size: one per
        // polish iteration and per tangent (each an `n x n` or `m x m` solve
        // and a finite-difference Jacobian).
        let mut spent = 0.0f64;
        let mut rejected = 0usize;
        let solve_work = (n.max(r0.len()) as f64).powi(3);
        let mut x = x0.clone();
        let mut s = signs(&x);
        let (steps, along_tangent) = walk_plan(n);
        let max_step = 1.0 / steps as f64;
        let (mut t, mut h) = (0.0f64, max_step);
        let mut tries = 0;
        while t < 1.0 {
            tries += 1;
            if tries > 2 * steps + SPARE_TRIES || h < MIN_STEP || spent > WALK_SPEND_PER_COORD * n as f64 || rejected > WALK_MAX_REJECTED {
                return restore(self);
            }
            let t1 = if t + h >= 1.0 - 1e-12 { 1.0 } else { t + h };
            let offset: Vec<f64> = r0.iter().map(|r| (1.0 - t1) * r).collect();
            if along_tangent {
                spent += 2.0 * solve_work;
            }
            // A predicted step longer than a tenth of the sketch is the tangent
            // blowing up where the rows lose rank (an angle through 180°), not
            // the path: the step starts where the last one ended instead. On the
            // battery 99.9% of predicted steps are under 0.032 of the sketch,
            // and some reached 2.
            let predicted = if along_tangent { predict(&residuals, &x, &free_global, scale, &r0, t1 - t) } else { None }
                .filter(|p| p.iter().zip(&x).all(|(a, b)| (a - b).abs() <= PREDICT_MAX_MOVE * scale.max(1.0)));
            // Every step to the polish's own exactness: a step left 1e-9 off
            // lets the free directions wander by that much per step.
            let tol = tight;
            // The last step goes on past the polish's bar until its steps stop
            // shrinking, so a walk of many steps ends as exact as one polish (a
            // length of 5 came out 5 + 9e-12 after 512 steps otherwise).
            let aim = if t1 == 1.0 { 0.0 } else { tight };
            let (mut x1, mut worst) = (x.clone(), f64::INFINITY);
            let mut ok = false;
            for start in predicted.into_iter().chain(std::iter::once(x.clone())) {
                let mut iterations = 0;
                (x1, worst) = lm_minimize_counted(&residuals, start, &free_global, scale, Some(&offset), aim, if t1 == 1.0 { POLISH_MAX_ITER } else { WALK_STEP_ITER }, &mut iterations);
                spent += iterations as f64 * solve_work;
                ok = worst <= tol && {
                    let s1 = signs(&x1);
                    !probes.iter().enumerate().any(|(k, probe)| {
                        s[k] != 0 && s1[k] != 0 && s[k] != s1[k] && (probe.rigid() || t1 - t > SOFT_CROSSING_STEP)
                    })
                };
                if ok {
                    break;
                }
            }
            if ok {
                let s1 = signs(&x1);
                for (k, probe) in probes.iter().enumerate() {
                    if s[k] != 0 && s1[k] != 0 && s[k] != s1[k] && (probe.rigid() || t1 - t > SOFT_CROSSING_STEP) {
                        ok = false;
                        break;
                    }
                }
                ok = ok && arcs_open(&x1).iter().zip(&open0).all(|(&now, &was)| now || !was);
                if ok {
                    // A sign that was undefined keeps the one it takes now.
                    s = s1;
                }
            }
            if ok {
                x = x1;
                t = t1;
                h = (2.0 * h).min(max_step);
            } else {
                rejected += 1;
                h *= 0.5;
            }
        }
        for col in 0..n {
            let g = free_global[col];
            let i = g / 2;
            if g % 2 == 0 {
                self.points[i].x = x[g];
            } else {
                self.points[i].y = x[g];
            }
        }
        true
    }
}

/// The walk's path `x(t)` meets `r(x) = (1 - t) r0` and moves least: its
/// tangent is the minimum-norm `v` with `J v = -r0`, which has no part along
/// the free directions. Without it each corrected step leaves an error along
/// the free directions of the order of the step squared, and the walk's end
/// drifts by the order of one step: an under-constrained sketch then does not
/// come back when the value is set back (a user's sketch came
/// back 0.36 away after 512 such steps).
fn tangent(residuals: &[DofResidual], x: &[f64], free_global: &[usize], scale: f64, r0: &[f64]) -> Option<Vec<f64>> {
    let n = free_global.len();
    let m = r0.len();
    let jac = finite_diff_jacobian(residuals, x, free_global, scale, m);
    // v = -Jᵀ w with (J Jᵀ + μ) w = r0: v lies in the rows' span whatever the
    // Jacobian's finite-difference noise, so the step has no part along the
    // free directions. (The n x n normal equations with a ridge do not: the
    // ridge is all that holds the free directions there, and it divides the
    // noise by itself, about 1e-10 / 1e-12; a free angle then drifted 3e-8 in
    // 64 steps.) μ only keeps redundant rows solvable: their w goes where Jᵀ
    // sends nothing.
    let mut a = vec![vec![0.0f64; m]; m];
    let mut max_diag = 0.0f64;
    for i in 0..m {
        for k in i..m {
            let dot: f64 = jac[i].iter().zip(&jac[k]).map(|(p, q)| p * q).sum();
            a[i][k] = dot;
            a[k][i] = dot;
        }
        max_diag = max_diag.max(a[i][i]);
    }
    if !(max_diag > 0.0) {
        return None;
    }
    for i in 0..m {
        a[i][i] += 1e-12 * max_diag;
    }
    let mut w = r0.to_vec();
    if !solve_spd(&mut a, &mut w) || w.iter().any(|v| !v.is_finite()) {
        return None;
    }
    let mut g = vec![0.0f64; n];
    for i in 0..m {
        if w[i] == 0.0 {
            continue;
        }
        for (col, gc) in g.iter_mut().enumerate() {
            *gc -= jac[i][col] * w[i];
        }
    }
    let mut v = vec![0.0f64; x.len()];
    for (col, &gi) in free_global.iter().enumerate() {
        v[gi] = g[col];
    }
    Some(v)
}

/// Where the walk's path is `dt` on from `x`, by the midpoint (second-order
/// Runge-Kutta) step of the tangent; `None` when a tangent cannot be taken.
/// (A fourth-order step was measured too: no fewer failures, slower.)
fn predict(residuals: &[DofResidual], x: &[f64], free_global: &[usize], scale: f64, r0: &[f64], dt: f64) -> Option<Vec<f64>> {
    let k1 = tangent(residuals, x, free_global, scale, r0)?;
    let mid: Vec<f64> = x.iter().zip(&k1).map(|(a, b)| a + dt / 2.0 * b).collect();
    let k2 = tangent(residuals, &mid, free_global, scale, r0)?;
    Some(x.iter().zip(&k2).map(|(a, b)| a + dt * b).collect())
}

/// Levenberg-Marquardt on `r(x) - offset`, from `coords`; the best coordinates
/// it reached and their largest residual. The loop is
/// [`Engine::newton_polish`]'s, which calls it with no offset.
pub(super) fn lm_minimize(
    residuals: &[DofResidual],
    coords: Vec<f64>,
    free_global: &[usize],
    scale: f64,
    offset: Option<&[f64]>,
    tight: f64,
) -> (Vec<f64>, f64) {
    lm_minimize_counted(residuals, coords, free_global, scale, offset, tight, POLISH_MAX_ITER, &mut 0)
}

/// [`lm_minimize`], adding the Jacobians it assembled (its iterations) to
/// `iterations`.
fn lm_minimize_counted(
    residuals: &[DofResidual],
    mut coords: Vec<f64>,
    free_global: &[usize],
    scale: f64,
    offset: Option<&[f64]>,
    tight: f64,
    max_iterations: usize,
    iterations: &mut usize,
) -> (Vec<f64>, f64) {
    let n = free_global.len();
    let eval = |c: &[f64]| -> Vec<f64> {
        let mut r = eval_residuals(residuals, c);
        if let Some(off) = offset {
            for (ri, oi) in r.iter_mut().zip(off) {
                *ri -= oi;
            }
        }
        r
    };
    let mut r = eval(&coords);
    let m = r.len();
    let max_abs = |v: &[f64]| v.iter().fold(0.0f64, |acc, &x| acc.max(x.abs()));
    let sum_sq = |v: &[f64]| v.iter().fold(0.0f64, |acc, &x| acc + x * x);
    let f0 = max_abs(&r);
    if !f0.is_finite() {
        return (coords, f64::INFINITY);
    }
    let mut s = sum_sq(&r);
    let mut best_coords = coords.clone();
    let mut best_max = f0;
    let step_tol = POLISH_STEP_REL_TOL * scale.max(1.0);
    let mut lambda = -1.0f64;
    for _iter in 0..max_iterations {
        if best_max <= tight {
            break;
        }
        *iterations += 1;
        let jac = finite_diff_jacobian(residuals, &coords, free_global, scale, m);
        let mut h = vec![vec![0.0f64; n]; n];
        let mut g = vec![0.0f64; n];
        for i in 0..m {
            let row = &jac[i];
            let ri = r[i];
            for a in 0..n {
                let ja = row[a];
                if ja == 0.0 {
                    continue;
                }
                g[a] += ja * ri;
                for b in a..n {
                    h[a][b] += ja * row[b];
                }
            }
        }
        for a in 0..n {
            for b in (a + 1)..n {
                h[b][a] = h[a][b];
            }
        }
        let mut max_diag = 0.0f64;
        for a in 0..n {
            max_diag = max_diag.max(h[a][a]);
        }
        if !(max_diag > 0.0) {
            break;
        }
        if lambda < 0.0 {
            lambda = 1e-9 * max_diag;
        }
        let lambda_ceiling = 1e12 * max_diag;
        let mut stepped = false;
        let mut step_small = false;
        for _try in 0..POLISH_MAX_DAMPING {
            let mut a_mat = h.clone();
            for d in 0..n {
                a_mat[d][d] += lambda;
            }
            let mut delta: Vec<f64> = g.iter().map(|v| -v).collect();
            if !solve_spd(&mut a_mat, &mut delta) {
                lambda *= POLISH_LAMBDA_UP;
                if lambda > lambda_ceiling {
                    break;
                }
                continue;
            }
            let mut trial = coords.clone();
            let mut step_sq = 0.0f64;
            for col in 0..n {
                trial[free_global[col]] += delta[col];
                step_sq += delta[col] * delta[col];
            }
            let r_trial = eval(&trial);
            let s_trial = sum_sq(&r_trial);
            if s_trial.is_finite() && s_trial < s {
                let m_trial = max_abs(&r_trial);
                coords = trial;
                r = r_trial;
                s = s_trial;
                if m_trial < best_max {
                    best_max = m_trial;
                    best_coords.copy_from_slice(&coords);
                }
                lambda = (lambda * POLISH_LAMBDA_DOWN).max(1e-12 * max_diag);
                stepped = true;
                step_small = step_sq.sqrt() <= step_tol;
                break;
            }
            lambda *= POLISH_LAMBDA_UP;
            if lambda > lambda_ceiling {
                break;
            }
        }
        if !stepped || step_small {
            break;
        }
    }
    (best_coords, best_max)
}
