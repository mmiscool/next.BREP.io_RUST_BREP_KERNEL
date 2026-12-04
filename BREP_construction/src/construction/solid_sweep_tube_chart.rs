//! Charts of K where its (σ, ψ) chart fails (`BREP_SWEEP_TORUS_TUBE`, default
//! off): the pinch chart at a true root of `across`.
//!
//! `across` is Σ_t's part square to the core circle's tangent, as (a, b) in
//! the circle's normal plane (e1 the pose's ring axis, e2 = tangent × e1).
//! Σ's normal is (b, −a) in that basis, so where across vanishes Σ is
//! singular, the sheets Σ ± r·N have no normal, and the whole cross-section
//! circle of the tube at that pose satisfies the envelope condition: K's
//! (σ, ψ) chart has a point there whose neighbourhood is not a disc of the
//! sheet but a neck joining the sheet Σ + r·N to Σ − r·N.
//!
//! The pinch chart (u, θ) blows that point up: the point at (u, θ) is solved
//! so that across = u·ρ·(−sin θ, cos θ) (ρ a fixed radius in across space),
//! and K there is Σ + r·(cos θ·e1 + sin θ·e2). u > 0 is the sheet Σ + r·N
//! (chart 0), u < 0 the sheet Σ − r·N (chart 2), u = 0 the circle; the map is
//! smooth through u = 0.
//!
//! The chart owns a lattice-aligned box of 2 × 2 cells about the root on
//! chart 0 (B+) and its twin on chart 2 (B−, the same poses and ψ); the trim
//! engine makes the boxes' sides patch sides and leaves their inside to the
//! chart.
use super::trim::{Lattice, TrimPoint};
use super::Tube;
use crate::{NurbsSurface, Vec3};
use std::f64::consts::TAU;

/// across at (t, ψ) with where it is read: the core point and the normal
/// plane's basis.
#[derive(Clone, Copy, Debug)]
pub struct Across {
    pub value: [f64; 2],
    pub core: Vec3,
    pub e1: Vec3,
    pub e2: Vec3,
}

/// A true root of across in the range with its boxes.
#[derive(Clone, Debug)]
pub struct Pinch {
    /// The root (t, ψ).
    pub root: (f64, f64),
    /// d(across)/d(t, ψ) at the root, rows a and b.
    jacobian: [[f64; 2]; 2],
    /// The box in poses and ψ: [t0, t1], [ψ0, ψ1] (ψ0 may be negative or ψ1
    /// past 2π where the box straddles ψ = 0).
    box_t: [f64; 2],
    box_psi: [f64; 2],
    /// The chart's radius in across space: u = ±1 is a circle enclosing the box.
    rho: f64,
    /// across's size over the range: Newton's tolerances are relative to it.
    scale: f64,
    from: f64,
    to: f64,
}

/// The finite-difference step in t and ψ for across's Jacobian (radians).
const STEP: f64 = 1e-7;

impl Tube {
    /// across at (t, ψ), from the motion's exact velocity; `None` where the
    /// circle's tangent vanishes (never for a ring).
    pub fn across(&self, t: f64, psi: f64) -> Option<Across> {
        let pose = self.motion.pose(t);
        let (s, c) = psi.sin_cos();
        let local = self.centre.add(self.x.scale(self.major * c)).add(self.y.scale(self.major * s));
        let tangent = self.x.scale(-s).add(self.y.scale(c));
        let core = pose.apply(local);
        let unit = pose.rotate(tangent).normalized().ok()?;
        let along_t = self.motion.velocity(t, core);
        let square = along_t.sub(unit.scale(along_t.dot(unit)));
        let e1 = pose.rotate(self.axis);
        let e2 = unit.cross(e1);
        Some(Across { value: [square.dot(e1), square.dot(e2)], core, e1, e2 })
    }

    fn across_value(&self, t: f64, psi: f64) -> Option<[f64; 2]> {
        self.across(t, psi).map(|a| a.value)
    }

    /// d(across)/d(t, ψ) by central differences.
    fn across_jacobian(&self, t: f64, psi: f64) -> Option<[[f64; 2]; 2]> {
        let (tp, tm) = (self.across_value(t + STEP, psi)?, self.across_value(t - STEP, psi)?);
        let (pp, pm) = (self.across_value(t, psi + STEP)?, self.across_value(t, psi - STEP)?);
        let h = 0.5 / STEP;
        Some([[(tp[0] - tm[0]) * h, (pp[0] - pm[0]) * h], [(tp[1] - tm[1]) * h, (pp[1] - pm[1]) * h]])
    }

    /// The size across takes over the range (its largest read on a coarse
    /// grid): tolerances are relative to it.
    fn across_scale(&self) -> f64 {
        let mut scale = 0.0f64;
        for i in 0..=16 {
            let t = self.from + (self.to - self.from) * i as f64 / 16.0;
            for j in 0..16 {
                if let Some(a) = self.across_value(t, TAU * j as f64 / 16.0) {
                    scale = scale.max(a[0].hypot(a[1]));
                }
            }
        }
        scale.max(1e-300)
    }

    /// Newton for across(t, ψ) = target from `start`; `None` where it does
    /// not converge to 1e-14 of `scale` within `limit` of the start (in t and ψ).
    fn across_solve(&self, target: [f64; 2], start: (f64, f64), scale: f64, limit: f64) -> Option<(f64, f64)> {
        let (mut t, mut psi) = start;
        for _ in 0..40 {
            let a = self.across_value(t, psi)?;
            let r = [a[0] - target[0], a[1] - target[1]];
            if r[0].hypot(r[1]) <= 1e-14 * scale {
                return Some((t, psi));
            }
            let j = self.across_jacobian(t, psi)?;
            let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
            if !(det.abs() > 0.0) {
                return None;
            }
            let dt = (j[1][1] * r[0] - j[0][1] * r[1]) / det;
            let dp = (j[0][0] * r[1] - j[1][0] * r[0]) / det;
            if !(dt.is_finite() && dp.is_finite()) {
                return None;
            }
            t -= dt;
            psi -= dp;
            if (t - start.0).abs().max((psi - start.1).abs()) > limit {
                return None;
            }
        }
        let a = self.across_value(t, psi)?;
        ((a[0] - target[0]).hypot(a[1] - target[1]) <= 1e-12 * scale).then_some((t, psi))
    }

    /// The winding number of across round the (t, ψ) rectangle, or `None`
    /// where across vanishes on it or turns too fast to read.
    fn across_winding(&self, t: [f64; 2], psi: [f64; 2]) -> Option<i64> {
        let corners = [(t[0], psi[0]), (t[1], psi[0]), (t[1], psi[1]), (t[0], psi[1])];
        let mut total = 0.0;
        for k in 0..4 {
            let (a, b) = (corners[k], corners[(k + 1) % 4]);
            let count = 256;
            let mut last = self.across_value(a.0, a.1)?;
            for i in 1..=count {
                let f = i as f64 / count as f64;
                let next = self.across_value(a.0 + (b.0 - a.0) * f, a.1 + (b.1 - a.1) * f)?;
                let turn = (last[0] * next[1] - last[1] * next[0]).atan2(last[0] * next[0] + last[1] * next[1]);
                if !(turn.abs() < 0.5 * std::f64::consts::PI) {
                    return None;
                }
                total += turn;
                last = next;
            }
        }
        let winding = (total / TAU).round();
        ((total / TAU - winding).abs() < 1e-6).then_some(winding as i64)
    }

    /// Every true root of across in the open range, each with its 2 × 2-cell
    /// boxes on `lattice`. A root is a converged Newton solve from a least of
    /// |across| on a grid, certified by across's winding number ±1 round its
    /// box (so the box holds an odd count of roots, and one Newton root).
    /// Declines a root within a cell of the range's ends (its box would leave
    /// the sheet) or two roots in one box.
    pub fn pinches(&self, lattice: &Lattice) -> Result<Vec<Pinch>, String> {
        let range = self.to - self.from;
        let scale = self.across_scale();
        let (nt, np) = (400usize, 360usize);
        let mut grid = vec![vec![f64::INFINITY; np]; nt + 1];
        for (i, row) in grid.iter_mut().enumerate() {
            let t = self.from + range * i as f64 / nt as f64;
            for (j, cell) in row.iter_mut().enumerate() {
                if let Some(a) = self.across_value(t, TAU * j as f64 / np as f64) {
                    *cell = a[0].hypot(a[1]);
                }
            }
        }
        // Chart-0 stations: their count and cell sizes.
        let stations = lattice.sigmas.iter().filter(|&&s| s < 1.0).count();
        let dt = range / stations as f64;
        let dpsi = TAU / lattice.psis.len() as f64;
        let mut found: Vec<Pinch> = Vec::new();
        for i in 0..=nt {
            for j in 0..np {
                let value = grid[i][j];
                let mut least = true;
                for di in -1i64..=1 {
                    for dj in -1i64..=1 {
                        let ii = i as i64 + di;
                        if ii < 0 || ii > nt as i64 || (di == 0 && dj == 0) {
                            continue;
                        }
                        let jj = (j as i64 + dj).rem_euclid(np as i64) as usize;
                        if grid[ii as usize][jj] < value {
                            least = false;
                        }
                    }
                }
                if !least {
                    continue;
                }
                let start = (self.from + range * i as f64 / nt as f64, TAU * j as f64 / np as f64);
                let Some((t, psi)) = self.across_solve([0.0, 0.0], start, scale, 4.0 * (range / nt as f64).max(TAU / np as f64)) else { continue };
                if !(t > self.from && t < self.to) {
                    continue; // a root outside the range: not on a sheet
                }
                let psi = psi.rem_euclid(TAU);
                if found.iter().any(|p| (p.root.0 - t).abs() <= 1e-9 * range && wrap(p.root.1 - psi) <= 1e-9) {
                    continue;
                }
                // The box: the 2 × 2 cells about the lattice node nearest the root.
                let k = ((t - self.from) / dt).round() as i64;
                if k < 1 || k + 1 > stations as i64 {
                    return Err(format!("a pinch lies within a cell of the range's end (t {t:.9}, ψ {psi:.9})"));
                }
                let l = (psi / dpsi).round();
                let box_t = [self.from + dt * (k - 1) as f64, self.from + dt * (k + 1) as f64];
                let box_psi = [dpsi * (l - 1.0), dpsi * (l + 1.0)];
                if found.iter().any(|p| p.box_t == box_t && p.box_psi == box_psi) {
                    return Err(format!("two pinches share a box (t {t:.9}, ψ {psi:.9})"));
                }
                match self.across_winding(box_t, box_psi) {
                    Some(1) | Some(-1) => {}
                    other => return Err(format!("a pinch's box does not wind once (winding {other:?}) at (t {t:.9}, ψ {psi:.9})")),
                }
                let jacobian = self.across_jacobian(t, psi).ok_or("across is undefined at a pinch")?;
                let mut pinch = Pinch { root: (t, psi), jacobian, box_t, box_psi, rho: 0.0, scale, from: self.from, to: self.to };
                // ρ: past every rim read (the rim's largest |across|, 64 directions), by a quarter.
                let mut rim = 0.0f64;
                for m in 0..64 {
                    let theta = TAU * m as f64 / 64.0;
                    rim = rim.max(pinch.rim_reach(self, theta, scale, scale).ok_or_else(|| format!("a pinch's rim is not reached along θ {theta:.6} (t {t:.9}, ψ {psi:.9})"))?);
                }
                pinch.rho = 1.25 * rim;
                found.push(pinch);
            }
        }
        found.sort_by(|a, b| a.root.0.total_cmp(&b.root.0));
        Ok(found)
    }
}

fn wrap(d: f64) -> f64 {
    let d = d.rem_euclid(TAU);
    d.min(TAU - d)
}

impl Pinch {
    /// The direction (−sin θ, cos θ) in across space.
    fn direction(theta: f64) -> [f64; 2] {
        let (s, c) = theta.sin_cos();
        [-s, c]
    }

    /// The pose and ψ where across = s·(−sin θ, cos θ), followed out from the
    /// root in up to 8 steps (each a Newton solve from the last).
    fn solve(&self, tube: &Tube, s: f64, theta: f64, scale: f64) -> Option<(f64, f64)> {
        let d = Self::direction(theta);
        let j = self.jacobian;
        let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
        let cell = (self.box_t[1] - self.box_t[0]).max(self.box_psi[1] - self.box_psi[0]);
        let mut at = self.root;
        let steps = 4;
        for k in 1..=steps {
            let f = s * k as f64 / steps as f64;
            let target = [f * d[0], f * d[1]];
            let current = tube.across_value(at.0, at.1)?;
            let r = [target[0] - current[0], target[1] - current[1]];
            let guess = (at.0 + (j[1][1] * r[0] - j[0][1] * r[1]) / det, at.1 + (j[0][0] * r[1] - j[1][0] * r[0]) / det);
            at = tube.across_solve(target, guess, scale, 2.0 * cell)?;
        }
        if s == 0.0 {
            return Some(self.root);
        }
        Some(at)
    }

    fn inside(&self, t: f64, psi: f64) -> bool {
        t >= self.box_t[0] && t <= self.box_t[1] && psi >= self.box_psi[0] && psi <= self.box_psi[1]
    }

    /// |across| where the ray along θ meets the box's side, by bisection on s
    /// (across's direction turns monotonically round the box, so a ray meets
    /// the side once).
    fn rim_reach(&self, tube: &Tube, theta: f64, scale: f64, limit: f64) -> Option<f64> {
        let mut hi = limit / 1024.0;
        loop {
            let (t, p) = self.solve(tube, hi, theta, scale)?;
            if !self.inside(t, self.unwrap_psi(p)) {
                break;
            }
            hi *= 2.0;
            if hi > 2.0 * limit {
                return None;
            }
        }
        let mut lo = 0.0;
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            let (t, p) = self.solve(tube, mid, theta, scale)?;
            if self.inside(t, self.unwrap_psi(p)) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        Some(0.5 * (lo + hi))
    }

    /// B+ (chart 0) and B− (chart 2) as (σ range, ψ range). ψ0 may be
    /// negative or ψ1 past 2π where the box straddles ψ = 0.
    pub fn boxes(&self) -> [([f64; 2], [f64; 2]); 2] {
        let range = self.to - self.from;
        let plus = [(self.box_t[0] - self.from) / range, (self.box_t[1] - self.from) / range];
        let minus = [2.0 + (self.to - self.box_t[1]) / range, 2.0 + (self.to - self.box_t[0]) / range];
        [(plus, self.box_psi), (minus, self.box_psi)]
    }

    /// The patch cut lines the boxes need: σ bounds and ψ bounds (ψ in [0, 2π)).
    pub fn cuts(&self) -> (Vec<f64>, Vec<f64>) {
        let [(a, p), (b, _)] = self.boxes();
        (vec![a[0], a[1], b[0], b[1]], vec![p[0].rem_euclid(TAU), p[1].rem_euclid(TAU)])
    }

    /// Whether the domain point (σ, ψ) lies strictly inside either box.
    pub fn holds(&self, sigma: f64, psi: f64) -> bool {
        let psi = self.unwrap_psi(psi);
        let inner = |r: [f64; 2], v: f64| v > r[0] && v < r[1];
        let [(a, p), (b, _)] = self.boxes();
        let sigma = sigma.rem_euclid(4.0);
        inner(p, psi) && (inner(a, sigma) || inner(b, sigma))
    }

    /// ψ moved by whole turns next to the box.
    fn unwrap_psi(&self, psi: f64) -> f64 {
        let middle = 0.5 * (self.box_psi[0] + self.box_psi[1]);
        psi + ((middle - psi) / TAU).round() * TAU
    }

    /// The chart's radius in across space (u = ±1).
    pub fn rho(&self) -> f64 {
        self.rho
    }

    /// The pose and ψ of the chart point (u, θ).
    pub fn at(&self, tube: &Tube, u: f64, theta: f64) -> Option<(f64, f64)> {
        self.solve(tube, u * self.rho, theta, self.scale)
    }

    /// K at the chart point (u, θ): Σ + r·(cos θ·e1 + sin θ·e2) where across =
    /// u·ρ·(−sin θ, cos θ).
    pub fn point(&self, tube: &Tube, u: f64, theta: f64) -> Option<Vec3> {
        let (t, psi) = self.at(tube, u, theta)?;
        let a = tube.across(t, psi)?;
        let (s, c) = theta.sin_cos();
        Some(a.core.add(a.e1.scale(tube.minor * c)).add(a.e2.scale(tube.minor * s)))
    }

    /// The time whose pose the chart point (u, θ) belongs to.
    pub fn own_time(&self, tube: &Tube, u: f64, theta: f64) -> Option<f64> {
        self.at(tube, u, theta).map(|x| x.0)
    }

    /// K's domain point of the chart point (u, θ): chart 0 for u > 0, chart 2
    /// for u < 0; `None` on the circle (u = 0), which (σ, ψ) does not name.
    pub fn to_domain(&self, tube: &Tube, u: f64, theta: f64) -> Option<(f64, f64)> {
        if u == 0.0 {
            return None;
        }
        let (t, psi) = self.at(tube, u, theta)?;
        let range = self.to - self.from;
        let sigma = if u > 0.0 { (t - self.from) / range } else { 2.0 + (self.to - t) / range };
        Some((sigma, psi.rem_euclid(TAU)))
    }

    /// The chart point (u, θ) of K's domain point (σ, ψ) on chart 0 or 2
    /// (θ in [0, 2π)); `None` at the root itself or off those charts.
    pub fn from_domain(&self, tube: &Tube, sigma: f64, psi: f64) -> Option<(f64, f64)> {
        let sigma = sigma.rem_euclid(4.0);
        let range = self.to - self.from;
        let (t, plus) = if sigma < 1.0 {
            (self.from + range * sigma, true)
        } else if (2.0..3.0).contains(&sigma) {
            (self.to - range * (sigma - 2.0), false)
        } else {
            return None;
        };
        let a = tube.across_value(t, psi)?;
        let s = a[0].hypot(a[1]);
        if !(s > 0.0) {
            return None;
        }
        // across = u·ρ·(−sin θ, cos θ): on chart 0 u = s/ρ, on chart 2 u = −s/ρ.
        let theta = if plus { (-a[0]).atan2(a[1]) } else { a[0].atan2(-a[1]) };
        Some((if plus { s } else { -s } / self.rho, theta.rem_euclid(TAU)))
    }

    /// The box's side in the chart along θ: the u (> 0 for B+, < 0 for B−)
    /// where the chart's ray meets the box.
    pub fn rim_u(&self, tube: &Tube, plus: bool, theta: f64) -> Option<f64> {
        if plus {
            self.rim_reach(tube, theta, self.scale, self.rho).map(|s| s / self.rho)
        } else {
            self.rim_reach(tube, theta + std::f64::consts::PI, self.scale, self.rho).map(|s| -s / self.rho)
        }
    }

    /// A surface through the chart over u in `us`, θ in `thetas`: biquintic
    /// through exact points, stations refined as `fit_patch` does until the
    /// cells' middles are within `fit`.
    pub fn fit(&self, tube: &Tube, us: [f64; 2], thetas: [f64; 2], fit: f64) -> Result<NurbsSurface, String> {
        fit_grid(&|u, theta| self.point(tube, u, theta), us, thetas, fit)
    }
}

/// A crossing of the trim (g = 0) on a box's side: on B+ (`plus`) or B−,
/// its domain point with the competing pose (`at`, as the trim engine's
/// TrimPoint), and where it is in the chart.
#[derive(Clone, Copy, Debug)]
pub struct RimCrossing {
    pub plus: bool,
    pub at: TrimPoint,
    pub chart: (f64, f64),
    /// Where on the box's perimeter (0..4: sides ψ = ψ0, t = t1, ψ = ψ1, t = t0
    /// of the box in (t, ψ), each 0..1 along increasing t or ψ for the first
    /// two, decreasing for the last two).
    pub perimeter: f64,
}

/// A trim run inside the chart, from one rim crossing to another: chart
/// points, and at each the 3D point and its mate (the TrimPoint of the far
/// side: its domain point is the mate's (σ, ψ), its time the competing pose).
#[derive(Clone, Debug)]
pub struct InsideRun {
    pub ends: [usize; 2],
    pub chart: Vec<(f64, f64)>,
    pub points: Vec<Vec3>,
    pub mates: Vec<TrimPoint>,
}

/// The trim at a pinch: the crossings on both boxes' sides and the runs that
/// join them through the chart (`join[i]` the crossing run-joined to i).
#[derive(Clone, Debug)]
pub struct Rim {
    pub crossings: Vec<RimCrossing>,
    pub runs: Vec<InsideRun>,
    pub join: Vec<usize>,
    /// Trim curves wholly inside a box (closed, first point repeated last;
    /// `ends` unused), with the box (true: B+): their mate sides are the
    /// engine's, as the runs'.
    pub closed: Vec<(bool, InsideRun)>,
    /// The trim edges inside the chart (filled by `TubeChart::rim`): each run
    /// cut at its cusps and where its mate crosses a box side; a piece whose
    /// mates lie outside every box is an edge whose other coedge is the
    /// engine's (`outside`), a piece whose mates lie in the chart is paired with
    /// its twin there (`outside` None: both coedges on chart faces).
    pub edges: Vec<ChartEdge>,
    /// Each run's pieces in run order (runs, then closed curves).
    pub pieces: Vec<Vec<Piece>>,
    /// Cusp vertices (a fold lens's tip inside the chart).
    pub vertices: Vec<Vec3>,
}

/// A trim edge of a chart: its 3D points, and where the mate side is not in
/// the chart, the mate polyline (the engine's coedge; drop any arc of your
/// own loops whose points lie on it).
#[derive(Clone, Debug)]
pub struct ChartEdge {
    pub points: Vec<Vec3>,
    pub outside: Option<Vec<TrimPoint>>,
    pub ends: [ChartEnd; 2],
}

/// A piece of a run: its point range (inclusive), its edge, and whether the
/// run's order is the edge's.
#[derive(Clone, Copy, Debug)]
pub struct Piece {
    pub range: (usize, usize),
    pub edge: usize,
    pub same: bool,
    pub ends: [ChartEnd; 2],
}

impl Pinch {
    /// The box's perimeter point at p in 0..4 as (t, ψ).
    fn perimeter_point(&self, p: f64) -> (f64, f64) {
        let ([t0, t1], [p0, p1]) = (self.box_t, self.box_psi);
        let side = (p.floor() as i64).rem_euclid(4);
        let f = p - p.floor();
        match side {
            0 => (t0 + (t1 - t0) * f, p0),
            1 => (t1, p0 + (p1 - p0) * f),
            2 => (t1 - (t1 - t0) * f, p1),
            _ => (t0, p1 - (p1 - p0) * f),
        }
    }

    fn sigma_of(&self, t: f64, plus: bool) -> f64 {
        let range = self.to - self.from;
        if plus {
            (t - self.from) / range
        } else {
            2.0 + (self.to - t) / range
        }
    }

    /// g (far depth − r) at the chart point, with the competing pose and the
    /// 3D point: the local read about `guess` where one is given.
    fn chart_g(&self, tube: &Tube, u: f64, theta: f64, window: f64, guess: Option<f64>) -> Option<(f64, f64, Vec3)> {
        let (t, _) = self.at(tube, u, theta)?;
        let q = self.point(tube, u, theta)?;
        let range = self.to - self.from;
        let (depth, time) = chart_far(tube, q, t, window, guess, range);
        Some((depth - tube.minor, time, q))
    }

    /// The trim's crossings on both boxes' sides (64 reads round each box,
    /// each sign change solved by bisection on the local far read from its
    /// covered end) and the runs joining them through the chart (traced in
    /// (u, θ) by tangent steps of 1/64, each brought back onto g = 0 along the
    /// gradient). Declines a run that leaves the boxes nowhere near a crossing,
    /// or a crossing no run reaches.
    pub fn rim(&self, tube: &Tube, window: f64) -> Result<Rim, String> {
        let _stage = brep_geometry::profile::Stage::open("tube.trim.rim");
        let count = 64usize;
        let mut crossings: Vec<RimCrossing> = Vec::new();
        for plus in [true, false] {
            let read = |p: f64, guess: Option<f64>| -> Option<(f64, f64, Vec3, f64, f64)> {
                let (t, psi) = self.perimeter_point(p);
                let sigma = self.sigma_of(t, plus);
                let q = tube.k_at(sigma, psi.rem_euclid(TAU))?;
                let (depth, time) = match guess {
                    Some(g) => tube.far_depth_near(q, t, window, g, 0.01 * (self.to - self.from)),
                    None => tube.far_depth_sampled(q, t, window, 1024),
                };
                Some((depth - tube.minor, time, q, sigma, psi.rem_euclid(TAU)))
            };
            let values: Vec<(f64, f64)> = (0..count).map(|k| read(4.0 * k as f64 / count as f64, None).map(|x| (x.0, x.1)).ok_or("K is singular on a pinch box's side")).collect::<Result<_, _>>()?;
            for k in 0..count {
                let (a, b) = (values[k], values[(k + 1) % count]);
                if (a.0 < 0.0) == (b.0 < 0.0) {
                    continue;
                }
                let (pa, pb) = (4.0 * k as f64 / count as f64, 4.0 * (k + 1) as f64 / count as f64);
                let guess = if a.0 < 0.0 { a.1 } else { b.1 };
                let sign0 = a.0 < 0.0;
                let (mut lo, mut hi) = (pa, pb);
                for _ in 0..48 {
                    let mid = 0.5 * (lo + hi);
                    let (g, ..) = read(mid, Some(guess)).ok_or("K is singular on a pinch box's side")?;
                    if (g < 0.0) == sign0 {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                let p = 0.5 * (lo + hi);
                let (_, time, point, sigma, psi) = read(p, Some(guess)).ok_or("K is singular on a pinch box's side")?;
                let chart = self.from_domain(tube, sigma, psi).ok_or("a rim crossing has no chart point")?;
                crossings.push(RimCrossing { plus, at: TrimPoint { sigma, psi, mate_time: time, point }, chart, perimeter: p.rem_euclid(4.0) });
            }
        }
        let n = crossings.len();
        let mut join = vec![usize::MAX; n];
        let mut runs = Vec::new();
        for start in 0..n {
            if join[start] != usize::MAX {
                continue;
            }
            let run = self.trace(tube, &crossings, start, window)?;
            let end = run.ends[1];
            if join[end] != usize::MAX || end == start {
                return Err(format!("a pinch run from crossing {start} ends at crossing {end}, already joined"));
            }
            join[start] = end;
            join[end] = start;
            runs.push(run);
        }
        Ok(Rim { crossings, runs, join, closed: Vec::new(), edges: Vec::new(), pieces: Vec::new(), vertices: Vec::new() })
    }

    /// Whether the chart point lies inside its box (B+ for u > 0, B− for u < 0;
    /// the circle u = 0 is inside both).
    fn chart_inside(&self, tube: &Tube, u: f64, theta: f64) -> Option<bool> {
        let (t, psi) = self.at(tube, u, theta)?;
        Some(self.inside(t, self.unwrap_psi(psi)))
    }

    /// One run from crossing `start` through the chart to the crossing where
    /// it leaves the boxes.
    fn trace(&self, tube: &Tube, crossings: &[RimCrossing], start: usize, window: f64) -> Result<InsideRun, String> {
        // Chart metric: u over [−1, 1], θ over [0, 2π) as (u, θ/π).
        let h = 1.0 / 64.0;
        let c0 = crossings[start];
        let mut x = c0.chart;
        let mut guess = c0.at.mate_time;
        let g = |x: (f64, f64), guess: f64| self.chart_g(tube, x.0, x.1, window, Some(guess));
        // g's gradient at a curve point by the envelope theorem: the least over
        // poses moves with the point, so its derivative is the distance's to the
        // competing pose held fixed (a far read off the curve can find no
        // competitor where the own basin swallows a shallow one: g = +∞ there).
        let gradient = |x: (f64, f64), guess: f64| -> Option<(f64, f64)> {
            let (_, time, _) = g(x, guess)?;
            let e = 1e-6;
            let reach = |u: f64, th: f64| -> Option<f64> { Some(tube.reach(self.point(tube, u, th)?, time)) };
            let gu = (reach(x.0 + e, x.1)? - reach(x.0 - e, x.1)?) / (2.0 * e);
            let gt = (reach(x.0, x.1 + e * std::f64::consts::PI)? - reach(x.0, x.1 - e * std::f64::consts::PI)?) / (2.0 * e);
            Some((gu, gt))
        };
        let singular = || "K is singular on a pinch run".to_string();
        let mut chart = vec![x];
        let mut points = vec![c0.at.point];
        let mut mates = vec![];
        let mate = |point: Vec3, time: f64| -> Result<TrimPoint, String> {
            let (sigma, psi) = tube.mate_of(point, time).ok_or_else(|| format!("a pinch run's mate is not on K (competitor t {time:.9} in [{:.9}, {:.9}], reach − r {:.3e})", tube.from, tube.to, tube.reach(point, time) - tube.minor))?;
            Ok(TrimPoint { sigma, psi, mate_time: time, point })
        };
        mates.push(mate(c0.at.point, c0.at.mate_time)?);
        // Inward: toward the root (u falls on B+, rises on B−).
        let mut heading = if c0.plus { -1.0 } else { 1.0 };
        let mut first = true;
        for _ in 0..4096 {
            let (gu, gt) = gradient(x, guess).ok_or_else(singular)?;
            let norm = gu.hypot(gt);
            if !(norm > 0.0) {
                return Err("a pinch run's gradient vanishes".into());
            }
            // tangent in metric coordinates (u, θ/π)
            let (mut du, mut dt) = (-gt / norm, gu / norm);
            if first {
                if du * heading < 0.0 {
                    du = -du;
                    dt = -dt;
                }
                first = false;
            } else if du * heading + dt * (heading_t(&chart)) < 0.0 {
                du = -du;
                dt = -dt;
            }
            let predicted = (x.0 + h * du, x.1 + h * dt * std::f64::consts::PI);
            // corrector: g = 0 along the gradient within ±h
            let (nu, nt) = (gu / norm, gt / norm);
            let along = |lambda: f64| (predicted.0 + lambda * nu, predicted.1 + lambda * nt * std::f64::consts::PI);
            let (mut lo, mut hi) = (-h, h);
            let slo = g(along(lo), guess).ok_or_else(singular)?.0 < 0.0;
            if slo == (g(along(hi), guess).ok_or_else(singular)?.0 < 0.0) {
                return Err(format!("a pinch run loses its curve at (u {:.6}, θ {:.6})", x.0, x.1));
            }
            for _ in 0..48 {
                let mid = 0.5 * (lo + hi);
                if (g(along(mid), guess).ok_or_else(singular)?.0 < 0.0) == slo {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            let next = along(0.5 * (lo + hi));
            heading = next.0 - x.0;
            let inside = self.chart_inside(tube, next.0, next.1).ok_or_else(|| format!("no chart point at (u {}, θ {})", next.0, next.1))?;
            if !inside {
                // Left the boxes: the crossing it reaches (on the box its u names).
                let plus = next.0 > 0.0;
                let gap = |c: &RimCrossing| (c.chart.0 - next.0).hypot(wrap(c.chart.1 - next.1) / std::f64::consts::PI);
                let end = (0..crossings.len()).filter(|&k| k != start && crossings[k].plus == plus).min_by(|&a, &b| gap(&crossings[a]).total_cmp(&gap(&crossings[b])));
                let Some(end) = end else { return Err("a pinch run leaves its box with no crossing there".into()) };
                if gap(&crossings[end]) > 2.0 * h {
                    return Err(format!("a pinch run leaves its box {:.3e} from the nearest crossing", gap(&crossings[end])));
                }
                let c1 = crossings[end];
                chart.push(c1.chart);
                points.push(c1.at.point);
                mates.push(mate(c1.at.point, c1.at.mate_time)?);
                return Ok(InsideRun { ends: [start, end], chart, points, mates });
            }
            let (_, time, point) = g(next, guess).ok_or_else(singular)?;
            guess = time;
            chart.push(next);
            points.push(point);
            mates.push(mate(point, time)?);
            x = next;
        }
        Err("a pinch run does not leave its box".into())
    }
}

/// An end of a chart face's side: a rim crossing (index into `Rim::crossings`)
/// or a box corner (k = 0..3: (t0, ψ0), (t1, ψ0), (t1, ψ1), (t0, ψ1) of the box
/// in (t, ψ), on B+ or B−).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ChartEnd {
    Crossing(usize),
    Corner { plus: bool, corner: usize },
    /// A closed curve's side (`Rim::closed[k]`): no ends.
    Closed(usize),
    /// A cusp vertex (`Rim::vertices[k]`).
    Vertex(usize),
}

/// A side of a chart face: a run (`run`: its index and whether the side runs
/// with it) or a piece of a box side between two ends; its pcurve on the
/// face's surface and its 3D points (exact K).
#[derive(Clone, Debug)]
pub struct ChartSide {
    pub run: Option<(usize, bool)>,
    /// The chart edge a run side is (`Rim::edges`) and whether the side runs
    /// with its points; None for a box-side piece.
    pub edge: Option<(usize, bool)>,
    pub ends: [ChartEnd; 2],
    pub pcurve: Vec<(f64, f64)>,
    pub points: Vec<Vec3>,
}

/// A face of the chart's kept part: its surface over (u, ε·θ) (ε = ±1 so that
/// the surface's parameter orientation matches the (σ, ψ) patches': faces
/// keep same_sense = true like the engine's) and its one loop, kept side on
/// the left in the surface's parameters.
#[derive(Clone, Debug)]
pub struct ChartFace {
    pub surface: NurbsSurface,
    pub sides: Vec<ChartSide>,
    /// Inner loops (closed curves inside the face), kept side on the left.
    pub holes: Vec<Vec<ChartSide>>,
}

impl Pinch {
    /// The (σ, ψ) of a box corner.
    pub fn corner(&self, plus: bool, corner: usize) -> (f64, f64) {
        let (t, psi) = self.perimeter_point(corner as f64);
        (self.sigma_of(t, plus), psi.rem_euclid(TAU))
    }

    /// The kept part of the chart as faces: loops that alternate the runs and
    /// the kept pieces of the boxes' sides (each crossing has one kept rim piece
    /// beside it, read by g at its middle), cut at box corners, the surface
    /// fitted over the loop's span to `fit`.
    pub fn faces(&self, tube: &Tube, rim: &Rim, window: f64, fit: f64) -> Result<Vec<ChartFace>, String> {
        let n = rim.crossings.len();
        // Each crossing's kept rim neighbour: the next or previous crossing on its box by perimeter.
        let mut kept_next = vec![usize::MAX; n];
        for plus in [true, false] {
            let mut order: Vec<usize> = (0..n).filter(|&k| rim.crossings[k].plus == plus).collect();
            order.sort_by(|&a, &b| rim.crossings[a].perimeter.total_cmp(&rim.crossings[b].perimeter));
            let m = order.len();
            for w in 0..m {
                let (a, b) = (order[w], order[(w + 1) % m]);
                let (pa, mut pb) = (rim.crossings[a].perimeter, rim.crossings[b].perimeter);
                if pb <= pa {
                    pb += 4.0;
                }
                let (t, psi) = self.perimeter_point(0.5 * (pa + pb));
                let (g, ..) = tube.trim_value(self.sigma_of(t, plus), psi.rem_euclid(TAU), window, 0.0).ok_or("K is singular on a pinch box's side")?;
                if g >= 0.0 {
                    if kept_next[a] != usize::MAX || kept_next[b] != usize::MAX {
                        return Err("a rim crossing has two kept pieces beside it".into());
                    }
                    kept_next[a] = b;
                    kept_next[b] = a;
                }
            }
        }
        if kept_next.iter().any(|&k| k == usize::MAX) {
            return Err("a rim crossing has no kept piece beside it".into());
        }
        let run_of = |c: usize| -> (usize, bool) {
            let r = rim.runs.iter().position(|r| r.ends[0] == c || r.ends[1] == c).unwrap();
            (r, rim.runs[r].ends[0] == c)
        };
        // The kept rim piece from crossing a to b, cut at the corners it passes.
        let rim_sides = |a: usize, b: usize| -> Result<Vec<ChartSide>, String> {
            let (ca, cb) = (rim.crossings[a], rim.crossings[b]);
            let plus = ca.plus;
            let (pa, pb0) = (ca.perimeter, cb.perimeter);
            // The direction whose middle is kept.
            let forward_end = if pb0 > pa { pb0 } else { pb0 + 4.0 };
            let backward_end = if pb0 < pa { pb0 } else { pb0 - 4.0 };
            let (t, psi) = self.perimeter_point(0.5 * (pa + forward_end));
            let (g, ..) = tube.trim_value(self.sigma_of(t, plus), psi.rem_euclid(TAU), window, 0.0).ok_or("K is singular on a pinch box's side")?;
            let pb = if g >= 0.0 { forward_end } else { backward_end };
            let step = if pb > pa { 1.0 } else { -1.0 };
            let mut stops = vec![(pa, ChartEnd::Crossing(a))];
            let mut k = if step > 0.0 { pa.floor() + 1.0 } else { pa.ceil() - 1.0 };
            while (pb - k) * step > 0.0 {
                stops.push((k, ChartEnd::Corner { plus, corner: (k as i64).rem_euclid(4) as usize }));
                k += step;
            }
            stops.push((pb, ChartEnd::Crossing(b)));
            let mut sides = Vec::new();
            for w in stops.windows(2) {
                let ((p0, e0), (p1, e1)) = (w[0], w[1]);
                let count = 24;
                let mut pcurve = Vec::with_capacity(count + 1);
                let mut points = Vec::with_capacity(count + 1);
                for i in 0..=count {
                    let p = p0 + (p1 - p0) * i as f64 / count as f64;
                    let (t, psi) = self.perimeter_point(p);
                    let sigma = self.sigma_of(t, plus);
                    pcurve.push(self.from_domain(tube, sigma, psi).ok_or("a rim point has no chart point")?);
                    points.push(tube.k_at(sigma, psi.rem_euclid(TAU)).ok_or("K is singular on a pinch box's side")?);
                }
                sides.push(ChartSide { run: None, edge: None, ends: [e0, e1], pcurve, points });
            }
            Ok(sides)
        };
        let mut used = vec![false; rim.runs.len()];
        let mut faces = Vec::new();
        for first in 0..rim.runs.len() {
            if used[first] {
                continue;
            }
            let mut sides: Vec<ChartSide> = Vec::new();
            let mut c = rim.runs[first].ends[0];
            loop {
                let (r, with) = run_of(c);
                if used[r] {
                    break;
                }
                used[r] = true;
                let run = &rim.runs[r];
                let (mut pcurve, mut points) = (run.chart.clone(), run.points.clone());
                if !with {
                    pcurve.reverse();
                    points.reverse();
                }
                let end = rim.join[c];
                sides.push(ChartSide { run: Some((r, with)), edge: None, ends: [ChartEnd::Crossing(c), ChartEnd::Crossing(end)], pcurve, points });
                let next = kept_next[end];
                sides.extend(rim_sides(end, next)?);
                c = next;
            }
            // θ unwrapped along the loop.
            let mut last = sides[0].pcurve[0].1;
            for side in sides.iter_mut() {
                for q in side.pcurve.iter_mut() {
                    q.1 += ((last - q.1) / TAU).round() * TAU;
                    last = q.1;
                }
            }
            faces.push(self.face_of(tube, sides, window, fit)?);
        }
        Ok(faces)
    }

    /// The face for one loop of sides (θ unwrapped): orientation, ε, surface.
    fn face_of(&self, tube: &Tube, mut sides: Vec<ChartSide>, window: f64, fit: f64) -> Result<ChartFace, String> {
        // Kept side on the left in (u, θ): read g just left of a run side's middle.
        let run = sides.iter().find(|s| s.run.is_some()).ok_or("a chart loop with no run")?;
        let m = run.pcurve.len() / 2;
        let (a, b) = (run.pcurve[m.saturating_sub(1)], run.pcurve[(m + 1).min(run.pcurve.len() - 1)]);
        let (du, dt) = (b.0 - a.0, (b.1 - a.1) / std::f64::consts::PI);
        let length = du.hypot(dt);
        let mid = run.pcurve[m];
        let left = (mid.0 - 0.02 * dt / length, mid.1 + 0.02 * du / length * std::f64::consts::PI);
        let (g, ..) = self.chart_g(tube, left.0, left.1, window, None).ok_or("K is singular in a pinch chart")?;
        let mut reverse = g < 0.0;
        // ε: the sign of d(σ, ψ)/d(u, θ) on B+ (u > 0).
        let probe = (0.3, mid.1);
        let d = 1e-6;
        let at = |u: f64, th: f64| self.to_domain(tube, u, th).ok_or("a chart point has no domain point");
        let (s0, s1, s2) = (at(probe.0, probe.1)?, at(probe.0 + d, probe.1)?, at(probe.0, probe.1 + d)?);
        let det = (s1.0 - s0.0) * (s2.1 - s0.1) - (s1.1 - s0.1) * (s2.0 - s0.0);
        let epsilon = if det > 0.0 { 1.0 } else { -1.0 };
        if epsilon < 0.0 {
            reverse = !reverse;
        }
        if reverse {
            sides.reverse();
            for side in sides.iter_mut() {
                side.pcurve.reverse();
                side.points.reverse();
                side.ends.swap(0, 1);
                if let Some((r, with)) = side.run {
                    side.run = Some((r, !with));
                }
            }
        }
        for side in sides.iter_mut() {
            for q in side.pcurve.iter_mut() {
                q.1 *= epsilon;
            }
        }
        let (mut ulo, mut uhi, mut tlo, mut thi) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
        for q in sides.iter().flat_map(|s| &s.pcurve) {
            ulo = ulo.min(q.0);
            uhi = uhi.max(q.0);
            tlo = tlo.min(q.1);
            thi = thi.max(q.1);
        }
        let margin_u = 0.02 * (uhi - ulo);
        let margin_t = 0.02 * (thi - tlo);
        let surface = fit_grid(&|u, phi| self.point(tube, u, epsilon * phi), [ulo - margin_u, uhi + margin_u], [tlo - margin_t, thi + margin_t], fit)?;
        Ok(ChartFace { surface, sides, holes: Vec::new() })
    }
}

/// The far depth at a chart point: the least distance to the core circle over
/// every pose but the own time's own least. A least of the distance that is a
/// bracketed local minimum other than own is outside own's basin by
/// definition (the basin runs from own to the first local maximum), so no
/// basin is read: a read is refused only where it lands on own (within 1e-6
/// of the range). Near a known competitor `guess` a local least (17 poses over
/// guess ± 1% of the range, golden refined), else the whole read: 1024 poses,
/// the eight least local minima refined, plus a fold's fall right next to own
/// (doubling steps from 1e-7 of the range, as `own_basin` reads it); +∞ where
/// no pose but own's least comes near.
pub fn chart_far(tube: &Tube, q: Vec3, own: f64, window: f64, guess: Option<f64>, range: f64) -> (f64, f64) {
    let _ = window;
    if let Some(g) = guess {
        if let Some(found) = local_least(tube, q, own, g, range) {
            return found;
        }
    }
    whole_least(tube, q, own, range)
}

/// The local minimum of the distance in [a, b] (golden section to 1e-14 of the
/// range), never across own: a bracket holding own keeps the side of `towards`.
fn least_in(tube: &Tube, q: Vec3, own: f64, mut a: f64, mut b: f64, towards: f64, range: f64) -> (f64, f64) {
    if a < own && own < b {
        if towards >= own { a = own; } else { b = own; }
    }
    let ratio = 0.5 * (5f64.sqrt() - 1.0);
    let (mut c, mut d) = (b - ratio * (b - a), a + ratio * (b - a));
    let (mut fc, mut fd) = (tube.reach(q, c), tube.reach(q, d));
    for _ in 0..80 {
        if b - a <= 1e-14 * range {
            break;
        }
        if fc < fd {
            b = d;
            (d, fd) = (c, fc);
            c = b - ratio * (b - a);
            fc = tube.reach(q, c);
        } else {
            a = c;
            (c, fc) = (d, fd);
            d = a + ratio * (b - a);
            fd = tube.reach(q, d);
        }
    }
    let t = 0.5 * (a + b);
    (tube.reach(q, t), t)
}

/// The local least about `guess`: None where the least sample sits at the
/// span's edge (the competitor moved) or the least lands on own.
fn local_least(tube: &Tube, q: Vec3, own: f64, guess: f64, range: f64) -> Option<(f64, f64)> {
    let span = 0.01 * range;
    let (lo, hi) = ((guess - span).max(tube.from), (guess + span).min(tube.to));
    let count = 16;
    let samples: Vec<f64> = (0..=count).map(|k| lo + (hi - lo) * k as f64 / count as f64).collect();
    let values: Vec<f64> = samples.iter().map(|&t| tube.reach(q, t)).collect();
    let k = (0..=count).min_by(|&x, &y| values[x].total_cmp(&values[y]))?;
    // an end of the range is a least there (a cap's pose); a span's inner edge is not
    if (k == 0 && lo > tube.from) || (k == count && hi < tube.to) {
        return None;
    }
    let found = if k == 0 || k == count {
        (values[k], samples[k])
    } else {
        least_in(tube, q, own, samples[k - 1], samples[k + 1], samples[k], range)
    };
    ((found.1 - own).abs() > 1e-6 * range).then_some(found)
}

/// The whole read: the eight least sampled local minima (and the range's
/// ends) refined, and a fold's fall next to own; any landing on own refused.
fn whole_least(tube: &Tube, q: Vec3, own: f64, range: f64) -> (f64, f64) {
    let count = 1024usize;
    let h = range / count as f64;
    let times: Vec<f64> = (0..=count).map(|k| tube.from + h * k as f64).collect();
    let values: Vec<f64> = match whole_poses_on().then(|| whole_poses(tube, &times)) {
        Some(poses) => poses.iter().map(|pose| tube.reach_at(pose, q)).collect(),
        None => times.iter().map(|&t| tube.reach(q, t)).collect(),
    };
    let mut minima: Vec<usize> = (0..=count).filter(|&k| (k == 0 || values[k] <= values[k - 1]) && (k == count || values[k] <= values[k + 1])).collect();
    minima.sort_by(|&x, &y| values[x].total_cmp(&values[y]));
    let mut best = (f64::INFINITY, own);
    let mut take = |found: (f64, f64)| {
        if (found.1 - own).abs() > 1e-6 * range && found.0 < best.0 {
            best = found;
        }
    };
    for &k in minima.iter().take(8) {
        if k == 0 || k == count {
            take((values[k], times[k]));
            if k == 0 { take(least_in(tube, q, own, times[0], times[1], times[0], range)); } else { take(least_in(tube, q, own, times[count - 1], times[count], times[count], range)); }
        } else {
            take(least_in(tube, q, own, times[k - 1], times[k + 1], times[k], range));
        }
    }
    // a fold: the distance falls right next to own (narrower than a sample)
    let noise = 1e-13 * (tube.major + tube.minor);
    let at_own = tube.reach(q, own);
    for sign in [1.0f64, -1.0] {
        let mut step = 1e-7 * range;
        while step < 2.0 * h {
            let t = own + sign * step;
            if t < tube.from || t > tube.to {
                break;
            }
            if tube.reach(q, t) < at_own - noise {
                let (a, b) = if sign > 0.0 { (own, (own + 2.0 * step).min(tube.to)) } else { ((own - 2.0 * step).max(tube.from), own) };
                take(least_in(tube, q, own, a, b, t, range));
                break;
            }
            step *= 2.0;
        }
    }
    // No competitor at all: depth +∞ (uncovered), as the engine's sampled read.
    best
}

/// Whether the whole read takes its sample poses from those kept for the
/// tube's motion at the same times (default on, `BREP_TUBE_WHOLE_POSES=0`
/// builds each again; the same distances, bit for bit: a kept pose is the
/// motion's pose at the very same time).
fn whole_poses_on() -> bool {
    crate::switch!("BREP_TUBE_WHOLE_POSES", true)
}

/// Poses kept on the thread: the motion's and the times' bits, and the poses.
type KeptWhole = (Vec<u64>, std::rc::Rc<Vec<crate::solid_sweep_trim::Rigid>>);

thread_local! {
    static WHOLE_POSES: std::cell::RefCell<Vec<KeptWhole>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// The motion's poses at `times`: kept, or built and kept (a few motions a
/// thread; an old one makes room).
fn whole_poses(tube: &Tube, times: &[f64]) -> std::rc::Rc<Vec<crate::solid_sweep_trim::Rigid>> {
    let m = &tube.motion;
    let mut key: Vec<u64> = [m.rates[0], m.rates[1]].iter().map(|r| r.to_bits()).collect();
    for p in [m.points[0], m.points[1], m.directions[0], m.directions[1]] {
        key.extend([p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]);
    }
    key.push(times.len() as u64);
    // The times are an even run: its ends and step name it, read whole to be sure.
    key.extend(times.iter().map(|t| t.to_bits()));
    WHOLE_POSES.with(|kept| {
        let mut kept = kept.borrow_mut();
        if let Some((_, poses)) = kept.iter().find(|(k, _)| *k == key) {
            return poses.clone();
        }
        let poses = std::rc::Rc::new(times.iter().map(|&t| m.pose(t)).collect::<Vec<_>>());
        if kept.len() >= 8 {
            kept.remove(0);
        }
        kept.push((key, poses.clone()));
        poses
    })
}

/// The θ part of the last step of a chart path (metric units, θ/π).
fn heading_t(chart: &[(f64, f64)]) -> f64 {
    match chart.len() {
        0 | 1 => 0.0,
        n => (chart[n - 1].1 - chart[n - 2].1) / std::f64::consts::PI,
    }
}

/// A near-miss valley of across: |across| least with no root, narrower in t
/// than half a lattice cell. Across it across turns through about π within a
/// width w, so the sheets' normal does too, faster than the lattice and the
/// patch fit resolve. The band chart (p, ψ) over a lattice-aligned box
/// [t0, t1] × [ψ0, ψ1] stretches t about the valley line c(ψ):
/// t = c(ψ) + x(τ0 + a·(τ1 − τ0)), x(τ) the inverse of the stretch
/// τ(x) = asinh(x/w) + x/L (L four engine station steps), τ0, τ1 = τ(t0, t1 − c), so
/// a = 0 and 1 are exactly the box's sides t0 and t1; p = a on B+ (chart 0)
/// and 1 − a on B− (chart 2), so p rises with σ on both.
#[derive(Clone, Debug)]
pub struct Band {
    /// c(ψ): the exact valley line's poses at 256 equal steps over the box's ψ
    /// (two more past each end), read between them by four-point Lagrange.
    table: Vec<f64>,
    /// The valley's width |across| / |∂across/∂t| at the same steps: the
    /// stretch's scale, so the stations stay as dense in t as the turn needs
    /// and no denser (one width for the whole box spaces them too far apart
    /// where the valley is wide).
    widths: Vec<f64>,
    /// The least width (at the valley's least).
    width: f64,
    box_t: [f64; 2],
    box_psi: [f64; 2],
    from: f64,
    to: f64,
    /// The engine lattice's station step in t (the box's sides lie on its
    /// lines; the chart lattice is at least twice as fine in t).
    cell: f64,
}

/// The band chart's trim lattice: cells along p and per ψ lattice cell.
const BAND_CELLS_P: usize = 48;
const BAND_CELLS_PER_PSI: usize = 8;
/// The band stretch's linear scale L in engine station steps: small enough
/// that a grown box's far part is not spaced exponentially, large enough
/// that the valley's turn keeps most of the chart.
const STRETCH_STEPS: f64 = 4.0;

impl Tube {
    /// The leasts of |across| on a 400 × 360 grid over the range (t, ψ, value).
    fn across_leasts(&self) -> Vec<(f64, f64, f64)> {
        let range = self.to - self.from;
        let (nt, np) = (400usize, 360usize);
        let mut grid = vec![vec![f64::INFINITY; np]; nt + 1];
        for (i, row) in grid.iter_mut().enumerate() {
            let t = self.from + range * i as f64 / nt as f64;
            for (j, cell) in row.iter_mut().enumerate() {
                if let Some(a) = self.across_value(t, TAU * j as f64 / np as f64) {
                    *cell = a[0].hypot(a[1]);
                }
            }
        }
        let mut leasts = Vec::new();
        for i in 0..=nt {
            for j in 0..np {
                let value = grid[i][j];
                let mut least = true;
                for di in -1i64..=1 {
                    for dj in -1i64..=1 {
                        let ii = i as i64 + di;
                        if ii < 0 || ii > nt as i64 || (di == 0 && dj == 0) {
                            continue;
                        }
                        if grid[ii as usize][(j as i64 + dj).rem_euclid(np as i64) as usize] < value {
                            least = false;
                        }
                    }
                }
                if least {
                    leasts.push((self.from + range * i as f64 / nt as f64, TAU * j as f64 / np as f64, value));
                }
            }
        }
        leasts
    }

    /// The valley line's pose at ψ near `t`: the least of |across|² in t by
    /// Newton on its derivative; with the least |across| and the width
    /// |across| / |∂across/∂t| there.
    fn valley_at(&self, psi: f64, t: f64) -> Option<(f64, f64, f64)> {
        let h = STEP;
        let f = |t: f64| self.across_value(t, psi).map(|a| a[0] * a[0] + a[1] * a[1]);
        let mut t = t;
        let range = self.to - self.from;
        let start = t;
        for _ in 0..40 {
            let (fp, f0, fm) = (f(t + h)?, f(t)?, f(t - h)?);
            let d1 = (fp - fm) / (2.0 * h);
            let d2 = (fp - 2.0 * f0 + fm) / (h * h);
            if !(d2 > 0.0) {
                return None;
            }
            let step = d1 / d2;
            t -= step;
            if (t - start).abs() > 0.1 * range {
                return None;
            }
            if step.abs() <= 1e-15 * (1.0 + t.abs()) {
                break;
            }
        }
        let a = self.across_value(t, psi)?;
        let (ap, am) = (self.across_value(t + h, psi)?, self.across_value(t - h, psi)?);
        let along = (ap[0] - am[0]).hypot(ap[1] - am[1]) / (2.0 * h);
        let least = a[0].hypot(a[1]);
        Some((t, least, least / along.max(1e-300)))
    }

    /// Every near-miss valley in the range as a band, its box clear of the
    /// pinches' boxes and of the range's ends.
    pub fn bands(&self, lattice: &Lattice, pinches: &[Pinch]) -> Result<Vec<Band>, String> {
        let range = self.to - self.from;
        let scale = self.across_scale();
        let stations = lattice.sigmas.iter().filter(|&&s| s < 1.0).count();
        let dt = range / stations as f64;
        let dpsi = TAU / lattice.psis.len() as f64;
        let in_box = |t: f64, psi: f64, bt: [f64; 2], bp: [f64; 2]| {
            let middle = 0.5 * (bp[0] + bp[1]);
            let psi = psi + ((middle - psi) / TAU).round() * TAU;
            t >= bt[0] && t <= bt[1] && psi >= bp[0] && psi <= bp[1]
        };
        let mut bands: Vec<Band> = Vec::new();
        for (t, psi, _) in self.across_leasts() {
            if pinches.iter().any(|p| in_box(t, psi, p.box_t, p.box_psi)) || bands.iter().any(|b| in_box(t, psi, b.box_t, b.box_psi)) {
                continue;
            }
            // A root nearby is a pinch's, not a valley.
            if self.across_solve([0.0, 0.0], (t, psi), scale, 2.0 * dt.max(dpsi)).is_some_and(|(rt, _)| rt > self.from && rt < self.to) {
                continue;
            }
            let Some((tv, _, width)) = self.valley_at(psi, t) else { continue };
            if !(width < 0.5 * dt) || !(tv > self.from && tv < self.to) {
                continue;
            }
            // Follow the valley line both ways in ψ while it stays narrower than a cell.
            let mut samples = vec![(psi, tv, width)];
            for sign in [-1.0, 1.0] {
                let mut last = tv;
                for k in 1..=(8 * lattice.psis.len() / 2) {
                    let q = psi + sign * k as f64 * dpsi / 8.0;
                    let Some((t, _, w)) = self.valley_at(q, last) else { break };
                    samples.push((q, t, w));
                    last = t;
                    if !(w < dt) {
                        break;
                    }
                }
            }
            samples.sort_by(|a, b| a.0.total_cmp(&b.0));
            let narrow: Vec<&(f64, f64, f64)> = samples.iter().filter(|s| s.2 < dt).collect();
            let (pl, ph) = (narrow.first().unwrap().0, narrow.last().unwrap().0);
            let l0 = (pl / dpsi).floor() - 1.0;
            let l1 = (ph / dpsi).ceil() + 1.0;
            if l1 - l0 >= lattice.psis.len() as f64 {
                return Err(format!("a band runs round ψ (t {tv:.9}, ψ {psi:.9})"));
            }
            // The box: grown (with the valley line read again over its ψ) while
            // the trim near its sides is finer than the engine's lattice.
            let build = |box_psi: [f64; 2], least_t: [f64; 2]| -> Result<Band, String> {
                if box_psi[1] - box_psi[0] >= TAU - 1e-9 {
                    return Err(format!("a band runs round ψ (t {tv:.9}, ψ {psi:.9})"));
                }
                // The valley line over the box's ψ, exact at each table step.
                let steps = 256usize;
                let dq = (box_psi[1] - box_psi[0]) / steps as f64;
                let index0 = ((psi - box_psi[0]) / dq).round() as i64;
                let mut table = vec![f64::NAN; steps + 5];
                let mut widths = vec![f64::NAN; steps + 5];
                for sign in [-1i64, 1] {
                    let mut last = tv;
                    let mut k = index0;
                    while (0..=steps as i64 + 4).contains(&(k + 2)) {
                        let q = box_psi[0] + dq * k as f64;
                        let Some((t, _, w)) = self.valley_at(q, last) else { break };
                        table[(k + 2) as usize] = t;
                        widths[(k + 2) as usize] = w;
                        last = t;
                        k += sign;
                    }
                }
                if table.iter().chain(&widths).any(|t| !t.is_finite()) || widths.iter().any(|&w| !(w > 0.0)) {
                    return Err(format!("a band's valley line is not read across its box (t {tv:.9}, ψ {psi:.9})"));
                }
                // The box's poses: the valley line over its whole ψ with a cell to
                // spare each side (the line runs across the box: a side it nears
                // makes the stretch turn fast in ψ).
                let (tl, th) = table.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), &t| (l.min(t), h.max(t)));
                let k0 = ((tl - self.from) / dt).floor() as i64 - 1;
                let k1 = ((th - self.from) / dt).ceil() as i64 + 1;
                if k0 < 1 || k1 + 1 > stations as i64 {
                    return Err(format!("a band reaches the range's end (t {tv:.9}, ψ {psi:.9})"));
                }
                let box_t = [(self.from + dt * k0 as f64).min(least_t[0]), (self.from + dt * k1 as f64).max(least_t[1])];
                if box_t[0] < self.from + dt - 1e-12 * range || box_t[1] > self.from + dt * (stations - 1) as f64 + 1e-12 * range {
                    return Err(format!("a band reaches the range's end (t {tv:.9}, ψ {psi:.9})"));
                }
                // Clear of the pinches' boxes.
                for p in pinches {
                    let middle = 0.5 * (box_psi[0] + box_psi[1]);
                    let shift = ((middle - 0.5 * (p.box_psi[0] + p.box_psi[1])) / TAU).round() * TAU;
                    let overlap_t = p.box_t[0] < box_t[1] && box_t[0] < p.box_t[1];
                    let overlap_psi = p.box_psi[0] + shift < box_psi[1] && box_psi[0] < p.box_psi[1] + shift;
                    if overlap_t && overlap_psi {
                        return Err(format!("a band's box meets a pinch's (t {tv:.9}, ψ {psi:.9})"));
                    }
                }
                let width = narrow.iter().map(|s| s.2).fold(f64::INFINITY, f64::min);
                Ok(Band { table, widths, width, box_t, box_psi, from: self.from, to: self.to, cell: dt })
            };
            let mut band = build([dpsi * l0, dpsi * l1], [f64::INFINITY, f64::NEG_INFINITY])?;
            let mut rounds = 0;
            while let Some((box_t, box_psi)) = band.grown(self, dpsi)? {
                rounds += 1;
                if rounds > 4 {
                    return Err(format!("a band's box does not settle (t {tv:.9}, ψ {psi:.9})"));
                }
                band = build(box_psi, box_t)?;
            }
            bands.push(band);
        }
        Ok(bands)
    }

    /// The pinches and bands of the range, as charts the trim engine treats alike.
    pub fn charts(&self, lattice: &Lattice) -> Result<Vec<TubeChart>, String> {
        let _stage = brep_geometry::profile::Stage::open("tube.envelope.charts");
        let pinches = self.pinches(lattice)?;
        let bands = self.bands(lattice, &pinches)?;
        Ok(pinches.into_iter().map(TubeChart::Pinch).chain(bands.into_iter().map(TubeChart::Band)).collect())
    }
}

impl Band {
    /// The trim's crossings of the box's sides on both sheets, read along
    /// each side at an eighth of an engine cell (t uniform on the ψ sides, ψ
    /// on the p sides) and bisected: (plus, side 0..4 as `perimeter_chart`,
    /// position along the side in t or ψ, competitor's time, point).
    fn side_crossings(&self, tube: &Tube) -> Result<Vec<(bool, usize, f64, f64, Vec3)>, String> {
        let window = 0.02 * (self.to - self.from);
        let singular = || "K is singular on a band's side".to_string();
        let mut out = Vec::new();
        for plus in [true, false] {
            for side in 0..4 {
                // the side as a map from its own coordinate x to a chart point
                let along_t = side % 2 == 0;
                let (x0, x1) = if along_t { (self.box_t[0], self.box_t[1]) } else { (self.box_psi[0], self.box_psi[1]) };
                let chart = |x: f64| -> (f64, f64) {
                    if along_t {
                        let psi = self.box_psi[side / 2];
                        let a = if x <= self.box_t[0] { 0.0 } else if x >= self.box_t[1] { 1.0 } else { self.from_domain(self.sigma_of(x, plus), psi).map_or(0.0, |(_, p, _)| if plus { p } else { 1.0 - p }) };
                        (if plus { a } else { 1.0 - a }, psi)
                    } else {
                        let a = if side == 1 { 1.0 } else { 0.0 };
                        (if plus { a } else { 1.0 - a }, x)
                    }
                };
                let step = if along_t { self.cell } else { TAU / 64.0 } / 8.0;
                let count = ((x1 - x0) / step).ceil().max(1.0) as usize;
                let read = |x: f64| -> Result<(bool, f64, Vec3), String> {
                    let (p, psi) = chart(x);
                    let (g, time, point) = self.g(tube, plus, p, psi, window, None).ok_or_else(singular)?;
                    Ok((g < 0.0, time, point))
                };
                let mut last = (x0, read(x0)?.0);
                for k in 1..=count {
                    let x = x0 + (x1 - x0) * k as f64 / count as f64;
                    let covered = read(x)?.0;
                    if covered != last.1 {
                        let (mut lo, mut hi) = (last.0, x);
                        for _ in 0..30 {
                            let mid = 0.5 * (lo + hi);
                            if read(mid)?.0 == last.1 {
                                lo = mid;
                            } else {
                                hi = mid;
                            }
                        }
                        let at = 0.5 * (lo + hi);
                        let (_, time, point) = read(at)?;
                        out.push((plus, side, at, time, point));
                    }
                    last = (x, covered);
                }
            }
        }
        Ok(out)
    }

    /// The box grown where the trim beside it is finer than the engine's
    /// lattice can follow, or None where it settles: (1) a side crossing's
    /// other preimage outside the box, within a quarter cell beyond one of its
    /// side lines and within a chunk (8 cells) along it: the curve there runs
    /// along the side out to it, so the box takes it in with half a cell to
    /// spare; (2) two crossings on one side under a cell apart: a sliver
    /// across the side, so the side moves a cell out. Sides stay on lattice
    /// lines (t from the range's start by station steps, ψ by cells).
    fn grown(&self, tube: &Tube, dpsi: f64) -> Result<Option<([f64; 2], [f64; 2])>, String> {
        let dt = self.cell;
        let range = self.to - self.from;
        let crossings = self.side_crossings(tube)?;
        let (mut bt, mut bp) = (self.box_t, self.box_psi);
        let down_t = |t: f64| self.from + dt * ((t - self.from) / dt + 1e-9).floor();
        let up_t = |t: f64| self.from + dt * ((t - self.from) / dt - 1e-9).ceil();
        let down_psi = |q: f64| dpsi * (q / dpsi + 1e-9).floor();
        let up_psi = |q: f64| dpsi * (q / dpsi - 1e-9).ceil();
        for &(_, _, _, time, point) in &crossings {
            let Some((sigma, psi)) = tube.mate_of(point, time) else { continue };
            let t = if sigma < 1.0 {
                self.from + range * sigma
            } else if (2.0..3.0).contains(&sigma) {
                self.to - range * (sigma - 2.0)
            } else {
                continue;
            };
            let psi = self.unwrap_psi(psi);
            let out_t = (self.box_t[0] - t).max(t - self.box_t[1]).max(0.0) / dt;
            let out_psi = (self.box_psi[0] - psi).max(psi - self.box_psi[1]).max(0.0) / dpsi;
            let beside = |a: f64, b: f64| a > 0.0 && a < 0.25 && b <= 8.0;
            if beside(out_t, out_psi) || beside(out_psi, out_t) {
                bt = [bt[0].min(down_t(t - 0.5 * dt)), bt[1].max(up_t(t + 0.5 * dt))];
                bp = [bp[0].min(down_psi(psi - 0.5 * dpsi)), bp[1].max(up_psi(psi + 0.5 * dpsi))];
            }
        }
        for plus in [true, false] {
            for side in 0..4 {
                let mut along: Vec<f64> = crossings.iter().filter(|x| x.0 == plus && x.1 == side).map(|x| x.2).collect();
                along.sort_by(f64::total_cmp);
                let cell = if side % 2 == 0 { dt } else { dpsi };
                if along.windows(2).any(|w| w[1] - w[0] < cell) {
                    match side {
                        0 => bp[0] = bp[0].min(self.box_psi[0] - dpsi),
                        1 => bt[1] = bt[1].max(self.box_t[1] + dt),
                        2 => bp[1] = bp[1].max(self.box_psi[1] + dpsi),
                        _ => bt[0] = bt[0].min(self.box_t[0] - dt),
                    }
                }
            }
        }
        let moved = |a: [f64; 2], b: [f64; 2], cell: f64| (a[0] - b[0]).abs() > 1e-9 * cell || (a[1] - b[1]).abs() > 1e-9 * cell;
        Ok((moved(bt, self.box_t, dt) || moved(bp, self.box_psi, dpsi)).then_some((bt, bp)))
    }

    /// The valley's least width in t (at its least |across|).
    pub fn least_width(&self) -> f64 {
        self.width
    }

    fn line_at(&self, psi: f64) -> f64 {
        self.lagrange(&self.table, psi)
    }

    fn width_at(&self, psi: f64) -> f64 {
        self.lagrange(&self.widths, psi)
    }

    fn lagrange(&self, table: &[f64], psi: f64) -> f64 {
        let steps = table.len() - 5;
        let dq = (self.box_psi[1] - self.box_psi[0]) / steps as f64;
        let x = (psi - self.box_psi[0]) / dq + 2.0;
        let k = (x.floor() as i64).clamp(1, table.len() as i64 - 3) as usize;
        let f = x - k as f64;
        let (a, b, c, d) = (table[k - 1], table[k], table[k + 1], table[k + 2]);
        // four-point Lagrange on nodes −1, 0, 1, 2
        -f * (f - 1.0) * (f - 2.0) / 6.0 * a + (f + 1.0) * (f - 1.0) * (f - 2.0) / 2.0 * b - (f + 1.0) * f * (f - 2.0) / 2.0 * c + (f + 1.0) * f * (f - 1.0) / 6.0 * d
    }

    fn unwrap_psi(&self, psi: f64) -> f64 {
        let middle = 0.5 * (self.box_psi[0] + self.box_psi[1]);
        psi + ((middle - psi) / TAU).round() * TAU
    }

    /// The stretch τ of an offset x from the valley line: asinh(x/w) + x/L,
    /// L four engine station steps. Near the line it is the valley's own
    /// (stations as dense as the turn needs); far from it τ grows linearly
    /// (sinh alone would space the stations exponentially in a grown box).
    fn stretch(&self, x: f64, w: f64) -> f64 {
        (x / w).asinh() + x / (STRETCH_STEPS * self.cell)
    }

    /// The offset whose stretch is τ: Newton from the smaller of the two
    /// pure stretches' offsets (both lie past it; the stretch is concave on
    /// that side, so the steps rise to it monotonically).
    fn unstretch(&self, tau: f64, w: f64) -> f64 {
        let (sign, target) = if tau < 0.0 { (-1.0, -tau) } else { (1.0, tau) };
        let mut x = (w * target.sinh()).min(STRETCH_STEPS * self.cell * target);
        let mut last = f64::INFINITY;
        for _ in 0..60 {
            let f = self.stretch(x, w) - target;
            let step = f / (1.0 / w.hypot(x) + 1.0 / (STRETCH_STEPS * self.cell));
            // converged, or at rounding (a step no smaller than the last)
            if step.abs() >= last {
                break;
            }
            x -= step;
            last = step.abs();
            if last <= 1e-15 * (w + x.abs()) {
                break;
            }
        }
        sign * x
    }

    /// The pose at chart point (p, ψ) on B+ (`plus`) or B−.
    pub fn time(&self, plus: bool, p: f64, psi: f64) -> f64 {
        let a = if plus { p } else { 1.0 - p };
        let c = self.line_at(psi);
        let w = self.width_at(psi);
        let (tau0, tau1) = (self.stretch(self.box_t[0] - c, w), self.stretch(self.box_t[1] - c, w));
        let t = c + self.unstretch(tau0 + a * (tau1 - tau0), w);
        // the box's sides exactly
        if a == 0.0 {
            self.box_t[0]
        } else if a == 1.0 {
            self.box_t[1]
        } else {
            t
        }
    }

    fn sigma_of(&self, t: f64, plus: bool) -> f64 {
        let range = self.to - self.from;
        if plus {
            (t - self.from) / range
        } else {
            2.0 + (self.to - t) / range
        }
    }

    /// K's domain point of the chart point.
    pub fn to_domain(&self, plus: bool, p: f64, psi: f64) -> (f64, f64) {
        (self.sigma_of(self.time(plus, p, psi), plus), psi.rem_euclid(TAU))
    }

    /// K at the chart point.
    pub fn point(&self, tube: &Tube, plus: bool, p: f64, psi: f64) -> Option<Vec3> {
        let (sigma, psi) = self.to_domain(plus, p, psi);
        tube.k_at(sigma, psi)
    }

    /// The chart point (box, p, ψ unwrapped next to the box) of a domain point
    /// in either box.
    pub fn from_domain(&self, sigma: f64, psi: f64) -> Option<(bool, f64, f64)> {
        let sigma = sigma.rem_euclid(4.0);
        let range = self.to - self.from;
        let (t, plus) = if sigma < 1.0 {
            (self.from + range * sigma, true)
        } else if (2.0..3.0).contains(&sigma) {
            (self.to - range * (sigma - 2.0), false)
        } else {
            return None;
        };
        let psi = self.unwrap_psi(psi);
        let c = self.line_at(psi);
        let w = self.width_at(psi);
        let (tau0, tau1) = (self.stretch(self.box_t[0] - c, w), self.stretch(self.box_t[1] - c, w));
        let a = (self.stretch(t - c, w) - tau0) / (tau1 - tau0);
        Some((plus, if plus { a } else { 1.0 - a }, psi))
    }

    pub fn boxes(&self) -> [([f64; 2], [f64; 2]); 2] {
        let range = self.to - self.from;
        let plus = [(self.box_t[0] - self.from) / range, (self.box_t[1] - self.from) / range];
        let minus = [2.0 + (self.to - self.box_t[1]) / range, 2.0 + (self.to - self.box_t[0]) / range];
        [(plus, self.box_psi), (minus, self.box_psi)]
    }

    /// The box's perimeter point (0..4, the pinch's convention in (t, ψ)) as
    /// a chart point (p, ψ) on the box `plus`.
    fn perimeter_chart(&self, plus: bool, q: f64) -> (f64, f64) {
        let [p0, p1] = self.box_psi;
        let side = (q.floor() as i64).rem_euclid(4);
        let f = q - q.floor();
        let (a, psi) = match side {
            0 => (f, p0),
            1 => (1.0, p0 + (p1 - p0) * f),
            2 => (1.0 - f, p1),
            _ => (0.0, p1 - (p1 - p0) * f),
        };
        (if plus { a } else { 1.0 - a }, psi)
    }

    /// The perimeter position (0..4) of a chart point on the box's side.
    fn perimeter_of(&self, plus: bool, p: f64, psi: f64) -> f64 {
        let a = if plus { p } else { 1.0 - p };
        let [p0, p1] = self.box_psi;
        let f = (psi - p0) / (p1 - p0);
        let near = |x: f64, y: f64| (x - y).abs() <= 1e-12;
        if near(f, 0.0) {
            a
        } else if near(a, 1.0) {
            1.0 + f
        } else if near(f, 1.0) {
            2.0 + (1.0 - a)
        } else {
            3.0 + (1.0 - f)
        }
    }

    /// g at a chart point with the competing pose (the engine's reads: the
    /// sampled far read, or the local read about `guess`).
    fn g(&self, tube: &Tube, plus: bool, p: f64, psi: f64, window: f64, guess: Option<f64>) -> Option<(f64, f64, Vec3)> {
        let t = self.time(plus, p, psi);
        let q = tube.k_at(self.sigma_of(t, plus), psi.rem_euclid(TAU))?;
        // the competitor golden refined (the engine's parabolic read can stop
        // short of it by 1e-4 of its time)
        let (depth, time) = chart_far(tube, q, t, window, guess, self.to - self.from);
        Some((depth - tube.minor, time, q))
    }

    /// The chart lattice's stretch fractions a in [0, 1]: 48 equal cells, each
    /// split evenly until it spans at most half an engine station step in t at
    /// every ψ of the box (the stretch widens its cells away from the valley
    /// line, so a grown box's far part would otherwise be marched coarser than
    /// the engine's lattice).
    fn nodes(&self) -> Vec<f64> {
        let mut nodes = vec![0.0];
        for i in 0..BAND_CELLS_P {
            let (a, b) = (i as f64 / BAND_CELLS_P as f64, (i + 1) as f64 / BAND_CELLS_P as f64);
            let worst = (0..=32).map(|j| self.box_psi[0] + (self.box_psi[1] - self.box_psi[0]) * j as f64 / 32.0).map(|q| (self.time(true, b, q) - self.time(true, a, q)).abs()).fold(0.0f64, f64::max);
            let parts = (worst / (0.5 * self.cell)).ceil().max(1.0) as usize;
            for k in 1..=parts {
                nodes.push(a + (b - a) * k as f64 / parts as f64);
            }
        }
        nodes
    }

    /// The trim inside both boxes: marched on a chart lattice (48 cells in p,
    /// split to half an engine step in t, by 8 per ψ cell; a saddle split by its middle's sign), each crossing
    /// solved by bisection on the local read from its covered end, each chord
    /// densified by one halving (midpoints brought back onto g = 0 along the
    /// chord's normal). Runs end on the box's sides (`join` pairs them within
    /// their box); curves wholly inside are `closed`.
    pub fn rim(&self, tube: &Tube, window: f64) -> Result<Rim, String> {
        let _stage = brep_geometry::profile::Stage::open("tube.trim.rim");
        let singular = || "K is singular in a band".to_string();
        let nq = BAND_CELLS_PER_PSI * (((self.box_psi[1] - self.box_psi[0]) / (TAU / 64.0)).round().max(1.0) as usize);
        let [psi0, psi1] = self.box_psi;
        let nodes = self.nodes();
        let np = nodes.len() - 1;
        let chart = TubeChart::Band(self.clone());
        let mut rim = Rim { crossings: Vec::new(), runs: Vec::new(), join: Vec::new(), closed: Vec::new(), edges: Vec::new(), pieces: Vec::new(), vertices: Vec::new() };
        for plus in [true, false] {
            // the chart nodes along p: the stretch fraction a on B+, 1 − a on B−
            let ps: Vec<f64> = if plus { nodes.clone() } else { nodes.iter().rev().map(|a| 1.0 - a).collect() };
            let node = |i: usize, j: usize| (ps[i], psi0 + (psi1 - psi0) * j as f64 / nq as f64);
            let mut values = vec![vec![(0.0f64, 0.0f64); nq + 1]; np + 1];
            for i in 0..=np {
                for j in 0..=nq {
                    let (p, q) = node(i, j);
                    let (g, time, _) = self.g(tube, plus, p, q, window, None).ok_or_else(singular)?;
                    values[i][j] = (if g == 0.0 { f64::MIN_POSITIVE } else { g }, time);
                }
            }
            let covered = |i: usize, j: usize| values[i][j].0 < 0.0;
            // An edge: (i, j, 0) along p to (i + 1, j), (i, j, 1) along ψ to (i, j + 1).
            type Key = (usize, usize, u8);
            let mut points: std::collections::HashMap<Key, (f64, f64, f64, Vec3)> = std::collections::HashMap::new();
            let mut solve = |key: Key| -> Result<(f64, f64, f64, Vec3), String> {
                if let Some(found) = points.get(&key) {
                    return Ok(*found);
                }
                let (i, j, along) = key;
                let (a, b) = if along == 0 { ((i, j), (i + 1, j)) } else { ((i, j), (i, j + 1)) };
                let (pa, pb) = (node(a.0, a.1), node(b.0, b.1));
                let sign0 = covered(a.0, a.1);
                let guess = if sign0 { values[a.0][a.1].1 } else { values[b.0][b.1].1 };
                let (mut lo, mut hi) = (0.0f64, 1.0f64);
                let at = |f: f64| (pa.0 + (pb.0 - pa.0) * f, pa.1 + (pb.1 - pa.1) * f);
                for _ in 0..40 {
                    let mid = 0.5 * (lo + hi);
                    let (x, y) = at(mid);
                    if (self.g(tube, plus, x, y, window, Some(guess)).ok_or_else(singular)?.0 < 0.0) == sign0 {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                let (x, y) = at(0.5 * (lo + hi));
                let (_, time, point) = self.g(tube, plus, x, y, window, Some(guess)).ok_or_else(singular)?;
                let found = (x, y, time, point);
                points.insert(key, found);
                Ok(found)
            };
            let mut links: std::collections::HashMap<Key, Vec<Key>> = std::collections::HashMap::new();
            for i in 0..np {
                for j in 0..nq {
                    let corners = [covered(i, j), covered(i + 1, j), covered(i + 1, j + 1), covered(i, j + 1)];
                    let keys: [Key; 4] = [(i, j, 0), (i + 1, j, 1), (i, j + 1, 0), (i, j, 1)];
                    let cut = [corners[0] != corners[1], corners[1] != corners[2], corners[3] != corners[2], corners[0] != corners[3]];
                    let cuts: Vec<usize> = (0..4).filter(|&e| cut[e]).collect();
                    let mut link = |a: usize, b: usize| {
                        links.entry(keys[a]).or_default().push(keys[b]);
                        links.entry(keys[b]).or_default().push(keys[a]);
                    };
                    match cuts.as_slice() {
                        [] => {}
                        [a, b] => link(*a, *b),
                        _ => {
                            // A saddle: the middle's sign says which corners join.
                            let (p, q) = (0.5 * (ps[i] + ps[i + 1]), node(i, j).1 + 0.5 * (psi1 - psi0) / nq as f64);
                            let middle = self.g(tube, plus, p, q, window, None).ok_or_else(singular)?.0 < 0.0;
                            if middle == corners[0] {
                                link(0, 1);
                                link(2, 3);
                            } else {
                                link(0, 3);
                                link(1, 2);
                            }
                        }
                    }
                }
            }
            let boundary = |k: &Key| match k.2 {
                0 => k.1 == 0 || k.1 == nq,
                _ => k.0 == 0 || k.0 == np,
            };
            let mut keys: Vec<Key> = links.keys().copied().collect();
            keys.sort();
            let mut seen: std::collections::HashSet<Key> = std::collections::HashSet::new();
            // Open chains first (from the boundary), then closed ones.
            let starts: Vec<Key> = keys.iter().copied().filter(boundary).chain(keys.iter().copied().filter(|k| !boundary(k))).collect();
            for start in starts {
                if seen.contains(&start) {
                    continue;
                }
                let open = boundary(&start);
                let mut chain = vec![start];
                seen.insert(start);
                let mut previous = start;
                let mut current = links[&start][0];
                loop {
                    if current == start {
                        break;
                    }
                    if !seen.insert(current) {
                        return Err("a band's trim curve branches".into());
                    }
                    chain.push(current);
                    if boundary(&current) {
                        break;
                    }
                    let next = links[&current].iter().copied().find(|k| *k != previous).ok_or("a band's trim curve ends inside")?;
                    previous = current;
                    current = next;
                }
                let mut path = Vec::with_capacity(chain.len());
                for key in &chain {
                    path.push(solve(*key)?);
                }
                if !open {
                    path.push(path[0]);
                }
                let path = self.densify(tube, plus, path, window, 1)?;
                let mut run = InsideRun { ends: [usize::MAX; 2], chart: Vec::new(), points: Vec::new(), mates: Vec::new() };
                for &(x, y, time, point) in &path {
                    // the mate by the chart where the plain read misses (a mate on
                    // the valley line is ill-conditioned in (σ, ψ))
                    let (sigma, psi) = chart.mate_of(tube, point, time).or_else(|| tube.mate_of(point, time)).ok_or("a band curve's mate is not on K")?;
                    run.chart.push((x, y));
                    run.points.push(point);
                    run.mates.push(TrimPoint { sigma, psi, mate_time: time, point });
                }
                if open {
                    let mut ends = [0usize; 2];
                    for (e, &(x, y, time, point)) in [path[0], *path.last().unwrap()].iter().enumerate() {
                        let (sigma, psi) = self.to_domain(plus, x, y);
                        ends[e] = rim.crossings.len();
                        rim.crossings.push(RimCrossing { plus, at: TrimPoint { sigma, psi, mate_time: time, point }, chart: (x, y), perimeter: self.perimeter_of(plus, x, y) });
                    }
                    run.ends = ends;
                    rim.runs.push(run);
                } else {
                    rim.closed.push((plus, run));
                }
            }
        }
        rim.join = vec![usize::MAX; rim.crossings.len()];
        for run in &rim.runs {
            rim.join[run.ends[0]] = run.ends[1];
            rim.join[run.ends[1]] = run.ends[0];
        }
        Ok(rim)
    }

    /// `levels` halvings of every chord of a chart path, each midpoint brought
    /// back onto g = 0 along the chord's normal (within the chord's length).
    #[allow(clippy::type_complexity)]
    fn densify(&self, tube: &Tube, plus: bool, mut path: Vec<(f64, f64, f64, Vec3)>, window: f64, levels: usize) -> Result<Vec<(f64, f64, f64, Vec3)>, String> {
        let span = self.box_psi[1] - self.box_psi[0];
        for _ in 0..levels {
            let mut out = Vec::with_capacity(2 * path.len());
            for w in path.windows(2) {
                let (a, b) = (w[0], w[1]);
                out.push(a);
                // metric: p and ψ / span
                let (dx, dy) = (b.0 - a.0, (b.1 - a.1) / span);
                let length = dx.hypot(dy);
                if !(length > 0.0) {
                    continue;
                }
                let (nx, ny) = (-dy / length, dx / length);
                let m = (0.5 * (a.0 + b.0), 0.5 * (a.1 + b.1));
                let at = |l: f64| ((m.0 + l * nx).clamp(0.0, 1.0), m.1 + l * ny * span);
                let guess = a.2;
                let read = |l: f64| -> Result<bool, String> {
                    let (x, y) = at(l);
                    Ok(self.g(tube, plus, x, y, window, Some(guess)).ok_or("K is singular in a band")?.0 < 0.0)
                };
                let (mut lo, mut hi) = (-length, length);
                let slo = read(lo)?;
                if slo == read(hi)? {
                    return Err(format!("a band curve's midpoint has no crossing near (p {:.6}, ψ {:.6})", m.0, m.1));
                }
                for _ in 0..36 {
                    let mid = 0.5 * (lo + hi);
                    if read(mid)? == slo {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                let (x, y) = at(0.5 * (lo + hi));
                let (_, time, point) = self.g(tube, plus, x, y, window, Some(guess)).ok_or("K is singular in a band")?;
                out.push((x, y, time, point));
            }
            out.push(*path.last().unwrap());
            path = out;
        }
        Ok(path)
    }

    /// The kept part of each box as faces over its chart (p, ψ), one surface
    /// per box fitted over the whole box: outer loops of runs and kept box-side
    /// pieces (cut at corners), closed curves as outer loops or holes by their
    /// turn.
    pub fn faces(&self, tube: &Tube, rim: &Rim, window: f64, fit: f64) -> Result<Vec<ChartFace>, String> {
        let mut faces = Vec::new();
        for plus in [true, false] {
            let surface = fit_grid(&|p, psi| self.point(tube, plus, p, psi), [0.0, 1.0], self.box_psi, fit)?;
            let kept_at = |q: f64| -> Result<bool, String> {
                let (p, psi) = self.perimeter_chart(plus, q);
                Ok(self.g(tube, plus, p, psi, window, None).ok_or("K is singular on a band's side")?.0 >= 0.0)
            };
            let side_piece = |q0: f64, q1: f64, e0: ChartEnd, e1: ChartEnd| -> Result<ChartSide, String> {
                let count = 24;
                let mut pcurve = Vec::with_capacity(count + 1);
                let mut points = Vec::with_capacity(count + 1);
                for i in 0..=count {
                    let q = q0 + (q1 - q0) * i as f64 / count as f64;
                    let c = self.perimeter_chart(plus, q);
                    pcurve.push(c);
                    points.push(self.point(tube, plus, c.0, c.1).ok_or("K is singular on a band's side")?);
                }
                Ok(ChartSide { run: None, edge: None, ends: [e0, e1], pcurve, points })
            };
            // Box-side pieces from perimeter q0 forward to q1, cut at the corners.
            let rim_sides = |q0: f64, q1: f64, e0: ChartEnd, e1: ChartEnd| -> Result<Vec<ChartSide>, String> {
                let mut stops = vec![(q0, e0)];
                let mut k = q0.floor() + 1.0;
                while k < q1 - 1e-12 {
                    stops.push((k, ChartEnd::Corner { plus, corner: (k as i64).rem_euclid(4) as usize }));
                    k += 1.0;
                }
                stops.push((q1, e1));
                stops.windows(2).map(|w| side_piece(w[0].0, w[1].0, w[0].1, w[1].1)).collect()
            };
            let mine: Vec<usize> = (0..rim.crossings.len()).filter(|&k| rim.crossings[k].plus == plus).collect();
            let mut outers: Vec<Vec<ChartSide>> = Vec::new();
            if mine.is_empty() {
                if kept_at(0.5)? {
                    let mut sides = Vec::new();
                    for k in 0..4 {
                        let (e0, e1) = (ChartEnd::Corner { plus, corner: k }, ChartEnd::Corner { plus, corner: (k + 1) % 4 });
                        sides.push(side_piece(k as f64, (k + 1) as f64, e0, e1)?);
                    }
                    if !plus {
                        reverse_loop(&mut sides);
                    }
                    outers.push(sides);
                }
            } else {
                // Each crossing's kept piece runs forward (perimeter rising) to the next crossing.
                let mut order = mine.clone();
                order.sort_by(|&a, &b| rim.crossings[a].perimeter.total_cmp(&rim.crossings[b].perimeter));
                let m = order.len();
                let mut next_kept = std::collections::HashMap::new();
                let mut prev_kept = std::collections::HashMap::new();
                for w in 0..m {
                    let (a, b) = (order[w], order[(w + 1) % m]);
                    let (qa, mut qb) = (rim.crossings[a].perimeter, rim.crossings[b].perimeter);
                    if qb <= qa {
                        qb += 4.0;
                    }
                    if kept_at(0.5 * (qa + qb))? {
                        next_kept.insert(a, (b, qa, qb));
                        prev_kept.insert(b, a);
                    }
                }
                // A loop: a kept piece forward from a crossing, then the run from where it ends.
                let mut used = std::collections::HashSet::new();
                for &start in &order {
                    if used.contains(&start) || !next_kept.contains_key(&start) {
                        continue;
                    }
                    let mut sides = Vec::new();
                    let mut c = start;
                    for _ in 0..=m {
                        if !used.insert(c) {
                            break;
                        }
                        let &(b, qa, qb) = next_kept.get(&c).ok_or("a band's kept piece has no next")?;
                        sides.extend(rim_sides(qa, qb, ChartEnd::Crossing(c), ChartEnd::Crossing(b))?);
                        let r = rim.runs.iter().position(|r| r.ends.contains(&b)).ok_or("a band crossing has no run")?;
                        let run = &rim.runs[r];
                        let with = run.ends[0] == b;
                        let (mut pcurve, mut points) = (run.chart.clone(), run.points.clone());
                        if !with {
                            pcurve.reverse();
                            points.reverse();
                        }
                        let end = rim.join[b];
                        sides.push(ChartSide { run: Some((r, with)), edge: None, ends: [ChartEnd::Crossing(b), ChartEnd::Crossing(end)], pcurve, points });
                        c = end;
                    }
                    if c != start {
                        return Err("a band's face loop does not close".into());
                    }
                    // Forward on the perimeter is counter-clockwise in (p, ψ) on B+
                    // and clockwise on B− (p = 1 − a there): kept on the left after.
                    if !plus {
                        reverse_loop(&mut sides);
                    }
                    outers.push(sides);
                }
            }
            // Closed curves: kept side on the left, an outer loop if it turns counter-clockwise.
            let mut holes: Vec<Vec<ChartSide>> = Vec::new();
            for (k, (on, run)) in rim.closed.iter().enumerate() {
                if run.chart.len() < 4 || *on != plus {
                    continue;
                }
                let (mut pcurve, mut points) = (run.chart.clone(), run.points.clone());
                let m = pcurve.len() / 2;
                let (a, b) = (pcurve[m - 1], pcurve[m + 1]);
                let span = self.box_psi[1] - self.box_psi[0];
                let (dx, dy) = (b.0 - a.0, (b.1 - a.1) / span);
                let length = dx.hypot(dy);
                let left = (pcurve[m].0 - 0.01 * dy / length, pcurve[m].1 + 0.01 * dx / length * span);
                let kept_left = self.g(tube, plus, left.0, left.1, window, None).ok_or("K is singular in a band")?.0 >= 0.0;
                if !kept_left {
                    pcurve.reverse();
                    points.reverse();
                }
                let side = ChartSide { run: Some((k, kept_left)), edge: None, ends: [ChartEnd::Closed(k), ChartEnd::Closed(k)], pcurve, points };
                if signed_area(&side.pcurve) > 0.0 {
                    outers.push(vec![side]);
                } else {
                    holes.push(vec![side]);
                }
            }
            let mut built: Vec<ChartFace> = outers.into_iter().map(|sides| ChartFace { surface: surface.clone(), sides, holes: Vec::new() }).collect();
            for hole in holes {
                let probe = hole[0].pcurve[0];
                let owner = built.iter_mut().filter(|f| inside_polygon(&f.sides.iter().flat_map(|s| s.pcurve.iter().copied()).collect::<Vec<_>>(), probe)).min_by(|a, b| {
                    let area = |f: &ChartFace| signed_area(&f.sides.iter().flat_map(|s| s.pcurve.iter().copied()).collect::<Vec<_>>());
                    area(a).total_cmp(&area(b))
                });
                owner.ok_or("a band's hole lies in no face")?.holes.push(hole);
            }
            faces.extend(built);
        }
        Ok(faces)
    }
}

/// A closed curve's points (its last its first) started at index `at`.
fn rotate_closed<T: Clone>(v: &mut Vec<T>, at: usize) {
    let n = v.len();
    let mut out = Vec::with_capacity(n);
    out.extend_from_slice(&v[at..n - 1]);
    out.extend_from_slice(&v[..=at]);
    *v = out;
}

/// A loop of sides run the other way.
fn reverse_loop(sides: &mut [ChartSide]) {
    sides.reverse();
    for side in sides.iter_mut() {
        side.pcurve.reverse();
        side.points.reverse();
        side.ends.swap(0, 1);
        if let Some((r, with)) = side.run {
            side.run = Some((r, !with));
        }
    }
}

/// Run sides cut into the rim's edges (pieces in the side's own order; a side
/// against its run takes them backward).
fn split_sides(rim: &Rim, sides: Vec<ChartSide>) -> Result<Vec<ChartSide>, String> {
    let mut out = Vec::new();
    for side in sides {
        let Some((r, with)) = side.run else {
            out.push(side);
            continue;
        };
        let curve = match side.ends[0] {
            ChartEnd::Closed(k) => rim.runs.len() + k,
            _ => r,
        };
        let pieces = rim.pieces.get(curve).ok_or("a run side with no pieces")?;
        let n = side.pcurve.len();
        let mut parts = Vec::new();
        for piece in pieces {
            let (k0, k1) = piece.range;
            if k1 >= n {
                return Err("a piece past its side's points".into());
            }
            let (a, b) = if with { (k0, k1) } else { (n - 1 - k1, n - 1 - k0) };
            let mut ends = piece.ends;
            if !with {
                ends.swap(0, 1);
            }
            parts.push((a, ChartSide { run: side.run, edge: Some((piece.edge, piece.same == with)), ends, pcurve: side.pcurve[a..=b].to_vec(), points: side.points[a..=b].to_vec() }));
        }
        parts.sort_by_key(|p| p.0);
        out.extend(parts.into_iter().map(|p| p.1));
    }
    Ok(out)
}

/// Twice the signed area of a closed polygon (counter-clockwise positive).
fn signed_area(polygon: &[(f64, f64)]) -> f64 {
    (0..polygon.len()).map(|k| {
        let (a, b) = (polygon[k], polygon[(k + 1) % polygon.len()]);
        a.0 * b.1 - b.0 * a.1
    }).sum()
}

/// Whether `point` lies inside the closed polygon (even-odd).
fn inside_polygon(polygon: &[(f64, f64)], point: (f64, f64)) -> bool {
    let mut inside = false;
    let n = polygon.len();
    for k in 0..n {
        let (a, b) = (polygon[k], polygon[(k + 1) % n]);
        if (a.1 > point.1) != (b.1 > point.1) && point.0 < a.0 + (point.1 - a.1) * (b.0 - a.0) / (b.1 - a.1) {
            inside = !inside;
        }
    }
    inside
}

/// A chart of K where its (σ, ψ) chart fails, as the trim engine uses it:
/// boxes to cut and skip, the trim's crossings and runs inside, and faces.
#[derive(Clone, Debug)]
pub enum TubeChart {
    Pinch(Pinch),
    Band(Band),
}

impl TubeChart {
    pub fn boxes(&self) -> [([f64; 2], [f64; 2]); 2] {
        match self {
            TubeChart::Pinch(p) => p.boxes(),
            TubeChart::Band(b) => b.boxes(),
        }
    }

    /// σ bounds and ψ bounds (ψ in [0, 2π)) to cut the patch grid at.
    pub fn cuts(&self) -> (Vec<f64>, Vec<f64>) {
        let [(a, p), (b, _)] = self.boxes();
        (vec![a[0], a[1], b[0], b[1]], vec![p[0].rem_euclid(TAU), p[1].rem_euclid(TAU)])
    }

    /// Whether (σ, ψ) lies strictly inside either box.
    pub fn holds(&self, sigma: f64, psi: f64) -> bool {
        let [(a, p), (b, _)] = self.boxes();
        let middle = 0.5 * (p[0] + p[1]);
        let psi = psi + ((middle - psi) / TAU).round() * TAU;
        let inner = |r: [f64; 2], v: f64| v > r[0] && v < r[1];
        let sigma = sigma.rem_euclid(4.0);
        inner(p, psi) && (inner(a, sigma) || inner(b, sigma))
    }

    /// The (σ, ψ) of a box corner (k = 0..3: (t0, ψ0), (t1, ψ0), (t1, ψ1), (t0, ψ1)).
    pub fn corner(&self, plus: bool, corner: usize) -> (f64, f64) {
        match self {
            TubeChart::Pinch(p) => p.corner(plus, corner),
            TubeChart::Band(b) => {
                let a = if corner == 1 || corner == 2 { 1.0 } else { 0.0 };
                let psi = if corner >= 2 { b.box_psi[1] } else { b.box_psi[0] };
                b.to_domain(plus, if plus { a } else { 1.0 - a }, psi)
            }
        }
    }

    /// The trim inside the chart with its edges: crossings, runs and closed
    /// curves as the chart traces them, then cut into pieces and paired
    /// (`pair_twins`).
    pub fn rim(&self, tube: &Tube, window: f64) -> Result<Rim, String> {
        let _stage = brep_geometry::profile::Stage::open("tube.trim.rim");
        let mut rim = match self {
            TubeChart::Pinch(p) => p.rim(tube, window),
            TubeChart::Band(b) => b.rim(tube, window),
        }?;
        self.pair_twins(tube, &mut rim)?;
        Ok(rim)
    }

    /// The chart faces, their run sides cut into the rim's edges.
    pub fn faces(&self, tube: &Tube, rim: &Rim, window: f64, fit: f64) -> Result<Vec<ChartFace>, String> {
        let mut faces = match self {
            TubeChart::Pinch(p) => p.faces(tube, rim, window, fit),
            TubeChart::Band(b) => b.faces(tube, rim, window, fit),
        }?;
        for face in faces.iter_mut() {
            face.sides = split_sides(rim, std::mem::take(&mut face.sides))?;
            for hole in face.holes.iter_mut() {
                *hole = split_sides(rim, std::mem::take(hole))?;
            }
        }
        Ok(faces)
    }

    /// The domain point (σ, ψ) of K at `point` under the pose near `time` (the
    /// other preimage of a trim point whose competitor is `time`), valid inside
    /// the chart's boxes: `Tube::mate_of` where it lands on the point, else the
    /// chart point whose K is `point` by Gauss-Newton in the chart's own
    /// coordinates from the pose at `time` (a pinch's chart is smooth through the
    /// root, where the frame `mate_of` reads is undefined; near it the distance is
    /// so flat in time that a competitor's time is off and its lead test fails).
    /// None where neither lands within 1e-9 of the ring's size or the chart's
    /// point leaves its boxes.
    pub fn mate_of(&self, tube: &Tube, point: Vec3, time: f64) -> Option<(f64, f64)> {
        let size = tube.major + tube.minor;
        let lands = |m: (f64, f64)| tube.k_at(m.0.rem_euclid(4.0), m.1.rem_euclid(TAU)).is_some_and(|k| k.sub(point).length() <= 1e-9 * size);
        if let Some(m) = tube.mate_of(point, time) {
            if lands(m) {
                return Some(m);
            }
        }
        let time = time.clamp(tube.from, tube.to);
        let local = tube.motion.pose(time).invert(point).sub(tube.centre);
        let psi = local.dot(tube.y).atan2(local.dot(tube.x)).rem_euclid(TAU);
        let a = tube.across(time, psi)?;
        let d = point.sub(a.core);
        let theta = d.dot(a.e2).atan2(d.dot(a.e1));
        // Gauss-Newton on |eval(x, y) − point| from a start, central differences.
        let solve = |eval: &dyn Fn(f64, f64) -> Option<Vec3>, start: (f64, f64)| -> Option<(f64, f64)> {
            let (mut x, mut y) = start;
            let h = 1e-7;
            for _ in 0..40 {
                let r = eval(x, y)?.sub(point);
                if r.length() <= 1e-11 * size {
                    break;
                }
                let kx = eval(x + h, y)?.sub(eval(x - h, y)?).scale(0.5 / h);
                let ky = eval(x, y + h)?.sub(eval(x, y - h)?).scale(0.5 / h);
                let (p, q, w) = (kx.dot(kx), kx.dot(ky), ky.dot(ky));
                let (u, v) = (-kx.dot(r), -ky.dot(r));
                let det = p * w - q * q;
                if !(det.abs() > 0.0) {
                    return None;
                }
                let (dx, dy) = ((w * u - q * v) / det, (p * v - q * u) / det);
                if !(dx.is_finite() && dy.is_finite()) {
                    return None;
                }
                x += dx;
                y += dy;
            }
            (eval(x, y)?.sub(point).length() <= 1e-9 * size).then_some((x, y))
        };
        match self {
            TubeChart::Pinch(pinch) => {
                // across = u·ρ·(−sin θ, cos θ)
                let u = (-a.value[0] * theta.sin() + a.value[1] * theta.cos()) / pinch.rho;
                let (u, theta) = solve(&|u, th| pinch.point(tube, u, th), (u, theta))?;
                if !pinch.chart_inside(tube, u, theta)? || u == 0.0 {
                    return None;
                }
                pinch.to_domain(tube, u, theta)
            }
            TubeChart::Band(band) => {
                // the sheet by the side of the circle the point is on
                let normal = tube.frame(time, psi)?.normal;
                let plus = d.dot(normal) >= 0.0;
                let range = tube.to - tube.from;
                let sigma = if plus { (time - tube.from) / range } else { 2.0 + (tube.to - time) / range };
                let (_, p, q) = band.from_domain(sigma, psi)?;
                let (p, q) = solve(&|p, q| band.point(tube, plus, p, q), (p, q))?;
                if !(0.0..=1.0).contains(&p) || q < band.box_psi[0] || q > band.box_psi[1] {
                    return None;
                }
                Some(band.to_domain(plus, p, q))
            }
        }
    }

    /// A domain point's chart point and box (true: B+), if the chart holds it.
    fn local(&self, tube: &Tube, sigma: f64, psi: f64) -> Option<(bool, (f64, f64))> {
        if !self.holds(sigma, psi) {
            return None;
        }
        match self {
            TubeChart::Pinch(p) => p.from_domain(tube, sigma, psi).map(|c| (c.0 > 0.0, c)),
            TubeChart::Band(b) => b.from_domain(sigma, psi).map(|(plus, x, y)| (plus, (x, y))),
        }
    }

    /// A gap between two chart points of one box, in about lattice cells.
    fn gap(&self, a: (f64, f64), b: (f64, f64)) -> f64 {
        match self {
            TubeChart::Pinch(_) => (a.0 - b.0).hypot(wrap(a.1 - b.1) / std::f64::consts::PI) * 32.0,
            TubeChart::Band(band) => ((a.0 - b.0) * BAND_CELLS_P as f64).hypot((a.1 - b.1) / (band.box_psi[1] - band.box_psi[0]) * 64.0),
        }
    }

    /// The fixed point of the fold a curve zips shut at a cusp near point
    /// `near`: where the curve's two branches (each the other's mates) meet, a
    /// point of the sheet's fold line (r·κ = 1), which the curve touches there.
    /// The curve's own points stop short of it on either side (the far read
    /// has no second pose at the fixed point, and the mates read next to it
    /// collapse onto their own points), so a cut at one of them leaves a
    /// hairpin in space on one piece (8e-5 on the crossed reverse band, on
    /// either piece by the last bits of libm). Read as the middle of the
    /// closest point and mate that are distinct (off the fixed point along the
    /// curve by the pair's asymmetry, second order in their gap, and in space
    /// by its square), brought onto the fold line across the curve (secant on
    /// r·κ − 1, first order there). Returns the curve point nearest it, its
    /// chart point and its trim point (its own mate); `None` where no pair
    /// about `near` is distinct or the middle is not next to a fold.
    fn fold_point(&self, tube: &Tube, curve: &InsideRun, fixed: Option<bool>, closed: bool, near: usize) -> Option<(usize, (f64, f64), TrimPoint)> {
        let n = curve.chart.len();
        let range = tube.to - tube.from;
        let index = |j: i64| -> Option<usize> {
            if closed {
                Some(j.rem_euclid(n as i64 - 1) as usize)
            } else {
                (0..n as i64).contains(&j).then_some(j as usize)
            }
        };
        // a curve point's sheet and domain point
        let own = |k: usize| -> Option<(bool, (f64, f64))> {
            let c = curve.chart[k];
            match self {
                TubeChart::Band(band) => fixed.map(|plus| (plus, band.to_domain(plus, c.0, c.1))),
                TubeChart::Pinch(pinch) => pinch.to_domain(tube, c.0, c.1).map(|d| (c.0 > 0.0, d)),
            }
        };
        // domain steps in radians of the motion and of ψ
        let step = |a: (f64, f64), b: (f64, f64)| ((b.0 - a.0) * range, (b.1 - a.1) - ((b.1 - a.1) / TAU).round() * TAU);
        let length = |d: (f64, f64)| d.0.hypot(d.1);
        let mut best: Option<(f64, usize)> = None;
        for j in -8i64..=8 {
            let Some(k) = index(near as i64 + j) else { continue };
            let Some((plus, o)) = own(k) else { continue };
            let mate = curve.mates[k];
            if (mate.sigma < 1.0) != plus || self.local(tube, mate.sigma, mate.psi).is_none() {
                continue;
            }
            let gap = length(step(o, (mate.sigma, mate.psi)));
            // the curve's spacing here: a mate nearer than a tenth of it has collapsed onto its point
            let spacing = [-1i64, 1].iter().filter_map(|&d| index(near as i64 + j + d).and_then(own).map(|(_, q)| length(step(o, q)))).fold(f64::INFINITY, f64::min);
            if !(gap >= 0.1 * spacing) || !spacing.is_finite() {
                continue;
            }
            if best.map_or(true, |b| gap < b.0) {
                best = Some((gap, k));
            }
        }
        let (gap, k) = best?;
        let (plus, o) = own(k)?;
        let mate = curve.mates[k];
        let to_mate = step(o, (mate.sigma, mate.psi));
        let middle = (o.0 + 0.5 * to_mate.0 / range, o.1 + 0.5 * to_mate.1);
        let sheet = if plus { 1.0 } else { -1.0 };
        let time = |sigma: f64| if plus { tube.from + range * sigma } else { tube.to - range * (sigma - 2.0) };
        // across the curve (the pair's chord runs along it)
        let across = (-to_mate.1 / gap, to_mate.0 / gap);
        let at = |x: f64| (middle.0 + x * across.0 / range, middle.1 + x * across.1);
        let fold = |x: f64| {
            let d = at(x);
            tube.fold_ratio_signed(time(d.0), d.1, sheet) - 1.0
        };
        let f0 = fold(0.0);
        if !(f0.abs() < 0.01) {
            return None;
        }
        let (mut x0, mut y0, mut x1) = (0.0, f0, 0.02 * gap);
        let mut x = 0.0;
        for _ in 0..12 {
            let y1 = fold(x1);
            if !y1.is_finite() || y1 == y0 {
                break;
            }
            let next = x1 - y1 * (x1 - x0) / (y1 - y0);
            if !(next.abs() <= gap) {
                break;
            }
            x = next;
            if (next - x1).abs() <= 1e-9 * gap {
                break;
            }
            (x0, y0, x1) = (x1, y1, next);
        }
        let (sigma, psi) = at(x);
        let psi = psi.rem_euclid(TAU);
        let (_, chart) = self.local(tube, sigma, psi)?;
        let point = tube.k_at(sigma, psi)?;
        let mut nearest: Option<(f64, usize)> = None;
        for j in -8i64..=8 {
            let Some(k) = index(near as i64 + j) else { continue };
            let Some((_, o)) = own(k) else { continue };
            let d = length(step(o, (sigma, psi)));
            if nearest.map_or(true, |b| d < b.0) {
                nearest = Some((d, k));
            }
        }
        Some((nearest?.1, chart, TrimPoint { sigma, psi, mate_time: tube.own_time(sigma), point }))
    }

    /// Cut each curve where its mates enter or leave the chart (at the
    /// crossing whose point it passes: the mate there is that crossing) and at
    /// a cusp (where its mate, a point of its own curve inside the chart,
    /// meets it), then make an edge of each piece: paired with its twin piece
    /// where its mates lie in the chart, else with the mate polyline outside.
    fn pair_twins(&self, tube: &Tube, rim: &mut Rim) -> Result<(), String> {
        // Each curve's points' boxes (a pinch run changes box at u = 0).
        let box_of = |curve: &InsideRun, k: usize, fixed: Option<bool>| -> bool { fixed.unwrap_or(curve.chart[k].0 > 0.0) };
        let mut curves: Vec<(InsideRun, Option<bool>, bool)> = Vec::new();
        for run in &rim.runs {
            let fixed = match self { TubeChart::Band(_) => Some(rim.crossings[run.ends[0]].plus), TubeChart::Pinch(_) => None };
            curves.push((run.clone(), fixed, false));
        }
        for (plus, run) in &rim.closed {
            curves.push((run.clone(), Some(*plus), true));
        }
        // Mates' chart points (None outside the chart).
        let tube_holds: Vec<Vec<Option<(bool, (f64, f64))>>> = curves.iter().map(|(c, _, _)| c.mates.iter().map(|m| self.local(tube, m.sigma, m.psi)).collect()).collect();
        let mut cut_at: Vec<Vec<(usize, ChartEnd)>> = vec![Vec::new(); curves.len()];
        // A mate's twin: the point of a chart curve (same box) nearest its chart
        // point, as (curve, fractional index) projected onto the curve's chords
        // in the gap's metric.
        let nearest = |target: (bool, (f64, f64)), curves: &[(InsideRun, Option<bool>, bool)]| -> Option<(usize, f64, f64)> {
            let mut best: Option<(usize, f64, f64)> = None;
            for (ci, (c, fixed, _)) in curves.iter().enumerate() {
                for k in 0..c.chart.len().saturating_sub(1) {
                    if box_of(c, k, *fixed) != target.0 || box_of(c, k + 1, *fixed) != target.0 {
                        continue;
                    }
                    // projection by the gap along the chord: least of the gap at fractions, golden refined
                    let at = |f: f64| {
                        let (a, b) = (c.chart[k], c.chart[k + 1]);
                        let b1 = match self { TubeChart::Pinch(_) => b.1 + ((a.1 - b.1) / TAU).round() * TAU, TubeChart::Band(_) => b.1 };
                        (a.0 + (b.0 - a.0) * f, a.1 + (b1 - a.1) * f)
                    };
                    let (mut lo, mut hi) = (0.0f64, 1.0f64);
                    let ratio = 0.5 * (5f64.sqrt() - 1.0);
                    for _ in 0..40 {
                        let (x, y) = (hi - ratio * (hi - lo), lo + ratio * (hi - lo));
                        if self.gap(at(x), target.1) < self.gap(at(y), target.1) {
                            hi = y;
                        } else {
                            lo = x;
                        }
                    }
                    let f = 0.5 * (lo + hi);
                    let d = self.gap(at(f), target.1);
                    if best.map_or(true, |b| d < b.2) {
                        best = Some((ci, k as f64 + f, d));
                    }
                }
            }
            best
        };
        let twins_of = |curves: &[(InsideRun, Option<bool>, bool)], tube_holds: &[Vec<Option<(bool, (f64, f64))>>]| -> Result<Vec<Vec<Option<(usize, f64)>>>, String> {
            let mut twin_of = Vec::new();
            for (ci, (c, _, _)) in curves.iter().enumerate() {
                let mut twins = vec![None; c.chart.len()];
                for k in 0..c.chart.len() {
                    if let Some(target) = tube_holds[ci][k] {
                        let (cj, kj, d) = nearest(target, curves).ok_or("a chart curve's mate has no twin point")?;
                        if d > 2.0 {
                            return Err(format!("a chart curve's mate lies {d:.2} cells from every chart curve"));
                        }
                        twins[k] = Some((cj, kj));
                    }
                }
                twin_of.push(twins);
            }
            Ok(twin_of)
        };
        // A closed curve's twin index, wrapped about its own (its last point
        // is its first): the offset changes sign at a cusp through 0, and
        // through half the curve where the wrap turns, which is no cusp.
        let offset = twin_offset;
        let cusp = |closed: bool, n: usize, d0: f64, d1: f64| (d0 > 0.0) != (d1 > 0.0) && (!closed || (d0.abs() < 0.25 * (n - 1) as f64 && d1.abs() < 0.25 * (n - 1) as f64));
        let mut twin_of = twins_of(&curves, &tube_holds)?;
        // A closed curve whose mates lie on it (a lens zipped shut: an
        // involution of the loop, two cusps) starts at a cusp, so no piece
        // runs across its first point.
        let mut rotated = false;
        for ci in rim.runs.len()..curves.len() {
            let n = curves[ci].0.chart.len();
            if twin_of[ci].iter().all(|t| t.is_none()) {
                continue;
            }
            let at = (0..n - 1).find(|&k| match (twin_of[ci][k], twin_of[ci][k + 1]) {
                (Some((a, ka)), Some((b, kb))) => a == ci && b == ci && cusp(true, n, offset(true, n, k, ka), offset(true, n, k + 1, kb)),
                _ => false,
            });
            let Some(at) = at else { return Err("a closed chart curve with its mate in the chart has no cusp".into()) };
            // the curve point nearest the fold's fixed point
            let at = self.fold_point(tube, &curves[ci].0, curves[ci].1, true, at).map_or(at, |f| f.0 % (n - 1));
            if at == 0 {
                continue;
            }
            let curve = &mut curves[ci].0;
            rotate_closed(&mut curve.chart, at);
            rotate_closed(&mut curve.points, at);
            rotate_closed(&mut curve.mates, at);
            let target = &mut rim.closed[ci - rim.runs.len()].1;
            *target = curve.clone();
            rotated = true;
        }
        let tube_holds = if rotated { curves.iter().map(|(c, _, _)| c.mates.iter().map(|m| self.local(tube, m.sigma, m.psi)).collect()).collect() } else { tube_holds };
        if rotated {
            twin_of = twins_of(&curves, &tube_holds)?;
        }
        let mut snaps: Vec<(usize, usize, usize)> = Vec::new();
        let mut folds: Vec<(usize, usize, (f64, f64), TrimPoint)> = Vec::new();
        // Cuts: a flip of inside/outside, at the crossing nearest in 3D; a cusp where the twin index passes the point's own.
        for (ci, (c, _, closed)) in curves.iter().enumerate() {
            let n = c.chart.len();
            for k in 0..n.saturating_sub(1) {
                let (a, b) = (twin_of[ci][k].is_some(), twin_of[ci][k + 1].is_some());
                if a != b {
                    let (i, _) = rim.crossings.iter().enumerate().map(|(i, x)| (i, x.at.point.sub(c.points[k]).length().min(x.at.point.sub(c.points[k + 1]).length()))).min_by(|x, y| x.1.total_cmp(&y.1)).ok_or("no crossing for a mate's entry")?;
                    let at = if rim.crossings[i].at.point.sub(c.points[k]).length() <= rim.crossings[i].at.point.sub(c.points[k + 1]).length() { k } else { k + 1 };
                    if at != 0 && at != n - 1 {
                        cut_at[ci].push((at, ChartEnd::Crossing(i)));
                        snaps.push((ci, at, i));
                    }
                }
                if let (Some((cj, kj)), Some((cj2, kj2))) = (twin_of[ci][k], twin_of[ci][k + 1]) {
                    let (d0, d1) = (offset(*closed, n, k, kj), offset(*closed, n, k + 1, kj2));
                    if cj == ci && cj2 == ci && cusp(*closed, n, d0, d1) {
                        let at = if d0.abs() <= d1.abs() { k } else { k + 1 };
                        let v = rim.vertices.len();
                        rim.vertices.push(c.points[at]);
                        cut_at[ci].push((at, ChartEnd::Vertex(v)));
                    }
                }
            }
            if *closed && !cut_at[ci].is_empty() {
                // the curve starts at a cusp (rotated so): cut there, once
                cut_at[ci].retain(|x| x.0 != 0 && x.0 != n - 1);
                let v = rim.vertices.len();
                rim.vertices.push(c.points[0]);
                cut_at[ci].push((0, ChartEnd::Vertex(v)));
            }
            cut_at[ci].sort_by_key(|x| x.0);
            cut_at[ci].dedup_by_key(|x| x.0);
            cut_at[ci] = merge_cusp_cuts(&cut_at[ci], &twin_of[ci], ci, *closed);
            // A cusp's vertex is the fold's fixed point, in place of the curve
            // point nearest it (a closed curve's first point stays its first).
            for i in 0..cut_at[ci].len() {
                let (at, end) = cut_at[ci][i];
                let ChartEnd::Vertex(v) = end else { continue };
                rim.vertices[v] = c.points[at];
                let Some((nearest, chart, fold)) = self.fold_point(tube, c, curves[ci].1, *closed, at) else { continue };
                let first = *closed && at == 0;
                let lo = if i == 0 { 0 } else { cut_at[ci][i - 1].0 };
                let hi = cut_at[ci].get(i + 1).map_or(n - 1, |x| x.0);
                let at = if first {
                    0
                } else if lo < nearest && nearest < hi {
                    nearest
                } else {
                    continue;
                };
                cut_at[ci][i].0 = at;
                rim.vertices[v] = fold.point;
                folds.push((ci, at, chart, fold));
                if first {
                    folds.push((ci, n - 1, chart, fold));
                }
            }
        }
        for &(ci, at, chart, fold) in &folds {
            let curve = &mut curves[ci].0;
            curve.chart[at] = chart;
            curve.points[at] = fold.point;
            curve.mates[at] = fold;
            let target = if ci < rim.runs.len() { &mut rim.runs[ci] } else { &mut rim.closed[ci - rim.runs.len()].1 };
            target.chart[at] = chart;
            target.points[at] = fold.point;
            target.mates[at] = fold;
        }
        // A cut at a crossing is that crossing's point exactly: on this curve it
        // is the crossing's other preimage, whose own mate is the crossing.
        for &(ci, at, i) in &snaps {
            let x = rim.crossings[i];
            let (sigma, psi) = tube.mate_of(x.at.point, x.at.mate_time).ok_or("a crossing's other preimage is not on K")?;
            let (_, chart) = self.local(tube, sigma, psi).ok_or("a crossing's other preimage lies outside its chart")?;
            let mate = TrimPoint { sigma: x.at.sigma, psi: x.at.psi, mate_time: tube.own_time(x.at.sigma), point: x.at.point };
            let curve = &mut curves[ci].0;
            curve.chart[at] = chart;
            curve.points[at] = x.at.point;
            curve.mates[at] = mate;
            let target = if ci < rim.runs.len() { &mut rim.runs[ci] } else { &mut rim.closed[ci - rim.runs.len()].1 };
            target.chart[at] = chart;
            target.points[at] = x.at.point;
            target.mates[at] = mate;
        }
        // Pieces.
        let mut pieces: Vec<Vec<Piece>> = Vec::new();
        for (ci, (c, _, closed)) in curves.iter().enumerate() {
            let n = c.chart.len();
            let (first, last) = if *closed {
                (ChartEnd::Closed(ci - rim.runs.len()), ChartEnd::Closed(ci - rim.runs.len()))
            } else {
                (ChartEnd::Crossing(c.ends[0]), ChartEnd::Crossing(c.ends[1]))
            };
            let mut stops = Vec::new();
            if *closed && !cut_at[ci].is_empty() {
                // a closed curve's pieces run from its first cut round to it again
                stops.extend(cut_at[ci].iter().copied());
                stops.push((n - 1, cut_at[ci][0].1));
            } else {
                stops.push((0usize, first));
                stops.extend(cut_at[ci].iter().copied());
                stops.push((n - 1, last));
            }
            pieces.push(stops.windows(2).map(|w| Piece { range: (w[0].0, w[1].0), edge: usize::MAX, same: true, ends: [w[0].1, w[1].1] }).collect());
        }
        // Edges: outside pieces alone, inside pieces with their twins.
        let mut edges: Vec<ChartEdge> = Vec::new();
        for ci in 0..curves.len() {
            for pi in 0..pieces[ci].len() {
                if pieces[ci][pi].edge != usize::MAX {
                    continue;
                }
                let piece = pieces[ci][pi];
                let (k0, k1) = piece.range;
                let c = &curves[ci].0;
                let inside = (k0..=k1).filter(|&k| twin_of[ci][k].is_some()).count() > (k1 - k0 + 1) / 2;
                let e = edges.len();
                edges.push(ChartEdge { points: c.points[k0..=k1].to_vec(), outside: (!inside).then(|| c.mates[k0..=k1].to_vec()), ends: piece.ends });
                pieces[ci][pi].edge = e;
                if inside {
                    let m = (k0 + k1) / 2;
                    // the piece's middle, between points where its length is even
                    let (cj, kj) = twin_of[ci][m].ok_or("an inside piece's middle has no twin")?;
                    let kj = if (k1 - k0) % 2 == 1 { 0.5 * (kj + twin_of[ci][m + 1].map_or(kj, |t| t.1)) } else { kj };
                    let pj = pieces[cj].iter().position(|q| q.range.0 as f64 <= kj && kj <= q.range.1 as f64).ok_or("a twin point in no piece")?;
                    if (cj, pj) == (ci, pi) {
                        let n = c.chart.len();
                        let ds: Vec<String> = (0..n).step_by((n / 40).max(1)).map(|k| format!("{k}:{}", twin_of[ci][k].map_or("-".to_string(), |t| format!("{}/{:.1}", t.0, offset(curves[ci].2, n, k, t.1))))).collect();
                        return Err(format!("a chart piece is its own twin: curve {ci} (closed {}) n {n} pieces {:?} offsets {ds:?}", curves[ci].2, pieces[ci].iter().map(|q| q.range).collect::<Vec<_>>()));
                    }
                    if pieces[cj][pj].edge != usize::MAX {
                        let twins: Vec<String> = (k0..=k1).step_by(((k1 - k0) / 12).max(1)).map(|k| format!("{k}->{:?}", twin_of[ci][k].map(|t| (t.0, (t.1 * 100.0).round() / 100.0)))).collect();
                        return Err(format!("a chart piece's twin is paired already: curve {ci} piece {pi} {:?} -> curve {cj} piece {pj} {:?}; pieces {:?}; twins {twins:?}", piece.range, pieces[cj][pj].range, pieces.iter().map(|p| p.iter().map(|q| q.range).collect::<Vec<_>>()).collect::<Vec<_>>()));
                    }
                    let twin = &curves[cj].0;
                    let (q0, q1) = pieces[cj][pj].range;
                    let same = twin.points[q0].sub(c.points[k0]).length() <= twin.points[q1].sub(c.points[k0]).length();
                    pieces[cj][pj].edge = e;
                    pieces[cj][pj].same = same;
                }
            }
        }
        rim.edges = edges;
        rim.pieces = pieces;
        Ok(())
    }
}

/// A biquintic interpolant of `eval` over `su` × `pv`, stations stepped in √2
/// (8 .. 128) along whichever direction misses most until the error at the
/// cells' middles is within `fit`.
pub(crate) fn fit_grid(eval: &dyn Fn(f64, f64) -> Option<Vec3>, su: [f64; 2], pv: [f64; 2], fit: f64) -> Result<NurbsSurface, String> {
    let step = |n: usize| if n % 3 == 0 { n / 3 * 4 } else { n / 2 * 3 };
    let singular = || "a chart point is undefined".to_string();
    let (mut nu, mut nv) = (8usize, 8usize);
    loop {
        let us: Vec<f64> = (0..=nu).map(|i| su[0] + (su[1] - su[0]) * i as f64 / nu as f64).collect();
        let vs: Vec<f64> = (0..=nv).map(|j| pv[0] + (pv[1] - pv[0]) * j as f64 / nv as f64).collect();
        let mut grid = Vec::with_capacity(us.len());
        for &u in &us {
            grid.push(vs.iter().map(|&v| eval(u, v).ok_or_else(singular)).collect::<Result<Vec<_>, _>>()?);
        }
        let surface = super::interpolate_grid(&grid, &us, &vs)?;
        let miss = |u: f64, v: f64| -> Result<f64, String> { Ok(surface.evaluate(u, v)?.sub(eval(u, v).ok_or_else(singular)?).length()) };
        let (mut along_u, mut along_v, mut centre) = (0.0f64, 0.0f64, 0.0f64);
        let mut worst = (0.0f64, 0.0f64, 0.0f64);
        for i in 0..nu {
            for j in 0..nv {
                let (um, vm) = (0.5 * (us[i] + us[i + 1]), 0.5 * (vs[j] + vs[j + 1]));
                for (u, v, slot) in [(um, vs[j], 0), (us[i], vm, 1), (um, vm, 2)] {
                    let m = miss(u, v)?;
                    if m > worst.0 {
                        worst = (m, u, v);
                    }
                    match slot {
                        0 => along_u = along_u.max(m),
                        1 => along_v = along_v.max(m),
                        _ => centre = centre.max(m),
                    }
                }
            }
        }
        if along_u.max(along_v).max(centre) <= fit {
            return Ok(surface);
        }
        let (grow_u, grow_v) = (nu < 128, nv < 128);
        if !grow_u && !grow_v {
            return Err(format!("a chart patch does not fit within {fit:.1e} (worst {:.3e} at ({:.6}, {:.6}); along u {along_u:.2e}, v {along_v:.2e})", worst.0, worst.1, worst.2));
        }
        if (along_u >= along_v && grow_u) || !grow_v {
            nu = step(nu);
        } else {
            nv = step(nv);
        }
    }
}

/// A curve point's twin index less its own (`kj − k`); on a closed curve
/// (`n` points, the last repeating the first) wrapped about its own.
fn twin_offset(closed: bool, n: usize, k: usize, kj: f64) -> f64 {
    let d = kj - k as f64;
    if closed {
        let m = (n - 1) as f64;
        d - (d / m).round() * m
    } else {
        d
    }
}

/// One curve's cuts (sorted, deduped) with its cusp cuts merged where they are
/// one cusp: the twin index wavers about its own there (each point's twin is a
/// projection), so sign changes a few points apart are one, and so are two
/// whose stretch between is mated into itself (a piece there would be its own
/// twin; which side of a cusp a waver lands on moves with the last bits of
/// libm, e.g. 4 points apart on one machine where another gave 1). The merged cut
/// sits on the stretch's least offset; a closed curve's first cut stays on its
/// first point. `twins[k]`: point k's twin (curve, index).
fn merge_cusp_cuts(cuts: &[(usize, ChartEnd)], twins: &[Option<(usize, f64)>], ci: usize, closed: bool) -> Vec<(usize, ChartEnd)> {
    let n = twins.len();
    let mut merged: Vec<(usize, ChartEnd)> = Vec::new();
    for &(at, end) in cuts {
        if let (Some(&(last, ChartEnd::Vertex(v))), ChartEnd::Vertex(_)) = (merged.last(), end) {
            if at - last <= 3 {
                continue;
            }
            let self_mated = (last..=at).all(|k| match twins[k] {
                Some((cj, kj)) => cj == ci && (last as f64 - 1.0..=at as f64 + 1.0).contains(&(k as f64 + twin_offset(closed, n, k, kj))),
                None => false,
            });
            if self_mated {
                if !(closed && last == 0) {
                    let d = |k: usize| twins[k].map_or(f64::INFINITY, |t| twin_offset(closed, n, k, t.1).abs());
                    let least = (last..=at).min_by(|&a, &b| d(a).total_cmp(&d(b))).unwrap_or(last);
                    *merged.last_mut().unwrap() = (least, ChartEnd::Vertex(v));
                }
                continue;
            }
        }
        merged.push((at, end));
    }
    merged
}

