//! Where the seam added to a two-rim wall may stand.
//!
//! A file may give a round wall by its two rims alone; `stitch_seam_circle_loops`
//! joins them by a seam. It takes on each rim the corner nearest the seam
//! meridian, and a wavy rim (a thread's runout) has many corners on that
//! meridian: rounding chose, and the seam could run through the rim. The body
//! then answers inside/outside wrongly along it, and its picture fills the
//! rim's bays (ABC 00009480 face #38, 00001701 #393, 00003065 #347).
//!
//! Today's seam starts on one rim and ends on the other, so among the corners
//! along it two neighbours belong to different rims: the piece between two
//! such neighbours spans the wall itself, and is a right seam.
//!
//! Three answers, each only by proof (`curves_clear_but_at`) on the very curves
//! that are kept. Today's seam stands clear of both rims but at its two corners:
//! it stays to the bit, or with its ends on them if they missed them by more than
//! two points that are one may. It does not, and
//! such a piece stands clear of every edge of the face, windows too: that piece.
//! Neither: today's seam stays and the import says so. A window alone on the
//! seam's line is not told here: `seam_azimuth` turns the wall beforehand.
use super::*;
use brep_geometry::curve_clear::{curves_clear_but_at, Corner};

pub(super) enum Seam {
    AsItIs,
    /// Not proven clear of the rims, nor any piece of it proven clear.
    Unproven,
    Moved { rims: [Vec<(u64, bool)>; 2], ends: [u64; 2], curve: NurbsCurve },
}

/// A corner of rim `rim`, the start of its coedge `index`, on today's seam.
struct OnSeam {
    t: f64,
    rim: usize,
    index: usize,
    vertex: u64,
    point: Vec3,
}

impl SolidBuilder<'_> {
    /// `edges`: every edge of the face. `rims`: the two rims, each a closed
    /// chain beginning at its end of `seam`, which runs from `ends[0]` to
    /// `ends[1]`.
    pub(super) fn clear_seam(
        &self,
        surface: &NurbsSurface,
        edges: &[u64],
        rims: [&[(u64, bool)]; 2],
        ends: [u64; 2],
        seam: &NurbsCurve,
    ) -> Result<Seam, String> {
        if !crate::switch!("BREP_STEP_CLEAR_SEAM", true) {
            return Ok(Seam::AsItIs);
        }
        let fit = loop_pcurve_tolerance(surface)?;
        // `same`: the most two points differ and are one. The seam and an edge may
        // miss their corner so, and are read with their ends on it.
        let crate::KernelTolerances { pcurve_consistency: held, model: same, .. } = crate::KernelTolerances::for_scale(surface_scale(surface)?, 1e-7);
        // A valid body's trim, its edge and the wall agree to `held`: a seam and
        // an edge farther apart than twice that have trims that do not meet.
        let clearance = 2.0 * held;
        // The most a corner may stand off its wall.
        let most = 0.5 * held;
        let rim_edges: Vec<u64> = rims.iter().flat_map(|rim| rim.iter().map(|spec| spec.0)).collect();
        let [start, end] = seam.domain()?;
        let [a, b] = ends.map(|end| self.vertex_point(end));
        // The misses first: a seam that ends short of its vertex may well be clear.
        if seam.evaluate(start)?.sub(a).length() > same || seam.evaluate(end)?.sub(b).length() > same {
            let curve = snap_curve_endpoints(seam, a, b, 0.0)?;
            if self.clear_but_at(&curve, &rim_edges, ends, clearance, same) {
                return Ok(Seam::Moved { rims: rims.map(<[_]>::to_vec), ends, curve });
            }
        } else if self.clear_but_at(seam, &rim_edges, ends, clearance, same) {
            return Ok(Seam::AsItIs);
        }
        let mut corners: Vec<OnSeam> = Vec::new();
        for (rim, specs) in rims.iter().enumerate() {
            for (index, &(edge, forward)) in specs.iter().enumerate() {
                let edge = self.edge_record(edge);
                let vertex = if forward { edge.start_vertex_id } else { edge.end_vertex_id };
                let point = self.vertex_point(vertex);
                let near = crate::project_point_to_curve(seam, point)?;
                if near.distance > fit + most {
                    continue;
                }
                // A corner the file puts off the wall is as far from any line on it.
                let standoff = crate::project_point_to_surface(surface, point)?.distance;
                if standoff > most || near.distance > fit + standoff {
                    continue;
                }
                let t = if vertex == ends[0] {
                    start
                } else if vertex == ends[1] {
                    end
                } else {
                    near.u
                };
                corners.push(OnSeam { t, rim, index, vertex, point });
            }
        }
        corners.sort_by(|p, q| p.t.total_cmp(&q.t).then(p.rim.cmp(&q.rim)).then(p.index.cmp(&q.index)));
        let mut pairs: Vec<(&OnSeam, &OnSeam)> = corners
            .windows(2)
            .map(|pair| (&pair[0], &pair[1]))
            .filter(|(p, q)| p.rim != q.rim && p.vertex != q.vertex && p.point.sub(q.point).length() > 8.0 * clearance)
            .collect();
        // The longest first; the sort is stable, so equals keep their order along the seam.
        pairs.sort_by(|p, q| q.0.point.sub(q.1.point).length().total_cmp(&p.0.point.sub(p.1.point).length()));
        for (low, high) in pairs {
            let Some(piece) = piece_between(seam, low.t, high.t) else { continue };
            let piece = snap_curve_endpoints(&piece, low.point, high.point, 0.0)?;
            // Turned to run from the first rim before it is judged: turning rounds the knots.
            let (first, second, curve) = if low.rim == 0 { (low, high, piece) } else { (high, low, piece.reversed()?) };
            if !self.clear_but_at(&curve, edges, [first.vertex, second.vertex], clearance, same) {
                continue;
            }
            let turned = |rim: &[(u64, bool)], index: usize| {
                let mut rim = rim.to_vec();
                rim.rotate_left(index);
                rim
            };
            return Ok(Seam::Moved {
                rims: [turned(rims[0], first.index), turned(rims[1], second.index)],
                ends: [first.vertex, second.vertex],
                curve,
            });
        }
        Ok(Seam::Unproven)
    }

    /// Does `seam`, which runs from one of the vertices `ends` to the other,
    /// stand clear of every one of `edges` but where they leave those two?
    pub(super) fn clear_but_at(&self, seam: &NurbsCurve, edges: &[u64], ends: [u64; 2], clearance: f64, slack: f64) -> bool {
        edges.iter().all(|&id| {
            let edge = self.edge_record(id);
            let corners = [edge.start_vertex_id, edge.end_vertex_id]
                .map(|vertex| ends.contains(&vertex).then(|| Corner { point: self.vertex_point(vertex), slack }));
            if edge.degenerate {
                return corners[0].is_some();
            }
            piece_between(&edge.curve, edge.t0, edge.t1).is_some_and(|curve| curves_clear_but_at(seam, &curve, clearance, corners))
        })
    }
}

/// The part of `curve` over `[low, high]`; `None` where it has none, or where a cut went to a knot inside of that
/// instead. `split` does so with a knot near enough, and what the curve does beyond it would go unseen.
/// `BREP_DEBUG_CLEAR_SEAM` has each such cut told.
pub(super) fn piece_between(curve: &NurbsCurve, low: f64, high: f64) -> Option<NurbsCurve> {
    let [start, end] = curve.domain().ok()?;
    let slack = (1e-12 * (end - start)).max(crate::curve::KNOT_IDENTITY_TOL);
    if !(high - low > slack) || low < start - slack || high > end + slack {
        return None;
    }
    let mut piece = curve.clone();
    if low > start + slack {
        piece = piece.split(low).ok()?.1;
    }
    if high < end - slack {
        piece = piece.split(high).ok()?.0;
    }
    let [from, to] = piece.domain().ok()?;
    if from > low.max(start) || to < high.min(end) {
        if brep_geometry::env_read::var("BREP_DEBUG_CLEAR_SEAM").is_ok() {
            eprintln!("clear seam: a cut to [{low}, {high}] went inside, to [{from}, {to}]");
        }
        return None;
    }
    Some(piece)
}

