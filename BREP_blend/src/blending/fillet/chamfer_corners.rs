//! Several edges chamfered at once, where they meet.
//!
//! The chamfer entries bevel the picked edges one after another on the
//! changing body. At a vertex where three or more of them meet, each later
//! bevel ends flat on the ones before it and leaves a shelf: part of a picked
//! edge still sharp. Such picks are built together here ([`build_stars`]), or
//! refused. And a pick is a point: once the body has changed it may lie
//! nearest an edge nobody picked, so each pick is held to its own edge
//! ([`OwnEdges`]).
use super::*;

/// `BREP_CHAMFER_CORNER_GROUP`, default off: without it every pick is
/// bevelled in turn, on the edge nearest its point. The kernel's chamfer walk
/// reads it too, to stop where a followed chain turns from a valley into a
/// ridge: bevelling the valley first would build with the ridge nobody picked.
pub fn enabled() -> bool {
    switch!("BREP_CHAMFER_CORNER_GROUP", true)
}

/// The two setbacks of one edge, from its section.
pub(super) type Setbacks<'a> = &'a dyn Fn(&EdgeCross) -> Result<[f64; 2], KernelRefusal>;

fn refusal(entry: &str, message: String) -> KernelRefusal {
    KernelRefusal::unsupported(KernelStage::Refine, "chamfer_corner", format!("{entry}: {message}"))
}

fn edge(solid: &BrepSolid, id: u64) -> Option<&EdgeRecord> {
    solid.edges.iter().find(|edge| edge.id == id)
}

/// The point of `edge` nearest `point`, if within 1e-6 of it. The ends are
/// asked first: where one is the seam of a closed curve, the foot may come
/// back at the curve's other end.
fn on_edge(edge: &EdgeRecord, point: Vec3) -> Option<f64> {
    let there = |t: &f64| edge.curve.evaluate(*t).is_ok_and(|at| at.sub(point).length() <= 1e-6);
    [edge.t0, edge.t1].into_iter().find(there).or_else(|| {
        let found = crate::project_point_to_curve(&edge.curve, point).ok()?;
        Some(found.u.clamp(edge.t0.min(edge.t1), edge.t0.max(edge.t1))).filter(there)
    })
}

/// The middle of the stretch two edges share, `None` where they share no more
/// than a point. A chamfer cuts its neighbour shorter, or, where the corner
/// moves outward, makes it longer: either is still the neighbour's edge.
fn shared_middle(piece: &EdgeRecord, own: &EdgeRecord) -> Option<Vec3> {
    let samples = |edge: &EdgeRecord| [edge.t0, 0.5 * (edge.t0 + edge.t1), edge.t1].map(|t| edge.curve.evaluate(t).ok());
    let middle_if_within = |inner: &EdgeRecord, outer: &EdgeRecord| {
        let points = samples(inner);
        points.iter().all(|point| point.is_some_and(|point| on_edge(outer, point).is_some())).then_some(points[1])?
    };
    if let Some(middle) = middle_if_within(piece, own).or_else(|| middle_if_within(own, piece)) {
        return Some(middle);
    }
    // One end of each lies on the other.
    let ends = |edge: &EdgeRecord| [edge.t0, edge.t1].map(|t| edge.curve.evaluate(t).ok());
    let mut shared: Vec<f64> = ends(piece).into_iter().chain(ends(own)).flatten().filter(|&point| on_edge(own, point).is_some()).filter_map(|point| on_edge(piece, point)).collect();
    shared.sort_by(f64::total_cmp);
    let (low, high) = (*shared.first()?, *shared.last()?);
    let [from, middle, to] = [low, 0.5 * (low + high), high].map(|t| piece.curve.evaluate(t).ok());
    let middle = middle?;
    (from?.sub(to?).length() > 1e-6 && on_edge(own, middle).is_some()).then_some(middle)
}

/// Every pick's edge as it was on the body given.
pub(super) struct OwnEdges(Vec<EdgeRecord>);

impl OwnEdges {
    pub(super) fn read(solid: &BrepSolid, points: &[Vec3]) -> Result<Self, KernelRefusal> {
        let own = points.iter().map(|point| {
            let id = edges::resolve_edge_by_point(solid, *point)?;
            Ok(edge(solid, id).expect("a resolved edge is the solid's").clone())
        });
        Ok(Self(own.collect::<Result<_, KernelRefusal>>()?))
    }

    fn ends(&self, index: usize) -> [u64; 2] {
        [self.0[index].start_vertex_id, self.0[index].end_vertex_id]
    }

    /// The order to bevel the picks in: as given, but where joined picks are
    /// some concave and some convex, the concave ones first. The bevel cut
    /// second ends on the one before it, so the order decides the corner.
    pub(super) fn concave_first(&self, solid: &BrepSolid) -> Vec<usize> {
        let mut order: Vec<usize> = (0..self.0.len()).collect();
        for group in groups(self).into_iter().filter(|group| group.len() > 1) {
            let mut picks = group.clone();
            picks.sort_by_key(|&index| chamfer_star::convexity(solid, self.0[index].id) != Some(false));
            for (slot, pick) in group.into_iter().zip(picks) {
                order[slot] = pick;
            }
        }
        order
    }

    /// Refuse the corners of concave and convex picks that no order of bevels
    /// builds: a convex pick ending on a curved fill, and one whose neighbours
    /// leave it no room. Of the second: a concave pick's
    /// fill covers it from one end, a convex pick's bevel takes it from the
    /// other, and where the two pass each other the bevel bares the fill's
    /// side. The bevels then leave another body in every order. `chamfered` is
    /// the body given with one pick chamfered alone; a pick that does not
    /// chamfer alone is left for the caller to report.
    pub(super) fn refuse_mixed_corners(&self, chamfered: &dyn Fn(u64) -> Option<BrepSolid>, solid: &BrepSolid, entry: &str) -> Result<(), KernelRefusal> {
        let convex = |index: usize| chamfer_star::convexity(solid, self.0[index].id);
        // The convex bevel ends on the fill's surface carried on past the
        // corner. Only a plane is cut to exactly: against the cone that fills a
        // round edge the bevel runs into the fill.
        let flat_fill = |index: usize| {
            analyze::edge_and_faces(solid, self.0[index].id).is_ok_and(|(edge, faces)| {
                edge.curve.straight_segment(1e-9).is_some()
                    && faces.iter().all(|face| matches!(face.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. })))
            })
        };
        for group in groups(self).into_iter().filter(|group| group.len() > 1) {
            for &index in group.iter().filter(|&&index| convex(index) == Some(false) && !flat_fill(index)) {
                let meets = |other: &&usize| convex(**other) == Some(true) && self.ends(**other).iter().any(|end| self.ends(index).contains(end));
                if group.iter().any(|other| meets(&other)) {
                    let at = self.0[index].curve.evaluate(0.5 * (self.0[index].t0 + self.0[index].t1)).or_refuse(KernelStage::Refine, "chamfer_corner")?;
                    return Err(refusal(entry, format!("a convex edge cannot be chamfered up to the curved chamfer of the concave edge through ({:.6}, {:.6}, {:.6})", at.x, at.y, at.z)));
                }
            }
        }
        for group in groups(self).into_iter().filter(|group| group.len() > 2) {
            let joined = |index: usize, end: u64, side: bool| group.iter().copied().find(|&other| other != index && self.ends(other).contains(&end) && convex(other) == Some(side));
            for &index in group.iter().filter(|&&index| convex(index) == Some(true)) {
                let [start, end] = self.ends(index);
                for (filled, cut) in [(start, end), (end, start)] {
                    let (Some(fill), Some(bevel)) = (joined(index, filled, false), joined(index, cut, true)) else { continue };
                    let own = &self.0[index];
                    let [Some(after_fill), Some(after_bevel)] = [fill, bevel].map(|other| chamfered(self.0[other].id)) else { continue };
                    let left = |body: &BrepSolid| body.edges.iter().filter(|piece| !piece.degenerate && shared_middle(piece, own).is_some()).cloned().collect::<Vec<_>>();
                    let meet = |a: &EdgeRecord, b: &EdgeRecord| [a.t0, a.t1].iter().any(|&t| a.curve.evaluate(t).is_ok_and(|point| on_edge(b, point).is_some()));
                    let (above, below) = (left(&after_fill), left(&after_bevel));
                    if !above.iter().any(|a| below.iter().any(|b| meet(a, b) || meet(b, a))) {
                        let at = own.curve.evaluate(0.5 * (own.t0 + own.t1)).or_refuse(KernelStage::Refine, "chamfer_corner")?;
                        return Err(refusal(entry, format!("the edge through ({:.6}, {:.6}, {:.6}) is too short for the chamfers at its two ends: they pass each other on it", at.x, at.y, at.z)));
                    }
                }
            }
        }
        Ok(())
    }

    /// Refuse a body that keeps part of a picked edge sharp where concave and
    /// convex picks are joined: a convex bevel wide enough to bare the side of
    /// the concave one's fill leaves an edge there, on the pick between them.
    pub(super) fn refuse_sharp_rest(&self, solid: &BrepSolid, body: &BrepSolid, entry: &str) -> Result<(), KernelRefusal> {
        for group in groups(self) {
            let concave = group.iter().filter(|&&index| chamfer_star::convexity(solid, self.0[index].id) == Some(false)).count();
            if concave == 0 || concave == group.len() {
                continue;
            }
            let sharp = |index: &&usize| body.edges.iter().any(|piece| !piece.degenerate && shared_middle(piece, &self.0[**index]).is_some());
            if let Some(&index) = group.iter().find(sharp) {
                let at = self.0[index].curve.evaluate(0.5 * (self.0[index].t0 + self.0[index].t1)).or_refuse(KernelStage::Refine, "chamfer_corner")?;
                return Err(refusal(entry, format!("the chamfers meeting on the edge through ({:.6}, {:.6}, {:.6}) leave part of it sharp", at.x, at.y, at.z)));
            }
        }
        Ok(())
    }

    /// The point that names pick `index` on the changed body: `point` while it
    /// lies on what is left of the pick's own edge, else the middle of what is
    /// left. Refused where nothing is left, or more than one piece.
    pub(super) fn hold(&self, body: &BrepSolid, index: usize, point: Vec3, entry: &str) -> Result<Vec3, KernelRefusal> {
        let own = &self.0[index];
        let pieces: Vec<(&EdgeRecord, Vec3)> = body.edges.iter().filter(|piece| !piece.degenerate).filter_map(|piece| Some((piece, shared_middle(piece, own)?))).collect();
        let [(piece, middle)] = pieces[..] else {
            let left = if pieces.is_empty() { "takes the whole of it" } else { "cuts it in pieces" };
            return Err(refusal(entry, format!("the edge picked at ({:.6}, {:.6}, {:.6}) cannot be chamfered after its neighbours: their chamfer {left}", point.x, point.y, point.z)));
        };
        if edges::resolve_edge_by_point(body, point).is_ok_and(|id| id == piece.id) {
            return Ok(point);
        }
        Ok(middle)
    }
}

/// The picks, by position, in groups joined through shared vertices. An edge
/// picked twice counts once.
fn groups(own: &OwnEdges) -> Vec<Vec<usize>> {
    let mut left: Vec<usize> = (0..own.0.len()).filter(|&i| !own.0[..i].iter().any(|before| before.id == own.0[i].id)).collect();
    let mut groups = Vec::new();
    while !left.is_empty() {
        let mut group = vec![left.remove(0)];
        let mut next = 0;
        while next < group.len() {
            let here = own.ends(group[next]);
            let (joined, rest) = left.into_iter().partition(|&i| own.ends(i).iter().any(|end| here.contains(end)));
            group.extend::<Vec<usize>>(joined);
            left = rest;
            next += 1;
        }
        group.sort_unstable();
        groups.push(group);
    }
    groups
}

/// The [`groups`] that hold a vertex where three or more picked edges meet.
fn stars(own: &OwnEdges) -> Vec<Vec<usize>> {
    let mut stars = groups(own);
    stars.retain(|group| {
        let meeting = |vertex: u64| group.iter().filter(|&&i| own.ends(i).contains(&vertex)).count();
        group.iter().any(|&i| own.ends(i).into_iter().any(|vertex| meeting(vertex) >= 3))
    });
    stars
}

/// Chamfers each group of [`stars`] as one, marks its picks in `done`, and
/// returns the body; the other picks are left to the caller.
pub(super) fn build_stars(
    solid: &BrepSolid,
    own: &OwnEdges,
    points: &[Vec3],
    names: Option<&[String]>,
    name: Option<&str>,
    setbacks: Setbacks,
    done: &mut [bool],
    entry: &str,
) -> Result<BrepSolid, KernelRefusal> {
    let mut body = solid.clone();
    for group in stars(own) {
        // A closed rim an earlier star's chamfer cut is not chamfered in part.
        for &index in &group {
            super::picked_rim::find_again(solid, points[index], &body, points[index], entry)?;
        }
        body = build_star(&body, own, &group, points, names, name, setbacks, entry)?;
        let ids: Vec<u64> = group.iter().map(|&i| own.0[i].id).collect();
        for (index, edge) in own.0.iter().enumerate() {
            done[index] |= ids.contains(&edge.id);
        }
    }
    Ok(body)
}

fn build_star(
    solid: &BrepSolid,
    own: &OwnEdges,
    group: &[usize],
    points: &[Vec3],
    names: Option<&[String]>,
    name: Option<&str>,
    setbacks: Setbacks,
    entry: &str,
) -> Result<BrepSolid, KernelRefusal> {
    let mut sections = Vec::new();
    for &index in group {
        let id = edges::resolve_edge_by_point(solid, points[index])?;
        let probe = 1e-3 * solid.edges.iter().find(|edge| edge.id == id).map_or(1.0, |edge| edge.t1 - edge.t0).abs();
        let cross = analyze_edge(solid, id, probe)
            .map_err(|error| refusal(entry, format!("a chamfer meeting others at a corner is built only on straight and circular edges ({error})")))?;
        let distances = setbacks(&cross)?;
        sections.push((id, cross, distances));
    }
    let whole = |body: &BrepSolid| body.validate().is_empty() && !still_sharp(body, own, group);
    let mut why = String::from("their setbacks are unequal");
    if let Some(sizes) = ball_sizes(&sections) {
        let at: Vec<Vec3> = group.iter().map(|&i| points[i]).collect();
        let named: Option<Vec<String>> = names.map(|names| group.iter().map(|&i| names.get(i).cloned().unwrap_or_default()).collect());
        let alike = sizes.iter().all(|size| (size - sizes[0]).abs() <= 1e-12 * sizes[0]);
        let built = if alike {
            edges::fillet_edges(solid, &at, named.as_deref(), sizes[0], true, name)
        } else {
            edges::fillet_edges_radii(solid, &at, named.as_deref(), &sizes, true, name)
        };
        match built {
            Ok(body) if whole(&body) => return Ok(body),
            Ok(_) => why = "the joined chamfer leaves part of a picked edge sharp".into(),
            Err(error) => why = error.to_string(),
        }
    }
    // Every bevel cut on the body as given and the results intersected: the
    // body less all the wedges, whose planes run on to where they meet.
    if sections.iter().all(|(_, cross, _)| cross.convex && matches!(cross.path, EdgePath::Straight { .. })) {
        let mut meet: Option<BrepSolid> = None;
        for (&index, (id, _, [d1, d2])) in group.iter().zip(&sections) {
            let one = edges::build_chamfer_edge_asymmetric(solid, *id, *d1, *d2, edges::per_edge_name(names, name, index))?;
            meet = Some(match meet {
                None => one,
                Some(so_far) => crate::boolean_operation(&so_far, &one, crate::BooleanOperation::Intersect, &crate::BooleanOptions::default())?,
            });
        }
        if let Some(body) = meet.filter(|body| whole(body)) {
            return Ok(body);
        }
    }
    Err(refusal(entry, format!("three or more chamfers meeting at a corner could not be joined there ({why})")))
}

/// The ball that sets each edge back by its distance `d` on both faces,
/// `d · tan(θ/2)` for the angle θ between them; `None` where an edge's two
/// setbacks differ.
fn ball_sizes(sections: &[(u64, EdgeCross, [f64; 2])]) -> Option<Vec<f64>> {
    sections
        .iter()
        .map(|(_, cross, [d1, d2])| {
            let theta = cross.into_first.dot(cross.into_second).clamp(-1.0, 1.0).acos();
            ((d1 - d2).abs() <= 1e-12 * d1).then(|| d1 * (0.5 * theta).tan())
        })
        .collect()
}

/// Whether the body still has a vertex on a picked edge short of its ends:
/// the mark of a bevel that stopped before the corner.
fn still_sharp(body: &BrepSolid, own: &OwnEdges, group: &[usize]) -> bool {
    group.iter().any(|&index| {
        let edge = &own.0[index];
        let ends = [edge.t0, edge.t1].map(|t| edge.curve.evaluate(t));
        body.edges.iter().filter(|other| !other.degenerate).any(|other| {
            [other.t0, other.t1].into_iter().any(|t| {
                let Ok(point) = other.curve.evaluate(t) else { return false };
                on_edge(edge, point).is_some() && ends.iter().all(|end| end.as_ref().is_ok_and(|end| end.sub(point).length() > 1e-6))
            })
        })
    })
}
