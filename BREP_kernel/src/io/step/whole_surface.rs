//! A face that is the whole of a spline surface, pole to pole.
//!
//! The kernel bounds such a face (the skin of a spheroid) by its seam, run out
//! and back, with a point at each pole. Written out as that loop, the file
//! says which way round the face lies only through which side of the seam each
//! run is on, and in 3D the two sides are one curve. A reader that places the
//! runs by projecting them settles it by rounding: the same loop enclosed the
//! whole surface or nothing as a hollow spheroid's wall went from 0.77 to
//! 0.7752, and starting the loop with its other run turned the answer round.
//!
//! STEP has a bound with no sides, for a face that is all of its surface: a
//! `VERTEX_LOOP`, here at one of its poles.
//!
//! The seam and the other pole are then not in the file, so a face whose seam
//! edge something else in the file refers to keeps its loop, and so does every
//! face of a body one of whose points is referred to.
use super::export_lookup::ExportLookup;
use super::{CoedgeRecord, EdgeRecord, FaceRecord, NurbsSurface};
use crate::Vec4;

/// How near a surface's rows must be to one another, over the size of its net,
/// for any reader to take them as one point or as one seam.
const ONE_PLACE: f64 = 1e-10;

/// How near a run must be to a side of its surface's parameter rectangle, and
/// how near the whole way along it, over the rectangle's own sides.
const AT_SIDE: f64 = 1e-9;

/// Whether one of `references` (PMI reference names, as the document spells
/// them) needs an edge or a vertex of `face` in the file: an edge of its loops
/// by name, or a point of its body (`{body}@x,y,z`), whichever point it is. A
/// name may carry the occurrence path that places the part (`ACOMP3:`).
pub(super) fn is_referred_to(
    references: &[&str],
    body: &str,
    lookup: &ExportLookup<'_>,
    face: &FaceRecord,
) -> Result<bool, String> {
    if references.is_empty() {
        return Ok(false);
    }
    let names = |reference: &str, name: &str| {
        reference.strip_suffix(name).is_some_and(|path| path.is_empty() || path.ends_with(':'))
    };
    if references.iter().filter_map(|r| r.split_once('@')).any(|(solid, _)| names(solid, body)) {
        return Ok(true);
    }
    for coedge in face.loops.iter().flat_map(|l| &l.coedges) {
        if let Some(name) = lookup.edge(coedge.edge_id)?.name.as_deref() {
            if references.iter().any(|reference| names(reference, name)) {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// The vertex to state `face` by when its one loop is the seam of a surface it
/// covers from pole to pole, in one edge or in several end to end (an imported
/// seam may be in pieces); `None` for every other face.
pub(super) fn pole_vertex(lookup: &ExportLookup<'_>, face: &FaceRecord) -> Result<Option<u64>, String> {
    let [only] = face.loops.as_slice() else {
        return Ok(None);
    };
    let mut runs = Vec::with_capacity(2);
    for coedge in &only.coedges {
        let edge = lookup.edge(coedge.edge_id)?;
        if !edge.degenerate {
            runs.push((coedge, edge));
        }
    }
    // Each edge is run once each way.
    let paired = |(coedge, _): &(&CoedgeRecord, &EdgeRecord)| {
        let mut uses = runs.iter().filter(|(other, _)| other.edge_id == coedge.edge_id);
        matches!((uses.next(), uses.next(), uses.next()), (Some((a, _)), Some((b, _)), None) if a.forward != b.forward)
    };
    if runs.is_empty() || !runs.iter().all(paired) {
        return Ok(None);
    }
    let surface = &face.surface;
    let Some(closed_in_u) = closed_between_poles(surface)? else {
        return Ok(None);
    };
    let (closed, open) = if closed_in_u {
        (surface.domain_u()?, surface.domain_v()?)
    } else {
        (surface.domain_v()?, surface.domain_u()?)
    };
    // Where a parameter stands in its domain, 0 to 1.
    let along = |at: f64, [low, high]: [f64; 2]| (at - low) / (high - low);
    // The runs lie on the seam's two sides, and on each they go the whole way
    // from one pole to the other: up one side and down the other.
    let mut travelled = [0.0f64; 2];
    let mut pole = None;
    for (coedge, edge) in &runs {
        let [t0, t1] = coedge.pcurve.domain()?;
        let mut ends = [(0.0, 0.0); 2];
        for (end, t) in ends.iter_mut().zip([t0, t1]) {
            let uv = coedge.pcurve.evaluate(t)?;
            let (round, up) = if closed_in_u { (uv.x, uv.y) } else { (uv.y, uv.x) };
            *end = (along(round, closed), along(up, open));
        }
        // The whole run is on its side, not its ends alone: a curve stays
        // within the hull of its control points where their weights are
        // positive.
        let side = usize::from(ends[0].0 > 0.5);
        for control in &coedge.pcurve.control_points {
            let uv = control.point()?;
            let round = along(if closed_in_u { uv.x } else { uv.y }, closed);
            if !(control.w > 0.0) || (round - side as f64).abs() > AT_SIDE {
                return Ok(None);
            }
        }
        travelled[side] += ends[1].1 - ends[0].1;
        let (first, last) = if coedge.forward {
            (edge.start_vertex_id, edge.end_vertex_id)
        } else {
            (edge.end_vertex_id, edge.start_vertex_id)
        };
        for (vertex, end) in [(first, ends[0]), (last, ends[1])] {
            if end.1.abs() <= AT_SIDE {
                pole = Some(vertex);
            }
        }
    }
    let whole = travelled.iter().all(|t| (t.abs() - 1.0).abs() <= AT_SIDE) && travelled[0] * travelled[1] < 0.0;
    Ok(pole.filter(|_| whole))
}

/// Whether `surface` closes on itself one way round (`true`: in u) and runs the
/// other way between two poles, told from its net and its clamped knots: rows
/// of control points that coincide are curves that do.
pub(crate) fn closed_between_poles(surface: &NurbsSurface) -> Result<Option<bool>, String> {
    let clamped = |knots: &[f64], degree: usize| {
        knots[..=degree].iter().all(|k| *k == knots[0])
            && knots[knots.len() - degree - 1..].iter().all(|k| *k == knots[knots.len() - 1])
    };
    if !clamped(&surface.knots_u, surface.degree_u) || !clamped(&surface.knots_v, surface.degree_v) {
        return Ok(None);
    }
    let net = &surface.control_points;
    let (rows, columns) = (net.len(), net[0].len());
    let origin = net[0][0].point()?;
    let mut size = 0.0f64;
    for control in net.iter().flatten() {
        size = size.max(control.point()?.sub(origin).length());
    }
    let bar = ONE_PLACE * size;
    if !(bar > 0.0) {
        return Ok(None);
    }
    let same = |a: &Vec4, b: &Vec4| -> Result<bool, String> { Ok(a.point()?.sub(b.point()?).length() <= bar) };
    let same_weight = |a: &Vec4, b: &Vec4| (a.w - b.w).abs() <= ONE_PLACE * a.w.abs();
    // In u the curves u = u0 and u = u1 are rows; in v, columns.
    let point_row = |row: usize| -> Result<bool, String> {
        for control in &net[row] {
            if !same(control, &net[row][0])? {
                return Ok(false);
            }
        }
        Ok(true)
    };
    let point_column = |column: usize| -> Result<bool, String> {
        for row in net {
            if !same(&row[column], &net[0][column])? {
                return Ok(false);
            }
        }
        Ok(true)
    };
    let one_seam = |a: &mut dyn Iterator<Item = (&Vec4, &Vec4)>| -> Result<bool, String> {
        for (p, q) in a {
            if !same(p, q)? || !same_weight(p, q) {
                return Ok(false);
            }
        }
        Ok(true)
    };
    let (row_poles, column_poles) = (
        [point_row(0)?, point_row(rows - 1)?],
        [point_column(0)?, point_column(columns - 1)?],
    );
    if column_poles == [true; 2] && row_poles == [false; 2] {
        let seam = one_seam(&mut net[0].iter().zip(&net[rows - 1]))?;
        return Ok(seam.then_some(true));
    }
    if row_poles == [true; 2] && column_poles == [false; 2] {
        let seam = one_seam(&mut net.iter().map(|row| (&row[0], &row[columns - 1])))?;
        return Ok(seam.then_some(false));
    }
    Ok(None)
}

