//! The imprint's rules for operands that touch within the operation's resolution `r`, on only in
//! the second model-scale attempt of `boolean/contact_retry.rs` (`BREP_BOOLEAN_CONTACT_RETRY`):
//!
//! - two splits of a section are one split only where their points stand within `r`
//!   ([`same_split`]); by parameter alone, a short piece of a long section is lost;
//! - a plane and a cylinder tangent within `r` along a boundary edge of either touch at that edge:
//!   they have no section, and the edge is exchanged as lying on the other face ([`touching`],
//!   [`rides`]); read at the pair's tolerance they have two rulings that neither body has;
//! - a wedge between two trim curves is sampled at the resolution it is arranged in
//!   ([`wedge_sampling`]); sampled coarser, the two polylines cross where the curves do not.
use super::sections::curve_overlaps_edge;
use super::support::{curve_spans_after_whole_miss_ref, edge_subcurve};
use super::{loopback, EdgeRecord, NurbsCurve, NurbsSurface, Vec3};
use crate::{AnalyticSurface, FaceRecord, KernelRefusal, KernelStage, OrRefuse, PolygonClass, Vec2};
use std::cell::Cell;

thread_local! { static ATTEMPT: Cell<bool> = const { Cell::new(false) }; }

/// Whether the attempt is running on this thread; the imprint memo's key carries it.
pub(crate) fn active() -> bool {
    ATTEMPT.get()
}

/// Runs `attempt` with the module's rules on.
pub(crate) fn attempt<T>(attempt: impl FnOnce() -> T) -> T {
    struct Restore(bool);
    impl Drop for Restore {
        fn drop(&mut self) {
            ATTEMPT.set(self.0);
        }
    }
    let _restore = Restore(ATTEMPT.replace(true));
    attempt()
}

fn resolution() -> Option<f64> {
    active().then(loopback::working_resolution).flatten()
}

/// Whether two split parameters of `curve` are one split.
pub(super) fn same_split(curve: &NurbsCurve, a: f64, b: f64) -> bool {
    if (a - b).abs() > 1e-6 {
        return false;
    }
    let Some(r) = resolution() else { return true };
    match (curve.evaluate(a), curve.evaluate(b)) {
        (Ok(p), Ok(q)) => p.sub(q).length() <= r,
        _ => true,
    }
}

/// `r` where the pair is a plane and a cylinder that cross in two rulings at `tolerance` and not at
/// `r`, and a boundary edge of either, or a piece of one, lies in the other's trim within `r` and
/// runs between the two.
pub(super) fn touching(
    first: (&FaceRecord, &[&EdgeRecord]),
    second: (&FaceRecord, &[&EdgeRecord]),
    section: Option<&[NurbsCurve]>,
    tolerance: f64,
) -> Result<Option<f64>, KernelRefusal> {
    let Some(r) = resolution().filter(|r| *r > tolerance) else { return Ok(None) };
    let Some([one, two]) = section else { return Ok(None) };
    let plane = |surface: &NurbsSurface| matches!(surface.analytic(), Some(AnalyticSurface::Plane { .. }));
    let round = tolerance.min(ROUND);
    let (a, b) = (&first.0.surface, &second.0.surface);
    if !((plane(a) && cylinder(b, round)) || (cylinder(a, round) && plane(b)))
        || !crate::intersect_analytic_pair(a, b, r).is_some_and(|curves| curves.is_empty())
    {
        return Ok(None);
    }
    for (edges, (other, other_edges)) in [(first.1, second), (second.1, first)] {
        for edge in edges {
            if edge.degenerate {
                continue;
            }
            let curve = edge_subcurve(edge)?;
            for piece in pieces_in(&curve, other, other_edges, r)? {
                if runs_between(&piece, one, two, r)? {
                    return Ok(Some(r));
                }
            }
        }
    }
    Ok(None)
}

/// The most an arc may stand off its circle to be read as round; the pair's tolerance where that is
/// smaller (both are below `r`, or [`touching`] does not ask).
const ROUND: f64 = 1e-7;

/// Whether `surface` is a circle's arc swept square to its plane, within `tolerance`. An imported
/// arc carries its file's rounding, which the exact recognisers refuse. The answer only says
/// whether the contact rule applies: the face keeps its own surface.
fn cylinder(surface: &NurbsSurface, tolerance: f64) -> bool {
    let Some(sweep) = surface.linear_extrusion() else { return false };
    let Ok([start, end]) = sweep.profile.domain() else { return false };
    let travel = sweep.direction.scale(sweep.sweep_domain[1] - sweep.sweep_domain[0]);
    crate::recognize_circle(&sweep.profile, start, end, tolerance)
        .is_some_and(|circle| travel.cross(circle.axis).length() <= tolerance)
}

/// Whether every sample of `curve` stands no farther from either ruling than the rulings stand from
/// one another there, within `r`.
fn runs_between(curve: &NurbsCurve, one: &NurbsCurve, two: &NurbsCurve, r: f64) -> Result<bool, KernelRefusal> {
    let on = |ruling: &NurbsCurve, point: Vec3| {
        crate::project_point_to_curve(ruling, point).map(|foot| foot.point).or_refuse(KernelStage::Intersect, "project_point_to_curve")
    };
    let [start, end] = curve.domain().or_refuse(KernelStage::Intersect, "domain")?;
    for index in 0..=8 {
        let point = curve.evaluate(start + (end - start) * index as f64 / 8.0).or_refuse(KernelStage::Intersect, "evaluate")?;
        let (a, b) = (on(one, point)?, on(two, point)?);
        let apart = a.sub(b).length() + r;
        if point.sub(a).length() > apart || point.sub(b).length() > apart {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Whether every sample of `curve` stands within `r` of `face`, its trim included.
fn lies_in(curve: &NurbsCurve, face: &FaceRecord, r: f64) -> Result<bool, KernelRefusal> {
    let [start, end] = curve.domain().or_refuse(KernelStage::Intersect, "domain")?;
    for index in 0..=16 {
        let point = curve.evaluate(start + (end - start) * index as f64 / 16.0).or_refuse(KernelStage::Intersect, "evaluate")?;
        let foot = crate::project_point_to_surface(&face.surface, point).or_refuse(KernelStage::Intersect, "project_point_to_surface")?;
        if foot.distance > r {
            return Ok(false);
        }
        let band = brep_topology::classification::surface_uv_band(&face.surface, foot.u, foot.v, r);
        if matches!(crate::parameter_point_in_face(face, Vec2 { x: foot.u, y: foot.v }, band), Ok(PolygonClass::Outside) | Err(_)) {
            return Ok(false);
        }
    }
    Ok(true)
}

/// The pieces of `curve` that lie in `face`'s trim within `r`: the whole of it, or what is left of
/// it between its crossings of the face's edges. A piece that leaves the face where no crossing was
/// found is not one.
fn pieces_in(curve: &NurbsCurve, face: &FaceRecord, face_edges: &[&EdgeRecord], r: f64) -> Result<Vec<NurbsCurve>, KernelRefusal> {
    if lies_in(curve, face, r)? {
        return Ok(vec![curve.clone()]);
    }
    let mut pieces = Vec::new();
    for piece in curve_spans_after_whole_miss_ref(curve, face, face_edges, r)? {
        if lies_in(&piece, face, r)? {
            pieces.push(piece);
        }
    }
    Ok(pieces)
}

/// The pieces of `curve`, an edge of one of two touching faces, that lie in the other's trim within
/// `r` and along none of that face's own edges.
pub(super) fn rides(
    curve: &NurbsCurve,
    face: &FaceRecord,
    face_edges: &[&EdgeRecord],
    r: f64,
) -> Result<Vec<NurbsCurve>, KernelRefusal> {
    let mut riding = Vec::new();
    'pieces: for piece in pieces_in(curve, face, face_edges, r)? {
        for edge in face_edges {
            if !edge.degenerate && curve_overlaps_edge(&piece, edge, r)? {
                continue 'pieces;
            }
        }
        riding.push(piece);
    }
    Ok(riding)
}

/// How many times coarser than its arrangement a wedge's chains are sampled.
pub(crate) fn wedge_sampling() -> f64 {
    if active() { 1.0 } else { 16.0 }
}

