//! STEP-only recognition of a finite, constructor-shaped spline revolution.

use super::pcurve::{EmittedSurface, Pcurve2d, PcurveOutcome, build_pcurve};
use super::{
    BrepSolid, FaceRecord, NurbsCurve, NurbsSurface, StepWriter, edge_for, write_edge_geometry,
};
use brep_geometry::analytic_surface::{RevolutionStructure, revolution_structure};
use brep_geometry::{make_revolution, make_revolution_one_span, recognize_circle};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

const NET_BAND: f64 = 2e-12;

pub(super) fn output_mode() -> crate::env_read::Mode {
    crate::mode_switch!("BREP_STEP_PARTIAL_SPLINE_REVOLUTION", true)
}

fn angular_knots(degree: usize, count: usize, knots: &[f64]) -> Option<Vec<f64>> {
    if degree != 2 || !matches!(count, 3 | 5 | 7 | 9) || knots.len() != count + 3 {
        return None;
    }
    let lo = knots[0];
    let width = knots[count + 2] - lo;
    if !(width.is_finite() && width > 0.0) {
        return None;
    }
    let normalized: Vec<_> = knots.iter().map(|k| (k - lo) / width).collect();
    let spans = (count - 1) / 2;
    normalized
        .iter()
        .enumerate()
        .all(|(i, t)| {
            let boundary = (i.saturating_sub(1) / 2).min(spans);
            (t - boundary as f64 / spans as f64).abs() <= NET_BAND
        })
        .then_some(normalized)
}

fn oriented_surface(surface: &NurbsSurface, angular_is_u: bool) -> Option<NurbsSurface> {
    let rows = &surface.control_points;
    let columns = rows.first()?.len();
    if angular_is_u {
        let knots = angular_knots(surface.degree_u, rows.len(), &surface.knots_u)?;
        NurbsSurface::new(
            2,
            surface.degree_v,
            knots,
            surface.knots_v.clone(),
            rows.clone(),
        )
        .ok()
    } else {
        let knots = angular_knots(surface.degree_v, columns, &surface.knots_v)?;
        if rows.iter().any(|row| row.len() != columns) {
            return None;
        }
        let transposed = (0..columns)
            .map(|column| rows.iter().map(|row| row[column]).collect())
            .collect();
        NurbsSurface::new(
            2,
            surface.degree_u,
            knots,
            surface.knots_u.clone(),
            transposed,
        )
        .ok()
    }
}

fn same_net(stored: &NurbsSurface, rebuilt: &NurbsSurface, band: f64) -> bool {
    let knots_match = |a: &[f64], b: &[f64]| {
        a.len() == b.len() && a.iter().zip(b).all(|(a, b)| (a - b).abs() <= NET_BAND)
    };
    if stored.degree_u != rebuilt.degree_u
        || stored.degree_v != rebuilt.degree_v
        || !knots_match(&stored.knots_u, &rebuilt.knots_u)
        || !knots_match(&stored.knots_v, &rebuilt.knots_v)
        || stored.control_points.len() != rebuilt.control_points.len()
    {
        return false;
    }
    let ws = stored.control_points[0][0].w;
    let wr = rebuilt.control_points[0][0].w;
    stored
        .control_points
        .iter()
        .zip(&rebuilt.control_points)
        .all(|(a, b)| {
            a.len() == b.len()
                && a.iter().zip(b).all(|(p, q)| {
                    (p.w / ws - q.w / wr).abs() <= NET_BAND
                        && p.point()
                            .ok()
                            .zip(q.point().ok())
                            .is_some_and(|(p, q)| p.sub(q).length() <= band)
                })
        })
}

fn step_knots_representable(profile: &NurbsCurve) -> bool {
    // The ordinary STEP spline serializer merges knots within 1e-12. Reject
    // a net whose parameterization would change under that serialization.
    if !profile
        .knots
        .windows(2)
        .all(|k| k[0] == k[1] || k[1] - k[0] > 1e-12)
    {
        return false;
    }
    // ISO 10303-42 bounds every interior multiplicity by the degree.
    let mut runs = profile.knots.chunk_by(|a, b| a == b);
    runs.next()
        .is_some_and(|run| run.len() <= profile.degree + 1)
        && runs
            .next_back()
            .is_some_and(|run| run.len() <= profile.degree + 1)
        && runs.all(|run| run.len() <= profile.degree)
}

/// A monotone projection of the meridian proves distinct radius/height pairs.
/// Positive rational weights preserve the monotone-control-polygon property
/// of the B-spline basis. Every active span must have a strict increase in
/// one of its controls, so no interval of the swept curve is constant.
fn profile_is_injective(profile: &NurbsCurve, meridian: &[[f64; 2]], band: f64) -> bool {
    if monotone_directions(meridian).into_iter().any(|direction| {
        let advances: Vec<_> = meridian
            .windows(2)
            .map(|p| projected_advance(p[0], p[1], direction))
            .collect();
        advances.iter().all(|d| *d >= 0.0)
            && (profile.degree..meridian.len()).all(|i| {
                profile.knots[i] == profile.knots[i + 1]
                    || advances[i - profile.degree..i].iter().any(|d| *d > band)
            })
    }) {
        return true;
    }

    let degree = profile.degree;
    let knots = &profile.knots;
    let spans = (meridian.len() - 1) / degree;
    if spans < 2
        || spans * degree + 1 != meridian.len()
        || knots[..=degree].iter().any(|k| *k != knots[0])
        || knots[meridian.len()..]
            .iter()
            .any(|k| *k != knots[meridian.len()])
    {
        return false;
    }
    // A piecewise Bézier profile may turn back in one direction near a tip.
    // Prove each span monotone independently. At each join a line through the
    // shared control must separate the hulls of all preceding and following
    // pieces. Every other span endpoint must be strictly on its own side,
    // so the hull property also rules out distant touches or crossings.
    for span in 0..spans {
        let first = span * degree;
        let points = &meridian[first..=first + degree];
        if !monotone_directions(points).into_iter().any(|direction| {
            projected_advance(points[0], points[degree], direction) > band
                && points
                    .windows(2)
                    .all(|p| projected_advance(p[0], p[1], direction) >= 0.0)
        }) {
            return false;
        }
    }
    (1..spans).all(|join| {
        let knot = join * degree + 1;
        if knots[knot - 1] >= knots[knot]
            || knots[knot..knot + degree].iter().any(|k| *k != knots[knot])
            || knots[knot + degree] <= knots[knot]
        {
            return false;
        }
        let middle = join * degree;
        let points = &meridian[middle - degree..=middle + degree];
        monotone_directions(points).into_iter().any(|direction| {
            meridian.iter().enumerate().all(|(i, point)| {
                if i == middle {
                    return true;
                }
                let advance = projected_advance(meridian[middle], *point, direction);
                let signed = if i < middle { -advance } else { advance };
                if i % degree == 0 {
                    signed > band
                } else {
                    signed >= 0.0
                }
            })
        })
    })
}

fn monotone_directions(points: &[[f64; 2]]) -> [[f64; 2]; 3] {
    let first = points[0];
    let last = points[points.len() - 1];
    let dr = last[0] - first[0];
    let dz = last[1] - first[1];
    let distance = dr.hypot(dz).max(f64::MIN_POSITIVE);
    [
        [dr.signum(), 0.0],
        [0.0, dz.signum()],
        [dr / distance, dz / distance],
    ]
}

fn projected_advance(a: [f64; 2], b: [f64; 2], direction: [f64; 2]) -> f64 {
    (b[0] - a[0]) * direction[0] + (b[1] - a[1]) * direction[1]
}

fn prove(surface: &NurbsSurface) -> Option<RevolutionStructure> {
    let turn = revolution_structure(surface)?;
    if turn.sweep >= TAU - 1e-8 || !step_knots_representable(&turn.generatrix) {
        return None;
    }
    let mut scale = 0.0_f64;
    let mut coordinate = 0.0_f64;
    for control in surface.control_points.iter().flatten() {
        if !(control.w.is_finite() && control.w > 0.0) {
            return None;
        }
        let p = control.point().ok()?;
        scale = scale.max(p.sub(turn.frame.origin).length());
        coordinate = coordinate.max(p.x.abs()).max(p.y.abs()).max(p.z.abs());
    }
    let band = NET_BAND * scale + 64.0 * f64::EPSILON * coordinate;
    let profile = &turn.generatrix;
    let mut meridian = Vec::with_capacity(profile.control_points.len());
    for control in &profile.control_points {
        let p = control.point().ok()?.sub(turn.frame.origin);
        let radial = p.dot(turn.frame.x_axis);
        if !(radial > band && p.dot(turn.frame.y_axis).abs() <= band) {
            return None;
        }
        meridian.push([radial, p.dot(turn.frame.axis)]);
    }
    if !profile_is_injective(profile, &meridian, band) {
        return None;
    }
    let first = meridian[0];
    let last = *meridian.last()?;
    let dr = last[0] - first[0];
    let dz = last[1] - first[1];
    let length = dr.hypot(dz);
    if meridian
        .iter()
        .all(|p| ((p[0] - first[0]) * dz - (p[1] - first[1]) * dr).abs() <= band * length)
    {
        return None;
    }
    let [start, end] = profile.domain().ok()?;
    if recognize_circle(profile, start, end, band).is_some() {
        return None;
    }

    let frame = &turn.frame;
    let matches = |rebuilt| same_net(surface, &rebuilt, band);
    let regular = make_revolution(frame.origin, frame.axis, profile, turn.sweep).is_ok_and(matches);
    let single = !regular
        && surface.control_points.len() == 3
        && turn.sweep > FRAC_PI_2
        && turn.sweep < PI - 1e-6
        && make_revolution_one_span(frame.origin, frame.axis, profile, turn.sweep)
            .is_ok_and(matches);
    (regular || single).then_some(turn)
}

pub(super) fn chart(surface: &NurbsSurface) -> Option<(EmittedSurface, bool)> {
    let candidate = |angular_is_u| {
        let turn = prove(&oriented_surface(surface, angular_is_u)?)?;
        let mut frame = turn.frame;
        // Put the file's zero-angle seam in the middle of the unused arc.
        // A receiving reader that leaves the profile meridian in place then
        // has the full trimmed sector strictly inside its periodic domain.
        let start = (TAU - turn.sweep) * 0.5;
        frame.x_axis = frame.x_axis.rotate_about(frame.axis, -start);
        frame.y_axis = frame.axis.cross(frame.x_axis);
        let profile = turn.generatrix;
        let controls = profile
            .control_points
            .iter()
            .map(|control| {
                let point = control.point().ok()?.sub(frame.origin);
                Some(crate::Vec4::from_point(
                    frame.origin.add(point.rotate_about(frame.axis, -start)),
                    control.w,
                ))
            })
            .collect::<Option<Vec<_>>>()?;
        let profile = NurbsCurve::new(profile.degree, profile.knots, controls).ok()?;
        Some((
            EmittedSurface::SplineRevolution {
                frame,
                profile,
                angular_range: [start, start + turn.sweep],
                angular_is_u,
            },
            !angular_is_u,
        ))
    };
    match (candidate(true), candidate(false)) {
        (Some(chart), None) | (None, Some(chart)) => Some(chart),
        _ => None,
    }
}

pub(super) fn preflight(
    solid: &BrepSolid,
    face: &FaceRecord,
    chart: &EmittedSurface,
    tolerance: f64,
) -> Result<Vec<(u64, PcurveOutcome)>, String> {
    let mut writer = StepWriter::default();
    let mut edges = rustc_hash::FxHashSet::default();
    let mut trims = Vec::new();
    for coedge in face.loops.iter().flat_map(|lp| &lp.coedges) {
        let edge = edge_for(solid, coedge.edge_id)?;
        if edge.degenerate || !edges.insert(edge.id) {
            return Err(format!("collapsed or repeated edge {}", edge.id));
        }
        // Reuse the same STEP curve choice as pass 3, including its parameter
        // range and the conversion from a rational arc to an angle.
        let (_, curve) = write_edge_geometry(&mut writer, edge)?;
        let oriented = if coedge.forward {
            coedge.pcurve.clone()
        } else {
            coedge.pcurve.reversed()?
        };
        let result = build_pcurve(&face.surface, chart, &curve, &oriented, tolerance)?;
        if result.curve.is_none() {
            return Err(format!(
                "edge {} trim deviation {:.9e}",
                edge.id, result.deviation
            ));
        }
        if matches!(&result.curve, Some(Pcurve2d::Spline(curve)) if !step_knots_representable(curve))
        {
            return Err(format!(
                "edge {} trim knots cannot be represented in STEP",
                edge.id
            ));
        }
        trims.push((coedge.id, result));
    }
    if trims.is_empty() {
        return Err("no boundary".into());
    }
    Ok(trims)
}

