//! Output-only proof of conical and ring-toroidal sectors.
use super::{
    circumcenter, make_arc, make_revolution, NurbsCurve, NurbsSurface, RevolutionFrame, Vec3,
};
use crate::{make_line, make_revolution_one_span, Vec4};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

const NET_BAND: f64 = 2e-12;

#[derive(Clone, Debug)]
pub struct PartialConeTorus {
    pub frame: RevolutionFrame,
    pub sweep: f64,
    pub angular_is_u: bool,
    pub kind: PartialConeTorusKind,
}

#[derive(Clone, Copy, Debug)]
pub enum PartialConeTorusKind {
    Cone {
        radius0: f64,
        radius1: f64,
        height: f64,
    },
    Torus {
        major: f64,
        minor: f64,
        meridian_start: f64,
        meridian_sweep: f64,
    },
}

impl PartialConeTorus {
    /// Whether the stored chart runs opposite the outward STEP chart.
    pub fn reversed(&self) -> bool {
        let meridian_decreases = match self.kind {
            PartialConeTorusKind::Cone { height, .. } => height < 0.0,
            PartialConeTorusKind::Torus { meridian_sweep, .. } => meridian_sweep < 0.0,
        };
        meridian_decreases == self.angular_is_u
    }
}

pub fn partial_cone_torus_output_mode() -> crate::env_read::Mode {
    crate::mode_switch!("BREP_PARTIAL_CONE_TORUS_OUTPUT", true)
}

/// Recognize only constructor-shaped finite nets. This proof is separate from
/// the general analytic surface classification.
pub fn recognize_partial_cone_torus(surface: &NurbsSurface) -> Option<PartialConeTorus> {
    match (surface.degree_u, surface.degree_v) {
        (2, 1) => prove_oriented(surface, true),
        (1, 2) => prove_oriented(surface, false),
        (2, 2) => match (
            prove_oriented(surface, true),
            prove_oriented(surface, false),
        ) {
            (Some(carrier), None) | (None, Some(carrier)) => Some(carrier),
            _ => None,
        },
        _ => None,
    }
}

struct ArcFrame {
    frame: RevolutionFrame,
    radius: f64,
    sweep: f64,
    spans: usize,
}

fn arc_frame(curve: &NurbsCurve) -> Option<ArcFrame> {
    let controls = &curve.control_points;
    let spans = (controls.len() - 1) / 2;
    let ratio = controls[1].w / controls[0].w;
    if !(ratio > 0.0 && ratio < 1.0) {
        return None;
    }
    let mut sweep = 2.0 * spans as f64 * ratio.acos();
    if sweep > TAU + NET_BAND {
        return None;
    }
    if (sweep - TAU).abs() <= NET_BAND {
        sweep = TAU;
    }
    let [start, end] = curve.domain().ok()?;
    let first = curve.evaluate(start).ok()?;
    let second = curve.evaluate(start + (end - start) / 3.0).ok()?.sub(first);
    let third = curve
        .evaluate(start + 2.0 * (end - start) / 3.0)
        .ok()?
        .sub(first);
    let center = circumcenter(Vec3::ZERO, second, third)?;
    let radius = center.length();
    let x_axis = center.scale(-1.0 / radius);
    let axis = second
        .scale(1.0 / radius)
        .cross(third.scale(1.0 / radius))
        .normalized()
        .ok()?;
    Some(ArcFrame {
        frame: RevolutionFrame {
            origin: first.add(center),
            axis,
            x_axis,
            y_axis: axis.cross(x_axis),
        },
        radius,
        sweep,
        spans,
    })
}

fn short_quadratic(count: usize) -> bool {
    (3..=9).contains(&count) && count % 2 == 1
}

fn prove_oriented(surface: &NurbsSurface, angular_is_u: bool) -> Option<PartialConeTorus> {
    let (angular_knots, profile_knots, profile_degree, angular_count, profile_count) =
        if angular_is_u {
            (
                &surface.knots_u,
                &surface.knots_v,
                surface.degree_v,
                surface.control_points.len(),
                surface.control_points.first()?.len(),
            )
        } else {
            (
                &surface.knots_v,
                &surface.knots_u,
                surface.degree_u,
                surface.control_points.first()?.len(),
                surface.control_points.len(),
            )
        };
    let stored_columns = surface.control_points.first()?.len();
    if !short_quadratic(angular_count)
        || (profile_degree == 1 && profile_count != 2)
        || (profile_degree == 2 && !short_quadratic(profile_count))
        || surface
            .control_points
            .iter()
            .any(|row| row.len() != stored_columns)
    {
        return None;
    }
    let at = |row: usize, col: usize| {
        if angular_is_u {
            surface.control_points[row][col]
        } else {
            surface.control_points[col][row]
        }
    };
    // A pointed cone may have a collapsed first rail. Choose the usable rail
    // with the largest radius for conditioning.
    let mut turn: Option<ArcFrame> = None;
    for col in 0..profile_count {
        let rail = NurbsCurve::new(
            2,
            angular_knots.clone(),
            (0..angular_count).map(|row| at(row, col)).collect(),
        )
        .ok()?;
        if let Some(arc) = arc_frame(&rail) {
            if turn
                .as_ref()
                .is_none_or(|current| arc.radius > current.radius)
            {
                turn = Some(arc);
            }
        }
    }
    let turn = turn?;
    if turn.sweep >= TAU - 1e-10 {
        return None;
    }
    let RevolutionFrame {
        origin,
        axis,
        x_axis,
        y_axis,
    } = turn.frame;
    let weight = at(0, 0).w;
    let mut scale = turn.radius;
    let mut coordinate = 0.0_f64;
    for point in surface.control_points.iter().flatten() {
        let point = point.point().ok()?;
        scale = scale.max(point.sub(origin).length());
        coordinate = coordinate
            .max(point.x.abs())
            .max(point.y.abs())
            .max(point.z.abs());
    }
    let band = NET_BAND * scale + 64.0 * f64::EPSILON * coordinate;
    let (profile, axial_origin, kind) = if profile_degree == 1 {
        let a = at(0, 0).point().ok()?.sub(origin);
        let b = at(0, 1).point().ok()?.sub(origin);
        let z0 = a.dot(axis);
        let z1 = b.dot(axis);
        let r0 = a.dot(x_axis);
        let r1 = b.dot(x_axis);
        if r0 < -band || r1 < -band {
            return None;
        }
        let radius0 = if r0.abs() <= band { 0.0 } else { r0 };
        let radius1 = if r1.abs() <= band { 0.0 } else { r1 };
        let height = z1 - z0;
        let resolved = radius0
            .max(radius1)
            .min(height.abs())
            .min((radius1 - radius0).abs());
        if !(band < 1e-7 * resolved) {
            return None;
        }
        let profile = make_line(
            axis.scale(z0).add(x_axis.scale(radius0)),
            axis.scale(z1).add(x_axis.scale(radius1)),
        )
        .ok()?;
        (
            profile,
            z0,
            PartialConeTorusKind::Cone {
                radius0,
                radius1,
                height,
            },
        )
    } else {
        let meridian = NurbsCurve::new(
            2,
            profile_knots.clone(),
            (0..profile_count)
                .map(|col| {
                    let control = at(0, col);
                    Some(Vec4::from_point(
                        control.point().ok()?.sub(origin),
                        control.w / weight,
                    ))
                })
                .collect::<Option<Vec<_>>>()?,
        )
        .ok()?;
        let arc = arc_frame(&meridian)?;
        let major = arc.frame.origin.dot(x_axis);
        let minor = arc.radius;
        let height = arc.frame.origin.dot(axis);
        if !(band < 1e-7 * minor.min(major - minor)) {
            return None;
        }
        let start = arc
            .frame
            .x_axis
            .dot(axis)
            .atan2(arc.frame.x_axis.dot(x_axis));
        let direction = if arc.frame.axis.dot(x_axis.cross(axis)) >= 0.0 {
            1.0
        } else {
            -1.0
        };
        let (sin, cos) = start.sin_cos();
        let radial = x_axis.scale(cos).add(axis.scale(sin));
        let tangent = x_axis
            .scale(-sin * direction)
            .add(axis.scale(cos * direction));
        let center = x_axis.scale(major).add(axis.scale(height));
        let profile = rebuild_meridian(center, radial, tangent, minor, &arc)?;
        (
            profile,
            height,
            PartialConeTorusKind::Torus {
                major,
                minor,
                meridian_start: start,
                meridian_sweep: direction * arc.sweep,
            },
        )
    };
    let rebuilt = if turn.spans == 1 && turn.sweep > FRAC_PI_2 + crate::tolerance::FP_FLOOR {
        make_revolution_one_span(Vec3::ZERO, axis, &profile, turn.sweep)
    } else {
        make_revolution(Vec3::ZERO, axis, &profile, turn.sweep)
    }
    .ok()?;
    if !same_knots(angular_knots, &rebuilt.knots_u) || !same_knots(profile_knots, &rebuilt.knots_v)
    {
        return None;
    }
    for (row, controls) in rebuilt.control_points.iter().enumerate() {
        for (col, expected) in controls.iter().enumerate() {
            let control = at(row, col);
            if !((control.w / weight - expected.w).abs() <= NET_BAND
                && control
                    .point()
                    .ok()?
                    .sub(origin)
                    .sub(expected.point().ok()?)
                    .length()
                    <= band)
            {
                return None;
            }
        }
    }
    Some(PartialConeTorus {
        frame: RevolutionFrame {
            origin: origin.add(axis.scale(axial_origin)),
            axis,
            x_axis,
            y_axis,
        },
        sweep: turn.sweep,
        angular_is_u,
        kind,
    })
}

fn rebuild_meridian(
    center: Vec3,
    radial: Vec3,
    tangent: Vec3,
    radius: f64,
    arc: &ArcFrame,
) -> Option<NurbsCurve> {
    if arc.spans != 1 || arc.sweep <= FRAC_PI_2 + crate::tolerance::FP_FLOOR {
        return make_arc(center, radial, tangent, radius, 0.0, arc.sweep).ok();
    }
    // One rational quadratic can also carry a turn between 90 and 180°.
    if arc.sweep >= PI - 1e-6 {
        return None;
    }
    let (sin, cos) = arc.sweep.sin_cos();
    let half = arc.sweep / 2.0;
    NurbsCurve::new(
        2,
        vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        vec![
            Vec4::from_point(center.add(radial.scale(radius)), 1.0),
            Vec4::from_point(
                center
                    .add(radial.scale(radius))
                    .add(tangent.scale(radius * half.tan())),
                half.cos(),
            ),
            Vec4::from_point(
                center
                    .add(radial.scale(radius * cos))
                    .add(tangent.scale(radius * sin)),
                1.0,
            ),
        ],
    )
    .ok()
}

fn same_knots(stored: &[f64], canonical: &[f64]) -> bool {
    if stored.len() != canonical.len() {
        return false;
    }
    let start = stored[0];
    let width = stored[stored.len() - 1] - start;
    width.is_finite()
        && width > 0.0
        && stored
            .iter()
            .zip(canonical)
            .all(|(&stored, &canonical)| ((stored - start) / width - canonical).abs() <= NET_BAND)
}

