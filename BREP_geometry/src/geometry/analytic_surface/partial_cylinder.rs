//! Output-only proof for a finite circular rail translated along its axis.
use super::{NurbsCurve, NurbsSurface, RevolutionFrame, circumcenter, make_arc};

#[derive(Clone, Debug)]
pub struct PartialCylinder {
    pub frame: RevolutionFrame,
    pub radius: f64,
    pub sweep: f64,
    pub height: f64,
    pub angular_is_u: bool,
}

pub fn partial_cylinder_output_mode() -> crate::env_read::Mode {
    crate::mode_switch!("BREP_PARTIAL_CYLINDER_OUTPUT", true)
}

impl PartialCylinder {
    /// Whether the native chart's normal points inward before face sense.
    pub fn reversed(&self) -> bool {
        (self.height < 0.0) == self.angular_is_u
    }
}

/// Recognize canonical partial-circle rails in either chart direction.
/// Prove the rational rail before treating the finite net as a cylinder.
pub fn recognize_partial_cylinder(surface: &NurbsSurface) -> Option<PartialCylinder> {
    let angular_is_u = match (surface.degree_u, surface.degree_v) {
        (2, 1) => true,
        (1, 2) => false,
        _ => return None,
    };
    let (angular_knots, axial_knots, rails) = if angular_is_u {
        if surface.control_points.iter().any(|row| row.len() != 2) {
            return None;
        }
        (
            &surface.knots_u,
            &surface.knots_v,
            surface
                .control_points
                .iter()
                .map(|row| (row[0], row[1]))
                .collect::<Vec<_>>(),
        )
    } else {
        let [first, second] = surface.control_points.as_slice() else {
            return None;
        };
        if first.len() != second.len() {
            return None;
        }
        (
            &surface.knots_v,
            &surface.knots_u,
            first.iter().copied().zip(second.iter().copied()).collect(),
        )
    };
    let [a, b, c, d] = axial_knots.as_slice() else {
        return None;
    };
    if !(a.is_finite() && d.is_finite() && a == b && c == d && b < c && (d - a).is_finite())
        || !(3..=9).contains(&rails.len())
        || rails.len() % 2 == 0
    {
        return None;
    }

    let spans = (rails.len() - 1) / 2;
    let first_weight = rails[0].0.w;
    let ratio = rails[1].0.w / first_weight;
    if !(first_weight.is_finite() && first_weight > 0.0 && ratio > 0.0 && ratio < 1.0) {
        return None;
    }
    let sweep = 2.0 * (spans as f64) * ratio.acos();
    if sweep >= std::f64::consts::TAU - 1e-10 {
        return None;
    }
    let arc = NurbsCurve::new(
        2,
        angular_knots.clone(),
        rails.iter().map(|(p, _)| *p).collect(),
    )
    .ok()?;
    let [lo, hi] = arc.domain().ok()?;
    let width = hi - lo;
    if !(width > 0.0 && width.is_finite()) {
        return None;
    }
    let start = arc.evaluate(lo).ok()?;
    let middle = arc.evaluate(lo + width / 3.0).ok()?;
    let last = arc.evaluate(lo + 2.0 * width / 3.0).ok()?;
    // Fit in local coordinates so a large translation does not enter the circle algebra.
    let middle = middle.sub(start);
    let last = last.sub(start);
    let center = circumcenter(crate::Vec3::ZERO, middle, last)?;
    let radius = center.length();
    let axis = middle
        .scale(1.0 / radius)
        .cross(last.scale(1.0 / radius))
        .normalized()
        .ok()?;
    let x_axis = center.scale(-1.0 / radius);
    let y_axis = axis.cross(x_axis);
    let travel = rails[0].1.point().ok()?.sub(start);
    let height = travel.dot(axis);
    let scale = radius.max(height.abs());
    let ulp = 64.0 * f64::EPSILON * start.x.abs().max(start.y.abs()).max(start.z.abs());
    let band = 2e-12 * scale + ulp;
    if !(radius.is_finite() && height.is_finite() && band < 1e-7 * radius.min(height.abs()))
        || travel.sub(axis.scale(height)).length() > band
    {
        return None;
    }

    let rebuilt = make_arc(center, x_axis, y_axis, radius, 0.0, sweep).ok()?;
    if rebuilt.knots.len() != angular_knots.len()
        || rebuilt
            .knots
            .iter()
            .zip(angular_knots)
            .any(|(x, y)| ((y - lo) / width - x).abs() > 2e-12)
    {
        return None;
    }
    for ((p, q), expected) in rails.iter().zip(&rebuilt.control_points) {
        let expected_point = expected.point().ok()?;
        let weight_matches =
            |w: f64| w.is_finite() && w > 0.0 && (w / first_weight - expected.w).abs() <= 2e-12;
        if !weight_matches(p.w)
            || !weight_matches(q.w)
            || !(p.point().ok()?.sub(start).sub(expected_point).length() <= band
                && q.point()
                    .ok()?
                    .sub(start)
                    .sub(axis.scale(height))
                    .sub(expected_point)
                    .length()
                    <= band)
        {
            return None;
        }
    }
    Some(PartialCylinder {
        frame: RevolutionFrame {
            origin: start.add(center),
            axis,
            x_axis,
            y_axis,
        },
        radius,
        sweep,
        height,
        angular_is_u,
    })
}

