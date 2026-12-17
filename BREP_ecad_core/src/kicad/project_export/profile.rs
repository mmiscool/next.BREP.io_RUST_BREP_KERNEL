use super::Edition;
use crate::board::Board;
use crate::board::profile::{ProfileEdge, ProfilePoint, ProfileRing, ProfileSegment};
use std::f64::consts::{FRAC_1_SQRT_2, TAU};

const COORDINATE_MIN: i64 = i32::MIN as i64 + 10;
const COORDINATE_MAX: i64 = i32::MAX as i64 - 10;
const ARC_CENTER_MIN: f64 = i32::MIN as f64 + 100.;
const ARC_CENTER_MAX: f64 = i32::MAX as f64 - 100.;

pub(super) fn check(board: &Board, edition: Edition) -> Result<(), String> {
    for (index, ring) in board.profile_rings().enumerate() {
        let name = if index == 0 {
            "board outline".to_owned()
        } else {
            format!("cutout {index}")
        };
        match ring {
            ProfileRing::Polygon(points) => {
                for (index, point) in points.iter().enumerate() {
                    if !in_range((*point).into()) {
                        return Err(format!(
                            "KiCad export: {name} vertex {} exceeds the coordinate range",
                            index + 1
                        ));
                    }
                }
            }
            ProfileRing::Curved(ring) => {
                for (index, &edge) in ring.edges().iter().enumerate() {
                    check_edge(edge, edition).map_err(|reason| {
                        format!("KiCad export: {name} edge {} {reason}", index + 1)
                    })?;
                }
            }
        }
    }
    Ok(())
}

fn in_range(point: ProfilePoint) -> bool {
    (COORDINATE_MIN..=COORDINATE_MAX).contains(&point.x)
        && (COORDINATE_MIN..=COORDINATE_MAX).contains(&point.y)
}

fn check_edge(edge: ProfileEdge, edition: Edition) -> Result<(), String> {
    let [start, end] = edge.endpoints();
    if !in_range(start) || !in_range(end) {
        return Err("exceeds the coordinate range".into());
    }
    let ProfileEdge::Arc { through, .. } = edge else {
        return Ok(());
    };
    if !in_range(through) {
        return Err("has an arc through-point outside the coordinate range".into());
    }
    let ProfileSegment::Arc {
        start: a,
        end: b,
        center,
        sweep,
    } = edge.segment()?
    else {
        unreachable!("a profile arc compiles to an arc");
    };
    let via = [through.x as f64, through.y as f64];
    let kicad_center = snapped_center(a, via, b, center, edition);
    if kicad_center
        .iter()
        .any(|value| !(ARC_CENTER_MIN..=ARC_CENTER_MAX).contains(value))
    {
        return Err("would become a line because its arc center exceeds KiCad's range".into());
    }
    let kicad_center = kicad_center.map(f64::round);
    let mid = positive_midpoint(a, b, kicad_center);
    let reversed = distance(mid, via) > distance(mid, kicad_center);
    // KiCad uses a positive sweep and keeps the cached file midpoint when it
    // retains the endpoint order. When it reverses the endpoints it writes an
    // integer angular midpoint instead.
    if reversed != sweep.is_sign_negative() {
        return Err("would change arc sweep in KiCad".into());
    }
    if !reversed {
        return Ok(());
    }
    let midpoint = positive_midpoint(b, a, kicad_center);
    let saved_through = ProfilePoint {
        x: midpoint[0] as i64,
        y: midpoint[1] as i64,
    };
    let saved = ProfileEdge::Arc {
        start,
        through: saved_through,
        end,
    };
    let ProfileSegment::Arc {
        center: saved_center,
        sweep: saved_sweep,
        ..
    } = saved
        .segment()
        .map_err(|_| "would lose its circular shape when KiCad saves")?
    else {
        unreachable!("a profile arc compiles to an arc");
    };
    if saved_sweep.is_sign_negative() != sweep.is_sign_negative() {
        return Err("would change arc sweep when KiCad saves".into());
    }
    // Both arcs share their chord and sweep side. Their greatest transverse
    // separation is the difference of their sagittas at the chord midpoint.
    let sagitta = |center, sweep: f64| 2. * distance(a, center) * (sweep / 4.).sin().powi(2);
    let deviation = (sagitta(center, sweep) - sagitta(saved_center, saved_sweep)).abs();
    if deviation > 1. {
        return Err(format!("would move by {deviation:.3} nm when KiCad saves"));
    }
    Ok(())
}

fn distance(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

fn positive_midpoint(start: [f64; 2], end: [f64; 2], center: [f64; 2]) -> [f64; 2] {
    let [x, y] = [start[0] - center[0], start[1] - center[1]];
    let [end_x, end_y] = [end[0] - center[0], end[1] - center[1]];
    let sweep = (end_y.atan2(end_x) - y.atan2(x)).rem_euclid(TAU);
    let angle = if sweep == 0. { TAU } else { sweep } / 2.;
    let (sin, cos) = angle.sin_cos();
    [
        center[0] + (x * cos - y * sin).round(),
        center[1] + (x * sin + y * cos).round(),
    ]
}

// KiCad prefers a center on a 100 or 10 nm grid when it falls within
// the estimated uncertainty of the three integer input points. Estimate
// that uncertainty from the perpendicular bisectors of the two chords.
fn snapped_center(
    a: [f64; 2],
    m: [f64; 2],
    b: [f64; 2],
    center: [f64; 2],
    edition: Edition,
) -> [f64; 2] {
    let clustered = (0..2).all(|i| a[i].max(m[i]).max(b[i]) - a[i].min(m[i]).min(b[i]) < 5.);
    // KiCad 9 editor saves can use a different midpoint for these very
    // short arcs. Its save path keeps using a circle center here.
    if clustered && edition == Edition::Ten {
        return [(a[0] + m[0] + b[0]) / 3., (a[1] + m[1] + b[1]) / 3.];
    }

    let mut dx_a = m[0] - a[0];
    let dy_a = m[1] - a[1];
    let mut dx_b = b[0] - m[0];
    let dy_b = b[1] - m[1];
    if (dx_a == 0. && dy_b == 0.) || (dy_a == 0. && dx_b == 0.) {
        return center;
    }
    if dx_a == 0. {
        dx_a = f64::EPSILON;
    }
    if dx_b == 0. {
        dx_b = -f64::EPSILON;
    }
    let slope_a = dy_a / dx_a;
    let slope_b = dy_b / dx_b;
    let dx_slope_a = slope_a * (0.5 / dx_a).hypot(0.5 / dy_a);
    let dx_slope_b = slope_b * (0.5 / dx_b).hypot(0.5 / dy_b);
    let term = |slope: f64, error: f64, coordinate: f64| {
        slope * coordinate * (error / slope).hypot(FRAC_1_SQRT_2 / coordinate)
    };
    let y_span = a[1] - b[1];
    let slope_product_error = (dx_slope_a / slope_a).hypot(dx_slope_b / slope_b);
    let span_error = slope_a * slope_b * y_span * slope_product_error.hypot(FRAC_1_SQRT_2 / y_span);
    let x_error = span_error
        .hypot(term(slope_b, dx_slope_b, a[0] + m[0]))
        .hypot(term(slope_a, dx_slope_a, m[0] + b[0]));
    let denominator = 2. * (slope_b - slope_a);
    let error_x = center[0]
        * (x_error / (center[0] * denominator))
            .hypot(2. * dx_slope_a.hypot(dx_slope_b) / denominator);
    let delta_x = (a[0] + m[0]) / 2. - center[0];
    let coordinate_uncertainty = 0.5 * FRAC_1_SQRT_2;
    let error_y = ((delta_x / slope_a)
        * (coordinate_uncertainty.hypot(error_x) / delta_x).hypot(dx_slope_a / slope_a))
    .hypot(coordinate_uncertainty);

    for grid in [100., 10.] {
        let candidate = center.map(|value| ((value + grid / 2.) / grid).floor() * grid);
        if (center[0] - candidate[0]).abs() < error_x && (center[1] - candidate[1]).abs() < error_y
        {
            return candidate;
        }
    }
    center
}
