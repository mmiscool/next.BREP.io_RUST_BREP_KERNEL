//! A periodic trim can cross the parameter seam. When the vertex order
//! contradicts EDGE_CURVE.same_sense, the ordinary split gives the
//! complementary arc. Keep vertex order authoritative on open curves.
use super::*;
use crate::env_read::Mode;

pub(super) fn mode() -> Mode {
    crate::mode_switch!("BREP_STEP_CLOSED_TRIM_SENSE", true)
}

pub(super) fn failed_join(stage: &str) {
    if mode() == Mode::Check {
        eprintln!("closed_trim failed_join {stage}");
    }
}

pub(super) fn before_plain_split(
    curve: &NurbsCurve,
    authored: bool,
    from: f64,
    to: f64,
    same_sense: bool,
    tolerance: f64,
) -> Result<Option<NurbsCurve>, String> {
    let disagree = (from < to) != same_sense;
    let mode = mode();
    if mode == Mode::Off || (!disagree && mode == Mode::On) {
        return Ok(None);
    }
    let [a, b] = curve.domain()?;
    let (start, end) = (curve.evaluate(a)?, curve.evaluate(b)?);
    let gap = start.sub(end).length();
    if mode == Mode::Check {
        if authored || gap <= crate::VERTEX_MATCH_FLOOR {
            eprintln!("closed_trim plain authored={authored} gap={gap:e} disagree={disagree}");
        }
        return Ok(None);
    }

    // Use this curve's own extent, independent of absolute position and
    // of the rest of the body. For an unauthored closure never infer a
    // wrap from the validator's absolute vertex tolerance alone.
    let extent = crate::model_scale(curve.control_points.iter().filter_map(|p| p.point().ok()));
    let band = (extent * 1e-7).clamp(1e-6, crate::VERTEX_MATCH_FLOOR);
    if !authored && !(gap <= band && gap <= extent * 1e-5) {
        return Ok(None);
    }
    if !(gap <= band.max(1e-9 * extent)) {
        return Err(format!(
            "step_import: closed spline trim crosses a seam with a {gap:e} mm gap"
        ));
    }
    // The first pole is the file's parameter origin. Snap the last
    // pole onto it before splitting to keep the joins exact even when
    // the legacy 1e-6 junction test would reject the two pieces.
    let mut closed = curve.clone();
    let last = closed
        .control_points_mut()
        .last_mut()
        .ok_or("step_import: no spline poles")?;
    snap(last, start, band.max(1e-9 * extent))?;
    directed_periodic_curve_piece(&closed, from, to, same_sense, tolerance)
        .map(Some)
        .map_err(|error| {
            format!("step_import: cannot form the directed closed spline trim: {error}")
        })
}

fn snap(pole: &mut Vec4, point: Vec3, band: f64) -> Result<(), String> {
    if !(pole.point()?.sub(point).length() <= band) {
        return Err("step_import: spline endpoint outside the seam snap tolerance".into());
    }
    pole.x = point.x * pole.w;
    pole.y = point.y * pole.w;
    pole.z = point.z * pole.w;
    Ok(())
}

/// Retry only a failed junction on an actual one-vertex rim. The
/// importer already checked both ends against this topological vertex.
/// Leave any other refusal exactly as it was.
pub(super) fn rotate(
    first: &NurbsCurve,
    second: &NurbsCurve,
    vertex: Option<Vec3>,
) -> Result<NurbsCurve, String> {
    let original = concatenate_curves_c0(second, first);
    if original.is_ok() {
        return original;
    }
    failed_join("rim");
    if mode() != Mode::On {
        return original;
    }
    let Some(vertex) = vertex else {
        return original;
    };
    let mut head = first.clone();
    let mut tail = second.clone();
    let (Some(a), Some(b)) = (
        head.control_points_mut().first_mut(),
        tail.control_points_mut().last_mut(),
    ) else {
        return original;
    };
    if snap(a, vertex, crate::VERTEX_MATCH_FLOOR).is_err()
        || snap(b, vertex, crate::VERTEX_MATCH_FLOOR).is_err()
    {
        return original;
    }
    concatenate_curves_c0(&tail, &head).or(original)
}
