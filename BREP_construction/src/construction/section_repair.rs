//! Retry only a closure or planarity refusal. A wider eligibility band
//! never goes into topology. The ordinary builder checks the repaired loop
//! with its original thresholds, and retains its original error on doubt.
use crate::{env_read::Mode, KernelRefusal, NurbsCurve, RefusalClass, Vec3, Vec4};
use brep_geometry::scale_frame::{legacy_forced, ScaleFrame};

fn profile_mode() -> Mode {
    crate::mode_switch!("BREP_PROFILE_CLOSURE_SCALE", true)
}
fn loft_mode() -> Mode {
    crate::mode_switch!("BREP_LOFT_SECTION_SCALE", true)
}

fn eligible<T>(result: &Result<T, KernelRefusal>) -> bool {
    match result.as_ref().err().map(|e| &e.class) {
        Some(RefusalClass::InvalidInput { what }) => matches!(
            what.as_str(),
            "profile_closed" | "profile_planar" | "chain_connected" | "open_section"
        ),
        Some(RefusalClass::UnsupportedGeometry { what }) => what == "planar_end_sections",
        _ => false,
    }
}

fn endpoint(curve: &NurbsCurve, end: bool) -> Option<Vec3> {
    let t = curve.domain().ok()?[usize::from(end)];
    let point = curve.evaluate(t).ok()?;
    let pole = if end {
        curve.control_points.last()?
    } else {
        curve.control_points.first()?
    };
    let p = pole.point().ok()?;
    if [p.x, p.y, p.z] != [point.x, point.y, point.z] {
        return None;
    }
    let knots = &curve.knots;
    let clamp = if end {
        knots.get(knots.len().checked_sub(curve.degree + 1)?..)?
    } else {
        knots.get(..=curve.degree)?
    };
    clamp.iter().all(|k| *k == t).then_some(point)
}

fn replace(pole: &mut Vec4, p: Vec3) {
    *pole = Vec4::from_point(p, pole.w);
}

fn repaired(
    input: &[NurbsCurve],
    closed: bool,
    planar: bool,
    mode: Mode,
) -> Option<Vec<NurbsCurve>> {
    if input.is_empty() {
        return None;
    }
    let mut samples = Vec::with_capacity(input.len() * 16);
    let mut gaps = Vec::new();
    let mut widest = 0.0_f64;
    for (i, c) in input.iter().enumerate() {
        let [lo, hi] = c.domain().ok()?;
        for k in 0..16 {
            samples.push(c.evaluate(lo + (hi - lo) * (k as f64 / 16.)).ok()?);
        }
        if closed || i + 1 < input.len() {
            let j = (i + 1) % input.len();
            let next = &input[j];
            let a = c.evaluate(hi).ok()?;
            let b = next.evaluate(next.domain().ok()?[0]).ok()?;
            let gap = a.sub(b).length();
            widest = widest.max(gap);
            if gap > 1e-6 {
                endpoint(c, true)?;
                endpoint(next, false)?;
                gaps.push((i, j, a.add(b.sub(a).scale(0.5))));
            }
        } else {
            samples.push(c.evaluate(hi).ok()?);
        }
    }
    let size = ScaleFrame::of_points(samples.iter().copied()).size;
    let mut plane = None;
    let mut residual = 0.0_f64;
    if planar {
        if let Ok(n) = crate::polygon::newell_normal(&samples).normalized() {
            let origin = samples[0];
            residual = samples
                .iter()
                .map(|p| p.sub(origin).dot(n).abs())
                .fold(0., f64::max);
            if residual > 1e-4 {
                plane = Some((origin, n));
            }
        }
    }
    if mode == Mode::Check {
        let tight = (1e-12 * size).max((1e-8 * size).min(1e-6));
        if widest > tight || residual > (1e-7 * size).min(1e-4) {
            eprintln!("profile band size={size:e} gap={widest:e} plane={residual:e}");
        }
    }
    if widest > (1e-9 * size).max(1e-6) || (gaps.is_empty() && plane.is_none()) {
        return None;
    }
    let mut curves = input.to_vec();
    for (i, j, mid) in gaps {
        replace(curves[i].control_points_mut().last_mut()?, mid);
        replace(curves[j].control_points_mut().first_mut()?, mid);
    }
    if let Some((origin, n)) = plane {
        // Bound every pole's move. Positive weights then bound the entire
        // rational curve by the same displacement.
        for curve in &mut curves {
            for pole in curve.control_points_mut() {
                let p = pole.point().ok()?;
                let distance = p.sub(origin).dot(n);
                if !(pole.w > 0. && distance.abs() <= 1e-8 * size) {
                    return None;
                }
                replace(pole, p.sub(n.scale(distance)));
            }
        }
    }
    Some(curves)
}

pub(crate) fn profile<T>(
    curves: &[NurbsCurve],
    closed: bool,
    build: impl Fn(&[NurbsCurve]) -> Result<T, KernelRefusal>,
) -> Result<T, KernelRefusal> {
    let old = build(curves);
    let mode = profile_mode();
    if mode == Mode::Off || legacy_forced() || (mode == Mode::On && !eligible(&old)) {
        return old;
    }
    let Some(fixed) = repaired(curves, closed, true, mode) else {
        return old;
    };
    if !eligible(&old) {
        return old;
    }
    let new = build(&fixed);
    if mode == Mode::Check {
        eprintln!("profile repair succeeds={}", new.is_ok());
        return old;
    }
    new.or(old)
}

pub(crate) fn loft<T>(
    sections: &[Vec<NurbsCurve>],
    caps: bool,
    build: impl Fn(&[Vec<NurbsCurve>]) -> Result<T, KernelRefusal>,
) -> Result<T, KernelRefusal> {
    let old = build(sections);
    let mode = loft_mode();
    if mode == Mode::Off || legacy_forced() || (mode == Mode::On && !eligible(&old)) {
        return old;
    }
    let mut fixed = None;
    for (i, section) in sections.iter().enumerate() {
        if let Some(curves) = repaired(
            section,
            true,
            caps && (i == 0 || i + 1 == sections.len()),
            mode,
        ) {
            fixed.get_or_insert_with(|| sections.to_vec())[i] = curves;
        }
    }
    let Some(fixed) = fixed else {
        return old;
    };
    if !eligible(&old) {
        return old;
    }
    let new = build(&fixed);
    if mode == Mode::Check {
        eprintln!("loft repair succeeds={}", new.is_ok());
        return old;
    }
    new.or(old)
}

